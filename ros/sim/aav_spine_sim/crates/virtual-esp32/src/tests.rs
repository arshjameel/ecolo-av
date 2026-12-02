//! The virtual ESP32 on a laptop: frames in, the page's tabs and tests, a pretend car.

use super::*;
use bench_core::calibration::{CalPress, Mode as CalMode};
use bench_core::controls::{Refused, Zeroed, SPEED_STEP, STEER_STEP};
use legacy_link::{Flags, Frame, FrameV2};
use spine_core::protocol::Mode;
use spine_core::{TEST_MAX_SPEED, TEST_MAX_THROTTLE};

/// The virtual ESP32 and a pretend car: the steering follows its target with a lag; on
/// stands the free wheels spin up with the throttle and stop with the brake.
struct Car {
    esp: VirtualEsp32,
    now: u32,
    steering: f32,
    speed: f32,
    on_stands: bool,
    /// The steering's time constant, s; `None`: stuck where it is.
    lag: Option<f32>,
    last: Option<TickOut>,
}

impl Car {
    fn new(frame_version: FrameVersion) -> Self {
        let settings = Settings {
            frame_version,
            ..Settings::default()
        };
        Car {
            esp: VirtualEsp32::new(settings, 0x1234_5678),
            now: 1000,
            steering: 0.0,
            speed: 0.0,
            on_stands: false,
            lag: Some(0.1),
            last: None,
        }
    }

    /// One 10 ms tick; the car moves after it.
    fn tick(&mut self) -> TickOut {
        self.now += 10;
        let out = self.esp.tick(
            self.now,
            Measured {
                speed: self.speed,
                steering: self.steering,
                brake: 0.0,
                on_stands: self.on_stands,
            },
        );
        if let Some(lag) = self.lag {
            if !out.drive.limp {
                self.steering += (out.drive.steering - self.steering) * (0.01 / lag).min(1.0);
            }
        }
        if self.on_stands {
            // Free wheels: 6 m/s² a unit of throttle, a little drag, the brake stops them.
            self.speed += (6.0 * out.drive.throttle - 0.2 * self.speed) * 0.01;
            self.speed *= 1.0 - 0.1 * out.drive.brake;
        }
        self.last = Some(out.clone());
        out
    }

    fn ticks(&mut self, n: usize) -> TickOut {
        (0..n).map(|_| self.tick()).last().expect("n > 0")
    }

    /// A 13-byte frame, then two ticks: the bridge's 50 Hz.
    fn v1(&mut self, steering: f32, speed: f32, accel: f32) -> TickOut {
        let frame = Frame {
            steering,
            speed,
            accel,
        };
        self.esp.feed(&frame.encode());
        self.tick();
        self.tick()
    }

    fn v1s(&mut self, n: usize, steering: f32, speed: f32, accel: f32) -> TickOut {
        (0..n)
            .map(|_| self.v1(steering, speed, accel))
            .last()
            .expect("n > 0")
    }

    /// Presses on the Drive tab.
    fn press(&mut self, press: Press, times: usize) {
        for _ in 0..times {
            self.esp.press(press, self.now);
        }
    }

    /// GO held (its heartbeat every 50 ms) for `ms`.
    fn go(&mut self, ms: u32) -> TickOut {
        let mut out = None;
        for i in 0..ms / 10 {
            if i % 5 == 0 {
                self.esp.go(self.now + 10);
            }
            out = Some(self.tick());
        }
        out.expect("ms >= 10")
    }

    /// The page there, nothing held, for `ms`.
    fn idle(&mut self, ms: u32) -> TickOut {
        let mut out = None;
        for i in 0..ms / 10 {
            if i % 25 == 0 {
                self.esp.alive(self.now + 10);
            }
            out = Some(self.tick());
        }
        out.expect("ms >= 10")
    }
}

#[test]
fn version_1_frames_drive_it_once_armed() {
    let mut car = Car::new(FrameVersion::V1);
    // Stop frames: the arming edge's first half. Then 0.8: the C++'s 560 counts, over the
    // start (475), so the wheels turn.
    car.v1s(5, 0.0, 0.0, -1.0);
    let out = car.v1s(100, 0.5, 0.8, 0.0);
    assert_eq!(out.outputs.mode, Mode::Computer);
    assert!(out.drive.throttle > 0.0, "{:?}", out.drive);
    assert_eq!(out.drive.brake, 0.0);
    // +0.5 is the C++'s 2725 counts: left.
    assert!(out.drive.steering > 0.2, "{:?}", out.drive);
}

#[test]
fn version_2_frames_drive_it_and_the_uplink_echoes_the_counter() {
    let mut car = Car::new(FrameVersion::V2);
    let mut counter = 0u8;
    let mut out = None;
    for i in 0..150 {
        counter = counter.wrapping_add(1);
        let (speed, accel) = if i < 5 { (0.0, -1.0) } else { (0.8, 0.0) };
        let frame = FrameV2 {
            values: Frame {
                steering: 0.0,
                speed,
                accel,
            },
            counter,
            flags: Flags {
                armed: i >= 5,
                estop: false,
            },
        };
        car.esp.feed(&frame.encode());
        car.tick();
        out = Some(car.tick());
    }
    let out = out.expect("ticked");
    assert_eq!(out.outputs.mode, Mode::Computer);
    assert!(out.drive.throttle > 0.0);
    // The uplink echoes the Orin's counter back.
    let uplink = legacy_link::Uplink::decode(&out.uplink).or_else(|_| {
        let last = car.tick();
        legacy_link::Uplink::decode(&last.uplink)
    });
    assert!(uplink.is_ok_and(|u| u.echo == Some(counter)));
}

#[test]
fn the_uplink_goes_out_every_20_ms() {
    let mut car = Car::new(FrameVersion::V2);
    let bytes: usize = (0..100).map(|_| car.tick().uplink.len()).sum();
    assert_eq!(bytes, 50 * legacy_link::UPLINK_LEN);
}

#[test]
fn speed_steps_on_stands_spin_the_wheels_under_the_test_limits() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 4);
    let mut top: f32 = 0.0;
    for _ in 0..300 {
        let out = car.go(50);
        assert!(out.outputs.throttle <= TEST_MAX_THROTTLE);
        top = top.max(car.speed);
    }
    let asked = 4.0 * SPEED_STEP;
    assert_eq!(car.last.as_ref().map(|o| o.outputs.mode), Some(Mode::Test));
    assert!((car.speed - asked).abs() < 0.03, "{} m/s", car.speed);
    assert!(top < TEST_MAX_SPEED, "overshot to {top}");
    // One step down: the wheels follow.
    car.press(Press::SpeedDown, 1);
    for _ in 0..200 {
        car.go(50);
    }
    assert!(
        (car.speed - asked + SPEED_STEP).abs() < 0.03,
        "{} m/s",
        car.speed
    );
}

#[test]
fn a_speed_on_the_ground_gives_no_throttle() {
    let mut car = Car::new(FrameVersion::V1);
    car.ticks(10);
    car.press(Press::SpeedUp, 2);
    let out = car.go(1000);
    assert_eq!(out.drive.throttle, 0.0);
    assert_eq!(car.esp.controls().refused(), Some(Refused::NotOnStands));
}

#[test]
fn too_fast_leaves_the_test_mode_and_go_must_be_pressed_again() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 2);
    car.go(300);
    car.speed = TEST_MAX_SPEED + 0.5; // the free wheels run away
    let out = car.go(500);
    assert_ne!(out.outputs.mode, Mode::Test);
    assert_eq!(out.drive.throttle, 0.0);
    assert_eq!(car.esp.controls().zeroed(), Some(Zeroed::LeftTestMode));
    assert_eq!(car.esp.controls().asked_speed(), 0.0);
}

#[test]
fn go_let_go_holds_within_100_ms() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 2);
    let out = car.go(1500);
    assert!(out.drive.throttle > 0.0);
    // The last heartbeat was at most 40 ms ago; 110 ms more without one: held, braked.
    let out = car.ticks(11);
    assert_eq!(out.drive.throttle, 0.0);
    assert!(out.drive.brake > 0.0);
    assert!(!car.esp.controls().go_held(car.now));
    // GO let go at once: braked on the next tick. (The DAC climbs from 0 at 600 codes a
    // second, so the wheels feel it only past the start, 475, after about 0.8 s.)
    let out = car.go(1000);
    assert!(out.drive.throttle > 0.0);
    car.esp.let_go(car.now);
    assert_eq!(car.tick().drive.throttle, 0.0);
}

#[test]
fn steering_steps_turn_the_wheels_by_the_step() {
    let mut car = Car::new(FrameVersion::V1);
    car.ticks(10);
    car.press(Press::Left, 5);
    let out = car.go(1500);
    assert_eq!(out.outputs.mode, Mode::Test);
    let five = 5.0 * STEER_STEP;
    assert!(
        (out.outputs.steering_target - five).abs() < 1e-3,
        "{:?}",
        out.outputs
    );
    assert!((car.steering - five).abs() < 0.01, "{}", car.steering);
    car.press(Press::Right, 1);
    let out = car.go(1000);
    assert!((out.outputs.steering_target - 4.0 * STEER_STEP).abs() < 1e-3);
    car.press(Press::Centre, 1);
    let out = car.go(1500);
    assert!(out.outputs.steering_target.abs() < 1e-3);
}

#[test]
fn estop_latches_until_released() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 2);
    car.go(1000);
    car.press(Press::Estop, 1);
    let out = car.go(500);
    assert!(out.outputs.estop_active);
    assert_eq!((out.drive.throttle, out.drive.brake), (0.0, 1.0));
    car.esp.let_go(car.now);
    let out = car.idle(2000);
    assert!(out.outputs.estop_active, "latched");
    car.press(Press::Release, 1);
    let out = car.idle(200);
    assert!(!out.outputs.estop_active);
}

#[test]
fn a_closed_page_leaves_the_test_mode() {
    let mut car = Car::new(FrameVersion::V1);
    car.ticks(10);
    car.press(Press::Left, 1);
    let out = car.go(500);
    assert_eq!(out.outputs.mode, Mode::Test);
    // No more writes: Hold, then after a second out of the test mode.
    let out = car.ticks(50);
    assert_eq!(out.outputs.mode, Mode::Test);
    let out = car.ticks(70);
    assert_ne!(out.outputs.mode, Mode::Test);
}

#[test]
fn limp_turns_the_steering_motor_off_while_stopped() {
    let mut car = Car::new(FrameVersion::V1);
    car.v1s(5, 0.0, 0.0, -1.0);
    car.esp.cal_press(CalPress::Limp, car.now);
    for i in 0..20 {
        if i % 10 == 0 {
            car.esp.alive(car.now + 10);
        }
        car.v1(0.0, 0.0, -1.0);
    }
    let (_, drive, state) = car.esp.last().expect("ticked");
    assert_eq!(state, CalState::Limp);
    assert!(drive.limp);
    assert_eq!(drive.throttle, 0.0);
    // A person turns the wheels: the outputs follow them, not a target.
    car.steering = 0.3;
    let out = car.v1(0.0, 0.0, -1.0);
    assert!((out.drive.steering - 0.3).abs() < 1e-6);
}

#[test]
fn limp_is_refused_while_the_frames_ask_for_speed() {
    let mut car = Car::new(FrameVersion::V1);
    car.v1s(5, 0.0, 0.0, -1.0);
    car.esp.cal_press(CalPress::Limp, car.now);
    for i in 0..40 {
        if i % 10 == 0 {
            car.esp.alive(car.now + 10);
        }
        car.v1(0.0, 0.3, 0.0);
    }
    let (out, drive, state) = car.esp.last().expect("ticked");
    assert_eq!(state, CalState::Refused(legacy_link::Refusal::Moving));
    assert!(!drive.limp);
    assert_eq!(out.mode, Mode::Computer);
}

#[test]
fn hold_and_steps_jog_the_wheels_and_end_brings_them_back() {
    let mut car = Car::new(FrameVersion::V1);
    car.idle(100);
    car.esp.cal_press(CalPress::Hold, car.now);
    car.idle(200);
    assert_eq!(car.esp.last().map(|l| l.2), Some(CalState::Jog));
    let start = car.esp.position().expect("a position");
    for _ in 0..4 {
        car.esp.cal_press(CalPress::StepLeft, car.now);
    }
    car.idle(2000);
    let at = car.esp.position().expect("a position");
    assert!(at.abs_diff(start + 100) <= 3, "{start} -> {at}");
    assert!(car.steering > 0.0, "left: {}", car.steering);
    car.esp.cal_press(CalPress::End, car.now);
    car.idle(3000);
    assert_eq!(*car.esp.controls().cal().mode(), CalMode::Off);
    assert!(car.steering.abs() < 0.01, "back: {}", car.steering);
}

#[test]
fn marks_and_the_lock_to_lock_check_in_the_virtual_car() {
    let mut car = Car::new(FrameVersion::V1);
    car.idle(100);
    // Mark the ends and the centre where today's calibration puts them (by limp, by hand).
    let c = &car.esp.cal.steering;
    let (left, centre, right) = (c.target(0.45), c.centre, c.target(-0.45));
    car.lag = None; // the wheels stay where a person turned them
    for (press, angle) in [
        (CalPress::Mark(bench_core::calibration::Mark::Left), 0.45),
        (CalPress::Mark(bench_core::calibration::Mark::Right), -0.45),
        (CalPress::Mark(bench_core::calibration::Mark::Centre), 0.0),
    ] {
        car.steering = angle;
        car.idle(30);
        car.esp.cal_press(press, car.now);
    }
    let marks = car.esp.controls().cal().marks().expect("marked");
    assert_eq!(
        (
            marks.left.abs_diff(left) <= 1,
            marks.centre.abs_diff(centre) <= 1,
            marks.right.abs_diff(right) <= 1
        ),
        (true, true, true),
        "{marks:?}"
    );
    car.lag = Some(0.1);
    car.esp.cal_press(CalPress::Check, car.now);
    for _ in 0..400 {
        car.idle(250);
        if !matches!(car.esp.controls().cal().mode(), CalMode::Sweep(_)) {
            break;
        }
    }
    let checked = car.esp.controls().cal().checked();
    assert!(
        matches!(checked, Some(bench_core::calibration::Outcome::Passed(_))),
        "{checked:?}"
    );
}

/// Run a test to its end, RUN held all the way.
fn run_test(car: &mut Car, test: BenchTest) -> Outcome {
    car.ticks(10);
    car.esp.start_test(test, car.now).expect("starts");
    for i in 0..800 {
        if i % 5 == 0 {
            car.esp.test_heartbeat(car.now + 10);
        }
        car.tick();
        if car.esp.running().is_none() {
            break;
        }
    }
    car.esp.outcome().expect("a verdict")
}

#[test]
fn a_steering_step_test_passes_on_a_car_that_follows() {
    let mut car = Car::new(FrameVersion::V1);
    let outcome = run_test(&mut car, BenchTest::SteeringSteps);
    assert_eq!(outcome.progress, Progress::Finished);
    assert_eq!(outcome.verdict, Verdict::Pass, "{outcome:?}");
    let steps = car.esp.step_responses(Actuator::Steering);
    assert_eq!(steps.len(), 3, "{steps:?}");
    // The spine slews at its own rate, the car lags 0.1 s: the 0.4 rad step takes time.
    assert!(steps.iter().all(|r| r.rise_ms.is_ok()), "{steps:?}");
    assert_eq!(car.esp.running(), None);
}

#[test]
fn a_steering_step_test_fails_on_a_stuck_actuator() {
    let mut car = Car::new(FrameVersion::V1);
    car.lag = None;
    let outcome = run_test(&mut car, BenchTest::SteeringSteps);
    assert!(
        matches!(outcome.verdict, Verdict::Fail { step: 1, .. }),
        "{outcome:?}"
    );
}

#[test]
fn a_test_stops_when_run_is_let_go() {
    let mut car = Car::new(FrameVersion::V1);
    car.ticks(10);
    car.esp
        .start_test(BenchTest::BrakeTravel, car.now)
        .expect("starts");
    for i in 0..50 {
        if i % 5 == 0 {
            car.esp.test_heartbeat(car.now + 10);
        }
        car.tick();
    }
    car.ticks(20);
    assert_eq!(car.esp.running(), None);
    let outcome = car.esp.outcome().expect("a result");
    assert_eq!(outcome.progress, Progress::Stopped);
}

#[test]
fn the_throttle_test_needs_stands() {
    let mut car = Car::new(FrameVersion::V1);
    assert_eq!(
        car.esp.start_test(BenchTest::ThrottleSpinUp, car.now),
        Err(TestRefused::NotOnStands)
    );
}

#[test]
fn it_writes_the_status_lines() {
    let mut car = Car::new(FrameVersion::V1);
    let lines: Vec<String> = (0..150).flat_map(|_| car.tick().lines).collect();
    let kinds = ["hb", "status", "health", "config", "devices"];
    for kind in kinds {
        let tag = format!("{{\"t\":\"{kind}\",\"schema\":1,");
        assert!(lines.iter().any(|l| l.starts_with(&tag)), "no {kind} line");
    }
    let status = lines
        .iter()
        .find(|l| l.contains("\"t\":\"status\""))
        .expect("a status line");
    assert!(status.contains("\"steer_counts\":1950"), "{status}");
    assert!(lines
        .iter()
        .any(|l| l.contains("\"build\":\"virtual car\"")));
}

#[test]
fn the_test_mode_waits_for_the_computer_to_stop_driving_then_enters() {
    let mut car = Car::new(FrameVersion::V1);
    car.v1s(5, 0.0, 0.0, -1.0);
    car.press(Press::Left, 1);
    // The bridge's frames keep the computer driving: the spine refuses the test mode.
    for i in 0..30 {
        if i % 2 == 0 {
            car.esp.go(car.now + 10);
        }
        car.v1(0.0, 0.0, -1.0);
    }
    assert_eq!(
        car.last.as_ref().map(|o| o.outputs.mode),
        Some(Mode::Computer)
    );
    assert_eq!(car.esp.controls().refused(), Some(Refused::SpineRefused));
    // The Pi link goes quiet (the bench's "no Pi link"): GO gets in.
    let out = car.go(1000);
    assert_eq!(out.outputs.mode, Mode::Test);
    assert!(out.outputs.steering_target > 0.0);
}

#[test]
fn after_limp_with_no_pi_link_a_steering_test_still_moves_the_wheels() {
    let mut car = Car::new(FrameVersion::V1);
    car.idle(100);
    car.esp.cal_press(CalPress::Limp, car.now);
    car.idle(300);
    assert_eq!(car.esp.last().map(|l| l.2), Some(CalState::Limp));
    car.steering = 0.1; // a person turned them
    car.esp.leave(car.now);
    car.ticks(20); // let go: held where they are, with no frames
    let outcome = run_test(&mut car, BenchTest::SteeringSteps);
    assert_eq!(outcome.verdict, Verdict::Pass, "{outcome:?}");
}

#[test]
fn a_brake_travel_test_passes_on_a_brake_that_follows() {
    let mut car = Car::new(FrameVersion::V1);
    car.ticks(10);
    car.esp
        .start_test(BenchTest::BrakeTravel, car.now)
        .expect("starts");
    let mut brake: f32 = 1.0;
    for i in 0..700 {
        if i % 5 == 0 {
            car.esp.test_heartbeat(car.now + 10);
        }
        car.now += 10;
        let out = car.esp.tick(
            car.now,
            Measured {
                speed: 0.0,
                steering: 0.0,
                brake,
                on_stands: false,
            },
        );
        brake += (out.drive.brake - brake) * 0.1;
        if car.esp.running().is_none() {
            break;
        }
    }
    let outcome = car.esp.outcome().expect("a verdict");
    assert_eq!(outcome.verdict, Verdict::Pass, "{outcome:?}");
}

/// GO over the drive socket (D3), as the page sends it: `go` every 50 ms, `alive` every 250.
fn go_by_socket(car: &mut Car, ms: u32) -> TickOut {
    let mut out = None;
    for i in 0..ms / 10 {
        if i % 5 == 0 {
            car.esp.beat(Beat::Go, car.now + 10);
        }
        if i % 25 == 0 {
            car.esp.beat(Beat::Alive, car.now + 10);
        }
        out = Some(car.tick());
    }
    out.expect("ms >= 10")
}

#[test]
fn go_over_the_socket_spins_the_wheels_on_stands() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 4);
    let out = go_by_socket(&mut car, 3000);
    assert_eq!(out.outputs.mode, Mode::Test);
    assert!(out.drive.throttle > 0.0);
    assert!(car.speed > 0.05, "{} m/s", car.speed);
    // `up`: braked on the next tick.
    car.esp.beat(Beat::LetGo, car.now);
    let out = car.tick();
    assert_eq!(out.drive.throttle, 0.0);
    assert!(out.drive.brake > 0.0);
}

#[test]
fn the_socket_closing_brakes_within_100_ms_and_leaves_the_test_mode() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 4);
    go_by_socket(&mut car, 3000);
    car.esp.page_closed(car.now);
    let out = car.tick();
    assert_eq!(out.drive.throttle, 0.0, "braked on the next tick");
    assert!(out.drive.brake > 0.0);
    assert_eq!(car.esp.controls().asked_speed(), 0.0, "the speed forgotten");
    let out = car.ticks(10);
    assert_ne!(out.outputs.mode, Mode::Test, "out of the test mode");
}

#[test]
fn a_quiet_socket_holds_at_100_ms_and_leaves_at_a_second() {
    let mut car = Car::new(FrameVersion::V1);
    car.on_stands = true;
    car.ticks(10);
    car.press(Press::SpeedUp, 4);
    go_by_socket(&mut car, 3000);
    // The socket still open but quiet (a frozen laptop).
    let out = car.ticks(11);
    assert_eq!(out.drive.throttle, 0.0);
    assert_eq!(out.outputs.mode, Mode::Test, "held, still in the test mode");
    let out = car.ticks(100);
    assert_ne!(out.outputs.mode, Mode::Test);
    assert_eq!(car.esp.controls().asked_speed(), 0.0);
}
