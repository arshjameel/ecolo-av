//! The tracker on a pretend car, as aav_track's test_trackers.py drives the Python one:
//! the tracker at 20 Hz; ego's ramps and the shared car model (the spine's speed loop, the
//! actuators, the bicycle) at 100 Hz in between. No ROS.

use std::f64::consts::PI;
use std::time::Instant;

use car_model::{ActuatorConfig, CarState, Command as CarCommand, SpeedLoop, SpeedLoopProfile};
use mpc_lag::corridor::Lines;
use mpc_lag::model::lags_scaled;
use mpc_lag::{
    wrap, Corridor, CuspRules, Geared, Keep, Limits, MpcLag, Observed, Path, Reference, Settings,
    TrackError,
};
use mppi_lag::{Trajectory, TrajectoryPoint};

/// sim_car.py's LIMITS: ego's steering rate is the tighter one.
const LIMITS: Limits = Limits {
    wheelbase: 1.57,
    max_steer: 0.5,
    max_steer_rate: 0.6,
};
const PERIOD: f64 = 0.05;
const PHYSICS: f64 = 0.01;

/// Ego as the pretend car sees it (aav_ego EgoModel): the speed within its ramps, the
/// steering within its rate, held below 0.05 m/s.
struct Ego {
    speed: f64,
    steering: f64,
}

impl Ego {
    fn step(&mut self, v: f64, steer: f64, dt: f64) -> (f64, f64) {
        let target = if v.abs() > 0.05 { steer } else { self.steering };
        let target = target.clamp(-LIMITS.max_steer, LIMITS.max_steer);
        let v = v.clamp(0.0, 5.0);
        let dv = (v - self.speed).clamp(-2.0 * dt, 1.0 * dt);
        self.speed += dv;
        let most = 0.6 * dt;
        self.steering += (target - self.steering).clamp(-most, most);
        (self.speed, self.steering)
    }
}

/// Every tick: (t, x, y, yaw, speed, steer asked, cross track, speed asked).
#[derive(Default)]
struct Run {
    rows: Vec<[f64; 8]>,
    reached: bool,
    step_ms: Vec<f64>,
}

impl Run {
    fn worst_cross(&self) -> f64 {
        self.rows.iter().map(|r| r[6].abs()).fold(0.0, f64::max)
    }
    fn top_speed(&self) -> f64 {
        self.rows.iter().map(|r| r[4]).fold(0.0, f64::max)
    }
    /// The largest |y| any corner of the car's body reached (2 x 1 m, 0.2 m behind the axle).
    fn widest(&self) -> f64 {
        let body = [(1.8, 0.5), (1.8, -0.5), (-0.2, -0.5), (-0.2, 0.5)];
        self.rows
            .iter()
            .flat_map(|r| {
                body.iter()
                    .map(move |(bx, by)| (r[2] + bx * r[3].sin() + by * r[3].cos()).abs())
            })
            .fold(0.0, f64::max)
    }
    /// Every steering within full lock and the rate; every speed asked within [0, cruise],
    /// changing within the throttle's 1 m/s² and the brake's 2.
    fn check_limits(&self, cruise: f64) {
        let mut last = (0.0, 0.0);
        for r in &self.rows {
            let (steer, asked) = (r[5], r[7]);
            assert!(steer.abs() <= LIMITS.max_steer + 1e-9);
            assert!((steer - last.0).abs() <= LIMITS.max_steer_rate * PERIOD + 1e-9);
            assert!((0.0..=cruise + 1e-9).contains(&asked));
            assert!(asked - last.1 <= 1.0 * PERIOD + 1e-9 && last.1 - asked <= 2.0 * PERIOD + 1e-9);
            last = (steer, asked);
        }
    }
}

fn tracker(cruise: f64) -> MpcLag {
    let settings = Settings {
        cruise,
        ..Settings::default()
    };
    MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker")
}

/// Drive the pretend car along `poses` from the start, its lags `lag_scale` times
/// vehicle.yaml's (the tracker keeps vehicle.yaml's).
fn follow(mpc: MpcLag, poses: &[(f64, f64, f64)], start: (f64, f64, f64), lag_scale: f64) -> Run {
    follow_in(mpc, poses, start, lag_scale, |_| None)
}

/// As [`follow`], with the path's corridor from `corridor`.
fn follow_in(
    mpc: MpcLag,
    poses: &[(f64, f64, f64)],
    start: (f64, f64, f64),
    lag_scale: f64,
    corridor: impl Fn(&Path) -> Option<Corridor>,
) -> Run {
    follow_with(mpc, poses, start, lag_scale, corridor, |_, _| None)
}

/// As [`follow_in`], with a speed reference each tick from the car's (x, y)
/// ([`MpcLag::set_speed_reference`]).
fn follow_with(
    mpc: MpcLag,
    poses: &[(f64, f64, f64)],
    start: (f64, f64, f64),
    lag_scale: f64,
    corridor: impl Fn(&Path) -> Option<Corridor>,
    reference: impl Fn(f64, f64) -> Option<Vec<f64>>,
) -> Run {
    let car = lags_scaled(&ActuatorConfig::default(), lag_scale);
    let car = ActuatorConfig {
        // lags_scaled scales the dead times too: vehicle.yaml's are 0.
        wheelbase: LIMITS.wheelbase,
        ..car
    };
    follow_car(mpc, poses, start, car, corridor, reference)
}

/// As [`follow_with`], on a pretend car with these actuators.
fn follow_car(
    mut mpc: MpcLag,
    poses: &[(f64, f64, f64)],
    start: (f64, f64, f64),
    car: ActuatorConfig,
    corridor: impl Fn(&Path) -> Option<Corridor>,
    reference: impl Fn(f64, f64) -> Option<Vec<f64>>,
) -> Run {
    let path = Path::new(poses).expect("a path");
    mpc.reset(path.clone());
    mpc.set_corridor(corridor(&path));
    let mut lp = SpeedLoop::new(SpeedLoopProfile::Default.config());
    let mut ego = Ego {
        speed: 0.0,
        steering: 0.0,
    };
    let mut state = CarState {
        x: start.0,
        y: start.1,
        yaw: start.2,
        ..CarState::default()
    };
    let (gx, gy) = path.end();
    let (mut t, mut hint, mut steer) = (0.0, 0, 0.0);
    let mut run = Run::default();
    let mut xy_done = false;
    while t < 120.0 {
        let foot = path.project((state.x, state.y), hint, 10.0);
        hint = foot.index;
        // Nav2's goal check: within 1 m, then the heading within 0.75 rad.
        xy_done |= (gx - state.x).hypot(gy - state.y) <= 1.0;
        if xy_done && wrap(path.goal_yaw() - state.yaw).abs() <= 0.75 {
            run.reached = true;
            return run;
        }
        let seen = Observed {
            x: state.x,
            y: state.y,
            yaw: state.yaw,
            v: state.v,
            steer,
        };
        mpc.set_speed_reference(reference(state.x, state.y));
        let t0 = Instant::now();
        let cmd = mpc.step(&seen, PERIOD).expect("a command");
        run.step_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
        steer = cmd.steer;
        run.rows.push([
            t, state.x, state.y, state.yaw, state.v, steer, foot.cross, cmd.speed,
        ]);
        for _ in 0..(PERIOD / PHYSICS).round() as usize {
            let (v, d) = ego.step(cmd.speed, steer, PHYSICS);
            state = car
                .step(&state, CarCommand::speed(v, d), PHYSICS, Some(&mut lp))
                .expect("a step");
            t += PHYSICS;
        }
    }
    run
}

fn straight(length: f64) -> Vec<(f64, f64, f64)> {
    let n = (length / 0.1) as usize;
    (0..=n).map(|i| (i as f64 * 0.1, 0.0, 0.0)).collect()
}

/// Straight on for 5 m, a left turn of `radius` through 90°, straight 10 m (sim_car.arc).
fn arc(radius: f64) -> Vec<(f64, f64, f64)> {
    let (lead, step) = (5.0, 0.1);
    let mut pts: Vec<_> = (0..(lead / step) as usize)
        .map(|i| (i as f64 * step, 0.0, 0.0))
        .collect();
    for i in 0..=((radius * PI / 2.0 / step) as usize) {
        let a = i as f64 * step / radius;
        pts.push((lead + radius * a.sin(), radius - radius * a.cos(), a));
    }
    let (ex, ey, h) = pts[pts.len() - 1];
    for i in 1..=100 {
        let d = i as f64 * step;
        pts.push((ex + d * h.cos(), ey + d * h.sin(), h));
    }
    pts
}

/// A forward-only U-turn, Smac's light bulb (sim_car.uturn): right 60°, left 300°, right
/// 60°, every bend 3.6 m; it comes back along y = 0.
fn uturn() -> Vec<(f64, f64, f64)> {
    let (radius, swing, step) = (3.6, PI / 3.0, 0.05);
    let (mut x, mut y, mut h): (f64, f64, f64) = (0.0, 0.0, 0.0);
    let mut pts = vec![(0.0, 0.0, 0.0)];
    for (length, k) in [
        (6.0, 0.0),
        (radius * swing, -1.0 / radius),
        (radius * (PI + 2.0 * swing), 1.0 / radius),
        (radius * swing, -1.0 / radius),
        (12.0, 0.0),
    ] {
        let n = ((length / step) as usize).max(1);
        let ds = length / n as f64;
        for _ in 0..n {
            if k == 0.0 {
                x += ds * h.cos();
                y += ds * h.sin();
            } else {
                let h2 = h + k * ds;
                x += (h2.sin() - h.sin()) / k;
                y -= (h2.cos() - h.cos()) / k;
                h = h2;
            }
            pts.push((x, y, h));
        }
    }
    pts
}

#[test]
fn a_straight_line_stays_on_it() {
    for cruise in [1.0, 3.0] {
        let run = follow(tracker(cruise), &straight(40.0), (0.0, 0.0, 0.0), 1.0);
        assert!(run.reached && run.worst_cross() < 0.01);
        run.check_limits(cruise);
    }
}

#[test]
fn it_holds_its_speed_without_the_loops_overshoot() {
    // The spine's PI overshoots a step of set speed by about 14 % (TODO 27). mpc_lag
    // predicts it and eases the set speed in.
    let run = follow(tracker(1.0), &straight(40.0), (0.0, 0.0, 0.0), 1.0);
    assert!(run.reached);
    assert!(run.top_speed() < 1.03, "top speed {}", run.top_speed());
}

#[test]
fn a_step_offset_converges() {
    for cruise in [1.0, 3.0] {
        let run = follow(tracker(cruise), &straight(40.0), (0.0, 1.0, 0.0), 1.0);
        assert!(run.reached);
        let late = run
            .rows
            .iter()
            .filter(|r| r[1] > 20.0)
            .map(|r| r[6].abs())
            .fold(0.0, f64::max);
        assert!(late < 0.05, "{late} m off at {cruise} m/s");
        assert!(run.rows.iter().all(|r| r[6] > -0.3));
        run.check_limits(cruise);
    }
}

#[test]
fn in_the_tube_it_holds_its_line_and_outside_it_comes_back() {
    let with_tube = |cruise| {
        let settings = Settings {
            cruise,
            tube: 0.2,
            ..Settings::default()
        };
        MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker")
    };
    let steering_work = |run: &Run| {
        run.rows
            .windows(2)
            .map(|w| (w[1][5] - w[0][5]).abs())
            .sum::<f64>()
    };
    // 0.15 m off, inside the tube: no pull back to the centre, so it barely steers.
    let held = follow(with_tube(1.0), &straight(30.0), (0.0, 0.15, 0.0), 1.0);
    let pulled = follow(tracker(1.0), &straight(30.0), (0.0, 0.15, 0.0), 1.0);
    assert!(held.reached && pulled.reached);
    let late = |run: &Run| {
        run.rows
            .iter()
            .filter(|r| r[1] > 20.0)
            .map(|r| r[6])
            .sum::<f64>()
            / run.rows.iter().filter(|r| r[1] > 20.0).count() as f64
    };
    assert!(late(&held) > 0.1, "{} m: pulled to the centre", late(&held));
    assert!(late(&pulled).abs() < 0.05);
    assert!(steering_work(&held) < steering_work(&pulled));
    // 1 m off: back into the tube, and no further.
    for cruise in [1.0, 3.0] {
        let run = follow(with_tube(cruise), &straight(40.0), (0.0, 1.0, 0.0), 1.0);
        assert!(run.reached);
        let worst_late = run
            .rows
            .iter()
            .filter(|r| r[1] > 25.0)
            .map(|r| r[6].abs())
            .fold(0.0, f64::max);
        assert!(worst_late < 0.25, "{worst_late} m off at {cruise} m/s");
        run.check_limits(cruise);
    }
}

/// The corridor test's car: 1 m wide (vehicle.yaml's), 0.2 m kept from each line.
const KEEP: Keep = Keep {
    half_width: 0.5,
    margin: 0.2,
};

/// A straight lane along x, its lines at y = `right` and y = `left`.
fn lane(right: f64, left: f64) -> impl Fn(&Path) -> Option<Corridor> {
    move |path| {
        Some(Corridor::along(path, KEEP, |_, y, _| {
            Some(Lines {
                left: left - y,
                right: y - right,
            })
        }))
    }
}

#[test]
fn in_the_corridor_it_holds_its_line_and_outside_it_comes_back() {
    let with_tube = |cruise| {
        let settings = Settings {
            cruise,
            tube: 0.2,
            ..Settings::default()
        };
        MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker")
    };
    let late = |run: &Run| {
        let rows: Vec<f64> = run
            .rows
            .iter()
            .filter(|r| r[1] > 25.0)
            .map(|r| r[6])
            .collect();
        rows.iter().sum::<f64>() / rows.len() as f64
    };
    // A lopsided lane: the plan 0.5 m right of its centre (lines at -1.2 and +2.2 m), so
    // 1.5 m of room to the left and 0.5 m to the right.
    for cruise in [1.0, 3.0] {
        // 1.2 m left: inside the corridor (outside the tube), so it holds its line.
        let held = follow_in(
            with_tube(cruise),
            &straight(40.0),
            (0.0, 1.2, 0.0),
            1.0,
            lane(-1.2, 2.2),
        );
        assert!(held.reached);
        assert!(late(&held) > 1.0, "{} m: pulled to the plan", late(&held));
        // The tube alone pulls it back.
        let tube = follow(with_tube(cruise), &straight(40.0), (0.0, 1.2, 0.0), 1.0);
        assert!(late(&tube) < 0.25, "{} m with the tube", late(&tube));
        // 1.2 m right: past the right room, back to it and no further.
        let back = follow_in(
            with_tube(cruise),
            &straight(40.0),
            (0.0, -1.2, 0.0),
            1.0,
            lane(-1.2, 2.2),
        );
        assert!(back.reached);
        let worst_late = back
            .rows
            .iter()
            .filter(|r| r[1] > 25.0)
            .map(|r| -r[6])
            .fold(0.0, f64::max);
        assert!(worst_late < 0.55, "{worst_late} m right at {cruise} m/s");
        // Its body never crossed either line once inside (half the car: 0.5 m).
        for run in [&held, &back] {
            for r in run.rows.iter().filter(|r| r[1] > 25.0) {
                assert!(r[6] + 0.5 < 2.2 && r[6] - 0.5 > -1.2, "{} m", r[6]);
            }
            run.check_limits(cruise);
        }
    }
}

#[test]
fn a_lane_narrower_than_the_car_keeps_it_on_the_plan() {
    // Lines 1.2 m apart: no room (the car and its margins need 1.4 m). The tube's 0.2 m
    // is not used there: 0.15 m off is pulled back to the plan, as with no tube.
    let settings = Settings {
        cruise: 1.0,
        tube: 0.2,
        ..Settings::default()
    };
    let mpc = MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker");
    let run = follow_in(mpc, &straight(30.0), (0.0, 0.15, 0.0), 1.0, lane(-0.6, 0.6));
    assert!(run.reached);
    let late: Vec<f64> = run
        .rows
        .iter()
        .filter(|r| r[1] > 20.0)
        .map(|r| r[6].abs())
        .collect();
    let mean = late.iter().sum::<f64>() / late.len() as f64;
    assert!(mean < 0.05, "{mean} m off the plan");
}

#[test]
fn with_no_lane_known_the_corridor_is_the_tube() {
    // A corridor with no lane anywhere: the same commands as the tube alone.
    let with_tube = || {
        let settings = Settings {
            cruise: 1.0,
            tube: 0.2,
            ..Settings::default()
        };
        MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker")
    };
    let none = |path: &Path| Some(Corridor::along(path, KEEP, |_, _, _| None));
    let a = follow_in(with_tube(), &straight(20.0), (0.0, 0.6, 0.0), 1.0, none);
    let b = follow(with_tube(), &straight(20.0), (0.0, 0.6, 0.0), 1.0);
    assert_eq!(a.rows.len(), b.rows.len());
    for (ra, rb) in a.rows.iter().zip(&b.rows) {
        assert_eq!(ra[5], rb[5]);
        assert_eq!(ra[7], rb[7]);
    }
}

#[test]
fn a_curve_stays_close() {
    // Off the raw path: the smoothed line itself cuts an 8 m bend by about 0.04 m (the
    // Python's raw line kept within 0.05 m; the calm test's bound is 0.12).
    for cruise in [1.0, 3.0] {
        let run = follow(tracker(cruise), &arc(8.0), (0.0, 0.0, 0.0), 1.0);
        assert!(run.reached);
        assert!(
            run.worst_cross() < 0.12,
            "{} m at {cruise} m/s",
            run.worst_cross()
        );
        run.check_limits(cruise);
    }
}

#[test]
fn the_u_turn_at_2_m_s_with_the_lags_and_with_them_doubled() {
    // Off the raw path: the Python's bounds were 0.12 m with vehicle.yaml's lags and 0.25 m
    // with the car's lags twice what it was told; the smoothed line and the jerk cost cut
    // the U-turn's 3.6 m bends by about 0.1 m more (the calm test's 0.22).
    for (scale, bound) in [(1.0, 0.22), (2.0, 0.35)] {
        let run = follow(tracker(2.0), &uturn(), (0.0, 0.0, 0.0), scale);
        assert!(run.reached && run.widest() < 5.5);
        run.check_limits(2.0);
        let worst = run.worst_cross();
        println!("u-turn at 2 m/s, lags x{scale}: {worst:.3} m off the path");
        assert!(worst < bound, "{worst} m with the lags x{scale}");
    }
}

#[test]
fn it_stops_on_the_goal() {
    let run = follow(tracker(3.0), &straight(12.0), (0.0, 0.0, 0.0), 1.0);
    assert!(run.reached);
    for r in &run.rows {
        // Within the planned braking (half of 3 m/s²) of the end, and a little.
        assert!(r[7] <= (2.0 * 1.5 * (12.0 - r[1]).max(0.0)).sqrt() + 0.15);
    }
    run.check_limits(3.0);
}

/// A trajectory along y = 0 to a stop at `stop` m, a point every 0.5 m: from rest at
/// `accel`, `cruise` m/s at most, slowing at `accel` to 0 (the forward-backward pass).
fn trajectory_to_a_stop(stop: f64, cruise: f64, accel: f64) -> Trajectory {
    let n = (stop / 0.5).round() as usize;
    let speeds: Vec<f64> = (0..=n)
        .map(|i| {
            let s = i as f64 * 0.5;
            let up = (2.0 * accel * s).sqrt();
            let down = (2.0 * accel * (stop - s).max(0.0)).sqrt();
            cruise.min(up).min(down)
        })
        .collect();
    let mut time = 0.0;
    let mut points = Vec::new();
    for (i, &v) in speeds.iter().enumerate() {
        let next = speeds.get(i + 1).copied();
        points.push(TrajectoryPoint {
            x: i as f64 * 0.5,
            y: 0.0,
            speed: v,
            accel: next.map_or(0.0, |w| (w * w - v * v) / (2.0 * 0.5)),
            time,
        });
        if let Some(w) = next {
            time += 2.0 * 0.5 / (v + w).max(1e-9);
        }
    }
    Trajectory::new(points).expect("a trajectory")
}

/// Step 3 of the trajectories design (`reference:=trajectory`): a 30 m straight at a
/// cruise of 3 m/s, and a trajectory that cruises at 1 m/s and stops at 12 m. The MPC
/// plans for the trajectory's speed: it keeps near 1 m/s and stands near 12 m (the path
/// goes on, so the goal is never reached). Without it: 3 m/s, and on past.
#[test]
fn it_tracks_a_trajectory_s_speed_to_its_stop() {
    let traj = trajectory_to_a_stop(12.0, 1.0, 0.5);
    let s = Settings::default();
    let reference = |x: f64, y: f64| {
        let foot = traj.foot(x, y);
        Some(traj.reference(foot.time, s.period, s.horizon, 0.0).speeds)
    };
    let run = follow_with(
        tracker(3.0),
        &straight(30.0),
        (0.0, 0.0, 0.0),
        1.0,
        |_| None,
        reference,
    );
    let stood = run.rows.iter().map(|r| r[1]).fold(0.0, f64::max);
    // Where it first asked a stop (set speed 0).
    let asked_stop = run
        .rows
        .iter()
        .find(|r| r[1] > 1.0 && r[7] < 1e-3)
        .map_or(f64::INFINITY, |r| r[1]);
    println!(
        "with: top {:.2} m/s, asked 0 at {asked_stop:.2} m, stood at {stood:.2} m",
        run.top_speed()
    );
    assert!(!run.reached);
    assert!(run.top_speed() < 1.15, "top {:.2}", run.top_speed());
    // It asks 0 before the stop. The pretend car's speed loop takes any set speed under
    // its stopped speed (0.05 m/s) as a stop and brakes (3 Dec), so the car stands a
    // little short of 12 m; the MPC then asks at most a creep, around the stopped speed,
    // and the car stays put.
    assert!(
        (10.5..12.0).contains(&asked_stop),
        "asked 0 at {asked_stop:.2}"
    );
    let after: Vec<f64> = run
        .rows
        .iter()
        .filter(|r| r[1] >= asked_stop)
        .map(|r| r[7])
        .collect();
    assert!(
        after.iter().all(|&v| v < 0.25),
        "a creep at most from there: {after:?}"
    );
    let last = run.rows.last().map_or(f64::NAN, |r| r[4]);
    assert!(last < 0.05, "still rolling at {last:.2} m/s");
    assert!((11.5..13.0).contains(&stood), "stood at {stood:.2}");
    run.check_limits(3.0);
    let flat = follow(tracker(3.0), &straight(30.0), (0.0, 0.0, 0.0), 1.0);
    assert!(flat.reached && flat.top_speed() > 2.0);
}

#[test]
fn it_keeps_the_commands_inside_a_dead_time() {
    // 0.1 s of steering dead time and the 0.1 s chain: four ticks of commands in its state.
    let car = ActuatorConfig {
        steer_dead_time: 0.1,
        throttle_dead_time: 0.05,
        ..ActuatorConfig::default()
    };
    let mut mpc = MpcLag::new(LIMITS, car, Settings::default()).expect("a tracker");
    assert_eq!(mpc.dead_ticks(), (4, 3));
    mpc.reset(Path::new(&straight(40.0)).expect("a path"));
    for _ in 0..3 {
        mpc.step(&Observed::default(), PERIOD).expect("a command");
    }
    assert_eq!(mpc.queued(), (4, 3));
}

#[test]
fn it_plans_well_inside_a_tick() {
    let run = follow(tracker(2.0), &uturn(), (0.0, 0.0, 0.0), 1.0);
    let mean = run.step_ms.iter().sum::<f64>() / run.step_ms.len() as f64;
    let worst = run.step_ms.iter().copied().fold(0.0, f64::max);
    println!("mpc_lag (Rust) step: {mean:.2} ms mean, {worst:.1} ms worst");
    assert!(mean < 10.0, "{mean} ms a tick");
}

#[test]
fn it_refuses_bad_numbers() {
    let bad = |s: Settings| MpcLag::new(LIMITS, ActuatorConfig::default(), s).err();
    assert_eq!(
        bad(Settings {
            horizon: 1,
            ..Settings::default()
        }),
        Some(TrackError::Setting("horizon"))
    );
    assert_eq!(
        bad(Settings {
            latency: -0.1,
            ..Settings::default()
        }),
        Some(TrackError::Setting("latency"))
    );
    assert_eq!(
        bad(Settings {
            lateral_jerk: -0.1,
            ..Settings::default()
        }),
        Some(TrackError::Setting("lateral_jerk"))
    );
    assert_eq!(
        bad(Settings {
            reference: Reference::Smooth { window: 0.0 },
            ..Settings::default()
        }),
        Some(TrackError::Setting("reference"))
    );
    assert!(matches!(
        bad(Settings {
            speed_loop: SpeedLoopProfile::Lqi,
            ..Settings::default()
        }),
        Some(TrackError::Loop(_))
    ));
    let mut mpc = tracker(1.0);
    assert_eq!(
        mpc.step(&Observed::default(), PERIOD).err(),
        Some(TrackError::NoPath)
    );
}

// --- Forward and back (TODO 213) ---------------------------------------------------------

/// m/s: vehicle.yaml's max_reverse_speed.
const REVERSE: f64 = 0.5;

/// Ego both ways: the speed within its ramps (through 0 at a change of direction), the
/// steering within its rate, held below 0.05 m/s.
struct SignedEgo {
    speed: f64,
    steering: f64,
}

impl SignedEgo {
    fn step(&mut self, v: f64, steer: f64, dt: f64) -> (f64, f64) {
        let target = if v.abs() > 0.05 { steer } else { self.steering };
        let target = target.clamp(-LIMITS.max_steer, LIMITS.max_steer);
        let v = v.clamp(-REVERSE, 5.0);
        // Slowing (toward 0) at the brake's 2 m/s², speeding up at 1.
        let slowing = (v - self.speed) * self.speed.signum() < 0.0;
        let most = if slowing { 2.0 * dt } else { 1.0 * dt };
        self.speed += (v - self.speed).clamp(-most, most);
        let most = 0.6 * dt;
        self.steering += (target - self.steering).clamp(-most, most);
        (self.speed, self.steering)
    }
}

/// A geared run: every tick (t, x, y, yaw, speed, steer, cross track, speed asked,
/// stretch); and where and how fast the car was at each change of stretch.
#[derive(Default)]
struct GearedRun {
    rows: Vec<[f64; 9]>,
    changes: Vec<(f64, f64, f64)>,
    reached: bool,
}

/// Drive `poses` with its cusps as the node does: `Geared` on the pretend car (signed).
fn follow_geared(poses: &[(f64, f64, f64)], cruise: f64) -> GearedRun {
    let settings = Settings {
        cruise,
        ..Settings::default()
    };
    let mpc = MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker");
    let mut g = Geared::new(mpc, REVERSE, CuspRules::default());
    g.follow(poses).expect("a path");
    let car = ActuatorConfig {
        wheelbase: LIMITS.wheelbase,
        ..ActuatorConfig::default()
    };
    let mut lp = SpeedLoop::new(SpeedLoopProfile::Default.config());
    let mut ego = SignedEgo {
        speed: 0.0,
        steering: 0.0,
    };
    let mut state = CarState::default();
    let (gx, gy, gyaw) = g.goal().expect("a goal");
    let (mut t, mut steer, mut xy_done) = (0.0, 0.0, false);
    let mut run = GearedRun::default();
    while t < 120.0 {
        if g.advance(state.x, state.y, state.v, t) {
            run.changes.push((state.x, state.y, state.v));
        }
        if g.on_last() {
            xy_done |= (gx - state.x).hypot(gy - state.y) <= 1.0;
            if xy_done && wrap(gyaw - state.yaw).abs() <= 0.75 {
                run.reached = true;
                return run;
            }
        }
        let seen = Observed {
            x: state.x,
            y: state.y,
            yaw: state.yaw,
            v: state.v,
            steer,
        };
        let cmd = g.step(&seen, PERIOD).expect("a command");
        steer = cmd.steer;
        let cross = cmd.report.foot.map_or(0.0, |f| f.cross);
        let stretch = g.gears().map_or(0, |gs| gs.index()) as f64;
        run.rows.push([
            t, state.x, state.y, state.yaw, state.v, steer, cross, cmd.speed, stretch,
        ]);
        for _ in 0..(PERIOD / PHYSICS).round() as usize {
            let (v, d) = ego.step(cmd.speed, steer, PHYSICS);
            state = car
                .step(&state, CarCommand::speed(v, d), PHYSICS, Some(&mut lp))
                .expect("a step");
            t += PHYSICS;
        }
    }
    run
}

/// Backing up 8 m along -x: the poses face +x (the car's way), the path runs -x.
fn back_straight() -> Vec<(f64, f64, f64)> {
    (0..=80).map(|i| (-(i as f64) * 0.1, 0.0, 0.0)).collect()
}

/// 6 m east, a cusp, then backwards round a quarter circle of 5 m to the left (aav_track's
/// sim_car.forward_then_back): it ends 5 m behind the cusp and 5 m left, facing south.
fn forward_then_back() -> Vec<(f64, f64, f64)> {
    let (ahead, radius, step) = (6.0, 5.0, 0.1);
    let mut pts: Vec<_> = (0..=60).map(|i| (i as f64 * step, 0.0, 0.0)).collect();
    let n = (radius * PI / 2.0 / step) as usize;
    for i in 1..=n {
        let a = i as f64 * step / radius;
        pts.push((ahead - radius * a.sin(), radius - radius * a.cos(), -a));
    }
    pts
}

#[test]
fn it_backs_up_a_straight_line() {
    let run = follow_geared(&back_straight(), 1.0);
    assert!(run.reached);
    assert!(run.changes.is_empty());
    for r in &run.rows {
        assert!((-REVERSE - 1e-9..=0.0).contains(&r[7]), "asked {}", r[7]);
        assert!(
            r[4] >= -0.65,
            "the speed loop overshoots a little: {}",
            r[4]
        );
        assert!(r[6].abs() < 0.05, "{} m off the line", r[6]);
    }
}

#[test]
fn it_stops_at_the_cusp_then_backs_round_a_bend() {
    let run = follow_geared(&forward_then_back(), 1.0);
    assert!(run.reached, "the goal");
    // One change of gear, at the cusp (6, 0), standing.
    assert_eq!(run.changes.len(), 1);
    let (x, y, v) = run.changes[0];
    println!("at the cusp: ({x:.2}, {y:.2}) at {v:.3} m/s");
    assert!(
        (x - 6.0).hypot(y) < 0.3,
        "the gear changed at {x:.2}, {y:.2}"
    );
    assert!(v.abs() <= 0.05, "the gear changed at {v} m/s");
    let forward: Vec<_> = run.rows.iter().filter(|r| r[8] == 0.0).collect();
    let back: Vec<_> = run.rows.iter().filter(|r| r[8] == 1.0).collect();
    assert!(!forward.is_empty() && !back.is_empty());
    assert!(forward.iter().all(|r| r[7] >= 0.0) && back.iter().all(|r| r[7] <= 0.0));
    assert!(back.iter().all(|r| r[7] >= -REVERSE - 1e-9));
    // Never further past the cusp than the stretch's own stop allows.
    assert!(forward.iter().all(|r| r[1] < 6.3));
    // Close round the bend backwards (after the first quarter: it starts from a stop with
    // the wheels straight; ego holds them while it stands).
    let worst = back[back.len() / 4..]
        .iter()
        .map(|r| r[6].abs())
        .fold(0.0, f64::max);
    println!("backwards round the 5 m bend: {worst:.3} m off the path");
    assert!(worst < 0.25, "{worst} m off backwards");
}

#[test]
fn it_goes_forward_back_and_forward_again() {
    // A three-point turn's shape: 4 m east, 3 m back, 4 m east again.
    let mut p: Vec<_> = (0..=40).map(|i| (i as f64 * 0.1, 0.0, 0.0)).collect();
    p.extend((1..=30).map(|i| (4.0 - i as f64 * 0.1, 0.0, 0.0)));
    p.extend((1..=40).map(|i| (1.0 + i as f64 * 0.1, 0.0, 0.0)));
    let run = follow_geared(&p, 1.0);
    assert!(run.reached);
    assert_eq!(run.changes.len(), 2);
    for (&(x, _, v), cusp) in run.changes.iter().zip([4.0, 1.0]) {
        println!("cusp at {cusp} m: changed at {x:.2} m, {v:.3} m/s");
        assert!((x - cusp).abs() < 0.3 && v.abs() <= 0.05, "at {x}, {v} m/s");
    }
}

// --- Comfort: a calmer line and the sideways jerk (2 Dec) ---------------------------------
//
// The league's sway (tools/drive_metrics.py `sway()`): the sideways push (speed x turn rate)
// on the true track thinned to 0.1 s, less its 4 s moving average, RMS; and the left-right
// changes of the turn rate (beyond 0.03 rad/s) per 100 m.

/// `[(t, value)]`'s moving average, `width` s wide, full windows only (drive_metrics.smooth).
fn moving_average(series: &[(f64, f64)], width: f64) -> Vec<(f64, f64)> {
    let (Some(first), Some(last)) = (series.first(), series.last()) else {
        return Vec::new();
    };
    let half = width / 2.0 + 1e-9;
    series
        .iter()
        .filter(|(t, _)| t - half >= first.0 - 2e-9 && t + half <= last.0 + 2e-9)
        .map(|&(t, _)| {
            let window: Vec<_> = series
                .iter()
                .filter(|(u, _)| (u - t).abs() <= half)
                .collect();
            let n = window.len() as f64;
            (
                window.iter().map(|w| w.0).sum::<f64>() / n,
                window.iter().map(|w| w.1).sum::<f64>() / n,
            )
        })
        .collect()
}

/// The value of `[(t, value)]` at `t`, read between its two nearest samples.
fn value_at(series: &[(f64, f64)], t: f64) -> f64 {
    let i = series.partition_point(|s| s.0 < t);
    if i == 0 {
        return series[0].1;
    }
    if i == series.len() {
        return series[i - 1].1;
    }
    let (a, b) = (series[i - 1], series[i]);
    a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0)
}

/// How a drive rode: the league's numbers, on the pretend car's true track.
#[derive(Debug, Clone, Copy)]
struct Ride {
    /// m/s², RMS.
    sway: f64,
    /// Left-right changes per 100 m.
    flips: f64,
    /// m off the (raw) path at worst.
    worst: f64,
}

impl Run {
    fn ride(&self) -> Ride {
        let mut thinned: Vec<&[f64; 8]> = Vec::new();
        for r in &self.rows {
            if thinned.last().is_none_or(|l| r[0] - l[0] >= 0.1 - 1e-9) {
                thinned.push(r);
            }
        }
        let (mut push, mut turning) = (Vec::new(), Vec::new());
        for w in thinned.windows(2) {
            let (a, b) = (w[0], w[1]);
            let dt = b[0] - a[0];
            let rate = wrap(b[3] - a[3]) / dt;
            turning.push(rate);
            push.push((b[0], (b[1] - a[1]).hypot(b[2] - a[2]) / dt * rate));
        }
        let means = moving_average(&push, 4.0);
        let sway = (means
            .iter()
            .map(|&(t, m)| (value_at(&push, t) - m).powi(2))
            .sum::<f64>()
            / means.len() as f64)
            .sqrt();
        let metres: f64 = self
            .rows
            .windows(2)
            .map(|w| (w[1][1] - w[0][1]).hypot(w[1][2] - w[0][2]))
            .sum();
        let signs: Vec<bool> = turning
            .iter()
            .filter(|r| r.abs() >= 0.03)
            .map(|&r| r > 0.0)
            .collect();
        let flips = signs.windows(2).filter(|w| w[0] != w[1]).count() as f64;
        Ride {
            sway,
            flips: 100.0 * flips / metres,
            worst: self.worst_cross(),
        }
    }
}

/// Poses through `pts`, each heading toward the next (the last: from the one before).
fn with_headings(pts: &[(f64, f64)]) -> Vec<(f64, f64, f64)> {
    pts.iter()
        .enumerate()
        .map(|(i, &(x, y))| {
            let (a, b) = match pts.get(i + 1) {
                Some(&b) => ((x, y), b),
                None => (pts[i - 1], (x, y)),
            };
            (x, y, (b.1 - a.1).atan2(b.0 - a.0))
        })
        .collect()
}

/// A lattice's staircase on a straight road: 40 m, a step of a 0.1 m cell sideways (over
/// 0.3 m) every 2-4 m, left and right unevenly; a point every 0.05 m.
fn staircase() -> Vec<(f64, f64, f64)> {
    let steps = [
        (4.0, 0.1),
        (7.0, -0.1),
        (9.0, -0.1),
        (13.0, 0.1),
        (16.0, 0.1),
        (18.0, -0.1),
        (22.0, 0.1),
        (25.0, -0.1),
        (27.0, -0.1),
        (31.0, 0.1),
        (34.0, 0.1),
    ];
    let pts: Vec<(f64, f64)> = (0..=800)
        .map(|i| {
            let x = i as f64 * 0.05;
            let y = steps
                .iter()
                .map(|&(at, dy)| dy * ((x - at) / 0.3).clamp(0.0, 1.0))
                .sum();
            (x, y)
        })
        .collect();
    with_headings(&pts)
}

/// A real bend: 10 m on, a quarter turn left of 8 m, 15 m on; with a lattice's wiggle on
/// it, ±`wiggle` m sideways, a zigzag 2.5 m long (0: the clean bend).
fn bend(wiggle: f64) -> Vec<(f64, f64, f64)> {
    let r = 8.0;
    let quarter = PI / 2.0 * r;
    let n = ((25.0 + quarter) / 0.05) as usize;
    let pts: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let d = i as f64 * 0.05;
            let (x, y, h) = if d < 10.0 {
                (d, 0.0, 0.0)
            } else if d < 10.0 + quarter {
                let a = (d - 10.0) / r;
                (10.0 + r * a.sin(), r - r * a.cos(), a)
            } else {
                (10.0 + r, r + d - 10.0 - quarter, PI / 2.0)
            };
            let phase = (d / 2.5).fract();
            let off = wiggle * (4.0 * (phase - 0.5).abs() - 1.0);
            (x - off * h.sin(), y + off * h.cos())
        })
        .collect();
    with_headings(&pts)
}

fn calm(cruise: f64, reference: Reference, lateral_jerk: f64) -> MpcLag {
    let settings = Settings {
        cruise,
        reference,
        lateral_jerk,
        ..Settings::default()
    };
    MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker")
}

/// The smoothed line's window and the jerk weight: the one MPC's defaults since 3 Dec.
const SMOOTH: Reference = Reference::Smooth {
    window: mpc_lag::smooth::WINDOW,
};
const JERK: f64 = mpc_lag::tracker::LATERAL_JERK;

/// Raw, smooth, smooth + jerk on a lattice's staircase, a wiggly bend, a clean bend and
/// the U-turn, at 1 and 2 m/s; printed (`-- --nocapture`). `CALM_SWEEP=1` adds the other
/// windows and weights tried. The numbers are in the README.
#[test]
fn a_smoothed_line_and_the_jerk_cost_ride_calmer() {
    let mut options: Vec<(String, Reference, f64)> = vec![
        ("raw".to_owned(), Reference::Raw, 0.0),
        ("smooth".to_owned(), SMOOTH, 0.0),
        ("smooth+jerk".to_owned(), SMOOTH, JERK),
    ];
    if std::env::var("CALM_SWEEP").is_ok() {
        for w in [0.5, 1.0, 1.5, 3.0] {
            options.push((format!("smooth {w}"), Reference::Smooth { window: w }, 0.0));
        }
        for j in [0.001, 0.003, 0.01, 0.03, 0.1] {
            options.push((format!("jerk {j}"), Reference::Raw, j));
        }
        for j in [0.01, 0.1] {
            options.push((format!("smooth+jerk {j}"), SMOOTH, j));
        }
    }
    let paths = [
        ("staircase", staircase()),
        ("wiggly bend", bend(0.05)),
        ("clean bend", bend(0.0)),
        ("u-turn", uturn()),
    ];
    for cruise in [1.0, 2.0] {
        for (name, poses) in &paths {
            let rides: Vec<Ride> = options
                .iter()
                .map(|(label, reference, jerk)| {
                    let run = follow(calm(cruise, *reference, *jerk), poses, (0.0, 0.0, 0.0), 1.0);
                    let r = run.ride();
                    println!(
                        "{name:11} {cruise} m/s {label:15} sway {:.3} m/s², {:4.1} left-right /100 m, {:.3} m off at worst",
                        r.sway, r.flips, r.worst
                    );
                    assert!(run.reached, "{name} {label} at {cruise} m/s");
                    run.check_limits(cruise);
                    r
                })
                .collect();
            let (raw, smooth, both) = (rides[0], rides[1], rides[2]);
            // The small bends no longer steer: half the sway or less, fewer swings.
            if name.starts_with("staircase") || name.starts_with("wiggly") {
                assert!(
                    smooth.sway < 0.5 * raw.sway,
                    "{name}: {smooth:?} against {raw:?}"
                );
                assert!(smooth.flips <= raw.flips);
                assert!(both.sway <= smooth.sway + 1e-3, "{name}: {both:?}");
            }
            // Never calmer by leaving the path: within 0.12 m (the U-turn's tight 3.6 m
            // bends cut most: 0.15, and 0.22 with the jerk cost at 2 m/s).
            let (near, near_both) = if *name == "u-turn" {
                (0.15, 0.22)
            } else {
                (0.12, 0.12)
            };
            assert!(smooth.worst < near, "{name}: {smooth:?}");
            assert!(both.worst < near_both, "{name}: {both:?}");
            assert!(smooth.sway <= raw.sway && both.sway <= raw.sway, "{name}");
        }
    }
}

// --- The steering's deadband in the plan (3 Dec) -------------------------------------------

/// m off the path on average, the car's true track.
fn mean_cross(run: &Run) -> f64 {
    run.rows.iter().map(|r| r[6].abs()).sum::<f64>() / run.rows.len().max(1) as f64
}

/// A pretend car whose steering ignores a change under `band` rad (a worn linkage), followed
/// by the MPC told the deadband (vehicle.yaml's number) and not told (0): the told one
/// sways less and keeps closer. `-- --nocapture` prints the numbers (the README's table).
#[test]
fn told_the_steering_s_deadband_it_sways_less() {
    let paths = [
        ("staircase", staircase(), (0.0, 0.0, 0.0)),
        ("wiggly bend", bend(0.05), (0.0, 0.0, 0.0)),
        ("clean bend", bend(0.0), (0.0, 0.0, 0.0)),
        ("0.5 m off", straight(40.0), (0.0, 0.5, 0.0)),
    ];
    let (mut told_all, mut blind_all) = (0.0, 0.0);
    for band in [0.01, 0.02, 0.04] {
        let real = ActuatorConfig {
            wheelbase: LIMITS.wheelbase,
            steer_deadband: band,
            ..ActuatorConfig::default()
        };
        for cruise in [1.0, 2.0] {
            let (mut told_sum, mut blind_sum) = ((0.0, 0.0), (0.0, 0.0));
            for (name, poses, start) in &paths {
                let ride = |told: f64| {
                    let settings = Settings {
                        cruise,
                        ..Settings::default()
                    };
                    let model = ActuatorConfig {
                        steer_deadband: told,
                        ..real
                    };
                    let mpc = MpcLag::new(LIMITS, model, settings).expect("a tracker");
                    let run = follow_car(mpc, poses, *start, real, |_| None, |_, _| None);
                    assert!(
                        run.reached,
                        "{name} band {band} told {told} at {cruise} m/s"
                    );
                    run.check_limits(cruise);
                    (run.ride(), mean_cross(&run))
                };
                let (told, told_off) = ride(band);
                let (blind, blind_off) = ride(0.0);
                println!(
                    "band {band} {cruise} m/s {name:11} told: sway {:.3}, {:4.1} left-right /100 m, \
                     {told_off:.3} m off · not told: sway {:.3}, {:4.1}, {blind_off:.3} m",
                    told.sway, told.flips, blind.sway, blind.flips
                );
                told_sum = (told_sum.0 + told.sway, told_sum.1 + told_off);
                blind_sum = (blind_sum.0 + blind.sway, blind_sum.1 + blind_off);
            }
            println!(
                "band {band} {cruise} m/s, all paths: told sway {:.3}, {:.3} m off; not told {:.3}, {:.3} m",
                told_sum.0, told_sum.1, blind_sum.0, blind_sum.1
            );
            // Over the four paths: no more sway (3 % for rounding: on 64-bit ARM, band 0.02 at
            // 2 m/s came out 0.203 told vs 0.200 not told), and as close (within 5 mm a path on
            // average). Over every band and speed together, less sway (checked after the loop).
            assert!(
                told_sum.0 < blind_sum.0 * 1.03,
                "band {band} at {cruise} m/s: sway"
            );
            told_all += told_sum.0;
            blind_all += blind_sum.0;
            assert!(
                told_sum.1 < blind_sum.1 + 0.02,
                "band {band} at {cruise} m/s: off the path"
            );
        }
    }
    println!("every band and speed: told sway {told_all:.3}, not told {blind_all:.3}");
    assert!(told_all < blind_all, "sway over every band and speed");
}
