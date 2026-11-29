//! The data-driven tracker on a pretend car: the tracker at 10 Hz; ego's ramps and the
//! shared car model (vehicle.yaml's kinematic bicycle, its actuators' lags and the
//! spine's speed loop) at 100 Hz in between. No ROS.
//!
//! Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
//! team deliverable, and nothing in the stack turns it on.

use std::f64::consts::PI;
use std::time::Instant;

use car_model::{ActuatorConfig, CarState, Command as CarCommand, SpeedLoop, SpeedLoopProfile};
use data_mpc::{DataMpc, Limits, Mode, Observed, Settings};
use mpc_lag::Path;

const PERIOD: f64 = 0.1;
const PHYSICS: f64 = 0.01;
/// ego.yaml's steering rate, the tighter one.
const STEER_RATE: f64 = 0.6;

fn car() -> ActuatorConfig {
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../../bringup/aav_description/config/vehicle.yaml"
    );
    ActuatorConfig::from_vehicle_yaml(file).expect("vehicle.yaml")
}

fn limits(car: &ActuatorConfig) -> Limits {
    Limits {
        wheelbase: car.wheelbase,
        max_steer: car.max_steering,
        max_steer_rate: STEER_RATE,
    }
}

/// Ego as the pretend car sees it: the speed within its ramps, the steering within its
/// rate, held below 0.05 m/s.
struct Ego {
    speed: f64,
    steering: f64,
    max_steer: f64,
}

impl Ego {
    fn step(&mut self, v: f64, steer: f64, dt: f64) -> (f64, f64) {
        let target = if v.abs() > 0.05 { steer } else { self.steering };
        let target = target.clamp(-self.max_steer, self.max_steer);
        let dv = (v.max(0.0) - self.speed).clamp(-2.0 * dt, 1.0 * dt);
        self.speed += dv;
        let most = STEER_RATE * dt;
        self.steering += (target - self.steering).clamp(-most, most);
        (self.speed, self.steering)
    }
}

/// One tick's record.
#[derive(Debug, Clone, Copy)]
struct Tick {
    x: f64,
    v: f64,
    cross: f64,
    steer: f64,
    speed: f64,
    mode: Mode,
    fell_back: bool,
}

#[derive(Default)]
struct Run {
    ticks: Vec<Tick>,
    reached: bool,
    solve_ms: Vec<f64>,
}

impl Run {
    /// The worst |e_y| once DeePC first drove.
    fn worst_cross_predicting(&self) -> f64 {
        self.ticks
            .iter()
            .skip_while(|t| t.mode != Mode::Predicting)
            .map(|t| t.cross.abs())
            .fold(0.0, f64::max)
    }

    /// The share of the ticks DeePC drove, once it first did.
    fn predicting_share(&self) -> f64 {
        let after: Vec<_> = self
            .ticks
            .iter()
            .skip_while(|t| t.mode != Mode::Predicting)
            .collect();
        let n = after.iter().filter(|t| t.mode == Mode::Predicting).count();
        n as f64 / after.len().max(1) as f64
    }

    /// x where DeePC first drove.
    fn first_predicting_x(&self) -> Option<f64> {
        self.ticks
            .iter()
            .find(|t| t.mode == Mode::Predicting)
            .map(|t| t.x)
    }

    /// Every command within full lock, the rate, 0..cruise, and the ramps.
    fn check_limits(&self, lim: &Limits, settings: &Settings) {
        let (mut steer, mut speed) = (0.0, 0.0);
        let tol = 1e-9;
        for (k, t) in self.ticks.iter().enumerate() {
            assert!(t.steer.abs() <= lim.max_steer + tol, "{k}: {t:?}");
            assert!(
                (t.steer - steer).abs() <= lim.max_steer_rate * PERIOD + tol,
                "{k}: steer {} from {steer}",
                t.steer
            );
            assert!(
                (0.0..=settings.cruise + tol).contains(&t.speed),
                "{k}: {t:?}"
            );
            let dv = t.speed - speed;
            assert!(
                dv <= settings.accel * PERIOD + tol && -dv <= settings.decel * PERIOD + tol,
                "{k}: speed {} from {speed}",
                t.speed
            );
            steer = t.steer;
            speed = t.speed;
        }
    }
}

/// Drive the pretend car along `poses` from its start; `after(mpc, tick)` may change the
/// tracker as it goes. Stops at the goal (within 1 m), or after `seconds`.
fn follow(
    mpc: &mut DataMpc,
    poses: &[(f64, f64, f64)],
    seconds: f64,
    mut after: impl FnMut(&mut DataMpc, &Tick),
) -> Run {
    let car = car();
    let path = Path::new(poses).expect("a path");
    mpc.follow(path.clone());
    let mut lp = SpeedLoop::new(SpeedLoopProfile::Default.config());
    let mut ego = Ego {
        speed: 0.0,
        steering: 0.0,
        max_steer: car.max_steering,
    };
    let (x0, y0, yaw0) = poses[0];
    let mut state = CarState {
        x: x0,
        y: y0,
        yaw: yaw0,
        ..CarState::default()
    };
    let (gx, gy) = path.end();
    let mut run = Run::default();
    let mut t = 0.0;
    while t < seconds {
        if (gx - state.x).hypot(gy - state.y) <= 1.0 {
            run.reached = true;
            break;
        }
        let seen = Observed {
            x: state.x,
            y: state.y,
            yaw: state.yaw,
            v: state.v,
        };
        let started = Instant::now();
        let cmd = mpc.step(&seen).expect("a command");
        if cmd.report.mode == Mode::Predicting {
            run.solve_ms.push(started.elapsed().as_secs_f64() * 1000.0);
        }
        let tick = Tick {
            x: state.x,
            v: state.v,
            cross: cmd.report.cross,
            steer: cmd.steer,
            speed: cmd.speed,
            mode: cmd.report.mode,
            fell_back: cmd.report.fell_back,
        };
        run.ticks.push(tick);
        after(mpc, &tick);
        for _ in 0..(PERIOD / PHYSICS).round() as usize {
            let (v, d) = ego.step(cmd.speed, cmd.steer, PHYSICS);
            state = car
                .step(&state, CarCommand::speed(v, d), PHYSICS, Some(&mut lp))
                .expect("a step");
            t += PHYSICS;
        }
    }
    run
}

fn straight(from: (f64, f64), length: f64, pts: &mut Vec<(f64, f64, f64)>) {
    let n = (length / 0.1) as usize;
    pts.extend((0..n).map(|i| (from.0 + i as f64 * 0.1, from.1, 0.0)));
}

/// 40 m straight, a lane change of 3.5 m left over 25 m (a cosine), 30 m straight.
fn lane_change() -> Vec<(f64, f64, f64)> {
    let mut pts = Vec::new();
    straight((0.0, 0.0), 40.0, &mut pts);
    let (width, length) = (3.5, 25.0);
    for i in 0..(length / 0.1) as usize {
        let d = i as f64 * 0.1;
        let y = width / 2.0 * (1.0 - (PI * d / length).cos());
        let slope = width / 2.0 * PI / length * (PI * d / length).sin();
        pts.push((40.0 + d, y, slope.atan()));
    }
    straight((40.0 + length, width), 30.0, &mut pts);
    pts
}

/// 40 m straight, a left bend of radius 12 m through 90°, 25 m straight.
fn curve() -> Vec<(f64, f64, f64)> {
    let mut pts = Vec::new();
    straight((0.0, 0.0), 40.0, &mut pts);
    let radius = 12.0;
    for i in 0..(radius * PI / 2.0 / 0.1) as usize {
        let a = i as f64 * 0.1 / radius;
        pts.push((40.0 + radius * a.sin(), radius - radius * a.cos(), a));
    }
    for i in 0..250 {
        pts.push((40.0 + radius, radius + i as f64 * 0.1, PI / 2.0));
    }
    pts
}

fn settings() -> Settings {
    Settings {
        cruise: 2.5,
        ..Settings::default()
    }
}

fn report(name: &str, run: &Run) {
    let worst_ms = run.solve_ms.iter().copied().fold(0.0, f64::max);
    let mean_ms = run.solve_ms.iter().sum::<f64>() / run.solve_ms.len().max(1) as f64;
    println!(
        "{name}: reached {}, DeePC from x = {:.1} m, {:.0} % of the ticks after, worst e_y {:.3} m, \
         a QP {mean_ms:.1} ms mean, {worst_ms:.1} worst",
        run.reached,
        run.first_predicting_x().unwrap_or(f64::NAN),
        100.0 * run.predicting_share(),
        run.worst_cross_predicting()
    );
}

#[test]
fn a_lane_change_is_followed_closely_within_every_limit() {
    let car = car();
    let lim = limits(&car);
    let mut mpc = DataMpc::new(lim, settings()).unwrap();
    let run = follow(&mut mpc, &lane_change(), 120.0, |_, _| {});
    report("lane change", &run);
    assert!(run.reached);
    // It learned on the straight, before the lane change.
    assert!(run.first_predicting_x().is_some_and(|x| x < 40.0));
    assert!(run.predicting_share() > 0.9);
    assert!(run.worst_cross_predicting() < 0.25);
    assert!(!run.ticks.iter().any(|t| t.fell_back));
    run.check_limits(&lim, mpc.settings());
}

#[test]
fn a_bend_is_followed_closely_within_every_limit() {
    let car = car();
    let lim = limits(&car);
    let mut mpc = DataMpc::new(lim, settings()).unwrap();
    let run = follow(&mut mpc, &curve(), 120.0, |_, _| {});
    report("bend", &run);
    assert!(run.reached);
    assert!(run.first_predicting_x().is_some_and(|x| x < 40.0));
    assert!(run.predicting_share() > 0.9);
    assert!(run.worst_cross_predicting() < 0.25);
    assert!(!run.ticks.iter().any(|t| t.fell_back));
    run.check_limits(&lim, mpc.settings());
}

#[test]
fn without_the_dither_it_never_trusts_its_data() {
    // On a straight from the line, the plain feedback barely moves: the inputs are
    // nearly constant, so the rank check never passes and DeePC never drives.
    let car = car();
    let lim = limits(&car);
    let s = Settings {
        dither: [0.0, 0.0],
        ..settings()
    };
    let mut mpc = DataMpc::new(lim, s).unwrap();
    let mut pts = Vec::new();
    straight((0.0, 0.0), 60.0, &mut pts);
    let run = follow(&mut mpc, &pts, 60.0, |_, _| {});
    assert!(run.reached);
    assert!(run.ticks.iter().all(|t| t.mode == Mode::Learning));
    run.check_limits(&lim, mpc.settings());
}

#[test]
fn when_the_data_goes_poor_it_stops_then_learns_again() {
    // DeePC drives a long straight; then the dither is turned off. Its own smooth inputs
    // soon fill the window, the rank check fails, and the car is stopped safely.
    let car = car();
    let lim = limits(&car);
    let mut mpc = DataMpc::new(lim, settings()).unwrap();
    let mut pts = Vec::new();
    straight((0.0, 0.0), 400.0, &mut pts);
    let mut quiet = false;
    let mut stood = false;
    let mut learning_again = false;
    let run = follow(&mut mpc, &pts, 150.0, |mpc, tick| {
        if tick.mode == Mode::Predicting && !quiet {
            quiet = true;
            mpc.set_dither([0.0, 0.0]);
        }
        let stopped_before = stood;
        stood |= tick.v < 0.05 && quiet && tick.x > 5.0;
        learning_again |= stopped_before && tick.mode == Mode::Learning;
    });
    assert!(quiet, "DeePC never drove");
    let fell = run.ticks.iter().position(|t| t.fell_back);
    let fell = fell.expect("the rank check never tripped");
    assert_eq!(run.ticks.iter().filter(|t| t.fell_back).count(), 1);
    // From there: the steering held, the set speed down at decel to 0, the car standing.
    let stop: Vec<_> = run.ticks[fell..]
        .iter()
        .take_while(|t| t.mode == Mode::Stopping)
        .collect();
    assert!(stop.len() > 3);
    assert!(stop.windows(2).all(|w| w[1].steer == w[0].steer));
    assert!(stop.windows(2).all(|w| w[1].speed <= w[0].speed));
    assert!(stood && learning_again);
    run.check_limits(&lim, mpc.settings());
}
