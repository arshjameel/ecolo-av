//! A straight line, held, without ROS (Ben, 29 Nov: "we want stable straight lines").
//!
//! ```sh
//! cargo run --release -p mppi-lag --example straight                 # 1, 2, 3 m/s, a table
//! SPEED=3 Y0=0.5 TRACE=1 cargo run --release -p mppi-lag --example straight
//! ```
//!
//! The plan is 105 m east along y = 0, a pose every `STEP` m (0.25, the lattice's), never
//! replanned. The car starts standing still `Y0` m left of it (0.3). The car is ego plus
//! the lag model (vehicle.yaml's guesses), stepped every 0.01 s; MPPI ticks at 20 Hz with
//! the node's 2000 samples and the launch file's window (2.8 s at the top speed, and a
//! fifth more).
//!
//! | Column | What |
//! |---|---|
//! | off @10..@60 m | the car's side offset from the line (m, + left) as it passes x |
//! | rms, worst | off the line after the first 10 m |
//! | asked - wheels | the mean steering asked less the wheels' (rad): a steady bias shows here |
//!
//! Switches: `SPEED` (all three), `Y0`, `SEEDS` (2), `TRACE` (one line a metre),
//! `STEER_OFFSET` (rad: the car's wheels when told straight; the model is not told),
//! and the critics' `ALIGN_W`, `FOLLOW_W`, `ALIGN_OFFSET`, `FOLLOW_OFFSET`, `ALIGN_POWER`.

use mppi_lag::{
    CarModel, Command, Critic, Driven, Ego, Follower, FollowerSettings, GlobalPath, LagModel,
    Observation, Pose, Settings, Tick,
};

const PERIOD: f64 = 0.05;
const PHYSICS: f64 = 0.01;
const STEP: f64 = 0.25;
const LENGTH: f64 = 105.0;

fn env(name: &str) -> Option<f64> {
    std::env::var(name).ok().and_then(|v| v.parse().ok())
}

fn critics() -> Vec<Critic> {
    mppi_lag::critics::NAMES
        .iter()
        .filter_map(|n| Critic::by_name(n))
        .map(|c| match c {
            Critic::GoalAngle(mut g) => {
                g.threshold = 2.5;
                Critic::GoalAngle(g)
            }
            Critic::PathAlign(mut p) => {
                p.use_path_orientations = true;
                if let Some(w) = env("ALIGN_W") {
                    p.weight = w;
                }
                if let Some(o) = env("ALIGN_OFFSET") {
                    p.offset_from_furthest = o as usize;
                }
                if let Some(o) = env("ALIGN_POWER") {
                    p.power = o as u32;
                }
                Critic::PathAlign(p)
            }
            Critic::PathFollow(mut p) => {
                if let Some(w) = env("FOLLOW_W") {
                    p.weight = w;
                }
                if let Some(o) = env("FOLLOW_OFFSET") {
                    p.offset_from_furthest = o as usize;
                }
                Critic::PathFollow(p)
            }
            other => other,
        })
        .collect()
}

struct Result {
    at: Vec<f64>,
    rms: f64,
    worst: f64,
    bias: f64,
}

fn run(speed: f64, y0: f64, seed: u64, trace: bool) -> Result {
    let ego = Ego::default();
    let model = LagModel::default();
    let mut truth = model;
    truth.actuators.steer_offset = env("STEER_OFFSET").unwrap_or(0.0);
    let plant = Driven { ego, car: truth };
    let mppi = Settings {
        batch_size: 2000,
        vx_max: speed,
        steer_gamma: env("STEER_GAMMA"),
        seed,
        threads: 4,
        ..Settings::default()
    };
    let prune = (56.0 * 0.05 * speed * 1.2_f64).max(3.0);
    let mut follower = Follower::new(
        model,
        ego,
        mppi,
        critics(),
        FollowerSettings {
            prune_distance: prune,
            ..FollowerSettings::default()
        },
        Vec::new(),
    );
    let n = (LENGTH / STEP) as usize;
    let poses: Vec<Pose> = (0..=n)
        .map(|i| Pose::new(i as f64 * STEP, 0.0, 0.0))
        .collect();
    let path = GlobalPath::new(poses).expect("a path");
    let mut car = plant.at_rest(Pose::new(0.0, y0, 0.0), 0.0);
    let mut command = Command::default();
    let (mut t, mut first) = (0.0, true);
    let marks = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0];
    let mut at = vec![f64::NAN; marks.len()];
    let (mut offs, mut bias) = (Vec::new(), Vec::new());
    let mut next_trace = 0.0;
    while t < 200.0 {
        follower.observe(&Observation {
            pose: plant.pose(&car),
            speed: plant.speed(&car),
            steering: Some(plant.steering(&car)),
            throttle: Some(car.car.throttle),
            brake: Some(car.car.brake),
        });
        if first {
            follower.follow(path.clone(), false);
            first = false;
        }
        match follower.tick(t, None) {
            Some(Tick::Drive(r)) => command = r.command,
            Some(Tick::Done(_)) => break,
            None => {}
        }
        for _ in 0..(PERIOD / PHYSICS).round() as usize {
            plant.step(&mut car, command, PHYSICS);
        }
        t += PERIOD;
        let now = plant.pose(&car);
        for (m, slot) in marks.iter().zip(at.iter_mut()) {
            if slot.is_nan() && now.x >= *m {
                *slot = now.y;
            }
        }
        if now.x > 10.0 && now.x < LENGTH - 5.0 {
            offs.push(now.y);
            bias.push(command.steer - plant.steering(&car));
        }
        if trace && now.x >= next_trace {
            println!(
                "x {:6.1}  y {:+.3}  yaw {:+.4}  asked {:+.4}  wheels {:+.4}  v {:.2}",
                now.x,
                now.y,
                now.yaw,
                command.steer,
                plant.steering(&car),
                plant.speed(&car)
            );
            next_trace += 1.0;
        }
    }
    let k = offs.len().max(1) as f64;
    Result {
        at,
        rms: (offs.iter().map(|y| y * y).sum::<f64>() / k).sqrt(),
        worst: offs.iter().fold(0.0_f64, |a, y| a.max(y.abs())),
        bias: bias.iter().sum::<f64>() / bias.len().max(1) as f64,
    }
}

fn main() {
    let speeds: Vec<f64> = env("SPEED").map_or(vec![1.0, 2.0, 3.0], |s| vec![s]);
    let y0 = env("Y0").unwrap_or(0.3);
    let seeds = env("SEEDS").unwrap_or(2.0) as u64;
    let trace = std::env::var("TRACE").is_ok();
    println!(
        "{:>4} {:>4} | {:>6} {:>6} {:>6} {:>6} {:>6} {:>6} | {:>5} {:>5} | asked-wheels",
        "m/s", "seed", "@10", "@20", "@30", "@40", "@50", "@60", "rms", "worst"
    );
    for &speed in &speeds {
        for seed in 0..seeds {
            let r = run(speed, y0, 7 + seed, trace);
            let at: Vec<String> = r.at.iter().map(|y| format!("{y:+6.2}")).collect();
            println!(
                "{speed:4.1} {seed:4} | {} | {:5.2} {:5.2} | {:+.4}",
                at.join(" "),
                r.rms,
                r.worst,
                r.bias
            );
        }
    }
}
