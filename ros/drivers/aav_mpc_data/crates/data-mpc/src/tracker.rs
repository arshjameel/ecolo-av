//! The data-driven tracker: it learns the car from its own driving, then plans with DeePC;
//! when the data stops being rich enough, it stops the car.
//!
//! Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
//! team deliverable, and nothing in the stack turns it on.
//!
//! ```text
//!            data rich (rank check)               data poor
//!   Learning ──────────────────────▶ Predicting ────────────▶ Stopping
//!      ▲  ◀────────────────────────     │                       │
//!      │   a fresh stretch is shorter   │                       │ stood still:
//!      │   than `past` (slow, replan)   │                       │ the data is forgotten
//!      └────────────────────────────────┴───────────────────────┘
//! ```
//!
//! | Mode | Steering | Speed |
//! |---|---|---|
//! | Learning | the bend's own, less `k_y e_y + k_h e_h` (a plain feedback), plus a small random dither | toward `learn_speed` (or the path's limit, if lower), plus a dither |
//! | Predicting | DeePC's first input, plus the dither | DeePC's first acceleration, plus the dither |
//! | Stopping | held where it was | down at `decel` to 0 |
//!
//! The dither (a pseudo-random binary sequence, as Coulson et al. excite their data) keeps
//! the inputs persistently exciting while the tracker drives smoothly: without it, data
//! taken in closed loop on a straight road soon loses rank. Every command is clipped to
//! full lock, the steering rate, the ramps and `0..cruise` after the dither, so the
//! bounds always hold.
//!
//! **Why a stop, not "hold the last command"**, when the rank check fails: with poor data
//! there is no model to say what a held command does next; on a bend, holding it drifts
//! the car off the road. A stop at `decel` with the steering held is safe whatever the
//! data says, and once the car stands the tracker starts learning again from fresh data.

use std::fmt;
use std::time::Instant;

use mpc_lag::path::{wrap, Path};

use crate::data::{Excitation, Recorder, Sample};
use crate::deepc::{Deepc, DeepcError, Horizon, Problem, Weights};

/// m along the path the foot is searched ahead of the last.
const SEARCH: f64 = 10.0;
/// m/s: below this the car stands (the stop is over).
const STANDING: f64 = 0.05;
/// m/s: the slowest the path's speed limit asks before the goal.
const CREEP: f64 = 0.3;
/// m ahead the speed limit looks for bends and the goal, and its step.
const LOOK_AHEAD: f64 = 15.0;
const LOOK_STEP: f64 = 0.5;

/// The steering's limits (vehicle.yaml; the tighter of ego's rate and the motor's).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// m.
    pub wheelbase: f64,
    /// rad, full lock either side.
    pub max_steer: f64,
    /// rad/s.
    pub max_steer_rate: f64,
}

/// The tracker's settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// s a sample (and a step): the data's rate.
    pub period: f64,
    /// m/s: the most it plans.
    pub cruise: f64,
    /// m/s²: how fast the set speed may rise (the velocity smoother's).
    pub accel: f64,
    /// m/s²: how fast it may fall.
    pub decel: f64,
    /// m/s² sideways: slow for a bend.
    pub lateral_accel: f64,
    /// T_ini and N.
    pub horizon: Horizon,
    /// n: the most states the car is taken to have (its lags included); the rank check
    /// is at depth `horizon.length() + order`, as Willems' lemma asks.
    pub order: usize,
    /// Samples kept (the sliding window).
    pub window: usize,
    /// The cost.
    pub weights: Weights,
    /// The rank check's smallest pivot share (`Excitation::ratio`).
    pub min_excitation: f64,
    /// The dither's size: rad on the steering, m/s² on the acceleration.
    pub dither: [f64; 2],
    /// m/s while learning.
    pub learn_speed: f64,
    /// The learning law's gains: rad per m off the path, rad per rad of heading.
    pub learn_gains: [f64; 2],
    /// m/s: slower than this, no sample is kept (the car isn't the same system standing).
    pub record_speed: f64,
    /// A new path that moves e_y by more than this (m) or e_heading by more than
    /// `split_jump[1]` (rad) starts a new stretch: the jump wasn't the car's doing.
    pub split_jump: [f64; 2],
    /// The QP's interior-point iterations at most.
    pub max_iter: u32,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            period: 0.1,
            cruise: 1.0,
            accel: 1.0,
            decel: 1.0,
            lateral_accel: 1.0,
            horizon: Horizon {
                past: 5,
                future: 15,
            },
            order: 5,
            window: 120,
            weights: Weights::default(),
            min_excitation: 1.0e-4,
            dither: [0.02, 0.2],
            learn_speed: 1.5,
            learn_gains: [0.3, 1.0],
            record_speed: 0.3,
            split_jump: [0.1, 0.05],
            max_iter: 50,
        }
    }
}

impl Settings {
    /// Every number in its range.
    #[must_use]
    pub fn valid(&self) -> bool {
        let positive = [
            self.period,
            self.accel,
            self.decel,
            self.lateral_accel,
            self.learn_speed,
        ];
        let w = &self.weights;
        positive.iter().all(|v| v.is_finite() && *v > 0.0)
            && self.cruise.is_finite()
            && self.cruise >= 0.0
            && self.horizon.past > 0
            && self.horizon.future > 0
            && self.window > self.horizon.length() + self.order
            && self.max_iter > 0
            && (0.0..1.0).contains(&self.min_excitation)
            && self.dither.iter().all(|d| d.is_finite() && *d >= 0.0)
            && self.learn_gains.iter().all(|g| g.is_finite() && *g >= 0.0)
            && self.record_speed >= 0.0
            && self.split_jump.iter().all(|j| *j > 0.0)
            && w.q.iter().chain(&w.r).all(|v| v.is_finite() && *v >= 0.0)
            && w.r_rate >= 0.0
            && w.terminal >= 0.0
            && w.lambda_g > 0.0
            && w.lambda_y > 0.0
    }
}

/// What the tracker is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Not enough data yet: a plain feedback drives, slowly, and the data is recorded.
    Learning,
    /// DeePC drives.
    Predicting,
    /// The data went poor while predicting: the safe stop.
    Stopping,
}

impl Mode {
    /// Its name on the status topic.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Mode::Learning => "learning",
            Mode::Predicting => "predicting",
            Mode::Stopping => "stopping",
        }
    }
}

/// What the car is doing now, in the path's frame (odom).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Observed {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad.
    pub yaw: f64,
    /// m/s, + forward.
    pub v: f64,
}

/// How the step went, for the status topic.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Report {
    /// The mode it drove in.
    pub mode: Mode,
    /// The mode changed this step to Stopping: the data went poor (warn once).
    pub fell_back: bool,
    /// The rank check.
    pub excitation: Excitation,
    /// Samples kept.
    pub samples: usize,
    /// m off the path (+ left), rad of heading error.
    pub cross: f64,
    /// rad.
    pub heading: f64,
    /// m/s: the path's speed limit here.
    pub speed_ref: f64,
    /// rad: the bend's own steering here.
    pub feed_forward: f64,
    /// Predicting: the QP's time (ms), iterations, whether it converged, |sigma|, and
    /// the e_y the data predicts at the horizon's end.
    pub solve_ms: f64,
    /// The QP's iterations (0 when not predicting).
    pub iterations: usize,
    /// The QP converged (true when not predicting).
    pub solved: bool,
    /// |sigma|: the past outputs missed by (0 when not predicting).
    pub slack: f64,
    /// m: e_y at the horizon's end, as the data predicts it (nan when not predicting).
    pub predicted_cross: f64,
}

/// What to send.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command {
    /// rad, + left.
    pub steer: f64,
    /// m/s: the set speed.
    pub speed: f64,
    /// How it was made.
    pub report: Report,
}

/// Why the tracker can't run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackError {
    /// A setting out of its range (`Settings::valid`), or the limits.
    BadSettings,
    /// No path to follow.
    NoPath,
    /// An observation that is not a number.
    NotANumber,
    /// The DeePC problem.
    Deepc(DeepcError),
}

impl fmt::Display for TrackError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TrackError::BadSettings => f.write_str("a setting or limit out of its range"),
            TrackError::NoPath => f.write_str("no path"),
            TrackError::NotANumber => f.write_str("an observation is not a number"),
            TrackError::Deepc(e) => write!(f, "DeePC: {e}"),
        }
    }
}

impl std::error::Error for TrackError {}

impl From<DeepcError> for TrackError {
    fn from(e: DeepcError) -> Self {
        TrackError::Deepc(e)
    }
}

/// The data-driven tracker.
#[derive(Debug, Clone)]
pub struct DataMpc {
    limits: Limits,
    settings: Settings,
    path: Option<Path>,
    hint: usize,
    replanned: bool,
    recorder: Recorder,
    /// The input sent last, waiting for the output it leads to.
    pending: Option<[f64; 2]>,
    /// The outputs measured last, on the path then.
    last_y: Option<[f64; 3]>,
    steer: f64,
    set_speed: Option<f64>,
    mode: Mode,
    seed: u64,
}

impl DataMpc {
    /// A tracker with no data and no path.
    ///
    /// # Errors
    ///
    /// [`TrackError::BadSettings`] for settings or limits out of range.
    pub fn new(limits: Limits, settings: Settings) -> Result<Self, TrackError> {
        let ok = [limits.wheelbase, limits.max_steer, limits.max_steer_rate]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0);
        if !(ok && settings.valid()) {
            return Err(TrackError::BadSettings);
        }
        Ok(DataMpc {
            limits,
            settings,
            path: None,
            hint: 0,
            replanned: false,
            recorder: Recorder::new(settings.window),
            pending: None,
            last_y: None,
            steer: 0.0,
            set_speed: None,
            mode: Mode::Learning,
            seed: 0x9e37_79b9_7f4a_7c15,
        })
    }

    /// The settings.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// What it is doing.
    #[must_use]
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// The path being followed.
    #[must_use]
    pub fn path(&self) -> Option<&Path> {
        self.path.as_ref()
    }

    /// The data kept.
    #[must_use]
    pub fn recorder(&self) -> &Recorder {
        &self.recorder
    }

    /// The dither's size (rad, m/s²): for experiments, such as the rank check's test.
    pub fn set_dither(&mut self, dither: [f64; 2]) {
        if dither.iter().all(|d| d.is_finite() && *d >= 0.0) {
            self.settings.dither = dither;
        }
    }

    /// The path to follow from now on (a replan replaces the last without a stop).
    pub fn follow(&mut self, path: Path) {
        self.replanned = self.path.is_some();
        self.path = Some(path);
        self.hint = 0;
    }

    /// The path, moved by `f` (x, y, yaw), as the held map -> odom moves.
    pub fn move_path(&mut self, f: impl Fn(f64, f64, f64) -> (f64, f64, f64)) {
        if let Some(path) = self.path.as_ref() {
            self.path = Some(path.moved(f));
        }
    }

    /// A new drive after a stand: a new stretch of data (the old stretches are kept),
    /// the set speed taken again from the car.
    pub fn forget(&mut self) {
        if self.mode == Mode::Stopping {
            self.recorder.clear();
        }
        self.recorder.split();
        self.mode = Mode::Learning;
        self.pending = None;
        self.last_y = None;
        self.set_speed = None;
        self.replanned = false;
    }

    /// m from the car's foot to the path's end, or `None` without a path.
    #[must_use]
    pub fn left(&self, x: f64, y: f64) -> Option<f64> {
        let path = self.path.as_ref()?;
        Some(path.left(path.project((x, y), self.hint, SEARCH).s))
    }

    /// The path's speed limit at `s`: cruise, slower for the bends ahead (so it can brake
    /// to each at `decel`), and to the goal at half `decel` (at least `CREEP` before it).
    fn speed_limit(&self, path: &Path, s: f64) -> f64 {
        let st = &self.settings;
        let bend = |at: f64| {
            let k = path.curvature_at(at).abs();
            if k > 1e-6 {
                (st.lateral_accel / k).sqrt().min(st.cruise)
            } else {
                st.cruise
            }
        };
        let steps = (LOOK_AHEAD / LOOK_STEP) as usize;
        let bends = (0..=steps)
            .map(|i| {
                let d = i as f64 * LOOK_STEP;
                (bend(s + d).powi(2) + 2.0 * st.decel * d).sqrt()
            })
            .fold(st.cruise, f64::min);
        let left = path.left(s).max(0.0);
        let goal = (st.decel * left)
            .sqrt()
            .max(if left > 0.0 { CREEP } else { 0.0 });
        bends.min(goal).min(st.cruise)
    }

    /// rad: the bend's own steering at `s`.
    fn feed_forward(&self, path: &Path, s: f64) -> f64 {
        (self.limits.wheelbase * path.curvature_at(s)).atan()
    }

    /// ±1, pseudo-random (xorshift).
    fn coin(&mut self) -> f64 {
        self.seed ^= self.seed << 13;
        self.seed ^= self.seed >> 7;
        self.seed ^= self.seed << 17;
        if self.seed & (1 << 32) == 0 {
            -1.0
        } else {
            1.0
        }
    }

    /// One step: record what the last command led to, pick the mode, and command.
    ///
    /// # Errors
    ///
    /// [`TrackError::NoPath`] before [`DataMpc::follow`]; [`TrackError::NotANumber`] for
    /// a bad observation; [`TrackError::Deepc`] if the QP can't be built or solved.
    pub fn step(&mut self, seen: &Observed) -> Result<Command, TrackError> {
        if ![seen.x, seen.y, seen.yaw, seen.v]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(TrackError::NotANumber);
        }
        let path = self.path.clone().ok_or(TrackError::NoPath)?;
        let st = self.settings;
        let foot = path.project((seen.x, seen.y), self.hint, SEARCH);
        self.hint = foot.index;
        let y = [foot.cross, wrap(seen.yaw - foot.heading), seen.v];

        // A replan that moved the errors: not the car's doing, so a new stretch.
        if std::mem::take(&mut self.replanned) {
            if let Some(last) = self.last_y {
                if (y[0] - last[0]).abs() > st.split_jump[0]
                    || wrap(y[1] - last[1]).abs() > st.split_jump[1]
                {
                    self.recorder.split();
                    self.pending = None;
                }
            }
        }
        self.last_y = Some(y);
        match self.pending.take() {
            Some(u) if seen.v >= st.record_speed => self.recorder.push(Sample { u, y }),
            _ => self.recorder.split(),
        }

        let length = st.horizon.length();
        let excitation = self.recorder.excitation(length + st.order);
        let rich = excitation.rich(st.min_excitation);
        let fresh = self.recorder.current() >= st.horizon.past;
        let before = self.mode;
        self.mode = match self.mode {
            Mode::Stopping if seen.v.abs() < STANDING => {
                self.recorder.clear();
                Mode::Learning
            }
            Mode::Stopping => Mode::Stopping,
            Mode::Predicting if !rich => Mode::Stopping,
            _ if rich && fresh => Mode::Predicting,
            _ => Mode::Learning,
        };
        let fell_back = self.mode == Mode::Stopping && before == Mode::Predicting;

        let set_speed = *self.set_speed.get_or_insert(seen.v.clamp(0.0, st.cruise));
        let ff = self.feed_forward(&path, foot.s);
        let speed_ref = self.speed_limit(&path, foot.s);
        let mut report = Report {
            mode: self.mode,
            fell_back,
            excitation,
            samples: self.recorder.len(),
            cross: y[0],
            heading: y[1],
            speed_ref,
            feed_forward: ff,
            solve_ms: 0.0,
            iterations: 0,
            solved: true,
            slack: 0.0,
            predicted_cross: f64::NAN,
        };
        let (steer, accel) = match self.mode {
            Mode::Learning => {
                let [ky, kh] = st.learn_gains;
                let steer = ff - ky * y[0] - kh * y[1];
                let target = speed_ref.min(st.learn_speed);
                let accel = (target - set_speed) / st.period;
                (
                    steer + st.dither[0] * self.coin(),
                    accel + st.dither[1] * self.coin(),
                )
            }
            Mode::Stopping => (self.steer, -st.decel),
            Mode::Predicting => {
                let (steer, accel) = self.predict(&path, foot.s, set_speed, &mut report)?;
                (
                    steer + st.dither[0] * self.coin(),
                    accel + st.dither[1] * self.coin(),
                )
            }
        };

        // Every bound, after the dither: the steering's rate and full lock, the ramps,
        // 0..cruise.
        let step = self.limits.max_steer_rate * st.period;
        let max = self.limits.max_steer;
        let steer = steer
            .clamp(self.steer - step, self.steer + step)
            .clamp(-max, max);
        let accel = accel.clamp(-st.decel, st.accel);
        let speed = (set_speed + accel * st.period).clamp(0.0, st.cruise);
        let accel = (speed - set_speed) / st.period;
        self.pending = Some([steer - ff, accel]);
        self.steer = steer;
        self.set_speed = Some(speed);
        Ok(Command {
            steer,
            speed,
            report,
        })
    }

    /// DeePC's first input (absolute steering, acceleration).
    fn predict(
        &mut self,
        path: &Path,
        s: f64,
        set_speed: f64,
        report: &mut Report,
    ) -> Result<(f64, f64), TrackError> {
        let st = self.settings;
        let Horizon { past, future } = st.horizon;
        let windows = self.recorder.windows(past + future);
        let latest = self.recorder.latest(past).ok_or(TrackError::NoPath)?;
        // Along the path at the speed limit: the reference outputs (one sample after each
        // input) and the bend's steering at each input.
        let (mut at, mut feed, mut reference) = (s, Vec::new(), Vec::new());
        for _ in 0..future {
            feed.push(self.feed_forward(path, at));
            at += self.speed_limit(path, at).max(CREEP) * st.period;
            reference.push([0.0, 0.0, self.speed_limit(path, at)]);
        }
        let deepc = Deepc::new(windows, st.horizon, st.weights)?;
        let problem = Problem {
            past: &latest,
            reference: &reference,
            feed_forward: &feed,
            last_steer: self.steer,
            set_speed,
            max_steer: self.limits.max_steer,
            steer_step: self.limits.max_steer_rate * st.period,
            accel: st.accel,
            decel: st.decel,
            cruise: st.cruise,
            period: st.period,
        };
        let started = Instant::now();
        let plan = deepc.solve(&problem, st.max_iter)?;
        report.solve_ms = started.elapsed().as_secs_f64() * 1000.0;
        report.iterations = plan.iterations;
        report.solved = plan.solved;
        report.slack = plan.slack;
        report.predicted_cross = plan.y[future - 1][0];
        let [u_steer, u_accel] = plan.u[0];
        Ok((u_steer + feed[0], u_accel))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: Limits = Limits {
        wheelbase: 1.561,
        max_steer: 0.5,
        max_steer_rate: 0.6,
    };

    fn line() -> Path {
        let poses: Vec<_> = (0..300).map(|i| (i as f64 * 0.1, 0.0, 0.0)).collect();
        Path::new(&poses).unwrap()
    }

    #[test]
    fn bad_settings_are_refused() {
        let s = Settings {
            window: 10,
            ..Settings::default()
        };
        assert_eq!(
            DataMpc::new(LIMITS, s).unwrap_err(),
            TrackError::BadSettings
        );
        let l = Limits {
            max_steer: 0.0,
            ..LIMITS
        };
        assert!(DataMpc::new(l, Settings::default()).is_err());
    }

    #[test]
    fn it_needs_a_path_and_numbers() {
        let mut mpc = DataMpc::new(LIMITS, Settings::default()).unwrap();
        assert_eq!(
            mpc.step(&Observed::default()).unwrap_err(),
            TrackError::NoPath
        );
        mpc.follow(line());
        let bad = Observed {
            v: f64::NAN,
            ..Observed::default()
        };
        assert_eq!(mpc.step(&bad).unwrap_err(), TrackError::NotANumber);
    }

    #[test]
    fn it_starts_learning_and_keeps_its_ramps() {
        let mut mpc = DataMpc::new(LIMITS, Settings::default()).unwrap();
        mpc.follow(line());
        let mut last = 0.0;
        for _ in 0..10 {
            let cmd = mpc.step(&Observed::default()).unwrap();
            assert_eq!(cmd.report.mode, Mode::Learning);
            assert!(cmd.speed - last <= 1.0 * 0.1 + 1e-12);
            assert!(cmd.steer.abs() <= 0.06 * 10.0);
            last = cmd.speed;
        }
        // Standing: nothing recorded.
        assert!(mpc.recorder().is_empty());
    }

    #[test]
    fn the_speed_limit_slows_for_the_goal() {
        let mpc = DataMpc::new(
            LIMITS,
            Settings {
                cruise: 3.0,
                ..Settings::default()
            },
        )
        .unwrap();
        let path = line();
        assert!((mpc.speed_limit(&path, 0.0) - 3.0).abs() < 1e-9);
        assert!(mpc.speed_limit(&path, 29.0) < 1.01);
        assert!(mpc.speed_limit(&path, 29.8) >= CREEP);
    }
}
