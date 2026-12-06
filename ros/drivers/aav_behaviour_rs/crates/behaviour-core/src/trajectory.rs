//! The trajectory: the road ahead with a *planned* speed, acceleration and time at each
//! point (the trajectories design, step 1: `docs/designs/2026-11-30_trajectories.md`, 3.1).
//!
//! ```text
//!  the road ahead's limits   1.0  1.0  1.0  0.6  0.3  0.0 ║ END
//!  the curve's cap           ∞    ∞    0.8  ∞    ∞    ∞   ║
//!  forward pass (speed up)   0.4  0.7  0.8  0.8  0.8  ... ║  from the car's speed now
//!  backward pass (slow down) 1.0  0.9  0.8  0.6  0.3  0.0 ║  so every limit is met in time
//!  planned speed = both      0.4  0.7  0.8  0.6  0.3  0.0 ║  then accel and time from it
//! ```
//!
//! **The method** is the classic forward-backward pass of a speed profile along a fixed
//! path: the "jerk-free" baseline of Autoware's `motion_velocity_smoother`, and the
//! time-optimal profile under acceleration limits (Lipp and Boyd, "Minimum-time speed
//! optimisation over a fixed path", 2014, solve it exactly as a convex problem). Ideas only;
//! credited in `docs/acknowledgements.md`.
//!
//! | Choice | Why |
//! |---|---|
//! | forward only | the road ahead is forward only; a reversing car's trajectory starts at 0 m/s |
//! | the arrays end at the first stop (the point where the speed reaches 0 and stays) | every time is finite; the points past a stop are never reached |
//! | curvature from the heading's change between neighbours | the road ahead has no curvature of its own; two segments smooth one corner |
//! | jerk: none, or `max_jerk` ([`Limits::with_jerk`], 2 Dec) | none is the baseline; with it, [`jerk`]'s S-curves: the push builds and eases at `max_jerk` (Ben asked for comfort, 1 Dec) |
//! | already too fast for a limit: slow at `max_deceleration`, never a jump | the car can't do better; the guard (ego, the stop zone) still holds it |
//! | a stop that comes too close for the jerk limit: the full brake wins | a jerk limit never makes the car stop later |
//! | the stop where it is: a point at the road ahead's `end` (3 Dec), or as soon as `max_deceleration` lets a car already too close stop | the limits reach 0 only at the next point, up to 0.5 m past the stop; planned again every 0.1 s, that stop slid ahead of a creeping car (TODO 3.1a) |
//! | a cusp (the line turns back, over 90° between neighbours) is a stop, and the arrays end there | the car stands to change gear; past it the line runs back over itself |
//! | the car backing along the line (its heading over 90° from the line's): [`Direction::Backward`], capped at `max_reverse_speed` | the speeds are the size along the line; the message is forward only, so the node sends none for a reverse leg |

use std::f64::consts::FRAC_PI_2;
use std::fmt;

use crate::hypot;
use crate::road::Strip;

mod jerk;

/// m: points nearer than this to the one before are dropped (no zero-length segments).
const SAME_POINT: f64 = 1e-6;
/// (m/s)²: a speed whose square is below this, from rounding, is a stop (1e-6 m/s).
const STOPPED_SQ: f64 = 1e-12;
/// 1/m: below this a line counts as straight (no cap from the curve).
const STRAIGHT: f64 = 1e-9;

/// The car's limits the profile keeps to (m/s², all above 0).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    max_acceleration: f64,
    max_deceleration: f64,
    max_lateral_accel: f64,
    /// m/s³; `None`: the acceleration may jump (the baseline).
    max_jerk: Option<f64>,
    /// m/s backing up; `None`: no cap of its own.
    max_reverse_speed: Option<f64>,
}

/// A limit out of range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LimitsError {
    /// `max_acceleration` must be above 0 and finite (m/s²).
    Acceleration(f64),
    /// `max_deceleration` must be above 0 and finite (m/s²).
    Deceleration(f64),
    /// `max_lateral_accel` must be above 0 and finite (m/s²).
    Lateral(f64),
    /// `max_jerk` must be above 0 and finite (m/s³).
    Jerk(f64),
    /// `max_reverse_speed` must be 0 or more and finite (m/s).
    ReverseSpeed(f64),
}

impl fmt::Display for LimitsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LimitsError::Acceleration(v) => write!(f, "max_acceleration must be above 0 (got {v})"),
            LimitsError::Deceleration(v) => write!(f, "max_deceleration must be above 0 (got {v})"),
            LimitsError::Lateral(v) => write!(f, "max_lateral_accel must be above 0 (got {v})"),
            LimitsError::Jerk(v) => write!(f, "max_jerk must be above 0 (got {v})"),
            LimitsError::ReverseSpeed(v) => {
                write!(f, "max_reverse_speed must be 0 or more (got {v})")
            }
        }
    }
}

impl std::error::Error for LimitsError {}

impl Limits {
    /// The limits: speeding up, slowing down, sideways (m/s²).
    ///
    /// # Errors
    ///
    /// A [`LimitsError`] for a limit that is not finite and above 0.
    pub fn new(
        max_acceleration: f64,
        max_deceleration: f64,
        max_lateral_accel: f64,
    ) -> Result<Self, LimitsError> {
        let ok = |v: f64| v.is_finite() && v > 0.0;
        if !ok(max_acceleration) {
            return Err(LimitsError::Acceleration(max_acceleration));
        }
        if !ok(max_deceleration) {
            return Err(LimitsError::Deceleration(max_deceleration));
        }
        if !ok(max_lateral_accel) {
            return Err(LimitsError::Lateral(max_lateral_accel));
        }
        Ok(Limits {
            max_acceleration,
            max_deceleration,
            max_lateral_accel,
            max_jerk: None,
            max_reverse_speed: None,
        })
    }

    /// The same limits, the acceleration changing at most `max_jerk` m/s³.
    ///
    /// # Errors
    ///
    /// [`LimitsError::Jerk`] unless it is finite and above 0.
    pub fn with_jerk(self, max_jerk: f64) -> Result<Self, LimitsError> {
        if !(max_jerk.is_finite() && max_jerk > 0.0) {
            return Err(LimitsError::Jerk(max_jerk));
        }
        Ok(Limits {
            max_jerk: Some(max_jerk),
            ..self
        })
    }

    /// The same limits, backing up at most `max_reverse_speed` m/s (0: never).
    ///
    /// # Errors
    ///
    /// [`LimitsError::ReverseSpeed`] unless it is finite and 0 or more.
    pub fn with_reverse_speed(self, max_reverse_speed: f64) -> Result<Self, LimitsError> {
        if !(max_reverse_speed.is_finite() && max_reverse_speed >= 0.0) {
            return Err(LimitsError::ReverseSpeed(max_reverse_speed));
        }
        Ok(Limits {
            max_reverse_speed: Some(max_reverse_speed),
            ..self
        })
    }

    /// m/s³, if the jerk is limited.
    #[must_use]
    pub fn max_jerk(&self) -> Option<f64> {
        self.max_jerk
    }

    /// m/s backing up, if capped.
    #[must_use]
    pub fn max_reverse_speed(&self) -> Option<f64> {
        self.max_reverse_speed
    }

    /// m/s² speeding up.
    #[must_use]
    pub fn max_acceleration(&self) -> f64 {
        self.max_acceleration
    }

    /// m/s² slowing down.
    #[must_use]
    pub fn max_deceleration(&self) -> f64 {
        self.max_deceleration
    }

    /// m/s² sideways in a turn.
    #[must_use]
    pub fn max_lateral_accel(&self) -> f64 {
        self.max_lateral_accel
    }

    /// The fastest (m/s) a turn of this curvature (1/m) allows; infinite when straight.
    #[must_use]
    pub fn curve_speed(&self, curvature: f64) -> f64 {
        let k = curvature.abs();
        if k < STRAIGHT {
            f64::INFINITY
        } else {
            (self.max_lateral_accel / k).sqrt()
        }
    }
}

/// Which way the car goes along the line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Direction {
    /// Nose first, the way the line runs.
    #[default]
    Forward,
    /// Backing along the line (the car faces the other way).
    Backward,
}

/// The car as the profile starts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Start {
    /// m/s, + forward (the odometry's, along the car's own x).
    pub speed: f64,
    /// m/s² along the way it goes, + speeding up: the last plan's at the car (0: none).
    /// Used only with a jerk limit.
    pub accel: f64,
    /// rad: the car's heading, in the line's frame; `None`: the line's own (forward).
    pub heading: Option<f64>,
}

impl Start {
    /// A car at `speed` m/s, nose first along the line, not speeding up.
    #[must_use]
    pub fn rolling(speed: f64) -> Self {
        Start {
            speed,
            accel: 0.0,
            heading: None,
        }
    }
}

/// The trajectory: one entry per point, the first at the car's foot on the line.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Trajectory {
    /// Which way the car goes along it (the speeds are sizes).
    pub direction: Direction,
    /// m between points (the road ahead's).
    pub spacing: f64,
    /// m.
    pub x: Vec<f64>,
    /// m.
    pub y: Vec<f64>,
    /// rad: the line's direction.
    pub heading: Vec<f64>,
    /// m/s planned along the line (≥ 0; backing up with [`Direction::Backward`]).
    pub speed: Vec<f64>,
    /// m/s² planned (+ speeding up): from this point to the next, or with a jerk limit
    /// the plan's at the point; 0 at a stop.
    pub accel: Vec<f64>,
    /// s from now to reach the point; strictly rising while moving.
    pub time: Vec<f64>,
    /// 1/m, + left.
    pub curvature: Vec<f64>,
    /// (s, m/s²): with a jerk limit, the plan's acceleration at each 20 ms step of its
    /// first second, for [`Trajectory::accel_at`]; empty without one.
    pub early_accel: Vec<(f64, f64)>,
}

impl Trajectory {
    /// How many points.
    #[must_use]
    pub fn len(&self) -> usize {
        self.x.len()
    }

    /// No points.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.x.is_empty()
    }

    /// m/s² planned `time` s after the plan was made: linear in time between the points
    /// (the jerk is constant between them, to the 20 ms steps), before the first the
    /// first's, past the last the last's (0 at a stop); 0 with no points. The next plan
    /// starts from it, so the push carries on smoothly from one plan to the next.
    ///
    /// By time, not by the point nearest the car (2 Dec): a plan every 0.1 s moves the car
    /// a few centimetres, so the nearest point stayed the first, whose push is the last
    /// plan's own start. Each plan then started from the same push (0 from rest), and the
    /// car sped up at about `max_jerk` × 0.1 s / 2 = 0.1 m/s² (the league's long legs, 2 Dec).
    ///
    /// With a jerk limit, early on (the first second) from the plan's own 20 ms steps
    /// ([`Trajectory::early_accel`]): between two points the push builds and then holds,
    /// which a line between them reads short.
    #[must_use]
    pub fn accel_at(&self, time: f64) -> f64 {
        if let (Some(&(first, _)), Some(&(last, _))) =
            (self.early_accel.first(), self.early_accel.last())
        {
            if (first..=last).contains(&time) {
                return linear(&self.early_accel, time);
            }
        }
        let after = self.time.partition_point(|&t| t <= time);
        match (after.checked_sub(1), self.time.get(after)) {
            (None, Some(_)) => self.accel[0],
            (Some(i), None) => self.accel[i],
            (Some(i), Some(&far)) => {
                let span = far - self.time[i];
                if span > 1e-9 {
                    let share = (time - self.time[i]) / span;
                    self.accel[i] + (self.accel[i + 1] - self.accel[i]) * share
                } else {
                    self.accel[i + 1]
                }
            }
            (None, None) => 0.0,
        }
    }
}

/// The value at `time` along (time, value) pairs, times rising: linear between them,
/// the later one where two share a time.
fn linear(pairs: &[(f64, f64)], time: f64) -> f64 {
    let after = pairs.partition_point(|&(t, _)| t <= time);
    match (after.checked_sub(1), pairs.get(after)) {
        (Some(i), Some(&(t1, v1))) => {
            let (t0, v0) = pairs[i];
            if t1 - t0 > 1e-12 {
                v0 + (v1 - v0) * (time - t0) / (t1 - t0)
            } else {
                v1
            }
        }
        (Some(i), None) => pairs[i].1,
        (None, Some(&(_, v))) => v,
        (None, None) => 0.0,
    }
}

/// An angle into (-π, π].
fn wrap(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

/// The trajectory along a road ahead, from the car's speed now (m/s), nose first:
/// [`profile_from`] with [`Start::rolling`].
#[must_use]
pub fn profile(strip: &Strip, speed_now: f64, limits: &Limits) -> Trajectory {
    profile_from(strip, &Start::rolling(speed_now), limits)
}

/// The trajectory along a road ahead, from the car as it starts.
///
/// Each point's speed is the lowest of its limit, the curve's (`sqrt(lateral / |k|)`),
/// backing up the reverse cap, what the car can reach from now at `max_acceleration`,
/// and what still lets it meet every limit ahead at `max_deceleration`. Without a jerk
/// limit: then the acceleration of each step (`(v1² − v0²) / 2ds`) and the time
/// (`2ds / (v0 + v1)`, exact for a constant acceleration, from rest too). With one: the
/// S-curves of [`jerk`], from the start's acceleration. The arrays end at the first stop
/// (a cusp is one).
///
/// Empty for an empty strip, lists of different lengths, or any NaN or infinite position,
/// heading, limit or start. A speed against the way the car goes counts as 0.
#[must_use]
pub fn profile_from(strip: &Strip, start: &Start, limits: &Limits) -> Trajectory {
    let n = strip.len();
    let same = [&strip.y, &strip.heading, &strip.speed_limit]
        .iter()
        .all(|v| v.len() == n);
    let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
    if n == 0
        || !same
        || !finite(&strip.x)
        || !finite(&strip.y)
        || !finite(&strip.heading)
        || strip.speed_limit.iter().any(|v| v.is_nan())
        || !start.speed.is_finite()
        || !start.accel.is_finite()
        || start.heading.is_some_and(|h| !h.is_finite())
    {
        return Trajectory::default();
    }

    // The points, without repeats.
    let mut keep: Vec<usize> = Vec::with_capacity(n);
    for i in 0..n {
        let far = keep
            .last()
            .is_none_or(|&j| hypot(strip.x[i] - strip.x[j], strip.y[i] - strip.y[j]) > SAME_POINT);
        if far {
            keep.push(i);
        }
    }
    let pick = |v: &[f64]| keep.iter().map(|&i| v[i]).collect::<Vec<f64>>();
    let mut line = Line {
        x: pick(&strip.x),
        y: pick(&strip.y),
        heading: pick(&strip.heading),
        limit: pick(&strip.speed_limit),
    };
    line.cut_at_cusp(strip.spacing);

    // Which way the car goes, and its speed along the line.
    let direction = match start.heading {
        Some(h) if wrap(line.heading[0] - h).abs() > FRAC_PI_2 => Direction::Backward,
        _ => Direction::Forward,
    };
    let (along, reverse_cap) = match direction {
        Direction::Forward => (start.speed, f64::INFINITY),
        Direction::Backward => (
            -start.speed,
            limits.max_reverse_speed.unwrap_or(f64::INFINITY),
        ),
    };
    let speed_now = along.max(0.0);
    // The stop where it is, not at the next point (3 Dec): the strip's limits reach 0 only
    // at the first point past its `end`, up to `spacing` m beyond the stop. Planned from
    // the car every 0.1 s, that last stretch slowed the car gently over the next 0.5 m, the
    // stop slid ahead with it, and the car crept on past its line (TODO 3.1a). A car too
    // close to stop there stops as soon as `max_deceleration` lets it.
    if strip.end.is_finite() && strip.end >= 0.0 {
        let braking = speed_now * speed_now / (2.0 * limits.max_deceleration);
        line.cut_at_stop(strip.end.max(braking));
    }

    let ds: Vec<f64> = line
        .x
        .windows(2)
        .zip(line.y.windows(2))
        .map(|(a, b)| hypot(a[1] - a[0], b[1] - b[0]))
        .collect();
    let curvature = curvatures(&line.heading, &ds);

    // The cap at each point: its limit, its curve, and backing up the reverse cap.
    let cap: Vec<f64> = line
        .limit
        .iter()
        .zip(&curvature)
        .map(|(&v, &k)| v.max(0.0).min(limits.curve_speed(k)).min(reverse_cap))
        .collect();

    let mut early = Vec::new();
    let (speed, accel, time) = match limits.max_jerk {
        None => baseline(&cap, &ds, speed_now, limits),
        Some(max_jerk) => {
            let s: Vec<f64> = std::iter::once(0.0)
                .chain(ds.iter().scan(0.0, |total, step| {
                    *total += step;
                    Some(*total)
                }))
                .collect();
            let bounds = jerk::Bounds {
                accel: limits.max_acceleration,
                decel: limits.max_deceleration,
                jerk: max_jerk,
            };
            let plan = jerk::plan(&s, &cap, speed_now, start.accel, bounds);
            early = plan.early;
            (
                plan.points.iter().map(|p| p.v).collect(),
                plan.points.iter().map(|p| p.a).collect(),
                plan.points.iter().map(|p| p.t).collect(),
            )
        }
    };
    let count = speed.len();

    Trajectory {
        direction,
        spacing: strip.spacing,
        x: line.x[..count].to_vec(),
        y: line.y[..count].to_vec(),
        heading: line.heading[..count].to_vec(),
        speed,
        accel,
        time,
        curvature: curvature[..count].to_vec(),
        early_accel: early,
    }
}

/// The line's points and limits, as the profile works on them.
struct Line {
    x: Vec<f64>,
    y: Vec<f64>,
    heading: Vec<f64>,
    limit: Vec<f64>,
}

impl Line {
    /// Ends the line at its first cusp, a stop: where the heading turns over 90° between
    /// neighbours. The cusp lies between the two; for straight legs `spacing` m of line
    /// apart, it is `(ahead + spacing) / 2` past the first, where `ahead` is how far the
    /// second lies ahead of the first along its heading (clamped to the spacing).
    fn cut_at_cusp(&mut self, spacing: f64) {
        let Some(k) = self
            .heading
            .windows(2)
            .position(|w| wrap(w[1] - w[0]).abs() > FRAC_PI_2)
        else {
            return;
        };
        let (ux, uy) = (self.heading[k].cos(), self.heading[k].sin());
        let ahead = (self.x[k + 1] - self.x[k]) * ux + (self.y[k + 1] - self.y[k]) * uy;
        let span = if spacing.is_finite() && spacing > 0.0 {
            spacing
        } else {
            0.0
        };
        let past = ((ahead + span) / 2.0).max(0.0).min(span);
        for v in [&mut self.x, &mut self.y, &mut self.heading, &mut self.limit] {
            v.truncate(k + 1);
        }
        if past > SAME_POINT {
            self.x.push(self.x[k] + past * ux);
            self.y.push(self.y[k] + past * uy);
            self.heading.push(self.heading[k]);
            self.limit.push(0.0);
        } else {
            self.limit[k] = 0.0;
        }
    }

    /// Ends the line at a stop `along` m from its first point, with a point there (limit 0),
    /// if the first point past it is a stop too (its limit 0): the stop lies between the
    /// two. Nothing if the line ends first, or the limits there aren't a stop.
    fn cut_at_stop(&mut self, along: f64) {
        let mut walked = 0.0;
        for k in 0..self.x.len().saturating_sub(1) {
            let (dx, dy) = (self.x[k + 1] - self.x[k], self.y[k + 1] - self.y[k]);
            let step = hypot(dx, dy);
            if walked + step > along + SAME_POINT {
                if self.limit[k + 1] > 0.0 {
                    return;
                }
                let past = (along - walked).max(0.0);
                for v in [&mut self.x, &mut self.y, &mut self.heading, &mut self.limit] {
                    v.truncate(k + 1);
                }
                if past > SAME_POINT {
                    self.x.push(self.x[k] + dx * past / step);
                    self.y.push(self.y[k] + dy * past / step);
                    self.heading.push(self.heading[k]);
                    self.limit.push(0.0);
                } else {
                    self.limit[k] = 0.0;
                }
                return;
            }
            walked += step;
        }
    }
}

/// The baseline: the forward-backward pass, no jerk limit. Speeds, each step's
/// acceleration and the times, ending at the first stop.
fn baseline(
    cap: &[f64],
    ds: &[f64],
    speed_now: f64,
    limits: &Limits,
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    // Backward: the fastest at each point that still meets every cap ahead.
    let (a, d) = (limits.max_acceleration, limits.max_deceleration);
    let mut reach = cap.to_vec();
    for i in (0..ds.len()).rev() {
        reach[i] = reach[i].min((reach[i + 1].powi(2) + 2.0 * d * ds[i]).sqrt());
    }

    // Forward, from the speed now: never faster than `a` allows, never slower than `d`.
    let mut speed = Vec::with_capacity(cap.len());
    speed.push(speed_now);
    for (i, &step) in ds.iter().enumerate() {
        let v = speed[i];
        let up = (v * v + 2.0 * a * step).sqrt();
        // A hair above 0 from rounding is a stop.
        let left = v * v - 2.0 * d * step;
        let down = if left > STOPPED_SQ { left.sqrt() } else { 0.0 };
        speed.push(down.max(up.min(reach[i + 1])));
    }

    // The first stop: the arrays end where the speed is 0 and the next is 0 too.
    let last = speed
        .windows(2)
        .position(|w| w[0] == 0.0 && w[1] == 0.0)
        .unwrap_or(speed.len() - 1);
    let count = last + 1;
    speed.truncate(count);

    let accel: Vec<f64> = (0..count)
        .map(|i| match ds.get(i) {
            Some(&step) if i + 1 < count => {
                (speed[i + 1].powi(2) - speed[i].powi(2)) / (2.0 * step)
            }
            _ if speed[i] == 0.0 || i == 0 => 0.0,
            _ => (speed[i].powi(2) - speed[i - 1].powi(2)) / (2.0 * ds[i - 1]),
        })
        .collect();
    let mut time = Vec::with_capacity(count);
    time.push(0.0);
    for i in 1..count {
        let mean = speed[i - 1] + speed[i];
        time.push(time[i - 1] + 2.0 * ds[i - 1] / mean);
    }
    (speed, accel, time)
}

/// Each point's curvature (1/m): the heading's change over the segments either side.
fn curvatures(heading: &[f64], ds: &[f64]) -> Vec<f64> {
    let n = heading.len();
    if n < 2 {
        return vec![0.0; n];
    }
    (0..n)
        .map(|i| {
            let (from, to) = (i.saturating_sub(1), (i + 1).min(n - 1));
            let length: f64 = ds[from..to].iter().sum();
            if length > 0.0 {
                wrap(heading[to] - heading[from]) / length
            } else {
                0.0
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    const EPS: f64 = 1e-9;

    fn limits(a: f64, d: f64, lat: f64) -> Limits {
        Limits::new(a, d, lat).expect("valid limits")
    }

    /// A straight strip along x: a point every `spacing` m to `length`, with limits; its
    /// `end` (where the car may not pass) the first point whose limit is 0, as `build`
    /// sets it.
    fn straight(length: f64, spacing: f64, limit: impl Fn(f64) -> f64) -> Strip {
        let n = (length / spacing).round() as usize + 1;
        let s: Vec<f64> = (0..n).map(|i| i as f64 * spacing).collect();
        let speed_limit: Vec<f64> = s.iter().map(|&s| limit(s)).collect();
        let end = s
            .iter()
            .zip(&speed_limit)
            .find(|(_, &v)| v <= 0.0)
            .map_or(s[n - 1], |(&at, _)| at);
        Strip {
            spacing,
            x: s.clone(),
            y: vec![0.0; n],
            heading: vec![0.0; n],
            speed_limit,
            end,
            ..Strip::default()
        }
    }

    fn assert_never_faster_than_allowed(t: &Trajectory, l: &Limits) {
        for i in 1..t.len() {
            let ds = hypot(t.x[i] - t.x[i - 1], t.y[i] - t.y[i - 1]);
            let change = t.speed[i].powi(2) - t.speed[i - 1].powi(2);
            assert!(
                change <= 2.0 * l.max_acceleration() * ds + EPS,
                "accel at {i}"
            );
            assert!(
                -change <= 2.0 * l.max_deceleration() * ds + EPS,
                "decel at {i}"
            );
            assert!(t.accel[i - 1] <= l.max_acceleration() + EPS);
            assert!(t.accel[i - 1] >= -l.max_deceleration() - EPS);
        }
    }

    #[test]
    fn limits_must_be_above_zero() {
        assert_eq!(
            Limits::new(0.0, 1.0, 1.0),
            Err(LimitsError::Acceleration(0.0))
        );
        assert!(matches!(
            Limits::new(1.0, f64::NAN, 1.0),
            Err(LimitsError::Deceleration(_))
        ));
        assert_eq!(
            Limits::new(1.0, 1.0, f64::INFINITY),
            Err(LimitsError::Lateral(f64::INFINITY))
        );
        assert!(Limits::new(1.0, 2.0, 2.0).is_ok());
    }

    #[test]
    fn from_rest_it_reaches_the_limit_after_v_squared_over_2a_and_holds() {
        let l = limits(0.5, 2.0, 2.0);
        let t = profile(&straight(20.0, 0.5, |_| 1.0), 0.0, &l);
        assert_eq!(t.len(), 41);
        // v²/2a = 1 m: the third point.
        assert!((t.speed[1] - 0.5_f64.sqrt()).abs() < EPS);
        assert!((t.speed[2] - 1.0).abs() < EPS);
        assert!(t.speed[2..].iter().all(|&v| (v - 1.0).abs() < EPS));
        assert!((t.accel[0] - 0.5).abs() < EPS && (t.accel[1] - 0.5).abs() < EPS);
        assert!(t.accel[2..].iter().all(|&a| a.abs() < EPS));
        // From rest at constant a: t = sqrt(2s/a) = 2 s to the first metre, then 1 s a metre.
        assert!((t.time[2] - 2.0).abs() < EPS);
        assert!((t.time[40] - (2.0 + 19.0)).abs() < 1e-6);
        assert!(t.curvature.iter().all(|&k| k == 0.0));
        assert_never_faster_than_allowed(&t, &l);
    }

    #[test]
    fn a_stop_is_reached_at_zero_and_the_arrays_end_there() {
        let l = limits(1.0, 0.5, 2.0);
        let strip = straight(20.0, 0.5, |s| if s < 10.0 - EPS { 1.0 } else { 0.0 });
        let t = profile(&strip, 1.0, &l);
        assert_eq!(t.len(), 21, "the points past the stop are left out");
        assert_eq!(*t.speed.last().expect("points"), 0.0);
        assert!((t.x[20] - 10.0).abs() < EPS);
        assert!(t.time.iter().all(|t| t.is_finite()));
        assert_never_faster_than_allowed(&t, &l);
        // It starts slowing v²/2d = 1 m before the stop.
        assert!((t.speed[17] - 1.0).abs() < EPS && t.speed[19] < 1.0);
    }

    #[test]
    fn a_car_standing_at_a_stop_is_one_point() {
        let l = limits(1.0, 2.0, 2.0);
        let t = profile(&straight(5.0, 0.5, |_| 0.0), 0.0, &l);
        assert_eq!(
            (t.len(), t.speed[0], t.time[0], t.accel[0]),
            (1, 0.0, 0.0, 0.0)
        );
    }

    #[test]
    fn a_tight_curve_lowers_the_speed() {
        // A circle of 1 m radius, a point every 0.5 m (as resample: the chord's heading).
        let (r, step) = (1.0_f64, 0.5_f64);
        let dtheta = 2.0 * (step / (2.0 * r)).asin();
        let n = 12;
        let strip = Strip {
            spacing: step,
            x: (0..n).map(|i| r * (i as f64 * dtheta).sin()).collect(),
            y: (0..n).map(|i| r - r * (i as f64 * dtheta).cos()).collect(),
            heading: (0..n).map(|i| (i as f64 + 0.5) * dtheta).collect(),
            speed_limit: vec![2.0; n],
            ..Strip::default()
        };
        let l = limits(1.0, 2.0, 0.5);
        let t = profile(&strip, 0.7, &l);
        assert_eq!(t.len(), n);
        let k = t.curvature[5];
        assert!((k - 1.0).abs() < 0.02, "curvature {k}");
        let cap = (0.5 / k).sqrt();
        for i in 1..n - 1 {
            assert!(t.speed[i] <= cap + EPS, "{i}: {} above {cap}", t.speed[i]);
        }
        // A straight line with the same limits goes faster.
        let fast = profile(&straight(5.5, 0.5, |_| 2.0), 0.7, &l);
        assert!(fast.speed[5] > t.speed[5] + 0.3);
    }

    #[test]
    fn never_above_any_limit_and_times_rise_while_moving() {
        let l = limits(1.0, 2.0, 2.0);
        let limit = |s: f64| match s {
            s if s < 5.0 => 2.0,
            s if s < 8.0 => 0.6,
            s if s < 15.0 => 1.5,
            s if s < 30.0 => 0.3 + (30.0 - s) * 0.05,
            _ => 0.0,
        };
        let strip = straight(40.0, 0.5, limit);
        let t = profile(&strip, 0.0, &l);
        for i in 0..t.len() {
            assert!(t.speed[i] <= strip.speed_limit[i] + EPS, "point {i}");
            if i > 0 {
                assert!(t.time[i] > t.time[i - 1], "time at {i}");
            }
        }
        assert_eq!(*t.speed.last().expect("points"), 0.0);
        assert!((t.x.last().expect("points") - 30.0).abs() < EPS);
        assert_never_faster_than_allowed(&t, &l);
    }

    #[test]
    fn too_fast_for_the_limit_slows_at_max_deceleration_never_jumps() {
        let l = limits(1.0, 1.0, 2.0);
        let t = profile(&straight(20.0, 0.5, |_| 1.0), 2.0, &l);
        assert_eq!(t.speed[0], 2.0);
        // Exactly the most braking: v² falls by 2 d ds = 1 a step.
        assert!((t.speed[1] - 3.0_f64.sqrt()).abs() < EPS);
        assert!((t.accel[0] + 1.0).abs() < EPS);
        assert!((t.speed[3] - 1.0).abs() < EPS);
        assert!(t.speed[3..].iter().all(|&v| (v - 1.0).abs() < EPS));
        assert_never_faster_than_allowed(&t, &l);
    }

    #[test]
    fn reversing_counts_as_standing() {
        let l = limits(1.0, 2.0, 2.0);
        let t = profile(&straight(5.0, 0.5, |_| 1.0), -0.4, &l);
        assert_eq!(t.speed[0], 0.0);
    }

    #[test]
    fn bad_inputs_give_an_empty_trajectory() {
        let l = limits(1.0, 2.0, 2.0);
        let good = straight(5.0, 0.5, |_| 1.0);
        assert!(profile(&Strip::default(), 0.0, &l).is_empty());
        assert!(profile(&good, f64::NAN, &l).is_empty());
        assert!(profile(&good, f64::INFINITY, &l).is_empty());
        let mut bad = good.clone();
        bad.x[3] = f64::NAN;
        assert!(profile(&bad, 0.0, &l).is_empty());
        let mut bad = good.clone();
        bad.heading[1] = f64::NAN;
        assert!(profile(&bad, 0.0, &l).is_empty());
        let mut bad = good.clone();
        bad.speed_limit[2] = f64::NAN;
        assert!(profile(&bad, 0.0, &l).is_empty());
        let mut bad = good;
        bad.speed_limit.pop();
        assert!(profile(&bad, 0.0, &l).is_empty());
    }

    #[test]
    fn repeated_points_are_dropped() {
        let l = limits(1.0, 2.0, 2.0);
        let mut strip = straight(2.0, 0.5, |_| 1.0);
        for v in [
            &mut strip.x,
            &mut strip.y,
            &mut strip.heading,
            &mut strip.speed_limit,
        ] {
            let first = v[0];
            v.insert(0, first);
        }
        let t = profile(&strip, 0.0, &l);
        assert_eq!(t.len(), 5);
        assert!(t.time.windows(2).all(|w| w[1] > w[0]));
    }

    // The jerk limit (2 Dec), the stop, the cusp and the reverse leg.

    /// ego.yaml's: 1 m/s² up, 2 m/s² down, 2 m/s³.
    fn smooth() -> Limits {
        limits(1.0, 2.0, 2.0).with_jerk(2.0).expect("a jerk limit")
    }

    /// Each point's jerk from the next: |Δa| / Δt (m/s³), and the largest.
    fn worst_jerk(t: &Trajectory) -> f64 {
        (1..t.len())
            .map(|i| (t.accel[i] - t.accel[i - 1]).abs() / (t.time[i] - t.time[i - 1]))
            .fold(0.0, f64::max)
    }

    /// The limits joined: never above a point's own cap (the 20 ms steps' rounding aside).
    fn assert_within_caps(t: &Trajectory, strip: &Strip) {
        for i in 0..t.len() {
            assert!(
                t.speed[i] <= strip.speed_limit[i] + 1e-4,
                "{i}: {} over {}",
                t.speed[i],
                strip.speed_limit[i]
            );
        }
    }

    #[test]
    fn limits_take_a_jerk_and_a_reverse_speed() {
        let l = limits(1.0, 2.0, 2.0);
        assert_eq!(l.max_jerk(), None);
        assert_eq!(l.with_jerk(0.0), Err(LimitsError::Jerk(0.0)));
        assert!(matches!(l.with_jerk(f64::NAN), Err(LimitsError::Jerk(_))));
        assert_eq!(l.with_jerk(2.0).map(|l| l.max_jerk()), Ok(Some(2.0)));
        assert_eq!(
            l.with_reverse_speed(-0.1),
            Err(LimitsError::ReverseSpeed(-0.1))
        );
        assert_eq!(
            l.with_reverse_speed(0.5).map(|l| l.max_reverse_speed()),
            Ok(Some(0.5))
        );
    }

    #[test]
    fn the_jerk_is_never_above_its_limit_along_the_profile() {
        let l = smooth();
        let slow_zone = |s: f64| match s {
            s if s < 5.0 => 2.0,
            s if s < 8.0 => 0.6,
            s if s < 15.0 => 1.5,
            s if s < 30.0 => 0.3 + (30.0 - s) * 0.05,
            _ => 0.0,
        };
        for (strip, v0) in [
            (straight(20.0, 0.5, |_| 1.0), 0.0),
            (straight(40.0, 0.5, slow_zone), 0.0),
            (straight(40.0, 0.5, slow_zone), 1.2),
            (
                straight(20.0, 0.5, |s| if s < 12.0 { 2.5 } else { 0.0 }),
                0.5,
            ),
        ] {
            let t = profile(&strip, v0, &l);
            assert!(t.len() > 2);
            let worst = worst_jerk(&t);
            assert!(worst <= 2.0 + 1e-6, "jerk {worst} m/s^3");
            assert_within_caps(&t, &strip);
            assert!(t
                .accel
                .iter()
                .all(|&a| (-2.0 - 1e-9..=1.0 + 1e-9).contains(&a)));
            assert!(t.time.windows(2).all(|w| w[1] > w[0]), "times rise");
            // The baseline's acceleration jumps on the same road.
            let base = profile(&strip, v0, &limits(1.0, 2.0, 2.0));
            assert!(worst_jerk(&base) > worst, "the baseline jerks more");
        }
    }

    #[test]
    fn a_stop_is_still_within_the_stopping_law() {
        use ego_core::stop_law::StopCurve;
        // The road ahead's limits for a stop at 15 m: the stopping law's cap (as `build`).
        let curve = StopCurve::from_numbers(3.0, 2.0, 2.0).expect("a curve");
        let stop = 15.0;
        let strip = straight(25.0, 0.5, |s| {
            if s < stop - EPS {
                curve.cap(stop - s).min(1.5)
            } else {
                0.0
            }
        });
        for jerky in [false, true] {
            let l = if jerky {
                smooth()
            } else {
                limits(1.0, 2.0, 2.0)
            };
            let t = profile(&strip, 1.5, &l);
            let last = t.len() - 1;
            assert_eq!(t.speed[last], 0.0, "it stands");
            assert!(
                t.x[last] <= stop + EPS,
                "at the stop or before: {}",
                t.x[last]
            );
            for i in 0..t.len() {
                // Every point stops within the room left, by the stopping law.
                assert!(curve.distance(t.speed[i]) <= stop - t.x[i] + 1e-3, "{i}");
            }
            if jerky {
                assert!(worst_jerk(&t) <= 2.0 + 1e-6);
                assert_eq!(t.accel[last], 0.0);
            }
        }
    }

    #[test]
    fn the_stop_is_where_it_is_not_at_the_next_point() {
        // 0.51 m/s, the stop 0.33 m ahead, between two points 0.5 m apart (3 Dec): the plan
        // stands at the stop. Until then it stood at the next point, 0.17 m past it; made
        // again from the car every 0.1 s, that stop slid on ahead of a creeping car.
        for l in [limits(1.0, 2.0, 2.0), smooth()] {
            let strip = Strip {
                end: 0.33,
                ..straight(5.0, 0.5, |s| if s < 0.33 { 0.21 } else { 0.0 })
            };
            let t = profile(&strip, 0.51, &l);
            let last = t.len() - 1;
            assert_eq!(t.len(), 2);
            assert!((t.x[last] - 0.33).abs() < EPS, "{}", t.x[last]);
            assert!(t.speed[last] < 0.01 && t.time[last].is_finite());
            // Already past it, still rolling: it stops as soon as the brake lets it
            // (v²/2d = 0.046 m), not 0.5 m on.
            let past = Strip {
                end: 0.0,
                ..straight(5.0, 0.5, |_| 0.0)
            };
            let t = profile(&past, 0.43, &l);
            let last = t.len() - 1;
            assert!((t.x[last] - 0.43 * 0.43 / 4.0).abs() < EPS, "{}", t.x[last]);
            assert!(t.speed[last] < 0.01);
            // Standing at it: one point, as before.
            assert_eq!(profile(&past, 0.0, &l).len(), 1);
        }
        // A strip whose limits aren't a stop past its `end` keeps its line.
        let open = Strip {
            end: 0.0,
            ..straight(5.0, 0.5, |_| 1.0)
        };
        assert_eq!(profile(&open, 0.5, &limits(1.0, 2.0, 2.0)).len(), 11);
    }

    #[test]
    fn a_stop_too_close_for_the_jerk_limit_gets_the_full_brake() {
        // 1.5 m/s with a stop 1 m ahead (an obstacle just seen): a jerk-limited stop needs
        // about 1.3 m, the full brake 0.56 m. Safety wins: the acceleration jumps.
        let l = smooth();
        let strip = straight(5.0, 0.5, |s| if s < 1.0 - EPS { 2.0 } else { 0.0 });
        let t = profile(&strip, 1.5, &l);
        let last = t.len() - 1;
        assert_eq!(t.speed[last], 0.0);
        assert!(t.x[last] <= 1.0 + EPS, "stands by the stop: {}", t.x[last]);
        assert!(worst_jerk(&t) > 2.0, "the jerk limit gave way");
        assert!(
            t.accel.iter().all(|&a| a >= -2.0 - 1e-9),
            "never past the brake"
        );
    }

    #[test]
    fn unchanged_where_already_within_the_jerk_limit() {
        // Cruising at the limit: nothing to smooth, the same plan.
        let strip = straight(20.0, 0.5, |_| 1.0);
        let (base, jerky) = (
            profile(&strip, 1.0, &limits(1.0, 2.0, 2.0)),
            profile(&strip, 1.0, &smooth()),
        );
        assert_eq!(base.len(), jerky.len());
        for i in 0..base.len() {
            assert!((base.speed[i] - jerky.speed[i]).abs() < 1e-9, "{i}");
            assert!((base.time[i] - jerky.time[i]).abs() < 1e-9, "{i}");
            assert!(jerky.accel[i].abs() < 1e-9, "{i}");
        }
        // A stop far ahead: the same until the slowing starts.
        let strip = straight(30.0, 0.5, |s| if s < 25.0 - EPS { 1.0 } else { 0.0 });
        let (base, jerky) = (
            profile(&strip, 1.0, &limits(1.0, 2.0, 2.0)),
            profile(&strip, 1.0, &smooth()),
        );
        for i in 0..40 {
            assert!((base.speed[i] - jerky.speed[i]).abs() < 1e-9, "{i}");
            assert!((base.time[i] - jerky.time[i]).abs() < 1e-9, "{i}");
        }
    }

    #[test]
    fn the_next_plan_carries_on_the_last_push() {
        let l = smooth();
        let strip = straight(20.0, 0.5, |_| 1.0);
        let first = profile(&strip, 0.0, &l);
        assert_eq!(first.accel_at(0.0), 0.0);
        // A plan from where the first has the car at point 1, from its speed and push.
        let pushing = first.accel_at(first.time[1]);
        assert!((pushing - first.accel[1]).abs() < 1e-12 && pushing > 0.0);
        let start = Start {
            speed: first.speed[1],
            accel: pushing,
            heading: Some(0.0),
        };
        let next = profile_from(&straight(19.5, 0.5, |_| 1.0), &start, &l);
        assert!((next.accel[0] - pushing).abs() < 1e-12);
        assert!(worst_jerk(&next) <= 2.0 + 1e-6);
        // Between points: linear in time; past the last, the last's.
        let mid = 0.5 * (first.time[1] + first.time[2]);
        let half = 0.5 * (first.accel[1] + first.accel[2]);
        assert!((first.accel_at(mid) - half).abs() < 1e-12);
        assert_eq!(first.accel_at(1e3), *first.accel.last().expect("points"));
        assert_eq!(Trajectory::default().accel_at(0.1), 0.0);
    }

    /// s between plans: the node's 10 Hz.
    const TICK: f64 = 0.1;

    /// The car's speed (m/s) after each of `ticks` plans, a plan every [`TICK`] s along a
    /// straight 40 m road at 2.5 m/s, the car doing exactly what each plan says until the
    /// next; each plan starts from the last one's push as `push` reads it (from the last
    /// plan, and the car's x on it).
    fn replanning(ticks: usize, push: impl Fn(&Trajectory, f64) -> f64) -> Vec<f64> {
        let l = smooth();
        let (mut x, mut v, mut a) = (0.0, 0.0, 0.0);
        let mut speeds = Vec::with_capacity(ticks);
        for _ in 0..ticks {
            let mut strip = straight(40.0, 0.5, |_| 2.5);
            strip.x.iter_mut().for_each(|p| *p += x);
            let start = Start {
                speed: v,
                accel: a,
                heading: Some(0.0),
            };
            let plan = profile_from(&strip, &start, &l);
            // Where the plan has the car a tick on: its acceleration, stepped by 1 ms.
            for k in 0..100 {
                v += plan.accel_at(f64::from(k) * 1e-3 + 5e-4) * 1e-3;
                x += v * 1e-3;
            }
            a = push(&plan, x);
            speeds.push(v);
        }
        speeds
    }

    #[test]
    fn replanning_every_tick_still_speeds_up_at_the_limits() {
        // The push a tick on, by time: from rest to 2.5 m/s at 1 m/s², with 0.5 s of jerk
        // at each end: 3 s; 4 s is plenty.
        let by_time = replanning(40, |plan, _| plan.accel_at(TICK));
        assert!(by_time[39] > 2.5 - 1e-3, "{:?}", &by_time[30..]);
        // The push carries on from one plan to the next: the speed's change a tick
        // changes by at most max_jerk × TICK² (and a hair for the 20 ms steps).
        for w in by_time.windows(3) {
            let change = (w[2] - w[1]) - (w[1] - w[0]);
            assert!(change.abs() <= 2.0 * TICK * TICK + 1e-3, "{w:?}");
        }
        // The bug of 2 Dec: the push at the point nearest the car. A tick moves the car a
        // few cm, so the nearest point stays the plan's first, whose push is the plan's
        // own start: 0 from rest, for ever. The car crept up at max_jerk × TICK / 2.
        let nearest = |plan: &Trajectory, x: f64| {
            plan.x
                .iter()
                .zip(&plan.accel)
                .min_by(|p, q| (p.0 - x).abs().total_cmp(&(q.0 - x).abs()))
                .map_or(0.0, |(_, &a)| a)
        };
        let snapped = replanning(40, nearest);
        assert!(snapped[39] < 0.5, "{:?}", &snapped[30..]);
    }

    #[test]
    fn a_creeping_car_is_not_stopped_by_its_last_push() {
        // Standing 2 m short of a stop line, the odometry's noise says 1 cm/s, and the last
        // plan was braking (-1 m/s²). Taken as it is, the push stops the car within a few
        // mm: a plan standing all along, which a follower allowed to reverse backs up
        // from (mppi-lag's `a_trajectory_standing_backs_the_car_up_one_pushing_never_does`:
        // the 2 Dec league's creep back at a stop line). As good as standing: from rest.
        let l = smooth();
        let strip = straight(10.0, 0.5, |s| if s < 2.0 - EPS { 1.0 } else { 0.0 });
        let start = Start {
            speed: 0.01,
            accel: -1.0,
            heading: Some(0.0),
        };
        let t = profile_from(&strip, &start, &l);
        assert_eq!(t.len(), 5, "on to the line: {:?}", t.speed);
        assert!(t.speed[1..4].iter().all(|&v| v > 0.1), "{:?}", t.speed);
        assert_eq!(t.speed[4], 0.0);
        // Faster, the push is the plan's: it still brakes from it at once.
        let rolling = Start {
            speed: 0.5,
            ..start
        };
        assert_eq!(profile_from(&strip, &rolling, &l).accel[0], -1.0);
    }

    #[test]
    fn a_cusp_is_a_stop_and_the_arrays_end_there() {
        // Forward along x to a cusp at 3.1 m, then back: a point every 0.5 m of line.
        let cusp = 3.1;
        let n = 13;
        let along: Vec<f64> = (0..n).map(|i| f64::from(i) * 0.5).collect();
        let strip = Strip {
            spacing: 0.5,
            x: along
                .iter()
                .map(|&a| if a <= cusp { a } else { 2.0 * cusp - a })
                .collect(),
            y: vec![0.0; n as usize],
            heading: along
                .iter()
                .map(|&a| if a <= cusp { 0.0 } else { PI })
                .collect(),
            speed_limit: vec![1.0; n as usize],
            ..Strip::default()
        };
        for l in [limits(1.0, 2.0, 2.0), smooth()] {
            let t = profile(&strip, 1.0, &l);
            let last = t.len() - 1;
            assert!(
                (t.x[last] - cusp).abs() < 1e-9,
                "ends at the cusp: {}",
                t.x[last]
            );
            assert_eq!(t.speed[last], 0.0);
            assert!(t.heading.iter().all(|&h| h == 0.0), "only the leg ahead");
            assert!(t.time.iter().all(|t| t.is_finite()));
        }
    }

    #[test]
    fn a_reverse_leg_is_capped_at_the_reverse_limit() {
        let l = smooth().with_reverse_speed(0.5).expect("a reverse speed");
        let strip = straight(10.0, 0.5, |_| 1.5);
        // The car faces -x and backs along the line at 0.4 m/s.
        let backing = Start {
            speed: -0.4,
            accel: 0.0,
            heading: Some(PI),
        };
        let t = profile_from(&strip, &backing, &l);
        assert_eq!(t.direction, Direction::Backward);
        assert!((t.speed[0] - 0.4).abs() < 1e-12, "its speed along the line");
        assert!(t.speed.iter().all(|&v| v <= 0.5 + 1e-4));
        assert!((t.speed[t.len() - 1] - 0.5).abs() < 1e-3, "up to the cap");
        // The baseline too.
        let base = limits(1.0, 2.0, 2.0)
            .with_reverse_speed(0.5)
            .expect("a reverse speed");
        let t = profile_from(&strip, &backing, &base);
        assert!(t.speed.iter().all(|&v| v <= 0.5 + 1e-12));
        // Nose first, the same car is not capped.
        let forward = Start {
            heading: Some(0.1),
            speed: 0.4,
            ..backing
        };
        let t = profile_from(&strip, &forward, &l);
        assert_eq!(t.direction, Direction::Forward);
        assert!(t.speed.iter().any(|&v| v > 1.0));
        // A car rolling backwards on a leg it faces counts as standing.
        let rolling_back = Start {
            speed: -0.4,
            ..forward
        };
        assert_eq!(profile_from(&strip, &rolling_back, &l).speed[0], 0.0);
    }
}
