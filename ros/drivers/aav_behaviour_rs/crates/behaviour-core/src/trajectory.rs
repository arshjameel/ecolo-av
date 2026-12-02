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
//! | jerk not limited | the baseline; ego's own ramp (`max_jerk`) still softens what the car does |
//! | already too fast for a limit: slow at `max_deceleration`, never a jump | the car can't do better; the guard (ego, the stop zone) still holds it |

use std::fmt;

use crate::hypot;
use crate::road::Strip;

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
}

impl fmt::Display for LimitsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LimitsError::Acceleration(v) => write!(f, "max_acceleration must be above 0 (got {v})"),
            LimitsError::Deceleration(v) => write!(f, "max_deceleration must be above 0 (got {v})"),
            LimitsError::Lateral(v) => write!(f, "max_lateral_accel must be above 0 (got {v})"),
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
        })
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

/// The trajectory: one entry per point, the first at the car's foot on the line.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Trajectory {
    /// m between points (the road ahead's).
    pub spacing: f64,
    /// m.
    pub x: Vec<f64>,
    /// m.
    pub y: Vec<f64>,
    /// rad: the line's direction.
    pub heading: Vec<f64>,
    /// m/s planned, forward (≥ 0).
    pub speed: Vec<f64>,
    /// m/s² planned from this point to the next (+ speeding up).
    pub accel: Vec<f64>,
    /// s from now to reach the point; strictly rising while moving.
    pub time: Vec<f64>,
    /// 1/m, + left.
    pub curvature: Vec<f64>,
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
}

/// An angle into (-π, π].
fn wrap(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

/// The trajectory along a road ahead, from the car's speed now (m/s).
///
/// Each point's speed is the lowest of its limit, the curve's (`sqrt(lateral / |k|)`), what
/// the car can reach from now at `max_acceleration`, and what still lets it meet every
/// limit ahead at `max_deceleration`. Then the acceleration of each step
/// (`(v1² − v0²) / 2ds`) and the time (`2ds / (v0 + v1)`, exact for a constant acceleration,
/// from rest too). The arrays end at the first stop.
///
/// Empty for an empty strip, lists of different lengths, or any NaN or infinite position,
/// heading, limit or speed now. A speed now below 0 (reversing) counts as 0.
#[must_use]
pub fn profile(strip: &Strip, speed_now: f64, limits: &Limits) -> Trajectory {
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
        || !speed_now.is_finite()
    {
        return Trajectory::default();
    }

    // The points, without repeats; each segment's length.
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
    let (x, y, heading, limit) = (
        pick(&strip.x),
        pick(&strip.y),
        pick(&strip.heading),
        pick(&strip.speed_limit),
    );
    let ds: Vec<f64> = x
        .windows(2)
        .zip(y.windows(2))
        .map(|(a, b)| hypot(a[1] - a[0], b[1] - b[0]))
        .collect();
    let curvature = curvatures(&heading, &ds);

    // The cap at each point: its limit and its curve.
    let cap: Vec<f64> = limit
        .iter()
        .zip(&curvature)
        .map(|(&v, &k)| v.max(0.0).min(limits.curve_speed(k)))
        .collect();

    // Backward: the fastest at each point that still meets every cap ahead.
    let (a, d) = (limits.max_acceleration, limits.max_deceleration);
    let mut reach = cap.clone();
    for i in (0..ds.len()).rev() {
        reach[i] = reach[i].min((reach[i + 1].powi(2) + 2.0 * d * ds[i]).sqrt());
    }

    // Forward, from the speed now: never faster than `a` allows, never slower than `d`.
    let mut speed = Vec::with_capacity(x.len());
    speed.push(speed_now.max(0.0));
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

    Trajectory {
        spacing: strip.spacing,
        x: x[..count].to_vec(),
        y: y[..count].to_vec(),
        heading: heading[..count].to_vec(),
        speed: speed[..count].to_vec(),
        accel,
        time,
        curvature: curvature[..count].to_vec(),
    }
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

    const EPS: f64 = 1e-9;

    fn limits(a: f64, d: f64, lat: f64) -> Limits {
        Limits::new(a, d, lat).expect("valid limits")
    }

    /// A straight strip along x: a point every `spacing` m to `length`, with limits.
    fn straight(length: f64, spacing: f64, limit: impl Fn(f64) -> f64) -> Strip {
        let n = (length / spacing).round() as usize + 1;
        let s: Vec<f64> = (0..n).map(|i| i as f64 * spacing).collect();
        Strip {
            spacing,
            x: s.clone(),
            y: vec![0.0; n],
            heading: vec![0.0; n],
            speed_limit: s.iter().map(|&s| limit(s)).collect(),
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
}
