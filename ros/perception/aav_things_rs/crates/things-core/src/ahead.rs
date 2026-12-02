//! Where each thing will be: its constant-velocity Kalman filter run on with no new
//! sightings, so the doubt grows with time (rung 7 of the test ladder; Ben, 29 Nov).
//!
//! ```text
//!   now ●───► 0.5 s ○───► 1 s ◯───► 2 s ◯────► 3 s  (  )
//!        place: x + v t        doubt: sigma(t)² ≈ sigma0² + t² sigma_v² + t⁴/4 q
//! ```
//!
//! The same filter the tracker runs ([`crate::tracker::predict`], or its kind's model with
//! `per_kind`): nothing new is guessed here. `sigma` is the one-sigma doubt along the
//! place's widest direction (the larger eigenvalue of its 2 x 2 covariance), so a circle
//! of 2 sigma holds the thing about 86 % of the time, if the filter is honest.
//!
//! The behaviour planner's stop for people does **not** read this: it takes the worst
//! case, a person running at their top speed any way (`behaviour-core`'s `people`). This
//! is the likely case, for the screens and rung 7's answer.

use nalgebra::Matrix2;

use crate::tracker::{Track, Tracker};

/// A time ahead, s.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Seconds(pub f64);

/// The times each thing's place is given for (`/world/things`' `predicted`).
pub const HORIZONS: [Seconds; 4] = [Seconds(0.5), Seconds(1.0), Seconds(2.0), Seconds(3.0)];

/// One place ahead: when, where (odom), and how unsure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ahead {
    /// s on from the list's stamp.
    pub t: Seconds,
    /// m, odom.
    pub x: f64,
    /// m, odom.
    pub y: f64,
    /// m: one sigma, along the widest direction of the doubt.
    pub sigma: f64,
}

/// m: one sigma along the widest direction of a 2 x 2 covariance.
#[must_use]
pub fn widest_sigma(p: &Matrix2<f64>) -> f64 {
    let (a, b, d) = (p[(0, 0)], 0.5 * (p[(0, 1)] + p[(1, 0)]), p[(1, 1)]);
    let mid = 0.5 * (a + d);
    let half = (0.25 * (a - d) * (a - d) + b * b).sqrt();
    (mid + half).max(0.0).sqrt()
}

/// Where `track` will be at each of `times` (s on from the track's own state), by
/// `tracker`'s motion model; the doubt grows with each.
#[must_use]
pub fn ahead(tracker: &Tracker, track: &Track, times: &[Seconds]) -> Vec<Ahead> {
    times
        .iter()
        .map(|&t| {
            let (x, p) = tracker.predict_track(track, t.0.max(0.0));
            Ahead {
                t,
                x: x[0],
                y: x[1],
                sigma: widest_sigma(&p.fixed_view::<2, 2>(0, 0).into_owned()),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::groups::Group;

    fn walker(tracker: &mut Tracker, speed: f64, clouds: u32) {
        for k in 0..clouds {
            let t = f64::from(k) * 0.1;
            let g = Group {
                x: 10.0 + speed * t,
                y: 2.0,
                length: 0.5,
                width: 0.5,
                height: 1.8,
                cubes: 6,
            };
            tracker.step(t, &[g], [0.0, 0.0]);
        }
    }

    #[test]
    fn a_walker_is_carried_on_at_its_speed() {
        let mut tracker = Tracker::default();
        walker(&mut tracker, 1.5, 30);
        let track = &tracker.tracks[0];
        let out = ahead(&tracker, track, &HORIZONS);
        assert_eq!(out.len(), 4);
        for a in &out {
            let want = track.x[0] + 1.5 * a.t.0;
            assert!((a.x - want).abs() < 0.1, "{a:?} against {want}");
            assert!((a.y - 2.0).abs() < 0.05);
        }
    }

    #[test]
    fn the_doubt_grows_with_time() {
        let mut tracker = Tracker::default();
        walker(&mut tracker, 1.0, 30);
        let track = &tracker.tracks[0];
        let out = ahead(&tracker, track, &HORIZONS);
        assert!(out[0].sigma > track.position_sigma());
        assert!(out.windows(2).all(|w| w[1].sigma > w[0].sigma), "{out:?}");
        // 3 s on, 1.5 m/s² of acceleration noise: under t²/2 a = 6.75 m.
        assert!(out[3].sigma > 1.0 && out[3].sigma < 7.0, "{:?}", out[3]);
    }

    #[test]
    fn the_widest_sigma_is_the_larger_axis() {
        let p = Matrix2::new(4.0, 0.0, 0.0, 1.0);
        assert!((widest_sigma(&p) - 2.0).abs() < 1e-12);
        let tilted = Matrix2::new(2.5, 1.5, 1.5, 2.5);
        assert!((widest_sigma(&tilted) - 2.0).abs() < 1e-12);
    }
}
