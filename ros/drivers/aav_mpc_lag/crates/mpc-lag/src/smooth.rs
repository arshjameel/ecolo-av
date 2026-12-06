//! A calmer line to follow: the one MPC's default (`mpc_lag.reference: smooth`, 3 Dec).
//!
//! The planner's path has small bends a lattice leaves: a step sideways of a cell, a
//! heading that jumps at a vertex. The MPC follows each one faithfully, one best answer a
//! tick, and every small bend becomes steering: sway (league 2 Dec, "The MPC's sway").
//! Here the path is smoothed before the MPC sees it:
//!
//! ```text
//!    raw      ──┐  ┌──────┐     ┌───      a step of a cell, a vertex: steering
//!               └──┘      └─────┘
//!    smooth   ──╮__╭──────╮_____╭───      each point the weighted mean of its
//!                                         neighbours within ±window m
//! ```
//!
//! | Step | What |
//! |---|---|
//! | Resample | a point every [`STEP`] m along the path |
//! | Average | each point the mean of its neighbours within ±`window` m, weighted by a triangle (the nearest most). Near an end the window shrinks to the room there, so both ends stay where they are |
//! | Keep | the goal's heading; the curvature window (`bend`) |
//!
//! A straight line stays exactly straight. A bend of radius R moves inward by about
//! window² / (12 R) (0.04 m for window 2 m round R = 8 m).

use crate::path::Path;

/// m between the smoothed path's points.
pub const STEP: f64 = 0.1;
/// m either side: the default window (2 Dec: 0.5 to 3 m tried on the pretend car; under 1 m
/// barely helps, 3 m cuts the U-turn's bends).
pub const WINDOW: f64 = 2.0;

/// The line the MPC follows (`mpc_lag.reference`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Reference {
    /// The planner's path as it comes.
    Raw,
    /// The path smoothed: each point the mean of its neighbours within ±`window` m (the
    /// default, ±[`WINDOW`]).
    Smooth {
        /// m either side.
        window: f64,
    },
}

impl Default for Reference {
    fn default() -> Self {
        Reference::Smooth { window: WINDOW }
    }
}

impl Reference {
    /// The path this reference follows: the same one for `Raw`.
    #[must_use]
    pub fn apply(self, path: Path) -> Path {
        match self {
            Reference::Raw => path,
            Reference::Smooth { window } => smoothed(&path, window),
        }
    }

    /// Its numbers make sense: a window above 0.
    #[must_use]
    pub fn valid(self) -> bool {
        match self {
            Reference::Raw => true,
            Reference::Smooth { window } => window.is_finite() && window > 0.0,
        }
    }

    /// The launch's word, `raw` or `smooth` (with this `window`, m); `None` for another.
    #[must_use]
    pub fn from_name(name: &str, window: f64) -> Option<Self> {
        match name {
            "raw" => Some(Reference::Raw),
            "smooth" => Some(Reference::Smooth { window }),
            _ => None,
        }
    }

    /// `raw` or `smooth` (the launch's word).
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Reference::Raw => "raw",
            Reference::Smooth { .. } => "smooth",
        }
    }
}

/// `path` smoothed over ±`window` m (module docs). A path shorter than two steps, or a
/// window under a step, comes back as it was.
#[must_use]
pub fn smoothed(path: &Path, window: f64) -> Path {
    let length = path.length();
    let half = (window / STEP).round() as usize;
    if length < 2.0 * STEP || half == 0 {
        return path.clone();
    }
    let count = (length / STEP).ceil() as usize;
    let along: Vec<f64> = (0..=count).map(|i| (i as f64 * STEP).min(length)).collect();
    let raw: Vec<(f64, f64)> = along.iter().map(|&s| path.point_at(s)).collect();
    let last = raw.len() - 1;
    let points: Vec<(f64, f64)> = (0..=last)
        .map(|i| {
            // The window shrinks near each end, so the ends stay put.
            let h = half.min(i).min(last - i);
            let (mut x, mut y, mut total) = (0.0, 0.0, 0.0);
            for (j, &(px, py)) in raw[i - h..=i + h].iter().enumerate() {
                let w = (h + 1 - j.abs_diff(h)) as f64;
                x += w * px;
                y += w * py;
                total += w;
            }
            (x / total, y / total)
        })
        .collect();
    let poses: Vec<(f64, f64, f64)> = points
        .iter()
        .enumerate()
        .map(|(i, &(x, y))| {
            let yaw = match points.get(i + 1) {
                Some(&(nx, ny)) => (ny - y).atan2(nx - x),
                None => path.goal_yaw(),
            };
            (x, y, yaw)
        })
        .collect();
    // Every point a number (the path's were): it can't fail.
    Path::with_bend(&poses, path.bend()).unwrap_or_else(|_| path.clone())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn poses(f: impl Fn(f64) -> (f64, f64), length: f64) -> Vec<(f64, f64, f64)> {
        let n = (length / 0.05) as usize;
        (0..=n)
            .map(|i| {
                let (x, y) = f(i as f64 * 0.05);
                (x, y, 0.0)
            })
            .collect()
    }

    #[test]
    fn a_straight_line_stays_straight_and_its_ends_stay_put() {
        let path = Path::new(&poses(|s| (s, 0.0), 20.0)).unwrap();
        let smooth = smoothed(&path, 2.0);
        assert!(smooth.points().iter().all(|p| p.1.abs() < 1e-12));
        assert!((smooth.length() - path.length()).abs() < 1e-9);
        assert_eq!(smooth.points()[0], path.points()[0]);
        assert!((smooth.end().0 - path.end().0).abs() < 1e-12);
    }

    #[test]
    fn a_step_of_a_cell_becomes_a_gentle_slope() {
        // 0.2 m sideways over 0.1 m at x = 10: a heading of 63 degrees for a moment.
        let step = |s: f64| (s, if s < 10.0 { 0.0 } else { 0.2 });
        let path = Path::new(&poses(step, 20.0)).unwrap();
        let smooth = smoothed(&path, 2.0);
        let steepest = |p: &Path| {
            (0..200)
                .map(|i| p.heading_at(i as f64 * 0.1).abs())
                .fold(0.0, f64::max)
        };
        assert!(steepest(&path) > 1.0);
        assert!(steepest(&smooth) < 0.2, "{}", steepest(&smooth));
        // Still between the two levels, and on them away from the step.
        assert!(smooth
            .points()
            .iter()
            .all(|p| (-1e-9..=0.2 + 1e-9).contains(&p.1)));
        assert!(smooth.project((5.0, 0.0), 0, 20.0).cross.abs() < 1e-9);
        assert!(smooth.project((15.0, 0.2), 0, 20.0).cross.abs() < 1e-9);
    }

    #[test]
    fn a_bend_moves_in_a_little_and_keeps_its_curvature() {
        let r = 8.0;
        let arc = |s: f64| (r * (s / r).sin(), r - r * (s / r).cos());
        let path = Path::new(&poses(arc, r * PI)).unwrap();
        let smooth = smoothed(&path, 2.0);
        let mid = smooth.point_at(smooth.length() / 2.0);
        let inward = r - (mid.0.hypot(mid.1 - r));
        assert!(inward > 0.0 && inward < 0.06, "{inward} m in");
        let k = smooth.curvature_at(smooth.length() / 2.0);
        assert!((k - 1.0 / r).abs() < 0.01, "{k}");
        assert_eq!(smooth.goal_yaw(), path.goal_yaw());
    }

    #[test]
    fn raw_is_the_path_itself_and_a_bad_window_is_refused() {
        let path = Path::new(&poses(|s| (s, 0.1 * s.sin()), 10.0)).unwrap();
        assert_eq!(Reference::Raw.apply(path.clone()), path);
        assert!(!Reference::Smooth { window: 0.0 }.valid());
        assert!(!Reference::Smooth { window: f64::NAN }.valid());
        assert!(Reference::Smooth { window: 1.0 }.valid());
        assert_eq!(Reference::Smooth { window: 1.0 }.name(), "smooth");
        assert_eq!(
            Reference::from_name("smooth", 2.0),
            Some(Reference::Smooth { window: 2.0 })
        );
        assert_eq!(Reference::from_name("raw", 2.0), Some(Reference::Raw));
        assert_eq!(Reference::from_name("wiggly", 2.0), None);
        let short = Path::new(&[(0.0, 0.0, 0.0), (0.1, 0.0, 0.0)]).unwrap();
        assert_eq!(smoothed(&short, 2.0), short);
    }
}
