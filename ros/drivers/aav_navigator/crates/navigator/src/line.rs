//! Keep the line (`replan_from:=path`, 29 Nov): a replan for the same goal starts on the
//! old path, a little ahead of the car, not at the car.
//!
//! ```text
//!   old path  ●──────────────●━━━━━━━━━━━━━━━━━━━━━━━━━▶ goal
//!                       q    start: `ahead` m on       new plan from here
//!                       ▲
//!                      car (0.3 m off)  the new path = old q..start + the new plan
//! ```
//!
//! Planning from the car keeps each follower's error: on an empty map the new plan is a
//! straight line at the car's own offset (a ratchet, `docs/history/league-results-2026-11-29.md`
//! "Straight lines"). Planning from the old line pulls the follower back to it.

use crate::Pose;

/// Why the old path can't be kept: plan from the car instead.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NoRejoin {
    /// No old path (or one pose only).
    NoPath,
    /// The car is this many metres from the old path: more than the limit.
    TooFar(f64),
    /// The old path ends before `ahead` m past the car.
    NearTheEnd,
    /// The old path reverses between the car and the start (a cusp, or a reverse leg).
    Reverses,
}

impl std::fmt::Display for NoRejoin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoPath => f.write_str("no old path"),
            Self::TooFar(gap) => write!(f, "the car is {gap:.2} m off the old path"),
            Self::NearTheEnd => f.write_str("the old path ends too soon"),
            Self::Reverses => f.write_str("the old path reverses ahead"),
        }
    }
}

/// Where the new plan starts, and the old path's stretch that leads there.
#[derive(Debug, Clone, PartialEq)]
pub struct Rejoin {
    /// The planner's start (`use_start`): on the old path, `ahead` m past the car's
    /// nearest point, facing as the path faces there.
    pub start: Pose,
    /// The old path from the car's nearest point to `start` (both ends included): the
    /// new path begins with it, so the follower sees a line from beside the car.
    pub lead: Vec<Pose>,
    /// m from the car to the old path.
    pub gap: f64,
    /// m along the old path from beside the car to its end: a new path much longer than
    /// this is a detour ([`detour`]).
    pub left: f64,
}

/// The old path's start for a replan: the car's nearest point on `path` (on its segments,
/// not only its poses), walked on `ahead` m. Refused when the car is more than `max_gap`
/// m from the path, when the path ends within `ahead`, or when it reverses on the way.
///
/// # Errors
///
/// [`NoRejoin`]: why the car's own pose must be the start.
pub fn rejoin(path: &[Pose], car: &Pose, ahead: f64, max_gap: f64) -> Result<Rejoin, NoRejoin> {
    let (seg, q, gap) = project(path, car).ok_or(NoRejoin::NoPath)?;
    if gap > max_gap {
        return Err(NoRejoin::TooFar(gap));
    }
    let mut lead = vec![q];
    let mut left = ahead.max(0.0);
    for (k, w) in path.windows(2).enumerate().skip(seg) {
        let (a, b) = (w[0], w[1]);
        if reverses(&a, &b) {
            return Err(NoRejoin::Reverses);
        }
        let here = if k == seg { q } else { a };
        let len = here.distance(&b);
        if len >= left {
            let s = if len > 0.0 { left / len } else { 0.0 };
            // Where along a..b the start lies, for its heading.
            let whole = a.distance(&b);
            let u = if whole > 0.0 {
                (a.distance(&here) + left) / whole
            } else {
                1.0
            };
            let start = Pose::new(
                here.x + (b.x - here.x) * s,
                here.y + (b.y - here.y) * s,
                lerp_angle(a.yaw, b.yaw, u.clamp(0.0, 1.0)),
            );
            if lead.last().is_none_or(|p| p.distance(&start) > 1e-9) {
                lead.push(start);
            }
            let left = q.distance(&path[seg + 1]) + crate::path::length(&path[seg + 1..]);
            return Ok(Rejoin {
                start,
                lead,
                gap,
                left,
            });
        }
        left -= len;
        if len > 1e-9 {
            lead.push(b);
        }
    }
    Err(NoRejoin::NearTheEnd)
}

/// m the joined path is longer than the old path's rest: a plan from 2 m on that must
/// loop back to make the goal's heading (the lot's left turn, 29 Nov) is a detour; a
/// plan from the car would not be.
#[must_use]
pub fn detour(joined: &[Pose], rejoin: &Rejoin) -> f64 {
    crate::path::length(joined) - rejoin.left
}

/// The lead, then the new plan, as one path: the plan's first pose is dropped when it is
/// the lead's last (the planner starts at `start`).
#[must_use]
pub fn join(lead: &[Pose], plan: &[Pose]) -> Vec<Pose> {
    let skip = match (lead.last(), plan.first()) {
        (Some(end), Some(first)) if end.distance(first) < 0.01 => 1,
        _ => 0,
    };
    lead.iter().chain(plan.iter().skip(skip)).copied().collect()
}

/// The car's nearest point on the path's segments: (segment, the point, the distance).
/// None: fewer than two poses.
fn project(path: &[Pose], car: &Pose) -> Option<(usize, Pose, f64)> {
    if path.len() < 2 {
        return None;
    }
    path.windows(2)
        .enumerate()
        .map(|(i, w)| {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 0.0 {
                (((car.x - a.x) * dx + (car.y - a.y) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let q = Pose::new(a.x + t * dx, a.y + t * dy, lerp_angle(a.yaw, b.yaw, t));
            (i, q, q.distance(car))
        })
        .min_by(|x, y| x.2.total_cmp(&y.2))
}

/// The segment a -> b is driven backwards: the way it goes is against the poses' facing.
fn reverses(a: &Pose, b: &Pose) -> bool {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    if dx.hypot(dy) < 1e-6 {
        return false;
    }
    dx * a.yaw.cos() + dy * a.yaw.sin() < 0.0
}

/// The angle a fraction `u` of the short way from `a` to `b`.
fn lerp_angle(a: f64, b: f64, u: f64) -> f64 {
    let d = (b - a).sin().atan2((b - a).cos());
    let y = a + d * u;
    y.sin().atan2(y.cos())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Along x, a pose every 0.5 m, 0..=20 m.
    fn road() -> Vec<Pose> {
        (0..=40)
            .map(|i| Pose::new(i as f64 * 0.5, 0.0, 0.0))
            .collect()
    }

    #[test]
    fn the_start_is_ahead_on_the_line_not_at_the_car() {
        // The car 0.4 m to the left of the line at x = 5.2.
        let r = rejoin(&road(), &Pose::new(5.2, 0.4, 0.05), 2.0, 1.5).unwrap();
        assert!((r.start.x - 7.2).abs() < 1e-9 && r.start.y.abs() < 1e-12);
        assert!(r.start.yaw.abs() < 1e-12);
        assert!((r.gap - 0.4).abs() < 1e-9);
        // The lead runs from beside the car to the start along the old line.
        assert!((r.lead[0].x - 5.2).abs() < 1e-9);
        assert_eq!(r.lead.last(), Some(&r.start));
        assert!(r.lead.windows(2).all(|w| w[1].x > w[0].x && w[1].y == 0.0));
        assert!((crate::path::length(&r.lead) - 2.0).abs() < 1e-9);
        assert!((r.left - 14.8).abs() < 1e-9);
        // The old line's rest again: no detour; a loop of 10 m more: 10 m.
        let rest: Vec<Pose> = road().into_iter().filter(|p| p.x >= 7.2).collect();
        assert!(detour(&join(&r.lead, &rest), &r).abs() < 1e-9);
        let mut looped = rest.clone();
        looped.extend([Pose::new(20.0, 5.0, 0.0), Pose::new(20.0, 0.0, 0.0)]);
        assert!((detour(&join(&r.lead, &looped), &r) - 10.0).abs() < 1e-9);
    }

    #[test]
    fn too_far_near_the_end_or_no_path_falls_back_to_the_car() {
        let far = rejoin(&road(), &Pose::new(5.0, 1.6, 0.0), 2.0, 1.5);
        assert!(matches!(far, Err(NoRejoin::TooFar(g)) if (g - 1.6).abs() < 1e-9));
        assert_eq!(
            rejoin(&road(), &Pose::new(19.0, 0.0, 0.0), 2.0, 1.5),
            Err(NoRejoin::NearTheEnd)
        );
        assert_eq!(
            rejoin(&[], &Pose::default(), 2.0, 1.5),
            Err(NoRejoin::NoPath)
        );
        assert_eq!(
            rejoin(&road()[..1], &Pose::default(), 2.0, 1.5),
            Err(NoRejoin::NoPath)
        );
    }

    #[test]
    fn a_cusp_ahead_falls_back_to_the_car() {
        // Forward to x = 3, then backwards (facing +x, going -x) to x = 0.
        let mut path: Vec<Pose> = (0..=6)
            .map(|i| Pose::new(i as f64 * 0.5, 0.0, 0.0))
            .collect();
        path.extend((0..6).rev().map(|i| Pose::new(i as f64 * 0.5, 0.0, 0.0)));
        assert_eq!(
            rejoin(&path, &Pose::new(2.0, 0.1, 0.0), 2.0, 1.5),
            Err(NoRejoin::Reverses)
        );
        // Far enough before it: fine.
        assert!(rejoin(&path, &Pose::new(0.2, 0.1, 0.0), 2.0, 1.5).is_ok());
    }

    #[test]
    fn on_a_bend_the_start_faces_as_the_path_does() {
        // A quarter circle of radius 10 m, left, a pose every ~0.26 m.
        let path: Vec<Pose> = (0..=60)
            .map(|i| {
                let a = i as f64 / 60.0 * std::f64::consts::FRAC_PI_2;
                Pose::new(10.0 * a.sin(), 10.0 - 10.0 * a.cos(), a)
            })
            .collect();
        let car = Pose::new(10.2 * 0.3f64.sin(), 10.0 - 10.2 * 0.3f64.cos(), 0.3); // 0.2 m outside
        let r = rejoin(&path, &car, 2.0, 1.5).unwrap();
        // 2 m of arc further on: 0.3 + 0.2 rad.
        assert!((r.start.yaw - 0.5).abs() < 0.01, "{}", r.start.yaw);
        assert!(
            (r.start.distance(&Pose::new(
                10.0 * 0.5f64.sin(),
                10.0 - 10.0 * 0.5f64.cos(),
                0.0
            ))) < 0.02
        );
    }

    #[test]
    fn join_drops_the_plans_repeated_first_pose() {
        let lead = vec![Pose::new(0.0, 0.0, 0.0), Pose::new(1.0, 0.0, 0.0)];
        let plan = vec![Pose::new(1.0, 0.0, 0.0), Pose::new(2.0, 0.0, 0.0)];
        assert_eq!(join(&lead, &plan).len(), 3);
        let apart = vec![Pose::new(1.5, 0.0, 0.0)];
        assert_eq!(join(&lead, &apart).len(), 3);
        assert_eq!(join(&[], &plan), plan);
    }
}
