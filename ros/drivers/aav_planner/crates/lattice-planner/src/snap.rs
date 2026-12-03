//! The goal snap (`goal_snap:=line`, 29 Nov, a challenger; off by default): a goal just
//! beside the start's line is planned to the point on that line beside it.
//!
//! Why: on a straight the lattice swerves 0.8 m out and back in the last 8 m
//! (docs/history/league-results-2026-11-29.md, "The goal snap"). Three causes, all Nav2's:
//!
//! | Cause | When | What `line` does |
//! |---|---|---|
//! | the search must reach the goal's **cell**, and its moves (16 headings, a 3.6 m radius) shift no less than about 0.55 m in an S | the goal is in another cell row from the start's line (a goal on a cell edge, the car 1 cm the other side) | plans to the point on the start's line beside the goal ([`snapped`]) |
//! | the curve estimate measures from a node's cell **corner** to the goal's **exact** point, rounded | the goal sits more than half a cell across its row (0.6-0.96 of it): every node on the straight reads one row off, and an S wins | measures from the goal's cell corner too (`search.rs`, the lattice only) |
//! | the straight moves step a whole number of cells, so they can hop over the goal's cell | a long leg (the league's 105 m west leg), even with the car on the goal's line | when the goal faces the start's own bin and the car fits all along it, the plan **is** the straight line ([`Snap::straight`]; `Planner::plan`) |
//!
//! Any one alone leaves a swerve. The line runs along the start's heading **bin**, not
//! the car's yaw: 1.3 degrees off over 105 m is 2.4 m.
//!
//! ```text
//!   start ●━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━ ◆ planned to (the start's line)
//!   ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ◇ the asked goal (< one cell beside)
//!                                              a cell edge
//! ```
//!
//! The snap only applies when all three hold:
//!
//! | Test | Why |
//! |---|---|
//! | the goal's heading is within one heading bin of the start's | a goal facing another way needs a turn anyway |
//! | the goal lies ahead of the start | a goal behind is a turn or a reverse |
//! | the goal is less than one cell beside the start's line | a bigger offset is a real lane change |
//!
//! The navigator's goal checker still judges against the asked goal (1.0 m), so the car
//! stops up to one cell beside it.
//!
//! The start needs no snap of its own: the search starts from the car's exact pose, and a
//! straight run stays on the start's line, so only the goal's cell decides. Snapping the
//! goal onto that line puts it in the start's row whichever side of an edge either sits;
//! a start on an edge with the goal mid-cell is the same case, mirrored. Snapping the
//! start's cell instead would plan from where the car is not.

use std::str::FromStr;

use crate::curves::wrap;
use crate::Pose;

/// Whether the planner snaps a goal just beside the start's line onto it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GoalSnap {
    /// Plan to the asked goal (Nav2's way, the default).
    #[default]
    Off,
    /// Plan to the point on the start's line beside the goal, when [`snapped`] says so.
    Line,
}

impl FromStr for GoalSnap {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim() {
            "" | "off" => Ok(Self::Off),
            "line" => Ok(Self::Line),
            other => Err(format!("goal_snap {other:?}: off or line")),
        }
    }
}

/// The index in `headings` (rad) nearest `yaw`.
fn nearest(headings: &[f64], yaw: f64) -> Option<usize> {
    headings
        .iter()
        .enumerate()
        .min_by(|a, b| wrap(yaw - a.1).abs().total_cmp(&wrap(yaw - b.1).abs()))
        .map(|(i, _)| i)
}

/// Where a snapped plan goes ([`snapped`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Snap {
    /// The goal to plan to: on the start's line, as far ahead as the asked goal, facing
    /// the asked goal's way.
    pub goal: Pose,
    /// rad: the line's heading, the start's heading bin (the way the lattice's straight
    /// moves go, not the car's own yaw: 1 degree off over 100 m is 1.7 m).
    pub line: f64,
    /// The goal faces the start's own bin, so a straight line along it is the whole plan
    /// if the car fits all the way.
    pub straight: bool,
}

/// The goal to plan to instead of `goal`, or `None` to plan to `goal` itself.
///
/// `cell`: the planner's cells (m); `headings`: its heading bins (rad). The start's line
/// runs from the start along its heading bin. A snap when the goal faces within one bin
/// of the start, lies ahead, and is less than one `cell` beside that line (on it counts).
#[must_use]
pub fn snapped(start: &Pose, goal: &Pose, cell: f64, headings: &[f64]) -> Option<Snap> {
    let n = headings.len();
    let (a, b) = (nearest(headings, start.yaw)?, nearest(headings, goal.yaw)?);
    let bins_apart = a.abs_diff(b).min(n - a.abs_diff(b));
    if bins_apart > 1 {
        return None;
    }
    let line = headings[a];
    let (sin, cos) = line.sin_cos();
    let (dx, dy) = (goal.x - start.x, goal.y - start.y);
    let ahead = dx * cos + dy * sin;
    let beside = dy * cos - dx * sin;
    if ahead <= 0.0 || beside.abs() >= cell {
        return None;
    }
    Some(Snap {
        goal: Pose::new(start.x + ahead * cos, start.y + ahead * sin, goal.yaw),
        line,
        straight: bins_apart == 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    /// 16 even bins, as near the lattice's as matters here.
    fn sixteen() -> Vec<f64> {
        (0..16).map(|k| wrap(f64::from(k) * PI / 8.0)).collect()
    }

    #[test]
    fn a_goal_just_beside_the_line_moves_onto_it() {
        let h = sixteen();
        let start = Pose::new(-30.0, -0.01, 0.0);
        let goal = Pose::new(10.0, 0.0, 0.0);
        let s = snapped(&start, &goal, 0.25, &h).expect("snapped");
        assert!(s.straight);
        let s = s.goal;
        assert!((s.x - 10.0).abs() < 1e-9 && (s.y + 0.01).abs() < 1e-9 && s.yaw == 0.0);
        // The car 1 degree off its bin: the line is the bin's, not the car's yaw.
        let start = Pose::new(-30.0, -0.01, 1f64.to_radians());
        let s = snapped(&start, &goal, 0.25, &h).expect("snapped").goal;
        assert!((s.y + 0.01).abs() < 1e-9, "{s:?}");
        // At an angle: still on the start's line, as far ahead.
        let yaw = PI / 8.0;
        let start = Pose::new(0.0, 0.0, yaw);
        let on = Pose::new(20.0 * yaw.cos(), 20.0 * yaw.sin(), yaw);
        let goal = Pose::new(on.x - 0.1 * yaw.sin(), on.y + 0.1 * yaw.cos(), yaw);
        let s = snapped(&start, &goal, 0.25, &h).expect("snapped").goal;
        assert!((s.x - on.x).abs() < 1e-9 && (s.y - on.y).abs() < 1e-9);
    }

    #[test]
    fn only_a_goal_ahead_facing_the_same_way_and_within_a_cell() {
        let h = sixteen();
        let start = Pose::new(0.0, 0.0, 0.0);
        let at = |x, y, yaw| snapped(&start, &Pose::new(x, y, yaw), 0.25, &h);
        assert!(at(20.0, 0.3, 0.0).is_none(), "more than a cell beside");
        assert!(at(20.0, 0.25, 0.0).is_none(), "a whole cell beside");
        assert!(
            at(20.0, 0.0, 0.0).is_some_and(|s| s.straight),
            "on the line"
        );
        assert!(at(-20.0, 0.1, 0.0).is_none(), "behind");
        assert!(at(20.0, 0.1, PI / 4.0).is_none(), "two bins round");
        assert!(at(20.0, 0.1, PI).is_none(), "facing back");
        assert!(
            at(20.0, 0.1, PI / 8.0).is_some_and(|s| !s.straight),
            "one bin round"
        );
        assert!(at(20.0, 0.1, -PI / 8.0).is_some(), "one bin the other way");
        assert!(
            snapped(
                &Pose::new(0.0, 0.0, PI),
                &Pose::new(-20.0, 0.1, -PI + 0.1),
                0.25,
                &h
            )
            .is_some(),
            "one bin across the wrap at pi"
        );
    }

    #[test]
    fn it_reads_off_or_line() {
        assert_eq!("off".parse(), Ok(GoalSnap::Off));
        assert_eq!("".parse(), Ok(GoalSnap::Off));
        assert_eq!("line".parse(), Ok(GoalSnap::Line));
        assert!("lane".parse::<GoalSnap>().is_err());
    }
}
