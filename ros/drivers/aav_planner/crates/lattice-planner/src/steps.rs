//! Far goals in steps (TODO 175, the three levels' step 3): when the goal is off the
//! costmap (a global costmap made of the chunks round the car), plan to the farthest
//! point of the way there that is on it, and again as the car goes.
//!
//! ```text
//!   ┌──────────────── the costmap (the chunks held) ───────────┐
//!   │  car ════ the route level's way (the lane line) ═══ ✕ ←──┼── EDGE_MARGIN
//!   └──────────────────────────────────────────────────────────┘ ═══════ ▶ goal
//!                                     plan to ✕ now; the chunks follow the car
//! ```
//!
//! The route level (the lane map's road graph, or a straight line off it) always covers
//! the whole way; only the middle level is cut to what is loaded.
//!
//! Off the lane map, where the step goes is [`FarStep`]: on the straight line to the goal
//! ([`toward`], the lattice's), or at the end of the cheapest way over the costmap's
//! cells to the cell nearest the goal ([`toward_on_grid`], Hybrid-A*'s since 2 Dec). On a
//! bend the straight line leaves the road: its step was a point on the road's edge,
//! facing off the road, and the search spent its whole budget on it (the 2 Dec league,
//! University's "round the bend south": 1,000,000 iterations, no path).
//!
//! ```text
//!   car ══╗           straight: ✕ where the line last meets free ground, on the edge
//!         ║ ✕ · · ·
//!         ╚══╗    · · · ▶ goal
//!            ║          grid: ✱ down the road, the free cell nearest the goal
//!            ✱
//! ```

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::str::FromStr;

use costmap::cost::{INSCRIBED, NO_INFORMATION};
use costmap::Grid;

use crate::{Plan, PlanError, Planner, Pose};

/// How a step toward a goal off the costmap is chosen, off the lane map.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FarStep {
    /// On the straight line to the goal ([`toward`]): the lattice's, as since 16 Nov.
    #[default]
    Straight,
    /// At the end of the cheapest way over the costmap's cells ([`toward_on_grid`]),
    /// the straight line's step if that finds none: Hybrid-A*'s (2 Dec).
    Grid,
}

impl FromStr for FarStep {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim() {
            "" | "straight" => Ok(Self::Straight),
            "grid" => Ok(Self::Grid),
            other => Err(format!("far_step {other:?}: straight or grid")),
        }
    }
}

/// m: a step's end stays this far inside the costmap's edge, past the inflation's reach
/// (3 m), so walls just off the costmap can't be missed near it, with room to join.
/// Only a goal off the grid is cut: one on it, however near its edge, is planned to as
/// before (the test lot's goals are 5-8 m from its map's edge: cut, the car never got
/// there, 16 Nov).
pub const EDGE_MARGIN: f64 = 10.0;
/// m between the points tried along a straight way.
const STEP: f64 = 0.5;

/// Is (`x`, `y`) on `grid`, at least `margin` m from its edge?
#[must_use]
pub fn inside(grid: &Grid, x: f64, y: f64, margin: f64) -> bool {
    let (x1, y1) = grid.end();
    x >= grid.origin_x + margin
        && y >= grid.origin_y + margin
        && x <= x1 - margin
        && y <= y1 - margin
}

/// Where a way (in driving order) first leaves `grid` (less than `margin` m from its edge):
/// the index of its last pose before that. `None` when it never leaves, or the first pose
/// is already out.
#[must_use]
pub fn last_inside(grid: &Grid, way: &[Pose], margin: f64) -> Option<usize> {
    let out = way.iter().position(|p| !inside(grid, p.x, p.y, margin))?;
    out.checked_sub(1)
}

/// A cell the planner may end on: not lethal nor inscribed (unknown is allowed, as
/// `allow_unknown`).
fn free(grid: &Grid, x: f64, y: f64) -> bool {
    let c = grid.cost_at(x, y, NO_INFORMATION);
    c < INSCRIBED || c == NO_INFORMATION
}

/// Off the lane map: the step toward a far `goal` straight from `start`, the farthest
/// point on the line that is on `grid` (`margin` m in) and free, facing along the line.
/// `None` when the goal is on the grid already, or no such point is.
#[must_use]
pub fn toward(grid: &Grid, start: &Pose, goal: &Pose, margin: f64) -> Option<Pose> {
    if inside(grid, goal.x, goal.y, 0.0) {
        return None;
    }
    let (dx, dy) = (goal.x - start.x, goal.y - start.y);
    let length = dx.hypot(dy);
    if length < STEP {
        return None;
    }
    let yaw = dy.atan2(dx);
    let at = |s: f64| Pose::new(start.x + dx * s / length, start.y + dy * s / length, yaw);
    let n = (length / STEP) as usize;
    let last = (0..=n)
        .map(|k| at(k as f64 * STEP))
        .take_while(|p| inside(grid, p.x, p.y, margin))
        .count()
        .checked_sub(1)?;
    (1..=last)
        .rev()
        .map(|k| at(k as f64 * STEP))
        .find(|p| free(grid, p.x, p.y))
}

/// m: the cells of the way over the grid (two of the maps' 0.25 m cells a side): a
/// quarter of the work, and a gap the car can't use is closed (a block is as dear as its
/// dearest cell).
const WAY_CELL: f64 = 0.5;
/// The step ends on a cell cheaper than this: at least about 1.2 m from a wall with the
/// global inflation (3 m, scaling 1), not on the road's edge.
const STEP_COST: u8 = 128;
/// m back along the way that gives the step its heading.
const HEADING_SPAN: f64 = 2.0;

/// One cell waiting in [`way_on_grid`]'s search: its cost so far and index.
#[derive(Debug, Clone, Copy)]
struct Waiting {
    g: f32,
    index: usize,
}
impl PartialEq for Waiting {
    fn eq(&self, other: &Self) -> bool {
        self.g == other.g
    }
}
impl Eq for Waiting {}
impl PartialOrd for Waiting {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Waiting {
    // BinaryHeap pops the largest: the cheapest is the largest here.
    fn cmp(&self, other: &Self) -> Ordering {
        other.g.total_cmp(&self.g)
    }
}

/// The 8 neighbours of a cell, and the length of the step to each (cells).
const NEIGHBOURS: [(isize, isize, f32); 8] = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, std::f32::consts::SQRT_2),
    (-1, 1, std::f32::consts::SQRT_2),
    (1, -1, std::f32::consts::SQRT_2),
    (-1, -1, std::f32::consts::SQRT_2),
];

/// The cheapest way over `grid` from `start` to the cell nearest `goal` that is at least
/// `margin` m in from its edge: Dijkstra on [`WAY_CELL`] blocks, each as dear as its
/// dearest cell; lethal, inscribed and unknown closed (as the obstacle estimate); a step
/// costing its length times 1 + `cost_penalty` x cost / 252 (the estimate's), so the way
/// keeps to the middle of the road. The points (m), start first; `None` when the start is
/// off the grid or nothing that far in can be reached.
#[must_use]
pub fn way_on_grid(
    grid: &Grid,
    start: &Pose,
    goal: &Pose,
    margin: f64,
    cost_penalty: f64,
) -> Option<Vec<(f64, f64)>> {
    let scale = ((WAY_CELL / grid.resolution).round() as usize).max(1);
    let (w, h) = (grid.width.div_ceil(scale), grid.height.div_ceil(scale));
    let side = grid.resolution * scale as f64;
    let centre = |i: usize| {
        (
            grid.origin_x + ((i % w) as f64 + 0.5) * side,
            grid.origin_y + ((i / w) as f64 + 0.5) * side,
        )
    };
    let block = |bx: usize, by: usize| {
        let (x0, y0) = (bx * scale, by * scale);
        (y0..(y0 + scale).min(grid.height))
            .flat_map(|cy| (x0..(x0 + scale).min(grid.width)).map(move |cx| (cx, cy)))
            .map(|(cx, cy)| grid.get(cx, cy))
            .max()
            .unwrap_or(NO_INFORMATION)
    };
    let (sx, sy) = grid.cell(start.x, start.y)?;
    let first = (sy / scale) * w + sx / scale;
    let mut g = vec![f32::INFINITY; w * h];
    let mut parent: Vec<Option<usize>> = vec![None; w * h];
    let mut done = vec![false; w * h];
    let mut open = BinaryHeap::new();
    g[first] = 0.0;
    open.push(Waiting {
        g: 0.0,
        index: first,
    });
    let penalty = cost_penalty as f32 / 252.0;
    // The cell nearest the goal so far, far enough in: (its distance, index).
    let mut best: Option<(f64, usize)> = None;
    while let Some(Waiting { index, .. }) = open.pop() {
        if done[index] {
            continue;
        }
        done[index] = true;
        let (x, y) = centre(index);
        if inside(grid, x, y, margin) {
            let d = (goal.x - x).hypot(goal.y - y);
            if best.is_none_or(|(b, _)| d < b) {
                best = Some((d, index));
            }
        }
        let (bx, by) = ((index % w) as isize, (index / w) as isize);
        for &(dx, dy, length) in &NEIGHBOURS {
            let (nx, ny) = (bx + dx, by + dy);
            if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                continue;
            }
            let next = ny as usize * w + nx as usize;
            if done[next] {
                continue;
            }
            let cost = block(nx as usize, ny as usize);
            if cost >= INSCRIBED {
                continue;
            }
            let through = g[index] + length * (1.0 + penalty * f32::from(cost));
            if through < g[next] {
                g[next] = through;
                parent[next] = Some(index);
                open.push(Waiting {
                    g: through,
                    index: next,
                });
            }
        }
    }
    let (_, last) = best?;
    let mut way: Vec<(f64, f64)> = std::iter::successors(Some(last), |&i| parent[i])
        .map(centre)
        .collect();
    way.reverse();
    Some(way)
}

/// The step toward a far `goal` along [`way_on_grid`]'s way: the point nearest its end
/// on a cell cheaper than [`STEP_COST`] where the car `fits`, facing along the way.
/// `None` when the goal is on the grid already, or no such point is.
#[must_use]
pub fn toward_on_grid(
    grid: &Grid,
    start: &Pose,
    goal: &Pose,
    margin: f64,
    cost_penalty: f64,
    fits: &dyn Fn(&Pose) -> bool,
) -> Option<Pose> {
    if inside(grid, goal.x, goal.y, 0.0) {
        return None;
    }
    let way = way_on_grid(grid, start, goal, margin, cost_penalty)?;
    let back = ((HEADING_SPAN / WAY_CELL).round() as usize).max(1);
    // Never the start's own first metres: a step there would be no step.
    (back..way.len())
        .rev()
        .map(|k| {
            let (x, y) = way[k];
            let (px, py) = way[k - back];
            Pose::new(x, y, (y - py).atan2(x - px))
        })
        .find(|p| grid.cost_at(p.x, p.y, NO_INFORMATION) < STEP_COST && fits(p))
}

/// The planner to `goal`, or, when it is off `grid`, to the step its
/// [`Settings::far_step`](crate::Settings::far_step) picks: the plan, and whether it was
/// cut short.
///
/// # Errors
///
/// The planner's [`PlanError`].
pub fn plan_toward(
    planner: &Planner,
    grid: &Grid,
    start: &Pose,
    goal: &Pose,
    cancelled: &dyn Fn() -> bool,
) -> Result<(Plan, bool), PlanError> {
    let step = match planner.settings().far_step {
        FarStep::Straight => toward(grid, start, goal, EDGE_MARGIN),
        FarStep::Grid => {
            let fits = |p: &Pose| planner.fits(grid, p).unwrap_or(false);
            let cost_penalty = planner.settings().cost_penalty;
            toward_on_grid(grid, start, goal, EDGE_MARGIN, cost_penalty, &fits)
                .or_else(|| toward(grid, start, goal, EDGE_MARGIN))
        }
    };
    match step {
        Some(step) => planner
            .plan(grid, start, &step, cancelled)
            .map(|plan| (plan, true)),
        None => planner
            .plan(grid, start, goal, cancelled)
            .map(|plan| (plan, false)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use costmap::cost::{FREE, LETHAL};

    /// 100 x 60 m from (0, 0), 1 m cells, free.
    fn grid() -> Grid {
        Grid::new((0.0, 0.0), 1.0, 100, 60, FREE)
    }

    #[test]
    fn inside_keeps_off_the_edge() {
        let g = grid();
        assert!(inside(&g, 50.0, 30.0, 10.0));
        assert!(!inside(&g, 95.0, 30.0, 10.0));
        assert!(!inside(&g, -1.0, 30.0, 0.0));
        assert!(inside(&g, 100.0, 60.0, 0.0));
    }

    #[test]
    fn a_way_is_cut_where_it_leaves() {
        let g = grid();
        let way: Vec<Pose> = (0..20)
            .map(|k| Pose::new(10.0 + 10.0 * f64::from(k), 30.0, 0.0))
            .collect();
        // 90 m is the last at least 10 m in from x = 100.
        assert_eq!(last_inside(&g, &way, 10.0), Some(8));
        assert_eq!(last_inside(&g, &way[..5], 10.0), None);
        assert_eq!(last_inside(&g, &way[10..], 10.0), None, "starts outside");
    }

    #[test]
    fn a_far_goal_gives_the_farthest_free_point_on_the_way() {
        let mut g = grid();
        let start = Pose::new(10.0, 30.0, 0.0);
        let far = Pose::new(300.0, 30.0, 0.0);
        let step = toward(&g, &start, &far, 10.0).expect("a step");
        assert!((step.x - 90.0).abs() <= STEP && (step.y - 30.0).abs() < 1e-9);
        // A wall there: it backs off to a free cell.
        for y in 0..60 {
            for x in 86..=90 {
                g.set(x, y, LETHAL);
            }
        }
        let step = toward(&g, &start, &far, 10.0).expect("a step");
        assert!(step.x < 86.0 && step.x > 84.0, "{step:?}");
        // A goal on the grid: no step, even within the margin of its edge.
        assert!(toward(&g, &start, &Pose::new(40.0, 30.0, 0.0), 10.0).is_none());
        assert!(toward(&g, &start, &Pose::new(97.0, 55.0, 0.0), 10.0).is_none());
    }
}
