//! The painted layer: costs a person drew by hand, in the map frame (rung 5 of the test
//! ladder, 29 Nov). Not sensed: nothing here comes from a sensor, so it never clears.
//!
//! | A painted cell | In the costmap |
//! |---|---|
//! | 0 | nothing |
//! | 1 to 252 | a soft cost, **added** after the inflation (as the lanes layer's), at most 252: never a wall; the global costmap only |
//! | 253 or 254 | lethal, before the inflation, so it is inflated as an obstacle; both costmaps |
//! | 255 | nothing (unknown is not painted) |
//!
//! Off until someone paints: the node takes it from a topic (`painted_topic`), and an empty
//! grid takes it away. A clear (the recovery's) forgets the sensors' marks, never the paint.

use crate::cost::{INSCRIBED, LETHAL, NO_INFORMATION};
use crate::grid::Grid;
use crate::transform::Pose2;

/// The most an added soft cost may make a cell: one under the inscribed cost.
const MAX_SUM: u8 = INSCRIBED - 1;

/// A hand-painted grid of costs in the map frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Painted {
    grid: Grid,
    /// m: the painted cells' corners in the map frame (x0, y0, x1, y1).
    reach: (f64, f64, f64, f64),
}

impl Painted {
    /// A painting from its costs, row by row from the origin corner (x fastest), as
    /// `nav2_msgs/Costmap` holds them. `None` if the size and data disagree, the cells
    /// have no size, or nothing is painted.
    #[must_use]
    pub fn from_costs(
        origin: (f64, f64),
        resolution: f64,
        width: usize,
        height: usize,
        costs: Vec<u8>,
    ) -> Option<Self> {
        if costs.len() != width * height || resolution <= 0.0 || width == 0 || height == 0 {
            return None;
        }
        if costs.iter().all(|&c| c == 0 || c == NO_INFORMATION) {
            return None;
        }
        let grid = Grid {
            origin_x: origin.0,
            origin_y: origin.1,
            resolution,
            width,
            height,
            data: costs,
        };
        let (x1, y1) = grid.end();
        Some(Self {
            reach: (origin.0, origin.1, x1, y1),
            grid,
        })
    }

    /// The painting in words: its corners and its lethal and soft cells.
    #[must_use]
    pub fn describe(&self) -> String {
        let lethal = self
            .grid
            .data
            .iter()
            .filter(|&&c| (INSCRIBED..NO_INFORMATION).contains(&c))
            .count();
        let soft = self
            .grid
            .data
            .iter()
            .filter(|&&c| c > 0 && c < INSCRIBED)
            .count();
        let (x0, y0, x1, y1) = self.reach;
        format!(
            "x {x0:.1} to {x1:.1} m, y {y0:.1} to {y1:.1} m: {lethal} lethal cells, {soft} soft"
        )
    }

    /// The painted cost at (x, y) in the map frame: 0 off the painting.
    #[must_use]
    pub fn at(&self, x: f64, y: f64) -> u8 {
        match self.grid.cost_at(x, y, 0) {
            NO_INFORMATION => 0,
            c => c,
        }
    }

    /// Does any of `into` (in a frame placed at `map_from_grid` in map) fall on the
    /// painting? Its four corners' box against the painting's.
    fn touches(&self, into: &Grid, map_from_grid: &Pose2) -> bool {
        let (ex, ey) = into.end();
        let corners = [
            (into.origin_x, into.origin_y),
            (ex, into.origin_y),
            (ex, ey),
            (into.origin_x, ey),
        ]
        .map(|p| map_from_grid.apply(p));
        let lo_x = corners.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let hi_x = corners
            .iter()
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let lo_y = corners.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let hi_y = corners
            .iter()
            .map(|p| p.1)
            .fold(f64::NEG_INFINITY, f64::max);
        let (x0, y0, x1, y1) = self.reach;
        lo_x <= x1 && hi_x >= x0 && lo_y <= y1 && hi_y >= y0
    }

    /// Each cell of `into` (a grid placed at `map_from_grid` in map), with the painted cost
    /// under its centre.
    fn each(&self, into: &mut Grid, map_from_grid: &Pose2, mut f: impl FnMut(&mut u8, u8)) {
        if !self.touches(into, map_from_grid) {
            return;
        }
        for cy in 0..into.height {
            for cx in 0..into.width {
                let (x, y) = map_from_grid.apply(into.centre(cx, cy));
                let painted = self.at(x, y);
                if painted != 0 {
                    let i = into.index(cx, cy);
                    f(&mut into.data[i], painted);
                }
            }
        }
    }

    /// Write the painted lethal cells into `into` (before the inflation).
    pub fn mark_lethal(&self, into: &mut Grid, map_from_grid: &Pose2) {
        self.each(into, map_from_grid, |cell, painted| {
            if painted >= INSCRIBED {
                *cell = LETHAL;
            }
        });
    }

    /// Add the painted soft costs to `into` (after the inflation): a cell already inscribed,
    /// lethal or unknown keeps its cost; the sum stops at 252.
    pub fn add_soft(&self, into: &mut Grid, map_from_grid: &Pose2) {
        self.each(into, map_from_grid, |cell, painted| {
            if painted < INSCRIBED && *cell < INSCRIBED {
                *cell = cell.saturating_add(painted).min(MAX_SUM.max(*cell));
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cost::FREE;

    /// 4 x 2 cells of 1 m from (10, 0): a soft 100, a lethal, nothing, a soft 200; then
    /// unknown, nothing, nothing, nothing.
    fn painting() -> Painted {
        let costs = vec![100, LETHAL, 0, 200, NO_INFORMATION, 0, 0, 0];
        Painted::from_costs((10.0, 0.0), 1.0, 4, 2, costs).expect("a painting")
    }

    #[test]
    fn nothing_painted_is_no_painting() {
        assert!(Painted::from_costs((0.0, 0.0), 1.0, 2, 1, vec![0, 0]).is_none());
        assert!(Painted::from_costs((0.0, 0.0), 1.0, 2, 1, vec![0, NO_INFORMATION]).is_none());
        assert!(Painted::from_costs((0.0, 0.0), 1.0, 2, 1, vec![9]).is_none());
        assert!(Painted::from_costs((0.0, 0.0), 0.0, 1, 1, vec![9]).is_none());
        assert!(Painted::from_costs((0.0, 0.0), 1.0, 0, 0, vec![]).is_none());
    }

    #[test]
    fn reads_its_cells_in_the_map_frame() {
        let p = painting();
        assert_eq!(p.at(10.5, 0.5), 100);
        assert_eq!(p.at(11.5, 0.5), LETHAL);
        assert_eq!(p.at(13.9, 0.1), 200);
        assert_eq!(p.at(10.5, 1.5), 0, "unknown is not painted");
        assert_eq!(p.at(9.5, 0.5), 0, "off the painting");
    }

    #[test]
    fn lethal_goes_in_before_the_inflation_soft_after() {
        let p = painting();
        let mut g = Grid::new((10.0, 0.0), 1.0, 4, 1, FREE);
        p.mark_lethal(&mut g, &Pose2::IDENTITY);
        assert_eq!(g.data, vec![FREE, LETHAL, FREE, FREE], "soft costs wait");
        g.data = vec![50, LETHAL, 7, 100];
        p.add_soft(&mut g, &Pose2::IDENTITY);
        assert_eq!(g.data, vec![150, LETHAL, 7, MAX_SUM], "added, at most 252");
    }

    #[test]
    fn never_lowers_or_unhides_a_cell() {
        let p = painting();
        let mut g = Grid::new((10.0, 0.0), 1.0, 4, 1, FREE);
        g.data = vec![INSCRIBED, LETHAL, LETHAL, NO_INFORMATION];
        p.mark_lethal(&mut g, &Pose2::IDENTITY);
        p.add_soft(&mut g, &Pose2::IDENTITY);
        assert_eq!(g.data, vec![INSCRIBED, LETHAL, LETHAL, NO_INFORMATION]);
    }

    #[test]
    fn a_rolling_window_in_odom_finds_it_through_map_from_odom() {
        let p = painting();
        // odom is map moved 10 m east: the window's (1.5, 0.5) is map's (11.5, 0.5).
        let mut w = Grid::new((0.0, 0.0), 0.5, 8, 2, FREE);
        p.mark_lethal(&mut w, &Pose2::new(10.0, 0.0, 0.0));
        let (cx, cy) = w.cell(1.5, 0.5).expect("in the window");
        assert_eq!(w.get(cx, cy), LETHAL);
        assert_eq!(
            w.data.iter().filter(|&&c| c == LETHAL).count(),
            4,
            "1 m = 2 x 2 cells"
        );
    }

    #[test]
    fn a_window_far_away_is_untouched() {
        let p = painting();
        let mut w = Grid::new((-50.0, -50.0), 1.0, 10, 10, FREE);
        p.mark_lethal(&mut w, &Pose2::IDENTITY);
        p.add_soft(&mut w, &Pose2::IDENTITY);
        assert!(w.data.iter().all(|&c| c == FREE));
    }
}
