//! Which chunks a line or an outline touches.
//!
//! ```text
//!   ┌──────┬──────┐   a line touches every chunk one of its segments passes through,
//!   │   ╱──┼──╲   │   even a corner it only clips; an outline (a closed ring) also
//!   ├──╱───┼───╲──┤   touches a chunk it holds whole
//!   │ ╱    │    ╲ │
//!   └──────┴──────┘
//! ```

use std::collections::BTreeSet;

use map_chunks::{ChunkKey, Grid, Point};

/// Does the segment `a`-`b` pass through the square `lo`-`hi` (edges included)?
///
/// Liang and Barsky's clip: the part of the segment between each pair of edges, narrowed.
#[must_use]
pub fn segment_touches(a: Point, b: Point, lo: Point, hi: Point) -> bool {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let mut t0: f64 = 0.0;
    let mut t1: f64 = 1.0;
    for (p, q) in [
        (-dx, a.x - lo.x),
        (dx, hi.x - a.x),
        (-dy, a.y - lo.y),
        (dy, hi.y - a.y),
    ] {
        if p == 0.0 {
            if q < 0.0 {
                return false; // parallel to this edge, and outside it
            }
        } else if p < 0.0 {
            t0 = t0.max(q / p);
        } else {
            t1 = t1.min(q / p);
        }
    }
    t0 <= t1
}

/// The chunks under the points' bounding box, each still to be tested.
fn candidates(grid: &Grid, points: &[Point]) -> impl Iterator<Item = ChunkKey> {
    let keys: Vec<ChunkKey> = points.iter().map(|&p| grid.key_at(p)).collect();
    let i_min = keys.iter().map(|k| k.i).min().unwrap_or(0);
    let i_max = keys.iter().map(|k| k.i).max().unwrap_or(-1);
    let j_min = keys.iter().map(|k| k.j).min().unwrap_or(0);
    let j_max = keys.iter().map(|k| k.j).max().unwrap_or(-1);
    (i_min..=i_max).flat_map(move |i| (j_min..=j_max).map(move |j| ChunkKey::new(i, j)))
}

/// A chunk's lower-left and upper-right corners.
fn square(grid: &Grid, key: ChunkKey) -> (Point, Point) {
    let lo = grid.corner(key);
    (lo, Point::new(lo.x + grid.size(), lo.y + grid.size()))
}

/// The chunks a line (its points in order) touches.
#[must_use]
pub fn line_chunks(grid: &Grid, line: &[Point]) -> BTreeSet<ChunkKey> {
    if let [only] = line {
        return BTreeSet::from([grid.key_at(*only)]);
    }
    candidates(grid, line)
        .filter(|&key| {
            let (lo, hi) = square(grid, key);
            line.windows(2).any(|w| segment_touches(w[0], w[1], lo, hi))
        })
        .collect()
}

/// Is `p` inside the closed ring (the even-odd rule)?
#[must_use]
pub fn inside(ring: &[Point], p: Point) -> bool {
    let n = ring.len();
    ring.iter()
        .enumerate()
        .filter(|&(k, &a)| {
            let b = ring[(k + n - 1) % n];
            (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x
        })
        .count()
        % 2
        == 1
}

/// The chunks a closed outline touches: its edges' chunks, and any chunk it holds whole.
#[must_use]
pub fn ring_chunks(grid: &Grid, ring: &[Point]) -> BTreeSet<ChunkKey> {
    let Some(&first) = ring.first() else {
        return BTreeSet::new();
    };
    let closed: Vec<Point> = ring.iter().copied().chain([first]).collect();
    let mut keys = line_chunks(grid, &closed);
    let half = grid.size() / 2.0;
    keys.extend(candidates(grid, ring).filter(|&key| {
        let c = grid.corner(key);
        inside(ring, Point::new(c.x + half, c.y + half))
    }));
    keys
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> Grid {
        Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid")
    }

    #[test]
    fn a_segment_inside_across_and_beside_a_square() {
        let (lo, hi) = (Point::new(0.0, 0.0), Point::new(10.0, 10.0));
        let p = Point::new;
        assert!(segment_touches(p(1.0, 1.0), p(2.0, 2.0), lo, hi));
        assert!(segment_touches(p(-5.0, 5.0), p(15.0, 5.0), lo, hi));
        assert!(segment_touches(p(-1.0, 1.0), p(1.0, -1.0), lo, hi)); // clips the corner
        assert!(!segment_touches(p(-1.0, 0.5), p(0.5, -1.0), lo, hi));
        assert!(!segment_touches(p(11.0, 0.0), p(11.0, 10.0), lo, hi));
        assert!(segment_touches(p(10.0, 0.0), p(10.0, 10.0), lo, hi)); // on the edge
    }

    #[test]
    fn a_line_across_two_chunks_touches_both() {
        let keys = line_chunks(&grid(), &[Point::new(60.0, 10.0), Point::new(70.0, 10.0)]);
        assert_eq!(
            keys,
            BTreeSet::from([ChunkKey::new(0, 0), ChunkKey::new(1, 0)])
        );
        // From (10, 10) to (130, 60): never above y = 64, so never in row 1.
        let keys = line_chunks(&grid(), &[Point::new(10.0, 10.0), Point::new(130.0, 60.0)]);
        assert!(!keys.contains(&ChunkKey::new(0, 1)));
        assert!(keys.contains(&ChunkKey::new(2, 0)));
    }

    #[test]
    fn a_big_outline_holds_the_chunk_inside_it() {
        let ring = [
            Point::new(-10.0, -10.0),
            Point::new(200.0, -10.0),
            Point::new(200.0, 200.0),
            Point::new(-10.0, 200.0),
        ];
        let keys = ring_chunks(&grid(), &ring);
        assert!(
            keys.contains(&ChunkKey::new(1, 1)),
            "the middle: no edge in it"
        );
        assert_eq!(keys.len(), 25, "-10 to 200 m: chunks -1 to 3 each way");
    }
}
