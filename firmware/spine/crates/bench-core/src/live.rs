//! The page's Graphs tab: the last half minute of what was asked and what was measured,
//! in a ring in RAM, so the page draws asked against measured live.
//!
//! One [`Point`] every [`EVERY_MS`] (20 a second); `N` points of 32 bytes: 600 (30 s) is
//! 19 KB. The page reads the points newer than the last it has ([`Live::since`]), so a
//! slow page misses nothing that is still in the ring.

/// A point at most this often, ms.
pub const EVERY_MS: u32 = 50;

/// One look at the car.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Point {
    /// The board's clock, ms.
    pub at_ms: u32,
    /// The speed the Drive tab asks for, m/s (0 unless GO is held).
    pub speed_asked: f32,
    /// The measured speed, m/s (NaN: none).
    pub speed: f32,
    /// The steering asked for, rad (+ left).
    pub steer_asked: f32,
    /// The measured steering, rad (NaN: none).
    pub steer: f32,
    /// The throttle's effort the spine gave, 0..1 of the range that moves the car (the page
    /// shows it in %).
    pub throttle: f32,
    /// The brake the spine asked for, 0..1 of its travel (Ben, 29 Nov: "braking in the
    /// esp32 graph").
    pub brake_asked: f32,
    /// The brake actuator's measured position, 0..1 (NaN: no feedback).
    pub brake: f32,
}

/// The ring.
#[derive(Debug, Clone)]
pub struct Live<const N: usize> {
    points: [Point; N],
    /// Where the next point goes.
    next: usize,
    len: usize,
    last_ms: Option<u32>,
}

impl<const N: usize> Default for Live<N> {
    fn default() -> Self {
        Self {
            points: [Point::default(); N],
            next: 0,
            len: 0,
            last_ms: None,
        }
    }
}

impl<const N: usize> Live<N> {
    /// This tick's point; kept if [`EVERY_MS`] has passed since the last one kept.
    pub fn push(&mut self, point: Point) {
        if N == 0
            || self
                .last_ms
                .is_some_and(|t| point.at_ms.wrapping_sub(t) < EVERY_MS)
        {
            return;
        }
        self.last_ms = Some(point.at_ms);
        self.points[self.next] = point;
        self.next = (self.next + 1) % N;
        self.len = (self.len + 1).min(N);
    }

    /// Every point kept, oldest first.
    pub fn points(&self) -> impl Iterator<Item = &Point> {
        let start = (self.next + N - self.len) % N.max(1);
        (0..self.len).map(move |i| &self.points[(start + i) % N])
    }

    /// The points after `after_ms` (all with None), oldest first.
    pub fn since(&self, after_ms: Option<u32>) -> impl Iterator<Item = &Point> {
        self.points().filter(move |p| {
            after_ms.is_none_or(|t| {
                let d = p.at_ms.wrapping_sub(t);
                d != 0 && d < u32::MAX / 2
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn at(ms: u32) -> Point {
        Point {
            at_ms: ms,
            speed: ms as f32,
            ..Point::default()
        }
    }

    #[test]
    fn it_keeps_one_point_every_50_ms_and_the_newest_n() {
        let mut live = Live::<4>::default();
        for ms in (0..400).step_by(10) {
            live.push(at(ms));
        }
        let kept: Vec<u32> = live.points().map(|p| p.at_ms).collect();
        assert_eq!(kept, [200, 250, 300, 350]);
        let newer: Vec<u32> = live.since(Some(250)).map(|p| p.at_ms).collect();
        assert_eq!(newer, [300, 350]);
        assert_eq!(live.since(None).count(), 4);
    }

    #[test]
    fn it_reads_across_the_clock_wrapping() {
        let mut live = Live::<8>::default();
        for i in 0..4u32 {
            live.push(at((u32::MAX - 120).wrapping_add(i * 50)));
        }
        let newer: Vec<u32> = live.since(Some(u32::MAX - 70)).map(|p| p.at_ms).collect();
        assert_eq!(newer, [u32::MAX - 20, 29]);
    }
}
