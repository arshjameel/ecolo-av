//! The kerbs, remembered: the roof lidar loses a kerb about 4 m before the bumper.
//!
//! Its lowest beam meets the road 5.7 m ahead of the lidar, so a kerb nearer than that is
//! under every beam. The stop zone reaches only 1 m past the bumper: without a memory it
//! never sees a kerb at all (sim-check --kerb, 16 Nov: the car drove 0.24 m into one).
//! So each step point is kept in `odom`, where a kerb stays put, for [`StepMemory::keep`]
//! seconds, and every cloud sends the ones still in reach back in `base_link`.
//!
//! ```text
//!   seen 8 m out          kept in odom             sent back in base_link
//!   ▲ step  ─────────▶   ▪ (x, y, z) at t    ──▶   each cloud, while younger than keep
//! ```
//!
//! A point under every beam (inside [`Blind`], round the lidar) can be neither seen again
//! nor seen gone, so its clock stands still there (TODO 219): a car that stood before a
//! kerb for longer than `keep` forgot it before, and the stop zone let it on.
//!
//! Out of that circle, a held point the lidar sees through is forgotten at once
//! ([`StepMemory::forget_seen_gone`], TODO 319): beams that reached the road past its
//! spot went over the spot lower than its top. A real kerb would have stopped them, so it
//! stays; no such beams is no news, and keeps it. Without this, a kerb taken away (or a false
//! step) while the car stood before it held the car for good: backing up showed the
//! lidar the empty spot, but driving on brought the point back under every beam, its
//! clock stopped again (sim-check --kerb, 30 Nov: 2 of 2 goals aborted).

use std::collections::HashMap;

use crate::{Point, Road};

/// Where `base_link` is in `odom`: metres and radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose2 {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, + left.
    pub yaw: f64,
}

impl Pose2 {
    /// A point in `base_link` into `odom`.
    #[must_use]
    pub fn to_odom(&self, p: &Point) -> Point {
        let (s, c) = self.yaw.sin_cos();
        Point::new(self.x + c * p.x - s * p.y, self.y + s * p.x + c * p.y, p.z)
    }

    /// A point in `odom` into `base_link`.
    #[must_use]
    pub fn to_base(&self, p: &Point) -> Point {
        let (s, c) = self.yaw.sin_cos();
        let (dx, dy) = (p.x - self.x, p.y - self.y);
        Point::new(c * dx + s * dy, -s * dx + c * dy, p.z)
    }
}

/// The ground the roof lidar can't see: a circle round the lidar, flat, in `base_link`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blind {
    /// m: the lidar's place, flat, in `base_link`.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m: its lowest beam meets the road this far out.
    pub radius: f64,
}

/// The VLP-16's lowest beam, below level (rad): -15 degrees.
pub const LOWEST_BEAM: f64 = 15.0 * std::f64::consts::PI / 180.0;

impl Blind {
    /// The lidar at `xyz` (m, `base_link`, z over the road), its lowest beam `lowest`
    /// rad below level: the ground nearer than z / tan(lowest) is under every beam.
    #[must_use]
    pub fn under(xyz: [f64; 3], lowest: f64) -> Self {
        Self {
            x: xyz[0],
            y: xyz[1],
            radius: xyz[2] / lowest.tan(),
        }
    }

    /// Is this point (`base_link`) under every beam?
    #[must_use]
    pub fn holds(&self, p: &Point) -> bool {
        (p.x - self.x).hypot(p.y - self.y) <= self.radius
    }
}

/// When the lidar shows a held point gone: a beam that reached the road past its spot
/// went over the spot lower than the point (a kerb there would have stopped it).
///
/// ```text
///   lidar ●
///          ╲  beam
///           ╲          the beam passes the held point's spot below its top:
///   ▪ held   ╲         nothing stands there now
///   ─────────●─────    a road return past it
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeenGone {
    /// m, in `base_link`: where the beams start.
    pub lidar: [f64; 3],
    /// m, flat: a beam counts if it passes this close to the point's spot.
    pub width: f64,
    /// m over the road: a return this close to the road is road.
    pub road: f64,
    /// m: the beam must pass at least this much under the point's top.
    pub under: f64,
    /// m, flat: the road return must be at least this far past the spot. A beam to the
    /// road just before a kerb's face lands, with the range noise, a few cm "past" it.
    pub past: f64,
    /// Beams needed to say "gone".
    pub min_beams: usize,
}

impl SeenGone {
    /// The lidar at `lidar` (`base_link`). 5 cm wide, so a beam beside the kerb never
    /// counts (at 6 m the VLP-16's beams are 2 cm apart round the ring); road within 5 cm,
    /// half the smallest step and over the sim's 3 cm noise; 5 cm under the point's top;
    /// 3 beams, so one stray return says nothing.
    #[must_use]
    pub fn new(lidar: [f64; 3]) -> Self {
        Self {
            lidar,
            width: 0.05,
            road: 0.05,
            under: 0.05,
            past: 0.15,
            min_beams: 3,
        }
    }
}

/// The step points of the last [`StepMemory::keep`] seconds, one per `cell` square in
/// `odom` (the newest); those under every beam ([`Blind`]) kept while they stay there.
#[derive(Clone, Debug)]
pub struct StepMemory {
    /// s: a point older than this is forgotten.
    pub keep: f64,
    /// m, flat from `base_link`: further is forgotten too.
    pub range: f64,
    /// m: one point per square this size.
    pub cell: f64,
    /// Where the lidar can't see: a point there isn't aging. None: every point ages.
    pub blind: Option<Blind>,
    held: HashMap<[i64; 2], (f64, Point)>,
}

impl StepMemory {
    /// An empty memory.
    #[must_use]
    pub fn new(keep: f64, range: f64, cell: f64) -> Self {
        Self {
            keep,
            range,
            cell,
            blind: None,
            held: HashMap::new(),
        }
    }

    /// The same, with the lidar's blind ground: a point under every beam isn't aging.
    #[must_use]
    pub fn with_blind(mut self, blind: Blind) -> Self {
        self.blind = Some(blind);
        self
    }

    /// The points held now.
    #[must_use]
    pub fn len(&self) -> usize {
        self.held.len()
    }

    /// Nothing held.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.held.is_empty()
    }

    /// Forget everything (odometry jumped, or went back in time).
    pub fn clear(&mut self) {
        self.held.clear();
    }

    /// Forget the held points this cloud shows gone ([`SeenGone`]): out of the blind
    /// circle, beams to the road past their spot went under them. `points`: the cloud, in
    /// `base_link` (the car at `pose`); `road`: its fitted road. Returns how many went.
    /// Call it before [`StepMemory::update`], so a step found in the same cloud stays.
    pub fn forget_seen_gone(
        &mut self,
        pose: Pose2,
        points: &[Point],
        road: &Road,
        gone: SeenGone,
    ) -> usize {
        if self.held.is_empty() {
            return 0;
        }
        let plane = road.plane();
        let [lx, ly, lz] = gone.lidar;
        // The road returns, by bearing from the lidar (0.25 degree bins): (bearing, flat
        // distance, z).
        const BIN: f64 = 0.25 * std::f64::consts::PI / 180.0;
        let bin = |a: f64| (a / BIN).floor() as i64;
        let mut beams: HashMap<i64, Vec<(f64, f64, f64)>> = HashMap::new();
        for p in points {
            if (p.z - plane.height(p.x, p.y)).abs() > gone.road {
                continue;
            }
            let (dx, dy) = (p.x - lx, p.y - ly);
            let a = dy.atan2(dx);
            beams
                .entry(bin(a))
                .or_default()
                .push((a, dx.hypot(dy), p.z));
        }
        let before = self.held.len();
        let blind = self.blind;
        self.held.retain(|_, (_, o)| {
            let here = pose.to_base(o);
            if blind.is_some_and(|b| b.holds(&here)) {
                return true;
            }
            let (dx, dy) = (here.x - lx, here.y - ly);
            let d = dx.hypot(dy);
            if d <= gone.width {
                return true;
            }
            let a = dy.atan2(dx);
            let spread = (gone.width / d).asin();
            let top = here.z - gone.under;
            let passed_under = (bin(a - spread)..=bin(a + spread))
                .filter_map(|k| beams.get(&k))
                .flatten()
                .filter(|&&(b, r, z)| {
                    // Past the spot, beside it within `width`, and under its top there.
                    let off = (b - a).sin() * d;
                    r > d + gone.past && off.abs() <= gone.width && lz + (z - lz) * d / r < top
                })
                .count();
            passed_under < gone.min_beams
        });
        before - self.held.len()
    }

    /// Keep this cloud's steps (`found`, in `base_link`, the car at `pose` at `stamp` s),
    /// forget the old and the far, and return every point held, in `base_link`, sorted.
    pub fn update(&mut self, stamp: f64, pose: Pose2, found: &[Point]) -> Vec<Point> {
        for p in found {
            let o = pose.to_odom(p);
            let key = [
                (o.x / self.cell).floor() as i64,
                (o.y / self.cell).floor() as i64,
            ];
            self.held.insert(key, (stamp, o));
        }
        let (keep, range, blind) = (self.keep, self.range, self.blind);
        self.held.retain(|_, (t, o)| {
            let age = stamp - *t;
            let here = pose.to_base(o);
            if !(0.0..=keep).contains(&age) || here.flat() > range {
                return false;
            }
            // Under every beam: neither seen again nor seen gone, so it doesn't age.
            if blind.is_some_and(|b| b.holds(&here)) {
                *t = stamp;
            }
            true
        });
        let mut out: Vec<([i64; 2], Point)> = self
            .held
            .iter()
            .map(|(k, (_, o))| (*k, pose.to_base(o)))
            .collect();
        out.sort_unstable_by_key(|(k, _)| *k);
        out.into_iter().map(|(_, p)| p).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: &Point, b: &Point) -> bool {
        (a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9 && (a.z - b.z).abs() < 1e-9
    }

    #[test]
    fn a_pose_turns_both_ways() {
        let pose = Pose2 {
            x: 3.0,
            y: -2.0,
            yaw: 0.7,
        };
        let p = Point::new(4.0, 1.5, 0.2);
        assert!(close(&pose.to_base(&pose.to_odom(&p)), &p));
        let ahead = Pose2 {
            x: 1.0,
            y: 0.0,
            yaw: std::f64::consts::FRAC_PI_2,
        }
        .to_odom(&Point::new(2.0, 0.0, 0.0));
        assert!(close(&ahead, &Point::new(1.0, 2.0, 0.0)));
    }

    #[test]
    fn a_kerb_seen_far_stays_as_the_car_drives_up_to_it() {
        let mut m = StepMemory::new(10.0, 12.0, 0.1);
        let kerb = [Point::new(8.0, 0.0, 0.15), Point::new(8.0, 0.5, 0.15)];
        let start = Pose2::default();
        assert_eq!(m.update(0.0, start, &kerb).len(), 2);
        // 6.5 m on, 5 s later, the lidar sees nothing: the kerb is 1.5 m ahead.
        let on = Pose2 { x: 6.5, ..start };
        let held = m.update(5.0, on, &[]);
        assert_eq!(held.len(), 2);
        assert!(close(&held[0], &Point::new(1.5, 0.0, 0.15)));
    }

    #[test]
    fn old_and_far_points_are_forgotten() {
        let mut m = StepMemory::new(10.0, 12.0, 0.1);
        m.update(0.0, Pose2::default(), &[Point::new(5.0, 0.0, 0.2)]);
        assert_eq!(m.update(10.0, Pose2::default(), &[]).len(), 1);
        assert!(m.update(10.5, Pose2::default(), &[]).is_empty());
        m.update(20.0, Pose2::default(), &[Point::new(5.0, 0.0, 0.2)]);
        let behind = Pose2 {
            x: 20.0,
            ..Pose2::default()
        };
        assert!(m.update(21.0, behind, &[]).is_empty());
        // Time going back (a bag looped, the sim restarted): the old ones are gone.
        m.update(30.0, Pose2::default(), &[Point::new(5.0, 0.0, 0.2)]);
        assert!(m.update(1.0, Pose2::default(), &[]).is_empty());
    }

    #[test]
    fn a_kerb_under_every_beam_is_kept_while_the_car_stands_before_it() {
        // TODO 219: the car stands 1 m before a kerb for a minute; the lidar, 1.52 m up
        // and 0.54 m ahead of base_link, can't see it there.
        let blind = Blind::under([0.54, 0.0, 1.52], LOWEST_BEAM);
        assert!((blind.radius - 5.67).abs() < 0.01);
        let mut m = StepMemory::new(10.0, 12.0, 0.1).with_blind(blind);
        let start = Pose2::default();
        m.update(0.0, start, &[Point::new(8.0, 0.0, 0.15)]);
        let before = Pose2 { x: 5.15, ..start };
        for t in 1..=60 {
            let held = m.update(f64::from(t), before, &[]);
            assert_eq!(held.len(), 1, "forgotten at {t} s");
        }
        // Backed away out of the blind circle, it ages again and goes 10 s on.
        let back = Pose2 { x: -1.0, ..start };
        assert_eq!(m.update(61.0, back, &[]).len(), 1);
        assert!(m.update(71.5, back, &[]).is_empty());
    }

    #[test]
    fn without_a_blind_circle_a_kerb_ages_as_before() {
        let mut m = StepMemory::new(10.0, 12.0, 0.1);
        m.update(0.0, Pose2::default(), &[Point::new(2.0, 0.0, 0.15)]);
        assert!(m.update(10.5, Pose2::default(), &[]).is_empty());
    }

    #[test]
    fn one_point_per_square_the_newest() {
        let mut m = StepMemory::new(10.0, 12.0, 0.1);
        m.update(0.0, Pose2::default(), &[Point::new(5.01, 0.01, 0.1)]);
        let held = m.update(1.0, Pose2::default(), &[Point::new(5.05, 0.05, 0.3)]);
        assert_eq!(held.len(), 1);
        assert!((held[0].z - 0.3).abs() < 1e-12);
    }
}
