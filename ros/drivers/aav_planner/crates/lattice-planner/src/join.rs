//! The smooth lane join (Ben, 1 Dec: "can we smooth it out"; the only join since 3 Dec,
//! Ben, 2 Dec: "Smooth seems like the best choice. Lets remove the others"). The lane
//! planner's old join (the lattice, or, a car within 0.6 m of the lane line, a straight
//! line 2 m long; `save/lattice-join` in git) moved the car 1 m sideways in 2 m on the
//! proving ground (29 Nov). This join is a quintic in the lane's own frame instead: the
//! sideways offset eases from the car's to 0 over a length that grows with the speed.
//!
//! ```text
//!   offset d
//!     d0 ┤●╮                                   the car: its offset and its heading
//!        │  ╲
//!      0 ┼───╲________________ the lane line   d, d' and d'' all 0 where it meets
//!        └───┴──────────────┴──▶ s (m along the lane)
//!            ◀─ the join, L ─▶
//! ```
//!
//! | Step | What |
//! |---|---|
//! | where | the car (or goal) in the lane line's frame: `s` along, `d` left of it, its heading against the line's ([`frenet`]) |
//! | how long | `L` = the longest of: [`SmoothJoin::min_length`]; [`SmoothJoin::time`] seconds at [`SmoothJoin::speed`]; the shortest whose sideways push `v² d''` stays under [`SmoothJoin::lateral_accel`]; the shortest whose bend `d''` stays under 1 / the turning radius ([`SmoothJoin::length`]) |
//! | the curve | the quintic with `d, d'` the car's and `d'' = 0` at one end, `d = d' = d'' = 0` at the line: the least-jerk sideways move (Werling et al., 2010), its heading and its curvature continuous ([`Quintic`]) |
//! | on the lane | a car within [`ON_LANE`] m and [`ON_LANE_YAW`] rad of the line gets no join: the path is the car, then the line |
//! | can't | a car more than [`SmoothJoin::max_offset`] m off, or facing more than [`SmoothJoin::max_heading`] away from the line, or a line too short: `None`, and the caller joins with the lattice |
//!
//! Why not the jerk pass's QP ([`crate::jerk_pass`])? It solves for a path round obstacle
//! stretches, with bounds; a join has one shift and no bounds, and this quintic is that
//! QP's closed-form answer (the least jerk between the two ends).

use crate::curves::wrap;
use crate::Pose;

/// m: a car this near the lane line (and facing along it) needs no join.
pub const ON_LANE: f64 = 0.05;
/// rad: and facing within this of the line.
pub const ON_LANE_YAW: f64 = 0.035;
/// m: no join is longer than this; the lattice's instead.
const MAX_LENGTH: f64 = 100.0;
/// m between the join lengths tried.
const LENGTH_STEP: f64 = 0.25;
/// Points a curve is sampled at to find its sharpest bend.
const SAMPLES: usize = 64;
/// m along the line's ends where the car (head) or goal (tail) is looked for.
const WINDOW: f64 = 20.0;

/// How the smooth join is sized.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SmoothJoin {
    /// m/s: the planned speed (navigation's `max_speed`).
    pub speed: f64,
    /// s of driving at `speed` the join takes, at least.
    pub time: f64,
    /// m: the shortest join.
    pub min_length: f64,
    /// m/s²: the most sideways push the join may ask at `speed` (comfort).
    pub lateral_accel: f64,
    /// m: a car further off the line than this is the lattice's to join.
    pub max_offset: f64,
    /// rad: and facing further from the line's way than this.
    pub max_heading: f64,
}

impl Default for SmoothJoin {
    /// 3 s at the speed and at least 6 m (Ben, 1 Dec: about 3 s of driving); 0.5 m/s² of
    /// push, a quarter of ego's 2 m/s² limit in turns; two lanes off at most.
    fn default() -> Self {
        Self {
            speed: 1.0,
            time: 3.0,
            min_length: 6.0,
            lateral_accel: 0.5,
            max_offset: 7.0,
            max_heading: 45f64.to_radians(),
        }
    }
}

/// A quintic sideways offset over `length` m: `d` and `slope` (`d'`) given at each end,
/// `d''` 0 at both.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quintic {
    /// (d, d') where it starts.
    pub from: (f64, f64),
    /// (d, d') where it ends.
    pub to: (f64, f64),
    /// m.
    pub length: f64,
}

// The quintic Hermite bases on u in [0, 1]: h0 goes 1 to 0, h1 has slope 1 at 0; both have
// every other value, slope and bend 0 at the ends.
fn h0(u: f64) -> [f64; 3] {
    let (u2, u3) = (u * u, u * u * u);
    [
        1.0 - 10.0 * u3 + 15.0 * u3 * u - 6.0 * u3 * u2,
        -30.0 * u2 + 60.0 * u3 - 30.0 * u2 * u2,
        -60.0 * u + 180.0 * u2 - 120.0 * u3,
    ]
}

fn h1(u: f64) -> [f64; 3] {
    let (u2, u3) = (u * u, u * u * u);
    [
        u - 6.0 * u3 + 8.0 * u3 * u - 3.0 * u3 * u2,
        1.0 - 18.0 * u2 + 32.0 * u3 - 15.0 * u2 * u2,
        -36.0 * u + 96.0 * u2 - 60.0 * u3,
    ]
}

impl Quintic {
    /// `[d, d', d'']` at `s` m along (clamped to the curve).
    #[must_use]
    pub fn at(&self, s: f64) -> [f64; 3] {
        let l = self.length.max(1e-9);
        let u = (s / l).clamp(0.0, 1.0);
        let (a0, a1, b0, b1) = (h0(u), h1(u), h0(1.0 - u), h1(1.0 - u));
        let (da, ma) = self.from;
        let (db, mb) = self.to;
        // The far end's bases run backwards (1 - u): each derivative flips its sign once.
        [
            da * a0[0] + ma * l * a1[0] + db * b0[0] - mb * l * b1[0],
            (da * a0[1] + ma * l * a1[1] - db * b0[1] + mb * l * b1[1]) / l,
            (da * a0[2] + ma * l * a1[2] + db * b0[2] - mb * l * b1[2]) / (l * l),
        ]
    }

    /// 1/m: the sharpest bend `|d''|` along it.
    #[must_use]
    pub fn peak_bend(&self) -> f64 {
        (0..=SAMPLES)
            .map(|k| self.at(self.length * k as f64 / SAMPLES as f64)[2].abs())
            .fold(0.0, f64::max)
    }
}

/// A pose in the lane line's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frenet {
    /// m along the line.
    pub s: f64,
    /// m left of it.
    pub d: f64,
    /// rad: the pose's heading less the line's there.
    pub yaw: f64,
}

impl Frenet {
    /// Near enough the line, and along it, to need no join.
    #[must_use]
    pub fn on_lane(&self) -> bool {
        self.d.abs() <= ON_LANE && self.yaw.abs() <= ON_LANE_YAW
    }
}

/// `p` in the frame of `line` (`along`: its arc lengths), on the nearest segment between
/// `from` and `to` m along it.
#[must_use]
pub fn frenet(line: &[Pose], along: &[f64], p: &Pose, from: f64, to: f64) -> Option<Frenet> {
    line.windows(2)
        .zip(along)
        .filter(|&(_, &s)| s >= from - 1.0 && s <= to)
        .filter_map(|(w, &s)| {
            let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
            let l = dx.hypot(dy);
            if l < 1e-9 {
                return None;
            }
            let (ux, uy) = (dx / l, dy / l);
            let (px, py) = (p.x - w[0].x, p.y - w[0].y);
            let t = (px * ux + py * uy).clamp(0.0, l);
            let d = ux * py - uy * px;
            let gap = (px - t * ux).hypot(py - t * uy);
            let heading = uy.atan2(ux);
            Some((
                gap,
                Frenet {
                    s: s + t,
                    d,
                    yaw: wrap(p.yaw - heading),
                },
            ))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, f)| f)
}

/// The line's point and heading `s` m along it.
fn on_line(line: &[Pose], along: &[f64], s: f64) -> (f64, f64, f64) {
    let k = along
        .partition_point(|&a| a <= s)
        .clamp(1, line.len().max(2) - 1);
    let (a, b) = (&line[k - 1], &line[k]);
    let l = (along[k] - along[k - 1]).max(1e-9);
    let t = ((s - along[k - 1]) / l).clamp(0.0, 1.0);
    let heading = (b.y - a.y).atan2(b.x - a.x);
    (a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), heading)
}

/// A join: its poses, and where on the line it meets it.
#[derive(Debug, Clone, PartialEq)]
pub struct Join {
    /// From the car to the line (head), or from the line to the goal (tail).
    pub poses: Vec<Pose>,
    /// The line's pose it meets (head: its last pose; tail: its first).
    pub index: usize,
    /// m along the lane it takes (0: none, the car on its lane).
    pub length: f64,
    /// m/s²: the most sideways push it asks at the planned speed.
    pub peak_lateral_accel: f64,
}

impl SmoothJoin {
    /// m: how long a join from `offset` m off the line, its slope `slope` (tan of the
    /// heading against it), must be, with `radius` m the turning radius; None if over
    /// [`MAX_LENGTH`]. See the module's table.
    #[must_use]
    pub fn length(&self, offset: f64, slope: f64, radius: f64) -> Option<f64> {
        let first = self.min_length.max(self.time * self.speed);
        let bend_limit =
            (self.lateral_accel / (self.speed * self.speed).max(1e-9)).min(1.0 / radius.max(1e-9));
        let steps = ((MAX_LENGTH - first) / LENGTH_STEP).ceil().max(0.0) as usize;
        (0..=steps)
            .map(|k| first + k as f64 * LENGTH_STEP)
            .find(|&length| {
                let q = Quintic {
                    from: (offset, slope),
                    to: (0.0, 0.0),
                    length,
                };
                q.peak_bend() <= bend_limit
            })
    }

    /// Whether a pose this far off and turned may be joined smoothly at all.
    fn fits(&self, f: &Frenet) -> bool {
        f.d.abs() <= self.max_offset && f.yaw.abs() <= self.max_heading
    }

    /// The join from `start` onto `line` (`along`: its arc lengths; `radius`: the turning
    /// radius; a pose every `spacing` m). The first pose is `start`; the last is
    /// `line[index]`. None: the lattice's to join (see the module's table).
    #[must_use]
    pub fn head(
        &self,
        line: &[Pose],
        along: &[f64],
        start: &Pose,
        radius: f64,
        spacing: f64,
    ) -> Option<Join> {
        let f = frenet(line, along, start, 0.0, WINDOW)?;
        if !self.fits(&f) {
            return None;
        }
        let (length, index) = if f.on_lane() {
            (0.0, along.partition_point(|&s| s <= f.s + 1e-3))
        } else {
            let wanted = self.length(f.d, f.yaw.tan(), radius)?;
            let index = along.partition_point(|&s| s < f.s + wanted);
            (along.get(index)? - f.s, index)
        };
        if index >= line.len() {
            return None;
        }
        let q = Quintic {
            from: (f.d, f.yaw.tan()),
            to: (0.0, 0.0),
            length,
        };
        let mut poses = sample(line, along, &q, f.s, spacing);
        if let Some(first) = poses.first_mut() {
            *first = *start;
        }
        if let Some(last) = poses.last_mut() {
            *last = line[index];
        }
        Some(Join {
            poses,
            index,
            length,
            peak_lateral_accel: self.push(&q),
        })
    }

    /// The join from `line` to `goal`, the line ending at the goal's place on it: the
    /// first pose is `line[index]`, the last `goal`. None: the lattice's.
    #[must_use]
    pub fn tail(
        &self,
        line: &[Pose],
        along: &[f64],
        goal: &Pose,
        radius: f64,
        spacing: f64,
    ) -> Option<Join> {
        let total = along.last().copied()?;
        let f = frenet(line, along, goal, total - WINDOW, total)?;
        if !self.fits(&f) {
            return None;
        }
        let (length, index) = if f.on_lane() {
            (
                0.0,
                along.partition_point(|&s| s < f.s - 1e-3).checked_sub(1)?,
            )
        } else {
            // The line backwards from the goal is the same sum: its offset and slope at
            // the far end.
            let wanted = self.length(f.d, f.yaw.tan(), radius)?;
            let index = along
                .partition_point(|&s| s <= f.s - wanted)
                .checked_sub(1)?;
            (f.s - along[index], index)
        };
        let q = Quintic {
            from: (0.0, 0.0),
            to: (f.d, f.yaw.tan()),
            length,
        };
        let mut poses = sample(line, along, &q, along[index], spacing);
        if let Some(first) = poses.first_mut() {
            *first = line[index];
        }
        if let Some(last) = poses.last_mut() {
            *last = *goal;
        }
        Some(Join {
            poses,
            index,
            length,
            peak_lateral_accel: self.push(&q),
        })
    }

    /// m/s²: the most sideways push `q` asks at the speed.
    fn push(&self, q: &Quintic) -> f64 {
        if q.length <= 0.0 {
            0.0
        } else {
            self.speed * self.speed * q.peak_bend()
        }
    }
}

/// `q` laid on `line` from `s0` m along: a pose every `spacing` m or less, and both ends.
/// Each faces the line's way turned by the offset's slope.
fn sample(line: &[Pose], along: &[f64], q: &Quintic, s0: f64, spacing: f64) -> Vec<Pose> {
    let n = (q.length / spacing.max(1e-3)).ceil().max(1.0) as usize;
    (0..=n)
        .map(|k| {
            let s = q.length * k as f64 / n as f64;
            let [d, slope, _] = q.at(s);
            let (x, y, heading) = on_line(line, along, s0 + s);
            Pose::new(
                x - d * heading.sin(),
                y + d * heading.cos(),
                wrap(heading + slope.atan()),
            )
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight line east along y = 0, x from 0 to `length`, a pose every 0.25 m.
    fn straight(length: f64) -> (Vec<Pose>, Vec<f64>) {
        let n = (length / 0.25).round() as usize;
        let line: Vec<Pose> = (0..=n)
            .map(|k| Pose::new(k as f64 * 0.25, 0.0, 0.0))
            .collect();
        let along = line.iter().map(|p| p.x).collect();
        (line, along)
    }

    /// 1/m between each three poses: the turn over the distance.
    fn curvatures(poses: &[Pose]) -> Vec<f64> {
        poses
            .windows(3)
            .filter_map(|w| {
                let (a, b, c) = (w[0], w[1], w[2]);
                let h1 = (b.y - a.y).atan2(b.x - a.x);
                let h2 = (c.y - b.y).atan2(c.x - b.x);
                let ds = 0.5 * ((b.x - a.x).hypot(b.y - a.y) + (c.x - b.x).hypot(c.y - b.y));
                (ds > 1e-6).then(|| wrap(h2 - h1) / ds)
            })
            .collect()
    }

    const RADIUS: f64 = 3.6;

    #[test]
    fn the_quintic_meets_its_ends() {
        let q = Quintic {
            from: (1.2, 0.3),
            to: (-0.4, -0.1),
            length: 9.0,
        };
        let close = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let [d, m, b] = q.at(0.0);
        assert!(
            close(d, 1.2) && close(m, 0.3) && close(b, 0.0),
            "{d} {m} {b}"
        );
        let [d, m, b] = q.at(9.0);
        assert!(
            close(d, -0.4) && close(m, -0.1) && close(b, 0.0),
            "{d} {m} {b}"
        );
        // Its slope and bend are the value's own derivatives (central differences).
        for s in [1.0, 4.5, 7.7] {
            let h = 1e-4;
            let [d0, m0, b0] = q.at(s);
            let slope = (q.at(s + h)[0] - q.at(s - h)[0]) / (2.0 * h);
            let bend = (q.at(s + h)[1] - q.at(s - h)[1]) / (2.0 * h);
            assert!((slope - m0).abs() < 1e-6, "{s}: {slope} {m0} ({d0})");
            assert!((bend - b0).abs() < 1e-6, "{s}: {bend} {b0}");
        }
    }

    #[test]
    fn the_join_grows_with_speed() {
        // 1 m off: 6 m at walking pace (the minimum), 3 s at 2.5 m/s, longer still at 5.
        let at = |speed: f64| {
            SmoothJoin {
                speed,
                ..SmoothJoin::default()
            }
            .length(1.0, 0.0, RADIUS)
            .expect("a length")
        };
        let (slow, mid, fast) = (at(0.5), at(2.5), at(5.0));
        assert!((slow - 6.0).abs() < 1e-9, "{slow}");
        assert!((7.5..10.0).contains(&mid), "{mid}");
        assert!(fast >= 15.0, "{fast}");
        assert!(slow < mid && mid < fast);
    }

    #[test]
    fn the_sideways_push_stays_under_the_comfort_limit() {
        for speed in [0.5, 1.0, 2.5, 4.0] {
            for offset in [0.1, 0.6, 1.0, 1.75, 3.5, 7.0] {
                let j = SmoothJoin {
                    speed,
                    ..SmoothJoin::default()
                };
                let (line, along) = straight(150.0);
                let start = Pose::new(5.0, offset, 0.0);
                let got = j.head(&line, &along, &start, RADIUS, 0.25).expect("a join");
                assert!(
                    got.peak_lateral_accel <= j.lateral_accel + 1e-9,
                    "{speed} m/s, {offset} m: {}",
                    got.peak_lateral_accel
                );
                // The poses themselves: the push v² k, measured.
                let worst = curvatures(&got.poses)
                    .iter()
                    .map(|k| speed * speed * k.abs())
                    .fold(0.0, f64::max);
                assert!(worst <= 1.05 * j.lateral_accel, "{speed} {offset}: {worst}");
                // Never sharper than the car can turn.
                assert!(curvatures(&got.poses)
                    .iter()
                    .all(|k| k.abs() < 1.0 / RADIUS));
            }
        }
    }

    #[test]
    fn heading_and_curvature_are_continuous_onto_the_line() {
        let (line, along) = straight(60.0);
        let start = Pose::new(2.0, 1.0, -0.1);
        let got = SmoothJoin::default()
            .head(&line, &along, &start, RADIUS, 0.25)
            .expect("a join");
        assert_eq!(got.poses[0], start);
        assert_eq!(got.poses[got.poses.len() - 1], line[got.index]);
        // The join, then the line: no heading step over 4 degrees between poses, and the
        // curvature never jumps (no step over 0.1 1/m a pose), even where it meets the line.
        let mut whole = got.poses.clone();
        whole.extend(line[got.index + 1..got.index + 20].iter().copied());
        let headings: Vec<f64> = whole
            .windows(2)
            .map(|w| (w[1].y - w[0].y).atan2(w[1].x - w[0].x))
            .collect();
        assert!((headings[0] - start.yaw).abs() < 0.02, "{}", headings[0]);
        let turn = headings
            .windows(2)
            .map(|w| wrap(w[1] - w[0]).abs())
            .fold(0.0, f64::max);
        assert!(turn < 4f64.to_radians(), "{turn}");
        let jump = curvatures(&whole)
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .fold(0.0, f64::max);
        assert!(jump < 0.1, "{jump}");
        // The poses' own yaws face along the curve.
        for (p, h) in whole.iter().zip(&headings).skip(1) {
            assert!(wrap(p.yaw - h).abs() < 0.05, "{p:?} {h}");
        }
    }

    #[test]
    fn a_car_on_its_lane_gets_no_join() {
        let (line, along) = straight(60.0);
        let start = Pose::new(0.0, 0.02, 0.01);
        let got = SmoothJoin::default()
            .head(&line, &along, &start, RADIUS, 0.25)
            .expect("a join");
        assert_eq!(got.length, 0.0);
        assert_eq!(got.poses, vec![start, line[got.index]]);
        assert!(got.index <= 1, "{}", got.index);
    }

    #[test]
    fn a_car_on_the_far_side_gets_a_longer_join() {
        let (line, along) = straight(100.0);
        let j = SmoothJoin {
            speed: 2.5,
            ..SmoothJoin::default()
        };
        let near = j
            .head(&line, &along, &Pose::new(0.0, 0.5, 0.0), RADIUS, 0.25)
            .expect("a join");
        let far = j
            .head(&line, &along, &Pose::new(0.0, 3.5, 0.0), RADIUS, 0.25)
            .expect("a join");
        assert!(
            far.length > near.length + 5.0,
            "{} {}",
            near.length,
            far.length
        );
        // 3.5 m at 2.5 m/s and 0.5 m/s²: about 16 m, nothing like 1 m in 2 m.
        assert!(far.length >= 15.0, "{}", far.length);
    }

    #[test]
    fn too_far_off_or_turned_is_the_lattices() {
        let (line, along) = straight(60.0);
        let j = SmoothJoin::default();
        assert!(j
            .head(&line, &along, &Pose::new(0.0, 8.0, 0.0), RADIUS, 0.25)
            .is_none());
        assert!(j
            .head(&line, &along, &Pose::new(0.0, 1.0, 1.2), RADIUS, 0.25)
            .is_none());
        // A line too short for the join.
        let (short, short_along) = straight(4.0);
        assert!(j
            .head(
                &short,
                &short_along,
                &Pose::new(0.0, 1.0, 0.0),
                RADIUS,
                0.25
            )
            .is_none());
    }

    #[test]
    fn the_tail_ends_at_the_goal() {
        let (line, along) = straight(40.0);
        let goal = Pose::new(40.0, 0.8, 0.05);
        let got = SmoothJoin::default()
            .tail(&line, &along, &goal, RADIUS, 0.25)
            .expect("a join");
        assert_eq!(got.poses[0], line[got.index]);
        assert_eq!(got.poses[got.poses.len() - 1], goal);
        assert!(got.length >= 6.0, "{}", got.length);
        // It leaves the line gently: the first poses on it still.
        assert!(got.poses[1].y.abs() < 1e-3, "{:?}", got.poses[1]);
        let jump = curvatures(&got.poses)
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .fold(0.0, f64::max);
        assert!(jump < 0.1, "{jump}");
        // A goal on the line: none.
        let on = SmoothJoin::default()
            .tail(&line, &along, &Pose::new(40.0, 0.0, 0.0), RADIUS, 0.25)
            .expect("a join");
        assert_eq!(on.length, 0.0);
        assert_eq!(on.poses.len(), 2);
    }

    #[test]
    fn frenet_finds_the_side_and_the_heading() {
        let (line, along) = straight(20.0);
        let f = frenet(&line, &along, &Pose::new(7.3, -1.1, 0.2), 0.0, 20.0).expect("near");
        assert!((f.s - 7.3).abs() < 1e-9 && (f.d + 1.1).abs() < 1e-9 && (f.yaw - 0.2).abs() < 1e-9);
    }
}
