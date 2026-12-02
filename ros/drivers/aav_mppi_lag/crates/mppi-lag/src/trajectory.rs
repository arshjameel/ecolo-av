//! The trajectory as a speed reference (the trajectories design, step 3: the followers
//! track it; `docs/designs/2026-11-30_trajectories.md`).
//!
//! `/world/trajectory` (aav_interfaces/Trajectory) is the road ahead's line with a planned
//! speed, acceleration and time at each point; its arrays end at the first stop. A
//! follower keeps following the plan's line (`/plan`): from the trajectory it takes only
//! **how fast**, step by step along its own horizon.
//!
//! ```text
//!   the trajectory:  ●────●────●────●────●────■   (speed, accel, time at each point)
//!   the car:           ▲ its foot: the nearest point on the line → the foot's time t0
//!   the horizon:     step k's speed = the planned speed at t0 + (k + 1) dt
//!                    step k's command = the same at t0 + (k + 1) dt + lead
//! ```
//!
//! | Choice | What | Why |
//! |---|---|---|
//! | Foot | the nearest point on the line's segments | the trajectory starts at the car's foot and is a few tens of metres long |
//! | Time at the foot | linear in arc length between two points | simple; the points are 0.5 m apart |
//! | Speed at a time | linear in time between two points | exact: the accel is constant from one point to the next |
//! | Accel at the foot | the segment's own (from this point to the next) | as the message gives it |
//! | Past the last point | the last point's speed and accel | the last is the stop (0 m/s), or the road ahead's end |
//! | By time, not by distance | the step's time from the foot | a car at a stop starts: by distance, the speed at the foot (0) would hold it there |
//!
//! No ROS here: the node fills [`TrajectoryPoint`]s from the message.

/// One point of the trajectory.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TrajectoryPoint {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m/s planned (0 or more: forward only).
    pub speed: f64,
    /// m/s² planned from this point to the next (+ speeding up).
    pub accel: f64,
    /// s from the trajectory's stamp to reach the point.
    pub time: f64,
}

/// A trajectory: at least one point, every number finite, the times never falling.
#[derive(Debug, Clone, PartialEq)]
pub struct Trajectory {
    points: Vec<TrajectoryPoint>,
}

/// Where the car is on a trajectory.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajectoryFoot {
    /// m along the line from its first point.
    pub along: f64,
    /// m from the car to the line.
    pub distance: f64,
    /// s from the stamp the plan reaches the foot.
    pub time: f64,
    /// m/s planned at the foot.
    pub speed: f64,
    /// m/s² planned at the foot (the segment's; past the end, the last point's).
    pub accel: f64,
}

/// The speed reference along a horizon, a step at a time.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SpeedReference {
    /// m/s: the speed planned at the end of each step (the car's, to be compared with
    /// what a model predicts).
    pub speeds: Vec<f64>,
    /// m/s: the most each step's command may ask (the speed planned `lead` s later: the
    /// command leads the car by the lags in between).
    pub commands: Vec<f64>,
}

impl Trajectory {
    /// The trajectory of these points. `None` if there are none, a number isn't finite, a
    /// speed is below 0, or a time falls.
    #[must_use]
    pub fn new(points: impl IntoIterator<Item = TrajectoryPoint>) -> Option<Self> {
        let points: Vec<TrajectoryPoint> = points.into_iter().collect();
        let finite = points.iter().all(|p| {
            [p.x, p.y, p.speed, p.accel, p.time]
                .iter()
                .all(|v| v.is_finite())
                && p.speed >= 0.0
        });
        let rising = points.windows(2).all(|w| w[1].time >= w[0].time);
        (!points.is_empty() && finite && rising).then_some(Self { points })
    }

    /// The points.
    #[must_use]
    pub fn points(&self) -> &[TrajectoryPoint] {
        &self.points
    }

    /// The same trajectory with each point moved by `f` (x, y) -> (x, y): into another
    /// frame. The speeds and times stay.
    #[must_use]
    pub fn moved(&self, f: impl Fn(f64, f64) -> (f64, f64)) -> Self {
        let points = self
            .points
            .iter()
            .map(|p| {
                let (x, y) = f(p.x, p.y);
                TrajectoryPoint { x, y, ..*p }
            })
            .collect();
        Self { points }
    }

    /// The car at (x, y): its foot on the line, and the plan there.
    #[must_use]
    pub fn foot(&self, x: f64, y: f64) -> TrajectoryFoot {
        let first = self.points[0];
        let mut best = TrajectoryFoot {
            along: 0.0,
            distance: (x - first.x).hypot(y - first.y),
            time: first.time,
            speed: first.speed,
            accel: first.accel,
        };
        let mut start = 0.0;
        for w in self.points.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let length = dx.hypot(dy);
            let share = if length > 1e-9 {
                (((x - a.x) * dx + (y - a.y) * dy) / (length * length)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (fx, fy) = (a.x + dx * share, a.y + dy * share);
            let distance = (x - fx).hypot(y - fy);
            if distance < best.distance {
                let time = a.time + (b.time - a.time) * share;
                best = TrajectoryFoot {
                    along: start + length * share,
                    distance,
                    time,
                    speed: self.speed_at(time),
                    accel: if share >= 1.0 { b.accel } else { a.accel },
                };
            }
            start += length;
        }
        best
    }

    /// m/s planned at `time` s from the stamp: linear between the points (exact for a
    /// constant accel between them); before the first, the first's; past the last, the
    /// last's.
    #[must_use]
    pub fn speed_at(&self, time: f64) -> f64 {
        let after = self.points.partition_point(|p| p.time <= time);
        match (
            after.checked_sub(1).map(|i| self.points[i]),
            self.points.get(after),
        ) {
            (None, Some(first)) => first.speed,
            (Some(last), None) => last.speed,
            (Some(a), Some(b)) => {
                let span = b.time - a.time;
                if span > 1e-9 {
                    a.speed + (b.speed - a.speed) * (time - a.time) / span
                } else {
                    b.speed
                }
            }
            (None, None) => 0.0,
        }
    }

    /// The speed reference for `steps` steps of `dt` s, the car's foot at `from` s:
    /// step k's speed at `from + (k + 1) dt`, its command `lead` s later.
    #[must_use]
    pub fn reference(&self, from: f64, dt: f64, steps: usize, lead: f64) -> SpeedReference {
        let at = |k: usize, extra: f64| self.speed_at(from + (k as f64 + 1.0) * dt + extra);
        SpeedReference {
            speeds: (0..steps).map(|k| at(k, 0.0)).collect(),
            commands: (0..steps).map(|k| at(k, lead.max(0.0))).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight line along x, 0.5 m apart: from 0 m/s, speeding up at 1 m/s² to 1 m/s,
    /// then on at 1 m/s, the times from the speeds.
    fn speeding_up() -> Trajectory {
        let mut points = Vec::new();
        let (mut v, mut t) = (0.0_f64, 0.0);
        for i in 0..10 {
            let accel = if v < 1.0 - 1e-9 { 1.0 } else { 0.0 };
            points.push(TrajectoryPoint {
                x: f64::from(i) * 0.5,
                y: 0.0,
                speed: v,
                accel,
                time: t,
            });
            let next = (v * v + 2.0 * accel * 0.5).sqrt().min(1.0);
            t += 0.5 * 2.0 / (v + next);
            v = next;
        }
        Trajectory::new(points).expect("valid")
    }

    #[test]
    fn refuses_empty_non_finite_negative_or_falling() {
        assert!(Trajectory::new([]).is_none());
        let p = TrajectoryPoint::default();
        assert!(Trajectory::new([p]).is_some(), "one point: a stop here");
        let nan = TrajectoryPoint { x: f64::NAN, ..p };
        assert!(Trajectory::new([p, nan]).is_none());
        let back = TrajectoryPoint { speed: -0.1, ..p };
        assert!(Trajectory::new([back]).is_none());
        let late = TrajectoryPoint { time: 1.0, ..p };
        assert!(Trajectory::new([late, p]).is_none(), "time falls");
    }

    #[test]
    fn the_foot_is_the_nearest_point_on_the_line() {
        let t = speeding_up();
        let foot = t.foot(0.25, 0.3);
        assert!((foot.along - 0.25).abs() < 1e-9);
        assert!((foot.distance - 0.3).abs() < 1e-9);
        // Halfway between points 0 (0 m/s) and 1 (1 m/s, 1 s): the time halfway, the
        // speed at it, the segment's accel.
        assert!((foot.time - 0.5).abs() < 1e-9);
        assert!((foot.speed - 0.5).abs() < 1e-9);
        assert!((foot.accel - 1.0).abs() < 1e-12);
        // Behind the start: the first point's plan.
        let behind = t.foot(-2.0, 0.0);
        assert!(behind.along.abs() < 1e-12 && behind.speed.abs() < 1e-12);
        // Past the end: the last point's.
        let past = t.foot(20.0, 0.0);
        let last = t.points()[9];
        assert!((past.time - last.time).abs() < 1e-9 && (past.speed - 1.0).abs() < 1e-9);
    }

    #[test]
    fn the_speed_is_linear_in_time_and_held_past_the_ends() {
        let t = speeding_up();
        // Speeding up at 1 m/s² from 0: the speed is the time, exactly, up to 1 m/s.
        for time in [0.1, 0.4, 0.7, 0.95] {
            assert!((t.speed_at(time) - time).abs() < 1e-9, "at {time} s");
        }
        assert!(t.speed_at(-1.0).abs() < 1e-12);
        assert!((t.speed_at(100.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_car_at_rest_gets_a_speed_to_start_with() {
        let t = speeding_up();
        let foot = t.foot(0.0, 0.0);
        let r = t.reference(foot.time, 0.05, 20, 0.3);
        assert_eq!(r.speeds.len(), 20);
        assert!((r.speeds[0] - 0.05).abs() < 1e-9, "the speed a step later");
        assert!(
            (r.commands[0] - 0.35).abs() < 1e-9,
            "the command leads by 0.3 s"
        );
        assert!(r.speeds.windows(2).all(|w| w[1] >= w[0]));
        assert!((r.speeds[19] - 1.0).abs() < 1e-9, "1 m/s from 1 s on");
    }

    #[test]
    fn a_stop_ahead_brings_the_reference_to_zero() {
        // 1 m/s, slowing at 1 m/s² over the last 0.5 m: 0 m/s at the end, held after it.
        let slowing = [
            (0.0, 1.0, 0.0, 0.0),
            (0.5, 1.0, -1.0, 0.5),
            (1.0, 0.0, 0.0, 1.5),
        ]
        .map(|(x, speed, accel, time)| TrajectoryPoint {
            x,
            y: 0.0,
            speed,
            accel,
            time,
        });
        let t = Trajectory::new(slowing).expect("valid");
        let r = t.reference(0.0, 0.1, 30, 0.0);
        assert!((r.speeds[4] - 1.0).abs() < 1e-9, "at 0.5 s: still 1 m/s");
        assert!((r.speeds[9] - 0.5).abs() < 1e-9, "at 1.0 s: half way down");
        assert!(r.speeds[14..].iter().all(|v| v.abs() < 1e-9), "stopped");
        assert_eq!(r.speeds, r.commands, "no lead: the same");
        // Into the slowing: the foot's accel is the segment's.
        assert!((t.foot(0.75, 0.0).accel + 1.0).abs() < 1e-12);
    }

    #[test]
    fn moved_keeps_the_plan() {
        let t = speeding_up();
        let m = t.moved(|x, y| (y, x + 2.0));
        let (a, b) = (t.points()[3], m.points()[3]);
        assert!((b.x - a.y).abs() < 1e-12 && (b.y - a.x - 2.0).abs() < 1e-12);
        assert!((b.speed - a.speed).abs() < 1e-12 && (b.time - a.time).abs() < 1e-12);
    }
}
