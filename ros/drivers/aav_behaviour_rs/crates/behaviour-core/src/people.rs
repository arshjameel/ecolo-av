//! The stop for people: could a person reach the car's path before it could stop?
//!
//! Ben, 29 Nov: "for people we need to create a max distance they can travel assuming they
//! don't speed up to get hit by a car ... make sure we stop". The capstone's form is a
//! **reachable set**, as in Mobileye's Responsibility-Sensitive Safety (Shalev-Shwartz,
//! Shammah and Shashua, 2017, arXiv:1708.06374): assume the worst a person can do, and
//! keep the car's own stop clear of it.
//!
//! ```text
//!   T = reaction + v / braking            the car's time to stop from v (m/s)
//!   D = v·reaction + v² / (2·braking)     and the metres it needs
//!
//!   r(T) = r0 + v_top · T                 the person's circle by then (any way, top speed)
//!
//!        rear ──── front ════ the swept path: front .. front + D, ± half_width ════►
//!                                  ╲
//!                                   ( r(T) )  ← a person
//!
//!   the circle meets the swept path  ⇒  a `person` stop where it first meets it
//! ```
//!
//! | Who | Counts when | Top speed |
//! |---|---|---|
//! | a walker | the camera says `person`, or nobody named it and it moves | [`Reach::walker`], 2.5 m/s |
//! | a cyclist | the camera says `bicycle` | [`Reach::cyclist`], 7 m/s |
//! | anything else | never: a named car, a stop sign, a parked box | - |
//!
//! The top speeds (`docs/stopping.md` says why): 2.5 m/s is past where people start to
//! run (about 2 m/s, Hreljac 1993) and far past people's walking speeds at crossings
//! (means of about 1.2-1.5 m/s, Knoblauch et al. 1996); 7 m/s is 25 km/h, where an
//! e-bike's motor stops helping (EU Regulation 168/2013).
//!
//! Only the swept path ahead of the front bumper counts: someone beside or behind the car
//! can't be hit by it driving forward. The prediction (`things-core`'s `ahead`) is not used:
//! the worst case, not the likely one.

use crate::paths::{Car, Point};
use crate::{hypot, py_min};

/// m/s.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Speed(pub f64);

/// s.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Seconds(pub f64);

/// m/s²: braking.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Braking(pub f64);

/// What a thing is, for this rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Who {
    /// A person on foot, or anything unnamed that moves.
    Walker,
    /// A person on a bicycle.
    Cyclist,
}

impl Who {
    /// Who a thing of `kind` (its camera name) is; `moving`: it has moved long enough to
    /// count (`paths::MovingFor`). `None`: not a person (a named car, a sign, a parked box).
    #[must_use]
    pub fn of(kind: &str, moving: bool) -> Option<Who> {
        match kind {
            "person" => Some(Who::Walker),
            "bicycle" | "cyclist" => Some(Who::Cyclist),
            "unknown" | "" if moving => Some(Who::Walker),
            _ => None,
        }
    }
}

/// The rule's numbers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reach {
    /// A walker's top speed.
    pub walker: Speed,
    /// A cyclist's top speed.
    pub cyclist: Speed,
    /// From a person moving to the brake biting: the lidar's sweep, the things' tick, the
    /// behaviour's, ego's and the brake's lag.
    pub reaction: Seconds,
    /// How hard the car brakes to stop: the softer of the brake's most (vehicle.yaml's
    /// `max_brake`) and ego's `max_deceleration`, as ego never brakes harder.
    pub braking: Braking,
    /// Slower (standing too), the horizon is this speed's: a car about to set off.
    pub floor: Speed,
}

impl Default for Reach {
    fn default() -> Self {
        Reach {
            walker: Speed(2.5),
            cyclist: Speed(7.0),
            reaction: Seconds(0.5),
            braking: Braking(2.0),
            floor: Speed(0.3),
        }
    }
}

/// The car's stop from a speed: how long, and how far.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Horizon {
    /// s until it stands.
    pub time: Seconds,
    /// m it travels meanwhile.
    pub distance: f64,
}

impl Reach {
    /// A person's top speed.
    #[must_use]
    pub fn top(&self, who: Who) -> Speed {
        match who {
            Who::Walker => self.walker,
            Who::Cyclist => self.cyclist,
        }
    }

    /// The car's stop from `speed` (m/s; at least the floor).
    #[must_use]
    pub fn horizon(&self, speed: f64) -> Horizon {
        let v = speed.abs().max(self.floor.0);
        let (rho, a) = (self.reaction.0, self.braking.0.max(1e-6));
        Horizon {
            time: Seconds(rho + v / a),
            distance: v * rho + v * v / (2.0 * a),
        }
    }

    /// m: how far a person of `who`, `size` m round now, may reach in `t`.
    #[must_use]
    pub fn radius(&self, who: Who, size: f64, t: Seconds) -> f64 {
        size + self.top(who).0 * t.0.max(0.0)
    }
}

/// One person, in odom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Person {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m: their circle now: half their outline's longer side, and the tracker's doubt.
    pub size: f64,
    /// Walker or cyclist.
    pub who: Who,
}

/// Where the first person's circle meets the swept path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Meet {
    /// m along the road ahead from base_link (the line's start).
    pub along: f64,
    /// m: that person's circle at the horizon.
    pub radius: f64,
    /// The horizon it was judged at.
    pub horizon: Horizon,
}

/// m between the points checked along the swept path.
pub const STEP: f64 = 0.1;

/// The first place along the road where a person could be by the time the car could stop.
///
/// `car`: (x, y, yaw) in odom, as the people are. `road`: the road ahead's line in
/// base_link (empty or one point: straight ahead). `front`: the front bumper, m ahead of
/// base_link; `half_width`: half the car, and the margin. `speed`: the car's, m/s.
/// `None`: nobody can reach it in time.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn meets(
    people: &[Person],
    car: Car,
    road: &[Point],
    front: f64,
    half_width: f64,
    speed: f64,
    reach: &Reach,
) -> Option<Meet> {
    if people.is_empty() {
        return None;
    }
    let horizon = reach.horizon(speed);
    let (cx, cy, yaw) = car;
    let (c, s) = (yaw.cos(), yaw.sin());
    let here: Vec<(Point, f64)> = people
        .iter()
        .map(|p| {
            let (dx, dy) = (p.x - cx, p.y - cy);
            (
                (c * dx + s * dy, -s * dx + c * dy),
                reach.radius(p.who, p.size, horizon.time),
            )
        })
        .collect();
    let straight = [(0.0, 0.0), (front + horizon.distance + 1.0, 0.0)];
    let line: &[Point] = if road.len() >= 2 { road } else { &straight };
    let (start, end) = (front, front + horizon.distance);
    let mut along = 0.0;
    for pair in line.windows(2) {
        let ((ax, ay), (bx, by)) = (pair[0], pair[1]);
        let length = hypot(bx - ax, by - ay);
        if length <= 0.0 {
            continue;
        }
        if along + length >= start {
            // The points of this piece inside [start, end], every STEP m.
            let from = (start - along).max(0.0);
            let to = py_min(length, end - along);
            let mut k = from;
            while k <= to + 1e-9 {
                let (x, y) = (ax + (bx - ax) * k / length, ay + (by - ay) * k / length);
                let hit = here
                    .iter()
                    .filter(|((px, py), r)| hypot(px - x, py - y) <= half_width + r)
                    .map(|(_, r)| *r)
                    .reduce(f64::max);
                if let Some(radius) = hit {
                    return Some(Meet {
                        along: along + k,
                        radius,
                        horizon,
                    });
                }
                k += STEP;
            }
        }
        along += length;
        if along > end {
            break;
        }
    }
    None
}

/// How fast the car may go with these people about (RSS's proper response: slow until
/// nobody can reach the path before the car could stop; stop only if even the floor is
/// too fast).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SafeSpeed {
    /// Nobody can reach the path even at the top speed.
    Free,
    /// At this speed or slower nobody can (m/s, at least the floor).
    Slow(Speed),
    /// Even at the floor someone could: stop short of where they meet the path.
    Stop(Meet),
}

/// Bisections of the speed between the floor and the top (to about a millimetre a second).
const BISECTIONS: u32 = 20;

/// The fastest speed up to `top` (m/s) at which nobody could reach the car's path before
/// it could stop; the arguments as [`meets`]. The reach only grows with the speed, so a
/// bisection finds it.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn safe_speed(
    people: &[Person],
    car: Car,
    road: &[Point],
    front: f64,
    half_width: f64,
    top: f64,
    reach: &Reach,
) -> SafeSpeed {
    let meet = |v: f64| meets(people, car, road, front, half_width, v, reach);
    if meet(top).is_none() {
        return SafeSpeed::Free;
    }
    let floor = reach.floor.0;
    if let Some(m) = meet(floor) {
        return SafeSpeed::Stop(m);
    }
    let (mut low, mut high) = (floor, top);
    for _ in 0..BISECTIONS {
        let mid = 0.5 * (low + high);
        if meet(mid).is_none() {
            low = mid;
        } else {
            high = mid;
        }
    }
    SafeSpeed::Slow(Speed(low))
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRONT: f64 = 1.8;
    const HALF: f64 = 0.7;

    fn walker(x: f64, y: f64) -> Person {
        Person {
            x,
            y,
            size: 0.3,
            who: Who::Walker,
        }
    }

    fn meet(p: &[Person], speed: f64) -> Option<Meet> {
        meets(
            p,
            (0.0, 0.0, 0.0),
            &[],
            FRONT,
            HALF,
            speed,
            &Reach::default(),
        )
    }

    #[test]
    fn who_counts_as_a_person() {
        assert_eq!(Who::of("person", false), Some(Who::Walker));
        assert_eq!(Who::of("bicycle", false), Some(Who::Cyclist));
        assert_eq!(Who::of("unknown", true), Some(Who::Walker));
        assert_eq!(Who::of("unknown", false), None, "a parked box");
        assert_eq!(Who::of("car", true), None);
        assert_eq!(Who::of("stop sign", false), None);
    }

    #[test]
    fn the_horizon_is_the_reaction_and_the_braking() {
        let r = Reach::default();
        let h = r.horizon(3.0);
        assert!((h.time.0 - (0.5 + 1.5)).abs() < 1e-12);
        assert!((h.distance - (1.5 + 2.25)).abs() < 1e-12);
        // Standing: the floor's, as the car is about to set off.
        assert_eq!(r.horizon(0.0), r.horizon(0.3));
        assert!((r.radius(Who::Walker, 0.3, Seconds(2.0)) - 5.3).abs() < 1e-12);
        assert!((r.radius(Who::Cyclist, 0.3, Seconds(1.0)) - 7.3).abs() < 1e-12);
    }

    #[test]
    fn a_walker_beside_the_path_ahead_stops_a_fast_car_not_a_slow_one() {
        // 5 m ahead of the bumper, 3 m to the right: 2.3 m from the path's edge.
        let p = [walker(FRONT + 5.0, -3.0)];
        // 3 m/s: T 2 s, r 5.3 m; D 3.75 m. The path meets the circle before 5 m.
        let m = meet(&p, 3.0).expect("in reach");
        assert!(m.along >= FRONT && m.along < FRONT + 3.76, "{m:?}");
        // 1 m/s: T 1 s, r 2.8 m, D 0.75 m: the circle doesn't reach that stretch.
        assert_eq!(meet(&p, 1.0), None);
    }

    #[test]
    fn the_sidewalk_far_enough_away_never_stops_the_car() {
        // 5 m to the side, alongside the bumper: 4.3 m from the edge.
        let p = [walker(FRONT + 1.0, -5.0)];
        assert_eq!(meet(&p, 1.5), None, "1.5 m/s: r 2.05 m");
        assert!(meet(&p, 3.0).is_some(), "3 m/s: r 5.3 m reaches it");
    }

    #[test]
    fn someone_behind_the_car_is_not_in_the_swept_path() {
        // 1 m/s: r 2.8 m. Behind the rear axle, beside the rear wheel: out of reach of the
        // path ahead of the bumper, though they are near the car.
        let p = [walker(-3.0, 0.0), walker(0.0, -3.5)];
        assert_eq!(meet(&p, 1.0), None);
        // Beside the bumper, they could step in front.
        assert!(meet(&[walker(FRONT, -1.5)], 1.0).is_some());
    }

    #[test]
    fn a_walker_in_the_path_meets_it_at_the_bumper() {
        let m = meet(&[walker(FRONT + 2.0, 0.0)], 2.0).expect("in the way");
        assert!((m.along - FRONT).abs() < 1e-9, "{m:?}");
    }

    #[test]
    fn the_road_line_is_followed_round_a_bend() {
        // The road turns left 90 degrees at 3 m; a walker 2 m up the new way, inside it.
        let road: Vec<Point> = (0..=6)
            .map(|k| (0.5 * f64::from(k), 0.0))
            .chain((1..=10).map(|k| (3.0, 0.5 * f64::from(k))))
            .collect();
        let p = [walker(3.0, 2.0)];
        let m = meets(&p, (0.0, 0.0, 0.0), &road, 1.0, 0.5, 2.0, &Reach::default());
        assert!(m.is_some());
        // Straight ahead it would be 2 m off the line.
        let off = meets(
            &[walker(6.0, 4.0)],
            (0.0, 0.0, 0.0),
            &road,
            1.0,
            0.5,
            0.5,
            &Reach::default(),
        );
        assert_eq!(off, None);
    }

    #[test]
    fn the_car_turned_in_odom_sees_people_in_its_own_frame() {
        // The car faces north (yaw 90°): a walker 4 m north is ahead of it.
        let car = (10.0, 20.0, std::f64::consts::FRAC_PI_2);
        let p = [walker(10.0, 20.0 + FRONT + 1.0)];
        let m = meets(&p, car, &[], FRONT, HALF, 1.0, &Reach::default());
        assert!(m.is_some());
    }

    fn safe(p: &[Person], top: f64) -> SafeSpeed {
        safe_speed(p, (0.0, 0.0, 0.0), &[], FRONT, HALF, top, &Reach::default())
    }

    #[test]
    fn the_sidewalk_slows_the_car_to_a_safe_speed_and_the_way_stops_it() {
        assert_eq!(safe(&[], 3.0), SafeSpeed::Free);
        // 4 m to the side, just ahead: 3 m/s is too fast, some speed below it is not.
        let side = [walker(FRONT + 1.0, -4.0)];
        let SafeSpeed::Slow(v) = safe(&side, 3.0) else {
            panic!("{:?}", safe(&side, 3.0));
        };
        assert!(v.0 > 0.3 && v.0 < 3.0, "{v:?}");
        assert_eq!(meet(&side, v.0), None);
        assert!(meet(&side, v.0 + 0.01).is_some());
        // In the way: a stop, even at the floor.
        assert!(matches!(
            safe(&[walker(FRONT + 1.0, 0.0)], 3.0),
            SafeSpeed::Stop(_)
        ));
    }
}
