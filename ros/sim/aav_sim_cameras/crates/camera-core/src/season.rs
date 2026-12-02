//! The season the cameras draw (`season:=`, Ben's idea, 29 Nov): Christmas on the campus,
//! with no engine.
//!
//! | `season:=` | Draws |
//! |---|---|
//! | `auto` (the default) | Christmas from 25 November to 6 January (by the UTC date), none otherwise |
//! | `christmas` | snow on the grass and the roofs, snow on the trees' tops, string lights on the trees |
//! | `none` | the campus as it is: what every test and check pins |
//!
//! Only with `graphics:=pretty`: plain pictures never change. The lidar and radar read the
//! same shapes either way. Everything here is the same every run: the bulbs' places and
//! colours come from the tree, and their twinkle from the picture's own sim time.

use std::collections::HashMap;
use std::fmt;
use std::str::FromStr;
use std::time::{SystemTime, UNIX_EPOCH};

/// What the cameras draw for the time of year.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Season {
    /// The campus as it is.
    #[default]
    None,
    /// Snow, and lights on the trees.
    Christmas,
}

/// The `season:=` word: a season, or `auto` to go by the date.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SeasonChoice {
    /// Christmas from 25 November to 6 January, none otherwise.
    #[default]
    Auto,
    /// Christmas, whatever the date.
    Christmas,
    /// No season, whatever the date.
    None,
}

impl SeasonChoice {
    /// The season for this choice on `date` (month 1 to 12, day 1 to 31).
    #[must_use]
    pub fn on(self, date: (u32, u32)) -> Season {
        match self {
            Self::Christmas => Season::Christmas,
            Self::None => Season::None,
            Self::Auto if is_christmas_time(date.0, date.1) => Season::Christmas,
            Self::Auto => Season::None,
        }
    }

    /// The season for this choice today (the UTC date).
    #[must_use]
    pub fn today(self) -> Season {
        self.on(utc_month_day(SystemTime::now()))
    }
}

impl fmt::Display for Season {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::None => "none",
            Self::Christmas => "christmas",
        })
    }
}

/// A word that isn't `auto`, `christmas` or `none`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnknownSeason(pub String);

impl fmt::Display for UnknownSeason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "season {:?}: say auto, christmas or none", self.0)
    }
}

impl std::error::Error for UnknownSeason {}

impl FromStr for SeasonChoice {
    type Err = UnknownSeason;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "auto" => Ok(Self::Auto),
            "christmas" => Ok(Self::Christmas),
            "none" => Ok(Self::None),
            other => Err(UnknownSeason(other.to_owned())),
        }
    }
}

/// From 25 November to 6 January (Epiphany), both days in.
#[must_use]
pub fn is_christmas_time(month: u32, day: u32) -> bool {
    matches!((month, day), (11, 25..) | (12, _) | (1, ..=6))
}

/// The month and day (UTC) of a moment.
#[must_use]
pub fn utc_month_day(at: SystemTime) -> (u32, u32) {
    let days = at
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() / 86_400) as i64;
    // Howard Hinnant's days-to-civil, for the proleptic Gregorian calendar.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (month, day)
}

/// One tree's crown, found in a mesh of crowns: its middle and how far it reaches.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crown {
    /// Its middle (m).
    pub centre: [f64; 3],
    /// Half its width across (m).
    pub radius: f64,
}

/// Each crown in a soup of triangles (three corners each): the triangles that share
/// corners are one crown, as `tools/campus_world.py` makes each tree's ball. In the order
/// the file has them, so the same file gives the same crowns.
#[must_use]
pub fn crowns(positions: &[[f32; 3]]) -> Vec<Crown> {
    let triangles = positions.len() / 3;
    let mut parent: Vec<usize> = (0..triangles).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut first_at: HashMap<[u32; 3], usize> = HashMap::new();
    for (i, p) in positions.iter().enumerate() {
        let key = p.map(f32::to_bits);
        let t = i / 3;
        match first_at.get(&key) {
            Some(&other) => {
                let (a, b) = (find(&mut parent, t), find(&mut parent, other));
                if a != b {
                    parent[a.max(b)] = a.min(b);
                }
            }
            None => {
                first_at.insert(key, t);
            }
        }
    }
    // Each crown's box, in the order of its first triangle.
    let mut order: Vec<usize> = Vec::new();
    let mut boxes: HashMap<usize, [f64; 6]> = HashMap::new();
    for t in 0..triangles {
        let root = find(&mut parent, t);
        let b = boxes.entry(root).or_insert_with(|| {
            order.push(root);
            [f64::MAX, f64::MAX, f64::MAX, f64::MIN, f64::MIN, f64::MIN]
        });
        for p in &positions[3 * t..3 * t + 3] {
            for k in 0..3 {
                b[k] = b[k].min(f64::from(p[k]));
                b[k + 3] = b[k + 3].max(f64::from(p[k]));
            }
        }
    }
    order
        .iter()
        .map(|root| {
            let b = boxes[root];
            Crown {
                centre: [
                    (b[0] + b[3]) / 2.0,
                    (b[1] + b[4]) / 2.0,
                    (b[2] + b[5]) / 2.0,
                ],
                radius: ((b[3] - b[0]).max(b[4] - b[1])) / 2.0,
            }
        })
        .collect()
}

/// How far snow sits out from a crown's face (m), so it never flickers against it.
pub const SNOW_LIFT: f32 = 0.04;

/// The snow on a crown's top: each triangle that faces up (`up`, in the mesh's own frame)
/// more than a little, lifted [`SNOW_LIFT`] along its face. Three corners each, turning
/// anticlockwise seen from outside (as `tools/campus_world.py` writes them).
#[must_use]
pub fn snow_caps(positions: &[[f32; 3]], up: [f32; 3]) -> Vec<[f32; 3]> {
    positions
        .as_chunks::<3>()
        .0
        .iter()
        .filter_map(|&[a, b, c]| {
            let u = sub(b, a);
            let v = sub(c, a);
            let n = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if len <= 0.0 {
                return None;
            }
            let n = n.map(|x| x / len);
            let along = n[0] * up[0] + n[1] * up[1] + n[2] * up[2];
            (along > 0.45).then(|| {
                let lift = |p: [f32; 3]| [0, 1, 2].map(|k| p[k] + n[k] * SNOW_LIFT);
                [lift(a), lift(b), lift(c)]
            })
        })
        .flatten()
        .collect()
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// A light bulb's colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BulbColour {
    /// Red.
    Red,
    /// Green.
    Green,
    /// Gold, a warm white.
    Gold,
    /// Blue.
    Blue,
    /// White.
    White,
}

impl BulbColour {
    /// Every colour, in order.
    pub const ALL: [Self; 5] = [Self::Red, Self::Green, Self::Gold, Self::Blue, Self::White];

    /// Its light (linear RGB, the brightest part 1).
    #[must_use]
    pub fn rgb(self) -> [f32; 3] {
        match self {
            Self::Red => [1.0, 0.06, 0.04],
            Self::Green => [0.08, 1.0, 0.12],
            Self::Gold => [1.0, 0.62, 0.16],
            Self::Blue => [0.12, 0.28, 1.0],
            Self::White => [1.0, 0.95, 0.85],
        }
    }
}

/// How many groups twinkle out of step.
pub const PHASES: u8 = 3;
/// Seconds for one twinkle: slow.
pub const TWINKLE_PERIOD: f64 = 2.4;
/// Metres along the string between bulbs.
pub const BULB_SPACING: f64 = 0.6;
/// Turns of the string round a crown, top to bottom.
const TURNS: f64 = 3.0;

/// One bulb on a string of lights.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bulb {
    /// Where it hangs (m), in the crowns' frame.
    pub at: [f64; 3],
    /// Its colour.
    pub colour: BulbColour,
    /// Which twinkle group, 0 to [`PHASES`] - 1.
    pub phase: u8,
}

/// A string of lights wound round each crown, top to bottom, just outside it: its bulbs,
/// [`BULB_SPACING`] apart. Each tree's string starts at its own angle and its bulbs take
/// their colours in turn from their own place in it: the same trees, the same lights.
#[must_use]
pub fn bulbs(crowns: &[Crown]) -> Vec<Bulb> {
    crowns
        .iter()
        .enumerate()
        .flat_map(|(tree, crown)| {
            let r = crown.radius * 1.03 + 0.05;
            // Down the ball from 80 % up to 70 % down, round it TURNS times.
            let length = TURNS * std::f64::consts::TAU * r * 0.8;
            let n = ((length / BULB_SPACING).round() as usize).max(4);
            let start = hash(tree as u32, 1) * std::f64::consts::TAU;
            let palette = (hash(tree as u32, 2) * 5.0) as usize;
            (0..n).map(move |k| {
                let t = k as f64 / (n - 1) as f64;
                let h = r * (0.8 - 1.5 * t);
                let ring = (r * r - h * h).max(0.0).sqrt();
                let a = start + t * TURNS * std::f64::consts::TAU;
                Bulb {
                    at: [
                        crown.centre[0] + ring * a.cos(),
                        crown.centre[1] + ring * a.sin(),
                        crown.centre[2] + h,
                    ],
                    colour: BulbColour::ALL[(palette + k) % BulbColour::ALL.len()],
                    phase: (k % usize::from(PHASES)) as u8,
                }
            })
        })
        .collect()
}

/// How bright a twinkle group shines at sim time `t` (s): from 0.25 to 1, slowly, each
/// group a third of a twinkle after the last.
#[must_use]
pub fn twinkle(phase: u8, t: f64) -> f32 {
    let x = t / TWINKLE_PERIOD + f64::from(phase) / f64::from(PHASES);
    (0.625 + 0.375 * (x * std::f64::consts::TAU).sin()) as f32
}

fn hash(x: u32, seed: u32) -> f64 {
    let mut h = x
        .wrapping_mul(0x8da6_b343)
        .wrapping_add(seed.wrapping_mul(0xcb1a_b31f));
    h ^= h >> 13;
    h = h.wrapping_mul(0x5bd1_e995);
    h ^= h >> 15;
    f64::from(h) / (f64::from(u32::MAX) + 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn christmas_time_by_the_date() {
        assert!(!is_christmas_time(11, 24));
        assert!(is_christmas_time(11, 25));
        assert!(is_christmas_time(12, 1));
        assert!(is_christmas_time(12, 31));
        assert!(is_christmas_time(1, 6));
        assert!(!is_christmas_time(1, 7));
        assert!(!is_christmas_time(7, 1));
        assert_eq!(SeasonChoice::Auto.on((11, 29)), Season::Christmas);
        assert_eq!(SeasonChoice::Auto.on((3, 1)), Season::None);
        assert_eq!(SeasonChoice::None.on((12, 25)), Season::None);
        assert_eq!(SeasonChoice::Christmas.on((7, 4)), Season::Christmas);
        assert_eq!("none".parse(), Ok(SeasonChoice::None));
        assert!("easter".parse::<SeasonChoice>().is_err());
    }

    #[test]
    fn dates_from_the_clock() {
        let day = |d: u64| UNIX_EPOCH + Duration::from_secs(d * 86_400 + 3600);
        assert_eq!(utc_month_day(day(0)), (1, 1));
        // 29 Nov 2026 is day 20,786; 29 Feb 2024 is 19,782.
        assert_eq!(utc_month_day(day(20_786)), (11, 29));
        assert_eq!(utc_month_day(day(19_782)), (2, 29));
        assert_eq!(utc_month_day(day(19_783)), (3, 1));
    }

    /// Two balls that share no corner: two crowns.
    fn two_tetrahedra() -> Vec<[f32; 3]> {
        let ball = |c: [f32; 3], r: f32| {
            // A low tetrahedron, each face anticlockwise from outside.
            let p = [
                [c[0] + r, c[1], c[2]],
                [c[0] - r, c[1] + r, c[2]],
                [c[0] - r, c[1] - r, c[2]],
                [c[0], c[1], c[2] + 0.5 * r],
            ];
            vec![
                p[0], p[2], p[1], p[0], p[1], p[3], p[1], p[2], p[3], p[2], p[0], p[3],
            ]
        };
        let mut v = ball([0.0, 0.0, 5.0], 2.0);
        v.extend(ball([10.0, 0.0, 6.0], 3.0));
        v
    }

    #[test]
    fn crowns_are_the_triangles_that_touch() {
        let found = crowns(&two_tetrahedra());
        assert_eq!(found.len(), 2);
        assert!((found[0].centre[0] - 0.0).abs() < 1e-6);
        assert!((found[1].centre[0] - 10.0).abs() < 1e-6);
        assert!((found[0].radius - 2.0).abs() < 1e-6);
        assert!((found[1].radius - 3.0).abs() < 1e-6);
    }

    #[test]
    fn snow_only_on_the_tops() {
        let caps = snow_caps(&two_tetrahedra(), [0.0, 0.0, 1.0]);
        // Each ball: the three slanted faces up; its flat bottom faces down.
        assert_eq!(caps.len(), 2 * 3 * 3);
        // Lifted off the face.
        assert!(caps.iter().all(|p| p[2] >= 5.0));
    }

    #[test]
    fn lights_wind_round_each_tree_the_same_every_time() {
        let found = crowns(&two_tetrahedra());
        let lights = bulbs(&found);
        assert_eq!(lights, bulbs(&found));
        assert!(lights.len() > 2 * 4);
        for b in &lights {
            let c = if b.at[0] < 5.0 { found[0] } else { found[1] };
            let d = (0..3)
                .map(|k| (b.at[k] - c.centre[k]).powi(2))
                .sum::<f64>()
                .sqrt();
            // On the string just outside the crown.
            assert!((d - (c.radius * 1.03 + 0.05)).abs() < 1e-6, "{d}");
            assert!(b.phase < PHASES);
        }
        // Every colour shows.
        for colour in BulbColour::ALL {
            assert!(lights.iter().any(|b| b.colour == colour));
        }
    }

    #[test]
    fn twinkle_is_slow_and_out_of_step() {
        for t in [0.0, 0.7, 13.1] {
            for p in 0..PHASES {
                let k = twinkle(p, t);
                assert!((0.25..=1.0).contains(&k));
                assert!((k - twinkle(p, t + TWINKLE_PERIOD * 10.0)).abs() < 1e-4);
            }
        }
        assert_ne!(twinkle(0, 0.0), twinkle(1, 0.0));
    }
}
