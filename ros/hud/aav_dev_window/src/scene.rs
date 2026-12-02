//! What THE SCENE's title says about its picture and the car (Ben, 29 Nov: "the visual
//! (3d screen) never updated at all"). No Bevy, no egui, no ROS.
//!
//! In that dry run the picture did come; the car in it never moved: rung 1 failed on the
//! busy computer, rungs 2 to 4 stayed shut, and rung 7 ran in simulators of its own, out of
//! sight. A still picture and a stopped one looked the same. Now the title says which:
//!
//! | Title says | When |
//! |---|---|
//! | `no picture yet` | none has come |
//! | `NO NEW PICTURE for 6 s` | the last came over [`STALE`] ago: the cameras are quiet |
//! | `10 pictures a second · the car moving` | pictures come, the car moved in the last [`STILL`] (by the simulator's truth: on stands the odometry runs on) |
//! | `10 pictures a second · the car standing still 42 s` | pictures come, the car has not moved |

use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

/// No picture for this long: the picture is stale, not live.
pub const STALE: Duration = Duration::from_millis(1500);
/// The car has not moved [`MOVED`] for this long: it stands still.
pub const STILL: Duration = Duration::from_secs(2);
/// The car moved when it is this far from where it last moved, m.
pub const MOVED: f64 = 0.05;
/// Pictures are counted over this window.
const WINDOW: Duration = Duration::from_secs(2);

/// The picture's arrivals and the car's last move.
#[derive(Debug, Default)]
pub struct SceneWatch {
    pictures: VecDeque<Instant>,
    car: Option<([f64; 2], Instant)>,
}

/// Is the picture live?
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Freshness {
    /// None has come yet.
    Never,
    /// Pictures are coming.
    Live,
    /// The last one is older than [`STALE`].
    Stale,
}

impl SceneWatch {
    /// A picture came at `now`.
    pub fn picture(&mut self, now: Instant) {
        self.pictures.push_back(now);
        while self
            .pictures
            .front()
            .is_some_and(|t| now.duration_since(*t) > WINDOW)
        {
            self.pictures.pop_front();
        }
    }

    /// The car is at `(x, y)` (odom, m) at `now`.
    pub fn car(&mut self, now: Instant, at: [f64; 2]) {
        match self.car {
            Some((last, _)) if (at[0] - last[0]).hypot(at[1] - last[1]) < MOVED => {}
            _ => self.car = Some((at, now)),
        }
    }

    /// Whether the picture is live at `now`.
    #[must_use]
    pub fn freshness(&self, now: Instant) -> Freshness {
        match self.pictures.back() {
            None => Freshness::Never,
            Some(t) if now.duration_since(*t) > STALE => Freshness::Stale,
            Some(_) => Freshness::Live,
        }
    }

    /// Pictures a second, over the last [`WINDOW`] (0 when none came in it).
    #[must_use]
    pub fn rate(&self, now: Instant) -> f64 {
        let recent = self
            .pictures
            .iter()
            .filter(|t| now.duration_since(**t) <= WINDOW)
            .count();
        recent as f64 / WINDOW.as_secs_f64()
    }

    /// The title's words at `now`, and the picture's freshness.
    #[must_use]
    pub fn words(&self, now: Instant) -> (String, Freshness) {
        let fresh = self.freshness(now);
        let text = match fresh {
            Freshness::Never => "no picture yet".to_owned(),
            Freshness::Stale => {
                let age = self
                    .pictures
                    .back()
                    .map_or(0, |t| now.duration_since(*t).as_secs());
                format!("NO NEW PICTURE for {age} s")
            }
            Freshness::Live => {
                let car = match self.car {
                    None => String::new(),
                    Some((_, moved)) if now.duration_since(moved) < STILL => {
                        " · the car moving".to_owned()
                    }
                    Some((_, moved)) => format!(
                        " · the car standing still {} s",
                        now.duration_since(moved).as_secs()
                    ),
                };
                format!("{:.0} pictures a second{car}", self.rate(now))
            }
        };
        (text, fresh)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_says_live_and_moving_then_still_then_stale() {
        let t0 = Instant::now();
        let at = |s: f64| t0 + Duration::from_secs_f64(s);
        let mut w = SceneWatch::default();
        assert_eq!(w.words(t0), ("no picture yet".to_owned(), Freshness::Never));
        for i in 0..20 {
            let s = f64::from(i) * 0.1;
            w.picture(at(s));
            w.car(at(s), [s, 0.0]);
        }
        let (text, fresh) = w.words(at(1.95));
        assert_eq!(fresh, Freshness::Live);
        assert_eq!(text, "10 pictures a second · the car moving");
        // The car stops; the pictures keep coming.
        for i in 20..60 {
            let s = f64::from(i) * 0.1;
            w.picture(at(s));
            w.car(at(s), [1.9, 0.01]);
        }
        assert_eq!(
            w.words(at(5.95)).0,
            "10 pictures a second · the car standing still 4 s"
        );
        // The pictures stop.
        let (text, fresh) = w.words(at(12.0));
        assert_eq!(fresh, Freshness::Stale);
        assert_eq!(text, "NO NEW PICTURE for 6 s");
    }
}
