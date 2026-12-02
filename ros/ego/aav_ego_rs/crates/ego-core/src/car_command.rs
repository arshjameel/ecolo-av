//! The car command's twin of a twist (1 Dec; the trajectories design's option C).
//!
//! ```text
//!  driver ──twist────────► twist_mux (every lock) ──► ego: whose twist is this?
//!     └────car command (same stamp) ─────────────────► ego: its steering angle
//! ```
//!
//! A driver that knows the car sends, beside each twist, an Ackermann command with the
//! **same stamp** (`/drivers/<d>/car_cmd`): navigation, and people's drivers when asked
//! (the joystick's and the RC's, 1 Dec). twist_mux still decides who drives, with every
//! lock: ego takes a car command's angle only while the twist it obeys is that command's
//! twin, the same stamp and the same speed. A twist from a driver that sends none, a twist
//! the stop zone changed, or one with stamp 0 has no twin: ego steers from (v, w) as before.

use std::collections::VecDeque;

use crate::lag_lead::CommandKey;

/// m/s: a car command's speed (f32 on the wire) and its twin's (f64) may differ this much.
pub const SPEED_MATCH: f64 = 1e-4;
/// The car commands kept per driver: the twist reaches ego after a hop through twist_mux.
pub const KEEP: usize = 10;

/// One car command, as it came.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarCommand {
    /// The stamp's seconds.
    pub sec: i32,
    /// The stamp's nanoseconds.
    pub nanosec: u32,
    /// m/s, + forward.
    pub speed: f64,
    /// rad, + left: the front-wheel angle.
    pub steering: f64,
}

impl CarCommand {
    /// True if `key` is this command's twist: the same stamp (not 0) and speed.
    #[must_use]
    pub fn twin_of(&self, key: &CommandKey) -> bool {
        (self.sec, self.nanosec) != (0, 0)
            && (self.sec, self.nanosec) == (key.sec, key.nanosec)
            && (self.speed - key.vx).abs() <= SPEED_MATCH
    }
}

/// The latest car commands of each driver ego listens to (`car_cmd_drivers`).
#[derive(Debug, Clone, Default)]
pub struct CarCommands {
    drivers: Vec<(String, VecDeque<CarCommand>)>,
}

impl CarCommands {
    /// Listens to these drivers; none: never a car command.
    #[must_use]
    pub fn new(drivers: &[String]) -> Self {
        CarCommands {
            drivers: drivers
                .iter()
                .map(|d| (d.clone(), VecDeque::with_capacity(KEEP)))
                .collect(),
        }
    }

    /// True if no driver is listened to.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.drivers.is_empty()
    }

    /// A car command this driver sent; ignored from a driver not listened to.
    pub fn sent(&mut self, driver: &str, cmd: CarCommand) {
        if let Some((_, recent)) = self.drivers.iter_mut().find(|(d, _)| d == driver) {
            if recent.len() == KEEP {
                recent.pop_front();
            }
            recent.push_back(cmd);
        }
    }

    /// The driver and steering angle of the car command whose twin is `key`, if any.
    #[must_use]
    pub fn twin(&self, key: Option<&CommandKey>) -> Option<(&str, f64)> {
        let key = key?;
        self.drivers.iter().find_map(|(d, recent)| {
            recent
                .iter()
                .rev()
                .find(|c| c.twin_of(key) && c.steering.is_finite())
                .map(|c| (d.as_str(), c.steering))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(sec: i32, nanosec: u32, vx: f64) -> CommandKey {
        CommandKey {
            sec,
            nanosec,
            vx,
            wz: 0.1,
        }
    }

    fn car(sec: i32, nanosec: u32, speed: f64, steering: f64) -> CarCommand {
        CarCommand {
            sec,
            nanosec,
            speed,
            steering,
        }
    }

    fn nav() -> CarCommands {
        CarCommands::new(&["nav".to_string()])
    }

    #[test]
    fn the_same_stamp_and_speed_is_the_twin() {
        let mut c = nav();
        c.sent("nav", car(5, 100, 0.6, 0.2));
        assert_eq!(c.twin(Some(&key(5, 100, 0.6))), Some(("nav", 0.2)));
        // f32 on the wire.
        assert_eq!(
            c.twin(Some(&key(5, 100, f64::from(0.6f32)))),
            Some(("nav", 0.2))
        );
    }

    #[test]
    fn a_person_a_changed_speed_or_stamp_0_has_no_twin() {
        let mut c = nav();
        c.sent("nav", car(5, 100, 0.6, 0.2));
        c.sent("nav", car(0, 0, 0.0, 0.3));
        assert_eq!(c.twin(Some(&key(5, 200, 0.6))), None); // another stamp: a person
        assert_eq!(c.twin(Some(&key(5, 100, 0.0))), None); // the stop zone stopped it
        assert_eq!(c.twin(Some(&key(0, 0, 0.0))), None); // stamp 0: the panel
        assert_eq!(c.twin(None), None); // an unstamped twist
    }

    #[test]
    fn only_the_drivers_listened_to_and_only_the_last_few() {
        let mut c = nav();
        c.sent("ai", car(1, 0, 0.5, 0.1));
        assert_eq!(c.twin(Some(&key(1, 0, 0.5))), None);
        for i in 0..=KEEP as u32 {
            c.sent("nav", car(2, i, 0.5, 0.1));
        }
        assert_eq!(c.twin(Some(&key(2, 0, 0.5))), None); // fell out
        assert_eq!(c.twin(Some(&key(2, 1, 0.5))), Some(("nav", 0.1)));
        assert!(CarCommands::new(&[]).is_empty());
    }

    #[test]
    fn a_nan_angle_is_no_twin() {
        let mut c = nav();
        c.sent("nav", car(3, 0, 0.5, f64::NAN));
        assert_eq!(c.twin(Some(&key(3, 0, 0.5))), None);
    }
}
