//! The joystick as an Ackermann driver (1 Dec; Ben: "ackermann all the way down"). No ROS.
//!
//! ```text
//!   joy_node ─> joy_alive ─/drivers/joy/joy_checked─> JoyTeleop ─> (v, w)  ─cmd_vel─> twist_mux
//!                                                         └──> (v, angle) ─car_cmd─> ego
//! ```
//!
//! A challenger to stock `teleop_twist_joy`, reading the same settings
//! (`aav_teleop/config/teleop_twist_joy.yaml`). Where stock's steering stick is a turn rate
//! (so a stopped car can't steer), here it is the **front wheels' angle**: the stick x
//! `max_steering_angle`. The twist carries the bicycle model's turn rate for that angle,
//! `w = v tan(angle) / wheelbase`; the car command carries the angle itself.
//!
//! | The deadman (`enable_button`) | This driver |
//! |---|---|
//! | held | a command for each Joy message: speed = the stick x `scale_linear.x` (with the turbo button held too: `scale_linear_turbo.x`) |
//! | released | one zero, then nothing, as `teleop_twist_joy` (also one at start-up) |
//!
//! The zero keeps the last angle: speed 0, the wheels left where they are.
//!
//! | Differs from `teleop_twist_joy` | Why |
//! |---|---|
//! | `require_enable_button: false` and a negative `enable_button` are refused | a person must hold the deadman |
//! | the turbo button drives only with the deadman held too | stock lets turbo drive alone |
//! | an axis past ±1 is cut to ±1; NaN is 0 | a broken pad never asks more than full stick |
//! | `scale_angular.yaw` is not used | the stick is an angle, not a turn rate |
#![warn(missing_docs, clippy::must_use_candidate)]

use std::fmt;

/// The driver's settings: `teleop_twist_joy.yaml`'s, and two of `vehicle.yaml`'s numbers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// The deadman (`enable_button`).
    pub enable_button: usize,
    /// The turbo button (`enable_turbo_button`; None: -1, no turbo).
    pub turbo_button: Option<usize>,
    /// The speed axis (`axis_linear.x`; None: -1, never moves).
    pub speed_axis: Option<usize>,
    /// m/s at full stick (`scale_linear.x`).
    pub speed_scale: f64,
    /// m/s at full stick with turbo (`scale_linear_turbo.x`).
    pub turbo_speed_scale: f64,
    /// The steering axis (`axis_angular.yaw`; None: -1, always straight).
    pub steering_axis: Option<usize>,
    /// Stick left steers left in reverse too (`inverted_reverse`), like a steering wheel.
    pub inverted_reverse: bool,
    /// rad at full stick (`vehicle.yaml`'s `max_steering_angle`).
    pub max_steering_angle: f64,
    /// m (`vehicle.yaml`'s `wheelbase`).
    pub wheelbase: f64,
}

impl Default for Settings {
    /// `teleop_twist_joy.yaml`'s numbers today, and the car's.
    fn default() -> Self {
        Settings {
            enable_button: 0,
            turbo_button: None,
            speed_axis: Some(1),
            speed_scale: 1.0,
            turbo_speed_scale: 1.0,
            steering_axis: Some(0),
            inverted_reverse: true,
            max_steering_angle: 0.5,
            wheelbase: 1.57,
        }
    }
}

/// Why settings were refused.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SettingsError {
    /// `max_steering_angle` not above 0 and below pi/2.
    SteeringLimit(f64),
    /// `wheelbase` not above 0.
    Wheelbase(f64),
    /// A speed scale that is not a finite number.
    SpeedScale(f64),
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SettingsError::SteeringLimit(a) => {
                write!(
                    f,
                    "max_steering_angle:={a}: must be above 0 and below pi/2 rad"
                )
            }
            SettingsError::Wheelbase(l) => write!(f, "wheelbase:={l}: must be above 0 m"),
            SettingsError::SpeedScale(s) => write!(f, "a speed scale of {s}: not a number"),
        }
    }
}

impl std::error::Error for SettingsError {}

impl Settings {
    /// The settings, or why not.
    ///
    /// # Errors
    ///
    /// A steering limit outside (0, pi/2), a wheelbase not above 0, or a speed scale
    /// that isn't finite.
    pub fn checked(self) -> Result<Self, SettingsError> {
        let a = self.max_steering_angle;
        if !(a > 0.0 && a < std::f64::consts::FRAC_PI_2) {
            return Err(SettingsError::SteeringLimit(a));
        }
        if !(self.wheelbase > 0.0 && self.wheelbase.is_finite()) {
            return Err(SettingsError::Wheelbase(self.wheelbase));
        }
        if let Some(bad) = [self.speed_scale, self.turbo_speed_scale]
            .into_iter()
            .find(|s| !s.is_finite())
        {
            return Err(SettingsError::SpeedScale(bad));
        }
        Ok(self)
    }
}

/// One command: the twist, and the steering angle it came from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command {
    /// m/s, + forward.
    pub v: f64,
    /// rad/s, + left: the bicycle model's turn rate for `angle` at `v`.
    pub w: f64,
    /// rad, + left: the front wheels' angle (the car command's).
    pub angle: f64,
}

/// `x` within -1..1; NaN is 0.
fn clamp1(x: f64) -> f64 {
    if x.is_nan() {
        0.0
    } else {
        x.clamp(-1.0, 1.0)
    }
}

/// True if button `i` is in the message and pressed.
fn pressed(buttons: &[i32], i: usize) -> bool {
    buttons.get(i).is_some_and(|&b| b != 0)
}

/// Axis `i` within -1..1; 0 if none or not in the message (as `teleop_twist_joy`).
fn axis(axes: &[f32], i: Option<usize>) -> f64 {
    i.and_then(|i| axes.get(i))
        .map_or(0.0, |&a| clamp1(f64::from(a)))
}

/// The driver's state: has it sent its one zero, and the last angle.
#[derive(Debug, Clone)]
pub struct JoyTeleop {
    settings: Settings,
    sent_stop: bool,
    angle: f64,
}

impl JoyTeleop {
    /// A driver that has sent nothing yet.
    ///
    /// # Errors
    ///
    /// The settings' own (`Settings::checked`).
    pub fn new(settings: Settings) -> Result<Self, SettingsError> {
        Ok(JoyTeleop {
            settings: settings.checked()?,
            sent_stop: false,
            angle: 0.0,
        })
    }

    /// Its settings.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// The command for one Joy message, or None: publish nothing.
    pub fn on_joy(&mut self, axes: &[f32], buttons: &[i32]) -> Option<Command> {
        let s = &self.settings;
        if !pressed(buttons, s.enable_button) {
            // Released: one zero (speed 0, the wheels where they are), then nothing.
            if self.sent_stop {
                return None;
            }
            self.sent_stop = true;
            return Some(Command {
                v: 0.0,
                w: 0.0,
                angle: self.angle,
            });
        }
        let turbo = s.turbo_button.is_some_and(|b| pressed(buttons, b));
        let scale = if turbo {
            s.turbo_speed_scale
        } else {
            s.speed_scale
        };
        let v = axis(axes, s.speed_axis) * scale;
        let stick = axis(axes, s.steering_axis);
        // teleop_twist_joy without inverted_reverse flips the turn rate's sign, not the
        // wheels': backing up, stick left then turns the wheels right. The same here.
        let sign = if v < 0.0 && !s.inverted_reverse {
            -1.0
        } else {
            1.0
        };
        let angle = sign * stick * s.max_steering_angle;
        self.sent_stop = false;
        self.angle = angle;
        Some(Command {
            v,
            w: v * angle.tan() / s.wheelbase,
            angle,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn teleop() -> JoyTeleop {
        JoyTeleop::new(Settings::default()).expect("settings")
    }

    /// Axes (steer, speed) and the deadman.
    fn joy(t: &mut JoyTeleop, steer: f32, speed: f32, deadman: bool) -> Option<Command> {
        t.on_joy(&[steer, speed], &[i32::from(deadman), 0])
    }

    #[test]
    fn held_the_speed_is_the_stick_and_the_angle_the_stick_times_the_limit() {
        let mut t = teleop();
        let c = joy(&mut t, 0.5, 0.8, true).expect("driving");
        assert_eq!(c.v, f64::from(0.8f32));
        assert_eq!(c.angle, 0.25);
        assert!((c.w - c.v * 0.25f64.tan() / 1.57).abs() < 1e-15);
    }

    #[test]
    fn the_wheels_turn_at_a_standstill() {
        let mut t = teleop();
        let c = joy(&mut t, -1.0, 0.0, true).expect("driving");
        assert_eq!((c.v, c.w, c.angle), (0.0, 0.0, -0.5));
    }

    #[test]
    fn released_one_zero_then_nothing_keeping_the_angle() {
        let mut t = teleop();
        // At start-up, as teleop_twist_joy: one zero, the wheels straight.
        let first = joy(&mut t, 0.3, 0.9, false).expect("one zero");
        assert_eq!((first.v, first.w, first.angle), (0.0, 0.0, 0.0));
        assert_eq!(joy(&mut t, 0.3, 0.9, false), None);
        let drive = joy(&mut t, 0.6, 0.5, true).expect("driving");
        let stop = joy(&mut t, -0.6, 0.5, false).expect("one zero");
        assert_eq!((stop.v, stop.w), (0.0, 0.0)); // a stop is a stop
        assert_eq!(stop.angle, drive.angle); // the wheels where they were
        assert_eq!(joy(&mut t, -0.6, 0.5, false), None);
        assert_eq!(joy(&mut t, -0.6, 0.5, false), None);
        // Held again: driving, and a later release sends its own zero.
        assert!(joy(&mut t, 0.0, 0.5, true).is_some());
        assert_eq!(joy(&mut t, 0.0, 0.5, false).map(|c| c.v), Some(0.0));
    }

    #[test]
    fn a_short_message_is_released_and_still() {
        let mut t = teleop();
        let _ = joy(&mut t, 0.0, 0.0, true);
        // No buttons at all: the deadman is not held.
        assert_eq!(t.on_joy(&[0.5, 0.5], &[]).map(|c| c.v), Some(0.0));
        // The deadman, but no axes: still, and straight.
        let c = t.on_joy(&[], &[1]).expect("driving");
        assert_eq!((c.v, c.angle), (0.0, 0.0));
    }

    #[test]
    fn past_the_end_is_full_stick_and_nan_is_zero() {
        let mut t = teleop();
        let c = joy(&mut t, 3.0, -7.0, true).expect("driving");
        assert_eq!((c.v, c.angle), (-1.0, 0.5));
        let c = joy(&mut t, f32::NAN, f32::NAN, true).expect("driving");
        assert_eq!((c.v, c.w, c.angle), (0.0, 0.0, 0.0));
    }

    #[test]
    fn turbo_needs_the_deadman_too() {
        let mut t = JoyTeleop::new(Settings {
            turbo_button: Some(1),
            turbo_speed_scale: 2.0,
            ..Settings::default()
        })
        .expect("settings");
        assert_eq!(t.on_joy(&[0.0, 1.0], &[1, 1]).map(|c| c.v), Some(2.0));
        assert_eq!(t.on_joy(&[0.0, 1.0], &[1, 0]).map(|c| c.v), Some(1.0));
        // Turbo alone: a release (stock would drive at turbo speed).
        assert_eq!(t.on_joy(&[0.0, 1.0], &[0, 1]).map(|c| c.v), Some(0.0));
        assert_eq!(t.on_joy(&[0.0, 1.0], &[0, 1]), None);
    }

    #[test]
    fn reversing_the_stick_steers_as_teleop_twist_joy_would() {
        // inverted_reverse (our yaml): stick left, wheels left, backing up too.
        let mut t = teleop();
        let c = joy(&mut t, 1.0, -0.5, true).expect("driving");
        assert_eq!(c.angle, 0.5);
        // Backing up with the wheels left turns the car right.
        assert!(c.w < 0.0);
        // Without it: stock flips the turn rate, so the wheels go right.
        let mut t = JoyTeleop::new(Settings {
            inverted_reverse: false,
            ..Settings::default()
        })
        .expect("settings");
        let c = joy(&mut t, 1.0, -0.5, true).expect("driving");
        assert_eq!(c.angle, -0.5);
        assert!(c.w > 0.0); // stock's +stick in reverse: + turn rate
    }

    #[test]
    fn the_turn_rate_gives_back_the_angle() {
        // ego from the twist alone (atan(L w / v)) finds the same angle while moving.
        let mut t = teleop();
        for (steer, speed) in [(0.3, 0.7), (-0.9, 0.2), (0.4, -0.6), (-1.0, -1.0)] {
            let c = joy(&mut t, steer, speed, true).expect("driving");
            let back = (1.57 * c.w / c.v).atan();
            assert!((back - c.angle).abs() < 1e-12, "{steer} {speed}");
        }
    }

    #[test]
    fn bad_settings_are_refused() {
        let bad = |s: Settings| JoyTeleop::new(s).err();
        let d = Settings::default();
        assert_eq!(
            bad(Settings {
                max_steering_angle: 0.0,
                ..d
            }),
            Some(SettingsError::SteeringLimit(0.0))
        );
        assert!(bad(Settings {
            max_steering_angle: f64::NAN,
            ..d
        })
        .is_some());
        assert!(bad(Settings {
            max_steering_angle: 2.0,
            ..d
        })
        .is_some());
        assert_eq!(
            bad(Settings {
                wheelbase: -1.0,
                ..d
            }),
            Some(SettingsError::Wheelbase(-1.0))
        );
        assert!(bad(Settings {
            speed_scale: f64::INFINITY,
            ..d
        })
        .is_some());
        assert!(bad(d).is_none());
    }
}
