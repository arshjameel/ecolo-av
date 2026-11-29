//! Today's numbers: the I2C addresses, and how the spine's units become device units.
//!
//! | Spine | Device | Today |
//! |---|---|---|
//! | steering, rad (positive left) | steering Jrk target | 1950 centre, 3100 a radian, 400 to 3500 |
//! | brake, 0 to 1 | brake Jrk target | 400 released to 3500 full |
//! | throttle effort, 0 to 100 % | DAC code | off: 0; above off, from the start (475 forward, 525 back, where the wheels turn) to the cap (700 of 1023) in a straight line; rising at most 600 a second |
//! | reverse | expander pin P00 | high forward, low reverse |
//!
//! The numbers come from the 2025-26 firmware. Where they are unconfirmed, or
//! disagree with each other or with `docs/firmware.md`, the C++ value is kept and
//! marked TODO with the design doc's question number.

use ibus::RcMap;
use pca9555::Pin;
use spine_core::Effort;

/// Everything about today's car that the board-independent code needs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    /// The I2C devices' addresses.
    pub addresses: Addresses,
    /// The steering Jrk's targets.
    pub steering: Steering,
    /// The brake Jrk's targets.
    pub brake: Brake,
    /// The throttle DAC's codes.
    pub throttle: Throttle,
    /// The direction pin.
    pub direction: Direction,
    /// The wheel encoder.
    pub wheel: Wheel,
    /// Which RC channel does what.
    pub rc: RcMap,
    /// No good iBUS frame for this long, and the RC counts as lost. Frames come
    /// every 7 ms. TODO(Q7): the C++ had no timeout at all.
    pub rc_timeout_ms: u32,
    /// The hardware e-stop trips at once, and must read closed this long to
    /// release. TODO(Q6): the C++ had no e-stop input.
    pub estop_release_ms: u32,
}

/// The I2C addresses (`hardware_configs.h`: STEER_ID, BRAKE_ID, DAC_ADDR; the
/// expander at the PCA95x5 library's default).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Addresses {
    /// The steering Jrk.
    pub steering: u8,
    /// The brake Jrk.
    pub brake: u8,
    /// The throttle DAC.
    pub dac: u8,
    /// The I/O expander.
    pub expander: u8,
}

/// Steering: radians to steering Jrk targets, and back.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Steering {
    /// The target with the wheels straight.
    pub centre: u16,
    /// Target counts per radian. Positive: steering left raises the target.
    pub counts_per_rad: f32,
    /// The targets at full lock: never sent beyond these.
    pub min: u16,
    /// The target at full lock the other way.
    pub max: u16,
}

/// The brake: 0 (released) to 1 (full) into brake Jrk targets.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Brake {
    /// The target with the brake let go.
    pub released: u16,
    /// The target with the brake full on.
    pub full: u16,
}

/// The throttle: an [`Effort`] into DAC codes, each way.
///
/// Off is code 0. Above off, the effort runs in a straight line from the way's start (the
/// least code that turns the wheels) to its cap:
/// `code = start + effort x (cap - start)`. These are the only copies of the motor
/// controller's numbers: everything above the board speaks [`Effort`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Throttle {
    /// Forward.
    pub forward: CodeSpan,
    /// In reverse (the direction output set), where the car may need more to start.
    pub reverse: CodeSpan,
    /// The fastest the code may rise, in codes a second. It may fall at once.
    pub rise_per_s: u16,
}

/// One direction's DAC codes, from where the wheels start to the cap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CodeSpan {
    /// The least code that turns the wheels: the code for the least effort above off.
    pub start: u16,
    /// The code for full effort. The DAC never gets more.
    pub cap: u16,
}

/// The direction output on the I/O expander.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Direction {
    /// The pin wired to the motor controller's direction input.
    pub pin: Pin,
    /// True if the pin is high for forward.
    pub forward_high: bool,
    /// The levels for the other 15 pins. They are all outputs, as in the C++.
    pub other_pins: u16,
}

/// The wheel encoder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheel {
    /// How far the car rolls a count (m).
    pub metres_per_count: f32,
    /// With no count for this long, the car counts as stopped.
    pub timeout_ms: u32,
}

impl Calibration {
    /// Today's car, from the 2025-26 firmware.
    pub const TODAY: Calibration = Calibration {
        addresses: Addresses {
            steering: 0x05,
            brake: 0x04,
            dac: 0x0C,
            expander: 0x20,
        },
        // TODO(Q2): steering calibration unconfirmed. The C++ disagrees with itself:
        // it steers between 400 and 3500 around 1950 (setSteer() clamps to JRK_MIN
        // and JRK_MAX), but hardware_configs.h also says centre 500, range 0 to 1550,
        // and rc_handler.cpp says "JRK 0-1550". docs/firmware.md: "about 0-3500".
        // Is the sensor wired to the Jrk, and is its feedback scaled to the target?
        // Measure them: docs/actuator-tests.md, "Find the steering actuator's ends and
        // centre" (the hardware panel's limp and jog, or Pololu's utility), then
        // `steering_limits` gives this block.
        steering: Steering {
            centre: 1950,
            // TODO(Q1): 1550 counts to full lock, taken as 0.5 rad (vehicle.yaml
            // max_steering_angle, itself a guess). TODO(Q2): the sign: the C++ sends
            // its +1 to 3500, and whether +1 is left is unconfirmed.
            counts_per_rad: 3100.0,
            min: 400,
            max: 3500,
        },
        // TODO(Q3): brake travel unconfirmed. The C++ releases at 400 and brakes
        // fully at 3500 (JRK_MIN, JRK_MAX); its ROS path used |accel| * 3500.
        brake: Brake {
            released: 400,
            full: 3500,
        },
        // TODO(Q4): the throttle cap (DAC_MAX_CAP, "~68% of 1023") and the ramp.
        // The C++ stepped up 6 codes a loop (ACCEL_STEP); its loop rate is unknown,
        // so 600 a second assumes about 100 loops a second.
        // The starts: Arsh, 27 Nov, on stands with the C++, the stick pushed slowly from
        // the middle: the wheels started at 470 to 480 forward, and stop at about the
        // same; 521 to 552 in reverse. (265, from 26 Nov, was read with the wheels
        // already turning: the Rust's 410 from it gave no torque, #51.) The reverse
        // cap is the C++'s one cap.
        throttle: Throttle {
            forward: CodeSpan {
                start: 475,
                cap: 700,
            },
            reverse: CodeSpan {
                start: 525,
                cap: 700,
            },
            rise_per_s: 600,
        },
        // TODO(Q4): high forward, low reverse (rc_handler.cpp, ros2_handler.cpp).
        // TODO(Q13): what the other 15 expander pins drive is unknown; the C++
        // makes them all outputs, high.
        direction: Direction {
            pin: Pin::P00,
            forward_high: true,
            other_pins: 0xFFFF,
        },
        // TODO(Q5): which wheel, and how many counts a turn. 8 spokes and a 0.30 m
        // wheel (vehicle.yaml, both TODO): pi * 0.30 / 8 = 0.1178 m a count.
        wheel: Wheel {
            metres_per_count: 0.1178,
            timeout_ms: 1000,
        },
        rc: RcMap::TODAY,
        rc_timeout_ms: 100,
        estop_release_ms: 50,
    };
}

impl Default for Calibration {
    fn default() -> Self {
        Self::TODAY
    }
}

impl Steering {
    /// The Jrk target for an angle (rad, positive left), inside the limits.
    /// Not a number gives the centre.
    #[must_use]
    pub fn target(&self, angle: f32) -> u16 {
        let target = if angle.is_finite() {
            f32::from(self.centre) + angle * self.counts_per_rad
        } else {
            f32::from(self.centre)
        };
        round_within(target, self.min, self.max)
    }

    /// The angle (rad) for a reading in target units, such as the Jrk's scaled
    /// feedback.
    #[must_use]
    pub fn angle(&self, target: u16) -> f32 {
        (f32::from(target) - f32::from(self.centre)) / self.counts_per_rad
    }
}

impl Brake {
    /// The Jrk target for 0 (released) to 1 (full). Not a number gives full.
    #[must_use]
    pub fn target(&self, brake: f32) -> u16 {
        let b = if brake.is_nan() {
            1.0
        } else {
            brake.clamp(0.0, 1.0)
        };
        let (released, full) = (f32::from(self.released), f32::from(self.full));
        let (lo, hi) = (self.released.min(self.full), self.released.max(self.full));
        round_within(released + b * (full - released), lo, hi)
    }
}

impl Brake {
    /// The fraction (0 to 1) for a target: the inverse of [`Brake::target`].
    #[must_use]
    pub fn fraction(&self, target: u16) -> f32 {
        let span = f32::from(self.full) - f32::from(self.released);
        if span == 0.0 {
            return 1.0;
        }
        ((f32::from(target) - f32::from(self.released)) / span).clamp(0.0, 1.0)
    }
}

impl CodeSpan {
    /// The DAC code for an effort: 0 for off, otherwise from `start` to `cap`.
    #[must_use]
    pub fn code(&self, effort: Effort) -> u16 {
        if effort.is_off() {
            return 0;
        }
        let (start, cap) = (f32::from(self.start), f32::from(self.cap));
        let (lo, hi) = (self.start.min(self.cap), self.start.max(self.cap));
        round_within(start + effort.get() * (cap - start), lo, hi)
    }

    /// The effort for a DAC code: the inverse of [`CodeSpan::code`]. A code under the
    /// start doesn't turn the wheels: off. The start itself is [`Effort::LEAST`].
    #[must_use]
    pub fn effort(&self, code: u16) -> Effort {
        if code < self.start || code == 0 {
            return Effort::OFF;
        }
        if self.cap <= self.start {
            return Effort::FULL;
        }
        let share = f32::from(code - self.start) / f32::from(self.cap - self.start);
        if share > 0.0 {
            Effort::new(share)
        } else {
            Effort::LEAST
        }
    }
}

impl Throttle {
    /// The span for a direction.
    #[must_use]
    pub fn span(&self, reverse: bool) -> CodeSpan {
        if reverse {
            self.reverse
        } else {
            self.forward
        }
    }

    /// The DAC code for an effort, forward or in reverse.
    #[must_use]
    pub fn code(&self, effort: Effort, reverse: bool) -> u16 {
        self.span(reverse).code(effort)
    }

    /// The effort for a DAC code, forward or in reverse: the inverse of
    /// [`Throttle::code`]; under the way's start, off.
    #[must_use]
    pub fn effort(&self, code: u16, reverse: bool) -> Effort {
        self.span(reverse).effort(code)
    }

    /// The most the DAC ever gets: the larger of the two caps.
    #[must_use]
    pub fn full_code(&self) -> u16 {
        self.forward.cap.max(self.reverse.cap)
    }

    /// A code as a share (0 to 1) of [`Throttle::full_code`]: the raw value, for what
    /// still reads it that way (the uplink's `throttle_out`, Ravensim's actuator model).
    #[must_use]
    pub fn fraction(&self, code: u16) -> f32 {
        let full = self.full_code();
        if full == 0 {
            return 0.0;
        }
        (f32::from(code) / f32::from(full)).clamp(0.0, 1.0)
    }

    /// How far the code may rise in `dt_ms`.
    #[must_use]
    pub fn max_rise(&self, dt_ms: u32) -> u16 {
        let rise = u32::from(self.rise_per_s) * dt_ms / 1000;
        rise.min(u32::from(u16::MAX)) as u16
    }
}

impl Direction {
    /// All sixteen expander levels, for forward or reverse.
    #[must_use]
    pub fn levels(&self, reverse: bool) -> u16 {
        if self.forward_high != reverse {
            self.other_pins | self.pin.mask()
        } else {
            self.other_pins & !self.pin.mask()
        }
    }
}

/// Round to the nearest whole number, kept between `lo` and `hi`.
fn round_within(x: f32, lo: u16, hi: u16) -> u16 {
    let x = x.clamp(f32::from(lo), f32::from(hi));
    (x + 0.5) as u16 // x >= 0 here, and `as` saturates
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAL: Calibration = Calibration::TODAY;

    #[test]
    fn steering_targets() {
        let s = CAL.steering;
        assert_eq!(s.target(0.0), 1950);
        assert_eq!(s.target(0.5), 3500); // full left
        assert_eq!(s.target(-0.5), 400); // full right
        assert_eq!(s.target(0.1), 2260);
        assert_eq!(s.target(2.0), 3500); // never past full lock
        assert_eq!(s.target(-2.0), 400);
        assert_eq!(s.target(f32::NAN), 1950);
        assert_eq!(s.target(f32::INFINITY), 1950);
    }

    #[test]
    fn steering_angle_reverses_target() {
        let s = CAL.steering;
        assert_eq!(s.angle(1950), 0.0);
        assert!((s.angle(3500) - 0.5).abs() < 1e-6);
        assert!((s.angle(400) + 0.5).abs() < 1e-6);
        for angle in [-0.4, -0.1, 0.0, 0.25] {
            assert!((s.angle(s.target(angle)) - angle).abs() < 1.0 / 3100.0);
        }
    }

    #[test]
    fn brake_targets() {
        let b = CAL.brake;
        assert_eq!(b.target(0.0), 400);
        assert_eq!(b.target(1.0), 3500);
        assert_eq!(b.target(0.5), 1950);
        assert_eq!(b.target(-1.0), 400);
        assert_eq!(b.target(3.0), 3500);
        assert_eq!(b.target(f32::NAN), 3500);
    }

    #[test]
    fn a_brake_that_pulls_the_other_way() {
        let b = Brake {
            released: 3500,
            full: 400,
        };
        assert_eq!(b.target(0.0), 3500);
        assert_eq!(b.target(1.0), 400);
        assert_eq!(b.target(0.5), 1950);
    }

    #[test]
    fn throttle_codes() {
        let t = CAL.throttle;
        let e = Effort::new;
        // Off is 0; any effort above off at least the start; full is the cap.
        for reverse in [false, true] {
            assert_eq!(t.code(Effort::OFF, reverse), 0);
            assert_eq!(t.code(Effort::FULL, reverse), 700);
        }
        assert_eq!(t.code(Effort::LEAST, false), 475);
        assert_eq!(t.code(Effort::LEAST, true), 525);
        assert_eq!(t.code(e(0.5), false), 588); // 475 + 112.5
        assert_eq!(t.code(e(0.5), true), 613); // 525 + 87.5
        assert_eq!(t.code(e(2.0), false), 700); // the cap
        assert_eq!(t.code(e(f32::NAN), false), 0);
        assert_eq!(t.full_code(), 700);
    }

    /// docs/firmware.md's table, "The throttle in percent".
    #[test]
    fn the_table_in_the_docs() {
        let t = CAL.throttle;
        let rows = [
            (Effort::OFF, 0, 0),
            (Effort::LEAST, 475, 525),
            (Effort::new(0.08), 493, 539),
            (Effort::new(0.15), 509, 551),
            (Effort::new(0.5 / 3.0), 513, 554),
            (Effort::new(1.0 / 3.0), 550, 583),
            (Effort::new(0.5), 588, 613),
            (Effort::FULL, 700, 700),
        ];
        for (effort, forward, reverse) in rows {
            assert_eq!(
                (t.code(effort, false), t.code(effort, true)),
                (forward, reverse),
                "{effort}"
            );
        }
    }

    #[test]
    fn a_reverse_cap_of_its_own() {
        let t = Throttle {
            reverse: CodeSpan {
                start: 525,
                cap: 650,
            },
            ..CAL.throttle
        };
        assert_eq!(t.code(Effort::FULL, true), 650);
        assert_eq!(t.code(Effort::FULL, false), 700);
        assert_eq!(t.full_code(), 700);
        assert_eq!(t.effort(650, true), Effort::FULL);
    }

    #[test]
    fn efforts_give_the_same_codes_back() {
        let (b, t) = (CAL.brake, CAL.throttle);
        for target in 400..=3500 {
            assert_eq!(b.target(b.fraction(target)), target);
        }
        for (reverse, start) in [(false, 475), (true, 525)] {
            for code in start..=700 {
                assert_eq!(t.code(t.effort(code, reverse), reverse), code);
            }
            // Under the start the wheels don't turn: off.
            for code in 0..start {
                assert_eq!(t.effort(code, reverse), Effort::OFF);
            }
            assert_eq!(t.effort(1023, reverse), Effort::FULL);
        }
        let s = CAL.steering;
        for target in 400..=3500 {
            assert_eq!(s.target(s.angle(target)), target);
        }
        assert_eq!((b.fraction(0), b.fraction(9999)), (0.0, 1.0));
        assert_eq!(t.fraction(350), 0.5);
        assert_eq!(t.fraction(1023), 1.0);
    }

    /// The open loop before 29 Nov, as it was: a fraction of the 700 cap, from the start
    /// (475 or 525 of 700) to full at 3 m/s, into a code.
    fn code_before(speed: f32, reverse: bool) -> u16 {
        let start: f32 = if reverse { 525.0 } else { 475.0 } / 700.0;
        let fraction = (start + (1.0 - start) * speed / 3.0).clamp(0.0, 1.0);
        round_within(fraction * 700.0, 0, 700)
    }

    #[test]
    fn the_same_codes_as_before_efforts_for_every_speed_asked_each_way() {
        let t = CAL.throttle;
        // Every speed from just past a stop to past full, both ways: the same code.
        for step in 1..=400 {
            let speed = step as f32 * 0.01;
            for reverse in [false, true] {
                let effort = spine_core::speed_loop::open_loop_effort(speed, 3.0);
                let (now, before) = (t.code(effort, reverse), code_before(speed, reverse));
                // Equal; or, where the exact code is a half (476.5 at 0.02 m/s), rounded
                // the other way by the float's last bit.
                let start = if reverse { 525.0 } else { 475.0 };
                let exact = (start + (700.0 - start) * f64::from(speed) / 3.0).min(700.0);
                let tie = (exact.fract() - 0.5).abs() < 1e-3;
                assert!(
                    now == before || (tie && now.abs_diff(before) == 1),
                    "{speed} m/s, reverse {reverse}: {now} against {before}"
                );
            }
        }
        // The caps the spine puts on an open-loop command: 1.0 m/s forward, 0.5 back.
        let config = spine_core::SpineConfig {
            speed_feedback: spine_core::SpeedFeedback::None {
                full_throttle_speed: 3.0,
            },
            ..spine_core::SpineConfig::default()
        };
        let cap = |reverse| {
            config
                .open_loop_throttle_cap(reverse)
                .map(|e| t.code(e, reverse))
        };
        assert_eq!(cap(false), Some(550));
        assert_eq!(cap(true), Some(554));
        // The test mode's cap: 15 %, so 509 forward, over the start.
        assert_eq!(t.code(spine_core::TEST_MAX_THROTTLE, false), 509);
    }

    #[test]
    fn throttle_rise() {
        let t = CAL.throttle;
        assert_eq!(t.max_rise(10), 6); // the C++'s ACCEL_STEP, at 100 loops a second
        assert_eq!(t.max_rise(0), 0);
        assert_eq!(t.max_rise(1000), 600);
    }

    #[test]
    fn direction_levels() {
        let d = CAL.direction;
        assert_eq!(d.levels(false), 0xFFFF); // forward: P00 high
        assert_eq!(d.levels(true), 0xFFFE); // reverse: P00 low
        let low_forward = Direction {
            forward_high: false,
            ..d
        };
        assert_eq!(low_forward.levels(false), 0xFFFE);
    }
}
