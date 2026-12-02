//! The throttle as an [`Effort`]: how hard to push, of the range that moves the car.
//!
//! Ben, 29 Nov: "the controllers should say 0 to 100 percent ... not these weird numbers".
//! Everything above the board speaks [`Effort`]; only the board's calibration knows the
//! motor controller's numbers and turns an effort into its raw value
//! (`spine-board`'s `calibration::Throttle`).
//!
//! | Effort | Raw value (the board's calibration) |
//! |---|---|
//! | 0 % | 0: off |
//! | just over 0 % | the start: the least that turns the wheels |
//! | 100 % | the cap |
//! | in between | a straight line from the start to the cap |

use core::fmt;

/// How hard the throttle pushes: 0 (off) to 1 (the cap), shown as 0 to 100 %.
///
/// Above 0 it is a share of the range that moves the car, from the start (the least that
/// turns the wheels) to the cap. So 1 % already turns the wheels, and 50 % is half way
/// from the start to the cap. Never below 0, above 1, or not a number.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Default)]
pub struct Effort(f32);

impl Effort {
    /// No throttle: the raw value is 0.
    pub const OFF: Effort = Effort(0.0);
    /// The cap.
    pub const FULL: Effort = Effort(1.0);
    /// The least effort above off: the start itself, where the wheels begin to turn.
    pub const LEAST: Effort = Effort(f32::MIN_POSITIVE);

    /// An effort from 0..1. Kept inside 0..1; not a number is [`Effort::OFF`].
    #[must_use]
    pub const fn new(fraction: f32) -> Effort {
        if fraction >= 1.0 {
            Effort::FULL
        } else if fraction > 0.0 {
            Effort(fraction)
        } else {
            Effort::OFF
        }
    }

    /// An effort from 0..100 %, kept inside it as [`Effort::new`].
    #[must_use]
    pub fn from_percent(percent: f32) -> Effort {
        Effort::new(percent / 100.0)
    }

    /// The effort, 0..1.
    #[must_use]
    pub const fn get(self) -> f32 {
        self.0
    }

    /// The effort, 0..100 %.
    #[must_use]
    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }

    /// No throttle at all.
    #[must_use]
    pub fn is_off(self) -> bool {
        self.0 == 0.0
    }

    /// The smaller of two efforts.
    #[must_use]
    pub fn min(self, other: Effort) -> Effort {
        if other.0 < self.0 {
            other
        } else {
            self
        }
    }
}

/// Compares with a plain 0..1 number, for tests and limits: `out.throttle == 0.0`.
impl PartialEq<f32> for Effort {
    fn eq(&self, other: &f32) -> bool {
        self.0 == *other
    }
}

/// Compares with a plain 0..1 number: `out.throttle > 0.0`.
impl PartialOrd<f32> for Effort {
    fn partial_cmp(&self, other: &f32) -> Option<core::cmp::Ordering> {
        self.0.partial_cmp(other)
    }
}

/// As a person reads it: `"12 %"`. Any effort above off is at least `"1 %"`: the start
/// itself already turns the wheels.
impl fmt::Display for Effort {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let shown = if self.is_off() {
            0.0
        } else {
            self.percent().max(1.0)
        };
        write!(f, "{shown:.0} %")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_stays_inside_0_to_1() {
        assert_eq!(Effort::new(0.25).get(), 0.25);
        assert_eq!(Effort::new(3.0), Effort::FULL);
        assert_eq!(Effort::new(-0.5), Effort::OFF);
        assert_eq!(Effort::new(f32::NAN), Effort::OFF);
        assert_eq!(Effort::new(f32::INFINITY), Effort::FULL);
        assert!(Effort::new(-0.0).is_off());
    }

    #[test]
    fn percent_both_ways() {
        assert_eq!(Effort::from_percent(15.0).get(), 0.15);
        assert_eq!(Effort::new(0.5).percent(), 50.0);
        assert_eq!(Effort::from_percent(250.0), Effort::FULL);
    }

    #[test]
    fn min_and_compare() {
        let (a, b) = (Effort::new(0.2), Effort::new(0.6));
        assert_eq!(a.min(b), a);
        assert_eq!(b.min(a), a);
        assert!(a < b && a > 0.0 && a == 0.2);
    }

    #[test]
    fn shown_in_percent() {
        use core::fmt::Write;
        struct Buf([u8; 16], usize);
        impl Write for Buf {
            fn write_str(&mut self, s: &str) -> fmt::Result {
                let end = self.1 + s.len();
                self.0
                    .get_mut(self.1..end)
                    .ok_or(fmt::Error)?
                    .copy_from_slice(s.as_bytes());
                self.1 = end;
                Ok(())
            }
        }
        for (effort, want) in [
            (Effort::new(0.125), &b"12 %"[..]),
            (Effort::OFF, b"0 %"),
            (Effort::LEAST, b"1 %"),
            (Effort::FULL, b"100 %"),
        ] {
            let mut b = Buf([0; 16], 0);
            write!(b, "{}", effort).expect("fits");
            assert_eq!(&b.0[..b.1], want);
        }
    }
}
