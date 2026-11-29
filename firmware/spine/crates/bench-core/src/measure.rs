//! The page's Measure tab: the hardware panel's MEASURE page (`aav_hud`'s panel-core
//! `measure`), ported to the board, in ms.
//!
//! ```text
//! RESET -> the wheels turn (pushed, or driven) past a tape -> type the tape's metres -> the check
//!          (the odometer counts |speed| x time from the spine's wheel speed)
//! ```
//!
//! On the board, the check is against the wheel counter's `metres_per_count` (the number
//! the firmware uses), not vehicle.yaml's diameter: it says the count that would have read
//! the tape exactly. The page never writes it: a person copies it, as on the panel.

/// A gap in the speed longer than this (ms) isn't counted: the distance would be a guess.
pub const MAX_GAP_MS: u32 = 500;
/// The check's limit (know-the-car: 1 %, 10 cm in 10 m).
pub const WITHIN: f32 = 0.01;
/// The shortest tape run worth a check (m).
pub const SHORTEST_RUN: f32 = 2.0;

/// Distance and speed since RESET, from the measured speed.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Odometer {
    /// Metres the wheels turned, either way (|speed| x time).
    pub distance: f32,
    /// The fastest speed seen, m/s, either way.
    pub top: f32,
    /// ms with a known speed.
    pub timed_ms: u32,
    /// Gaps over [`MAX_GAP_MS`], or a speed unknown, after the first: not counted.
    pub gaps: u32,
    last: Option<(u32, f32)>,
}

impl Odometer {
    /// From zero again.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// One more look at the speed (NaN: unknown), at `now_ms`; the trapezoid rule.
    pub fn update(&mut self, speed: f32, now_ms: u32) {
        if !speed.is_finite() {
            if self.last.take().is_some() {
                self.gaps += 1;
            }
            return;
        }
        if let Some((then, before)) = self.last {
            let dt = now_ms.wrapping_sub(then);
            if dt <= MAX_GAP_MS {
                self.distance += 0.5 * (speed.abs() + before.abs()) * dt as f32 / 1000.0;
                self.timed_ms += dt;
            } else {
                self.gaps += 1;
            }
        }
        self.top = self.top.max(speed.abs());
        self.last = Some((now_ms, speed));
    }

    /// The mean speed over the counted time, m/s, once there is some.
    #[must_use]
    pub fn mean(&self) -> Option<f32> {
        (self.timed_ms > 0).then(|| self.distance / (self.timed_ms as f32 / 1000.0))
    }
}

/// Why the check can't say yet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotYet {
    /// No tape typed in.
    NoTape,
    /// The tape run is under [`SHORTEST_RUN`].
    TooShort,
    /// The speed had gaps: RESET and run it again.
    Gaps,
    /// The wheels read under half the tape: run it first.
    NotRun,
}

/// What a tape run says about the wheel counter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WheelCheck {
    /// Not yet, and why.
    NotYet(NotYet),
    /// The wheels' distance against the tape's.
    Done {
        /// wheels / tape - 1: + means the wheels read long.
        error: f32,
        /// The metres a count that would have read the tape exactly.
        suggested: f32,
        /// Within [`WITHIN`].
        pass: bool,
    },
}

/// The check: the odometer against the tape (m), with the counter's `metres_per_count`.
#[must_use]
pub fn wheel_check(odometer: &Odometer, tape: Option<f32>, metres_per_count: f32) -> WheelCheck {
    let Some(tape) = tape.filter(|t| *t > 0.0) else {
        return WheelCheck::NotYet(NotYet::NoTape);
    };
    if tape < SHORTEST_RUN {
        return WheelCheck::NotYet(NotYet::TooShort);
    }
    if odometer.gaps > 0 {
        return WheelCheck::NotYet(NotYet::Gaps);
    }
    if odometer.distance < 0.5 * tape {
        return WheelCheck::NotYet(NotYet::NotRun);
    }
    let error = odometer.distance / tape - 1.0;
    WheelCheck::Done {
        error,
        suggested: metres_per_count / (1.0 + error),
        pass: error.abs() <= WITHIN,
    }
}

/// The tab's state: the odometer and the tape typed in.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Measure {
    /// Since RESET.
    pub odometer: Odometer,
    /// The tape's metres, once typed.
    pub tape: Option<f32>,
}

impl Measure {
    /// RESET: the odometer from zero (the tape stays).
    pub fn reset(&mut self) {
        self.odometer.reset();
    }

    /// The check, with the counter's `metres_per_count`.
    #[must_use]
    pub fn check(&self, metres_per_count: f32) -> WheelCheck {
        wheel_check(&self.odometer, self.tape, metres_per_count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(o: &mut Odometer, from: u32, speed: f32, ms: u32) -> u32 {
        let mut t = from;
        while t <= from + ms {
            o.update(speed, t);
            t += 10;
        }
        t
    }

    #[test]
    fn it_counts_speed_times_time() {
        let mut o = Odometer::default();
        run(&mut o, 0, 1.0, 10_000);
        assert!((o.distance - 10.0).abs() < 1e-3, "{}", o.distance);
        assert!((o.mean().unwrap_or(0.0) - 1.0).abs() < 1e-3);
        assert_eq!(o.gaps, 0);
        o.reset();
        assert_eq!(o.distance, 0.0);
    }

    #[test]
    fn gaps_and_unknown_speeds_are_not_counted_but_told() {
        let mut o = Odometer::default();
        let t = run(&mut o, 0, 1.0, 1000);
        o.update(1.0, t + 2000);
        o.update(f32::NAN, t + 2010);
        assert_eq!(o.gaps, 2);
        assert!((o.distance - 1.0).abs() < 1e-3);
        assert_eq!(
            wheel_check(&o, Some(5.0), 0.01),
            WheelCheck::NotYet(NotYet::Gaps)
        );
    }

    #[test]
    fn the_check_suggests_the_count_that_reads_the_tape() {
        let mut o = Odometer::default();
        run(&mut o, 0, 1.0, 10_200); // 10.2 m on a 10 m tape: 2 % long
        let WheelCheck::Done {
            error,
            suggested,
            pass,
        } = wheel_check(&o, Some(10.0), 0.05)
        else {
            panic!("done");
        };
        assert!((error - 0.02).abs() < 1e-3);
        assert!((suggested - 0.05 / 1.02).abs() < 1e-5);
        assert!(!pass);
        assert_eq!(
            wheel_check(&o, Some(1.0), 0.05),
            WheelCheck::NotYet(NotYet::TooShort)
        );
        assert_eq!(
            wheel_check(&o, None, 0.05),
            WheelCheck::NotYet(NotYet::NoTape)
        );
        assert_eq!(
            wheel_check(&o, Some(30.0), 0.05),
            WheelCheck::NotYet(NotYet::NotRun)
        );
    }
}
