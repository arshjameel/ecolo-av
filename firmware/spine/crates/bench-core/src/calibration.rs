//! The page's steering calibration tab: the hardware panel's calibration page
//! (`aav_hud`'s panel-core `calibration`, `steering_limits` and `sweep`), ported to the
//! board, in ms and counts, with no allocation.
//!
//! ```text
//! presses: LIMP, HOLD, STEP, MARK, CHECK, END ──► CalPage ──► legacy-link CalRequest (Limp, Jog, Off)
//!                                    the three marks ──► limits() ──► the lines a person copies
//!                                    CHECK ──► Sweep: lock to lock and back, stops on resistance
//! ```
//!
//! | Mode | What goes to the link |
//! |---|---|
//! | [`Mode::Off`] | nothing |
//! | [`Mode::Limp`] | `CalRequest::Limp`: the motor off, the wheels turned by hand |
//! | [`Mode::Jog`] | `CalRequest::Jog` to a target: HOLD (where the wheels are), STEP (± `jog_step`) |
//! | [`Mode::Sweep`] | `CalRequest::Jog`, the lock-to-lock check's target ([`Sweep`]) |
//! | [`Mode::Ending`] | `CalRequest::Off` for [`ENDING_MS`], then nothing: `SteerCal` moves back slowly |
//!
//! **Nothing here decides what is safe**: legacy-link's `SteerCal` takes or refuses each
//! request (standing still, braked, no e-stop, no RC or test driving, a position) and
//! clamps a jog to its software limits. The page adds the panel's own rules: nothing is
//! asked with an e-stop, the car moving, the speed unknown or no position, and a mode
//! asked for ends when that happens.

use legacy_link::CalState;

/// END sends `Off` this long, so `SteerCal` brings the wheels back.
pub const ENDING_MS: u32 = 500;
/// Below this speed (m/s) the car stands still: the bridge's own rule.
pub const STANDSTILL: f32 = 0.05;
/// The highest count.
pub const COUNTS_MAX: u16 = 4095;
/// Counts: ends closer than this, and the feedback doesn't change.
pub const MIN_SPAN: u16 = 100;
/// Off the smaller side's travel, in hundredths (5 %).
pub const MARGIN_PERCENT: u32 = 5;
/// Of the span, in hundredths: a centre further than this from the middle is flagged.
pub const CENTRE_OFF_PERCENT: u32 = 10;
/// The smaller travel over the larger, in hundredths, below which it is flagged.
pub const LOPSIDED_PERCENT: u32 = 80;

/// Which mark.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mark {
    /// Full left.
    Left,
    /// Straight.
    Centre,
    /// Full right.
    Right,
}

/// The three marks, in counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Marks {
    /// Full left.
    pub left: u16,
    /// Straight.
    pub centre: u16,
    /// Full right.
    pub right: u16,
}

/// Why the marks can't give limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeasurementError {
    /// A mark above [`COUNTS_MAX`].
    OutOfRange(Mark, u16),
    /// The ends are this close (under [`MIN_SPAN`]): the feedback doesn't change.
    NoSpan(u16),
    /// The centre isn't between the ends.
    CentreNotBetween,
}

/// What looks wrong with the marks, though they still give limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Warnings {
    /// The centre is this far (counts) from the middle of the travel.
    pub centre_off: Option<u16>,
    /// One side travels much less than the other.
    pub lopsided: bool,
    /// An end reads 0 or 4095: the feedback may be clipped.
    pub clipped: Option<Mark>,
}

/// What the marks give: `aav_legacy`'s `steering_limits.py`, without the wheel angles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Counts with the wheels straight.
    pub centre: u16,
    /// Counts: the low limit.
    pub lo: u16,
    /// Counts: the high limit.
    pub hi: u16,
    /// Counts each side of the centre.
    pub half: u16,
    /// +1: steering left raises the count.
    pub sign: i8,
    /// What looks wrong.
    pub warnings: Warnings,
}

impl Limits {
    /// The limit on the left lock's side.
    #[must_use]
    pub fn left_limit(&self) -> u16 {
        if self.sign > 0 {
            self.hi
        } else {
            self.lo
        }
    }

    /// The limit on the right lock's side.
    #[must_use]
    pub fn right_limit(&self) -> u16 {
        if self.sign > 0 {
            self.lo
        } else {
            self.hi
        }
    }
}

/// The limits from the marks: equal each side of the centre, the smaller travel less
/// [`MARGIN_PERCENT`], as panel-core's `steering_limits::compute`.
///
/// # Errors
///
/// [`MeasurementError`]: a mark out of range, the ends too close, the centre not between.
pub fn limits(m: Marks) -> Result<Limits, MeasurementError> {
    for (mark, value) in [
        (Mark::Left, m.left),
        (Mark::Centre, m.centre),
        (Mark::Right, m.right),
    ] {
        if value > COUNTS_MAX {
            return Err(MeasurementError::OutOfRange(mark, value));
        }
    }
    let span = m.left.abs_diff(m.right);
    if span < MIN_SPAN {
        return Err(MeasurementError::NoSpan(span));
    }
    let (left, centre, right) = (i32::from(m.left), i32::from(m.centre), i32::from(m.right));
    if (left - centre) * (right - centre) >= 0 {
        return Err(MeasurementError::CentreNotBetween);
    }
    let travel_left = m.left.abs_diff(m.centre);
    let travel_right = m.right.abs_diff(m.centre);
    let smaller = u32::from(travel_left.min(travel_right));
    let larger = u32::from(travel_left.max(travel_right));
    // floor(smaller x 0.95), in whole numbers: under 4096, so it fits.
    let half = u16::try_from(smaller * (100 - MARGIN_PERCENT) / 100).unwrap_or(0);
    let sign = if m.left > m.centre { 1 } else { -1 };
    // Twice the centre against the ends' sum: the distance from the middle, doubled.
    let off2 = (2 * centre - (left + right)).unsigned_abs();
    let warnings = Warnings {
        centre_off: (off2 * 100 > 2 * CENTRE_OFF_PERCENT * u32::from(span))
            .then(|| u16::try_from(off2 / 2).unwrap_or(u16::MAX)),
        lopsided: smaller * 100 < LOPSIDED_PERCENT * larger,
        clipped: [(Mark::Left, m.left), (Mark::Right, m.right)]
            .into_iter()
            .find(|&(_, v)| v == 0 || v == COUNTS_MAX)
            .map(|(mark, _)| mark),
    };
    Ok(Limits {
        centre: m.centre,
        lo: m.centre - half,
        hi: m.centre + half,
        half,
        sign,
        warnings,
    })
}

/// The lock-to-lock check's numbers (the panel's `hw_panel.yaml`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepSettings {
    /// Counts a second the target moves.
    pub rate: f32,
    /// Counts: further from the target than this is resistance.
    pub max_error: u16,
    /// Counts: less movement than this is no movement.
    pub min_move: u16,
    /// No movement this long (ms) while the target moves stops it.
    pub stall_ms: u32,
    /// Counts: close enough to a leg's end.
    pub arrive_within: u16,
    /// The longest wait at a leg's end, ms.
    pub settle_ms: u32,
    /// No position this long (ms) stops it.
    pub lost_ms: u32,
    /// The checks start this long into each leg, ms.
    pub grace_ms: u32,
}

impl Default for SweepSettings {
    fn default() -> Self {
        Self {
            rate: 100.0,
            max_error: 150,
            min_move: 5,
            stall_ms: 600,
            arrive_within: 20,
            settle_ms: 2000,
            lost_ms: 300,
            grace_ms: 500,
        }
    }
}

/// One leg of the check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Leg {
    /// From where the wheels are to the centre.
    ToCentre,
    /// To the left limit.
    ToLeft,
    /// Back from the left to the centre.
    BackFromLeft,
    /// To the right limit.
    ToRight,
    /// Back from the right to the centre.
    BackFromRight,
}

impl Leg {
    /// Every leg, in order.
    pub const ALL: [Leg; 5] = [
        Leg::ToCentre,
        Leg::ToLeft,
        Leg::BackFromLeft,
        Leg::ToRight,
        Leg::BackFromRight,
    ];

    fn index(self) -> usize {
        Leg::ALL.iter().position(|&l| l == self).unwrap_or(0)
    }

    fn next(self) -> Option<Leg> {
        Leg::ALL.get(self.index() + 1).copied()
    }

    /// Its name on the page.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Leg::ToCentre => "to the centre",
            Leg::ToLeft => "centre to the left limit",
            Leg::BackFromLeft => "left limit back to the centre",
            Leg::ToRight => "centre to the right limit",
            Leg::BackFromRight => "right limit back to the centre",
        }
    }
}

/// Why the check stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// The position fell this many counts behind the target.
    Resistance(u16),
    /// No movement for this many ms while the target moved.
    NoMovement(u32),
    /// The leg's end wasn't reached: this many counts short.
    NotArrived(u16),
    /// No position.
    LostPosition,
    /// `SteerCal` isn't jogging: its state.
    Firmware(CalState),
    /// A person or the page stopped it.
    Aborted,
}

/// How the check ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Every leg passed: the largest error on each (counts).
    Passed([u16; 5]),
    /// It stopped: on which leg, why, where the wheels were and the target then (counts).
    Stopped {
        /// The leg.
        leg: Leg,
        /// Why.
        why: Stop,
        /// Counts.
        position: u16,
        /// Counts.
        target: u16,
    },
}

/// Why the check can't start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CantCheck {
    /// Mark left, centre and right first.
    NoMarks,
    /// The marks give no limits.
    Marks(MeasurementError),
    /// No position from the steering.
    NoPosition,
    /// The wheels are outside the limits: step them inside first.
    Outside,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    Moving,
    Settling(u32),
}

/// The lock-to-lock check, one tick at a time (panel-core's `sweep`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sweep {
    settings: SweepSettings,
    limits: Limits,
    leg: Leg,
    from: f32,
    leg_ms: u32,
    phase: Phase,
    target: f32,
    moved: (u16, u32),
    seen: (u16, u32),
    max_error: [u16; 5],
    outcome: Option<Outcome>,
}

impl Sweep {
    /// Starts it with the wheels at `position`, at `now_ms`.
    ///
    /// # Errors
    ///
    /// [`CantCheck::NoPosition`], or [`CantCheck::Outside`] the limits.
    pub fn start(
        now_ms: u32,
        position: Option<u16>,
        limits: Limits,
        settings: SweepSettings,
    ) -> Result<Self, CantCheck> {
        let p = position.ok_or(CantCheck::NoPosition)?;
        if !(limits.lo..=limits.hi).contains(&p) {
            return Err(CantCheck::Outside);
        }
        Ok(Self {
            settings,
            limits,
            leg: Leg::ToCentre,
            from: f32::from(p),
            leg_ms: now_ms,
            phase: Phase::Moving,
            target: f32::from(p),
            moved: (p, now_ms),
            seen: (p, now_ms),
            max_error: [0; 5],
            outcome: None,
        })
    }

    /// The leg it is on.
    #[must_use]
    pub fn leg(&self) -> Leg {
        self.leg
    }

    /// How it ended, once it has.
    #[must_use]
    pub fn outcome(&self) -> Option<Outcome> {
        self.outcome
    }

    /// The target now (counts), always inside the limits.
    #[must_use]
    pub fn target(&self) -> u16 {
        let t = round(self.target);
        t.clamp(self.limits.lo, self.limits.hi)
    }

    fn leg_end(&self) -> u16 {
        match self.leg {
            Leg::ToCentre | Leg::BackFromLeft | Leg::BackFromRight => self.limits.centre,
            Leg::ToLeft => self.limits.left_limit(),
            Leg::ToRight => self.limits.right_limit(),
        }
    }

    /// Ends it now, holding where the wheels are.
    pub fn abort(&mut self) {
        self.stop(Stop::Aborted);
    }

    fn stop(&mut self, why: Stop) {
        if self.outcome.is_none() {
            self.outcome = Some(Outcome::Stopped {
                leg: self.leg,
                why,
                position: self.seen.0,
                target: self.target(),
            });
        }
    }

    /// One tick: the position (None: not seen) and `SteerCal`'s state. The jog target to
    /// ask for, or None once it has ended ([`Sweep::outcome`]).
    pub fn step(&mut self, now_ms: u32, position: Option<u16>, firmware: CalState) -> Option<u16> {
        if self.outcome.is_some() {
            return None;
        }
        let s = self.settings;
        let since = |t: u32| now_ms.wrapping_sub(t);
        let in_grace = since(self.leg_ms) < s.grace_ms;
        match position {
            Some(p) => {
                self.seen = (p, now_ms);
                if p.abs_diff(self.moved.0) >= s.min_move {
                    self.moved = (p, now_ms);
                }
            }
            None if since(self.seen.1) > s.lost_ms => {
                self.stop(Stop::LostPosition);
                return None;
            }
            None => {}
        }
        let p = self.seen.0;
        match firmware {
            CalState::Jog => {}
            CalState::Refused(_) => {
                self.stop(Stop::Firmware(firmware));
                return None;
            }
            _ if !in_grace => {
                self.stop(Stop::Firmware(firmware));
                return None;
            }
            _ => {}
        }
        let end = f32::from(self.leg_end());
        if self.phase == Phase::Moving {
            let travel = s.rate * since(self.leg_ms) as f32 / 1000.0;
            let towards = end - self.from;
            if travel >= towards.abs() {
                self.target = end;
                self.phase = Phase::Settling(now_ms);
            } else {
                self.target = self.from + travel * if towards < 0.0 { -1.0 } else { 1.0 };
            }
        }
        let error = round((f32::from(p) - self.target).abs());
        let worst = &mut self.max_error[self.leg.index()];
        *worst = (*worst).max(error);
        if !in_grace {
            if error > s.max_error {
                self.stop(Stop::Resistance(error));
                return None;
            }
            let still = since(self.moved.1);
            if self.phase == Phase::Moving && still >= s.stall_ms {
                self.stop(Stop::NoMovement(still));
                return None;
            }
        }
        if let Phase::Settling(at) = self.phase {
            let short = p.abs_diff(self.leg_end());
            if short <= s.arrive_within {
                match self.leg.next() {
                    Some(next) => {
                        self.leg = next;
                        self.from = self.target;
                        self.leg_ms = now_ms;
                        self.phase = Phase::Moving;
                        self.moved = (p, now_ms);
                    }
                    None => {
                        self.outcome = Some(Outcome::Passed(self.max_error));
                        return None;
                    }
                }
            } else if since(at) > s.settle_ms {
                self.stop(Stop::NotArrived(short));
                return None;
            }
        }
        Some(self.target())
    }
}

/// The nearest whole count of a non-negative number (`as` saturates).
fn round(x: f32) -> u16 {
    (x + 0.5) as u16
}

/// A press on the tab (the panel's keys: L, H, Left, Right, 1, 2, 3, K, O).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalPress {
    /// LIMP: the motor off, turn the wheels by hand.
    Limp,
    /// HOLD: stay where the wheels are now.
    Hold,
    /// One jog step left.
    StepLeft,
    /// One jog step right.
    StepRight,
    /// Mark where the wheels are now.
    Mark(Mark),
    /// Forget the marks.
    ClearMarks,
    /// Start the lock-to-lock check.
    Check,
    /// END: back to normal steering.
    End,
}

impl CalPress {
    /// Every press.
    pub const ALL: [CalPress; 10] = [
        CalPress::Limp,
        CalPress::Hold,
        CalPress::StepLeft,
        CalPress::StepRight,
        CalPress::Mark(Mark::Left),
        CalPress::Mark(Mark::Centre),
        CalPress::Mark(Mark::Right),
        CalPress::ClearMarks,
        CalPress::Check,
        CalPress::End,
    ];

    /// Its name, as the browser sends it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            CalPress::Limp => "limp",
            CalPress::Hold => "hold",
            CalPress::StepLeft => "step_left",
            CalPress::StepRight => "step_right",
            CalPress::Mark(Mark::Left) => "mark_left",
            CalPress::Mark(Mark::Centre) => "mark_centre",
            CalPress::Mark(Mark::Right) => "mark_right",
            CalPress::ClearMarks => "clear_marks",
            CalPress::Check => "check",
            CalPress::End => "end",
        }
    }

    /// The press with this name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.name() == name)
    }
}

/// The tab's numbers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalSettings {
    /// Counts a STEP (the panel's 25).
    pub jog_step: u16,
    /// Counts: no jog target below this (`SteerCal`'s software limits).
    pub jog_min: u16,
    /// Counts: nor above this.
    pub jog_max: u16,
    /// +1 if steering left raises the count, before the marks say: the board's calibration.
    pub left_sign: i8,
    /// The lock-to-lock check's numbers.
    pub sweep: SweepSettings,
}

impl Default for CalSettings {
    fn default() -> Self {
        Self {
            jog_step: 25,
            jog_min: 400,
            jog_max: 3500,
            left_sign: 1,
            sweep: SweepSettings::default(),
        }
    }
}

/// Why the tab may not ask for anything now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotReady {
    /// An e-stop.
    Estop,
    /// The car moves.
    Moving,
    /// No speed is known.
    SpeedUnknown,
    /// No position from the steering.
    NoPosition,
}

/// What the tab needs to know each tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalSituation {
    /// An e-stop is on.
    pub estop: bool,
    /// The measured speed, m/s (NaN: unknown).
    pub speed: f32,
    /// Where the wheels are, counts.
    pub position: Option<u16>,
    /// `SteerCal`'s state.
    pub firmware: CalState,
}

impl CalSituation {
    /// The first reason the tab may not ask now, if any.
    #[must_use]
    pub fn not_ready(&self) -> Option<NotReady> {
        if self.estop {
            Some(NotReady::Estop)
        } else if self.speed.is_nan() {
            Some(NotReady::SpeedUnknown)
        } else if self.speed.abs() >= STANDSTILL {
            Some(NotReady::Moving)
        } else if self.position.is_none() {
            Some(NotReady::NoPosition)
        } else {
            None
        }
    }
}

/// What the tab is doing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Mode {
    /// Asking nothing.
    Off,
    /// The motor off.
    Limp,
    /// Jogging to a target (counts).
    Jog(u16),
    /// The lock-to-lock check.
    Sweep(Sweep),
    /// Ended: `Off` until this time (ms).
    Ending(u32),
}

/// The last thing to tell the person.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Note {
    /// A press refused, and why.
    NotNow(NotReady),
    /// A mode stopped, and why.
    Stopped(NotReady),
    /// Limp: turn the wheels by hand.
    Limp,
    /// Holding at this many counts.
    Holding(u16),
    /// A jog target at the end of the jog range.
    RangeEnd(u16),
    /// A mark set, at this many counts.
    Marked(Mark, u16),
    /// No position to mark.
    NoPosition,
    /// The marks forgotten.
    Cleared,
    /// The check runs.
    Checking,
    /// The check can't start.
    CantCheck(CantCheck),
    /// The check ended: [`CalPage::checked`].
    Checked,
    /// Ended: the wheels go back slowly.
    Ended,
}

/// The tab.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalPage {
    settings: CalSettings,
    mode: Mode,
    left: Option<u16>,
    centre: Option<u16>,
    right: Option<u16>,
    note: Option<Note>,
    checked: Option<Outcome>,
}

impl Default for CalPage {
    fn default() -> Self {
        Self::new(CalSettings::default())
    }
}

impl CalPage {
    /// The tab, asking nothing, with no marks.
    #[must_use]
    pub fn new(settings: CalSettings) -> Self {
        Self {
            settings,
            mode: Mode::Off,
            left: None,
            centre: None,
            right: None,
            note: None,
            checked: None,
        }
    }

    /// Its numbers.
    #[must_use]
    pub fn settings(&self) -> &CalSettings {
        &self.settings
    }

    /// What it is doing.
    #[must_use]
    pub fn mode(&self) -> &Mode {
        &self.mode
    }

    /// The last thing to tell the person.
    #[must_use]
    pub fn note(&self) -> Option<Note> {
        self.note
    }

    /// The check's last result.
    #[must_use]
    pub fn checked(&self) -> Option<Outcome> {
        self.checked
    }

    /// Whether it asks the link for anything (limp, jog, the check, the ending's `Off`).
    #[must_use]
    pub fn is_active(&self) -> bool {
        self.mode != Mode::Off
    }

    /// Whether a mode runs (not the ending).
    #[must_use]
    pub fn is_asking(&self) -> bool {
        matches!(self.mode, Mode::Limp | Mode::Jog(_) | Mode::Sweep(_))
    }

    /// A mark, once set (counts).
    #[must_use]
    pub fn mark(&self, m: Mark) -> Option<u16> {
        match m {
            Mark::Left => self.left,
            Mark::Centre => self.centre,
            Mark::Right => self.right,
        }
    }

    /// The three marks, once all are set.
    #[must_use]
    pub fn marks(&self) -> Option<Marks> {
        Some(Marks {
            left: self.left?,
            centre: self.centre?,
            right: self.right?,
        })
    }

    /// +1 if steering left raises the count: from the marks once they say, else the board's.
    #[must_use]
    pub fn left_sign(&self) -> i8 {
        let known = |a: u16, b: u16| if a > b { 1 } else { -1 };
        match (self.left, self.centre, self.right) {
            (Some(l), Some(c), _) if l != c => known(l, c),
            (_, Some(c), Some(r)) if r != c => known(c, r),
            (Some(l), _, Some(r)) if l != r => known(l, r),
            _ => self.settings.left_sign,
        }
    }

    fn clamp(&self, target: i32) -> u16 {
        let (lo, hi) = (
            i32::from(self.settings.jog_min),
            i32::from(self.settings.jog_max),
        );
        u16::try_from(target.clamp(lo, hi)).unwrap_or(self.settings.jog_min)
    }

    /// A person's press at `now_ms`.
    pub fn press(&mut self, p: CalPress, now_ms: u32, s: &CalSituation) {
        let ready = s.not_ready();
        let blocked = |page: &mut Self| match ready {
            Some(why) => {
                page.note = Some(Note::NotNow(why));
                true
            }
            None => false,
        };
        match p {
            CalPress::Limp => {
                if !blocked(self) {
                    self.stop_check();
                    self.mode = Mode::Limp;
                    self.note = Some(Note::Limp);
                }
            }
            CalPress::Hold => {
                self.stop_check();
                if blocked(self) {
                    return;
                }
                if let Some(at) = s.position {
                    let target = self.clamp(i32::from(at));
                    self.mode = Mode::Jog(target);
                    self.note = Some(Note::Holding(target));
                }
            }
            CalPress::StepLeft | CalPress::StepRight => {
                if blocked(self) {
                    return;
                }
                let Some(at) = s.position else { return };
                let base = match self.mode {
                    Mode::Jog(target) => target,
                    _ => at,
                };
                let dir =
                    if p == CalPress::StepLeft { 1 } else { -1 } * i32::from(self.left_sign());
                let target = self.clamp(i32::from(base) + i32::from(self.settings.jog_step) * dir);
                self.stop_check();
                self.mode = Mode::Jog(target);
                self.note = (target == self.settings.jog_min || target == self.settings.jog_max)
                    .then_some(Note::RangeEnd(target));
            }
            CalPress::Mark(m) => match s.position {
                Some(at) => {
                    match m {
                        Mark::Left => self.left = Some(at),
                        Mark::Centre => self.centre = Some(at),
                        Mark::Right => self.right = Some(at),
                    }
                    self.checked = None;
                    self.note = Some(Note::Marked(m, at));
                }
                None => self.note = Some(Note::NoPosition),
            },
            CalPress::ClearMarks => {
                (self.left, self.centre, self.right) = (None, None, None);
                self.checked = None;
                self.note = Some(Note::Cleared);
            }
            CalPress::Check => {
                if blocked(self) {
                    return;
                }
                let started = self
                    .marks()
                    .ok_or(CantCheck::NoMarks)
                    .and_then(|m| limits(m).map_err(CantCheck::Marks))
                    .and_then(|l| Sweep::start(now_ms, s.position, l, self.settings.sweep));
                match started {
                    Ok(sweep) => {
                        self.mode = Mode::Sweep(sweep);
                        self.checked = None;
                        self.note = Some(Note::Checking);
                    }
                    Err(why) => self.note = Some(Note::CantCheck(why)),
                }
            }
            CalPress::End => self.end(now_ms),
        }
    }

    /// END: back to normal steering (also leaving the tab, or GO on the Drive tab).
    pub fn end(&mut self, now_ms: u32) {
        self.stop_check();
        if self.mode != Mode::Off && !matches!(self.mode, Mode::Ending(_)) {
            self.mode = Mode::Ending(now_ms.wrapping_add(ENDING_MS));
            self.note = Some(Note::Ended);
        }
    }

    /// The limits from the marks, once all three are set.
    #[must_use]
    pub fn limits(&self) -> Option<Result<Limits, MeasurementError>> {
        self.marks().map(limits)
    }

    fn stop_check(&mut self) {
        if let Mode::Sweep(sweep) = &mut self.mode {
            sweep.abort();
            self.finish_check();
        }
    }

    /// A check that ended: keep its result, hold where the wheels were.
    fn finish_check(&mut self) {
        let Mode::Sweep(sweep) = self.mode else {
            return;
        };
        let Some(outcome) = sweep.outcome() else {
            return;
        };
        let hold = match outcome {
            Outcome::Stopped { position, .. } => position,
            Outcome::Passed(_) => sweep.target(),
        };
        self.checked = Some(outcome);
        self.note = Some(Note::Checked);
        self.mode = Mode::Jog(self.clamp(i32::from(hold)));
    }

    /// One tick at `now_ms`: what to ask the link (None: nothing).
    pub fn tick(&mut self, now_ms: u32, s: &CalSituation) -> Option<legacy_link::CalRequest> {
        use legacy_link::CalRequest;
        if let Some(why) = s.not_ready().filter(|_| self.is_asking()) {
            self.stop_check();
            self.mode = Mode::Ending(now_ms.wrapping_add(ENDING_MS));
            self.note = Some(Note::Stopped(why));
        }
        if let Mode::Sweep(sweep) = &mut self.mode {
            if let Some(target) = sweep.step(now_ms, s.position, s.firmware) {
                return Some(CalRequest::Jog(target));
            }
            self.finish_check();
        }
        match self.mode {
            Mode::Off | Mode::Sweep(_) => None,
            Mode::Limp => Some(CalRequest::Limp),
            Mode::Jog(target) => Some(CalRequest::Jog(target)),
            Mode::Ending(until) if (until.wrapping_sub(now_ms) as i32) > 0 => Some(CalRequest::Off),
            Mode::Ending(_) => {
                self.mode = Mode::Off;
                None
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use legacy_link::CalRequest;

    const STILL: CalSituation = CalSituation {
        estop: false,
        speed: 0.0,
        position: Some(1950),
        firmware: CalState::Off,
    };

    #[test]
    fn limits_as_steering_limits_py() {
        // The vectors' first case (steering_limits_vectors.json): left raises.
        let l = limits(Marks {
            left: 3400,
            centre: 1985,
            right: 570,
        })
        .expect("limits");
        assert_eq!((l.half, l.lo, l.hi, l.sign), (1344, 641, 3329, 1));
        assert_eq!(l.left_limit(), 3329);
        assert_eq!(l.warnings, Warnings::default());
        let lopsided = limits(Marks {
            left: 3000,
            centre: 2000,
            right: 1500,
        })
        .expect("limits");
        assert!(lopsided.warnings.lopsided);
        assert_eq!(lopsided.half, 475);
        assert_eq!(
            limits(Marks {
                left: 2000,
                centre: 1990,
                right: 1950
            }),
            Err(MeasurementError::NoSpan(50))
        );
        assert_eq!(
            limits(Marks {
                left: 3000,
                centre: 3100,
                right: 1000
            }),
            Err(MeasurementError::CentreNotBetween)
        );
    }

    #[test]
    fn limp_hold_and_steps_ask_the_link() {
        let mut page = CalPage::default();
        page.press(CalPress::Limp, 0, &STILL);
        assert_eq!(page.tick(0, &STILL), Some(CalRequest::Limp));
        page.press(CalPress::Hold, 10, &STILL);
        assert_eq!(page.tick(10, &STILL), Some(CalRequest::Jog(1950)));
        page.press(CalPress::StepLeft, 20, &STILL);
        assert_eq!(page.tick(20, &STILL), Some(CalRequest::Jog(1975)));
        page.press(CalPress::StepRight, 30, &STILL);
        page.press(CalPress::StepRight, 40, &STILL);
        assert_eq!(page.tick(40, &STILL), Some(CalRequest::Jog(1925)));
        page.press(CalPress::End, 50, &STILL);
        assert_eq!(page.tick(50, &STILL), Some(CalRequest::Off));
        assert_eq!(page.tick(560, &STILL), None);
        assert!(!page.is_active());
    }

    #[test]
    fn nothing_is_asked_moving_or_with_an_estop_and_a_mode_ends() {
        let mut page = CalPage::default();
        let moving = CalSituation {
            speed: 0.3,
            ..STILL
        };
        page.press(CalPress::Limp, 0, &moving);
        assert_eq!(page.note(), Some(Note::NotNow(NotReady::Moving)));
        assert_eq!(page.tick(0, &moving), None);
        page.press(CalPress::Limp, 10, &STILL);
        let estop = CalSituation {
            estop: true,
            ..STILL
        };
        assert_eq!(page.tick(20, &estop), Some(CalRequest::Off));
        assert_eq!(page.note(), Some(Note::Stopped(NotReady::Estop)));
    }

    #[test]
    fn steps_stay_in_the_jog_range() {
        let mut page = CalPage::default();
        let near = CalSituation {
            position: Some(3490),
            ..STILL
        };
        page.press(CalPress::StepLeft, 0, &near);
        assert_eq!(page.tick(0, &near), Some(CalRequest::Jog(3500)));
        assert_eq!(page.note(), Some(Note::RangeEnd(3500)));
    }

    #[test]
    fn marks_then_the_check_sweeps_lock_to_lock_and_passes() {
        let mut page = CalPage::default();
        for (m, at) in [(Mark::Left, 3400), (Mark::Centre, 1985), (Mark::Right, 570)] {
            page.press(
                CalPress::Mark(m),
                0,
                &CalSituation {
                    position: Some(at),
                    ..STILL
                },
            );
        }
        assert_eq!(page.left_sign(), 1);
        // A steering that follows its target exactly, 20 ms a tick.
        let mut at: u16 = 1985;
        page.press(
            CalPress::Check,
            0,
            &CalSituation {
                position: Some(at),
                ..STILL
            },
        );
        assert!(matches!(page.mode(), Mode::Sweep(_)));
        let (mut lo, mut hi) = (at, at);
        for t in (20..120_000).step_by(20) {
            let s = CalSituation {
                position: Some(at),
                firmware: CalState::Jog,
                ..STILL
            };
            match page.tick(t, &s) {
                Some(CalRequest::Jog(target)) => at = target,
                _ => break,
            }
            lo = lo.min(at);
            hi = hi.max(at);
            if !matches!(page.mode(), Mode::Sweep(_)) {
                break;
            }
        }
        assert!(
            matches!(page.checked(), Some(Outcome::Passed(_))),
            "{:?}",
            page.checked()
        );
        assert_eq!((lo, hi), (641, 3329));
    }

    #[test]
    fn the_check_stops_on_resistance() {
        let mut page = CalPage::default();
        for (m, at) in [(Mark::Left, 3400), (Mark::Centre, 1985), (Mark::Right, 570)] {
            page.press(
                CalPress::Mark(m),
                0,
                &CalSituation {
                    position: Some(at),
                    ..STILL
                },
            );
        }
        let stuck = CalSituation {
            position: Some(1985),
            firmware: CalState::Jog,
            ..STILL
        };
        page.press(CalPress::Check, 0, &stuck);
        for t in (20..20_000).step_by(20) {
            page.tick(t, &stuck);
        }
        assert!(
            matches!(
                page.checked(),
                Some(Outcome::Stopped {
                    leg: Leg::ToLeft,
                    why: Stop::NoMovement(_) | Stop::Resistance(_),
                    ..
                })
            ),
            "{:?}",
            page.checked()
        );
        // It holds where the wheels were.
        assert_eq!(page.tick(20_020, &stuck), Some(CalRequest::Jog(1985)));
    }

    #[test]
    fn the_check_needs_marks_and_the_wheels_inside() {
        let mut page = CalPage::default();
        page.press(CalPress::Check, 0, &STILL);
        assert_eq!(page.note(), Some(Note::CantCheck(CantCheck::NoMarks)));
        for (m, at) in [(Mark::Left, 3400), (Mark::Centre, 1985), (Mark::Right, 570)] {
            page.press(
                CalPress::Mark(m),
                0,
                &CalSituation {
                    position: Some(at),
                    ..STILL
                },
            );
        }
        page.press(
            CalPress::Check,
            0,
            &CalSituation {
                position: Some(3390),
                ..STILL
            },
        );
        assert_eq!(page.note(), Some(Note::CantCheck(CantCheck::Outside)));
    }

    #[test]
    fn names_go_both_ways() {
        for p in CalPress::ALL {
            assert_eq!(CalPress::from_name(p.name()), Some(p));
        }
        assert_eq!(CalPress::from_name("drive"), None);
    }
}
