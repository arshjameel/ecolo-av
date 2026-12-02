//! The page's Drive and Calibration tabs: the hardware panel's buttons (`aav_hud`'s
//! panel-core `buttons` and `calibration`), carried out by the spine's own hardware test
//! mode and legacy-link's `SteerCal`.
//!
//! | Rule | Here |
//! |---|---|
//! | SPEED + / − set the asked speed in steps ([`SPEED_STEP`]), up to [`SPEED_MAX`]; never reverse | [`Controls::press`] |
//! | ◀ ▶ set the asked steering in steps ([`STEER_STEP`]), within the spine's steering angle | [`Controls::press`] |
//! | CENTRE: steering 0 and speed 0; STOP: speed 0 at once | [`Press::Centre`], [`Press::Stop`] |
//! | **Hold GO to move**: its heartbeat every 50 ms; none for [`HOLD_MS`] and the car holds (brake on) | [`Controls::go`], [`Controls::tick`] |
//! | E-STOP latches (the board ORs it into its e-stop input); RELEASE only with GO let go | [`Press::Estop`], [`Press::Release`] |
//! | an e-stop, or the spine leaving its test mode while GO is held, zeroes everything; GO must be let go and pressed again | [`Zeroed`] |
//! | the page's heartbeat (any write) gone [`PAGE_MS`]: out of the test mode, the calibration ends (a closed tab) | [`Controls::alive`] |
//! | GO and the heartbeat over one WebSocket ([`Beat`]); the socket closed: out of the test mode, the asked speed forgotten | [`Controls::beat`], [`Controls::page_closed`] |
//! | the throttle only on stands ([`Where`]) | [`Refused::NotOnStands`] |
//!
//! | Asked | Becomes, while GO is held |
//! |---|---|
//! | a steering the spine isn't at | `TestRequest::Steering` (the spine slews at its own rate) |
//! | a speed, on stands | `TestRequest::Throttle` from a small speed hold ([`KP`], [`KI`]), at most `TEST_MAX_THROTTLE`; `Brake(0.0)` (coast) when faster than asked |
//! | BRAKE ON / OFF | `TestRequest::Brake(1.0)` / `Brake(0.0)` |
//! | nothing | `TestRequest::Hold`: throttle 0, brake on |
//!
//! The spine's test mode moves **one actuator at a time**: while the steering moves to a
//! new step, the throttle is 0 and the brake on (spine-core's `test()`), so a steering
//! step at speed brakes the wheels for its slew (0.05 rad at 0.6 rad/s: about 80 ms).
//!
//! Entering the spine's test mode takes two requests, `Exit` then `Enter` (as the spine
//! asks); [`Controls`] sends them before the first move and checks the spine went in. The
//! calibration needs the test mode off (`SteerCal` refuses while a test drives), so a
//! calibration press leaves it first.

use legacy_link::{CalRequest, CalState};
use spine_core::{Effort, TestRequest, TEST_MAX_SPEED, TEST_MAX_THROTTLE};

use crate::calibration::{CalPage, CalPress, CalSettings, CalSituation};

/// GO's heartbeat gone this long (ms): let go. The spine's own command timeout.
pub const HOLD_MS: u32 = 100;
/// The page's heartbeat gone this long (ms): the page is gone.
pub const PAGE_MS: u32 = 1000;
/// SPEED + and −: m/s a press (the panel's `speed_step` is 0.1; the test mode's range is small).
pub const SPEED_STEP: f32 = 0.05;
/// The most speed asked, m/s: under the spine's test-mode exit, `TEST_MAX_SPEED`.
pub const SPEED_MAX: f32 = 0.4;
/// ◀ and ▶: rad a press (the panel's `steer_step`).
pub const STEER_STEP: f32 = 0.05;
/// The spine's steering target this close to the asked one (rad): steered.
pub const STEERED: f32 = 0.0005;
/// The throttle test's creep: 8 % of the range that moves the car, under the spine's
/// test-mode cap (15 %). On today's car 475 + 0.08 x 225, about 493 of 1023: the wheels
/// turn. (Until 29 Nov it was 0.08 of the 700 cap, 56, which turned no wheel: TODO 295.)
pub const CREEP: Effort = Effort::new(0.08);
/// The speed hold: effort (0..1) a m/s short.
pub const KP: f32 = 0.05;
/// The speed hold: effort (0..1) a second, a m/s short.
pub const KI: f32 = 0.05;
/// The speed hold integrates only this close to the asked speed (m/s), so the throttle's
/// lag can't wind it up on the way (Ravensim, 28 Nov: 0.35 asked overshot to 0.54).
pub const INTEGRATE_WITHIN: f32 = 0.1;

const _: () = assert!(CREEP.get() <= TEST_MAX_THROTTLE.get());
const _: () = assert!(SPEED_MAX < TEST_MAX_SPEED);

/// A press on the Drive tab (the panel's keys: Up/+, Down/−, Left, Right, C, S, E).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Press {
    /// SPEED +.
    SpeedUp,
    /// SPEED −.
    SpeedDown,
    /// ◀: one step left.
    Left,
    /// ▶: one step right.
    Right,
    /// CENTRE: steering 0, speed 0.
    Centre,
    /// STOP: speed 0.
    Stop,
    /// BRAKE ON: the brake fully on (speed 0).
    BrakeOn,
    /// BRAKE OFF: the brake off (speed 0).
    BrakeOff,
    /// E-STOP: latched.
    Estop,
    /// RELEASE the page's e-stop (GO let go).
    Release,
}

impl Press {
    /// Every press.
    pub const ALL: [Press; 10] = [
        Press::SpeedUp,
        Press::SpeedDown,
        Press::Left,
        Press::Right,
        Press::Centre,
        Press::Stop,
        Press::BrakeOn,
        Press::BrakeOff,
        Press::Estop,
        Press::Release,
    ];

    /// Its name, as the browser sends it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::SpeedUp => "speed_up",
            Self::SpeedDown => "speed_down",
            Self::Left => "left",
            Self::Right => "right",
            Self::Centre => "centre",
            Self::Stop => "stop",
            Self::BrakeOn => "brake_on",
            Self::BrakeOff => "brake_off",
            Self::Estop => "estop",
            Self::Release => "release",
        }
    }

    /// The press with this name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.name() == name)
    }
}

/// One message on the page's drive socket (D3: GO and the heartbeat over one
/// WebSocket, not HTTP posts). The same rules as the posts: GO's heartbeat every 50 ms,
/// none for [`HOLD_MS`] and the car holds; the page's every 250 ms, none for [`PAGE_MS`]
/// and it leaves the test mode. The socket closing is [`Controls::page_closed`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Beat {
    /// GO is held: its heartbeat (`go`).
    Go,
    /// GO let go (`up`).
    LetGo,
    /// The page is there (`alive`).
    Alive,
}

impl Beat {
    /// Every beat.
    pub const ALL: [Beat; 3] = [Beat::Go, Beat::LetGo, Beat::Alive];

    /// Its text on the socket.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Go => "go",
            Self::LetGo => "up",
            Self::Alive => "alive",
        }
    }

    /// The beat with this text (surrounding spaces ignored).
    #[must_use]
    pub fn from_name(text: &str) -> Option<Self> {
        let text = text.trim();
        Self::ALL.into_iter().find(|b| b.name() == text)
    }
}

/// Where the car is, as the page's own rule needs it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Where {
    /// Wheels off the ground: a person chose it (the RC switch, or the virtual car's jacks).
    OnStands,
    /// On the ground, or not known: no throttle from the page.
    OnTheGround,
}

/// Why the page did less than asked (the spine and the link have their own reasons).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refused {
    /// A speed, not on stands.
    NotOnStands,
    /// A speed, with no wheel speed: the spine's test mode needs one.
    NoSpeed,
    /// The spine didn't enter its test mode (the computer drives, a stop, moving).
    SpineRefused,
    /// RELEASE with GO held.
    GoHeld,
}

/// Why everything was zeroed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zeroed {
    /// An e-stop: the page's or the car's.
    Estop,
    /// The spine left its test mode while GO was held (too fast, the RC, a fault).
    LeftTestMode,
}

/// What the car is doing: the board's latest tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Car {
    /// The measured speed, m/s (NaN: none).
    pub speed: f32,
    /// The spine's steering target, rad.
    pub steering_target: f32,
    /// The spine is in its test mode.
    pub in_test: bool,
    /// An e-stop is on (the spine's).
    pub estop: bool,
    /// On stands or not.
    pub place: Where,
    /// The steering's position, counts (the calibration's).
    pub position: Option<u16>,
    /// `SteerCal`'s state.
    pub cal_state: CalState,
}

/// What to hand the spine and the link this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command {
    /// The spine's test mode: None to send nothing.
    pub test: Option<TestRequest>,
    /// The steering calibration: None to send nothing.
    pub cal: Option<CalRequest>,
    /// The page's e-stop: the board ORs it into its e-stop input.
    pub estop: bool,
}

/// How far into the spine's test mode the page is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Entry {
    /// Not asked.
    #[default]
    Out,
    /// `Exit` sent; `Enter` next.
    Exiting,
    /// `Enter` sent; the spine's next outputs say if it went in.
    Entering,
    /// In: the moves go out.
    In,
}

/// The speed hold: a PI from the asked and measured speed to an effort.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct SpeedHold {
    integral: f32,
}

impl SpeedHold {
    fn throttle(&mut self, asked: f32, speed: f32, dt_s: f32) -> Effort {
        let most = TEST_MAX_THROTTLE.get();
        let error = asked - speed;
        if error.abs() < INTEGRATE_WITHIN {
            self.integral = (self.integral + KI * error * dt_s).clamp(0.0, most);
        }
        Effort::new((KP * error + self.integral).min(most))
    }
}

/// The tabs' state between ticks.
#[derive(Debug, Clone, Default)]
pub struct Controls {
    asked_speed: f32,
    asked_steer: f32,
    asked_brake: Option<f32>,
    go_at: Option<u32>,
    needs_release: bool,
    page_at: Option<u32>,
    entry: Entry,
    estop: bool,
    refused: Option<Refused>,
    zeroed: Option<Zeroed>,
    hold: SpeedHold,
    last_ms: Option<u32>,
    sent: Option<TestRequest>,
    cal: CalPage,
}

/// `v` to the nearest whole number of `step`s, so twenty presses of 0.05 make 1.0.
fn snap(v: f32, step: f32) -> f32 {
    let n = v / step;
    let whole = if n >= 0.0 {
        (n + 0.5) as i32
    } else {
        (n - 0.5) as i32
    };
    whole as f32 * step
}

impl Controls {
    /// The tabs at rest, with the calibration's numbers.
    #[must_use]
    pub fn new(cal: CalSettings) -> Self {
        Self {
            cal: CalPage::new(cal),
            ..Self::default()
        }
    }

    /// The page is there (any of its writes), at `now_ms`.
    pub fn alive(&mut self, now_ms: u32) {
        self.page_at = Some(now_ms);
    }

    /// A press on the Drive tab at `now_ms`; `max_steering` is the spine's (rad).
    pub fn press(&mut self, p: Press, now_ms: u32, max_steering: f32) {
        self.alive(now_ms);
        match p {
            Press::SpeedUp => {
                self.asked_speed = snap(self.asked_speed + SPEED_STEP, SPEED_STEP).min(SPEED_MAX);
                self.asked_brake = None;
            }
            Press::SpeedDown => {
                self.asked_speed = snap(self.asked_speed - SPEED_STEP, SPEED_STEP).max(0.0);
            }
            Press::Left => {
                self.asked_steer =
                    snap(self.asked_steer + STEER_STEP, STEER_STEP).min(max_steering);
            }
            Press::Right => {
                self.asked_steer =
                    snap(self.asked_steer - STEER_STEP, STEER_STEP).max(-max_steering);
            }
            Press::Centre => {
                self.asked_steer = 0.0;
                self.asked_speed = 0.0;
            }
            Press::Stop => {
                self.asked_speed = 0.0;
                self.asked_brake = None;
            }
            Press::BrakeOn | Press::BrakeOff => {
                self.asked_speed = 0.0;
                self.asked_brake = Some(if p == Press::BrakeOn { 1.0 } else { 0.0 });
            }
            Press::Estop => {
                self.estop = true;
                self.zero(Zeroed::Estop, now_ms);
                return;
            }
            Press::Release => {
                if self.go_held(now_ms) {
                    self.refused = Some(Refused::GoHeld);
                } else {
                    self.estop = false;
                    self.refused = None;
                }
                return;
            }
        }
        self.zeroed = None;
        self.refused = None;
    }

    /// GO's heartbeat: held at `now_ms`. GO ends a calibration mode.
    pub fn go(&mut self, now_ms: u32) {
        self.alive(now_ms);
        if self.cal.is_asking() {
            self.cal.end(now_ms);
        }
        self.go_at = Some(now_ms);
    }

    /// GO let go (the page's pointer up, Space up, the window's blur).
    pub fn let_go(&mut self, now_ms: u32) {
        self.alive(now_ms);
        self.go_at = None;
        self.needs_release = false;
    }

    /// A press on the Calibration tab.
    pub fn cal_press(&mut self, p: CalPress, now_ms: u32, car: &Car) {
        self.alive(now_ms);
        self.go_at = None;
        self.cal.press(p, now_ms, &cal_situation(car, self.estop));
    }

    /// The page let go (closed, or left a tab): the calibration ends, out of the test mode.
    pub fn leave(&mut self, now_ms: u32) {
        self.go_at = None;
        self.needs_release = false;
        self.cal.end(now_ms);
        self.page_at = None;
    }

    /// One message from the page's drive socket at `now_ms`.
    pub fn beat(&mut self, beat: Beat, now_ms: u32) {
        match beat {
            Beat::Go => self.go(now_ms),
            Beat::LetGo => self.let_go(now_ms),
            Beat::Alive => self.alive(now_ms),
        }
    }

    /// The page's drive socket closed (the tab closed, the WiFi lost, a second quiet):
    /// GO let go, the calibration ends, out of the test mode on the next tick, and the
    /// asked speed and brake forgotten, so a new page starts from nothing asked.
    pub fn page_closed(&mut self, now_ms: u32) {
        self.leave(now_ms);
        self.asked_speed = 0.0;
        self.asked_brake = None;
        self.hold = SpeedHold::default();
    }

    fn zero(&mut self, why: Zeroed, now_ms: u32) {
        self.asked_speed = 0.0;
        self.asked_brake = None;
        self.hold = SpeedHold::default();
        self.needs_release = self.go_held(now_ms);
        self.zeroed = Some(why);
        self.cal.end(now_ms);
    }

    /// GO's heartbeat is fresh.
    #[must_use]
    pub fn go_held(&self, now_ms: u32) -> bool {
        self.go_at
            .is_some_and(|t| now_ms.wrapping_sub(t) <= HOLD_MS)
    }

    /// GO is held, but must be let go first (after a zero).
    #[must_use]
    pub fn needs_release(&self) -> bool {
        self.needs_release
    }

    /// GO held and nothing stopping it: the asked values go out.
    #[must_use]
    pub fn driving(&self, now_ms: u32) -> bool {
        self.go_held(now_ms) && !self.needs_release && !self.estop
    }

    /// The asked speed, m/s.
    #[must_use]
    pub fn asked_speed(&self) -> f32 {
        self.asked_speed
    }

    /// The asked steering, rad.
    #[must_use]
    pub fn asked_steer(&self) -> f32 {
        self.asked_steer
    }

    /// The asked brake, if BRAKE ON or OFF was pressed.
    #[must_use]
    pub fn asked_brake(&self) -> Option<f32> {
        self.asked_brake
    }

    /// The page's e-stop is latched.
    #[must_use]
    pub fn estop(&self) -> bool {
        self.estop
    }

    /// Why the page did less than asked, if it did.
    #[must_use]
    pub fn refused(&self) -> Option<Refused> {
        self.refused
    }

    /// Why everything was last zeroed.
    #[must_use]
    pub fn zeroed(&self) -> Option<Zeroed> {
        self.zeroed
    }

    /// The test request sent on the last tick.
    #[must_use]
    pub fn sent(&self) -> Option<TestRequest> {
        self.sent
    }

    /// The page counts itself in the spine's test mode.
    #[must_use]
    pub fn in_test(&self) -> bool {
        self.entry == Entry::In
    }

    /// The Calibration tab.
    #[must_use]
    pub fn cal(&self) -> &CalPage {
        &self.cal
    }

    /// The page's heartbeat is fresh.
    #[must_use]
    pub fn page_alive(&self, now_ms: u32) -> bool {
        self.page_at
            .is_some_and(|t| now_ms.wrapping_sub(t) <= PAGE_MS)
    }

    /// This tick's command, from the board's latest tick (`car`).
    pub fn tick(&mut self, now_ms: u32, car: &Car) -> Command {
        let dt_s = self
            .last_ms
            .map_or(0.0, |t| now_ms.wrapping_sub(t).min(100) as f32 / 1000.0);
        self.last_ms = Some(now_ms);
        if self.go_at.is_some() && !self.go_held(now_ms) {
            self.go_at = None;
            self.needs_release = false;
        }
        let alive = self.page_alive(now_ms);
        if !alive {
            self.go_at = None;
            self.cal.end(now_ms);
            if self.page_at.take().is_some() {
                // The page is gone: a new one starts from nothing asked.
                self.asked_speed = 0.0;
                self.asked_brake = None;
            }
        }
        if (self.estop || car.estop)
            && (self.driving(now_ms) || self.asked_speed != 0.0 || self.cal.is_asking())
        {
            self.zero(Zeroed::Estop, now_ms);
        }
        // Did the spine take the entry, and is it still in?
        match self.entry {
            Entry::Entering if car.in_test => self.entry = Entry::In,
            Entry::Entering => {
                self.entry = Entry::Out;
                self.refused = Some(Refused::SpineRefused);
            }
            Entry::In if !car.in_test => {
                self.entry = Entry::Out;
                if self.driving(now_ms) {
                    self.zero(Zeroed::LeftTestMode, now_ms);
                }
            }
            _ => {}
        }
        let cal = self.cal.tick(now_ms, &cal_situation(car, self.estop));
        let test = self.test_request(now_ms, car, dt_s, alive);
        self.sent = test;
        Command {
            test,
            // The calibration only once out of the test mode: SteerCal refuses otherwise.
            cal: if test.is_some() { None } else { cal },
            estop: self.estop,
        }
    }

    fn test_request(
        &mut self,
        now_ms: u32,
        car: &Car,
        dt_s: f32,
        alive: bool,
    ) -> Option<TestRequest> {
        let leaving = !alive || self.cal.is_active();
        if leaving || !self.driving(now_ms) {
            self.hold = SpeedHold::default();
            return match self.entry {
                Entry::Out => None,
                _ if leaving => {
                    self.entry = Entry::Out;
                    Some(TestRequest::Exit)
                }
                Entry::In => Some(TestRequest::Hold),
                Entry::Exiting | Entry::Entering => {
                    self.entry = Entry::Out;
                    Some(TestRequest::Exit)
                }
            };
        }
        match self.entry {
            Entry::Out => {
                self.entry = Entry::Exiting;
                return Some(TestRequest::Exit);
            }
            Entry::Exiting => {
                self.entry = Entry::Entering;
                return Some(TestRequest::Enter);
            }
            Entry::Entering | Entry::In => {}
        }
        let request = if (car.steering_target - self.asked_steer).abs() > STEERED {
            TestRequest::Steering(self.asked_steer)
        } else if self.asked_speed > 0.0 {
            if car.place != Where::OnStands {
                self.refused = Some(Refused::NotOnStands);
                TestRequest::Hold
            } else if car.speed.is_nan() {
                self.refused = Some(Refused::NoSpeed);
                TestRequest::Hold
            } else {
                self.refused = None;
                match self.hold.throttle(self.asked_speed, car.speed, dt_s) {
                    t if !t.is_off() => TestRequest::Throttle(t),
                    _ => TestRequest::Brake(0.0),
                }
            }
        } else {
            self.hold = SpeedHold::default();
            self.asked_brake
                .map_or(TestRequest::Hold, TestRequest::Brake)
        };
        if !matches!(request, TestRequest::Hold) {
            self.refused = None;
        }
        Some(request)
    }
}

fn cal_situation(car: &Car, page_estop: bool) -> CalSituation {
    CalSituation {
        estop: car.estop || page_estop,
        speed: car.speed,
        position: car.position,
        firmware: car.cal_state,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MAX: f32 = 0.5;

    /// A pretend spine: in the test mode after Exit, Enter; steering slews at 0.6 rad/s.
    struct Spine {
        car: Car,
        seen_exit: bool,
        throttle: f32,
        /// The throttle the wheels feel: a 0.3 s lag, as Ravensim's actuator model.
        felt: f32,
        /// The computer drives: the spine refuses the entry.
        computer: bool,
    }

    impl Spine {
        fn new(place: Where) -> Self {
            Spine {
                car: Car {
                    speed: 0.0,
                    steering_target: 0.0,
                    in_test: false,
                    estop: false,
                    place,
                    position: Some(1950),
                    cal_state: CalState::Off,
                },
                seen_exit: false,
                throttle: 0.0,
                felt: 0.0,
                computer: false,
            }
        }

        fn take(&mut self, cmd: &Command) {
            self.throttle = 0.0;
            match cmd.test {
                Some(TestRequest::Exit) => {
                    self.car.in_test = false;
                    self.seen_exit = true;
                }
                Some(TestRequest::Enter) if self.seen_exit && !self.computer => {
                    self.car.in_test = true;
                }
                Some(TestRequest::Steering(a)) if self.car.in_test => {
                    let step = (a - self.car.steering_target).clamp(-0.006, 0.006);
                    self.car.steering_target += step;
                }
                Some(TestRequest::Throttle(t)) if self.car.in_test => self.throttle = t.get(),
                _ => {}
            }
            // Free wheels as Ravensim's on its jacks (28 Nov): about 13 m/s² a unit of
            // throttle, felt through a 0.3 s lag, a little drag; braked unless throttle or coast.
            let coast = matches!(cmd.test, Some(TestRequest::Brake(b)) if b == 0.0);
            self.felt += (self.throttle - self.felt) * 0.01 / 0.3;
            self.car.speed += (13.0 * self.felt - 0.2 * self.car.speed) * 0.01;
            if self.throttle == 0.0 && !coast {
                self.car.speed *= 0.9;
            }
        }
    }

    /// GO held (its heartbeat every 50 ms) for `ms` from `from`; the last command.
    fn drive(c: &mut Controls, s: &mut Spine, from: u32, ms: u32) -> Command {
        let mut last = None;
        for t in (from..from + ms).step_by(10) {
            if (t - from).is_multiple_of(50) {
                c.go(t);
            }
            let cmd = c.tick(t, &s.car);
            s.take(&cmd);
            last = Some(cmd);
        }
        last.expect("ms >= 10")
    }

    #[test]
    fn go_enters_the_test_mode_exit_then_enter_then_moves() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnTheGround);
        c.press(Press::BrakeOff, 0, MAX);
        c.go(0);
        let mut sent = [None; 4];
        for (i, t) in (0..40).step_by(10).enumerate() {
            let cmd = c.tick(t, &s.car);
            s.take(&cmd);
            sent[i] = cmd.test;
        }
        assert_eq!(
            sent,
            [
                Some(TestRequest::Exit),
                Some(TestRequest::Enter),
                Some(TestRequest::Brake(0.0)),
                Some(TestRequest::Brake(0.0))
            ]
        );
    }

    #[test]
    fn nothing_moves_without_go_and_let_go_holds_within_100_ms() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        assert_eq!(c.tick(0, &s.car).test, None, "no GO: nothing");
        drive(&mut c, &mut s, 0, 2000);
        assert!(s.car.speed > 0.0);
        // The last heartbeat at 1950: fresh to 2050, then Hold (brake on).
        assert!(matches!(
            c.tick(2040, &s.car).test,
            Some(TestRequest::Throttle(_))
        ));
        assert_eq!(c.tick(2060, &s.car).test, Some(TestRequest::Hold));
        c.go(2070);
        c.let_go(2075);
        assert_eq!(c.tick(2080, &s.car).test, Some(TestRequest::Hold));
    }

    #[test]
    fn speed_steps_hold_a_speed_under_the_caps() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        for _ in 0..4 {
            c.press(Press::SpeedUp, 0, MAX);
        }
        assert!((c.asked_speed() - 0.2).abs() < 1e-6);
        let mut t = 0;
        let mut top: f32 = 0.0;
        while t < 20_000 {
            let cmd = drive(&mut c, &mut s, t, 50);
            if let Some(TestRequest::Throttle(th)) = cmd.test {
                assert!(th <= TEST_MAX_THROTTLE);
            }
            top = top.max(s.car.speed);
            t += 50;
        }
        assert!((s.car.speed - 0.2).abs() < 0.03, "{}", s.car.speed);
        assert!(top < TEST_MAX_SPEED, "overshot to {top}");
        for _ in 0..20 {
            c.press(Press::SpeedUp, t, MAX);
        }
        assert_eq!(c.asked_speed(), SPEED_MAX);
        c.press(Press::SpeedDown, t, MAX);
        assert!((c.asked_speed() - 0.35).abs() < 1e-6);
    }

    #[test]
    fn a_speed_on_the_ground_is_refused() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnTheGround);
        c.press(Press::SpeedUp, 0, MAX);
        let cmd = drive(&mut c, &mut s, 0, 500);
        assert_eq!(cmd.test, Some(TestRequest::Hold));
        assert_eq!(c.refused(), Some(Refused::NotOnStands));
    }

    #[test]
    fn steering_steps_go_out_and_the_spine_slews_to_them() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnTheGround);
        for _ in 0..3 {
            c.press(Press::Left, 0, MAX);
        }
        assert!((c.asked_steer() - 0.15).abs() < 1e-6);
        drive(&mut c, &mut s, 0, 1000);
        assert!((s.car.steering_target - 0.15).abs() <= STEERED);
        for _ in 0..20 {
            c.press(Press::Right, 1000, MAX);
        }
        assert_eq!(c.asked_steer(), -MAX);
        c.press(Press::Centre, 1000, MAX);
        assert_eq!((c.asked_steer(), c.asked_speed()), (0.0, 0.0));
    }

    #[test]
    fn estop_latches_zeroes_and_go_must_be_let_go() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        drive(&mut c, &mut s, 0, 500);
        c.press(Press::Estop, 500, MAX);
        assert_eq!(c.asked_speed(), 0.0);
        assert_eq!(c.zeroed(), Some(Zeroed::Estop));
        let cmd = drive(&mut c, &mut s, 500, 500);
        assert!(cmd.estop);
        assert!(!matches!(cmd.test, Some(TestRequest::Throttle(_))));
        // RELEASE refused while GO is held; let go, then released.
        c.press(Press::Release, 990, MAX);
        assert!(c.estop());
        assert_eq!(c.refused(), Some(Refused::GoHeld));
        c.let_go(1000);
        c.press(Press::Release, 1010, MAX);
        assert!(!c.estop());
    }

    #[test]
    fn the_spine_leaving_its_test_mode_zeroes_until_go_is_pressed_again() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        drive(&mut c, &mut s, 0, 500);
        s.car.in_test = false; // too fast, the RC...
        drive(&mut c, &mut s, 500, 100);
        assert_eq!(c.zeroed(), Some(Zeroed::LeftTestMode));
        assert!(c.needs_release());
        assert_eq!(c.asked_speed(), 0.0);
    }

    #[test]
    fn a_closed_page_leaves_the_test_mode() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnTheGround);
        c.press(Press::Left, 0, MAX);
        drive(&mut c, &mut s, 0, 300);
        assert_eq!(c.tick(500, &s.car).test, Some(TestRequest::Hold));
        assert_eq!(c.tick(1300, &s.car).test, Some(TestRequest::Exit));
        assert_eq!(c.tick(1310, &s.car).test, None);
    }

    #[test]
    fn a_closed_page_forgets_the_asked_speed() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        drive(&mut c, &mut s, 0, 300);
        c.tick(1400, &s.car);
        assert_eq!(c.asked_speed(), 0.0);
    }

    /// GO held over the socket: a `go` every 50 ms, the page's `alive` every 250 ms.
    fn drive_by_socket(c: &mut Controls, s: &mut Spine, from: u32, ms: u32) -> Command {
        let mut last = None;
        for t in (from..from + ms).step_by(10) {
            if (t - from).is_multiple_of(50) {
                c.beat(Beat::Go, t);
            }
            if (t - from).is_multiple_of(250) {
                c.beat(Beat::Alive, t);
            }
            let cmd = c.tick(t, &s.car);
            s.take(&cmd);
            last = Some(cmd);
        }
        last.expect("ms >= 10")
    }

    #[test]
    fn beats_read_from_the_socket_text() {
        for b in Beat::ALL {
            assert_eq!(Beat::from_name(b.name()), Some(b));
        }
        assert_eq!(Beat::from_name(" go\n"), Some(Beat::Go));
        assert_eq!(Beat::from_name("GO"), None, "the page sends lower case");
        assert_eq!(Beat::from_name("speed_up"), None, "a press is not a beat");
    }

    #[test]
    fn go_over_the_socket_drives_and_its_silence_holds_within_100_ms() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        drive_by_socket(&mut c, &mut s, 0, 2000);
        assert!(s.car.speed > 0.05, "{}", s.car.speed);
        // The last `go` at 1950: fresh until 2050, then Hold (brake on).
        assert!(matches!(
            c.tick(2050, &s.car).test,
            Some(TestRequest::Throttle(_))
        ));
        assert_eq!(c.tick(2060, &s.car).test, Some(TestRequest::Hold));
        // `up` holds at once.
        drive_by_socket(&mut c, &mut s, 2100, 200);
        c.beat(Beat::LetGo, 2300);
        assert_eq!(c.tick(2300, &s.car).test, Some(TestRequest::Hold));
    }

    #[test]
    fn the_socket_closing_leaves_the_test_mode_and_forgets_the_speed() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        drive_by_socket(&mut c, &mut s, 0, 1000);
        assert!(c.in_test());
        c.press(Press::BrakeOn, 1000, MAX);
        c.page_closed(1000);
        assert_eq!((c.asked_speed(), c.asked_brake()), (0.0, None));
        assert!(!c.go_held(1000) && !c.page_alive(1000));
        assert_eq!(c.tick(1000, &s.car).test, Some(TestRequest::Exit));
        assert_eq!(c.tick(1010, &s.car).test, None);
        // A `go` from a new page alone doesn't bring the old speed back.
        let cmd = drive_by_socket(&mut c, &mut s, 1100, 500);
        assert!(!matches!(cmd.test, Some(TestRequest::Throttle(_))));
    }

    #[test]
    fn a_quiet_socket_leaves_the_test_mode_after_a_second() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnStands);
        c.press(Press::SpeedUp, 0, MAX);
        drive_by_socket(&mut c, &mut s, 0, 500);
        // Nothing more: the last `go` at 450 (each `go` says the page is there too).
        assert_eq!(c.tick(560, &s.car).test, Some(TestRequest::Hold));
        assert_eq!(c.tick(1440, &s.car).test, Some(TestRequest::Hold));
        assert_eq!(c.tick(1460, &s.car).test, Some(TestRequest::Exit));
        assert_eq!(c.asked_speed(), 0.0, "forgotten");
    }

    #[test]
    fn the_top_speed_doesnt_overshoot_out_of_the_test_mode() {
        for steps in [2, 7, 8] {
            let mut c = Controls::default();
            let mut s = Spine::new(Where::OnStands);
            for _ in 0..steps {
                c.press(Press::SpeedUp, 0, MAX);
            }
            let mut top: f32 = 0.0;
            for t in (0..30_000).step_by(50) {
                drive(&mut c, &mut s, t, 50);
                top = top.max(s.car.speed);
            }
            let asked = c.asked_speed();
            assert!(top < asked + 0.06, "{asked}: overshot to {top}");
            assert!(
                (s.car.speed - asked).abs() < 0.02,
                "{asked}: {}",
                s.car.speed
            );
        }
    }

    #[test]
    fn the_spine_refusing_the_entry_is_told() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnTheGround);
        s.computer = true;
        c.press(Press::Left, 0, MAX);
        c.go(0);
        for t in (0..30).step_by(10) {
            let cmd = c.tick(t, &s.car);
            s.take(&cmd);
        }
        assert_eq!(c.refused(), Some(Refused::SpineRefused));
    }

    #[test]
    fn a_calibration_press_leaves_the_test_mode_first() {
        let mut c = Controls::default();
        let mut s = Spine::new(Where::OnTheGround);
        c.press(Press::Left, 0, MAX);
        drive(&mut c, &mut s, 0, 300);
        c.cal_press(CalPress::Limp, 300, &s.car);
        let cmd = c.tick(310, &s.car);
        assert_eq!((cmd.test, cmd.cal), (Some(TestRequest::Exit), None));
        s.take(&cmd);
        let cmd = c.tick(320, &s.car);
        assert_eq!((cmd.test, cmd.cal), (None, Some(CalRequest::Limp)));
        // GO ends it.
        c.go(330);
        let cmd = c.tick(330, &s.car);
        assert_eq!(cmd.cal, Some(CalRequest::Off));
    }

    #[test]
    fn names_go_both_ways() {
        for p in Press::ALL {
            assert_eq!(Press::from_name(p.name()), Some(p));
        }
        assert_eq!(Press::from_name("reverse"), None);
    }
}
