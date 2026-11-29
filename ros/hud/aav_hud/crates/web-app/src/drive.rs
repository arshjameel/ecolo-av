//! The Drive tab (D1, Ben 29 Nov): the hardware panel's buttons on the Orin's page, sent
//! through ROS's **buttons slot** (`/drivers/buttons/cmd_vel`, twist_mux priority 45),
//! exactly as `hw_panel` sends them: panel-core's [`Buttons`] and [`gate`], unchanged. So
//! twist_mux's locks, ego, the output gate and the spine still stand between a button and
//! the car. No ROS here: the feed thread hands in what ROS said.
//!
//! | Rule | Here |
//! |---|---|
//! | Off unless the launch switch turns it on (`--drive`; `drive:=true`, on in the simulator, off by default on the car) | [`WebDrive::new`] |
//! | Speed buttons only on SIM and BENCH (at most `sim_cap`); the real car on the ground, REPLAY or nothing announced: off | panel-core's [`gate::gate`], `stands` false |
//! | GO held: the browser's heartbeat every 50 ms; none for [`GO_HOLD`] and GO counts as let go (then 0.5 s of zeros) | [`WebDrive::input`], [`WebDrive::step`] |
//! | An e-stop, a takeover (twist_mux passing someone else's for 0.3 s), a source change: everything zeroed, GO pressed again | panel-core's [`Buttons`]; [`WebDrive::step`] for the source |
//! | E-STOP: `/safety/estop` true five times, never false | [`WebDrive::take_estop`] (the node's `EstopButton`) |
//! | What goes out goes only while the feed keeps calling (hud-core's heartbeat, 10 a second) | the node (panel-feed) |

use std::time::{Duration, Instant};

use panel_core::{
    buttons::{Buttons, Command, Press, Steps, World, Zeroed},
    config::PanelConfig,
    gate::{self, Caps, Gate, Situation},
    rules::Kind,
    vehicle::Vehicle,
};
use serde::Serialize;

/// GO's heartbeat gone this long: let go. The browser sends one every 50 ms; over WiFi
/// a few can be late, and twist_mux (0.5 s) and ego (0.3 s) stop the car behind it anyway.
pub const GO_HOLD: Duration = Duration::from_millis(200);

/// One thing the page asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// A button: SPEED + / −, ◀ ▶, CENTRE, STOP.
    Press(Press),
    /// GO is held: its heartbeat.
    Go,
    /// GO let go.
    LetGo,
    /// E-STOP.
    Estop,
}

impl Input {
    /// Every input, for tests and tables.
    pub const ALL: [Input; 9] = [
        Input::Press(Press::SpeedUp),
        Input::Press(Press::SpeedDown),
        Input::Press(Press::Left),
        Input::Press(Press::Right),
        Input::Press(Press::Centre),
        Input::Press(Press::Stop),
        Input::Go,
        Input::LetGo,
        Input::Estop,
    ];

    /// Its name, as the page sends it (`POST /api/drive?do=<name>`).
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Input::Press(Press::SpeedUp) => "speed_up",
            Input::Press(Press::SpeedDown) => "speed_down",
            Input::Press(Press::Left) => "left",
            Input::Press(Press::Right) => "right",
            Input::Press(Press::Centre) => "centre",
            Input::Press(Press::Stop) => "stop",
            Input::Go => "go",
            Input::LetGo => "up",
            Input::Estop => "estop",
        }
    }

    /// The input with this name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|i| i.name() == name)
    }
}

/// What ROS says this moment (from panel-core's `PanelState`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    /// What `/system/source` says.
    pub kind: Kind,
    /// `/safety/estop` true, or `/vehicle/status` says so.
    pub estop: bool,
    /// The measured steering, rad, while fresh.
    pub steer: Option<f64>,
    /// The measured speed, m/s, while fresh.
    pub speed: Option<f64>,
    /// The legacy bridge's no-timeout lock, if heard.
    pub no_timeout_lock: Option<bool>,
}

/// The Drive tab's state.
#[derive(Debug, Clone)]
pub struct WebDrive {
    enabled: bool,
    buttons: Buttons,
    caps: Caps,
    vehicle: Vehicle,
    last_kind: Option<Kind>,
    go_at: Option<Instant>,
    gate: Gate,
    estops: u32,
    sending: Option<Command>,
}

/// What the page shows of the Drive tab.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct DriveView {
    /// The launch switch: false, and nothing is ever sent.
    pub enabled: bool,
    /// The speed buttons may drive here.
    pub on: bool,
    /// Why not, or the cap.
    pub why: String,
    /// m/s asked while GO is held.
    pub asked_speed: f64,
    /// rad asked, + left.
    pub asked_steer: f64,
    /// GO held, and driving.
    pub driving: bool,
    /// GO held but must be let go first (after a zero).
    pub needs_release: bool,
    /// Why everything was last zeroed.
    pub zeroed: Option<String>,
    /// What goes to the buttons slot now: speed (m/s) and turn rate (rad/s).
    pub sending: Option<[f64; 2]>,
}

impl WebDrive {
    /// The tab, on only if `enabled` (the launch switch), with the panel's steps and caps
    /// and the car's steering limit and wheelbase.
    #[must_use]
    pub fn new(enabled: bool, config: &PanelConfig, vehicle: &Vehicle) -> Self {
        Self {
            enabled,
            buttons: Buttons::new(Steps {
                speed: config.speed_step,
                steer: config.steer_step,
                creep: config.creep,
                max_steer: vehicle.max_steering_angle,
                wheelbase: vehicle.wheelbase,
            }),
            caps: Caps {
                sim: config.sim_cap,
                stands: config.stands_cap,
            },
            vehicle: vehicle.clone(),
            last_kind: None,
            go_at: None,
            gate: Gate::Off(gate::Off::Unannounced),
            estops: 0,
            sending: None,
        }
    }

    /// Whether the launch switch turned it on.
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// One thing the page asked for at `now`. Refused (false) when the tab is off.
    pub fn input(&mut self, input: Input, now: Instant) -> bool {
        if !self.enabled {
            return false;
        }
        match input {
            Input::Press(p) => self.buttons.press(p, now, &self.gate),
            Input::Go => self.go_at = Some(now),
            Input::LetGo => self.go_at = None,
            Input::Estop => self.estops = self.estops.saturating_add(1),
        }
        true
    }

    /// twist_mux's output arrived: someone else's for 0.3 s while we send zeroes us.
    pub fn observe_mux(&mut self, theirs: Command, now: Instant) {
        self.buttons.observe_mux(theirs, now);
    }

    /// E-STOP was pressed since the last call: the node publishes its burst.
    pub fn take_estop(&mut self) -> bool {
        let pressed = self.estops > 0;
        self.estops = 0;
        pressed
    }

    /// What to send to the buttons slot now, if anything. Call often (the feed's 5 ms).
    pub fn step(&mut self, seen: &Seen, now: Instant) -> Option<Command> {
        if !self.enabled {
            return None;
        }
        // Unknown to anything is the first announcement, not a change (as hw_panel).
        if self
            .last_kind
            .is_some_and(|k| k != seen.kind && k != Kind::Unknown)
        {
            self.buttons.zero(Zeroed::SourceChanged);
        }
        self.last_kind = Some(seen.kind);
        self.gate = gate::gate(
            &Situation {
                kind: seen.kind,
                // The page never says the car is on stands: the real car stays off.
                stands: false,
                speed_wheels: self.vehicle.speed_wheels.as_ref(),
                no_timeout_lock: seen.no_timeout_lock,
                speed_loop_mode: None,
                speed_seen: seen.speed.is_some(),
            },
            self.caps,
        );
        if self
            .go_at
            .is_some_and(|at| now.saturating_duration_since(at) > GO_HOLD)
        {
            self.go_at = None;
        }
        self.buttons.set_go(self.go_at.is_some(), now);
        self.sending = self.buttons.command(
            now,
            &World {
                gate: &self.gate,
                estop: seen.estop,
                seen_steer: seen.steer,
                seen_speed: seen.speed,
            },
        );
        self.sending
    }

    /// What the page shows.
    #[must_use]
    pub fn view(&self) -> DriveView {
        let (on, why) = match (&self.gate, self.enabled) {
            (_, false) => (
                false,
                "off: the web page drives only when its launch switch is on (drive:=true; \
                 on in the simulator, off on the car)"
                    .to_owned(),
            ),
            (Gate::On { cap, .. }, true) => (true, format!("on: at most {cap:.1} m/s")),
            (Gate::Off(off), true) => (false, format!("off: {off}")),
        };
        DriveView {
            enabled: self.enabled,
            on,
            why,
            asked_speed: self.buttons.asked_speed(),
            asked_steer: self.buttons.asked_steer(),
            driving: self.buttons.is_driving(),
            needs_release: self.buttons.needs_release(),
            zeroed: self.buttons.last_zero().map(ToString::to_string),
            sending: self.sending.map(|c| [c.speed, c.yaw_rate]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sim() -> Seen {
        Seen {
            kind: Kind::Sim,
            estop: false,
            steer: Some(0.0),
            speed: Some(0.0),
            no_timeout_lock: Some(false),
        }
    }

    fn tab() -> WebDrive {
        WebDrive::new(true, &PanelConfig::default(), &Vehicle::default())
    }

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// GO held for `n` heartbeats 50 ms apart from `t`; the last command.
    fn hold(d: &mut WebDrive, seen: &Seen, t: Instant, n: u64) -> Option<Command> {
        let mut last = None;
        for i in 0..n {
            d.input(Input::Go, t + ms(50 * i));
            last = d.step(seen, t + ms(50 * i));
        }
        last
    }

    #[test]
    fn names_go_both_ways() {
        for i in Input::ALL {
            assert_eq!(Input::from_name(i.name()), Some(i));
        }
        assert_eq!(Input::from_name("release"), None);
    }

    #[test]
    fn off_without_the_launch_switch_sends_nothing() {
        let t = Instant::now();
        let mut d = WebDrive::new(false, &PanelConfig::default(), &Vehicle::default());
        assert!(!d.input(Input::Press(Press::SpeedUp), t));
        assert!(!d.input(Input::Go, t));
        assert!(!d.input(Input::Estop, t));
        assert_eq!(d.step(&sim(), t), None);
        assert!(!d.take_estop());
        let v = d.view();
        assert!(
            !v.enabled && !v.on && v.why.contains("launch switch"),
            "{v:?}"
        );
    }

    #[test]
    fn go_held_drives_in_the_simulator_and_let_go_stops() {
        let t = Instant::now();
        let mut d = tab();
        d.step(&sim(), t);
        d.input(Input::Press(Press::SpeedUp), t);
        d.input(Input::Press(Press::SpeedUp), t);
        assert_eq!(d.step(&sim(), t), None, "no GO: nothing");
        let c = hold(&mut d, &sim(), t, 10).expect("driving");
        assert!((c.speed - 0.2).abs() < 1e-9, "{c:?}");
        assert!(d.view().driving);
        // Let go: zeros for half a second, then nothing.
        let after = t + ms(500);
        d.input(Input::LetGo, after);
        assert_eq!(d.step(&sim(), after + ms(10)), Some(Command::ZERO));
        assert_eq!(d.step(&sim(), after + ms(600)), None);
    }

    #[test]
    fn a_quiet_browser_counts_as_let_go_after_200_ms() {
        let t = Instant::now();
        let mut d = tab();
        d.step(&sim(), t);
        d.input(Input::Press(Press::SpeedUp), t);
        hold(&mut d, &sim(), t, 4).expect("driving");
        // The last heartbeat at 150 ms; still held at 340, let go at 360.
        assert!(d.step(&sim(), t + ms(340)).is_some_and(|c| c.speed > 0.0));
        assert_eq!(d.step(&sim(), t + ms(360)), Some(Command::ZERO));
        assert!(!d.view().driving);
    }

    #[test]
    fn the_real_car_and_an_unannounced_source_are_off() {
        let t = Instant::now();
        for kind in [Kind::Real, Kind::Unknown, Kind::Replay] {
            let mut d = tab();
            let seen = Seen { kind, ..sim() };
            d.step(&seen, t);
            d.input(Input::Press(Press::SpeedUp), t);
            assert_eq!(hold(&mut d, &seen, t, 10), None, "{kind}");
            assert!(!d.view().on, "{kind}");
            assert_eq!(d.view().asked_speed, 0.0, "{kind}: speed buttons off");
        }
        // BENCH drives, as SIM.
        let mut d = tab();
        let bench = Seen {
            kind: Kind::Bench,
            ..sim()
        };
        d.step(&bench, t);
        d.input(Input::Press(Press::SpeedUp), t);
        assert!(hold(&mut d, &bench, t, 4).is_some_and(|c| c.speed > 0.0));
    }

    #[test]
    fn an_estop_and_a_source_change_zero_it_and_need_go_again() {
        let t = Instant::now();
        let mut d = tab();
        d.step(&sim(), t);
        d.input(Input::Press(Press::SpeedUp), t);
        hold(&mut d, &sim(), t, 4).expect("driving");
        let stopped = Seen {
            estop: true,
            ..sim()
        };
        d.input(Input::Go, t + ms(200));
        assert_eq!(d.step(&stopped, t + ms(200)), None);
        assert_eq!(d.view().zeroed.as_deref(), Some("the e-stop"));
        // Cleared elsewhere: GO still held gives nothing until let go and pressed again.
        assert_eq!(hold(&mut d, &sim(), t + ms(250), 2), None);
        assert!(d.view().needs_release);

        let mut d = tab();
        d.step(&sim(), t);
        d.input(Input::Press(Press::SpeedUp), t);
        hold(&mut d, &sim(), t, 4).expect("driving");
        let bench = Seen {
            kind: Kind::Bench,
            ..sim()
        };
        d.input(Input::Go, t + ms(200));
        assert_eq!(d.step(&bench, t + ms(200)), None);
        assert_eq!(d.view().asked_speed, 0.0);
    }

    #[test]
    fn a_takeover_zeroes_it() {
        let t = Instant::now();
        let mut d = tab();
        d.step(&sim(), t);
        d.input(Input::Press(Press::SpeedUp), t);
        for i in 0..10 {
            let at = t + ms(50 * i);
            d.input(Input::Go, at);
            d.step(&sim(), at);
            // The joystick's zeros through twist_mux.
            d.observe_mux(Command::ZERO, at + ms(5));
        }
        assert!(d.view().zeroed.is_some_and(|z| z.contains("someone else")));
    }

    #[test]
    fn estop_is_taken_once() {
        let t = Instant::now();
        let mut d = tab();
        assert!(d.input(Input::Estop, t));
        assert!(d.take_estop());
        assert!(!d.take_estop());
    }
}
