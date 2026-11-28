//! The EVENTS tab (28 Nov, what Foxglove's state timeline showed): each time a safety or
//! driving state changes, one line, newest first, coloured by its level. No Bevy, no
//! egui, no ROS, tested.
//!
//! | Channel | From | A change is |
//! |---|---|---|
//! | watchdog lock | `/safety/sensor_watchdog/lock` (Bool) | LOCKED or free |
//! | output mux | `/safety/output_mux/state` (String) | its line: OPEN, WAIT or STOP and why |
//! | sensor mux | `/system/sensor_mux/state` (SourceCheck) | ok, or not and the first problem |
//! | e-stop | `/vehicle/status` estop_active | ON or off |
//! | behaviour | `/drivers/nav/behaviour/state` (DiagnosticStatus) | its state and reason |
//! | command mux | `/control/command_mux/state` (DiagnosticStatus) | who drives |

use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

use crate::feed::Level;

/// The most lines kept: older ones go.
pub const MAX_EVENTS: usize = 300;

/// What changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Channel {
    WatchdogLock,
    OutputMux,
    SensorMux,
    Estop,
    Behaviour,
    CommandMux,
}

impl Channel {
    /// Every channel, in the legend's order.
    pub const ALL: [Channel; 6] = [
        Channel::WatchdogLock,
        Channel::OutputMux,
        Channel::SensorMux,
        Channel::Estop,
        Channel::Behaviour,
        Channel::CommandMux,
    ];

    /// Its name on each line.
    pub fn label(self) -> &'static str {
        match self {
            Self::WatchdogLock => "watchdog lock",
            Self::OutputMux => "output mux",
            Self::SensorMux => "sensor mux",
            Self::Estop => "e-stop",
            Self::Behaviour => "behaviour",
            Self::CommandMux => "command mux",
        }
    }

    fn index(self) -> usize {
        match self {
            Self::WatchdogLock => 0,
            Self::OutputMux => 1,
            Self::SensorMux => 2,
            Self::Estop => 3,
            Self::Behaviour => 4,
            Self::CommandMux => 5,
        }
    }
}

/// One change.
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    pub at: Instant,
    pub channel: Channel,
    pub level: Level,
    pub words: String,
}

/// Each channel's newest words, and the changes.
#[derive(Clone, Debug)]
pub struct Events {
    start: Instant,
    last: [Option<String>; Channel::ALL.len()],
    history: VecDeque<Event>,
}

impl Default for Events {
    fn default() -> Self {
        Self::new(Instant::now())
    }
}

impl Events {
    /// Times are shown from `start`: the window's.
    pub fn new(start: Instant) -> Self {
        Self {
            start,
            last: Default::default(),
            history: VecDeque::new(),
        }
    }

    /// A state heard: a line if its words differ from the channel's last (the first one
    /// heard too). Returns whether it was a change.
    pub fn observe(&mut self, channel: Channel, level: Level, words: &str, now: Instant) -> bool {
        let last = &mut self.last[channel.index()];
        if last.as_deref() == Some(words) {
            return false;
        }
        *last = Some(words.to_owned());
        self.history.push_back(Event {
            at: now,
            channel,
            level,
            words: words.to_owned(),
        });
        while self.history.len() > MAX_EVENTS {
            self.history.pop_front();
        }
        true
    }

    /// Every change, newest first.
    pub fn newest_first(&self) -> impl Iterator<Item = &Event> {
        self.history.iter().rev()
    }

    /// A line's time: seconds since the window started.
    pub fn since_start(&self, event: &Event) -> Duration {
        event.at.saturating_duration_since(self.start)
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.history.len()
    }

    pub fn is_empty(&self) -> bool {
        self.history.is_empty()
    }
}

/// The output mux's level, by its first word: OPEN, WAIT or STOP.
pub fn output_mux_level(line: &str) -> Level {
    match line.split_whitespace().next() {
        Some("OPEN") => Level::Info,
        Some("STOP") => Level::Error,
        _ => Level::Warn,
    }
}

/// The watchdog lock's words and level.
pub fn lock_words(locked: bool) -> (Level, &'static str) {
    if locked {
        (Level::Error, "LOCKED: holds navigation and the AI")
    } else {
        (Level::Info, "free")
    }
}

/// The e-stop's words and level.
pub fn estop_words(on: bool) -> (Level, &'static str) {
    if on {
        (Level::Error, "ON")
    } else {
        (Level::Info, "off")
    }
}

/// The sensor mux's words and level: ok, or the first problem (certain), else the first
/// doubt.
pub fn sensor_mux_words(ok: bool, problems: &[String], doubts: &[String]) -> (Level, String) {
    if ok {
        return (Level::Info, "ok".to_owned());
    }
    match (problems.first(), doubts.first()) {
        (Some(p), _) => (Level::Error, format!("NOT OK: {p}")),
        (None, Some(d)) => (Level::Warn, format!("doubt: {d}")),
        (None, None) => (Level::Warn, "not ok".to_owned()),
    }
}

/// A DiagnosticStatus level (0 OK, 1 WARN, 2 ERROR, 3 STALE) as a line's level.
#[cfg_attr(not(feature = "ros"), allow(dead_code))]
pub fn diagnostic_level(level: u8) -> Level {
    match level {
        0 => Level::Info,
        1 => Level::Warn,
        _ => Level::Error,
    }
}

/// Behaviour's words: its state and reason values (`DRIVE`, `STOPPED (sign)`), which
/// change only when it does; its message (with metres left) as a fall-back.
pub fn behaviour_words(state: Option<&str>, reason: Option<&str>, message: &str) -> String {
    match (state, reason) {
        (Some(s), Some(r)) if !r.is_empty() && r != "none" => format!("{s} ({r})"),
        (Some(s), _) => s.to_owned(),
        (None, _) => message.to_owned(),
    }
}

/// The command mux's level: WARN when nobody drives.
pub fn command_mux_level(line: &str) -> Level {
    if line.starts_with("nobody") {
        Level::Warn
    } else {
        Level::Info
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_change_makes_a_line() {
        let start = Instant::now();
        let mut events = Events::new(start);
        assert!(events.observe(Channel::OutputMux, Level::Info, "OPEN - sim", start));
        assert!(!events.observe(Channel::OutputMux, Level::Info, "OPEN - sim", start));
        assert!(events.observe(Channel::OutputMux, Level::Error, "STOP - why", start));
        assert_eq!(events.len(), 2);
    }

    #[test]
    fn each_channel_is_its_own() {
        let now = Instant::now();
        let mut events = Events::new(now);
        assert!(events.observe(Channel::Estop, Level::Info, "off", now));
        assert!(events.observe(Channel::WatchdogLock, Level::Info, "off", now));
    }

    #[test]
    fn the_newest_comes_first_with_its_time() {
        let start = Instant::now();
        let mut events = Events::new(start);
        events.observe(Channel::Estop, Level::Info, "off", start);
        let later = start + Duration::from_secs(3);
        events.observe(Channel::Estop, Level::Error, "ON", later);
        let newest = events.newest_first().next().expect("a line");
        assert_eq!(newest.words, "ON");
        assert_eq!(events.since_start(newest), Duration::from_secs(3));
    }

    #[test]
    fn the_history_is_capped() {
        let now = Instant::now();
        let mut events = Events::new(now);
        for i in 0..(MAX_EVENTS + 5) {
            events.observe(Channel::Behaviour, Level::Info, &i.to_string(), now);
        }
        assert_eq!(events.len(), MAX_EVENTS);
        assert_eq!(
            events.newest_first().last().map(|e| e.words.as_str()),
            Some("5")
        );
    }

    #[test]
    fn levels_come_from_what_the_states_say() {
        assert_eq!(output_mux_level("OPEN - sim"), Level::Info);
        assert_eq!(output_mux_level("WAIT - settling"), Level::Warn);
        assert_eq!(
            output_mux_level("STOP - target car needs REAL"),
            Level::Error
        );
        assert_eq!(lock_words(true).0, Level::Error);
        assert_eq!(estop_words(false), (Level::Info, "off"));
        assert_eq!(command_mux_level("nobody; held: nav"), Level::Warn);
        assert_eq!(command_mux_level("keyboard (90)"), Level::Info);
        assert_eq!(diagnostic_level(1), Level::Warn);
        assert_eq!(diagnostic_level(3), Level::Error);
    }

    #[test]
    fn the_sensor_mux_says_its_first_problem() {
        assert_eq!(sensor_mux_words(true, &[], &[]), (Level::Info, "ok".into()));
        let (level, words) = sensor_mux_words(false, &["gps is SIM".into()], &["x".into()]);
        assert_eq!(level, Level::Error);
        assert!(words.contains("gps is SIM"));
        assert_eq!(sensor_mux_words(false, &[], &["two".into()]).0, Level::Warn);
    }

    #[test]
    fn behaviour_is_its_state_and_reason() {
        assert_eq!(
            behaviour_words(Some("STOPPED"), Some("sign"), "x"),
            "STOPPED (sign)"
        );
        assert_eq!(behaviour_words(Some("DRIVE"), Some(""), "x"), "DRIVE");
        assert_eq!(
            behaviour_words(None, None, "DRIVE - clear"),
            "DRIVE - clear"
        );
    }
}
