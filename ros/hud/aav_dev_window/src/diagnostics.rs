//! The DIAGNOSTICS tab (28 Nov, what Foxglove's diagnostics panel showed): every status
//! heard on `/diagnostics`, by name, newest of each. No Bevy, no egui, no ROS, tested.
//!
//! Who sends it: twist_mux (each lock), both EKFs, the sensor watchdog (each input, with
//! `rate_hz` and `longest_gap_s`), the camera streams, localization_health.

use std::{
    collections::BTreeMap,
    time::{Duration, Instant},
};

/// A status not heard for this long is shown STALE: they come once a second.
pub const STALE_AFTER: Duration = Duration::from_secs(3);
/// The values shown first, when a status has them: the watchdog's rate and longest gap.
pub const FIRST_VALUES: [&str; 2] = ["rate_hz", "longest_gap_s"];

/// A status's level, as `diagnostic_msgs/DiagnosticStatus` says it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum DiagLevel {
    Ok,
    Warn,
    Error,
    /// Its sender said STALE, or the window hasn't heard it for [`STALE_AFTER`].
    Stale,
}

impl DiagLevel {
    #[cfg_attr(not(feature = "ros"), allow(dead_code))]
    pub fn from_ros(level: u8) -> Self {
        match level {
            0 => Self::Ok,
            1 => Self::Warn,
            2 => Self::Error,
            _ => Self::Stale,
        }
    }

    /// The word in the row's pill.
    pub fn word(self) -> &'static str {
        match self {
            Self::Ok => "OK",
            Self::Warn => "WARN",
            Self::Error => "ERROR",
            Self::Stale => "STALE",
        }
    }
}

/// One status, as sent.
#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    pub name: String,
    pub hardware_id: String,
    pub level: DiagLevel,
    pub message: String,
    pub values: Vec<(String, String)>,
}

impl Status {
    /// Its values for one short line: the rate and longest gap first, then the rest, in
    /// order; at most [`MAX_VALUES`], each cut to [`MAX_VALUE_CHARS`], and how many more.
    /// twist_mux sends twenty long ones: whole, they were too much to read (and drew the
    /// window black).
    pub fn value_words(&self) -> String {
        let first = FIRST_VALUES
            .iter()
            .filter_map(|key| self.values.iter().find(|(k, _)| k == key));
        let rest = self
            .values
            .iter()
            .filter(|(k, _)| !FIRST_VALUES.contains(&k.as_str()));
        let mut words: Vec<String> = first
            .chain(rest)
            .take(MAX_VALUES)
            .map(|(k, v)| cut(&format!("{k} {}", v.trim())))
            .collect();
        if let Some(more) = self.values.len().checked_sub(MAX_VALUES).filter(|&n| n > 0) {
            words.push(format!("+{more} more"));
        }
        words.join(" · ")
    }
}

/// The most values a row shows.
pub const MAX_VALUES: usize = 8;
/// The most characters one value shows.
pub const MAX_VALUE_CHARS: usize = 48;

/// `words` cut to [`MAX_VALUE_CHARS`], with "…" where it was cut.
fn cut(words: &str) -> String {
    match words.char_indices().nth(MAX_VALUE_CHARS) {
        Some((at, _)) => format!("{}…", &words[..at]),
        None => words.to_owned(),
    }
}

/// One row of the tab.
#[derive(Clone, Debug, PartialEq)]
pub struct Row<'a> {
    pub status: &'a Status,
    /// The level shown: STALE once it has gone quiet.
    pub level: DiagLevel,
    pub age: Duration,
}

/// Every status heard, by name.
#[derive(Clone, Debug, Default)]
pub struct Diagnostics {
    statuses: BTreeMap<String, (Status, Instant)>,
}

impl Diagnostics {
    /// One message's statuses.
    pub fn apply(&mut self, statuses: Vec<Status>, now: Instant) {
        for status in statuses {
            self.statuses.insert(status.name.clone(), (status, now));
        }
    }

    /// Each status, by name, with its level now.
    pub fn rows(&self, now: Instant) -> impl Iterator<Item = Row<'_>> {
        self.statuses.values().map(move |(status, heard)| {
            let age = now.saturating_duration_since(*heard);
            let level = if age > STALE_AFTER {
                DiagLevel::Stale
            } else {
                status.level
            };
            Row { status, level, age }
        })
    }

    /// How many at each level, for the tab's top line: OK, WARN, ERROR, STALE.
    pub fn counts(&self, now: Instant) -> [usize; 4] {
        let mut counts = [0; 4];
        for row in self.rows(now) {
            counts[row.level as usize] += 1;
        }
        counts
    }

    pub fn is_empty(&self) -> bool {
        self.statuses.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status(name: &str, level: u8, values: &[(&str, &str)]) -> Status {
        Status {
            name: name.into(),
            hardware_id: String::new(),
            level: DiagLevel::from_ros(level),
            message: "words".into(),
            values: values
                .iter()
                .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
                .collect(),
        }
    }

    #[test]
    fn the_newest_of_each_name_is_kept_in_name_order() {
        let now = Instant::now();
        let mut d = Diagnostics::default();
        d.apply(vec![status("b", 0, &[]), status("a", 1, &[])], now);
        d.apply(vec![status("b", 2, &[])], now);
        let rows: Vec<_> = d
            .rows(now)
            .map(|r| (r.status.name.clone(), r.level))
            .collect();
        assert_eq!(
            rows,
            vec![
                ("a".into(), DiagLevel::Warn),
                ("b".into(), DiagLevel::Error)
            ]
        );
        assert_eq!(d.counts(now), [0, 1, 1, 0]);
    }

    #[test]
    fn a_quiet_status_goes_stale() {
        let now = Instant::now();
        let mut d = Diagnostics::default();
        d.apply(vec![status("gps", 0, &[])], now);
        let later = now + STALE_AFTER + Duration::from_secs(1);
        assert_eq!(
            d.rows(later).next().map(|r| r.level),
            Some(DiagLevel::Stale)
        );
    }

    #[test]
    fn the_rate_and_gap_come_first() {
        let s = status(
            "watchdog: imu",
            0,
            &[
                ("speed_gap", "0.1"),
                ("longest_gap_s", "0.02"),
                ("rate_hz", "200.0"),
            ],
        );
        assert_eq!(
            s.value_words(),
            "rate_hz 200.0 · longest_gap_s 0.02 · speed_gap 0.1"
        );
    }

    #[test]
    fn a_long_status_is_cut_to_one_short_line() {
        let long = " masked (listening to /drivers/keyboard/cmd_vel @ 0.500000s with priority #90)";
        let values: Vec<(String, &str)> = (0..20).map(|i| (format!("topic {i}"), long)).collect();
        let pairs: Vec<(&str, &str)> = values.iter().map(|(k, v)| (k.as_str(), *v)).collect();
        let words = status("twist_mux", 0, &pairs).value_words();
        assert!(words.ends_with("+12 more"), "{words}");
        let first = words.split(" · ").next().expect("a value");
        assert_eq!(first.chars().count(), MAX_VALUE_CHARS + 1);
        assert!(first.starts_with("topic 0 masked") && first.ends_with('…'));
    }

    #[test]
    fn ros_levels_map_to_ours() {
        assert_eq!(DiagLevel::from_ros(0), DiagLevel::Ok);
        assert_eq!(DiagLevel::from_ros(3), DiagLevel::Stale);
        assert_eq!(DiagLevel::Error.word(), "ERROR");
    }
}
