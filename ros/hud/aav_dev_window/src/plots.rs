//! The PLOTS tab's numbers (28 Nov, what Foxglove's plots showed): each signal's samples
//! over the last [`WINDOW`], kept in a ring. No Bevy, no egui, no ROS, tested.
//!
//! | Plot | Lines | From |
//! |---|---|---|
//! | speed (m/s) | wheels, local EKF, command | `/vehicle/odom`, `/localization/odom/local`, `/control/cmd_vel` (linear.x) |
//! | steering (rad, + left) | command, measured | `/vehicle/steering` (ActuatorState) |

use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

/// How far back the plots go.
pub const WINDOW: Duration = Duration::from_secs(20);
/// The most samples one line keeps: 20 s at 100 Hz. A faster topic loses its oldest.
pub const MAX_SAMPLES: usize = 2_000;

/// One line on a plot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Signal {
    /// The wheels' speed: `/vehicle/odom` twist.linear.x.
    WheelSpeed,
    /// The local EKF's speed: `/localization/odom/local` twist.linear.x.
    EkfSpeed,
    /// The speed asked for: `/control/cmd_vel` linear.x (twist_mux's winner).
    CommandSpeed,
    /// The steering asked for: `/vehicle/steering` command.
    SteeringCommand,
    /// The steering the actuator reached: `/vehicle/steering` measured.
    SteeringMeasured,
}

impl Signal {
    /// Every signal, in the legend's order.
    pub const ALL: [Signal; 5] = [
        Signal::WheelSpeed,
        Signal::EkfSpeed,
        Signal::CommandSpeed,
        Signal::SteeringCommand,
        Signal::SteeringMeasured,
    ];

    /// Its name in the legend.
    pub fn label(self) -> &'static str {
        match self {
            Self::WheelSpeed => "wheels",
            Self::EkfSpeed => "local EKF",
            Self::CommandSpeed => "command",
            Self::SteeringCommand => "command",
            Self::SteeringMeasured => "measured",
        }
    }

    /// Which plot it is on.
    pub fn plot(self) -> Plot {
        match self {
            Self::WheelSpeed | Self::EkfSpeed | Self::CommandSpeed => Plot::Speed,
            Self::SteeringCommand | Self::SteeringMeasured => Plot::Steering,
        }
    }

    fn index(self) -> usize {
        match self {
            Self::WheelSpeed => 0,
            Self::EkfSpeed => 1,
            Self::CommandSpeed => 2,
            Self::SteeringCommand => 3,
            Self::SteeringMeasured => 4,
        }
    }
}

/// The tab's two plots.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plot {
    Speed,
    Steering,
}

impl Plot {
    /// Its title, with its unit.
    pub fn title(self) -> &'static str {
        match self {
            Self::Speed => "SPEED (m/s)",
            Self::Steering => "STEERING (rad, + left)",
        }
    }

    /// Its lines.
    pub fn signals(self) -> impl Iterator<Item = Signal> {
        Signal::ALL.into_iter().filter(move |s| s.plot() == self)
    }
}

/// One line's samples, oldest first, within the window.
#[derive(Clone, Debug, Default)]
pub struct Series {
    samples: VecDeque<(Instant, f64)>,
}

impl Series {
    /// Adds a sample; NaN and infinity (not known, as a backend sends them) are left out.
    pub fn push(&mut self, at: Instant, value: f64) {
        if !value.is_finite() {
            return;
        }
        // A sample older than the newest (two threads' clocks) would bend the line back.
        if self.samples.back().is_some_and(|&(last, _)| at < last) {
            return;
        }
        self.samples.push_back((at, value));
        while self.samples.len() > MAX_SAMPLES {
            self.samples.pop_front();
        }
        self.prune(at);
    }

    /// Drops what is older than the window.
    pub fn prune(&mut self, now: Instant) {
        while self
            .samples
            .front()
            .is_some_and(|&(at, _)| now.saturating_duration_since(at) > WINDOW)
        {
            self.samples.pop_front();
        }
    }

    /// The samples as plot points: x seconds before `now` (negative, 0 is now), y the value.
    pub fn points(&self, now: Instant) -> Vec<[f64; 2]> {
        self.samples
            .iter()
            .filter(|&&(at, _)| now.saturating_duration_since(at) <= WINDOW)
            .map(|&(at, value)| {
                let ago = now.saturating_duration_since(at).as_secs_f64();
                [-ago, value]
            })
            .collect()
    }

    /// The newest value, if any.
    pub fn newest(&self) -> Option<f64> {
        self.samples.back().map(|&(_, v)| v)
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }
}

/// Every signal's line.
#[derive(Clone, Debug, Default)]
pub struct Plots {
    series: [Series; Signal::ALL.len()],
}

impl Plots {
    pub fn push(&mut self, signal: Signal, at: Instant, value: f64) {
        self.series[signal.index()].push(at, value);
    }

    pub fn series(&self, signal: Signal) -> &Series {
        &self.series[signal.index()]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sample_is_plotted_seconds_before_now() {
        let start = Instant::now();
        let mut s = Series::default();
        s.push(start, 1.0);
        s.push(start + Duration::from_secs(2), 2.0);
        let points = s.points(start + Duration::from_secs(3));
        assert_eq!(points, vec![[-3.0, 1.0], [-1.0, 2.0]]);
        assert_eq!(s.newest(), Some(2.0));
    }

    #[test]
    fn samples_older_than_the_window_go() {
        let start = Instant::now();
        let mut s = Series::default();
        s.push(start, 1.0);
        s.push(start + WINDOW + Duration::from_secs(1), 2.0);
        assert_eq!(s.len(), 1);
        // Pruned by time alone, with no new sample.
        s.prune(start + 3 * WINDOW);
        assert!(s.is_empty());
    }

    #[test]
    fn the_window_hides_old_samples_before_they_are_pruned() {
        let start = Instant::now();
        let mut s = Series::default();
        s.push(start, 1.0);
        assert!(s.points(start + WINDOW + Duration::from_secs(1)).is_empty());
    }

    #[test]
    fn not_known_is_left_out() {
        let start = Instant::now();
        let mut s = Series::default();
        s.push(start, f64::NAN);
        s.push(start, f64::INFINITY);
        assert!(s.is_empty());
    }

    #[test]
    fn a_line_never_goes_back_in_time() {
        let start = Instant::now();
        let mut s = Series::default();
        s.push(start + Duration::from_secs(1), 1.0);
        s.push(start, 2.0);
        assert_eq!(s.len(), 1);
    }

    #[test]
    fn a_fast_topic_keeps_only_the_newest_samples() {
        let start = Instant::now();
        let mut s = Series::default();
        for i in 0..(MAX_SAMPLES + 10) {
            s.push(start + Duration::from_millis(i as u64), i as f64);
        }
        assert_eq!(s.len(), MAX_SAMPLES);
        assert_eq!(s.points(start + Duration::from_secs(5))[0][1], 10.0);
    }

    #[test]
    fn each_signal_has_its_own_line_and_plot() {
        let now = Instant::now();
        let mut plots = Plots::default();
        plots.push(Signal::CommandSpeed, now, 1.5);
        assert_eq!(plots.series(Signal::CommandSpeed).newest(), Some(1.5));
        assert!(plots.series(Signal::WheelSpeed).is_empty());
        assert_eq!(Plot::Speed.signals().count(), 3);
        assert_eq!(Plot::Steering.signals().count(), 2);
    }
}
