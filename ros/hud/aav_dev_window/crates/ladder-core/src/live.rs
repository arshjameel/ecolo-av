//! A `ladder all --sim` session as it runs: `<session>/status.yaml`, which
//! `tools/ladder.py` writes (whole, atomically) and prints in its `--json` as `live`.
//! The window reads it from there, so a session started in a terminal shows too.

use std::fmt;

use serde::Deserialize;

/// Where the session is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LiveState {
    /// Finding or opening the one simulator.
    Starting,
    /// A rung runs, or its car is being put at its start.
    Running,
    /// Every rung had its turn; the session's report is written.
    Done,
    /// Ctrl-C, or Stop: the rung that ran was not recorded.
    Stopped,
    /// Nothing ran: no simulator could be used (its reason is `where`).
    Refused,
    /// The tool's process is gone and it never said it ended.
    Lost,
}

impl LiveState {
    /// Still going: the window greys "Run all" and says what runs.
    #[must_use]
    pub fn is_going(self) -> bool {
        matches!(self, Self::Starting | Self::Running)
    }

    /// The word on the screen.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Starting => "STARTING",
            Self::Running => "RUNNING",
            Self::Done => "DONE",
            Self::Stopped => "STOPPED",
            Self::Refused => "REFUSED",
            Self::Lost => "LOST",
        }
    }
}

/// The rung that runs now.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
pub struct LiveRung {
    pub number: String,
    pub id: String,
    pub title: String,
}

/// One rung's line in the session: what happened to it so far.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct LiveLine {
    pub number: String,
    pub id: String,
    pub title: String,
    /// `pass`, `fail`, `not run`, `shut`, `stopped`, `not built yet`.
    pub state: String,
    #[serde(default)]
    pub why: String,
    #[serde(default)]
    pub seconds: f64,
    /// Its answer's verdict (`PASS`, `FAIL`, `NOT FINISHED`...), or empty.
    #[serde(default)]
    pub verdict: String,
    /// Where the car was put first, in words; or empty.
    #[serde(default)]
    pub placed: String,
    /// The run's report page, or empty.
    #[serde(default)]
    pub report_file: String,
    /// The computer was busy during it (`tools/load_watch.py`).
    #[serde(default)]
    pub under_load: bool,
    /// Its highest 1-minute load, or `None`: not watched.
    #[serde(default)]
    pub load_peak: Option<f64>,
}

impl fmt::Display for LiveLine {
    /// `2  speed up: FAIL (its answer: FAIL), 81 s`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}  {}: {}",
            self.number,
            self.title,
            self.state.to_uppercase()
        )?;
        if !self.verdict.is_empty() {
            write!(f, " (its answer: {})", self.verdict)?;
        }
        if self.seconds > 0.0 {
            write!(f, ", {:.0} s", self.seconds)?;
        }
        Ok(())
    }
}

/// The session's status file.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Live {
    /// Its folder: `~/aav-tests/<time>-all-sim`.
    pub session: String,
    pub state: LiveState,
    /// `YYYY-MM-DD HH:MM:SS`.
    #[serde(default)]
    pub started: String,
    /// Which simulator, on which ROS domain; for a refusal, why.
    #[serde(default, rename = "where")]
    pub place: String,
    /// The rung that runs, or `None` between rungs and after.
    #[serde(default)]
    pub rung: Option<LiveRung>,
    /// The step it is on, from its own `=== ... ===` lines; or empty.
    #[serde(default)]
    pub step: String,
    /// The step's newest lines, oldest first.
    #[serde(default)]
    pub lines: Vec<String>,
    /// Every rung so far, bottom first.
    #[serde(default)]
    pub rungs: Vec<LiveLine>,
    /// The session's report page, once it is done.
    #[serde(default)]
    pub report_file: String,
    /// Seconds since the session began, as of its last write (every 5 s while a rung runs).
    #[serde(default)]
    pub seconds: f64,
    /// The load watch's newest look at the rung that runs; `None` between rungs.
    #[serde(default)]
    pub load: Option<LiveLoad>,
    /// The session's highest load so far, or `None`: not watched yet.
    #[serde(default)]
    pub load_peak: Option<f64>,
}

/// The load watch's look at the computer while a rung runs (`tools/load_watch.py`).
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct LiveLoad {
    /// The 1-minute load now.
    pub now: f64,
    /// The rung's highest so far.
    pub peak: f64,
    /// Over this the computer is busy: the start check's limit, its cores.
    pub limit: f64,
    #[serde(default)]
    pub cores: u32,
    /// Another simulator seen on another ROS domain, a line each.
    #[serde(default)]
    pub others: Vec<String>,
    /// Busy at some point during the rung: the peak over the limit, or another simulator.
    pub busy: bool,
}

impl LiveLoad {
    /// The status bar's words: `load OK (3.1)`, or `BUSY: load peaked at 25.0, over 16`.
    #[must_use]
    pub fn words(&self) -> String {
        if !self.busy {
            format!("load OK ({:.1})", self.now)
        } else if self.peak > self.limit {
            format!(
                "BUSY: load peaked at {:.1}, over {:.0}",
                self.peak, self.limit
            )
        } else {
            "BUSY: another simulator runs here".into()
        }
    }
}

impl Live {
    /// One line for the top of the panel: what the session is doing.
    #[must_use]
    pub fn headline(&self) -> String {
        let doing = match (&self.rung, self.state) {
            (Some(rung), LiveState::Running) => {
                let step = if self.step.is_empty() {
                    String::new()
                } else {
                    format!(": {}", self.step)
                };
                format!("rung {} ({}){step}", rung.number, rung.title)
            }
            (_, LiveState::Done) => "every rung had its turn".into(),
            (_, LiveState::Stopped) => "stopped: the rung that ran was not recorded".into(),
            (_, LiveState::Lost) => "its process is gone, and it never said it ended".into(),
            (_, LiveState::Refused) => "nothing ran".into(),
            _ => "finding the simulator".into(),
        };
        format!("{} {}, {}", self.state.word(), self.started, doing)
    }

    /// The rungs that have had their turn, for the panel's list; a rung not built yet
    /// is left out (it never runs: the session's report lists it).
    pub fn answered(&self) -> impl Iterator<Item = &LiveLine> {
        self.rungs.iter().filter(|line| {
            !line.state.starts_with("not built")
                && (line.state != "not run" || !line.why.is_empty())
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What `tools/ladder.py` writes while rung 2 runs (the shape of its `Live`).
    const RUNNING: &str = r#"{"what": "pixi run ladder all --sim",
        "session": "/home/x/aav-tests/2026-11-28-220000-all-sim", "pid": 4242,
        "started": "2026-11-28 22:00:00", "state": "running",
        "where": "the simulator this session opened (ROS domain 147, its picture on screen): every rung in it",
        "rung": {"number": "2", "id": "speed", "title": "On the ground: speed up, slow down"},
        "step": "Step 1: speed-up (4.1)", "lines": ["=== Step 1: speed-up (4.1) ===", "3.0 m/s"],
        "rungs": [
          {"number": "1", "id": "stands", "title": "On stands", "state": "pass", "why": "",
           "seconds": 201.5, "report": "/r1", "report_file": "/r1/rung-1-report.html",
           "verdict": "PASS", "placed": "already at the start"},
          {"number": "2", "id": "speed", "title": "speed up", "state": "not run", "why": "",
           "seconds": 0.0, "report": "", "report_file": "", "verdict": "", "placed": ""},
          {"number": "5", "id": "painted", "title": "painted", "state": "not built yet",
           "why": "a ghost object only", "seconds": 0.0}],
        "report_file": "", "placed": ""}"#;

    #[test]
    fn the_tools_status_reads_and_says_what_runs() -> Result<(), serde_json::Error> {
        let live: Live = serde_json::from_str(RUNNING)?;
        assert!(live.state.is_going());
        assert!(live.place.contains("ROS domain 147"));
        assert_eq!(
            live.headline(),
            "RUNNING 2026-11-28 22:00:00, rung 2 (On the ground: speed up, slow down): \
             Step 1: speed-up (4.1)"
        );
        let answered: Vec<_> = live.answered().map(ToString::to_string).collect();
        assert_eq!(answered, ["1  On stands: PASS (its answer: PASS), 202 s"]);
        Ok(())
    }

    #[test]
    fn an_ended_session_is_not_going() -> Result<(), serde_json::Error> {
        for (word, going) in [
            ("done", false),
            ("stopped", false),
            ("lost", false),
            ("refused", false),
            ("starting", true),
        ] {
            let live: Live =
                serde_json::from_str(&format!(r#"{{"session": "/s", "state": "{word}"}}"#))?;
            assert_eq!(live.state.is_going(), going, "{word}");
            assert!(live.headline().starts_with(live.state.word()));
        }
        Ok(())
    }
}
