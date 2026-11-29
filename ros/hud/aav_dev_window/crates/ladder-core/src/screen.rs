//! The tests screen's layout, without egui (Ben, 29 Nov: "Here are all the main tests and
//! highlight the one running; the middle text area just has the sub tests and again
//! highlight the one it's on").
//!
//! ```text
//! [ Run all ]  Rung 3 running · 3 of 5 · 4 min · load OK      the status line
//! THE RUNGS        ITS STEPS          THE ONE YOU PICKED
//! (pass) 1 ...     (pass) 1 speed up  its graph, 2-3 short lines
//! (now)  3 ...     (now)  2 hold
//! 5 6 8 9 S: not built yet
//! messages
//! ```
//!
//! Every rung and step has a [`Mark`]: a shape and colour on screen, and a word. The rungs
//! go in number order, 1 at the top; the steps are numbered 1, 2, 3 on the screen (their
//! testing plan's card number, `4.27`, is in the hover).

use crate::{
    ladder::{Ladder, Rung, SingleTest, State},
    live::LiveState,
    report::{Report, Status},
    session::Session,
};

/// What a rung or a step shows: one icon each, never colour alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mark {
    Pass,
    Fail,
    /// A fail while the computer was busy (`tools/load_watch.py`): amber, not red.
    Busy,
    /// Running now.
    Running,
    /// A step this run has already done; its result comes with the answer.
    Done,
    NotRun,
    /// Not open yet: a rung under it has not passed.
    Shut,
    NotBuilt,
}

impl Mark {
    /// The word beside the icon (or in its hover).
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::Fail => "FAIL",
            Self::Busy => "FAIL, the computer was busy",
            Self::Running => "running now",
            Self::Done => "done, its result comes at the end",
            Self::NotRun => "not run",
            Self::Shut => "shut: a rung under it has not passed",
            Self::NotBuilt => "not built yet",
        }
    }

    /// A result's mark from the tool's words: `Step 4 (wheel-steps): PASS.`.
    #[must_use]
    pub fn of_words(words: &str) -> Self {
        if words.contains("FAIL") {
            Self::Fail
        } else if words.contains("PASS") {
            Self::Pass
        } else {
            Self::NotRun
        }
    }
}

impl From<Status> for Mark {
    fn from(status: Status) -> Self {
        match status {
            Status::Pass => Self::Pass,
            Status::Fail => Self::Fail,
            Status::Skipped | Status::NotRun => Self::NotRun,
        }
    }
}

/// A rung's mark in the simulator: running, or its newest result.
#[must_use]
pub fn rung_mark(rung: &Rung, running: bool) -> Mark {
    if running {
        return Mark::Running;
    }
    let side = &rung.sim;
    match side.state {
        State::Pass => Mark::Pass,
        State::Fail if side.under_load => Mark::Busy,
        State::Fail => Mark::Fail,
        State::NotRun if side.is_shut() => Mark::Shut,
        State::NotRun => Mark::NotRun,
        State::NotBuilt => Mark::NotBuilt,
    }
}

/// The car's mark beside it, only when the car has a result.
#[must_use]
pub fn car_mark(rung: &Rung) -> Option<Mark> {
    match rung.car.state {
        State::Pass => Some(Mark::Pass),
        State::Fail if rung.car.under_load => Some(Mark::Busy),
        State::Fail => Some(Mark::Fail),
        State::NotRun | State::NotBuilt => None,
    }
}

impl Ladder {
    /// The rungs that are built, in number order: 1 at the top of the screen.
    pub fn in_order(&self) -> impl Iterator<Item = &Rung> {
        self.rungs.iter().filter(|r| r.built)
    }

    /// The rungs not built yet, which the screen folds into one grey row.
    pub fn not_built(&self) -> impl Iterator<Item = &Rung> {
        self.rungs.iter().filter(|r| !r.built)
    }

    /// Which of the built rungs it is, and how many there are: `(3, 5)`.
    #[must_use]
    pub fn place_of(&self, id: &str) -> Option<(usize, usize)> {
        let index = self.in_order().position(|r| r.id == id)?;
        Some((index + 1, self.in_order().count()))
    }
}

/// A title's first part, for a short row: `On stands: accelerate, brake, turn` is
/// `On stands`; `hold a speed: 1 m/s for 30 s` is `hold a speed`; `the preflight
/// (actuator-test preflight --stands)` is `the preflight`.
#[must_use]
pub fn short(title: &str) -> &str {
    let cut = title
        .find(':')
        .into_iter()
        .chain(title.find(" ("))
        .min()
        .unwrap_or(title.len());
    title[..cut].trim()
}

/// The test a run's step line is on: `Step 3b: steering rate (3.11)` is test `3b`;
/// `Step 1: speed-up (4.1)` is test `4.1`. Its number first, then its name.
#[must_use]
pub fn test_of<'a>(rung: &'a Rung, line: &str) -> Option<&'a SingleTest> {
    let numbered = |test: &&SingleTest| {
        let number = &test.number;
        line.starts_with(&format!("Step {number}:")) || line.contains(&format!("({number})"))
    };
    rung.tests.iter().find(numbered).or_else(|| {
        rung.tests.iter().find(|test| {
            line.split(|c: char| !(c.is_alphanumeric() || c == '-'))
                .any(|word| word == test.name)
        })
    })
}

/// The tool's words on a result with each step called by its name, as the middle column
/// shows it, not by its testing plan's number (Ben, 29 Nov: "The number of the tests
/// doesn't make sense"): `Step 4 (wheel-steps): PASS.` is `throttle on free wheels: PASS.`.
#[must_use]
pub fn named_steps(rung: &Rung, words: &str) -> String {
    rung.tests.iter().fold(words.to_owned(), |words, test| {
        words.replace(
            &format!("Step {} ({})", test.number, test.name),
            short(&test.title),
        )
    })
}

/// A long line's first part, up to its first `;`: the rest is for the hover.
#[must_use]
pub fn first_part(words: &str) -> &str {
    words.split(';').next().unwrap_or(words).trim()
}

/// One row of the middle column.
#[derive(Debug, Clone, PartialEq)]
pub struct StepItem<'a> {
    /// 1, 2, 3 down the column.
    pub index: usize,
    pub test: &'a SingleTest,
    pub mark: Mark,
    /// The one running now.
    pub now: bool,
}

/// A rung's steps: each with its mark from the newest run (`report`), or, while the rung
/// runs, done above the one running and not run below it.
#[must_use]
pub fn steps<'a>(rung: &'a Rung, report: Option<&Report>, now: Option<&str>) -> Vec<StepItem<'a>> {
    let running = now.and_then(|name| rung.tests.iter().position(|t| t.name == name));
    rung.tests
        .iter()
        .enumerate()
        .map(|(i, test)| {
            let mark = match running {
                Some(at) if i < at => Mark::Done,
                Some(at) if i == at => Mark::Running,
                Some(_) => Mark::NotRun,
                None => report
                    .and_then(|r| r.step(&test.name))
                    .map_or(Mark::NotRun, |step| step.status.into()),
            };
            StepItem {
                index: i + 1,
                test,
                mark,
                now: running == Some(i),
            }
        })
        .collect()
}

/// Seconds as the status line says them: `40 s`, `4 min`, `1 h 05 min`.
#[must_use]
pub fn duration(seconds: f64) -> String {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let whole = seconds.max(0.0).round() as u64;
    match whole {
        0..=59 => format!("{whole} s"),
        60..=3599 => format!("{} min", whole / 60),
        _ => format!("{} h {:02} min", whole / 3600, whole / 60 % 60),
    }
}

/// The top line: where we are.
#[derive(Debug, Clone, PartialEq)]
pub struct StatusLine {
    pub mark: Mark,
    pub words: String,
    /// The load's words and whether it is busy; `None`: not watched now.
    pub load: Option<(String, bool)>,
}

/// What the top line says: the rung that runs (`Rung 3 running · 3 of 5 · 4 min`), how the
/// last session ended, or that nothing runs.
#[must_use]
pub fn status_line(session: &Session) -> StatusLine {
    let ladder = session.ladder();
    let live = session.live();
    if let Some(now) = session.now_running() {
        let mut words = format!("Rung {} running", number_of(ladder, now.rung));
        if let Some((at, of)) = ladder.and_then(|l| l.place_of(now.rung)) {
            if live.is_some_and(|l| l.state.is_going()) {
                words.push_str(&format!(" · {at} of {of}"));
            }
        }
        if let Some(step) = now.step_title {
            words.push_str(&format!(" · {step}"));
        }
        let load = live.filter(|l| l.state.is_going());
        if let Some(live) = load.filter(|l| l.seconds > 0.0) {
            words.push_str(&format!(" · {}", duration(live.seconds)));
        }
        return StatusLine {
            mark: Mark::Running,
            words,
            load: load
                .and_then(|l| l.load.as_ref())
                .map(|l| (l.words(), l.busy)),
        };
    }
    if let Some(live) = live {
        let rungs: Vec<_> = live.answered().collect();
        let count = |state: &str, busy: bool| {
            rungs
                .iter()
                .filter(|l| l.state == state && l.under_load == busy)
                .count()
        };
        let (pass, fail, busy) = (
            count("pass", false) + count("pass", true),
            count("fail", false),
            count("fail", true),
        );
        let (mark, said) = match live.state {
            LiveState::Starting => (Mark::Running, "Run all: finding the simulator".to_owned()),
            LiveState::Running => (Mark::Running, "Run all: between rungs".to_owned()),
            LiveState::Done if fail > 0 => (Mark::Fail, "Run all: done".to_owned()),
            LiveState::Done if busy > 0 => (Mark::Busy, "Run all: done".to_owned()),
            LiveState::Done => (Mark::Pass, "Run all: done".to_owned()),
            LiveState::Stopped => (Mark::NotRun, "Run all: stopped".to_owned()),
            LiveState::Refused => (Mark::Fail, "Run all: refused, nothing ran".to_owned()),
            LiveState::Lost => (Mark::Fail, "Run all: its process is gone".to_owned()),
        };
        let mut words = format!("{said} · {pass} passed, {fail} failed");
        if busy > 0 {
            words.push_str(&format!(", {busy} failed on a busy computer"));
        }
        if live.seconds > 0.0 {
            words.push_str(&format!(" · {}", duration(live.seconds)));
        }
        if let Some(peak) = live.load_peak {
            words.push_str(&format!(" · load peak {peak:.1}"));
        }
        return StatusLine {
            mark,
            words,
            load: None,
        };
    }
    StatusLine {
        mark: Mark::NotRun,
        words: "Nothing is running".into(),
        load: None,
    }
}

fn number_of<'a>(ladder: Option<&'a Ladder>, id: &'a str) -> &'a str {
    ladder
        .and_then(|l| l.rung(id))
        .map_or(id, |r| r.number.as_str())
}

#[cfg(test)]
mod tests {
    use std::time::Instant;

    use super::*;
    use crate::{pretend, session::Source};

    #[test]
    fn the_rungs_go_in_number_order_one_at_the_top_and_not_built_ones_fold() {
        let ladder = pretend::ladder();
        let listed: Vec<_> = ladder.in_order().map(|r| r.number.as_str()).collect();
        assert_eq!(listed, ["1", "2", "3", "4", "7"]);
        let folded: Vec<_> = ladder.not_built().map(|r| r.number.as_str()).collect();
        assert_eq!(folded, ["5", "6", "8", "9", "S"]);
        assert_eq!(ladder.place_of("things"), Some((5, 5)));
        assert_eq!(ladder.place_of("painted"), None);
    }

    #[test]
    fn each_rung_has_its_mark_and_a_busy_fail_is_not_a_plain_fail() {
        let ladder = pretend::ladder();
        let mark = |id: &str| rung_mark(ladder.rung(id).expect("a rung"), false);
        assert_eq!(mark("stands"), Mark::Pass);
        assert_eq!(mark("things"), Mark::Busy);
        assert_eq!(mark("painted"), Mark::NotBuilt);
        assert_eq!(rung_mark(&ladder.rungs[2], true), Mark::Running);
        let mut rung = ladder.rung("things").expect("rung 7").clone();
        rung.sim.under_load = false;
        assert_eq!(rung_mark(&rung, false), Mark::Fail);
    }

    #[test]
    fn short_titles() {
        assert_eq!(short("On stands: accelerate, brake, turn"), "On stands");
        assert_eq!(
            short("hold a speed: 1 m/s for 30 s, then 2 m/s"),
            "hold a speed"
        );
        assert_eq!(
            short("the preflight (actuator-test preflight --stands)"),
            "the preflight"
        );
        assert_eq!(
            short("Navigate, an empty costmap"),
            "Navigate, an empty costmap"
        );
    }

    #[test]
    fn a_step_line_names_its_test_by_number_or_name() {
        let ladder = pretend::ladder();
        let stands = ladder.rung("stands").expect("rung 1");
        let speed = ladder.rung("speed").expect("rung 2");
        let name = |rung, line| test_of(rung, line).map(|t| t.name.as_str());
        assert_eq!(
            name(stands, "Step 3b: steering rate (3.11)"),
            Some("steer-rate")
        );
        assert_eq!(name(speed, "Step 1: speed-up (4.1)"), Some("speed-up"));
        assert_eq!(name(speed, "Step 2: brake (4.3)"), Some("brake"));
        assert_eq!(name(speed, "Pass 2: hall-brake, facing there"), None);
    }

    #[test]
    fn while_a_rung_runs_its_steps_are_done_running_and_not_run() {
        let ladder = pretend::ladder();
        let stands = ladder.rung("stands").expect("rung 1");
        let items = steps(stands, None, Some("steer-rate"));
        let marks: Vec<_> = items.iter().take(6).map(|s| s.mark).collect();
        use Mark::{Done, NotRun, Running};
        assert_eq!(marks, [Done, Done, Done, Running, NotRun, NotRun]);
        assert_eq!(items[3].index, 4);
        assert!(items[3].now && !items[2].now);
        // Not running: the newest run's own results.
        let report = pretend::report("stands");
        let items = steps(stands, report.as_ref(), None);
        assert!(items.iter().all(|s| !s.now));
        assert_eq!(items[0].mark, Mark::Pass);
    }

    #[test]
    fn a_result_calls_each_step_by_its_name_not_its_plan_number() {
        let ladder = pretend::ladder();
        let stands = ladder.rung("stands").expect("rung 1");
        assert_eq!(
            named_steps(stands, "Step 4 (wheel-steps): PASS."),
            "throttle on free wheels: PASS."
        );
        assert_eq!(
            named_steps(
                stands,
                "Step 3a (steer-sweep): PASS. Step 3b (steer-rate): FAIL."
            ),
            "steering sweep: PASS. steering rate: FAIL."
        );
        assert_eq!(
            first_part("still 0.33 s (limit 2 s); stopped by"),
            "still 0.33 s (limit 2 s)"
        );
        assert_eq!(first_part("one part"), "one part");
    }

    #[test]
    fn durations_read_as_words() {
        assert_eq!(duration(40.2), "40 s");
        assert_eq!(duration(260.0), "4 min");
        assert_eq!(duration(3900.0), "1 h 05 min");
    }

    #[test]
    fn the_pretend_status_line_says_which_rung_of_how_many_its_step_time_and_load() {
        let mut session = Session::new(Source::Pretend);
        session.tick(Instant::now());
        let line = status_line(&session);
        assert_eq!(line.mark, Mark::Running);
        assert_eq!(line.words, "Rung 3 running · 3 of 5 · hold a speed · 4 min");
        assert_eq!(line.load, Some(("load OK (3.1)".to_owned(), false)));
    }

    #[test]
    fn words_say_their_mark() {
        assert_eq!(Mark::of_words("Step 4 (wheel-steps): PASS."), Mark::Pass);
        assert_eq!(Mark::of_words("Step 2 (brake): FAIL."), Mark::Fail);
        assert_eq!(Mark::of_words("shown, not judged"), Mark::NotRun);
        assert_eq!(Mark::from(Status::Skipped), Mark::NotRun);
    }
}
