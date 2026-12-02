//! The test ladder's window (`pixi run ladder-window`), without the window: no Bevy, no
//! egui, no ROS.
//!
//! `tools/ladder.py` holds every rule and is the only writer of the progress file. This
//! crate only reads what it prints (`--json`), decides what a cell and a button show, and
//! builds the tool's own commands. Nothing here can start a car test: there is no function
//! that returns one. The one switch that moves anything, the simulated car's jacks
//! ([`jacks`]), asks `tools/jacks.py`, which refuses everything but a simulator.
//!
//! | Module | Holds |
//! |---|---|
//! | [`ladder`] | the tool's JSON as types: [`Ladder`], [`Rung`], [`Side`], [`State`], [`Place`] |
//! | [`show`] | what a cell says, whether the run button is on and why not, the car's side |
//! | [`command`] | the argument lists for `tools/ladder.py`: the table, a run, a record |
//! | [`live`] | a `ladder all --sim` session as it runs: its rung, step, lines, answers |
//! | [`jacks`] | the simulated car on stands or on the ground: `tools/jacks.py`'s commands and answer |
//! | [`answer`] | a rung's answer from one run: the verdict, the graphs and their numbers, the faults |
//! | [`report`] | a session's steps, numbers, graph and fits, as the tool's `session --json` prints them |
//! | [`process`] | the tool as a child: its last lines, stopped by its process group |
//! | [`session`] | the window's state: the ladder read every 2 s, one run at a time, the form; the selection that follows the run |
//! | [`screen`] | the tests screen's layout: each rung's and step's [`Mark`], the rungs in order, the status line |
//! | [`pretend`] | sample data, for `--pretend` |

pub mod answer;
pub mod command;
pub mod jacks;
pub mod ladder;
pub mod live;
pub mod pretend;
pub mod process;
pub mod report;
pub mod research;
pub mod screen;
pub mod session;
pub mod show;

pub use answer::{Answer, AnswerGraph, FaultRow, Faults, Verdict, VerdictState};
pub use command::{Outcome, RecordForm, ToolCommand, Which};
pub use jacks::Jacks;
pub use ladder::{Check, Ladder, ParseError, Place, Rung, Side, SingleTest, State};
pub use live::{Live, LiveLine, LiveLoad, LiveRung, LiveState};
pub use report::{Fit, Graph, Lines, Report, Status, StepRow};
pub use research::{Watch, WatchButton};
pub use screen::{Mark, StatusLine, StepItem};
pub use session::{NowRunning, Session, Source};
pub use show::{CarSide, Cell, RunButton, RunsIn, WhyNot};
