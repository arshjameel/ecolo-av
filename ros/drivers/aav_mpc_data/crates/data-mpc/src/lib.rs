//! A data-driven MPC for following a path: DeePC on the car's own recent driving, a
//! challenger beside `aav_mpc_lag` (`tracker:=mpc_data`).
//!
//! Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
//! team deliverable, and nothing in the stack turns it on.
//!
//! Only published methods, credited in `docs/acknowledgements.md`:
//!
//! | Idea | From |
//! |---|---|
//! | the car's recent inputs and outputs, in block-Hankel matrices, stand in for a model | Willems, Rapisarda, Markovsky and De Moor 2005, "A note on persistency of excitation" (the fundamental lemma) |
//! | the QP over `g`, with `lambda_g` on `g` and a slack `sigma_y` on the past outputs | Coulson, Lygeros and Dörfler 2019, "Data-Enabled Predictive Control: In the Shallows of the DeePC" |
//! | the squared (2-norm) forms of both regularisations | Berberich, Köhler, Müller and Allgöwer 2021, "Data-driven model predictive control with stability and robustness guarantees" |
//! | Hankel columns from several separate stretches of data | van Waarde, De Persis, Camlibel and Tesi 2020, "Willems' fundamental lemma for state-space systems and its extension to multiple datasets" |
//!
//! No ROS here (CLAUDE.md: keep the maths out of ROS). The node (`data-mpc-node`) feeds
//! it the car's pose and speed and the path, and sends what [`DataMpc::step`] says.
//!
//! | Module | Holds |
//! |---|---|
//! | [`data`] | [`Recorder`]: the recent samples, in stretches; [`Excitation`]: the rank check |
//! | [`deepc`] | [`Deepc`]: one DeePC QP, built from the samples and solved |
//! | [`tracker`] | [`DataMpc`]: learning, predicting, the safe stop; the command |
//!
//! ```
//! use data_mpc::{DataMpc, Limits, Observed, Settings};
//! use mpc_lag::Path;
//!
//! let limits = Limits { wheelbase: 1.561, max_steer: 0.5, max_steer_rate: 0.6 };
//! let mut mpc = DataMpc::new(limits, Settings::default()).unwrap();
//! let line: Vec<_> = (0..100).map(|i| (i as f64 * 0.1, 0.0, 0.0)).collect();
//! mpc.follow(Path::new(&line).unwrap());
//! let cmd = mpc.step(&Observed::default()).unwrap();
//! assert!(cmd.speed >= 0.0 && cmd.steer.abs() <= 0.5);
//! ```
// The Rust API Guidelines, kept (TODO 176): every public item documented, its errors
// too, and a pure function's value never dropped.
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod data;
pub mod deepc;
pub mod tracker;

pub use data::{Excitation, Recorder, Sample, INPUTS, OUTPUTS};
pub use deepc::{Deepc, Horizon, Plan, Weights};
pub use tracker::{Command, DataMpc, Limits, Mode, Observed, Report, Settings, TrackError};
