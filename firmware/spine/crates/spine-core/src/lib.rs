//! Hardware-independent logic for the AAV spine firmware.
//!
//! Plain `no_std` Rust with no allocator and no hardware access, so the same
//! code runs on the microcontroller and in `cargo test` on a laptop. The board
//! crate owns the drivers (CAN controller, I2C to the Jrk G2s and the DAC,
//! iBUS receiver, encoder inputs, e-stop input). Each tick it reads them into
//! [`Inputs`], calls [`Spine::step`], and writes [`Outputs`] back to them.
#![no_std]
// The Rust API Guidelines, kept (TODO 176): every public item documented, its errors
// too, and a pure function's value never dropped.
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod effort;
pub mod encoder;
pub mod fsm;
pub mod limits;
pub mod protocol;
pub mod speed_loop;
pub mod spine;
pub mod watchdog;

pub use effort::Effort;
pub use fsm::{
    Authority, Confidence, DriveMode, Lifecycle, Motion, Overspeed, Pedal, RcHold, RcOwner,
    RightStick, Safety, State, TestRequest, TestStage, ECO_ACCEL, ECO_REVERSE_SPEED, ECO_SPEED,
    OVERSPEED_WINDOW_MS, RC_BRAKE_MS, RC_GIVE_MS, RC_STOPPED_MS, SPORT_ACCEL, STANDSTILL_SPEED,
    TEST_MAX_SPEED, TEST_MAX_THROTTLE,
};
pub use spine::{
    faults, DirectCmd, EstopSteering, Inputs, Outputs, RcInput, RcSwitch, SpeedFeedback,
    SpeedReport, Spine, SpineConfig, ESTOP_STEERING, IDLE_BRAKE, MAX_REVERSE_SPEED, MAX_SPEED,
    MAX_STEERING_ANGLE,
};
