//! The ESP32 page's bench (docs/designs/2026-11-27_web-screens.md, step 3): what its
//! Drive, Calibration, Graphs, Measure and Tests tabs do, with no hardware and no web
//! server. Every feature of the hardware panel (`aav_hud`'s panel-core) that the spine
//! can carry out, done the spine's way.
//!
//! | Module | Does |
//! |---|---|
//! | [`controls`] | the Drive tab: SPEED +/−, ◀ ▶ in steps, CENTRE, STOP, BRAKE, **GO held to move** (100 ms heartbeat), E-STOP latched; each becomes one of the spine's own requests |
//! | [`calibration`] | the Calibration tab: LIMP, HOLD, STEP, MARK, the limits from the marks, the lock-to-lock check; into legacy-link's `CalRequest` |
//! | [`live`] | the Graphs tab: 30 s of asked against measured speed and steering, in a ring |
//! | [`measure`] | the Measure tab: the odometer, a tape typed in, the wheel counter's check |
//! | [`trace`] | a short recording in RAM, one [`trace::Sample`] a tick, then read out |
//! | [`step`] | how a measured value followed a step in what was asked: the delay, the 10 to 90 % rise, where it ended (`tools/step_response.py`, ported) |
//! | [`hardware`] | the hardware tests: fixed moves through the spine's requests, a recording, and a pass rule |
//!
//! **Nothing here decides what is safe.** A press becomes a [`spine_core::TestRequest`]
//! (the spine's hardware test mode: throttle at most [`spine_core::TEST_MAX_THROTTLE`],
//! forward only, out above [`spine_core::TEST_MAX_SPEED`]) or a
//! [`legacy_link::CalRequest`] (limp or jog, with `SteerCal`'s rules: standing still,
//! braked, no e-stop, no RC). The spine and the link refuse what they refuse; RC and the
//! e-stop win. This crate only adds the page's own rules: hold GO to move, the throttle
//! only on stands, a latched page e-stop, and nothing once the page is gone.
//!
//! Off by default on the car: a board program serves it only with `wifi-control`, a build
//! the hardware lead decides on (W1). The virtual car runs it first.

#![no_std]

#[cfg(test)]
extern crate std;

pub mod calibration;
pub mod controls;
pub mod hardware;
pub mod live;
pub mod measure;
pub mod step;
pub mod trace;
