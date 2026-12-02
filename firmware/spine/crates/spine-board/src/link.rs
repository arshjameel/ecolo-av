//! Where the computer's commands come from: one trait, two links.
//!
//! | Link | Wire | Commands | Reports back |
//! |---|---|---|---|
//! | [`CanLink`] | CAN, through [`Board::can_receive`] (`firmware/can/aav.dbc`) | DRIVE_CMD (a speed), ESTOP_CMD | VEHICLE_FEEDBACK, VEHICLE_STATUS |
//! | [`LegacyLink`] | the Motor-Pi's UART (`legacy-link`): version 2 frames with the Orin's heartbeat, or the 2025-26 13-byte frames | throttle, brake and steering as they are: `DirectCmd`; version 2's e-stop flag; version 4's wheel speed | with an uplink ([`LegacyLink::with_uplink`]): the [`Uplink`] status frame at 50 Hz on TX1; otherwise nothing |
//!
//! [`SpineBoard`](crate::SpineBoard) takes either; the rest of the loop is the same. After
//! each tick it hands the link a [`Report`]: what the spine decided, the RC, the Jrks'
//! positions.

use crate::actuators::Positions;
use crate::board::{Board, CanFrame};
use crate::calibration::Calibration;
use crate::spine_board::Every;
use core::convert::Infallible;
use embedded_io::{Read, ReadReady, Write};
use legacy_link::{
    Ask, CalRequest, Counts, DacRamp, DriveMode, Frame, FrameError, FrameV4, Heartbeat, ModeSwitch,
    Parser, ParserV4, Situation, SteerCal, SteeringDrive, Sticks, Throttle, Uplink, WheelSpeed,
};
use spine_core::protocol::{decode_incoming, EstopCmd, FrameError as CanError, Incoming, Mode};
use spine_core::{DirectCmd, Effort, Inputs, Outputs, RcInput, RcSwitch, SpeedReport};

/// The uplink's period: 50 frames a second.
pub const UPLINK_PERIOD_MS: u32 = 20;

/// Limits on one tick's work, so a flood of frames or bytes can't stall the loop.
const MAX_CAN_FRAMES: usize = 32;
const MAX_UART_READS: usize = 16;

/// A source of the computer's commands, and the way back for the spine's reports.
pub trait CommandLink {
    /// Everything that arrived since the last tick, into `inputs`: `drive_cmd`,
    /// `direct_cmd`, `estop_cmd`, `bad_frame`.
    fn receive<B: Board>(&mut self, board: &mut B, inputs: &mut Inputs);

    /// Send one of the spine's reports (a CAN ID and its bytes). True if it went, or if
    /// this link has no way back; false if it should have gone and didn't.
    fn send<B: Board>(&mut self, board: &mut B, id: u16, data: &[u8]) -> bool;

    /// After each tick: what the spine decided, for a link with a status of its own
    /// to send (the UART's uplink). Nothing by default.
    fn report<B: Board>(&mut self, _board: &mut B, _report: &Report) {}

    /// After the spine's step, before the devices are driven: what the steering
    /// actuator gets. The spine's target by default; the UART link's version 3 frames
    /// can ask for the steering calibration (`legacy_link::SteerCal`).
    fn steering(
        &mut self,
        _inputs: &Inputs,
        _out: &Outputs,
        _positions: &Positions,
    ) -> SteeringDrive {
        SteeringDrive::Spine
    }
}

/// One tick, as the spine saw it: for a link's status frame.
#[derive(Debug, Clone, Copy)]
pub struct Report {
    /// When (ms since boot).
    pub now_ms: u32,
    /// What the spine decided.
    pub outputs: Outputs,
    /// The RC this tick, or none (silent, or its mode switch out of range).
    pub rc: Option<RcInput>,
    /// Where the steering and brake motors are, if known.
    pub positions: Positions,
}

/// CAN, through the board's CAN controller: the frames of `firmware/can/aav.dbc`.
#[derive(Debug, Clone, Copy, Default)]
pub struct CanLink;

impl CommandLink for CanLink {
    fn receive<B: Board>(&mut self, board: &mut B, inputs: &mut Inputs) {
        for _ in 0..MAX_CAN_FRAMES {
            let Some(frame) = board.can_receive() else {
                break;
            };
            match decode_incoming(frame.id(), frame.data()) {
                // A disarm in any frame this tick wins, so an arming edge isn't lost.
                Ok(Incoming::Drive(cmd)) => {
                    if inputs.drive_cmd.is_none_or(|old| old.armed) {
                        inputs.drive_cmd = Some(cmd);
                    }
                }
                // An e-stop request in any frame this tick wins over a release.
                Ok(Incoming::Estop(e)) => {
                    if inputs.estop_cmd.is_none_or(|old| !old.estop_request) {
                        inputs.estop_cmd = Some(e);
                    }
                }
                Err(CanError::UnknownId) => {} // for someone else on the bus
                Err(_) => inputs.bad_frame = true,
            }
        }
    }

    fn send<B: Board>(&mut self, board: &mut B, id: u16, data: &[u8]) -> bool {
        CanFrame::new(id, data).is_some_and(|frame| board.can_send(&frame))
    }
}

/// Which frame the Motor-Pi sends (`legacy_uart_bridge`'s `frame_version`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameVersion {
    /// The 2025-26 13-byte frame: no counter, no flags, a sum checksum.
    V1,
    /// The sync-byte frames: version 2 (17 bytes with the Orin's heartbeat counter,
    /// armed and e-stop flags and a CRC-8, TODO 50), version 3 (20 bytes: version 2 and
    /// the steering calibration, 1 Nov) and version 4 (24 bytes: version 3 and the wheel
    /// speed, 6 Nov), told apart by their version byte.
    V2,
}

/// What the link has seen since boot, for the log.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LinkStats {
    /// Frames that passed their checksum or CRC.
    pub frames: u32,
    /// Frames turned down: a checksum or CRC, a version, a flag. Each one is ignored.
    pub bad: u32,
    /// Bytes outside a frame (version 2): noise, or the rest of a bad frame.
    pub skipped: u32,
    /// Version 2 frames whose counter hadn't changed: they don't count as a command.
    pub repeats: u32,
    /// The last counter seen (version 2).
    pub counter: Option<u8>,
    /// Uplink frames sent, and writes that failed (with an uplink).
    pub uplinks: u32,
    /// Uplink writes that failed.
    pub uplink_errors: u32,
}

/// The last frame the link took whole: its checksum or CRC passed. For reporting only
/// (`firmware/status/README.md`: `rx`); it never drives anything.
///
/// A version 2 or 3 frame whose values are out of range is still here, as it came: it
/// was received, and turned down after. Version 1's parser drops such a frame's values.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LastFrame {
    /// Its version: 1, 2 or 3.
    pub version: u8,
    /// The Orin's counter in it; none in version 1.
    pub counter: Option<u8>,
    /// Its last byte: version 1's sum, or the CRC-8. With the counter, it tells one frame
    /// from the next.
    pub check: u8,
    /// Steering, speed and accel, as they came.
    pub values: Frame,
    /// When it arrived: the tick's clock, in ms.
    pub at_ms: u32,
}

impl LastFrame {
    /// How old it is at `now_ms`.
    #[must_use]
    pub fn age_ms(&self, now_ms: u32) -> u32 {
        now_ms.wrapping_sub(self.at_ms)
    }
}

/// No uplink: a link that sends nothing back ([`LegacyLink::new`]).
#[derive(Debug, Clone, Copy, Default)]
pub struct NoUplink;

impl embedded_io::ErrorType for NoUplink {
    type Error = Infallible;
}

impl Write for NoUplink {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

#[derive(Debug)]
enum Decoder {
    V1(Parser),
    V2 {
        parser: ParserV4,
        heartbeat: Heartbeat,
    },
}

/// The UART link from the Motor-Pi (`legacy_uart_bridge`).
///
/// Each frame becomes the Jrk targets the C++ set for it (`legacy-link`), then a
/// [`DirectCmd`] in spine units, through the calibration, so the steering and brake get
/// the same targets; the throttle is the frame's speed as an effort. What the C++ did,
/// and what this does:
///
/// | Frame | C++ | Here |
/// |---|---|---|
/// | accel below -0.05 | brake `\|accel\| * 3500`, DAC cut | the same brake, throttle 0; a stop (the arming edge's first half) |
/// | \|speed\| under 0.03 | DAC ramps to 0, brake released | throttle 0, brake released |
/// | otherwise | DAC ramps to `\|speed\| * 700`, direction from the sign | `\|speed\|` as an effort, the direction from the sign: from the way's start (where the wheels turn) to its cap, so 0.33 is 550 forward (Senura, 1 Dec) |
/// | a value outside -1..1 | turned down; DAC ramps to 0, the rest stays | the same: the last command with no throttle |
/// | a bad checksum | one byte dropped | the same; a bad-frame fault bit |
///
/// The direction only changes with throttle: a stop or an idle frame keeps the last one.
///
/// Version 2 adds the heartbeat (TODO 50). A frame is a command only when its counter
/// changed since the frame before ([`Heartbeat`]); one with the same counter is ignored,
/// so the spine's 100 ms watchdog times out when the Orin stops, however many frames the
/// Motor-Pi still sends: brake full, throttle 0, latched, fault bit 1 (`CMD_TIMEOUT`).
///
/// | Version 2 frame | Here |
/// |---|---|
/// | the counter changed | a command, as above |
/// | the counter didn't change | ignored: no command, the watchdog isn't fed |
/// | `armed` clear | a stop: throttle 0, the frame's brake |
/// | `estop` set | an e-stop at once, whatever the counter; released only by a frame with a new counter and `estop` clear |
/// | a bad CRC, version or flag | ignored; a bad-frame fault bit |
///
/// With an uplink (TODO 50, 48: [`LegacyLink::with_uplink`], TX1 on today's board), it
/// sends an [`Uplink`] status frame every 20 ms: the mode, the mode switch, the faults,
/// the last Orin counter taken (its echo), the Jrks' positions (in radians and 0..1, and
/// raw in counts), the RC sticks and the steering calibration's state.
///
/// Version 3 frames (1 Nov) can ask for the steering calibration: the steering actuator
/// limp, or a jog target in counts. Its rules are `legacy_link::SteerCal`'s; this link
/// gives it each fresh frame's request, and holds the throttle at 0 in any frame that
/// asks for a mode.
///
/// Version 4 frames (6 Nov) carry the car's wheel speed. It goes to the spine from every
/// good frame, repeated counter or not: the Orin going quiet says nothing about the wheels.
#[derive(Debug)]
pub struct LegacyLink<U, T = NoUplink> {
    uart: U,
    tx: Option<T>,
    decoder: Decoder,
    cal: Calibration,
    last: Option<DirectCmd>,
    stats: LinkStats,
    last_frame: Option<LastFrame>,
    uplink_due: Every,
    sequence: u8,
    steer_cal: SteerCal,
    /// The latest frame's e-stop flag.
    frame_estop: bool,
    /// With [`LegacyLink::with_cpp_ramp`]: the C++'s DAC ramp, a step a command.
    ramp: Option<DacRamp>,
    /// A page's steering calibration request, and when it came
    /// ([`LegacyLink::request_calibration`]).
    page_cal: Option<(CalRequest, u32)>,
    /// The page asked for a mode, and the steering isn't the spine's again yet.
    page_owns: bool,
}

impl<U: Read + ReadReady> LegacyLink<U, NoUplink> {
    /// `uart`: the Motor-Pi's serial port, at [`legacy_link::BAUD`], 8N1. No uplink.
    pub fn new(uart: U, cal: Calibration, version: FrameVersion) -> Self {
        LegacyLink::build(uart, None, cal, version)
    }
}

impl<U: Read + ReadReady, T: Write> LegacyLink<U, T> {
    /// The same, and the uplink's frames on `tx`: the same port's TX, 115200 8N1.
    pub fn with_uplink(uart: U, tx: T, cal: Calibration, version: FrameVersion) -> Self {
        LegacyLink::build(uart, Some(tx), cal, version)
    }

    fn build(uart: U, tx: Option<T>, cal: Calibration, version: FrameVersion) -> Self {
        let decoder = match version {
            FrameVersion::V1 => Decoder::V1(Parser::new()),
            FrameVersion::V2 => Decoder::V2 {
                parser: ParserV4::new(),
                heartbeat: Heartbeat::new(),
            },
        };
        let limits = cal.steering;
        LegacyLink {
            uart,
            tx,
            decoder,
            cal,
            last: None,
            stats: LinkStats::default(),
            last_frame: None,
            uplink_due: Every::new(UPLINK_PERIOD_MS),
            sequence: 0,
            steer_cal: SteerCal::new(limits.min.min(limits.max), limits.max.max(limits.min)),
            frame_estop: false,
            ramp: None,
            page_cal: None,
            page_owns: false,
        }
    }

    /// A page's request for the steering calibration (`bench-core`'s LIMP), at `now_ms`:
    /// send it with each of the page's heartbeats. It goes through the same rules as a
    /// frame's request (`legacy_link::SteerCal`): the car standing still and braked (the
    /// latest frame asks no speed and a brake, and the spine's throttle is 0 and its brake
    /// on), no e-stop, neither the RC nor a test driving, a position from the steering
    /// actuator. Fresh for [`legacy_link::CAL_TIMEOUT_MS`], as a frame's is; while fresh
    /// it wins over the frames' own (`Off`). Never called, nothing changes.
    ///
    /// `Off` with the page's other heartbeats, after it asked for a mode, is the page still
    /// there: the steering comes back from where the wheels were (`SteerCal`'s Return),
    /// rather than held there until frames come (its Hold). Once the steering is the
    /// spine's again, the page's `Off` is ignored: a frame's own request then decides.
    pub fn request_calibration(&mut self, request: CalRequest, now_ms: u32) {
        if request != CalRequest::Off {
            self.page_owns = true;
        }
        self.page_cal = Some((request, now_ms));
    }

    /// The page's request as a frame's would be: what the latest frame asks (no frame for
    /// [`legacy_link::CAL_TIMEOUT_MS`]: nothing, a stop) stands in for the frame's values.
    fn page_ask(&self, now_ms: u32) -> Option<(Ask, u32)> {
        let (request, at) = self.page_cal?;
        let stale = now_ms.wrapping_sub(at) > legacy_link::CAL_TIMEOUT_MS;
        if stale || (request == CalRequest::Off && !self.page_owns) {
            return None;
        }
        let asked = self
            .last_frame
            .filter(|f| f.age_ms(now_ms) <= legacy_link::CAL_TIMEOUT_MS)
            .map(|f| f.values);
        let ask = Ask {
            request,
            speed_zero: asked.is_none_or(|v| v.speed.abs() < legacy_link::SPEED_DEADBAND),
            braked: asked.is_none_or(|v| v.accel < legacy_link::BRAKE_BELOW),
        };
        Some((ask, at))
    }

    /// The C++'s DAC ramp too (`writeDACRamped`, `legacy_link::DacRamp`): each command
    /// moves the throttle at most 6 codes up and 12 down, so an idle frame (|speed| under
    /// 3 %) or a frame turned down lets the throttle fall a step at a time instead of at
    /// once: the car coasts down as it did on the C++. A stop (a brake demand, `armed`
    /// clear, the steering calibration) still cuts it at once, as the C++ cut it for a
    /// brake demand; so do a change of direction and every stop the spine makes. Off by
    /// default: the board's `cpp-throttle-ramp` feature.
    #[must_use]
    pub fn with_cpp_ramp(mut self) -> Self {
        self.ramp = Some(DacRamp::new());
        self
    }

    /// What the link has seen since boot.
    pub fn stats(&self) -> LinkStats {
        self.stats
    }

    /// The last frame taken whole, if any since boot.
    pub fn last_frame(&self) -> Option<LastFrame> {
        self.last_frame
    }

    /// The uplink frame for a tick: `sequence`, then what the report says.
    pub fn uplink_frame(&self, report: &Report, sequence: u8) -> Uplink {
        let out = &report.outputs;
        let mode = match out.mode {
            Mode::Manual => DriveMode::Stopped,
            Mode::Rc => DriveMode::RcDirect,
            Mode::Computer => DriveMode::Computer,
            // The 2025-26 uplink has no test mode: to the Motor-Pi the computer isn't driving.
            Mode::Test => DriveMode::Stopped,
        };
        let (switch, sticks) = match report.rc {
            None => (ModeSwitch::NoSignal, Sticks::default()),
            Some(rc) => (
                match rc.switch {
                    RcSwitch::Computer => ModeSwitch::Computer,
                    RcSwitch::ViaRos => ModeSwitch::RcViaRos,
                    RcSwitch::Direct => ModeSwitch::RcDirect,
                },
                Sticks {
                    throttle: rc.throttle,
                    steering: rc.steering,
                    brake: rc.middle,
                },
            ),
        };
        Uplink {
            sequence,
            echo: self.stats.counter,
            mode,
            switch,
            armed: out.armed,
            estop: out.estop_active,
            faults: out.faults,
            steering: report.positions.steering,
            brake_position: report.positions.brake,
            // The wire's meaning stays: the DAC's code over its cap.
            throttle_out: self
                .cal
                .throttle
                .fraction(self.cal.throttle.code(out.throttle, out.reverse)),
            brake_out: out.brake,
            sticks,
            counts: Counts {
                steering: report.positions.steering_counts,
                brake: report.positions.brake_counts,
            },
            calibration: self.steer_cal.state(),
        }
    }

    /// The command for one checked frame. The steering and the brake are the C++'s
    /// targets; the throttle is the frame's |speed| read as an [`Effort`] (Senura, 1 Dec):
    /// the Motor-Pi's open mode already sends `speed / full_throttle_speed`, a share of
    /// the open loop's line, so it lands on the spine's own open loop (1 m/s of 3: 550).
    /// Read as the C++'s code (`|speed| * 700`), every speed the Pi asks for was under the
    /// start and turned no wheel.
    fn command(&self, f: &Frame) -> DirectCmd {
        let t = f.targets();
        let last_reverse = self.last.is_some_and(|c| c.reverse);
        let (throttle, reverse, stop) = match t.throttle {
            Throttle::Cut => (Effort::OFF, last_reverse, true),
            Throttle::Idle => (Effort::OFF, last_reverse, false),
            Throttle::Drive { reverse, .. } => (Effort::new(f.speed.abs()), reverse, false),
        };
        DirectCmd {
            throttle,
            reverse,
            brake: self.cal.brake.fraction(t.brake),
            steering_angle: self.cal.steering.angle(t.steering),
            stop,
        }
    }

    /// The command for a frame's values, or none. A value outside -1..1 is a bad frame:
    /// the C++'s "packet rejected", the throttle ramps to 0, the rest stays.
    fn command_for(&self, values: Frame, inputs: &mut Inputs) -> Option<DirectCmd> {
        match values.check() {
            Ok(values) => Some(self.command(&values)),
            Err(_) => {
                inputs.bad_frame = true;
                self.last.map(|last| DirectCmd {
                    throttle: Effort::OFF,
                    ..last
                })
            }
        }
    }

    /// The tick's command: a stop in any frame this tick wins, so an arming edge isn't lost.
    fn give(&mut self, mut cmd: DirectCmd, inputs: &mut Inputs) {
        if let Some(ramp) = &mut self.ramp {
            let turning = self.last.is_some_and(|last| last.reverse != cmd.reverse);
            if cmd.stop || turning {
                ramp.cut();
            }
            let code = if cmd.stop {
                0
            } else {
                ramp.toward(self.cal.throttle.code(cmd.throttle, cmd.reverse))
            };
            cmd.throttle = self.cal.throttle.effort(code, cmd.reverse);
        }
        self.last = Some(cmd);
        if inputs.direct_cmd.is_none_or(|old| !old.stop) {
            inputs.direct_cmd = Some(cmd);
        }
    }

    fn take_v1(&mut self, result: Result<Frame, FrameError>, inputs: &mut Inputs) {
        let values = match result {
            Ok(frame) => frame,
            // The parser checks the range itself: the values are gone.
            Err(FrameError::OutOfRange) => {
                self.stats.frames += 1;
                inputs.bad_frame = true;
                if let Some(last) = self.last {
                    self.give(
                        DirectCmd {
                            throttle: Effort::OFF,
                            ..last
                        },
                        inputs,
                    );
                }
                return;
            }
            Err(_) => {
                self.stats.bad += 1;
                inputs.bad_frame = true;
                return;
            }
        };
        self.stats.frames += 1;
        self.last_frame = Some(LastFrame {
            version: 1,
            counter: None,
            check: values.encode()[legacy_link::FRAME_LEN - 1],
            values,
            at_ms: inputs.now_ms,
        });
        // A version 1 frame asks for no calibration. Once a page has asked for one, each
        // frame says so, as a version 3 frame's Off would: so when the page lets go, the
        // steering comes back to the spine's target (SteerCal's Return) instead of being
        // held where the wheels were for ever (its Hold, for a heartbeat that has gone).
        if self.page_cal.is_some() {
            self.steer_cal.take(
                Ask {
                    request: CalRequest::Off,
                    speed_zero: values.speed.abs() < legacy_link::SPEED_DEADBAND,
                    braked: values.accel < legacy_link::BRAKE_BELOW,
                },
                inputs.now_ms,
            );
        }
        if let Some(cmd) = self.command_for(values, inputs) {
            self.give(cmd, inputs);
        }
    }

    fn take_v2(&mut self, result: Result<FrameV4, FrameError>, inputs: &mut Inputs) {
        let frame = match result {
            Ok(frame) => {
                match frame.wheel_speed {
                    WheelSpeed::NotSent => {}
                    WheelSpeed::Unknown => inputs.speed_report = Some(SpeedReport::Unknown),
                    WheelSpeed::Known(speed) => {
                        inputs.speed_report = Some(SpeedReport::Known(speed))
                    }
                }
                frame.command
            }
            Err(FrameError::Sync) => {
                self.stats.skipped += 1;
                inputs.bad_frame = true;
                return;
            }
            Err(_) => {
                self.stats.bad += 1;
                inputs.bad_frame = true;
                return;
            }
        };
        self.stats.frames += 1;
        self.stats.counter = Some(frame.counter);
        self.frame_estop = frame.flags.estop;
        if let Decoder::V2 { parser, .. } = &self.decoder {
            if let Some(accepted) = parser.last_accepted() {
                self.last_frame = Some(LastFrame {
                    version: accepted.version,
                    counter: Some(frame.counter),
                    check: accepted.check,
                    values: frame.values,
                    at_ms: inputs.now_ms,
                });
            }
        }
        // An e-stop is always safe to obey: whatever the counter, and it wins in a tick.
        if frame.flags.estop {
            inputs.estop_cmd = Some(EstopCmd {
                estop_request: true,
                counter: frame.counter,
            });
        }
        let Decoder::V2 { heartbeat, .. } = &mut self.decoder else {
            return;
        };
        if !heartbeat.fresh(frame.counter) {
            self.stats.repeats += 1;
            return;
        }
        if !frame.flags.estop && inputs.estop_cmd.is_none() {
            inputs.estop_cmd = Some(EstopCmd {
                estop_request: false,
                counter: frame.counter,
            });
        }
        let values = frame.values;
        self.steer_cal.take(
            Ask {
                request: frame.calibration,
                speed_zero: values.speed.abs() < legacy_link::SPEED_DEADBAND,
                braked: values.accel < legacy_link::BRAKE_BELOW,
            },
            inputs.now_ms,
        );
        let Some(mut cmd) = self.command_for(values, inputs) else {
            return;
        };
        // Asking for the steering calibration, refused or not: no throttle.
        if !frame.flags.armed || frame.calibration != CalRequest::Off {
            cmd.throttle = Effort::OFF;
            cmd.stop = true;
        }
        self.give(cmd, inputs);
    }
}

impl<U: Read + ReadReady, T: Write> CommandLink for LegacyLink<U, T> {
    fn receive<B: Board>(&mut self, _board: &mut B, inputs: &mut Inputs) {
        let mut buf = [0; 64];
        for _ in 0..MAX_UART_READS {
            if !matches!(self.uart.read_ready(), Ok(true)) {
                break;
            }
            match self.uart.read(&mut buf) {
                Ok(n) if n > 0 => {
                    for &byte in &buf[..n] {
                        match &mut self.decoder {
                            Decoder::V1(parser) => {
                                if let Some(result) = parser.push(byte) {
                                    self.take_v1(result, inputs);
                                }
                            }
                            Decoder::V2 { parser, .. } => {
                                if let Some(result) = parser.push(byte) {
                                    self.take_v2(result, inputs);
                                }
                            }
                        }
                    }
                }
                _ => break,
            }
        }
    }

    /// The CAN frames have no place on this link: nothing to send, and nothing lost.
    fn send<B: Board>(&mut self, _board: &mut B, _id: u16, _data: &[u8]) -> bool {
        true
    }

    /// The steering calibration's decision for this tick (`legacy_link::SteerCal`).
    fn steering(&mut self, inputs: &Inputs, out: &Outputs, positions: &Positions) -> SteeringDrive {
        if let Some((ask, at)) = self.page_ask(inputs.now_ms) {
            self.steer_cal.take(ask, at);
        }
        let drive = self.steer_cal.step(&Situation {
            now_ms: inputs.now_ms,
            feedback: positions.steering_counts,
            spine_target: self.cal.steering.target(out.steering_target),
            stopped: out.throttle == 0.0 && out.brake > 0.0,
            estop: inputs.hw_estop || self.frame_estop,
            other_driver: matches!(out.mode, Mode::Rc | Mode::Test),
        });
        if drive == SteeringDrive::Spine {
            self.page_owns = false;
        }
        drive
    }

    /// The uplink frame, every 20 ms, if this link has an uplink.
    fn report<B: Board>(&mut self, _board: &mut B, report: &Report) {
        if self.tx.is_none() || !self.uplink_due.due(report.now_ms) {
            return;
        }
        let bytes = self.uplink_frame(report, self.sequence).encode();
        let Some(tx) = self.tx.as_mut() else {
            return;
        };
        if tx.write_all(&bytes).is_ok() {
            self.stats.uplinks = self.stats.uplinks.wrapping_add(1);
            self.sequence = self.sequence.wrapping_add(1);
        } else {
            self.stats.uplink_errors = self.stats.uplink_errors.wrapping_add(1);
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::rig::{FakeBoard, FakeTx, FakeUart};
    use legacy_link::{Flags, Frame, FrameV3};

    fn v3(counter: u8) -> FrameV3 {
        FrameV3 {
            values: Frame {
                steering: 0.0,
                speed: 0.2,
                accel: 0.0,
            },
            counter,
            flags: Flags {
                armed: true,
                estop: false,
            },
            calibration: CalRequest::Off,
        }
    }

    fn v4(counter: u8, wheel_speed: WheelSpeed) -> [u8; legacy_link::FRAME_V4_LEN] {
        FrameV4 {
            command: v3(counter),
            wheel_speed,
        }
        .encode()
    }

    fn v2_link() -> LegacyLink<FakeUart> {
        LegacyLink::new(FakeUart::default(), Calibration::TODAY, FrameVersion::V2)
    }

    #[test]
    fn a_version_4_frame_carries_the_speed_and_the_command() {
        let mut l = v2_link();
        receive(&mut l, &v4(1, WheelSpeed::Known(0.5)));
        let inputs = receive(&mut l, &v4(2, WheelSpeed::Known(0.75)));
        assert_eq!(inputs.speed_report, Some(SpeedReport::Known(0.75)));
        assert!(inputs.direct_cmd.is_some());
        let inputs = receive(&mut l, &v4(3, WheelSpeed::Unknown));
        assert_eq!(inputs.speed_report, Some(SpeedReport::Unknown));
    }

    #[test]
    fn a_repeated_counter_is_no_command_but_its_speed_still_counts() {
        let mut l = v2_link();
        receive(&mut l, &v4(1, WheelSpeed::Known(0.5)));
        let inputs = receive(&mut l, &v4(1, WheelSpeed::Known(0.25)));
        assert_eq!(inputs.direct_cmd, None);
        assert_eq!(inputs.speed_report, Some(SpeedReport::Known(0.25)));
    }

    #[test]
    fn an_earlier_frame_reports_no_speed() {
        let mut l = v2_link();
        let inputs = receive(&mut l, &v3(1).encode());
        assert_eq!(inputs.speed_report, None);
    }

    fn frame(steering: f32, speed: f32, accel: f32) -> [u8; 13] {
        Frame {
            steering,
            speed,
            accel,
        }
        .encode()
    }

    fn receive<T: embedded_io::Write>(link: &mut LegacyLink<FakeUart, T>, bytes: &[u8]) -> Inputs {
        link.uart.0.borrow_mut().extend(bytes.iter().copied());
        let mut inputs = Inputs::default();
        link.receive(&mut FakeBoard::new(), &mut inputs);
        inputs
    }

    fn link() -> LegacyLink<FakeUart> {
        LegacyLink::new(FakeUart::default(), Calibration::TODAY, FrameVersion::V1)
    }

    /// The devices' targets for a command, through today's calibration.
    fn targets(cmd: &DirectCmd) -> (u16, u16, u16) {
        let cal = Calibration::TODAY;
        (
            cal.steering.target(cmd.steering_angle),
            cal.brake.target(cmd.brake),
            cal.throttle.code(cmd.throttle, cmd.reverse),
        )
    }

    #[test]
    fn a_frame_gives_the_cpp_targets_back() {
        let mut l = link();
        let cases = [
            // The C++'s 560: here 0.8 of the way from the start (475) to the cap (700).
            ((0.5, 0.8, 0.0), (2725, 400, 655)),
            // The C++'s 350 turned no wheel; here half way, so the wheels turn.
            ((0.5, 0.5, 0.0), (2725, 400, 588)),
            ((-0.5, -1.0, 0.0), (975, 400, 700)),
            ((-1.0, 0.0, -1.0), (400, 3500, 0)),
            ((0.123, 0.0, -0.3), (2140, 1050, 0)),
        ];
        for ((s, v, a), want) in cases {
            let cmd = receive(&mut l, &frame(s, v, a)).direct_cmd.unwrap();
            assert_eq!(targets(&cmd), want, "{s} {v} {a}");
        }
    }

    #[test]
    fn the_motor_pis_open_mode_turns_the_wheels() {
        // Senura's stands test (1 Dec): the Pi's open mode sends speed / full_throttle_speed
        // (3.0 m/s). Read as the C++'s code, every one was under the start (475 forward):
        // the joystick never turned the wheels. Read as an effort, each is on the line.
        let mut l = link();
        let code = |l: &mut LegacyLink<FakeUart>, v: f32| {
            targets(&receive(l, &frame(0.0, v, 0.0)).direct_cmd.unwrap()).2
        };
        assert_eq!(code(&mut l, 1.0 / 3.0), 550); // 1 m/s: the forward cap's table row
        assert_eq!(code(&mut l, 0.3 / 3.0), 498); // max_speed 0.3: over the start
        assert_eq!(code(&mut l, 0.02), 0); // under the 3 % dead band: idle, as before
        assert_eq!(code(&mut l, -0.5 / 3.0), 554); // reverse: from its own start, 525
    }

    #[test]
    fn the_computer_and_the_rc_ask_the_same_throttle_for_the_same_speed() {
        // The RC (and CAN's speed commands) go through the spine's open loop,
        // open_loop_effort(speed); the computer through the Motor-Pi's open mode, which
        // sends speed / full_throttle_speed in the frame. Both are efforts on one line, so
        // the DAC gets the same code either way, forward and back, at every speed.
        let full = 3.0; // legacy.yaml's full_throttle_speed and the board's, both TODO(Q4)
        let cal = Calibration::TODAY;
        for v in [0.1_f32, 0.3, 0.5, 0.75, 1.0, 2.0, 3.0] {
            for reverse in [false, true] {
                let rc = cal
                    .throttle
                    .code(spine_core::speed_loop::open_loop_effort(v, full), reverse);
                let sent = if reverse { -v / full } else { v / full };
                let cmd = receive(&mut link(), &frame(0.0, sent, 0.0))
                    .direct_cmd
                    .unwrap();
                assert_eq!(cmd.reverse, reverse);
                assert_eq!(targets(&cmd).2, rc, "{v} m/s, reverse {reverse}");
                assert!(
                    rc >= if reverse { 525 } else { 475 },
                    "{v}: the wheels turn"
                );
            }
        }
    }

    #[test]
    fn a_brake_frame_is_a_stop_and_keeps_the_direction() {
        let mut l = link();
        let cmd = receive(&mut l, &frame(0.0, -0.5, 0.0)).direct_cmd.unwrap();
        assert!(cmd.reverse && !cmd.stop);
        let cmd = receive(&mut l, &frame(0.0, 0.5, -1.0)).direct_cmd.unwrap();
        assert!(cmd.stop && cmd.reverse && cmd.throttle == 0.0);
        let cmd = receive(&mut l, &frame(0.0, 0.0, 0.0)).direct_cmd.unwrap();
        assert!(!cmd.stop && cmd.reverse && cmd.throttle == 0.0); // idle
    }

    #[test]
    fn a_stop_wins_within_a_tick() {
        let mut l = link();
        let both = [frame(0.0, 0.0, -1.0), frame(0.0, 0.5, 0.0)].concat();
        assert!(receive(&mut l, &both).direct_cmd.unwrap().stop);
        let both = [frame(0.0, 0.8, 0.0), frame(0.0, 0.7, 0.0)].concat();
        let cmd = receive(&mut l, &both).direct_cmd.unwrap();
        assert_eq!(targets(&cmd).2, 633); // the latest (0.7)
    }

    #[test]
    fn a_frame_out_of_range_cuts_the_throttle_and_keeps_the_rest() {
        let mut l = link();
        receive(&mut l, &frame(0.5, 0.5, 0.0));
        let mut bad = [0u8; 13];
        bad[..4].copy_from_slice(&2.0f32.to_le_bytes());
        bad[12] = bad[..12].iter().fold(0u8, |s, &b| s.wrapping_add(b));
        let inputs = receive(&mut l, &bad);
        assert!(inputs.bad_frame);
        assert_eq!(targets(&inputs.direct_cmd.unwrap()), (2725, 400, 0));
        // With nothing before it, nothing.
        assert_eq!(receive(&mut link(), &bad).direct_cmd, None);
    }

    #[test]
    fn with_the_cpp_ramp_the_throttle_moves_a_step_a_frame() {
        let mut l = link().with_cpp_ramp();
        let code = |l: &mut LegacyLink<FakeUart>, s, v, a| {
            targets(&receive(l, &frame(s, v, a)).direct_cmd.unwrap()).2
        };
        // Up 6 a frame toward 655, as writeDACRamped. Under the start (475) the ramp's
        // code turns no wheel: off, until the ramp passes it.
        for _ in 0..79 {
            assert_eq!(code(&mut l, 0.0, 0.8, 0.0), 0);
        }
        assert_eq!(code(&mut l, 0.0, 0.8, 0.0), 480);
        assert_eq!(code(&mut l, 0.0, 0.8, 0.0), 486);
        for _ in 0..100 {
            code(&mut l, 0.0, 0.8, 0.0);
        }
        assert_eq!(code(&mut l, 0.0, 0.8, 0.0), 655);
        // An idle frame: down 12, not to 0; the brake stays released.
        let idle = receive(&mut l, &frame(0.0, 0.0, 0.0)).direct_cmd.unwrap();
        assert_eq!(targets(&idle), (1950, 400, 643));
        assert!(!idle.stop);
        // Out of range: one step down too, the rest kept.
        let mut bad = [0u8; 13];
        bad[..4].copy_from_slice(&2.0f32.to_le_bytes());
        bad[12] = bad[..12].iter().fold(0u8, |s, &b| s.wrapping_add(b));
        assert_eq!(targets(&receive(&mut l, &bad).direct_cmd.unwrap()).2, 631);
        // A brake demand cuts it at once, and it rises from 0 again (6: under the start).
        assert_eq!(code(&mut l, 0.0, 0.8, -1.0), 0);
        assert_eq!(code(&mut l, 0.0, 0.8, 0.0), 0);
        // So does a change of direction.
        assert_eq!(code(&mut l, 0.0, -0.8, 0.0), 0);
        // Without it, the frame's code at once (the default).
        assert_eq!(code(&mut link(), 0.0, 0.8, 0.0), 655);
    }

    #[test]
    fn noise_is_a_bad_frame_and_the_next_frame_still_comes() {
        let mut l = link();
        let noisy = [&[0x01, 0x02][..], &frame(0.0, 0.75, 0.0)].concat();
        let inputs = receive(&mut l, &noisy);
        assert!(inputs.bad_frame);
        assert_eq!(targets(&inputs.direct_cmd.unwrap()).2, 644);
    }

    #[test]
    fn nothing_goes_back() {
        assert!(link().send(&mut FakeBoard::new(), 0x181, &[0; 8]));
        // Without an uplink a report sends nothing either.
        let mut l = link();
        l.report(&mut FakeBoard::new(), &report(0, None));
        assert_eq!(l.stats().uplinks, 0);
    }

    // --- The uplink (TODO 50, 48) ---

    use crate::actuators::Positions;
    use legacy_link::{DriveMode, FrameV2, ModeSwitch, Uplink, UPLINK_LEN};
    use spine_core::protocol::Mode;
    use spine_core::{Effort, Outputs, RcInput, RcSwitch};
    use std::vec::Vec;

    fn report(now_ms: u32, rc: Option<RcInput>) -> Report {
        Report {
            now_ms,
            outputs: Outputs {
                mode: Mode::Computer,
                throttle: Effort::new(0.25),
                brake: 0.0,
                reverse: false,
                steering_target: 0.1,
                armed: true,
                estop_active: false,
                faults: 0x0100,
            },
            rc,
            positions: Positions {
                steering: Some(0.1),
                brake: None,
                steering_counts: Some(2260),
                brake_counts: None,
            },
        }
    }

    fn frames(tx: &FakeTx) -> Vec<Uplink> {
        tx.0.borrow()
            .chunks(UPLINK_LEN)
            .map(|c| Uplink::decode(c).unwrap())
            .collect()
    }

    #[test]
    fn the_uplink_sends_a_status_every_20_ms() {
        let tx = FakeTx::default();
        let mut l = LegacyLink::with_uplink(
            FakeUart::default(),
            tx.clone(),
            Calibration::TODAY,
            FrameVersion::V2,
        );
        let mut board = FakeBoard::new();
        // A tick every 10 ms for 100 ms: 5 frames, numbered.
        for t in (0..100).step_by(10) {
            l.report(&mut board, &report(t, None));
        }
        let sent = frames(&tx);
        assert_eq!(sent.len(), 5);
        assert_eq!(l.stats().uplinks, 5);
        let seq: Vec<u8> = sent.iter().map(|u| u.sequence).collect();
        assert_eq!(seq, [0, 1, 2, 3, 4]);
        let u = sent[0];
        assert_eq!(
            (u.mode, u.switch, u.armed, u.faults),
            (DriveMode::Computer, ModeSwitch::NoSignal, true, 0x0100)
        );
        assert_eq!(
            (u.steering, u.brake_position, u.echo),
            (Some(0.1), None, None)
        );
        // The wire keeps its meaning, the DAC's code over its cap: 25 % effort is 531.
        assert_eq!((u.throttle_out, u.brake_out), (531.0 / 700.0, 0.0));
    }

    #[test]
    fn the_uplink_echoes_the_last_orin_counter_and_the_sticks() {
        let tx = FakeTx::default();
        let mut l = LegacyLink::with_uplink(
            FakeUart::default(),
            tx.clone(),
            Calibration::TODAY,
            FrameVersion::V2,
        );
        receive(&mut l, &v2(0.0, 0.0, 0.0, 41, true));
        receive(&mut l, &v2(0.0, 0.0, 0.0, 42, true));
        let rc = RcInput {
            switch: RcSwitch::ViaRos,
            throttle: 0.5,
            steering: -0.25,
            middle: false,
            ..RcInput::default()
        };
        l.report(&mut FakeBoard::new(), &report(0, Some(rc)));
        let u = frames(&tx)[0];
        assert_eq!(u.echo, Some(42));
        assert_eq!(u.switch, ModeSwitch::RcViaRos);
        assert_eq!((u.sticks.throttle, u.sticks.steering), (0.5, -0.25));
        // Version 1 frames carry no counter: nothing to echo.
        let tx = FakeTx::default();
        let mut l = LegacyLink::with_uplink(
            FakeUart::default(),
            tx.clone(),
            Calibration::TODAY,
            FrameVersion::V1,
        );
        receive(&mut l, &frame(0.0, 0.0, -1.0));
        l.report(&mut FakeBoard::new(), &report(0, None));
        assert_eq!(frames(&tx)[0].echo, None);
    }

    // --- Version 2: the heartbeat (TODO 50) ---

    fn v2(steering: f32, speed: f32, accel: f32, counter: u8, armed: bool) -> [u8; 17] {
        v2_flags(steering, speed, accel, counter, armed, false)
    }

    fn v2_flags(
        steering: f32,
        speed: f32,
        accel: f32,
        counter: u8,
        armed: bool,
        estop: bool,
    ) -> [u8; 17] {
        FrameV2 {
            values: Frame {
                steering,
                speed,
                accel,
            },
            counter,
            flags: legacy_link::Flags { armed, estop },
        }
        .encode()
    }

    fn link_v2() -> LegacyLink<FakeUart> {
        LegacyLink::new(FakeUart::default(), Calibration::TODAY, FrameVersion::V2)
    }

    #[test]
    fn v2_a_frame_counts_only_when_its_counter_changed() {
        let mut l = link_v2();
        // The first frame proves nothing: it only sets the counter.
        assert_eq!(
            receive(&mut l, &v2(0.5, 0.8, 0.0, 10, true)).direct_cmd,
            None
        );
        let cmd = receive(&mut l, &v2(0.5, 0.8, 0.0, 11, true))
            .direct_cmd
            .unwrap();
        assert_eq!(targets(&cmd), (2725, 400, 655));
        // The same counter again: a stuck Pi, or an Orin gone quiet. Ignored.
        for _ in 0..5 {
            assert_eq!(
                receive(&mut l, &v2(0.5, 0.5, 0.0, 11, true)).direct_cmd,
                None
            );
        }
        assert!(receive(&mut l, &v2(0.5, 0.5, 0.0, 12, true))
            .direct_cmd
            .is_some());
        let s = l.stats();
        assert_eq!((s.frames, s.repeats, s.bad, s.counter), (8, 6, 0, Some(12)));
    }

    #[test]
    fn v2_not_armed_is_a_stop() {
        let mut l = link_v2();
        receive(&mut l, &v2(0.0, 0.0, 0.0, 1, true));
        let cmd = receive(&mut l, &v2(0.4, 0.8, -1.0, 2, false))
            .direct_cmd
            .unwrap();
        assert!(cmd.stop && cmd.throttle == 0.0);
        assert_eq!(targets(&cmd).1, 3500);
        // Even with throttle in the values.
        let cmd = receive(&mut l, &v2(0.0, 0.8, 0.0, 3, false))
            .direct_cmd
            .unwrap();
        assert!(cmd.stop && cmd.throttle == 0.0);
    }

    #[test]
    fn v2_the_estop_flag_works_whatever_the_counter() {
        let mut l = link_v2();
        receive(&mut l, &v2(0.0, 0.0, 0.0, 1, true));
        receive(&mut l, &v2(0.0, 0.5, 0.0, 2, true));
        // The same counter: no command, but the e-stop still comes through.
        let inputs = receive(&mut l, &v2_flags(0.0, 0.0, -1.0, 2, false, true));
        assert_eq!(inputs.direct_cmd, None);
        assert!(inputs.estop_cmd.unwrap().estop_request);
        // A release needs a new counter.
        assert_eq!(
            receive(&mut l, &v2(0.0, 0.0, -1.0, 2, false)).estop_cmd,
            None
        );
        let inputs = receive(&mut l, &v2(0.0, 0.0, -1.0, 3, false));
        assert!(!inputs.estop_cmd.unwrap().estop_request);
        // A request and a release in one tick: the request wins.
        let both = [
            v2_flags(0.0, 0.0, -1.0, 4, false, true),
            v2(0.0, 0.0, -1.0, 5, false),
        ];
        assert!(
            receive(&mut l, &both.concat())
                .estop_cmd
                .unwrap()
                .estop_request
        );
    }

    #[test]
    fn v2_a_bad_crc_is_ignored_and_counted() {
        let mut l = link_v2();
        receive(&mut l, &v2(0.0, 0.0, 0.0, 1, true));
        let mut bad = v2(0.0, 0.9, 0.0, 2, true);
        bad[16] ^= 0xFF;
        let inputs = receive(&mut l, &bad);
        assert!(inputs.bad_frame);
        assert_eq!(inputs.direct_cmd, None);
        assert_eq!(l.stats().bad, 1);
        // The next good frame, counter 3, still comes.
        assert!(receive(&mut l, &v2(0.0, 0.25, 0.0, 3, true))
            .direct_cmd
            .is_some());
    }

    #[test]
    fn v2_ignores_version_1_frames() {
        let mut l = link_v2();
        for i in 0..20 {
            let inputs = receive(&mut l, &frame(0.0, 0.5 + i as f32 / 100.0, 0.0));
            assert_eq!(inputs.direct_cmd, None);
        }
        assert_eq!(l.stats().frames, 0);
    }

    #[test]
    fn v2_out_of_range_cuts_the_throttle() {
        let mut l = link_v2();
        receive(&mut l, &v2(0.0, 0.0, 0.0, 1, true));
        receive(&mut l, &v2(0.5, 0.5, 0.0, 2, true));
        let inputs = receive(&mut l, &v2(2.0, 0.5, 0.0, 3, true));
        assert!(inputs.bad_frame);
        assert_eq!(targets(&inputs.direct_cmd.unwrap()), (2725, 400, 0));
    }

    #[test]
    fn it_keeps_the_last_good_frame_for_the_status_line() {
        let mut l = link_v2();
        assert_eq!(l.last_frame(), None);
        let bytes = v2(-0.1, 0.3, 0.0, 41, true);
        receive(&mut l, &bytes);
        let want = LastFrame {
            version: 2,
            counter: Some(41),
            check: bytes[16],
            values: Frame {
                steering: -0.1,
                speed: 0.3,
                accel: 0.0,
            },
            at_ms: 0,
        };
        assert_eq!(l.last_frame(), Some(want));
        assert_eq!(want.age_ms(18), 18);
        // A bad CRC leaves it; a repeat of the counter replaces it: it was received.
        let mut bad = v2(0.5, 0.5, 0.0, 42, true);
        bad[16] ^= 1;
        receive(&mut l, &bad);
        assert_eq!(l.last_frame(), Some(want));
        receive(&mut l, &bytes);
        // The first frame after boot only sets the heartbeat: a repeat too.
        assert_eq!(l.stats().repeats, 2);
        assert_eq!(l.last_frame(), Some(want));
    }

    #[test]
    fn version_1_keeps_its_sum_and_no_counter() {
        let mut l = link();
        let bytes = frame(0.25, 0.5, 0.0);
        receive(&mut l, &bytes);
        let last = l.last_frame().unwrap();
        assert_eq!(
            (last.version, last.counter, last.check),
            (1, None, bytes[12])
        );
        assert_eq!(last.values.speed, 0.5);
    }

    #[test]
    fn version_3_says_so() {
        let mut l = link_v2();
        let bytes = FrameV3 {
            values: Frame {
                steering: 0.0,
                speed: 0.0,
                accel: -1.0,
            },
            counter: 7,
            flags: legacy_link::Flags {
                armed: true,
                estop: false,
            },
            calibration: CalRequest::Off,
        }
        .encode();
        receive(&mut l, &bytes);
        let last = l.last_frame().unwrap();
        assert_eq!(
            (last.version, last.counter, last.check),
            (3, Some(7), bytes[19])
        );
    }
}
