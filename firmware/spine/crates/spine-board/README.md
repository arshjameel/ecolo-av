# spine-board

## Overview

The glue between `spine-core` and the car's devices, for any board. `spine-core`
decides; this crate connects it to the hardware without knowing which chip runs it.
Plain `no_std` Rust.

A board crate (ESP32, Pico 2 or STM32, once the team picks: Q10 to Q13) does three
things:

1. implements the `Board` trait: the clock, the e-stop pin, the wheel counter, CAN;
2. builds a `SpineBoard` from that, its I2C bus and the RC receiver's serial port;
3. calls `init()` once, then `tick()` about 100 times a second.

## One tick

| Step | What |
|---|---|
| 1 | CAN frames in: DRIVE_CMD, ESTOP_CMD, and any bad frame |
| 2 | iBUS bytes from the serial port, to the RC input |
| 3 | the hardware e-stop, debounced: trips at once, releases after 50 ms closed |
| 4 | the wheel counter, to the measured speed |
| 5 | both Jrks' positions (steering and brake), and both Jrks' errors |
| 6 | `Spine::step` |
| 7 | the devices, in a safe order (below) |
| 8 | VEHICLE_FEEDBACK every 20 ms, VEHICLE_STATUS every 100 ms |

The order of the writes, every tick:

| Step | Device | Rule |
|---|---|---|
| 1 | DAC | if the throttle falls: first, so an e-stop's throttle is 0 before the brake comes on |
| 2 | brake Jrk | always |
| 3 | expander | the direction changes only while the DAC is at 0 |
| 4 | DAC | if the throttle rises: last, and only once the brake write worked |
| 5 | steering Jrk | always |

## For the board crate

| Setting | Value |
|---|---|
| I2C | 100 kHz, as today. Faster, and the Jrk needs 100 µs of quiet after each read |
| Bus time | a few ms a tick at 100 kHz: up to 4 reads (each Jrk's errors, and its position when it has analog feedback), 4 writes, and the Jrks stretch the clock (up to 150 µs a byte). Each Jrk's feedback mode is read once, and again after a failed read |
| iBUS serial port | 115200 baud, 8N1, receive only |
| CAN | classic, 500 kbit/s, 11-bit IDs (`firmware/can/aav.dbc`) |
| Tick | about every 10 ms; the ramp and the e-stop use the clock, not the tick count |
| E-stop pin | `estop_open()` is true when the loop is open, whatever level that is on the pin |
| Wheel counter | `wheel()` gives the count, and the clock at its latest count |

## Interface

| Item | Does |
|---|---|
| `Board` | the trait a board implements: `now_ms`, `estop_open`, `wheel`, `can_receive`, `can_send` |
| `CanFrame`, `WheelCount` | what those return |
| `CanFrame::new(id, data)`, `id()`, `data()`, `MAX_ID` | a classic frame: `None` past 11 bits (`MAX_ID` = 0x7FF) or 8 bytes |
| `Calibration::TODAY` | today's numbers (below): the only copy of the throttle's start and cap; `throttle.code(effort, reverse)`, `effort(code, reverse)`, `full_code()` (the DAC's limit), `fraction(code)` (the code over it, for the 2025-26 wire) |
| `Devices::new(steering, brake, dac, expander, &cal)` | the four I2C devices; share one bus with `embedded-hal-bus` |
| `SpineBoard::new(board, devices, uart, cal, config)` | the whole spine, with the computer on CAN |
| `SpineBoard::with_link(board, devices, uart, link, cal, config)` | the same, with the commands through `link` |
| `CommandLink`, `CanLink`, `LegacyLink` | where the commands come from: CAN through the board (`aav.dbc`), or the Motor-Pi's UART frames (`legacy-link`: version 2 with the Orin's heartbeat counter, or the 13-byte version 1), turned into the same Jrk and DAC targets as the 2025-26 C++. With version 2 (and 3 and 4), a frame whose counter didn't change is no command (`FrameVersion`, `LinkStats`), though version 4's wheel speed still counts. Version 3 frames can ask for the steering actuator limp or a jog target: `CommandLink::steering` gives `legacy_link::SteerCal`'s decision each tick (1 Nov) |
| `SpineBoard::init()`, `tick()` | power-up, then one pass of the loop |
| `SpineBoard::request_test(request)` (28 Nov) | a page's `TestRequest` (`bench-core`) for the next tick, into `Inputs::test_cmd`: the spine's own test-mode rules take or refuse it (throttle at most `TEST_MAX_THROTTLE`). Unused, nothing changes |
| `SpineBoard::page_estop(on)` (28 Nov) | a page's E-STOP (`bench-core`, latched there): ORed into the e-stop input, so the spine sees the red button's contact open and every e-stop rule holds; it only adds a stop. Unused, nothing changes |
| `LegacyLink::request_calibration(request, now_ms)` (28 Nov) | a page's `CalRequest::Limp` or `Jog` (`bench-core`), sent with each heartbeat: through the same `SteerCal` rules as a frame's (the latest frame asks no speed and a brake, the spine stopped, no e-stop, no RC or test driving); fresh for 100 ms, and while fresh it wins over the frames' `Off`. After a mode, the page's `Off` (with its other heartbeats), and each version 1 frame, brings the steering back (`SteerCal`'s Return) rather than holding it where the wheels were. Unused, nothing changes |
| `SpineBoard::state()` | the spine's five state regions after the latest tick (`spine_core::fsm`) |
| `SpineBoard::board()`, `link()`, `actuators()` | the parts inside, to use or read (LEDs, link stats) |
| `FEEDBACK_PERIOD_MS`, `STATUS_PERIOD_MS` | 20, 100: how often VEHICLE_FEEDBACK and VEHICLE_STATUS go out |
| `Actuators::apply(&outputs, now_ms)` | drives the devices; returns fault bits |
| `Actuators::apply_with(&outputs, now_ms, steering)` | the same, the steering actuator as a `SteeringDrive` says: the spine's target, its motor off (the Jrk's stop motor), or a target in counts inside the limits; anything but the spine's holds the DAC at 0 |
| `Actuators::read()` | the steering angle, both Jrks' positions (steering and brake), and their faults |
| `Actuators::new(devices, cal)`, `init()`, `release()` | the devices with their calibration; power-up (throttle 0, brake on, forward, centre); the devices back |
| `Actuators::throttle_code()`, `reverse()`, `devices()` | the last DAC code, the last direction, the devices themselves |
| `WheelSpeed::new(metres_per_count, timeout_ms)`, `update(count, now_ms)` | the speed from the wheel counter |
| `SpokeSensors::TODAY.update(a, b, now_ms)` | for a board that reads the two spoke sensors itself, every millisecond: the 2025-26 encoder Pico's rule, a count on A's rising edge, backwards if B rose in the 20 ms before. From the `wheel-encoder` crate, re-exported (15 Oct) |
| `LegacyLink::new(uart, cal, version)`, `with_uplink(uart, tx, cal, version)` | the UART link, without or with the `legacy-link` uplink status frame every `UPLINK_PERIOD_MS` (20 ms) on TX; `NoUplink` sends nothing. `stats()` gives its `LinkStats`; `uplink_frame(&report, seq)` builds one uplink frame |
| `Report` | one tick as the spine saw it (outputs, RC, positions), handed to the link after each tick |
| `LegacyLink::last_frame()`, `LastFrame` | the last frame taken whole (its checksum or CRC passed): version, counter, last byte, the three values, when; for the status lines only (`firmware/status`) |
| `SpineBoard::last_report()`, `rc_channels()` | the latest tick's `Report`, and the RC's raw channels: what a board reports, without reading a device again |
| `Actuators::steering_counts()`, `brake_counts()` | the last target sent to each Jrk, in counts |
| `Positions`, `Readings` | where the Jrks are (in radians and 0..1, and raw in counts: `steering_counts`, `brake_counts`); what `Actuators::read()` found |
| `TickTiming` | the longest gap between ticks since boot, and the ticks over 10 ms late: the timing test's baseline |
| `BusScan`, `ScanState` | which I2C addresses answer (0x01 to 0x77): `start()`, then `step(&mut i2c, armed, n)` after each tick probes `n` addresses with no data, none while armed; `found()` |
| `LinkHealth::new(timeout_ms)`, `update(now_ms, &stats)`, `LinkReport`, `LinkVerdict` | the Pi link judged on the board, each tick, by the spine's own 100 ms rule: `NoFramesYet`, `Ok`, `Stale` (frames stopped), `CounterFrozen` (frames come, the Orin's counter doesn't move: the mux is not running), `BadFrames` (bad frames or stray bytes in the last `BAD_WINDOW_MS`, 3 s); with the age of the last frame and whether the counter moves. Reporting only (7 Nov) |
| `DeviceCheck::run(&mut i2c, &addresses)`, `Device`, `Found`, `feedback_name` | which of the four devices answer, once at boot: a probe with no data each, and each Jrk's feedback mode (a RAM setting). Never reads the error registers, which would clear them (7 Nov) |
| `LegacyLink::with_cpp_ramp()` | the 2025-26 C++'s DAC ramp on this link: 6 codes up and 12 down a frame, cut on a stop or a change of direction (`legacy_link::DacRamp`). Off unless asked: the ESP32's `cpp-throttle-ramp` (7 Nov) |
| `Actuators::jrk_errors()`, `ErrorFlags` | each Jrk's error flags from the tick's own read (`None`: the read failed); no extra read (7 Nov) |
| `cpp_log` | the C++'s log lines, from what the tick has: `boot_devices`, `RcReady`, `CppStatus` (`STATUS:… \| STR:OK BRK:OK`), `FaultChange` (`FAULT … set=… cleared=…`), `JrkErrorLine`, `scan_label` and `ScanFound` (`Found: 0x05 <- JRK steer`) (7 Nov) |
| `StandInBus`, `DeviceTargets` | stand-in devices on an I2C bus for a board with none wired (the ESP32 in QEMU); not for the car |

It depends on `spine-core`, `aav-inputs`, `wheel-encoder`, `legacy-link`, `jrk-g2`,
`ad5311`, `pca9555` and `ibus` (all crates beside it), and on `embedded-hal` and `embedded-io`.

Faults found here go to `spine-core`, which stops the car until the computer arms again:

| Fault | When |
|---|---|
| `STEERING_DRIVER` | a steering Jrk transfer fails, or it reports an error |
| `BRAKE_DRIVER` | the same, for the brake Jrk |
| `THROTTLE_DAC` | a DAC or expander transfer fails (the direction belongs to the throttle) |
| `CAN_BUS` | a frame can't be sent (doesn't stop the car by itself) |

## Today's numbers

From the 2025-26 firmware. TODO marks an unconfirmed number, with the design doc's
question.

| What | Value | Question |
|---|---|---|
| Addresses | steering 0x05, brake 0x04, DAC 0x0C, expander 0x20 | |
| Steering centre, limits | 1950; 400 to 3500 | Q2 |
| Steering scale | 3100 counts a radian: 1550 counts to full lock, taken as 0.5 rad | Q1, Q2 |
| Steering sign | turning left raises the target | Q2 |
| Brake | 400 released, 3500 full | Q3 |
| Throttle | an effort (`spine_core::Effort`): 0 is code 0; above it, from the start (475 forward, 525 back, Arsh 27 Nov) to the cap (700 of 1023) in a straight line (`calibration::Throttle`, a `CodeSpan` each way; a reverse cap of its own is allowed) | Q4 |
| Throttle ramp | up 600 codes a second; down at once | Q4 |
| Direction | expander P00: high forward, low reverse | Q4 |
| Other expander pins | outputs, high | Q13 |
| Wheel | 0.1178 m a count (8 spokes, 0.30 m wheel) | Q5 |
| Wheel timeout | no count for 1000 ms: the car counts as stopped | |
| RC | `ibus::RcMap::TODAY`; silent after 100 ms | Q7 |
| E-stop input | releases after 50 ms closed | Q6 |

## Invariants

- `spine-core` decides; this crate never makes a driving decision of its own. It
  turns `Outputs` into device writes and device reads into `Inputs`.
- The writes follow the safe order above, every tick: throttle down before the
  brake, the direction only with the DAC at 0, throttle up last.
- The throttle is 0 whenever the brake is on.
- Any device error becomes a fault bit, and `spine-core` stops the car. Nothing is
  printed and ignored.
- A tick does bounded work: at most 32 CAN frames and 16 UART reads.
- With a version 2 link, a frame whose counter didn't change is no command, so the
  100 ms watchdog stops the car when the Orin stops.
- The ramp and the e-stop debounce use the clock, not the tick count.
- Car numbers live in `Calibration`. `StandInBus` is never for the car.

## Side Effects

- I2C writes and reads: the steering and brake Jrks, the throttle DAC, the expander.
  These move the car.
- Reads the RC receiver's serial port, and the Motor-Pi's UART with `LegacyLink`;
  writes the uplink on its TX.
- CAN through the `Board`: reads DRIVE_CMD and ESTOP_CMD; sends VEHICLE_FEEDBACK
  every 20 ms and VEHICLE_STATUS every 100 ms (`firmware/can/aav.dbc`).

## Verification

```sh
cd firmware/spine
cargo test -p spine-board
```

`actuators` is tested transfer by transfer with `embedded-hal-mock`, one mock standing
in for the whole bus, so the order between devices is checked. The loop is tested end
to end on a fake board, a recording I2C bus and a fake serial port (`src/rig.rs`):
e-stops, arming, RC, the CAN frames and their rates, and each fault.

## Ported from

The 2025-26 firmware in `firmware/legacy/aav_umod_esp32/src/` (from AAV_cortex,
commit 90de619e52):

| Here | C++ file | C++ function |
|---|---|---|
| `Actuators::init` | `main.cpp` | `setup()`: the PCA9555, `writeDAC(0)`, steering to `JRK_CENTER`, brake to `JRK_MAX` |
| steering radians to targets, limits | `modules/ros2_handler/ros2_handler.cpp`, `modules/jrk_g2/jrk_g2.cpp` | `handleROS2Messages()`; `setSteer()` clamps to `JRK_MIN`, `JRK_MAX` |
| brake 0 to 1 to targets | `modules/ros2_handler/ros2_handler.cpp`, `modules/rc_handler/rc_handler.cpp` | `handleROS2Messages()`; `handleRCMode()` |
| throttle 0 to 1 to codes | `modules/ros2_handler/ros2_handler.cpp` | `handleROS2Messages()`: `fabsf(speed) * DAC_MAX_CAP` |
| the throttle ramp | `modules/dac/dac.cpp` | `writeDACRamped()`: `ACCEL_STEP` |
| throttle off before the brake | `modules/ros2_handler/ros2_handler.cpp`, `modules/jrk_g2/jrk_g2.cpp` | `handleROS2Messages()`: the "hard cut" when braking; `jrkSafeStop()` |
| the direction pin | `modules/rc_handler/rc_handler.cpp`, `modules/ros2_handler/ros2_handler.cpp` | `ext_digitalWrite(DIR_PIN, ...)` |
| Jrk errors after each target | `modules/jrk_g2/jrk_g2.cpp` | `setSteer()`, `setBrake()`: `getErrorFlagsHalting()` |
| the RC input | `main.cpp`, `modules/rc_handler/rc_handler.cpp` | `loop()`, `handleRCMode()`, through `ibus::RcMap` |

Changed on purpose:

| What | C++ | Here |
|---|---|---|
| Start-up order | expander, DAC, steering, brake | DAC 0, brake, expander, steering: the order of every tick |
| A Jrk missing at start-up | never commanded again, and the car still drives | tried every tick; its fault stops the car |
| Jrk errors, I2C errors | printed, then ignored | fault bits: the car stops |
| Throttle ramp down | 12 codes a loop, except when braking | at once |
| Throttle ramp up | 6 codes a loop | 600 codes a second: 6 a tick at 100 Hz |
| Throttle scale (29 Nov) | `fabsf(speed) * DAC_MAX_CAP`, from 0 | spine-core's effort, from where the wheels start (475, 525) to 700; a UART frame's `\|speed\|` is read as the effort itself (Senura, 1 Dec), so the Pi's open mode turns the wheels |
| Brake scale | `\|accel\| * 3500`, clamped: nothing below 11 % | straight from 400 to 3500 |
| Changing direction | pin, 1 ms, then the ramped throttle: it could reverse with the throttle on | only with the DAC at 0, and no throttle that tick |
| Throttle with the brake on | RC "brake" ramped the throttle down with the brake full on | the throttle is 0 whenever the brake is on |
| Throttle and brake both asked for | can't happen in spine-core | `debug_assert!` in tests; on the car the brake wins, since a panic would leave the DAC at its last code |
| Steering on an e-stop | centred (`jrkSafeStop()`) | spine-core's `ESTOP_STEERING`: held where it was (proposed), or `Centre` |
| Brake with nobody driving | on (3500) from start-up | spine-core's `IDLE_BRAKE` (0.0): released once the e-stop input clears (proposed; 1.0 keeps it on) |
