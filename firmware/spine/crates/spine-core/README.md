# spine-core

## Overview

The spine's logic: every decision the spine makes, with no hardware. Plain `no_std`
Rust with no allocator and no dependencies, so the same code runs on the board and in
`cargo test` on a laptop.

The board crate owns the drivers (`spine-board` is the glue). Each tick, about 100 times
a second, it reads them into `Inputs`, calls `Spine::step`, and writes `Outputs` back.

```text
  CAN frames, RC, e-stop pin,    ┌──────────────┐    throttle, brake, direction,
  wheel speed, driver faults ──► │  Spine::step │ ──► steering (rad), mode, faults
            (Inputs)             └──────────────┘          (Outputs)
```

Who drives, highest first:

| # | Who | When |
|---|---|---|
| 1 | nobody: throttle off, full brake | any e-stop (the hardware input or ESTOP_CMD) |
| 2 | the RC transmitter | its mode switch is on manual (RC direct); or on normal, while normal mode's owner gives it the car (below) |
| 3 | the hardware test mode | entered with `Exit`, then `Enter`: one actuator at a time |
| 4 | the computer | armed, and sending fresh commands (RC via ROS counts here) |
| 5 | nobody: the actuators idle | otherwise (`Mode::Manual` on the wire) |

**The RC** (`RcOwner`, `RcHold`, Arsh and Ben, 21 Nov;
[the design](../../../../docs/designs/2026-11-22_rc-right-stick.md)): the right stick's up
and down hands the car over, the left stick is one pedal. Decided here, so it works with
the computer dead.

| When | Then |
|---|---|
| The right stick down (`RightStick::Stop`) | the hard brake while held; in normal mode the RC takes the car |
| The right stick up, steering centred (`RightStick::Give`), for `RC_GIVE_MS` (0.5 s) | normal mode: the computer has the car (it still needs arming). Manual: nothing |
| After the stop, any other stop, at power-up, after the mode switch moves | the RC holds the car braked at least `RC_BRAKE_MS` (1 s), until the left stick leaves the zone it was in (`RcHold`); in normal mode the RC has the car |
| The left stick up or back (`Pedal`) | drive that way at the `DriveMode`'s speed (CH5): `Eco` 0.5 m/s (0.3 back) ramped at 0.3 m/s², the default; `Sport` `max_speed` (1.0 m/s) or `max_reverse_speed` (0.5) ramped at 1.0 m/s² |
| The left stick in its middle | throttle off, no brake: the motor's own braking |
| The left stick the other way while the car moves | throttle off; past 88 % (`RcInput::full`) the stop brake too. The new way once stopped: under `STANDSTILL_SPEED` for `RC_STOPPED_MS` (0.5 s); with no speed, the stop brake held `RC_BRAKE_MS` |
| Normal mode, the left stick alone | never takes the car from the computer |
| The RC has the car and asks nothing (held, or the left stick in its middle) | the test mode may start |

## The state machine (`fsm`)

Five regions, each answering one question, evaluated in this order every tick.
`Spine::state()` gives all five.

| # | Region | Question | States |
|---|---|---|---|
| 1 | `Lifecycle` | Is the spine ready to run? | `Boot`, `SelfTest` (until no driver that stops the car reports a fault), `Running` |
| 2 | `Safety` | May anything move? | `Ok`, `Estop`, `Faulted`, `Degraded` (a lost RC or wheel speed), `Overspeed` (coming back under the limit), `Latched` (the computer must disarm, then arm) |
| 3 | `Authority` | Whose commands count? | `Idle`, `Rc`, `Drive`, `Test` (`Armed`, `Active`) |
| 4 | `Motion` | Which way may the car move? | `StandstillHold`, `Forward`, `Reverse` (observed) |
| 5 | `Confidence` | How far do we trust the measurements? | `Full` (a wheel speed, on the board or from the link), `Degraded` (none) |

`Authority` maps onto the wire's `Mode`: `Idle` is `Manual` (0), `Rc` is 1, `Drive` is
`Computer` (2), `Test` is 3. Steering, throttle and brake are outputs, not states.

The test mode (proposal 6.5): `Inputs::test_cmd` carries a `TestRequest`:
`Exit`, `Enter`, `Hold`, `Steering(rad)`, `Brake(0..1)`, `Throttle(Effort)`.

| Rule | |
|---|---|
| Enter | `Exit`, then `Enter`; only while running, with no e-stop, no fault, no RC driving (manual, or the RC asking to move in normal mode), the computer neither driving nor arming that tick, and the car still. An e-stop, a fault or a lost RC forgets the `Exit`: send it again |
| In it | one actuator per request, inside the limits; the throttle forward only, at most `TEST_MAX_THROTTLE` (15 % effort: 509 of 1023 on today's car, so the wheels turn), with the brake off; otherwise throttle 0 and the stop brake |
| No wheel speed | `Confidence::Degraded` (`SpeedFeedback::None`, today's `esp32-umod`): `Throttle` is refused and the car holds still, since the speed exit can never fire. `Brake` and `Steering` still work (`TestRequest::allowed`) |
| Leave | on an `Exit`, an e-stop, a fault, a lost RC, the RC taking the car, faster than `TEST_MAX_SPEED` (0.5 m/s), or no request for 100 ms (`CMD_TIMEOUT`). Leaving always latches |
| Not yet | how a request reaches the spine: a new CAN frame, or a bit in DRIVE_CMD, is the team's choice. Until then only tests send them |

A driver fault (steering, brake, throttle or encoder) stops the car in any mode.

## The stops (T3.6, Arsh, 6 Nov; the RC, 21 Nov)

The speed is one more input; the state machine decides what it means.

| What happens | The spine |
|---|---|
| E-stop, driver fault, the RC's right stick pulled down | hard stop |
| Lost commands (100 ms), including frozen or corrupted frames | hard stop, latched |
| Lost RC (silent, or the failsafe's CH6 under 1050), in either RC position, and in normal with `rc_fitted` | hard stop, latched |
| The RC changing between forward and reverse | throttle off until the car has stopped; past 88 % the stop brake too |
| Lost wheel speed (300 ms, once a link has sent one) | hard stop, latched; `WHEEL_ENCODER` |
| Past the trip speed: 1.25 m/s, or 0.75 backwards | throttle off and `overspeed_brake` (0.5) until under the limit, then it drives on; `OVERSPEED` |
| Still over the limit `OVERSPEED_WINDOW_MS` (2 s) after tripping, speeding up or steady | hard stop, latched |

Latched: the computer must disarm, then arm. The RC has no arming, so after any stop
(an e-stop, a driver fault, a lost RC or speed, an overspeed, the right stick's stop), at
power-up and whenever the mode switch moves, it stays braked until the stop is gone, a
second has passed and the left stick has left the zone it was in (`RcHold`, 22 Nov). The
computer going silent still lets RC direct keep driving: its own input is fine.

A link that has never sent a speed leaves the overspeed and lost-speed rules off
(`SpeedReport`), as a Motor-Pi on an older frame version does. The speed only feeds these
rules: on `SpeedFeedback::None` the throttle stays open loop. `0.5` is a guess, for test
4.3.

## Interface

| Module | Item | Does |
|---|---|---|
| `spine` | `Spine::new(cfg)`, `step(&inputs)` | the decisions, one call per tick |
| | `feedback_frame(...)`, `status_frame(&outputs)` | VEHICLE_FEEDBACK (send at 50 Hz), VEHICLE_STATUS (10 Hz) |
| | `mode()`, `state()`, `speed_setpoint()` | who drives; the five regions; the rate-limited speed the loop chases (m/s) |
| | `Inputs`, `Outputs` | what the board read; what it writes |
| | `SpineConfig` (and `default()`) | timeout 100 ms, `MAX_SPEED` (1.0 m/s), accel 1.5, decel 2.5 m/s², steering 0.6 rad/s... |
| | `SpeedReport` | the speed a link sends: `Known(m/s)`, or `Unknown` |
| | `DirectCmd` | an open-loop command (throttle, brake, steering), from the UART link |
| | `RcInput`, `RcSwitch` | the sticks: throttle and steering -1..1, the left stick's `middle` and `full`, the right stick (`right`), `pedal()`; the mode switch: `Computer`, `ViaRos`, `Direct` |
| | `SpeedFeedback` | `Wheel` (closed loop) or `None { full_throttle_speed }` (open loop: the effort is the speed over it) |
| | `EstopSteering`, `RcGearBrake` | the types of two of the choices below: `Hold`, `Centre`; `SpeedZero`, `FullBrake` |
| | `faults::*` | the fault bits, as `VehicleStatus.FAULT_*`; `faults::STOP` latches |
| `protocol` | `DriveCmd`, `EstopCmd`, `VehicleFeedback`, `VehicleStatus`, `WheelSpeed` | the CAN frames of `aav.dbc`: `encode()`, `decode()` |
| | `decode_incoming`, `decode_report`, `counter_step`, `frame_crc`, `crc8_sae_j1850` | frames by ID; the 4-bit counter; the CRC |
| | `Mode`, `Wheel` | `Manual`, `Rc`, `Computer`, `Test`; `Left`, `Right` |
| `fsm` | `Lifecycle`, `Safety`, `Authority`, `TestStage`, `Motion`, `Confidence`, `State` | the five regions above |
| | `Overspeed`, `OVERSPEED_WINDOW_MS` | `Clear`, or `Slowing` since when; the 2 s it has |
| | `Latch`, `TestRequest` (`allowed(confidence)`), `TEST_MAX_THROTTLE`, `TEST_MAX_SPEED`, `STANDSTILL_SPEED` | what Safety remembers; a test mode request, and whether this confidence lets it run; its limits |
| | `RcOwner`, `RcHold`, `Pedal`, `RightStick`, `RC_BRAKE_MS`, `RC_GIVE_MS`, `RC_STOPPED_MS`, `DriveMode` (`ECO_SPEED`, `ECO_REVERSE_SPEED`, `ECO_ACCEL`, `SPORT_ACCEL`) | the RC: who has the car in normal mode; the hold after a stop; the left stick's zones; the right stick; their times; Eco or Sport, each mode's speeds and ramp |
| | `Confidence::measures_speed()` | a wheel speed: the overspeed check and the test mode's speed exit work |
| | `Incoming`, `Report` | what `decode_incoming` gives (`Estop`, `Drive`); what `decode_report` gives (`Feedback`, `Status`, `WheelSpeed`) |
| | `FrameError` | `WrongLength`, `BadChecksum`, `UnknownId` |
| | `ESTOP_CMD_ID` … `WHEEL_SPEED_R_ID` | the six IDs in the table below |
| `speed_loop` | `SpeedLoop::update(target, measured, dt)` | a PI with a setpoint weight, or the LQI: a `Drive` (throttle, brake, `reverse`) |
| | `SpeedLoop::open_loop(target, full_throttle_speed)`, `open_loop_effort(...)`, `reset()`, `integral()` | with no wheel speed, the effort in a straight line, full at `full_throttle_speed`; clear the integral; read it (`aav_mpc_lag`'s estimate predicts the loop from it) |
| | `SpeedLoopConfig` (and `smooth()`, `lqi()`, `firm()`), `AntiWindup` | the gains; how the integral is bounded: `Bounds` (today) or `Clamp` |
| | `SpeedLaw`, `LqiConfig` (`MODEL`, `pedals()`) | `Pi` (the default) or `Lqi`: one signed acceleration, throttle + or brake −, never both; its gains are constants made by `pixi run python3 tools/vehicle_model.py --lqi` (TODO 3) |
| | `SpeedLoopProfile`, `UnknownProfile` | named sets (`Default`, `Smooth`, `Lqi`, `Firm`: `Smooth` with a firmer brake, TODO 163) for the sims and car days; parsing a name it doesn't know gives `UnknownProfile` |
| `encoder` | `Quadrature`, `SpeedEstimator` | quadrature decoding; speed from the time between counts |
| `watchdog` | `Watchdog` | trips when no valid command came for its timeout |
| `limits` | `slew`, `abs` | rate limiting |
| `effort` | `Effort` (`OFF`, `LEAST`, `FULL`, `new`, `from_percent`, `get`, `percent`, `is_off`, `min`; shown as `12 %`) | the throttle (29 Nov, Ben: "0 to 100 percent"): 0 off, then the share of the range that moves the car. The board's calibration turns it into the DAC's code ([firmware.md](../../../../docs/firmware.md#the-throttle-in-percent-29-nov)) |

| CAN frame | ID | Way |
|---|---|---|
| ESTOP_CMD | 0x010 | in |
| DRIVE_CMD | 0x100 | in |
| VEHICLE_FEEDBACK | 0x180 | out |
| VEHICLE_STATUS | 0x181 | out |
| WHEEL_SPEED_L, _R | 0x200, 0x201 | from the wheel sensors (`wheel-core`) |

Also used outside this workspace: `ros/can_bridge/aav_spine_bridge` and
`ros/sim/aav_spine_sim` (bench mode, `pixi run bench`).

## Two choices still open

Each is one constant in `src/spine.rs`, set to what `docs/firmware.md` proposes.
Change one only with the team.

| Constant | Set to | The 2025-26 firmware |
|---|---|---|
| `ESTOP_STEERING` | `Hold`: on any stop, the wheels stay where they are | `Centre` |
| `IDLE_BRAKE` | `0.0`: the brake lets go once the e-stop input clears | `1.0` |

`RC_GEAR_BRAKE` went on 21 Nov, with the gear switch: the right stick's stop is the RC's hard stop (22 Nov).

## Invariants

- `no_std`, no allocator, no dependencies, no hardware access.
- REP-103 units: m/s, rad, positive steering left. The throttle is an `Effort` (0..1 of
  the range that moves the car; percent inside VEHICLE_STATUS), the brake 0..1. No DAC
  code, start or cap here: those are the board's calibration.
- The computer can't drive until it sends `armed = 0`, then `armed = 1`: at power-up,
  after an e-stop, after a driver fault, after a command timeout. A glitch or a
  reboot never restarts the car by itself.
- Nothing can arm until the boot self-test passes (`Lifecycle::Running`): every
  device that stops the car answered without a fault.
- The test mode moves one actuator at a time; its throttle is forward only, at most
  `TEST_MAX_THROTTLE`, with the brake off. Leaving it always latches.
- One forward limit for every driver: `MAX_SPEED`, the same as `ego.yaml`'s `max_speed`
  (`test_vehicle.py` checks). Open-loop commands are capped at the throttle the
  open loop gives at `max_speed`: on the ESP32 (`full_throttle_speed` 0.9 since 2 Dec)
  1.0 m/s is past full, so the 700 cap itself, from 475 of 1023 where the wheels start
  (Arsh, 27 Nov).
- No valid command for 100 ms while driving: stop, full brake, latched
  (`CMD_TIMEOUT`). Also while armed but overridden (RC direct): the RC keeps driving,
  but the computer must re-arm before it drives again.
- A repeated counter is a stuck sender: not a fresh command.
- A lost RC signal in either RC position is a hard stop and latches (`RC_SIGNAL_LOST`). On
  normal, it is too when `SpineConfig::rc_fitted` (the ESP32); without a receiver (the
  bench, the simulators) a lost RC on normal changes nothing.
- The RC never drives until a second after the latest stop, power-up or mode switch
  change, and until its left stick has left the zone it was in then (`RcHold`).
- Throttle and brake are never both above zero.
- A set speed under `stopped_speed` (0.05 m/s), a creep, is a stop: the speed loop
  brakes until the car stands, then holds it (3 Dec: asked 0.01 m/s, the car coasted on
  at 0.2-0.5 m/s). Only a creep asked of a car already held still by a 0 lets the brake
  go, with no throttle (the hallway tests' "let go"). The open loop stops under it too.
- Reverse never faster than `MAX_REVERSE_SPEED` (0.5 m/s), whoever drives.
  Open-loop UART commands too: with no wheel speed their reverse throttle is capped at
  the open loop's effort at `max_reverse_speed` (622 on the ESP32 since 2 Dec, from its own start, 525); with one, cut while at or over the limit.
- `MAX_STEERING_ANGLE` (0.5 rad) and `MAX_REVERSE_SPEED` copy `vehicle.yaml`;
  `ros/bringup/aav_description/test/test_vehicle.py` checks the copies.
- `protocol` and `ros/can_bridge/aav_spine/aav_spine/can_codec.py` put the same bytes
  on the bus: `tests/vectors.rs` is generated from the Python codec. After any change
  to `aav.dbc`, follow the steps in the root `CLAUDE.md`.
- `speed_loop` and the simulator's Python port (`aav_sim_models`) agree on `../../speed_loop_vectors.txt`.

## Side Effects

None. It returns frames as bytes and `Outputs` as numbers; the board sends and drives.

## Verification

```sh
cd firmware/spine
cargo test -p spine-core
```

After changing the CAN frames: `python3 firmware/can/gen_test_vectors.py`, then
`tools/test.sh`. After changing the speed loop: `python3 firmware/spine/gen_speed_loop_vectors.py`.
