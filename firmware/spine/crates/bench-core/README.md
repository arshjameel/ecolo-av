# bench-core

## Overview

The ESP32 page's bench ([design](../../../../docs/designs/2026-11-27_web-screens.md), step 3):
what its **Drive, Calibration, Graphs, Measure** and **Tests** tabs do, as plain `no_std`
Rust with no hardware and no web server. Tested on a laptop.

Since 28 Nov it carries the hardware panel's features (`aav_hud`'s panel-core: its
buttons, calibration page, steering limits, lock-to-lock check and MEASURE page), ported
to the board in ms and counts (Ben: "we need all the features in the web interface").

```text
 SPEED +/−, ◀ ▶, CENTRE, STOP, BRAKE, E-STOP ─┐
 GO held (50 ms heartbeat), the page's (250 ms) ┼─► Controls ─► spine-core TestRequest (the test mode)
 LIMP, HOLD, STEP, MARK, CHECK, END ──────────┘      │    └──► legacy-link CalRequest (SteerCal)
                                                     └──► the page's e-stop (ORed into the e-stop input)
 each tick: Sample ─► Recorder<N> ─► judge(test) ─► Pass / Fail / NotMeasured;  step::respond
            Point  ─► Live<N> (the graphs);  speed ─► Odometer ─► wheel_check(tape)
```

**Nothing here decides what is safe.** Every press becomes one of the spine's own
requests; the spine and the link refuse what they refuse, RC and the e-stop win. The page
adds only its own rules: **hold GO to move** (100 ms without a heartbeat: `Hold`), **the
page's heartbeat** (1 s without it: out of the test mode), **a speed only on stands**, and
a **latched e-stop**.

## Interface

| Item | Does |
|---|---|
| `controls::Controls` | `new(CalSettings)`; `press(Press, now, max_steering)`, `go(now)`, `let_go(now)`, `alive(now)`, `cal_press(CalPress, now, &Car)`, `leave(now)`; `tick(now, &Car)` → `Command { test, cal, estop }`; the asked values, `driving`, `refused`, `zeroed`, `sent` |
| `controls::Press` | `SpeedUp`, `SpeedDown` (0.05 m/s, up to 0.4), `Left`, `Right` (0.05 rad), `Centre`, `Stop`, `BrakeOn`, `BrakeOff`, `Estop`, `Release`; `name()` / `from_name()` as the browser sends them |
| `controls::Car` | what the board's latest tick says: speed, the spine's steering target, in the test mode, an e-stop, `Where`, the steering's counts, `SteerCal`'s state |
| `controls::Where` | `OnStands` (a person said so) or `OnTheGround` |
| `controls::Refused`, `Zeroed` | why less was done (`NotOnStands`, `NoSpeed`, `SpineRefused`, `GoHeld`); why everything went to 0 (`Estop`, `LeftTestMode`) |
| `calibration::CalPage` | `press(CalPress, now, &CalSituation)`, `tick(now, &CalSituation)` → `Option<CalRequest>`; `mode()`, `marks()`, `limits()`, `checked()`, `note()` |
| `calibration::limits(Marks)` | `steering_limits.py`'s rules (no wheel angles): `Limits { centre, lo, hi, half, sign, warnings }` or `MeasurementError` |
| `calibration::Sweep` | the lock-to-lock check: `start`, `step(now, position, CalState)` → the jog target; `Outcome::Passed` or `Stopped { leg, why }` |
| `live::Live<N>` | `push(Point)` each tick (one kept every 50 ms), `since(ms)`: the graphs' ring |
| `measure::Measure` | `odometer` (`update(speed, now)`, `distance`, `top`, `mean()`, `gaps`), `tape`, `reset()`, `check(metres_per_count)` → `WheelCheck` |
| `trace::Recorder<N>` | `start(now, for_ms)`, `push(now, Sample)` each tick, `samples()`; full or time up: `Done` |
| `trace::Sample` | steering asked and measured (rad), brake asked and measured (0..1), throttle, speed |
| `step::steps`, `step::respond` | `tools/step_response.py`'s rules, in ms: the steps, and each one's delay, rise and end (`Err(Why)` where the samples can't say) |
| `hardware::BenchTest` | `SteeringSteps`, `BrakeTravel`, `ThrottleSpinUp` (on stands): their moves and lengths |
| `hardware::Run` | `start(test, now, Where)`, `heartbeat(now)` while RUN is held, `tick(now)` → the move's `TestRequest`, `Hold` once done or let go |
| `hardware::judge` | the verdict from the recording: `Pass`, `Fail { step, why }`, `NotMeasured(why)` |

| While GO is held | Becomes |
|---|---|
| a steering the spine isn't at | `TestRequest::Steering` (the spine slews at 0.6 rad/s) |
| a speed, on stands | `TestRequest::Throttle` (an `Effort`) from a PI (`KP`, `KI` 0.05), at most `TEST_MAX_THROTTLE` (15 %); `Brake(0.0)` (coast) when faster than asked |
| BRAKE ON / OFF | `Brake(1.0)` / `Brake(0.0)` |
| nothing | `Hold` |

| Test | Moves | Passes when |
|---|---|---|
| steering steps | centre, +0.2, -0.2, centre rad (1.5 s each) | each step 90 % of the way, ending within 0.03 rad |
| brake travel | off, on, off (1.5 s each) | each step 90 % of the way, ending within 0.1 |
| throttle spin-up | creep 8 % effort (493 of 1023 on today's car: over the start) for 3 s, then hold 2 s; on stands | the wheels pass 0.1 m/s and end under 0.05 m/s |

## Invariants

- Only the spine's own requests go out: `TestRequest` (throttle at most
  `TEST_MAX_THROTTLE`, forward only), `CalRequest` (`Limp`, `Jog`, `Off`), and the page's
  e-stop, which only adds a stop. No target of its own reaches a device.
- GO, or a test run, stops (`Hold`) 100 ms after its last heartbeat. No page heartbeat for
  1 s: `Exit`, and the calibration ends.
- An e-stop, or the spine leaving its test mode while GO is held, zeroes the asked speed;
  GO must be let go and pressed again. RELEASE only with GO let go.
- A speed and the throttle test need `Where::OnStands`; otherwise `Hold` and
  `Refused::NotOnStands`. `SPEED_MAX` (0.4) stays under `TEST_MAX_SPEED` (0.5).
- The calibration asks nothing with an e-stop, the car moving or its speed unknown, or no
  position, and a mode it asked for ends; jog targets stay in `jog_min`..`jog_max`; the
  check's inside the limits from the marks, and it stops at the first sign of resistance.
- The calibration needs the test mode off (`SteerCal` refuses while a test drives): a
  calibration press leaves it first; GO ends the calibration.
- `calibration::limits` follows `steering_limits_vectors.json`'s rules (its first case is a
  test here), without the wheel angles.
- No allocation. `judge` copies up to 640 samples onto the stack (about 7.5 KB).

## Side Effects

None: it decides what to ask. A board program (`wifi-control`, off by default, the
hardware lead's call: W1) or the virtual car's ESP32 carries the requests out.

## Verification

```bash
cd firmware/spine && cargo test -p bench-core
```

The virtual car's ESP32 (`virtual-esp32`, `esp32_impl:=rust`) runs it; no board program yet.
