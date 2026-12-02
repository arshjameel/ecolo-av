# virtual-esp32

## Overview

The virtual car's ESP32 ([design](../../../../../docs/designs/2026-11-27_web-screens.md),
step 4): the **Rust firmware's own logic** on a laptop, so the ESP32's page gets the
hardware panel's features from `bench-core`, and Ravensim's car moves. No ROS: the node
around it is `spine-sim`'s `virtual_esp32`.

```text
 feed(bytes) ─► LegacyLink ─────────┐                ┌─► Drive: throttle, brake, reverse, steering
 press, go, alive, cal_press ─► Controls ┼─► SpineBoard ─┤   (what the stand-in devices were told)
 start_test ─► Run ─────────────────┘   (spine-core) ├─► the uplink's bytes, the status lines
                                                     ├─► Recorder ─► judge, step responses
                                                     └─► Live (graphs), Measure (odometer)
```

| Part | From |
|---|---|
| the board: clock, no e-stop, a wheel counter turned by the measured speed | `parts::LaptopBoard` (here) |
| the devices: a healthy Jrk, DAC and expander | `spine-board`'s `StandInBus` |
| the bridge's serial line, both ways | `parts::ByteQueue`, `ByteSink` (here), into `LegacyLink` |
| the spine, the test mode, LIMP and jog's rules | `spine-board`'s `SpineBoard`, `spine-core`, `legacy-link`'s `SteerCal` |
| the page's tabs, tests, recording, verdicts, graphs, odometer | `bench-core` |
| the status lines | `status-lines`; their cadence ported from the board program's `report.rs` |

## The page: the hardware panel's features (28 Nov)

Ben, 28 Nov: "the hardware screen allows incremental speed up and slow down and steering
and stuff. that seems better then the website. we need all the features in the web
interface". `http://127.0.0.1:8766/bench`. Each feature goes through `bench-core` and the
spine's own test mode, never around it, so the same caps hold (throttle at most 15 % effort,
forward only, out of the test mode above 0.5 m/s).

| Hardware panel (`hw_panel`) | Web page | State |
|---|---|---|
| SPEED + / − (`speed_step` 0.1 m/s, keys ↑ ↓ + −), up to the gate's cap | SPEED + / − (0.05 m/s, the same keys), up to 0.4 m/s; a small speed hold (PI) in `bench-core` turns it into the test mode's throttle | ✅ built; on stands only |
| ◀ ▶ (`steer_step` 0.05 rad, keys ← →) | ◀ ▶ (0.05 rad, ← →), within the spine's 0.5 rad | ✅ built |
| CENTRE (C): straighten at a creep, then speed 0 | CENTRE (C): steering 0, speed 0 (the test mode steers at a standstill: no creep needed) | ✅ built |
| STOP (S): speed 0 | STOP (S): speed 0 | ✅ built |
| GO held (Space or the button); 0.5 s of zeros after release | GO held (pointer or Space): `go` every 50 ms on the drive socket (`/drive`, 29 Nov, D3); none for 100 ms and the spine holds (brake on); GO released (`up`): held at once | ✅ built |
| — (the window's heartbeat) | the page's heartbeat (`alive`) every 250 ms on the same socket: none for 1 s, or the socket closed (a closed tab, a lost WiFi), and the spine leaves its test mode; the asked speed is forgotten | ✅ built |
| E-STOP (E): `/safety/estop` | E-STOP (E): latched in `bench-core`, ORed into the spine's e-stop input (`SpineBoard::page_estop`); RELEASE once GO is let go | ✅ built |
| zeroed by an e-stop, a takeover, a source change, the gate off, an unseen speed; GO pressed again | zeroed by an e-stop or the spine leaving its test mode (too fast, a stop); GO pressed again | 🟡 the takeover and `/system/source` are twist_mux's and the Pi's: on the ESP32 the spine refuses its test mode while the Pi link streams (told on the page) |
| the gate: SIM, BENCH, REAL on stands, caps | the spine's test-mode caps, and a speed only on stands | ✅ built |
| asked against seen | asked / measured on Drive, live; and what was sent to the spine | ✅ built |
| `--stands` | on stands: Ravensim's jacks (`pixi run jacks up --sim`); on the car later, the RC switch | ✅ virtual car |
| Calibration: LIMP (L), HOLD (H), STEP ← → (25 counts), MARK 1 2 3, CHECK (K), END (O), CLEAR | the same keys and buttons, into legacy-link's `CalRequest` (`Limp`, `Jog`, `Off`); its rules are `SteerCal`'s | ✅ built |
| ON STANDS, STILL (a person's word for an unknown speed) | left out: the ESP32 counts its wheels; with no wheel speed the tab refuses ("the speed isn't known") | ⬜ left out |
| the limits from the marks; the file to copy | the limits, the warnings and the lines to copy, on the tab | ✅ built |
| the lock-to-lock check (stops on resistance) | the same check, ported (`bench-core::calibration::Sweep`) | ✅ built |
| GRAPHS: the hops (ego, the mux, the Pi's frames, the ESP32's `rx`, the uplink, the IMU), FREEZE (P) | speed, steering and (29 Nov, Ben: "braking in the esp32 graph") the brake, asked against measured, 30 s at 20 a second, FREEZE (P), a crosshair. The hops need ROS: the Orin page's **Hops** tab | 🟡 the ESP32's own half |
| MEASURE: the odometer, the tape typed in, the `wheel_diameter` check, RESET (R), SAVE (W) | the same, against the wheel counter's `metres_per_count`; SAVE downloads the lines | ✅ built |
| the ladder page | the Tests tab: the hardware tests; the software rungs are the Orin page's (W4) | ➖ elsewhere |
| Tab: the next page | Tab (Shift-Tab back) | ✅ built |
| watch-only on the real car's map page | writes only on the simulator's clock and from this computer; on the real ESP32 only with `wifi-control` (W1) | ✅ built |
| the little robot | left out: the raylib window's art | ⬜ left out |

**The spine moves one actuator at a time** (spine-core's test mode): while the steering
turns to a new step, the throttle is 0 and the brake on. A steering step at speed
brakes the wheels for its slew (0.05 rad at 0.6 rad/s: about 80 ms).

## Interface

| Item | Does |
|---|---|
| `VirtualEsp32::new(Settings, boot_id)` | boots it: the devices checked, `init()` |
| `Settings { frame_version, wheel_speed }` | `FrameVersion::V1` (today's car) or `V2` (2, 3, 4); the spine measures the speed (`true`, default) or not, as today's board |
| `feed(bytes)` | the bridge's bytes, any split |
| `press(Press, now)`, `go(now)`, `let_go(now)`, `alive(now)` | the Drive tab (`bench-core`'s `Press`), GO's heartbeat, the page's |
| `beat(Beat, now)`, `page_closed(now)` | the drive socket's messages (`go`, `up`, `alive`), and the socket closing: out of the test mode, the asked speed forgotten |
| `cal_press(CalPress, now)`, `leave(now)` | the Calibration tab; the page let go |
| `measure_reset()`, `set_tape(metres)` | the Measure tab |
| `start_test(test, now)`, `test_heartbeat(now)`, `stop_test()` | a hardware test (`BenchTest`), held like a button; `Err(TestRefused)` off stands or busy |
| `tick(now, Measured) -> TickOut` | one 10 ms tick: `outputs` (the spine's), `drive` (the devices'), `uplink` bytes, `lines` (JSON status lines) |
| `Measured { speed, steering, brake, on_stands }` | what the simulator measured |
| `controls`, `live`, `measure`, `position`, `estop`, `running`, `outcome`, `last`, `trace`, `step_responses(Actuator)`, `max_steering`, `metres_per_count` | for the page |
| `page::Page::route` | the routes (`page.rs`'s table): `/bench`, `/bench.json`, `/live.json` (each point's speed, steering and brake, asked and measured, and the throttle), `/trace.json`; the drive socket `GET /drive` (`Reply::Drive`); `POST /press`, `/go`, `/go/stop`, `/alive`, `/cal`, `/leave`, `/measure/*`, `/test/*` (the GO and heartbeat posts kept for curl and the tests) |
| `page::bench_page`, `with_look` | the page as served: the AAV pages' shared look put in (`AAV_CSS`, `RAVEN`, `AAV_JS`) |
| `ws::read_frame`, `pong_frame`, `CLOSE_FRAME` | the browser's masked frames read back (125 bytes at most, never split), the answers |

## The look (29 Nov)

The page wears the AAV pages' one look, shared with the Orin's page
(`firmware/spine/boards/esp32-umod/web/`, design `docs/designs/2026-11-29_test-layers-and-website.md`,
section 6): Carleton red #E91C24 on the header, the active tab and GO; black, white,
greys; the computer's own sans; each status colour with its word; SUN for sunlight.
The header: our own raven and AAV, the car (SIM or CAR), the e-stop, the board's link.

| Part | Bytes (29 Nov) |
|---|---|
| `aav.css` | 4,312 |
| `raven.svg` | 478 |
| `aav.js` | 551 |
| the three together (a test keeps them under 6 KB, for the board's flash) | 5,341 |
| `bench.html` before them | 21,259 |

![The bench page, Drive](../../../../../docs/img/web-esp32-bench.png)

## Invariants

- **Nothing here decides what is safe.** Each press is the spine's own request
  (`SpineBoard::request_test`, `LegacyLink::request_calibration`, `SpineBoard::page_estop`);
  the spine and the link refuse what they refuse. The page's own rules are `bench-core`'s:
  hold GO (100 ms), the page's heartbeat (1 s), a speed only on stands, the e-stop latched.
- The firmware crates are used unchanged, from `firmware/spine/crates/`.
- Differs from today's ESP32 on purpose: the spine measures the speed (the test mode's
  throttle needs one), no RC receiver is fitted, and the devices always answer.
- While limp, `drive.steering` is where the wheels are (the motor is off). The
  calibration's position is the measured steering, in the steering actuator's counts.
- `bench-core`'s `Controls` checks the spine took each entry (`Exit`, `Enter`) and starts
  again when it left. The spine refuses the entry while the Pi link streams: every UART
  frame counts as armed, so the computer drives (TODO 300). With no Pi link it enters.
- A test's recording holds its moves only, not the stop that ends it.

## Side Effects

None: it decides and formats. The node moves Ravensim's car.

## Verification

```sh
cd ros/sim/aav_spine_sim && cargo test -p virtual-esp32
```

`colcon test --packages-select aav_spine_sim` runs it too (CMake test `virtual_esp32`).
