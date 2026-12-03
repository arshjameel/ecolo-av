# Web screens: the ESP32's page and the Orin's page

Ben, 27 Nov: "on the esp32 we should have the very simple vehicle controls and the go slack
and measurement stuff and then the rest should be a stream of data to something else. Then
on the orin we will have the website that contains the graph of what is being sent to the
cortex and the esp32."

| | |
|---|---|
| State | **Steps 1 and 2 built** (27 Nov, on the virtual car): `aav_web`, aav_hud's `web-app` ([README](../../ros/hud/aav_hud/README.md#node-web-aav_web-the-orins-web-page-read-only-unless---drive)). Steps 3 and 4 built (`bench-core`; the virtual ESP32's page, 28 Nov, with every hardware-panel feature the spine can carry out); steps 5-6 not started |
| Replaces | nothing yet: the raylib hardware page and test bench **stay** beside it (Ben: "Maybe keep both for now") |
| Not changed | the in-car HUD stays raylib on the Pi (CLAUDE.md, Screens) |
| Open | W1-W5 at the bottom |

## 1. The picture

```text
                       ┌──────────────── browser (laptop, car screen) ───────────────┐
                       │   ESP32 page: controls, LIMP,      Orin page: graphs,       │
                       │   measurements, hardware tests     car status, ROS live     │
                       └──────────▲──────────────────────────────▲───────────────────┘
                                  │ HTTP + WebSocket             │ HTTP + WebSocket
   ROS ─► ego ─► /ego/actuator_cmd ─► CORTEX bridge ─UART─► ESP32 │
                 │                         │                 │   │
                 └────── the Orin page reads all three ──────┴───┘
                    what ROS asked · what CORTEX sent · what the ESP32 did
```

| Computer | Its page does | Its page never does |
|---|---|---|
| **ESP32** | simple controls, LIMP, measurements, the hardware tests; streams its lines | plan, drive a route, keep history |
| **Orin** | graphs that compare the three hops; the car's status; ROS live or not; **the Drive tab** (29 Nov, D1: through ROS's buttons slot, with its launch switch) | send a command around ego, the gate or the spine |

Both are HTML5 and JS (plain files, uPlot for graphs), so the same page runs in any browser.

## 2. The ESP32's page

Today's `wifi-status` page (read only) gets three new tabs.

| Tab | What | Writes? |
|---|---|---|
| **Status** | today's page: steering, brake, throttle graphs; health; I2C scan | no |
| **Drive** (was Controls) | the hardware panel's drive page (28 Nov): SPEED + / − in steps, ◀ ▶ in steps, CENTRE, STOP, BRAKE ON / OFF, **GO held** to move, E-STOP (latched) and RELEASE; asked against measured, live. GO and the heartbeat over one WebSocket, `/drive` (29 Nov, D3) | **yes** |
| **Calibration** | the panel's calibration page: LIMP, HOLD, STEP, MARK left / centre / right, the limits to copy, the lock-to-lock CHECK | **yes** |
| **Graphs** | 30 s of speed and steering, asked against measured; FREEZE | no |
| **Measure** | the panel's MEASURE: the odometer, a tape typed in, the wheel counter's check; and the board's short trace in RAM (10 ms a sample) with each step response (TODO 285) | RESET only |
| **Tests** | the hardware side of the ladder: each test is a fixed sequence of moves + a recording + a pass/fail rule | yes |

### The hardware panel's features on the page (Ben, 28 Nov)

Ben: "its cool but can be better. the hardware screen allows incremental speed up and slow
down and steering and stuff. that seems better then the website. we need all the features
in the web interface". Every feature is `bench-core`'s and goes through the spine's own
test mode, so the same caps hold. The full table, feature by feature:
[virtual-esp32's README](../../ros/sim/aav_spine_sim/crates/virtual-esp32/README.md#the-page-the-hardware-panels-features-28-nov).

| Panel feature | On the ESP32's page | Why it differs |
|---|---|---|
| Speed in 0.1 m/s steps, up to 1.0 (SIM) or 0.3 (stands) | 0.05 m/s steps, up to 0.4; a PI in `bench-core` gives the test mode's throttle | the test mode takes a throttle, not a speed, and leaves above 0.5 m/s |
| CENTRE creeps to straighten | CENTRE steers at a standstill | the test mode moves the steering on its own |
| a takeover, a source change zero the buttons | the spine refuses its test mode while the Pi link streams | twist_mux and `/system/source` are the Pi's, not the ESP32's |
| E-STOP publishes `/safety/estop` | latched on the page, ORed into the spine's e-stop input | the ESP32 has no ROS |
| GRAPHS: the hops | the ESP32's own asked and measured | the hops are the Orin page's (they need ROS) |
| MEASURE checks `wheel_diameter` | checks the wheel counter's `metres_per_count` | the number the firmware uses |
| ON STANDS, STILL; the robot | left out | the ESP32 measures its speed; the robot is raylib art |

The test mode moves one actuator at a time: a steering step brakes the wheels while it
turns (about 80 ms a step).

### The rules for the writes

| Rule | Why |
|---|---|
| A separate feature, `wifi-control`, **off by default**, never in the car-day build | as `wifi-update` today |
| Hold to move: the browser sends `go` every 50 ms on the drive socket (`/drive`, D3); none for 100 ms: STOP | the same 100 ms rule as the Pi link |
| The page's own heartbeat (`alive`) every 250 ms on the same socket; none for 1 s, or the socket closed: out of the test mode, the calibration ends, the asked speed forgotten | a closed tab, a frozen laptop or a lost WiFi lets the car go |
| The HTTP posts `/go`, `/go/stop`, `/alive` kept | for curl and the tests; the page uses the socket |
| E-STOP latches on the board; RELEASE only with GO let go | a tap can't be undone by a held button |
| Only when **stopped and on stands** (a mode the RC switch selects, or no Pi link) | a page can't start the car mid-drive |
| Speeds capped low (0.4 m/s asked, the test mode's throttle 0.15 and its 0.5 m/s exit); steering clamped 400-3500 counts at 300 counts/s | the spine's test-mode limits, and the calibration page's, reused |
| RC and the e-stop always win | the spine's own order, unchanged |
| The deciding is in a `no_std` crate, `bench-core` (tested on a laptop); the board only moves pins | "keep the maths out" |
| **On the real car: the hardware lead decides** whether to flash `wifi-control` | it is their board |

### The stream

Everything else goes out as a stream, as today: the JSON status lines over `/ws`. The ESP32
keeps no history beyond a measurement's buffer (a few seconds; it has 520 KB of RAM).

## 3. The Orin's page

A Rust program (axum). It reads three things and lines them up in time:

**Changed 29 Nov (D1): no longer read only.** The Drive tab sends the hardware panel's
buttons through ROS's buttons slot, as `hw_panel` does:

| Rule | How |
|---|---|
| Off unless a launch switch turns it on | `aav_web --drive`; `web.launch.py drive:=` (false: the car); `sim.launch.py web_drive:=` (true: the simulator) |
| Never around ego, the gate or the spine | it publishes only `/drivers/buttons/cmd_vel` (twist_mux 45) and `/safety/estop` (true only) |
| The panel's rules, its own code | panel-core's `Buttons` and `gate`: speed only on SIM and BENCH; an e-stop, a takeover or a source change zeroes it |
| GO held | the browser's heartbeat every 50 ms; none for 0.2 s: let go, then 0.5 s of zeros |
| From the page itself | `POST /api/drive?do=`: an `Origin` must be the page's own host |

| Hop | From |
|---|---|
| What ROS asked | `/ego/actuator_cmd` |
| What CORTEX sent | the bridge's frames (its counters, and the uplink it gets back) |
| What the ESP32 did | the ESP32's `/ws` stream, **straight from the board** over WiFi |

| Tab | Shows |
|---|---|
| **Hops** | the three graphs on one time axis: steering, throttle, brake; the delay between hops; dropped frames |
| **Car** | which sensors are live, the localizer's health, the source (REAL / SIM / BENCH), the e-stop, the gate |
| **ROS** | each topic in `docs/interfaces.yaml`: expected rate, the rate it has now, last seen. Red when it falls under |
| **Tests** | the software rungs of the ladder (later: W4) |

"Monitor ROS in a meaningful way": compare what runs against the contract, as `pixi run
check` already does. A topic that's missing or slow means something; a raw list of topics
doesn't.

## 4. The virtual car: the same pages

Everything is a drop-in, so the virtual car serves the same two pages.

| Real car | Virtual car |
|---|---|
| ESP32 page on the board | the fake ESP32 (`esp32_page.py`, `127.0.0.1:8766`) serves the same HTML, with Controls, Measure and Tests **on** |
| Orin page on the Orin | the same Rust program on the Mac ("the fake Orin"), reading the fake ESP32 and Ravensim's ROS |

On the virtual car, the full hardware test suite can run from the ESP32's page: speed up,
turn left, turn right, LIMP, each test's trace. Ravensim's car moves.

So the tests behave the same in both, the fake ESP32 runs **`bench-core` itself** (the same
Rust), not a Python copy (W2).

## 5. Steps

| # | Step | Done when |
|---|---|---|
| 1 | The Orin page, read only: **Car** and **ROS** tabs, on the virtual car | on the Mac, a stopped sensor turns red within 2 s. ✅ 27 Nov: built; ROS 65 of 65 live, 0 problems (the 2 s test not run) |
| 2 | The **Hops** tab: the ESP32's stream + `/ego/actuator_cmd` + CORTEX's frames | a turn in Ravensim shows on all three graphs, with the delay. 🟡 27 Nov: the graphs and verdicts built (panel-core's); the delay between hops not yet shown; the mux hop NO DATA in Ravensim (TODO 286a) |
| 3 | `bench-core`: the measurements (the trace buffer, step response) and the tests' sequences; laptop tests | `cargo test`. ✅ 27 Nov: 20 tests; the buttons become spine-core's `TestRequest` (its hardware test mode) and legacy-link's `CalRequest::Limp`, so the safety rules stay the spine's |
| 4 | The fake ESP32 runs `bench-core`; its page gets Controls, Measure, Tests | from the page: creep, turn, LIMP, a step response, in Ravensim. Found 27 Nov: today's fake (`sim_esp32`) is the 2025-26 C++ in Python, with no test mode; the fake that can run `bench-core` is the Rust spine (`spine-core` + `legacy-link`) on the bridge's frames: W2. ✅ 28 Nov: built (`esp32_impl:=rust`, `virtual_esp32`; page `/bench`). From the page in Ravensim (curl, as the page): creep on stands, turn to 0.25 rad, LIMP, and the steering step test (pass: delay 100-150 ms, rise 330-570 ms); brake travel and throttle spin-up pass too; `pixi run check virtual` 0 failed. The test mode starts only with no Pi link (the UART's frames keep the computer armed). ✅ 28 Nov night: every hardware-panel feature (the table in section 2), in Ravensim from the page's endpoints: speed steps held within 0.03 m/s (0.4 asked, 0.42 seen), steering 0.05 a press, GO let go braked in 10 ms, the heartbeats gone braked in 100 ms and left the test mode at 1 s, E-STOP latched, the lock-to-lock check PASSED, the tape check PASS / CHANGE |
| 5 | The real ESP32: `wifi-control`, bench first, no car | the hardware lead says yes (W1) |
| 6 | The Orin page's **Tests** tab (the software rungs) | W4 |

The raylib hardware page and test bench stay until the HTML ones have been used for a while (W3).

### Step 4's plan (27 Nov)

Today's virtual ESP32 (`sim_esp32`) is the 2025-26 C++ in Python: it has no test mode, so
it can't run `bench-core`. The one that can is the Rust firmware's own logic on a laptop.

| Part | From |
|---|---|
| the bridge's frames in (local TCP, as `sim_esp32` today) | `legacy-link`'s parser, versions 1-4 |
| the spine | `spine-core` (its test mode) and `legacy-link`'s `SteerCal` (LIMP) |
| the page's buttons and tests | `bench-core` |
| the status lines and the page | `status-lines`; the board's `page.html` plus the new tabs |
| the outputs to Ravensim | `/vehicle/sim/spine_outputs`, as `spine_sim` sends them |

A new node beside `spine_sim` in `aav_spine_sim` (Rust), `esp32:=rust` to choose it; the
C++ stand-in stays the default until the new one matches it on `pixi run check virtual`
and the ladder's rung 1.

## 6. Open questions

| # | Question | My pick |
|---|---|---|
| W1 | Writes on the real ESP32's page (Controls, Tests): flash `wifi-control` on the car? | the hardware lead's call; bench only until they say |
| W2 | The fake ESP32 runs `bench-core`: a small Rust program beside Ravensim, or Python calling it (PyO3)? | a small Rust program (Rust first): the plan above |
| W3 | When do the raylib hardware page and test bench go? | after a car day on the HTML ones |
| W4 | The ladder's software rungs: on the Orin page, or a laptop page? | the Orin page, run only on SIM (the ladder already never moves the real car) |
| W5 | Does the Orin page reach the ESP32 over WiFi on the car (the ESP32 joins the car's WiFi)? | yes; if WiFi delays the tick, CORTEX's uplink only |
