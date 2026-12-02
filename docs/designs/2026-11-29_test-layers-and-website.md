# Test layers and one good-looking website

**Status:** Proposed, 29 Nov. D1-D5 answered by Ben, 29 Nov (section 7). Steps 1, 2 and 4 built 29 Nov (section 8).
**Builds on:** [web screens](2026-11-27_web-screens.md), [proving it](../proving-it.md), [the test ladder](../wrap-up.md).

## 0. Ben's words (28-29 Nov)

> "We have so many layers that we need to find easy ways to test. So at the esp32 we are at a
> physical hardware level. We have control over the actuators. So we need the ability to talk
> directly to each actuator in increment or typed values? or let the car and tires go limp so we
> can turn them and lock in some measurements of lock to lock on the steering for example. We
> also need the ability to see what commands are comming through the cortex like the graphs for
> left right and break and acceleration. [...] On the orin we have again all the same stuff as
> the esp32 including hardware control, testing and then a 3rd screen that is related to ros and
> all the connections type thing. We need to be able to test on a bench then test outside using
> like step functions to find out the acceleration and deceleration and top speed and create a
> map. We need to work our way up the stack. [...] Then we need to be able run the tests on teh
> car itself and compare the results and return the physics in the simulation until they match."

> "lets deisng a good looking webiste like using carletons themes and or raven them from
> carleton. lets make it look pro like."

## 1. The picture

```text
   layer 3  ROS on the Orin      ─ the ROS screen: every topic, every hop, the delays
   layer 2  the Orin's hardware  ─ the same controls and tests as the ESP32, from the top
   layer 1  the ESP32            ─ each actuator by step or typed value, LIMP, lock-to-lock,
                                   the CORTEX's commands as graphs, bench tests
   ────────────────────────────────────────────────────────────────────────────────────
   each layer runs in four places:   virtual  →  bench  →  stands / floor  →  outside
   and the car's results go beside the simulator's until the physics match
```

**The rule:** a layer's tests pass on the car before we trust the layer above it.

## 2. Each layer

| Layer | Controls | Watch | Tests | Where it lives today |
|---|---|---|---|---|
| **1. ESP32** | each actuator: + / − steps or a typed value; LIMP; HOLD; mark lock-to-lock; GO held; E-STOP | what the CORTEX sends: steering, throttle, brake, as graphs; what the board did | steering steps, brake travel, throttle spin-up; on the bench, on stands, on the floor | ✅ the virtual ESP32's page (`/bench`, 28 Nov); ⬜ on the real board (step 5: the hardware lead's yes) |
| **2. The Orin, hardware** | the same buttons, sent through ROS's buttons slot, then ego and the spine: never around them | the three hops: what ROS asked, what the CORTEX sent, what the ESP32 did | the same tests as layer 1, plus the ground tests: steps of throttle and brake for acceleration, braking, top speed | 🟡 the raylib hardware panel; the Orin's web page has no controls yet (see 6, D1) |
| **3. ROS** | none (read only) | every topic against `docs/interfaces.yaml`, each node live, the delay between hops | the ladder's rungs 1-9 and S | 🟡 the Orin's page CAR, ROS, HOPS tabs; ⬜ TESTS tab (step 6); ⬜ started on the car (TODO 310) |

## 3. The four places

| Place | What it proves | Today |
|---|---|---|
| **Virtual** (Ravensim + the virtual ESP32) | the framework works and the tests cover everything | ✅ `pixi run dry-run`, `ladder all --sim`, in one simulator on screen (TODO 309) |
| **Bench** (the boards on a desk, no car) | the wiring, the links, the safety stops | 🟡 `esp32-bench.md`; the Rust firmware not flashed yet |
| **Stands / floor** | the actuators move as asked; the wheels' start | 🟡 rung 1 (phase A); Arsh's start measurements (475, 525) on stands |
| **Outside** (the lot) | acceleration, braking, top speed, steering on the ground: the car's map | ⬜ rungs 2-4 on the car |

## 4. The map the car builds, and matching the simulator

"Create a map" means two maps. We want both.

| Map | How | Used by |
|---|---|---|
| **The speed map**: effort (0-100 %) to speed, and braking, on the ground, both ways | step tests outside (rungs 2-3 on the car): hold an effort, record the speed | the firmware's open loop and ego's speed loop; Ravensim's motor model |
| **The site map**: the lot and the campus, for localization | a drive with the lidar (NDT) | localization |

**Matching the simulator:**

1. Run a test on the car and record everything (a bag).
2. Run the same test in Ravensim, from the same start.
3. Put the two side by side: the same graphs, the same numbers.
4. Change Ravensim's physics (`vehicle.yaml`: mass, lags, the start, drag) until the gap is under the test's mark.
5. Keep the bag: next time, replay it against the simulator without the car.

## 5. What we add to every layer

| # | What | Why |
|---|---|---|
| 1 | **Safety first, every time**: e-stop, GO let go, a lost link, a stale sensor | each must stop the car; none can be turned off |
| 2 | **The delay between layers**, on the graphs | each hop adds some; the controllers need to know how much |
| 3 | **Faults on purpose** on the car, as in the simulator | unplug a sensor, drop a link: does it stop? |
| 4 | **A recording of every car run** | replay later without the car |
| 5 | **A sign-off per layer** | the layer above is tested only once this one passes |

## 6. The website

### The look

| Part | Choice | Source |
|---|---|---|
| Red | Carleton red **#E91C24** (Pantone 185), for the header bar, the active tab, the important buttons | [Carleton logo guide, 2023](https://carleton.ca/brand/wp-content/uploads/sites/155/22-307-Carleton-Logo-Guide-2023.pdf) |
| Black and white | the text and the background; greys between | the same |
| Font | the computer's own sans (Helvetica, Arial, system-ui): Carleton's Helvetica Now is a paid font, and the ESP32 has no room for one | [carleton.ca/brand](https://carleton.ca/brand/) |
| Status colours | green OK, amber WAIT, red STOP, each with a word as well, never colour alone | ours |
| The mark | **our own raven** drawing beside "AAV". Carleton's logos and the Ravens' raven are the university's: we ask University Communications before using one | [Brand Identity Policy](https://carleton.ca/secretariat/wp-content/uploads/sites/158/Brand-Identity-Policy.pdf), [Ravens brand guide](https://goravens.ca/wp-content/uploads/Ravens-Brand-Guide.pdf) |
| Reading | large text, left aligned, short labels, tables, no walls of text: the docs' own rule | `CLAUDE.md` |
| Outside | a high-contrast mode for sunlight | ours |

### One style, two sizes

| Page | Size | What it gets |
|---|---|---|
| **The ESP32's** | small: it lives in the board's flash | one small stylesheet: the header, the tabs, the buttons, the graphs drawn by hand |
| **The Orin's** | no limit | the same stylesheet plus the full layout: side bar, cards, uPlot graphs |

Both share the header (the red bar, the raven, the car's state: SIM / BENCH / CAR, e-stop, link), the tabs, and the buttons, so a person moving from one to the other knows where everything is.

### As built (29 Nov)

| The ESP32's page (the virtual car's) | The Orin's page |
|---|---|
| ![ESP32 bench, Drive](../img/web-esp32-bench.png) | ![Orin, Car](../img/web-orin-car.png) |
| ![ESP32 bench in SUN mode](../img/web-esp32-bench-sun.png) | ![Orin, Drive](../img/web-orin-drive.png) |

The shared parts live in `firmware/spine/boards/esp32-umod/web/` (`aav.css`, `raven.svg`,
`aav.js`: 5.3 KB). Each page puts them in at its three markers.

### The pages

| Tab | ESP32 | Orin |
|---|---|---|
| **Drive** | ✅ (28 Nov) | the same, through ROS (D1) |
| **Calibration** | ✅ | the same |
| **Graphs** | the board's own | the three hops |
| **Measure** | ✅ | the same |
| **Tests** | the hardware tests | the ladder: each rung, the car beside the simulator |
| **ROS** | none | every topic, every node |

## 7. Decisions (Ben, 29 Nov)

| # | Question | Ben's answer |
|---|---|---|
| D1 | Hardware control on the Orin's page (decided read only on 26 Nov)? | **Yes, through ROS's buttons slot** (priority 45, as the hardware panel), so ego, the gate and the spine's rules still stand between a button and the car. On the car only once the team says so |
| D2 | The raven? | **Our own now, and ask** University Communications about the official one |
| D3 | GO over a WebSocket instead of HTTP heartbeats? | **WebSocket**: the same 100 ms stop when it goes quiet |
| D4 | The speed loop on the ESP32 (it needs the wheel speed there)? | **Keep it on the Pi** for now: "We would need to connect the canbus to the esp32 and I think its connected to the orin." The ESP32 stays open loop |
| D5 | The ESP32 page's size budget | measure it on the board first (step 5 of the web-screens design) |

## 8. Steps

| # | Step | Done when |
|---|---|---|
| 1 | The stylesheet and the header on the virtual ESP32's page | Ben looks at it in a browser and says yes. 🟡 29 Nov: built (`firmware/spine/boards/esp32-umod/web/`: `aav.css`, `raven.svg`, `aav.js`; 5.3 KB together); pictures `docs/img/web-esp32-bench.png`, `web-esp32-bench-sun.png`; Ben's yes to come |
| 2 | The same on the Orin's page; its layout | the same. 🟡 29 Nov: built, side bar and cards; pictures `docs/img/web-orin-*.png` |
| 3 | The Orin's page on the real car (TODO 310) | it opens from a laptop on the car's WiFi |
| 4 | D1: the Drive tab on the Orin's page, in the simulator | GO held drives; let go stops, in Ravensim. ✅ 29 Nov (see the web-screens design, section 3) |
| 5 | The Tests tab: the ladder, car beside simulator | rung 1's car result and sim result on one page |
| 6 | The speed map from the car's step tests; Ravensim tuned to it | rungs 2-3's gap under their marks |
