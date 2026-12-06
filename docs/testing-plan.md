# The testing plan

**The testers' strategy**: what the team does with the car, in order, and what each
session gives the next (Ben, 19 Nov). Each test's detail: [Every test](tests.md),
[Actuator tests](actuator-tests.md); the day itself: [Car day](car-day.md). What is left on
the real car: [TODO.md](../TODO.md), section 8.

> **The short version**
> - **Bench → stands → hallway → lot → campus mapping drives → offline processing → the car
>   drives itself.** Each step has a pass rule; nothing moves on until it passes.
> - **A boot self-test** at every start: every sensor, actuator and lock answers, or the car
>   **refuses to arm**.
> - Every row says **Built**, **To build** or **untested on the car**. Today **nothing here
>   has run on the car**.

## The strategy on one page

### The ladder

```text
 0 bench / laptops ─▶ 1 boot self-test ─▶ 2 stands ─▶ 3 hallway ─▶ 4 lot
   (after-install)      (every start)       (A)         (B)          (B, faster)
                                                                        │
       7 the car drives itself ◀── 6 offline processing ◀── 5 campus mapping drives
         (NDT leads, routes)        (laptop: D, E, F, G)       (C: record by hand)
```

### Each step: why, its pass rule, and what it feeds

| # | Step | Why | Passes when | Feeds |
|---|---|---|---|---|
| 0 | **Bench and laptops** ([after the install](after-install.md)) | the code and every computer work before the car | every box ✅ | step 1 |
| 1 | **Boot self-test** | "make sure we have control over everything" | every sensor, actuator and lock answers; the car arms | every session after |
| 2 | **Stands** (phase A) | steering and throttle measured with nothing able to run away | `car-test --stands` all PASS; every fault stops the car | steering numbers → `vehicle.yaml`; step 3 |
| 3 | **Hallway** (phase B) | the transfer functions, indoors, in winter | the model's speed within 10 % of the car's, its stop within 0.2 m | delays and lags → `vehicle.yaml` → the sim's car model → ego and the planners; the adaptive brake |
| 4 | **Lot** (phase B, faster) | the same at 2-3 m/s; circles; drift | the same rule, at the higher speeds | the same, at speed |
| 5 | **Mapping drives** (phase C) | the raw points and pictures every map is built from | `record-drive`'s summary says "good for" the map and SLAM | step 6 |
| 6 | **Offline processing** (phases D-G) | maps, labels and the twin, made on a laptop, never on the car | NDT on our map within 0.2 m of a good GPS | NDT's map → step 7; the campus twin in Ravensim |
| 7 | **The car drives itself** | the goal | the route done at low speed, no takeover needed for safety | the scores we track |

### How the numbers flow

```text
 stands ─────── steering: offset, deadband, rate, max angle ──┐
 hallway, lot ─ throttle, brake, steering: dead time + lag ───┼─▶ vehicle.yaml ─▶ the sim's car model
 scales ─────── mass, empty and with a person ────────────────┘        │            │
                                                                        ▼            ▼
                                                     the adaptive brake      ego's limits, MPPI, MPC
 mapping drives ─▶ map-drive (offline) ─▶ NDT's map + 2D map ─▶ NDT leads ─▶ the car drives itself
```

## What exists today

Every row: **Built** means it runs in Ravensim or on the bench; **untested on the car** until
it has run there.

| Check | Command | When | Status |
|---|---|---|---|
| The code | `pixi run test` | every push and pull request (CI: Linux, ARM) | Built |
| The simulator | `pixi run sim-check` and its modes (`--obstacle`, `--kerb`, `--movers`, `--faults`, `--actuator-faults`, `--three-point`, `--loaded-stop`...) | each night on CI; by hand before a release | Built |
| The ESP32 | in QEMU: it brakes when the Orin's heartbeat stops | in `pixi run test` | Built; untested on the real board |
| The bench | `pixi run bench`, `pixi run bench-check` | by hand | Built |
| After the install | [one page of checks](after-install.md) (phase 0); `car_setup.sh <role> check` | after each upgrade | untested on the car |
| Every topic | `pixi run check car`: the contract, at its rates | by hand, from a laptop | untested on the car |
| The car itself | `car-test --stands`, `car-test --hallway`, `actuator-test ...`, `record-drive`, `map-drive` (each with `--sim`) | by hand: phases A-G below | Built 19 Nov; **untested on the car** |
| The spine's self-test (`spine-core`) | the steering, brake, throttle and encoder answer before anything arms | every power-up, on the board | Built in the Rust spine; not on the car. TODO 0b (Arsh): it passes after one tick |
| `spine_bridge`'s arm rule | refuses `/spine/arm` during an e-stop or while the output gate isn't OPEN | every arm | Built |

## The boot self-test

Ben, 19 Nov: "Make sure we have control over everything with a basic boot self test."
**One check at start-up covers the whole car and refuses to arm until it passes**
(`boot_self_test`, `aav_self_test_rs`, TODO 255; built 19 Nov, **untested on the car**;
[its README](../ros/safety/aav_self_test_rs/README.md)).

```text
 power on ─▶ every computer up ─▶ BOOT SELF-TEST ─┬─ all ✅ ─▶ READY ─▶ a person arms
                                                   └─ any ❌ ─▶ NOT READY: says which; arming refused
```

| It checks | Pass |
|---|---|
| Every sensor | the sensor watchdog speaks and doesn't say STOP (`/safety/sensor_watchdog/state`) |
| Every actuator | `actuators:=can`: the spine's status fresh, no fault; today's UART: the bridge's frames go out |
| Every lock | the sensor watchdog, the geofence, the output gate each speaking; the stop zone where navigation runs |
| The clocks | the IMU's, the GPS's and the wheels' stamps within 0.5 s of the Orin's |

All passing for 2 s: **READY**, on `/safety/self_test/status` (not on the HUD yet). With
`actuators:=can`, `spine_bridge` refuses `/spine/arm` until READY; on today's UART path
READY is **for the person** (card 1). It moves nothing. **Gaps:** the e-stop press stays a
card 1 row; the spine's own self-test passes after one tick (TODO 0b).

## Phase A: the car on stands

**Goal:** before the wheels touch the ground, every part answers, every number the stands can
give is measured, and every fault stops the car.

**Who:** the hardware lead (the car, the stands, the cables), the e-stop person, the laptop
person, someone watching the rear wheels.

### Speed up and slow down

| Test | What | Status |
|---|---|---|
| `actuator-test preflight --stands` | speed up to 0.3 m/s, hold 5 s, slow to 0.15, brake, steer | Built; untested on the car |
| `wheel-steps` (3.14, in `car-test --stands`) | 0.1, 0.2, 0.3, 0.15 m/s, 4 s each: does the wheel speed follow | Built; untested on the car |

> ⚠️ **The known gap (TODO 49b): nothing measures the driven rear wheels on stands.** The
> wheel sensors are on the **front** wheels; the motor drives the **rear**. On stands
> `/vehicle/odom` reads 0 while the rear wheels spin, so no speed cap can work. Until
> `vehicle.yaml`'s `speed_wheels` says `rear`, the preflight runs `--no-drive` (sensors only).
> Until then: a tachometer app on a rear wheel, read by a person, and the throttle by hand.

### Steering lock to lock

| Test | What | Gives (`vehicle.yaml`) | Status |
|---|---|---|---|
| **LOCK-TO-LOCK CHECK** (hardware panel, key K) | the steering actuator's ends and centre marked, then centre → left limit → right limit → centre at 100 counts a second; **PASSED** or **STOPPED** and why | the ends and centre (`calibration.rs`); `max_steering_angle` | Built; untested on the car |
| `steer-sweep` (3.10) | full left → centre → full right and back | `max_steering_angle`, `steer_offset` | Built; untested on the car |
| `steer-rate` (3.11) | centre → full lock → centre, each way | `steer_rate`, `steer_lag` | Built; untested on the car |
| `steer-centre` (3.12) | tiny steps (0.002 rad) each way | `steer_offset`, `steer_deadband` | Built; untested on the car |

No steering sensor yet? Each test stops and asks for the angle: read it with a protractor or
a phone on the wheel. How: [Actuator tests](actuator-tests.md#find-the-steering-actuators-ends-and-centre).

> ⚠️ **Never test braking distance on stands.** Free wheels carry no weight, so the brake
> numbers mean nothing there. Braking is phase B, on the ground.

### One command for the whole stands test

`pixi run car-test --stands` runs, in order: the preflight (every line PASS), every sensor
(`--no-drive`, each at its rate), steering (sweep, rate, centre: numbers for `vehicle.yaml`),
throttle on free wheels (`wheel-steps`), then **faults on purpose** (each stops the car, and
something says why). One report, `~/aav-tests/<time>-stands/report.md`; any FAIL ends the
run ([how it works](actuator-tests.md#car-test-the-whole-stands-test)).

| Fault | How the runner causes it | Expected | Status |
|---|---|---|---|
| **The Orin is lost** | car: a person pulls the Orin's cable to the Motor Pi; sim: pauses the output mux | the ESP32 brakes and holds, on its own | Built; untested on the car |
| The GPS, the front camera or the IMU is lost | car: unplug it; sim: Ravensim's `fault.<sensor> stop` | the sensor watchdog **names it** within its `max_age` + 1 s | Built; untested on the car |
| The lidar is lost | car: unplug it; sim: `fault.lidar stop` | the watchdog's `lidar` input (1.0 s) | Built; untested on the car |
| A Pi is lost | a person pulls the camera Pi's cable | the car stops, something says why | Built; car only |
| The e-stop | car: a person presses it; sim: the runner presses `/safety/estop` | everything stops | Built; untested on the car |
| A cable is pulled | a person pulls it | the same as the software version | Built; car only |

The numbers it prints are **pasted into `vehicle.yaml` by a person**: no test writes the file.

## Phase B: the transfer functions, in the hallway

**Goal:** the numbers in `vehicle.yaml` are measured, not guessed, for the car **empty and
with a person aboard**, and the model matches the car (Ben, 19 Nov: "We need to tune the tf").
How the runner works: [car-test --hallway](actuator-tests.md#car-test-hallway-the-transfer-functions).

### What "the transfer function" is here

Each actuator is **a dead time, then a first-order lag**: nothing happens for the dead time,
then the car moves towards the command, 63 % of the way after one lag. Today these are
**guesses** in `vehicle.yaml`.

| Actuator | Numbers | Pass | Status |
|---|---|---|---|
| Throttle | `throttle_dead_time`, `throttle_lag`, `max_accel` | `hall-speed-up` (B1) | Built; **untested on the car** |
| Drag | how fast the car slows on its own | `hall-coast` (B2) | Built; **untested on the car** |
| Brake | `brake_dead_time`, `brake_lag`, `max_brake`, stopping distance | `hall-brake` (B3) | Built; **untested on the car** |
| Steering | `steer_dead_time`, `steer_lag` on the ground | `hall-steer` (B4) | Built; **untested on the car** |

**One command runs them all:** `pixi run car-test --hallway`
([how](actuator-tests.md#car-test-hallway-the-transfer-functions)). Each pass: still 10 s,
speed up, then coast, brake or steer, then stop. Three times each, the car turned round
between passes so the floor's slope cancels.

### Why the hallway works

We can't go fast indoors, but **the model's numbers don't depend on speed** at our speeds.
`car-test --hallway` works the top speed out from the taped length, keeping a 3 m margin:
4 m gives 0.64 m/s, 5.3 m or more 1.0 m/s (never above), under 3.2 m is refused. A 15 m+
hallway is needed for a **trusted drag** (TODO 248).

### Three measures of distance and speed

| Source | Gives | Weak | Status |
|---|---|---|---|
| **Wheels** | speed, distance; no drift | the change in speed is noisy | Built |
| **IMU** | acceleration, 100 a second | a small offset; the floor's slope looks like acceleration | Built (`fusion.py`: offset from 10 s still, slope from both ways, a small Kalman filter, error bars in `errorbars.py`) |
| **NDT** on a hallway map | position, without the wheels | **can slide along a plain corridor** | built on the car, **untested** (TODO 261); in `car-test --hallway`: **to build** (TODO 256) |

**NDT in the hallway:** place a few boxes or cones along both walls at uneven gaps, and
leave them all session; map the hallway first (card 3). Trust NDT **across** the hallway
more than along it, and use it to check the wheels' distance, never alone. Where they
disagree beyond the error bars: look at the slip, the wheel's size, or NDT sliding.

```sh
pixi run car orin ndt:=true ndt_map:=<the hallway's .pcd> [start_x:= start_y:= start_yaw:=]
```

Off by default; refused without its map or the lidar. `pose_source:=ndt` (NDT leads, the
GPS checks) only with `ndt:=true` and `ndt_map:=`. With no GPS indoors, `map-drive` places
the map from the drive's start.

### With and without a person aboard

The same brake stops a heavier car more slowly (a = F / m). In the car model, 150 kg aboard a
181 kg car brakes at 55 % of its empty strength ([How the car stops](stopping.md#4-a-heavier-car-the-adaptive-brake)).

**Weigh the car**, empty and with the person (TODO 14); run `car-test --hallway` **empty**,
then **with a person aboard** (cards 4 and 5; the load isn't noted yet, TODO 257); one fit
for each load. Both feed the **adaptive brake** (`adaptive_brake:=true`): it brakes harder
when the car stops slower than the model, never above `safe_max`. Built in the sim and on
the car's brake path ([where and why](stopping.md#on-the-car-todo-258-19-nov)); **untested on the car**.

### Tune the TF

```text
 hallway passes ─▶ fits ± error bars ─▶ vehicle-yaml.txt ─▶ a person pastes ─▶ vehicle.yaml
       re-run the passes through the model ◀── the sim's car model ◀───────────────┘
              └─▶ within 10 % speed and 0.2 m stop?  yes: done   no: more passes, or a better model
```

Only trusted numbers are printed to paste (the rest commented out, with why); **no test
writes `vehicle.yaml`**. The check replays every pass through the model with the fitted and
the old numbers (`hallway.replay`, `compare.csv`, `overlays/`). Built; **untested on the car**.

### Then the lot

The same tests faster, outdoors: `actuator-test speed-up`, `coast`, `brake --speeds 0.5 1.0`,
`circles`, `straight` ([stage 4](actuator-tests.md#stage-4-in-an-empty-lot)). Same pass rule.
Built; untested on the car.

## The debug screen

Press **D** on the map window: who is driving, what they ask, what ego sends, the output
gate, what the car did, the locks, real or simulated ([the debug page](hud.md#the-debug-page-who-is-driving);
`pixi run map --demo --debug-page` with pretend data). Built 19 Nov; untested on the car.
Keep it open at every session.

## Mapping drives and offline processing

Ben, 19 Nov: "build ndt maps of the campus and then add occupancy later so we can remove
cars and stuff". **NDT maps first; occupancy and removing parked cars after.**

```text
 ON THE CAR (by hand)                         OFFLINE, ON A LAPTOP (never on the car)
 passes 1-3 ─ record-drive ─▶ SSD ─▶ map-drive each ─▶ merge ─▶ occupancy (parked cars out)
   (different days)                    ─▶ labels (F) ─▶ the map editor (E) ─▶ the campus twin (G)
```

### Phase C: the recording kit

**Goal:** one drive records everything the offline steps need.

**`pixi run record-drive`** ([Recording a mapping drive](recording.md)): raw lidar, the IMU
at full rate, wheels, raw GPS, every camera, the commands; MCAP + zstd. Checks first
(`--check`: disk, rates, stamps, frames, clocks), a summary after ("good for" the map, SLAM,
labels). About **87 GB an hour** before zstd: a fast SSD on the Orin. Built 19 Nov; tested
in Ravensim (`--sim`), **untested on the car**.

### The driving

| Rule | Why |
|---|---|
| **By hand**, at walking to jogging pace (under 2 m/s) | the lidar's sweep blurs less; nothing drives itself on an unmapped place |
| **The same route each pass** | `map-area` can only judge what several passes looked at |
| **Several passes of each area, at different times and days** | different parked cars and people each time: what stays is the building |
| **Loops**: come back past where you started | SLAM closes the loop and removes the drift |
| One campus area a session (about 30-60 min) | under the SSD's room; one area's maps checked before the next |
| Note each pass (`--name`, `--note`): area, time, weather, parked cars | the offline steps and the labels need it |

### Offline, on a laptop: the pipeline

`pixi install --locked -e slam` once (x86_64 Linux, Apple-silicon Macs; not the Orin).

| # | Step | Command | Makes | Status |
|---|---|---|---|---|
| 1 | SLAM on each drive | `pixi run map-drive bags/<drive>` (KISS-SLAM) | the path, NDT's 3D map, a 2D map (walls, kerbs), 64 m chunks | Built 19 Nov; in Ravensim 2.3 cm off the truth's map; **untested on the car** |
| 2 | Placed on the earth | inside `map-drive`: fitted to the good GPS fixes | the map in the site's frame, lined up with OpenStreetMap | Built; untested with a real GPS |
| 3 | Loop closures | inside `map-drive` (MapClosures) | less drift on long drives | Built; **none found in the plain sim lot**; a real place should give features: untested |
| 4 | Passes merged | inside `map-area` (ICP onto the first drive); or `pixi run map-drive --merge <A> <B> <C>... --out maps/<area>` | one map; the 2D maps merged too | Built 19 Nov, 2 or more drives; 4-6 mm between Ravensim drives |
| 5 | **Occupancy across passes** | inside `map-area` (`tools/passes.py`) | static points kept, parked cars and people removed (below) | **Built 19 Nov (TODO 259)**: a parked box in 1 of 3 sim drives: 2,550 points to 0, the walls kept; **untested on real drives** |
| — | All of it, one command | `pixi run map-area <area> <drives...>` | steps 1-5 and the chunks, `labels.yaml` for the editor, one `report.md` | **Built 19 Nov (TODO 260)**; Ravensim only ([Maps from drives](maps-from-drives.md#many-drives-of-one-area)) |

Then the labels (phase F), a person's final say in the map editor (phase E), and the campus
twin (phase G).

### Occupancy across passes

A cell **hit** in every pass that could see it stays (a wall); one **hit** in some passes and
**seen free** in others goes (a parked car, a person); one never seen free stays, labelled
`seen_in` for the editor. A car parked in the same spot every pass needs phase F's labels.
How: [Maps from drives](maps-from-drives.md#many-drives-of-one-area).

### Phase D: the car finds itself on our map

**Goal:** a failing GPS stops mattering.

- **NDT** finds the car on the map: 5 cm in the sim; on the car `ndt:=true ndt_map:=` (TODO 261), untested.
- **AMCL** (Rust) finds a **lost** car, then hands over to NDT: ties stock on the lot.
- **NDT leads, the GPS checks** (`pose_source:=ndt`, a challenger, TODO 210): every leg of
  Ravensim's lot with the GPS clean, stopped, jumped or drifting; the car refuses it until a real map.

**Passes when** NDT on our own map stays within 0.2 m of the GPS on a good-GPS day, and
keeps the car on its lane where the GPS fails.

### Phase E: the map editor

**Goal:** a person checks and fixes every map: layers (OpenStreetMap, our SLAM map, the 2D
map, the labels), line them up, box-delete what occupancy missed, relabel, approve, save the
chunks. **Built 19 Nov:** [the map editor](map-editor.md), `pixi run map-edit bags/<drive>/map`;
proved in Ravensim, not yet on a real drive.

### Phase F: the labelling loop

**Goal:** after each drive, a model that tells trees, buildings, poles, kerbs, parked cars
and people apart, and a score that shows whether it improved (TODO 252). Built 19 Nov:
`pixi run label-drive` (OWLv2's boxes onto the lidar points), a person fixes them in
`map-edit`, `pixi run label-train` (our small point segmenter). Ravensim's campus: labels
73 % right. On the car: the camera-to-lidar calibration first (TODO 156). How:
[Labelling](labelling.md).

> ⚠️ **Licences, if the work is ever commercial:** the YOLO option is AGPL-3.0; the big public
> datasets (SemanticKITTI, nuScenes, Cityscapes) are non-commercial. Train on our own drives.

### Phase G: the campus twin

**Goal:** Ravensim's campus matches the real one, so every test runs there first (TODO 253).
`pixi run twin-world <map>`, then `pixi run sim world:=maps/twins/<name>/twin.sdf`
([the twin](labelling.md#the-twin-todo-253)). Today: flat ground, labelled boxes. **Passes
when** a drive replayed in the twin scores within NDT's error of the real drive (not yet tried).

## The sessions, as cards

Copy a card, tick the boxes, put a photo in the team chat with the report folder's name.
Every card: **an e-stop person**, named before the start, hand on the button the whole time.

### Card 0: after the install

**Who:** everyone; then the hardware lead and two more. **Where:** laptops; then the car, wheels off the ground. **How long:** 30 min a laptop; 1-2 h the car.

- [ ] Every box in [After the install](after-install.md) ✅ **Feeds:** card 1.

### Card 1: the boot self-test (every start)

**Who:** e-stop person, laptop person. **Where:** wherever the car is. **How long:** 5 min.

- [ ] `pixi run doctor`, then `pixi run check car`: every topic at its rate
- [ ] The HUD and the debug page (key D) up; press the e-stop, see it, release it
- [ ] `ros2 topic echo /safety/self_test/status`: **READY** (TODO 255; untested on the car). NOT READY: fix what it names first
- **Pass:** all ✅; else don't arm. **Save:** nothing. **Feeds:** every session.

### Card 2: stands (phase A)

**Who:** hardware lead, e-stop person, laptop person, a rear-wheel watcher (tachometer app). **Where:** the shop, rear wheels off the ground. **How long:** 2-3 h.

- [ ] Card 1 passed
- [ ] Steering's ends and centre: hardware panel B1-B9, **LOCK-TO-LOCK CHECK** PASSED
- [ ] `pixi run car-test --stands` (today with `--no-drive` until TODO 49b)
- [ ] Throttle by hand on the stands: speed up and slow down, the watcher reads the rear wheels
- [ ] Every fault on purpose stops the car
- **Pass:** `report.md` all PASS. **Save:** `~/aav-tests/<time>-stands/`, the steering file. **Feeds:** `vehicle.yaml`'s steering lines (pasted by a person); card 3.

### Card 3: map the hallway

**Who:** two people to push, laptop person. **Where:** the hallway, boxes and cones placed. **How long:** 30 min, then 30 min offline.

- [ ] Tape the hallway; mark the start line; place the boxes and cones (photo them)
- [ ] `pixi run record-drive --check`, then `pixi run record-drive --name hallway`; push the car slowly down and back, twice
- [ ] Offline: `pixi run map-drive bags/<drive>`
- **Pass:** the map shows both walls and every box sharp. **Save:** the bag, the map. **Feeds:** NDT in cards 4 and 5 (once TODO 256 and 261 are built).

### Card 4: the hallway, empty (phase B)

**Who:** e-stop person (walks beside), safety driver on the joystick, laptop person, a spotter at each end. **Where:** the hallway, cleared. **How long:** 2 h.

- [ ] Card 2 passed; the car weighed empty
- [ ] Start indoors: `pixi run car <machine> gps:=false stands:=true`
- [ ] `pixi run car-test --hallway --length <taped>`; three passes of each, turned round between
- [ ] The boxes still where card 3 put them
- **Pass:** the trusted numbers' model within 10 % speed and 0.2 m stop. **Save:** `~/aav-tests/<time>-hallway/`. **Feeds:** `vehicle.yaml` (pasted); the sim's car model.

### Card 5: the hallway, a person aboard

**Who:** the same, plus the person aboard (weighed). **Where:** the hallway. **How long:** 2 h.

- [ ] Card 4 passed the same day or with the boxes unmoved; the person's weight on the card (until TODO 257)
- [ ] The same passes as card 4
- **Pass:** as card 4. **Save:** the session folder, the weights. **Feeds:** the loaded transfer function → the adaptive brake (TODO 258).

### Card 6: the lot

**Who:** e-stop person, safety driver, laptop person, a spotter. **Where:** an empty lot, the fence walked (site file). **How long:** half a day.

- [ ] Cards 4 and 5 passed; `actuator-test coast`, then `speed-up`, `brake --speeds 0.5 1.0`, `circles`, `straight`
- **Pass:** as card 4, at speed. **Save:** each test's folder. **Feeds:** `vehicle.yaml`.

### Card 7: a campus mapping drive

**Who:** driver, e-stop person, laptop person. **Where:** one campus area. **How long:** 30-60 min a pass.

- [ ] The SSD has room (`record-drive --check`: disk vs 87 GB/h)
- [ ] `pixi run record-drive --name <area>-<n> --note "<time, weather, parked cars>"`
- [ ] By hand, the same route as last pass, with a loop; read the summary: "good for" the map and SLAM
- **Pass:** no gaps, every topic at rate. **Save:** the bag, copied off the car the same day. **Feeds:** card 8. Repeat at least three times, on different days.

### Card 8: offline processing

**Who:** anyone with a laptop (Linux x86_64 or an Apple-silicon Mac). **Where:** anywhere. **How long:** hours, unattended.

- [ ] `pixi run map-area <area> bags/<drive 1> bags/<drive 2> bags/<drive 3>`: each
      drive's map, merged, parked cars out; read `maps/<area>/report.md` and each
      `drives/<drive>/report.md`
- [ ] `pixi run map-edit maps/<area>`: check the `seen_in` labels, then approve; later, labels (phase F)
- **Pass:** loop closures found or drift small; NDT on the map within 0.2 m of a good GPS. **Save:** `maps/<area>/`. **Feeds:** card 9; the campus twin.

### Card 9: the car drives itself

**Who:** safety driver, e-stop person, laptop person, a spotter. **Where:** a mapped area. **How long:** half a day.

- [ ] Cards 1-8 passed for this area; the route run in Ravensim first
- [ ] NDT leads (`pose_source:=ndt`), checked standing still
- [ ] 0.5 m/s first (walking pace), then longer routes up to the shared 1.0 m/s; record and score every drive ([the league](league.md))
- **Pass:** the route done, no takeover needed for safety. **Save:** the bag, the score.

## Safety rules for every phase

| Rule | Why |
|---|---|
| A named e-stop person at every test | the one sure stop |
| The boot self-test passed before anyone arms | "control over everything" |
| Wheels off the ground until phase A passes | nothing can run away |
| Never the `pi` brake loop on stands | it needs a real wheel speed (TODO 101) |
| Never test braking distance on stands | free wheels carry no weight |
| The hallway taped, cleared, a spotter at each end | people walk there |
| A person aboard only after the empty hallway passed, and only with a safety driver's stop in reach | the brake must be measured first |
| The 1.0 m/s shared limit until phase B's numbers are in | the stop distance is still a guess |
| Mapping drives by hand; self-driving only on a mapped area | NDT needs the map |
| Record every session | the report is the evidence |

## See also

[After the install](after-install.md) (phase 0) · [Every test](tests.md) · [Actuator tests](actuator-tests.md)
· [How the car stops](stopping.md) · [Recording](recording.md) · [Maps from drives](maps-from-drives.md)
· [Car day](car-day.md) · [The safety case](safety-case.md)
