# Proving it: how the tests fit together

**One page for the question "how do we know?"** We have two sets of tests. This page says
what each is for, how one step proves the step before, and how the same test runs on the
car and in the simulator. Written 22 November 2026 by Ben Woodhead (Ben: "Testing. Proofs.
Not just feelings. Systematic").

The detail is in [the testing plan](testing-plan.md), [Every test](tests.md),
[Actuator tests](actuator-tests.md) and [the league](league.md). This page adds nothing to
run: it is the map, and the list of what is missing.

> **The short version**
> 1. **Set 1, the ladder:** does the *car* work? Ten rungs, named for what the car can do
>    ([the plan](wrap-up.md), 23 Nov); each answers one question with a graph. **Rungs 1
>    to 5 and 7 are built** (2 to 4 on 28 Nov, 5 and 7 on 29 Nov); the others are listed as "not built yet".
> 2. **Set 2, the algorithm tests:** which *algorithm* is best? Every one drives the same
>    tests and is scored the same way.
> 3. **Every car test has a twin in the simulator**, with the same command and the same
>    report. Where the two differ, we fix the simulator's numbers.
> 4. **The rules of evidence** (below) apply to both sets.
> 5. Nothing here has run on the car yet. "Built" means it passes in Ravensim.

## Where we are: `pixi run ladder`

Since 23 Nov the rungs are [the plan's ten](wrap-up.md#1-the-rungs). The one list of them
is `tools/ladder/rungs.yaml`: number, name, the question, its graphs, the pass mark, the
simulator's command, the car's command, the report chapter it feeds.

```bash
pixi run ladder                      # the tests window; ladder table: every rung, the simulator's side and the car's
pixi run ladder next                 # the next open rung and its command (--car: the car's)
pixi run ladder run 1                # run rung 1 in the simulator (or: run stands); recorded,
                                     # and its report page saved
pixi run ladder run 1 --only estop   # one part of it alone; not recorded
pixi run ladder session 1            # the newest run: its answer and each step
pixi run ladder report 1 --open      # that run's report page, in the browser
pixi run ladder run code             # a "before you start" check: code, stack or bench
pixi run ladder record --from-report ~/aav-tests/<run>      # a car-test run
pixi run ladder record 1 pass --car --note "on stands, dry" # a rung done by hand
pixi run ladder all --sim            # the full suite, in ONE simulator you can watch
pixi run ladder all --sim --headless # the same, each rung its own simulator, no picture (CI)
pixi run ladder live                 # the session as it runs: its rung, its step
```

| # | Rung | State |
|---|---|---|
| 1 | On stands: accelerate, brake, turn | **built**: [below](#rung-1-on-stands-accelerate-brake-turn) |
| 2 | On the ground: speed up, slow down | **built** 28 Nov: [below](#rung-2-on-the-ground-speed-up-slow-down) |
| 3 | A straight line: speed up, hold, slow down | **built** 28 Nov: [below](#rung-3-a-straight-line-speed-up-hold-slow-down) |
| 4 | Navigate, an empty costmap | **built** 28 Nov: [below](#rung-4-navigate-an-empty-costmap) |
| 5 | Navigate, a hand-painted obstacle | **built** 29 Nov: [below](#rung-5-navigate-a-hand-painted-obstacle); the simulator only (no car command yet) |
| 6 | [the plan's table](wrap-up.md#1-the-rungs) | **not built yet**: listed, never runnable, never passed or failed |
| 7 | Things around the car, moving ones too | **built** 29 Nov: [below](#rung-7-things-around-the-car-moving-ones-too); opens on rung 4 until 6 is built |
| 8, 9, S | [the plan's table](wrap-up.md#1-the-rungs) | **not built yet** |

| Rule | |
|---|---|
| Progress is one file, `~/aav-tests/ladder.yaml` | a line a result, with its date, commit and who; never rewritten |
| The simulator and the car are kept apart | a pass in Ravensim never marks the car's rung |
| A rung is shut until the rungs under it have passed | a car rung also needs its own simulator run |
| A rung not built is not a rung you can run | `run` and `record` refuse it, with what exists today; no override |
| A pass on a shut rung needs `--override "why"` | and the why is kept |
| A run passes only when its answer says PASS | the command must end well **and** the answer, judged on the rung's pass mark, say PASS (rungs 2 to 4 run their tests to the end, then are judged from the logs) |
| It never moves the car | for a car rung it prints the command; a person runs it |
| A simulator run uses the simulator that is open | the rung's command carries `--attach`: `car-test` listens to `/system/source` on this computer; SIM: it tests that one, the car you see; nothing heard: it starts its own, with no picture; anything else (REAL...): refused |
| One part alone never moves the ladder | `run <rung> --only <test>` records nothing: a rung passes whole |

### The full suite: `pixi run ladder all --sim`

Every built rung in turn, bottom first, on the virtual car (wrap-up step 5), **in one
simulator on the screen** (Ben, 28 Nov: "We have a testing screen yet this is running
command line. Why wouldn't it show the actual ravensim at the same time"; "It would be
nice if we could see the tests being run in the sim").

```
 one simulator: the one open here, or the dry run's, opened with its picture
   │
   ├─ put the car at rung 1's start, on stands ─▶ rung 1 ─▶ e-stop released
   ├─ put the car at rung 2's start, on the ground ─▶ rung 2 ─▶ e-stop released
   ├─ ... rungs 3, 4, 5 and 7 (each its own start)
   └─ closed at the end (only if this session opened it), Ctrl-C too
```

| What | How |
|---|---|
| The simulator | the one open on this computer (`pixi run dry-run`, `pixi run virtualcar`); none: the dry run's simulator and its picture are opened first (`tools/dry_run.py`), and stopped by their process groups at the end. Refused beside anything that is not a simulator |
| Each rung's start | `tools/ladder/rungs.yaml` `start:`, by world. `tools/sim_place.py` puts the car there, standing still: on stands for rung 1, on the ground for 2 to 7; with the global pose set there too, and the two latches the move itself set (the watchdog's GPS jump, the geofence's JUMP) cleared, as the person who moved the car would |
| The world | the dry run's: [the proving ground](#the-proving-ground-29-nov), a station per rung. Rungs 1 to 3 at its stands pad (x = -180 m), rung 4 in its lot, rung 7 at its crosswalk. The road world's starts are kept: rungs 1 to 3 at x = -180 m, rung 4 at -15 m |
| Rungs 2 and 3 | only in a simulator wired as the car (`esp32:=true`, TODO 308): the dry run's is |
| Rung 7 | in the open simulator too, if it is the proving ground: the car put back at the crosswalk's start before each of its three cases (`rung_things.py --attach`); elsewhere, its own road world, headless |
| A quiet computer | `all --sim` and `run <rung>` refuse when another simulator runs on this computer on another ROS domain, or the load is over the computer's cores, and say what runs (`tools/quiet_machine.py`); `--anyway` runs all the same. Ben's dry run of 29 Nov failed beside another league (the load about 20): the sensors fell below their rates and rung 1 failed on that, not on the car |
| Quiet all the way | while a rung runs, the computer is looked at again every 5 s (`tools/load_watch.py`): the 1-minute load, and a simulator on another ROS domain that the run did not start. The peak goes in the rung's record and in `status.yaml`. Busy at any point (the same limit: the cores): a fail is kept as a fail, shown **FAIL (under load: peak 25.0)** with "the computer was busy: run it again on a quiet computer", amber in the window, not red. A pass stays a pass, with its peak. No pass mark changes. Why: Ben's run of 29 Nov started quiet, then another job pushed the load to 25 and rungs 2 and 7 failed on their timing |
| `--headless` | each rung starts its own simulator (its command without `--attach`), no picture, nothing placed: CI, a computer with no screen |
| Live | `<session>/status.yaml`, written whole each time: the rung, its step, the step's newest lines, each answer as it lands, the seconds since it began, the load now and its peak. `pixi run ladder live`; the tests window shows it at the top |
| Each rung | run and recorded as `ladder run <rung>` does, its report page saved |
| One at a time | one lock for the whole session: nothing else runs between the rungs |
| Not built yet | skipped, and the report says so (today: rungs 6, 8, 9 and S) |
| Shut | skipped, with which rung under it failed |
| Ctrl-C | the rung's own command stops its simulator and is waited for; nothing is recorded for it; the rest are skipped |
| The report | one page: `~/aav-tests/<time>-all-sim/ladder-all.html` (and `.yaml`): each rung, its result, its time, a link to its own page |
| The car | `ladder all --car` is refused: the car's rungs are run by a person, one at a time |

### Before you start: the checks that move no car

The old bottom rungs moved no car you could see. They are not rungs any more: one line,
still runnable, and they never open or shut a rung.

| Check | Runs | `pixi run ladder run ...` |
|---|---|---|
| the code's own tests | `tools/test.sh` | `code` |
| the whole stack drives in the simulator | `pixi run sim-check` (its own simulator, no picture) | `stack` |
| the bench stand-in: the real boards, no car | `pixi run bench-check` | `bench` |

### What happened to the old rungs and their saved results

Until 23 Nov the rungs were named after places. The progress file is **never rewritten**;
old lines are read like this:

| Old rung | Now | Its old results |
|---|---|---|
| `stands` | rung 1 (the same run, the same pass mark) | still rung 1's |
| `code`, `stack`, `bench` | the checks above, under the same names | still theirs |
| `hallway`, `lot`, `route` | gone | kept in the file, **not shown**; `pixi run ladder` says how many. Not mapped forward: those passes were judged by their own sessions' pass marks, which are not the pass marks of rungs 2 to 4 |

Their commands still work from a terminal (`pixi run car-test --hallway --sim`, `--lot`,
`pixi run measure controllers --tours lot`). Rungs 2 and 3 run some of the lot's tests
(`car-test --lot --rung`); rung 4 its own drive.

## The proving ground (29 Nov)

Ben, 29 Nov, watching `ladder all --sim` on the road world: "the white ground with fog and
only one thing in the distance makes it hard to see anything. We need to decorate the
testing environemnt with the actual things its reacting too. and we need stuff aroudn to see
if things are moving." So the ladder has a world of its own, `world:=proving_ground`: one
road east, a station for each rung on it, and things beside it that show the car moving.

```
 x (m)  -180            -175 ... 0          40            56..98         90..170
        STANDS PAD      THE STRAIGHT        CROSSWALK     THE LOT        THE PAINTED ROAD
        rung 1          rungs 2, 3          rung 7        rung 4         rung 5
        (on stands)     a post every 5 m,   the walkers   a left turn,   two parked cars,
                        a number every 10   cross here    cars parked    red kerbs: an S
```

| Station | The car starts | What is there |
|---|---|---|
| the stands pad | x = -180, on stands | a concrete pad, yellow stands under the wheels, four cones, a garage and a parked car for the lidar and the cameras to see |
| the straight | x = -180, on the ground | white posts every 5 m both sides, 6 m out, red tops and a number board (metres from the pad) every 10 m, to x = 0 (180 m: rung 3 needs up to about 170) |
| the crosswalk | x = 18 | zebra stripes at x = 40, stop lines, two orange beacons; rung 7's crossing walker steps out onto it, 20 m ahead of the bumper |
| the lot | (66, 14), facing east | tarmac 42 x 32 m north of the road, bay lines, parked cars on its far sides, a shop behind; rung 4 turns left to (81, 29), facing north (its yellow square) |
| the painted road | (95, -1.5): the right lane | red and white kerb blocks on both edges from x = 90 to 170, a car in the right lane at x = 120 and one in the left at x = 140, the goal's yellow square at (165, -1.5): **for the eye only**, the rays never hit them ([rung 5](#rung-5-navigate-a-hand-painted-obstacle)) |
| all along | | a 6 m road with edge lines, 6 cm kerbs, sidewalks, grass (blades and Christmas's snow grow on it), trees (with Christmas lights), buildings far off |

| Rule | Why |
|---|---|
| nothing solid within the lane (the car's half width + 1 m), nor within 5 m of rung 7's walkers' paths or 3 m of rung 4's way | a test meets only the things it places itself (`tools/tests/test_proving_ground.py` checks) |
| kerbs 0.06 m high | under the kerb finder's 0.10 m step (`kerbs:=true` in ours): seen, never an obstacle |
| the lot, the crosswalk and the painted road on the map (`maps/proving_ground.yaml`: all free, x = -100 to 200, since 29 Nov; it was the empty map's 200 m square) | the planner plans only on the map, and the painting is drawn only where the map is |
| rung 5's cars and kerbs drawn with `<visibility_flags>2</visibility_flags>` | the cameras draw them; the lidar, the radar and the wheels never meet them: painted, not sensed (rung 6 is the lidar's) |
| the geofence: 370 m round the start (x = -180) | it ends at x = 190, before the hall at the road's end (x = 223) and the grass's edge (245) |

The world is **made** by `tools/proving_ground.py` (its stations in `STATIONS`), kept in git
(`aav_sim_models/worlds/proving_ground.sdf` and `worlds/proving_ground/`: about 1 MB of
meshes and the boards' pictures); `--check` and the test say whether the files are current.
Every start in `tools/ladder/rungs.yaml` and rung 4's route (`rung_measures.ROUTES`) is
checked against `STATIONS`. The trees are `tools/campus_world.py`'s.

| The stands pad | The crosswalk | The lot |
|---|---|---|
| ![The stands pad, rung 1](img/proving-ground-stands.png) | ![The crosswalk, rung 7](img/proving-ground-crosswalk.png) | ![The lot, rung 4](img/proving-ground-lot.png) |

Pictures: Ravensim's chase camera, `pixi run sim-cameras --world .../proving_ground.sdf --at X,Y,YAW` (29 Nov, Ben's MacBook).

**Seen live** (29 Nov, `ladder all --sim`, the dev window beside it, its own screenshots):

| On the straight (rung 3) | At the crosswalk (rung 7, between two cases) |
|---|---|
| ![The straight: posts and numbers going past; the title says the car is moving](img/proving-ground-straight-live.png) | ![The crosswalk ahead; the title says the car is standing still](img/proving-ground-crosswalk-live.png) |

**The results** (29 Nov, Ben's MacBook, ROS domain 187 kept on the Mac, `tools/ros.sh
--local`, scratch progress file; one proving-ground sim for every rung. Run 1: a proving ground
opened first, with the dev window; run 2: none open, so the ladder opened the dry run's
and closed it after):

| Rung | Run 1 | Run 2 |
|---|---|---|
| 1 On stands | PASS, 233 s (2 steps not run: the hand-only ones) | PASS, 238 s |
| 2 Speed up, slow down | PASS, 56 s | PASS, 57 s |
| 3 A straight line | PASS, 116 s | PASS, 117 s |
| 4 Navigate the lot | PASS, 27 s: 21.2 m, off the plan 0.25 m mean (0.69 worst), stopped 0.75 m from the goal | PASS, 28 s: 21.6 m, off the plan 0.16 m mean (0.49 worst), stopped 0.55 m from the goal |
| 7 Things | PASS, 101 s: each thing found in 0.39 s, 0.10-0.12 m off; no false stop; the crossing walker 2.15 m clear | PASS, 100 s: each found in 0.39 s, 0.11-0.13 m off; no false stop; the crossing walker 1.78 m clear |

## Rung 1: On stands: accelerate, brake, turn

**The question: do the actuators follow a command, the right way?**

| | |
|---|---|
| What runs | the stands run that existed already: `car-test --stands --sim --attach --no-manual` ([Actuator tests](actuator-tests.md#the-simulated-car-on-stands-pixi-run-jacks)). Nothing new is measured: the answer is read from the run's own files |
| What you see | the car in the simulator's picture is lifted onto stands; the steering sweeps, the wheels spin; the car stays where it is. About 5 minutes |
| Passes when | every step of the run passes: the wheels reach each speed step up within 25 % (or 0.05 m/s), the steering tests give their numbers, every fault tried stops the car inside its limit (2 to 3 s) |
| After it | the last step presses the e-stop, and it stays pressed, as on the car: `pixi run clear estop --sim` before the next run |
| Feeds | the final report's chapter "The car and its model" (and "Safety": the faults) |

**The answer, top to bottom:**

| Part | Shows | From |
|---|---|---|
| The verdict | one line: `PASS: the wheels follow each speed step up (a step down is not judged); the steering follows its commands; 5 of 6 faults tried were caught in time (2 stopped the car by themselves; for 3 the watchdog named the lost sensor and the test stopped the car); NOT SHOWN: ...`; then the pass mark | `report.yaml`: each step's result |
| Graph 1, the wheels | the speed asked for (dashed) and measured (solid) over time; a row a speed step: delay, 10 to 90 %, measured at the end, off at the end | step 4 `wheel-steps`, `log.csv`: `cmd_speed`, `speed` |
| Graph 2, the steering | the angle asked for and measured over the sweep; over its 16 steps: the middle, smallest and largest delay, 10 to 90 %, off at the end; and "asked to the left, it went to the left" | step 3a `steer-sweep`, `log.csv`: `cmd_steer`, `steer` |
| Graph 3, the brake | how hard the brake was asked to press and how hard it did (0 to 1): let go, then pressed; and how long the wheels took to stand still | step 4, `log.csv`: `brake_cmd`, `brake`, `speed` |
| Faults on purpose | a row a fault: was the car stopped (**yes**: by itself; **caught; the test stopped it**: the watchdog named the lost sensor, then the test stopped the car; **not shown**; NO; not tried), in how long, the time allowed | `report.yaml`: each fault step, and the times in the runner's own sentence |
| Every step of the run | the full table, folded away | as before |

| The numbers | |
|---|---|
| delay | the time until the measured line has moved 10 % of the way to the new value |
| 10 to 90 % | the time it then takes to get 90 % of the way |
| off at the end | the mean of the last quarter of the step, less the value asked for |
| never finer than | the log's sample gap, 0.02 s |
| nothing invented | no fit, no smoothing. A number the files do not hold is **"not measured"**, with what is missing: a step down the free wheels did not finish, a run that left a step out, a brake that reports no position |
| where the maths is | `tools/step_response.py` (tested, no ROS); the answer and the page: `tools/rung_answer.py` |

The brake has no pass mark of its own in the stands run: its graph is shown, not judged.

**The saved report.** Each run of the rung writes one page into its own folder,
`~/aav-tests/<time>-stands-sim/rung-1-report.html`: the question, the verdict, the graphs,
the numbers, the commit, the command and the date. The ladder's line for the run keeps
where it is (`report_file`). **Open the report** on the tests screen, or
`pixi run ladder report 1 --open`.

| Why one HTML page, not Markdown and pictures | |
|---|---|
| one file a run | the graphs are inside it (SVG): nothing to lose, nothing to build |
| it opens with a double-click | on any laptop, with no tool |
| it pastes | plain headings, tables and figures, no script: into the final report's chapter |

**The simulator beside the car.** Every graph and the faults table have two columns: "In
the simulator", filled, and "On the car", which says **no car run yet**. No car data is
drawn until a car run exists; laying the two curves on one graph is step 5 of
[the plan](wrap-up.md#6-the-order).

**Run on 24 Nov, Ben's MacBook** (`AAV_LADDER_FILE=/tmp/... pixi run dry-run`, then the
tool's own command, the one the **Run** button starts):

| What | Result |
|---|---|
| The run | 12 PASS, 2 SKIPPED (a Pi's link, a cable: not in the simulator), exit 0 |
| The car in the picture | on stands for the whole run; the wheels reached 0.33 m/s; its true position moved 0.0000 m; lowered at the end |
| The wheels | asked 0.10, 0.20, 0.30 m/s: reached each within 25 %. Asked down to 0.15: not reached (they coast), and not judged |
| Faults | caught in time, 5 of 6: the commands lost and the e-stop stopped the car by themselves; for GPS, IMU and lidar the watchdog named the lost sensor and **the test** stopped the car |
| The camera | **not shown**: the watchdog already called it frozen before it was lost (TODO 274). The step itself says PASS |
| A second run started over it | refused: one car, one run at a time (`tools/ladder.py` `only_run`). Found on 24 Nov: a Run pressed in the window during a run from a terminal stopped both, and the result went under the wrong run's folder; both fixed |

## Rungs 2 to 4: what they share

Built 28 Nov, the same way as rung 1: one command, a run's folder, an answer with graphs,
one saved page (`~/aav-tests/<time>-<rung>-sim/rung-<n>-report.html`).

| Rule | |
|---|---|
| The pass mark | written in `rungs.yaml` before the first run; the maths is `tools/rung_measures.py`, the answer `tools/rung_ground.py` (no ROS, tested) |
| A pass | the run's command ends well **and** its answer says PASS |
| The simulator that is open | used only if the rung can run there (below); else the rung starts its own, on its own ROS domain, with no picture, and leaves the open one alone |
| The car's side | its command is only shown: a person runs it. Every graph says **no car run yet** |
| One test alone | `pixi run ladder run 2 --only brake`: not recorded; its answer says ONE TEST ONLY |

## Rung 2: On the ground: speed up, slow down

**The question: how fast does it speed up and stop?**

| | |
|---|---|
| What runs | `pixi run car-test --lot --sim --attach --rung speed`: the `speed-up` and `brake` tests, up to 3 m/s (the car: 1 m/s) |
| Where | the open simulator if its world is `empty` or `road` (room ahead: about 80 m) **and it is wired as the car** (`esp32:=true`: the Motor Pi bridge's `pi` loop); else its own empty world, wired so (TODO 308) |
| Passes when | the car model, with `vehicle.yaml`'s numbers, predicts the car: its speed within **10 %** (rms, of the run's top speed) in both runs, and every stop within **0.2 m** of the model's. The hallway's rule ([the model against the car](actuator-tests.md#the-model-against-the-car)) |
| On the car | `pixi run actuator-test speed-up`, then `pixi run actuator-test brake` |

| Graph | Shows |
|---|---|
| Speeding up | the model's speed (dashed) over the measured, against time; the rms and its share of the top speed |
| Braking, three times | the same for the brake test (1, 2, 3 m/s, each to a stop) |
| Stopping distance against speed | each stop: measured and the model's, and how far apart |

The model is fed what the run asked of the pedals, from rest, and never reset to the
measured speed. Nothing is fitted: this asks whether `vehicle.yaml` already predicts the car.

**Run on 28 Nov, Ben's MacBook** (its own Ravensim, ROS domain 117): **PASS**.

| Run | Top speed | Model off (rms) | Share | Stops: measured, model, off |
|---|---|---|---|---|
| speed-up | 3.19 m/s | 0.035 m/s | 1.1 % | |
| brake | 3.17 m/s | 0.029 m/s | 0.9 % | 1.02, 0.99, -0.03 m; 2.39, 2.33, -0.06 m; 4.40, 4.34, -0.06 m |

Expected in Ravensim: it drives the same car model with the same numbers. The rung earns
its keep on the car, where `vehicle.yaml`'s guesses meet the real one.

## Rung 3: A straight line: speed up, hold, slow down

**The question: does it hold a speed, and drive straight?**

| | |
|---|---|
| What runs | `pixi run car-test --lot --sim --attach --rung straight`: `straight` (10 m at 0.5 m/s) and the new **`hold`** (test 4.27, TODO 266: 1 m/s for 30 s, then 2 m/s for 30 s; on the car only 1 m/s, its cap) |
| Where | as rung 2: about 100 m forward, wired as the car |
| Passes when | each hold **wanders under 0.1 m/s** from the speed asked, after its first 5 s; the straight **drifts under 0.2 m** to the side in 10 m |
| The steering | `straight`: held at 0 (it measures the drift). The holds: a light lane keeper back to their start line, at most 0.08 rad (since 29 Nov, [why](actuator-tests.md#the-hold-keeps-its-lane)) |
| On the car | `pixi run actuator-test hold`, then `pixi run actuator-test straight` |

| Graph | Shows |
|---|---|
| Holding a speed | asked (dashed) and measured, against time; a row a hold: mean, spread, the most it wandered |
| Driving straight | the side offset against the metres along the start heading (the local EKF) |

**29 Nov, evening: the holds keep their lane.** `pixi run ladder run 3` on the proving
ground (Ravensim headless, the dry run's switches, ROS domain 223), twice:

| Run | The holds wandered (1, 2 m/s) | Off the start line in ~95 m | The straight's drift in 10 m | Rung 3 |
|---|---|---|---|---|
| 17:39 | 0.010, 0.013 m/s | 0.02 m | **+0.222 m** (mark 0.2) | FAIL |
| 17:41 | 0.010, 0.012 m/s | 0.02 m | -0.073 m | **PASS** |

The first run's straight drifted with the steering at 0 all along (the straight is
unchanged): the local odometry's heading moved 2.5 deg in 10 m with the wheels straight.
Worth watching: the straight's 0.2 m mark is near what the local pose wanders.

**29 Nov: PASS** (TODO 308). The hold failed on 28 Nov because the simulator's car ran
the wrong speed loop. Now it runs the car's own.

| | Before (28-29 Nov) | After (29 Nov) |
|---|---|---|
| The car in the simulator | the plain simulator's car: the **spine's speed loop stand-in** (`sim_adapter`, the `default` gains, kp 0.3, ki 0.1) | **wired as the car** (`esp32:=true`): ego → the car's own `legacy_uart_bridge`, its `pi` loop → the ESP32 stand-in (open loop) → the car model |
| Who closes the loop on the real car | nobody on the spine: the ESP32 is open loop, and the loop is on the Motor Pi (decided 29 Nov) | the same code as the Motor Pi's |

**Why it failed: not noise.** Ravensim's wheels have no noise unless asked
(`wheel_noise:=0`); `/vehicle/odom` is the car model's own speed, the truth. The speed went
up past the target once and crept back: a peak of 1.15 m/s about 2.5 s into the 1 m/s
hold, still 0.11 m/s over at 5 s, back on 1.00 after about 15 s. That is the `default`
gains' known overshoot (the PI's zero, TODO 27, [vehicle model](vehicle-model.md#why-it-overshoots-the-pis-zero)).
The car model alone, with no ROS, gives the same: 0.106 and 0.114 m/s.

**Run on 29 Nov, Ben's MacBook** (its own Ravensim each run, ROS domain 211, a scratch
progress file):

| Run | Before: 1 m/s wandered (mean, sd) | Before: 2 m/s | After: 1 m/s wandered (mean, sd) | After: 2 m/s | After: to the side in 10 m |
|---|---|---|---|---|---|
| 1 | 0.110 (1.009, 0.025) | 0.114 (2.010, 0.027) | **0.011** (1.001, 0.002) | **0.012** (2.002, 0.003) | +0.026 m |
| 2 | 0.110 | 0.114 | **0.011** | **0.012** | -0.014 m |
| 3 | 0.110 | 0.114 | **0.011** | **0.012** | -0.009 m |
| Allowed | 0.1 | 0.1 | 0.1 | 0.1 | 0.20 m |

Rungs 1 and 2, the same day, before and after: both PASS (rung 2's model within 1.2 % and
0.9 % before, 0.9 % and 0.6 % after; its stops within 0.13 m before, 0.01 m after).

The pass mark did not change. On the car, the hold needs the bridge on
`speed_loop.mode pi` (`legacy.yaml` says `open` until pi is proven on the ground: this
rung is that proof).

**Earlier: run twice on 28 Nov, Ben's MacBook** (its own Ravensim, ROS domain 117): **FAIL** both times.

| Part | First run | In `ladder all --sim` | Allowed | |
|---|---|---|---|---|
| hold 1 m/s: wandered | 0.110 m/s (mean 1.009, sd 0.025) | 0.110 m/s | 0.1 m/s | NO |
| hold 2 m/s: wandered | 0.209 m/s (mean 1.986, sd 0.045) | 0.114 m/s | 0.1 m/s | NO |
| straight: to the side | +0.032 m in 10.0 m | +0.059 m in 10.0 m | 0.20 m | yes |

The wander is slow, not noise: averaged over 0.5 s it is still 0.10 and 0.19 m/s, and the
speed crosses its own mean about once in 25 s. Ravensim's `default` speed loop is still
settling 5 s into a hold (its overshoot, TODO 27). Fixed 29 Nov (above).

## Rung 4: Navigate, an empty costmap

**The question: does the whole stack drive from A to B with nothing in the way?**

| | |
|---|---|
| What runs | `pixi run tools/ros.sh --local python3 tools/rung_navigate.py --sim --attach`: one goal to our navigator; it records where the car really was (`/vehicle/sim/truth`) and every `/plan` |
| Where | the open simulator if it has navigation, a route of rung 4's and its car near the start: the proving ground (the dry run's world since 29 Nov: a left turn in its lot, (66, 14) to (81, 29); the ladder puts the car there), the road (x = -15 to +15 m down the lane), the campus from the EDC (`pixi run virtualcar`, about 50 m) or the test lot. Else its own: `sim.launch.py world:=test_lot`, the default stack, a left turn 15 m on and 15 m left |
| Passes when | the navigator says it reached the goal, and the car's **mean** distance off the plan in force is **under 0.3 m** (the worst is shown, not judged) |
| Scored by | `tools/scorecard.py`'s `off_plan`, the sum every recorded drive gets |
| Refused | the e-stop set (rung 1 leaves it so, as on the car: `pixi run clear estop --sim`); no navigator |
| On the car | `pixi run tools/record.sh rung4`, a goal from the map window, then `pixi run tools/ros.sh python3 tools/score_drive.py bags/<that drive>` |

| Graph | Shows |
|---|---|
| The path driven over the plan | the first plan (dashed) and the car's true path, metres from the start |
| Metres off the plan | against time, to the plan in force at each moment |

**Run twice on 28 Nov, Ben's MacBook** (its own test lot, ROS domain 117): **PASS** both.

| Run | Reached | Off the plan: mean, worst | Driven | Stopped from the goal |
|---|---|---|---|---|
| the runner alone | yes | 0.16 m, 0.34 m | 21.1 m | 0.70 m |
| `ladder run 4`, on a scratch progress file where rung 3 was passed by `--override` (to try the ladder's path; rung 3 fails) | yes | 0.14 m, 0.39 m | 21.1 m | 0.72 m |

Not run yet: on the open virtual car (`pixi run virtualcar`, the campus route from the EDC).

## Rung 5: Navigate, a hand-painted obstacle

**The question: does it go round what we drew?**

Ben, 29 Nov: "The road should be a cost map with the left side costing more than the right
side ... put cars in the way that we need to drive around. Like one on the left and one on
the right so we need to do an s curve to get through. The two cars should be spaced out so
you can go around one then the other."

![The painted road: lethal kerbs, the dear left half, a car in each lane](img/rung5-painted.svg)

### The painted road

| Part | Where (map frame, m) | Cost |
|---|---|---|
| the stretch | x = 90 to 170 | nothing painted outside it |
| kerbs | \|y\| = 3.0 to 3.5, both edges | lethal |
| the right lane | its centre y = -1.5 | 0, rising straight to... |
| the centre line | y = 0 | 80 |
| the left half | y = 0 to 3.0 | 120 |
| car 1, in the right lane | x = 117.8 to 122.2, y = -2.4 to -0.6 | lethal: go left |
| car 2, in the left lane | x = 137.8 to 142.2, y = 0.6 to 2.4 | lethal: come back right |
| start | (95, -1.5), facing east, standing | |
| goal | (165, -1.5), facing east | |

The soft costs are **added** over the inflation, as the lanes layer's, at most 252: never
a wall. With the kerbs' inflation the global costmap reads, at x = 100 (0-100): 24 at the
right lane's centre, 53 on the centre line, 74 at the left lane's centre. So the right
lane is the cheapest place across the road.

### Why the cars are 15.6 m apart

| Step | Metres |
|---|---|
| tightest turn: 1.561 / tan(0.5) (vehicle.yaml's wheelbase, max steering) | 2.86 |
| the planner's turn: 1.25 x that (nav2.yaml) | 3.59 |
| across 1.8 m (the cheap lines either side) as two arcs of 3.59 m | 4.8 along |
| the car's rear 0.3 m past car 1, its front 0.3 m short of car 2 | 0.5 + 2.1 |
| **the least gap** | **7.4** |
| the gap painted (car 1's front to car 2's rear) | **15.6**: twice that |

Neither car can be passed on its kerb side: 0.6 m is left there, the car is 1.0 m wide.
`tools/tests/test_painted.py` checks both.

### How it is painted

```text
 tools/ladder/painted.yaml ──▶ tools/painted.py (no ROS) ──▶ the cells (0.25 m)
          │                                                    │
          ▼                                                    ▼ tools/rung_painted.py
 tools/proving_ground.py: cars, red kerbs          /drivers/nav/costmap/painted (latched)
 (for the eye only)                                            │
                                                               ▼
                         costmap (aav_costmap): the painted layer (costmap::painted)
                         lethal → both costmaps, before the inflation
                         soft   → the global one only, after it
```

| Part | What |
|---|---|
| The description | `tools/ladder/painted.yaml`: about 15 lines. Change it, then `pixi run python3 tools/proving_ground.py` and `pixi run python3 tools/painted.py --svg docs/img/rung5-painted.svg` (the tests check both are current) |
| The layer | `aav_costmap`'s `painted.rs` (no ROS, tested): a grid in the map frame; 253-254 lethal, 1-252 soft, 0 nothing. **Off until something paints**: nobody publishes the topic but the rung. An empty grid takes it away; a recovery's clear keeps it |
| The topic | `/drivers/nav/costmap/painted`, `nav2_msgs/Costmap`, reliable, transient local ([interfaces](interfaces.md)) |
| Did it land? | the costmap's status says it: `painted: x 90.0 to 170.0 m, y -3.5 to 3.5 m: 1568 lethal cells, 5544 soft` |
| In the world | the two cars and red and white kerb blocks, where they are painted, with `<visibility_flags>2</visibility_flags>`: Ravensim's cameras draw them, its rays never hit them (`sim-core` `RAY_FLAG`). So the lidar never marks them: painted, not sensed |
| On the screens | the global costmap, `/drivers/nav/costmap/global`, carries the painted costs: the developer window's map draws it (its danger halo) |
| To look at it | `pixi run tools/ros.sh --local python3 tools/rung_painted.py --sim --attach --show`: paints the open proving ground and holds it until Ctrl-C; nothing drives |

### The rung

| | |
|---|---|
| What runs | `pixi run tools/ros.sh --local python3 tools/rung_painted.py --sim --attach`: paints, waits for both costmaps to say so, sends one goal to our navigator, records the truth (with heading) and every `/plan`, takes the painting away |
| Where | the open proving ground, its car at the start (the ladder puts it there); else its own: `sim.launch.py world:=proving_ground` at the start, the default stack (`--launch name:=value` adds switches) |
| Passes when | the navigator says it **reached the goal**; the body (vehicle.yaml's 2.0 x 1.0 m) **never within 0.3 m** of a painted car or kerb; **no stop** on the way (standing 1 s or more, more than 2 m from the goal, after it first moved); **keeps right**: outside car 1's passing zone (12 m before it to 8 m after it) its middle is left of the centre line for at most **10 %** of the metres |
| Scored by | `tools/painted.py`'s `judge` (no ROS, tested), from the run's `drive.yaml` |
| Opens | after rung 4 (`needs: [navigate]`); rung 6 opens after it |

| Graph | Shows |
|---|---|
| The path driven over the plan, on the painted road | from above, map frame: the painted cars, kerbs and left half shaded; the first plan (dashed), the true path |
| The room to the nearest painted thing | along the road: the body's room to the nearest car or kerb (solid), the 0.3 m mark (dashed) |

### The runs (29 Nov, Ben's MacBook)

The dry run's simulator, headless (`tools/dry_run.py`'s `SIM_ARGS`, ROS domain 223,
`tools/ros.sh --local`), then `pixi run ladder run 4` (PASS: 21.1 m, 0.14 m off the plan),
then `pixi run ladder run 5`. The default stack (`stack:=ours`) already follows with
`map_correction:=slow` (its steering, `mppi_lag_1k`; the follower's parameter read back:
true). Runs 4 and 5: the simulator started again with the switch. **PASS all five.**

| Run | Follower's map correction | Nearest: car 1 | car 2 | right kerb | left kerb | Furthest left passing car 1 | Stops | Left outside the zone | Stopped from the goal |
|---|---|---|---|---|---|---|---|---|---|
| 1 | slow (the default) | 0.64 m | 1.35 m | 1.00 m | 1.62 m | y = 0.78 | 0 | 0 % of 45 m | 0.66 m |
| 2 | slow | 0.86 m | 1.52 m | 0.83 m | 1.39 m | y = 1.01 | 0 | 0 % | 0.75 m |
| 3 | slow | 0.62 m | 1.38 m | 0.91 m | 1.67 m | y = 0.73 | 0 | 0 % | 0.72 m |
| 4 | `map_correction:=newest` | 0.79 m | 1.06 m | 0.86 m | 1.44 m | y = 0.96 | 0 | 0 % | 0.94 m |
| 5 | `map_correction:=slow`, given by hand | 0.62 m | 1.17 m | 0.92 m | 1.50 m | y = 0.87 | 0 | 0 % | 0.77 m |

Each drive: about 70 m in 29 s of the simulator's clock (`sim_speed:=3`), 3 plans.

What it shows:

- The plan goes left only as far as it must: the left half costs 120 more, so the car
  passes car 1 with its middle at y = 0.7 to 1.0, 0.6 to 0.9 m clear of it.
- Car 2 needs no move: the car is back in its lane by x = 130, 8 m before car 2.
- The two follower settings are alike here: the road is short and straight, and the
  drift `slow` fixes grows over a longer straight ([league results](history/league-results-2026-11-29.md)).

**And in the whole suite**: `pixi run ladder all --sim` in the same simulator (run 5's,
domain 223): rungs 1, 2, 3, 4, **5** and 7 PASS, in order; rung 5 0.51 m from car 1, no
stop, 0 % left outside the zone.

Not run yet: on the car (needs the painted topic on the car, and a place to paint).
The tests window draws rung 5's two lines, not yet the painted cells under them (the
report page draws both).

## Rung 7: Things around the car, moving ones too

**The question: does it find them and follow them, and does it stop for a person who could
reach its path, and only then?**

| | |
|---|---|
| What runs | `pixi run tools/ros.sh --local python3 tools/rung_things.py --sim --attach` (`--speed`, 2 m/s): `sim-check --people-only`. In the open proving ground (the dry run, `ladder all --sim`): the three cases at its crosswalk, one after another, the car put back at the start before each (`sim-check --attach`), so they are seen. Elsewhere: three runs of our own road world, headless, the default stack (`people` on), one thing each |
| The cases | **box**: a parked 1 m box 3.5 m right of the lane, 15 m ahead. **parallel**: a walker 4 m right (the sidewalk), 22 m ahead, walking towards the car at 1.2 m/s. **crossing**: a walker 4 m right, 20 m ahead, stepping out at 1 m/s as the car comes |
| Passes when | in each case the thing is on `/world/things` within **1 s** of being placed and its **mean** distance from the truth is **under 0.5 m**; the car reaches its goal; for the box and the walker along, **no false stop** (standing 1 s or more short of the goal, but for the road's own stop line, a sign or the goal); for the crossing walker, **0.3 m or more** clear ahead of the bumper while the car moves. The place 1 s on (`ahead`) is shown, not judged |
| Scored by | `tools/people_measures.py` (no ROS, tested), from the run's `people.json` |
| The rule it tests | [the stop for people](stopping.md#the-stop-for-people-could-they-reach-the-path-29-nov): a person's reachable circle (2.5 m/s, any way) against the car's path until it could stop |

| Graph (one a case) | Shows |
|---|---|
| The speed past it | the car's speed (solid) under the behaviour's cap (dashed), from when the thing was placed; with found, followed, the place 1 s on (its error, and how often inside 2 sigma), the stops, the clearance |

**Run three times on 29 Nov, Ben's MacBook** (`pixi run ladder run 7`, a branch's
worktree, ROS domain 147, a scratch progress file and tests folder): **PASS** all three.

| Case | Found | Off the truth (mean) | 1 s on: off, inside 2 sigma | The car |
|---|---|---|---|---|
| parked box, 3.5 m right | 0.39 s, 3 of 3 | 0.12 m | 0.15-0.17 m, 100 % | never stopped or slowed for it; stood only at the road's stop line |
| walker along the sidewalk, 4 m right | 0.39 s | 0.09 m | 0.12-0.14 m, 100 % | **no false stop**; slowed to 1.16, 1.20, 1.22 m/s passing them (APPROACH(person)) |
| walker crossing | 0.39 s | 0.10-0.11 m | 0.15-0.16 m, 100 % | stood for them (WAIT(moving): they walked onto the road ahead); **1.10, 1.14, 1.23 m clear** ahead of the bumper |

What it shows, and what it doesn't:

- The prediction's doubt is generous: 0.86 m (one sigma) 1 s on, against errors of
  0.12-0.17 m, so the truth was always inside 2 sigma. An honest filter would be tighter
  (its acceleration noise is 1.5 m/s²).
- The crossing walker is held by the older rule first (the road ahead within 3 s), before
  their circle meets the path: the stop for people did not have to act there.
- In 2 of 3 runs a short WAIT(moving), about 1 s, as the car set off with the walker along
  the sidewalk 18 m ahead: not yet explained (their tracked speed was steady, -1.2 m/s
  along).

**Before the fix, in `ladder all --sim`** (the same day, the dry run's simulator open on
domain 147, rung 7's own on another): rungs 1 to 4 PASS, rung 7 FAIL on "found" (1.2-1.6
s). The checker listened to `/world/things` only after placing the thing, so "found"
held its own subscription's start (0.8 s alone, more beside a second simulator). It now
listens first and places the thing through its own client, so the time is the things'
own: 0.39 s.

## The full suite: rungs 1 to 4 in order

**With rung 7 built, 29 Nov** (Ben's MacBook, a branch's worktree, ROS domain 147, a
scratch progress file, no dry run open; `ladder all --sim` opened it): rungs 1 to 4 PASS
(415, 55, 116, 30 s; rung 4 0.03 m off the plan, 0.78 m from the goal), so the stop for
people changed nothing below rung 7; rung 7 FAIL on "found", a fault of its checker,
fixed and run again 3 times alone, PASS ([rung 7](#rung-7-things-around-the-car-moving-ones-too)).

**One wiring, the car's, 29 Nov** (Ben's MacBook, a branch's worktree, ROS domain 219, a
scratch progress file and tests folder, no dry run open). The dry run's simulator is now
wired as the car (`esp32:=true esp32_loop:=pi`: the ESP32's stand-in and the Motor Pi
bridge's own speed loop), so every rung runs in it.

| Rung | Result | Time | Its numbers |
|---|---|---|---|
| 1 On stands | PASS | 239 s | the preflight's top speed 0.39 m/s (0.30 asked, the stop at 0.46); the wheel steps 1.23, 0.95, 0.98 x |
| 2 On the ground | PASS | 56 s | |
| 3 A straight line | PASS | 117 s | the hold wandered 0.010 and 0.012 m/s (the mark 0.1) |
| 4 Navigate | PASS | 30 s | 29.2 m; off the plan 0.04 m mean, 0.14 m worst; 0.81 m from the goal |

Run again twice more, the same way: rungs 1-4 PASS both times (rung 1 239 and 241 s, the
top speed 0.39 m/s each time). A third try in between left rung 1 NOT RUN: the car was not
put at its start, as the simulator had just opened and was not heard yet ("no simulator
heard"); rungs 2-4 passed in it.

The first try that morning failed rung 1: on stands the bridge's loop drove the free wheels
with the car's model, 0 to 0.51 m/s for 0.30 asked, and the 0.46 m/s stop ended the
preflight. The fix is the loop's, not the limit's
([the speed loop on stands](actuator-tests.md#the-speed-loop-on-stands), TODO 285).

**In one simulator, 28 Nov night** (Ben's MacBook, from a branch's worktree, ROS domain
147 kept on the Mac, a scratch progress file and tests folder, no dry run open). It opened
the dry run's simulator (`world:=road nav:=true`) and its picture, ran each rung in it,
then closed it ("nothing is left running"). Every run's report says the same place:
"the Ravensim already running on this computer (attached ...; ROS domain 147)".

| Rung | Result | Time | The car put at its start |
|---|---|---|---|
| 1 On stands | PASS | 229 s | already there (x = -180), lifted onto stands |
| 2 On the ground | PASS | 64 s | already there, on the ground |
| 3 A straight line | FAIL (the hold: 0.110 and 0.114 m/s, the mark 0.1; TODO 308) | 119 s | moved back to x = -180 |
| 4 Navigate | SHUT: rung 3 has not passed | | |

Rung 4 alone, then, in the same kind of open simulator (the dry run, ROS domain 147; rungs
1 and 3 passed by `--override` on the scratch file only, to open it): `pixi run ladder run
navigate` put the car at x = -15 and it drove down the lane: **PASS**, 29.3 m, off the plan
0.03 m mean, 0.07 m worst, 0.69 m from the goal.

**Flaky beside a busy desktop.** With the dry run's three windows open and the computer's
load at 12 to 14, three runs in a long-open simulator failed for its load, not their
logic: rung 1's preflight twice (a different check each time: "slows down", "IMU still"),
rung 2 once ("no /vehicle/odom for 0.5 s"), and rung 4 once (the follower gave up after
10 m). The fresh session above passed. TODO 309.

![The tests screen while ladder all --sim runs rung 1: RUNNING, its step, its lines](img/ladder-window-live.png)

The window's own screenshot, 28 Nov, while the session ran rung 1 in the dry run's simulator (the window before its 29 Nov redesign: [today's](#the-tests-screen-pixi-run-ladder-window)).

**Earlier, 28 Nov** (each rung its own simulator, as `--headless` does now): `pixi run ladder
all --sim`, Ben's MacBook, ROS domain 117, a fresh progress file; one report,
`~/aav-tests/<time>-all-sim/ladder-all.html`.

| Rung | Result | Time |
|---|---|---|
| 1 On stands | PASS | 326 s |
| 2 On the ground | PASS | 67 s |
| 3 A straight line | FAIL (the hold) | 120 s |
| 4 Navigate | SHUT: rung 3 has not passed | 0 s |
| 5 to 9, S | not built yet | |

Bottom first, as the ladder means: rung 4 stays shut until rung 3 passes (TODO 308).

## The dry run: `pixi run dry-run`

**Everything we will do with the real car, done first with the simulated one you can see**
(Ben, 22 Nov: "control the car in ravensim the same way we would control the actual car
... a dry run of everything we will do in real life"; TODO 273).

```bash
pixi run dry-run                     # three screens: Ravensim's, the hardware panel, the tests
pixi run dry-run --nav --debug       # and the navigation view alone, and the debug screen
pixi run dry-run --no-panel          # without the hardware panel
pixi run clear estop --sim           # a person clears the e-stop a test left set
```

Which window is which screen, and why no RViz opens:
[RViz and ours](hud.md#rviz-and-ours) (since 23 Nov the hardware panel opens by default).

| It opens | What it is | For |
|---|---|---|
| the simulator | `sim.launch.py`, no window of its own; its lines go to `/tmp/aav-dry-run/domain-<id>/sim-launch.log` | the car |
| the simulator's picture | the developer window, live (`pixi run dev-window --live`) | watching the car while a test runs |
| the tests screen | below | running a rung, reading its answer |
| `--panel` | the hardware panel (`pixi run hw-panel`) | every sensor's number; the buttons |
| `--debug` | the debug screen (`pixi run debug-hud`) | the lidar, the localizers |

Ctrl-C, or closing the ladder window, stops every process group it started; it says
"nothing is left running", or names what is. It refuses to start beside another simulator,
or anything else that announces on `/system/source`.

**The world it picks.** The tests' own simulators differ (the stands test takes the road
world with cameras; the hallway and the lot an empty world without). The dry run needs one
world for all of them:

| Switch | Why |
|---|---|
| `world:=proving_ground` | a station per rung ([the proving ground](#the-proving-ground-29-nov)); the stands test waits for a camera's picture, and its faults break the camera and the lidar: both need something to see (`world:=road` until 29 Nov) |
| `nav:=true` | rung 4 drives with the navigator (since 28 Nov). It drives only on a goal, at twist_mux's 20, under the tests' 60: rungs 1 to 3 passed beside it |
| `faults:=true` | the stands test's step 5 breaks sensors on purpose |
| `sim_speed:=3` | ego's cap, for the lot's tests at 2 and 3 m/s |
| `start_x:=-180`, `geofence_radius:=370` | the stands pad, rungs 1 to 3's start; the fence ends at x = 190, before the road's end |

Any `sim.launch.py` switch can follow the command (`pixi run dry-run world:=empty`); yours win.

| As on the car | In the dry run |
|---|---|
| the stands test's last step sets the e-stop, and it stays set | the same. The next test is **refused** until a person clears it: `pixi run clear estop --sim` (`--sim`: this computer only) |
| a person puts the car on stands, and takes it off | the runner does: up for phase A, down after; down first for the hallway and the lot. The window's switch does it by hand |
| a person puts the car back on the start line | the ladder does, before each rung (`tools/sim_place.py`); a test run by hand drives on from where the car is |
| the heartbeat fault: a cable pulled | the runner pauses the output mux of **this** simulator (the dry run tells it which process group is its own) |

**Tested, 22 Nov, Ben's MacBook.** See [what can be dry-run](#what-can-be-dry-run-from-the-screen).

### The tests screen: `pixi run ladder-window`

```bash
pixi run ladder-window               # the tests screen (the first time: cargo builds Bevy)
pixi run ladder-window --pretend     # sample data: nothing runs, nothing is recorded
pixi run dry-run                     # the screen beside a simulator you can watch (above)
```

Redesigned 29 Nov (Ben: "This screen is really noisy ... More images less text and more
concentrated text"). Three columns, one job each:

```text
┌──────────────────────────────────────────────────────────────┐
│ [ ▶ Run all ]  ▶ Rung 3 running · 3 of 5 · 4 min · load OK    │  status only
├──────────────┬───────────────────┬───────────────────────────┤
│ THE RUNGS    │ ITS STEPS         │ RESULT | BEFORE | CAR ... │  small tabs
│ ✓ 1 Stands   │ ✓ 1 straight line │ the one you picked:       │
│ ✓ 2 Ground   │ ▶ 2 hold    NOW   │ its graph, and 2-3 short  │
│ ▶ 3 Line NOW │                   │ lines, each with its mark │
│ ⚠ 7 Things   │                   │                           │
│ 5 6 8 9 S not built (folded)     │                           │
├──────────────┴───────────────────┴───────────────────────────┤
│ messages: one line each, newest at the bottom                │
└──────────────────────────────────────────────────────────────┘
```

![The tests screen, pretend data: rung 3 running its step 2, the rungs 1 to 7 with their marks](img/ladder-window.png)

| A rung picked: a step, its graph | Rung 7 failed on a busy computer: amber |
|---|---|
| ![Rung 1, step 4: steering rate, its graph and numbers](img/ladder-window-step.png) | ![Rung 7: FAIL, the computer was busy: run it again](img/ladder-window-busy.png) |

Pictures: the window's own screenshots, pretend data (`--pretend`, `--rung`, `--step`,
`--screenshot`), 29 Nov, Ben's MacBook.

| Mark | Means |
|---|---|
| green tick | PASS |
| red cross | FAIL |
| amber triangle with ! | FAIL while the computer was busy: [run it again on a quiet computer](#the-full-suite-pixi-run-ladder-all-sim) |
| blue play arrow, ringed, NOW | running now |
| grey tick | a step this run has done; its result comes at the end |
| empty ring | not run yet |
| grey disc with a bar | shut: a rung under it has not passed |

| Part | Shows | Does |
|---|---|---|
| top | **Run all** (or **Stop** while this window runs something), and one line: which rung runs, which of how many, its step, how long, the load (`load OK`, or amber `BUSY`). Nothing running: how the last session ended | **Run all**: `pixi run ladder all --sim`. **Follow the run**: back to the rung running, after a click elsewhere |
| left: **the rungs** | 1 at the top, in number order; a mark each; the car's mark beside it once the car has a result; the rungs not built folded into one grey row | click: its steps in the middle, its result on the right |
| middle: **its steps** | "The whole rung", then its steps numbered 1, 2, 3 (the testing plan's number, `4.27`, is in the hover); the one running ringed, NOW | click: that step on the right |
| right: **RESULT** | a rung: its mark, its question, one line a graph (each with its mark), the faults in one line, **Run rung N**, **Open the report**, the graphs; folded: **More about this rung** (pass mark, chapter, where it runs, which run is shown, every step's table, fits). A step: its mark, its line, the fault's time against the time allowed, three of its numbers, **Run this step alone**, its graph; folded: all its numbers | the selection follows the run until you click |
| right: **BEFORE YOU START** | the checks that move no car, a mark and a **Run** each; **The simulated car**: on stands or on the ground, and its one button | as before |
| right: **ON THE CAR** | the car's result, its command as text, "a person starts a car test" | **Copy** only |
| right: **BY HAND** | write down a result by hand | `pixi run ladder record ...` |
| right: **RESEARCH** | the barrier watch (the MPC's barriers, off by default): not a rung | as before |
| bottom: **messages** | the run's lines, newest at the bottom; during a session typed in a terminal, its newest lines | |

| Rule | |
|---|---|
| The window never moves the car | it has no control that starts a car test; every run it starts is the tool's simulator run (`--sim`); the jacks switch is the simulator's only (`--sim`, `--local`, refused when `/system/source` says REAL) |
| The tool is the only writer, and the only reader of a run's files | the window reads `ladder --json` every 2 s and `ladder session <rung> --json` when a rung is chosen or a run ends; every rule stays in `tools/ladder.py`, and every number on the screen is `tools/rung_answer.py`'s, already in words |
| Colour is never the only signal | every mark is its own shape (drawn, not a font's emoji), with its word in the hover and on the right; the graph's lines differ by their dashes, and the legend says which is which |
| Closing the window stops its run | a simulator it started is not left behind; one that was already open stays, as its owner's |

The code: `ros/hud/aav_dev_window` (`src/ladder_window/`, and the logic in `crates/ladder-core`).

**Also on the hardware panel (25 Nov, the test bench, [wrap-up step 3](wrap-up.md#4-the-screens-eight-become-four)).**
The hardware panel has a **LADDER** tab: the ten rungs, a rung's question, Run in the
simulator and Stop, the answer's verdict, its graphs and numbers, the faults, and the
jacks switch. The same `ladder-core`, so the same rules; the car's command is only shown.
It is there in `hw_panel` and in the map window's HARDWARE page
([the LADDER page](hud.md#the-ladder-page-the-test-bench)). Not there yet: the checks'
Runs, one test at a time, Record by hand, Open the report: those are still this window's.

## What can be dry-run from the screen

**This section is the record of 22 Nov, under the old rungs' names** (bench, stands,
hallway, lot, route); the ladder has been [the ten rungs](#where-we-are-pixi-run-ladder)
since 23 Nov, and of these only the stands run is a rung today.

Ben, 22 Nov: "so I can figure out if we are testing everything". Filled from what was
built and **run on 22 Nov** (Ben's MacBook, `pixi run dry-run --panel --debug`, the tests
started by the ladder tool's own commands, the ones the window's buttons run). "From the
screen" = the ladder window beside the simulator you can see.

**The session cards** ([the testing plan](testing-plan.md#the-sessions-as-cards)):

| Card | From the screen? | What ran, and what is missing |
|---|---|---|
| 0: after the install | 🟡 partly | the **bench** rung runs `bench-check` (its own stand-in, no picture; not run tonight). The boxes on the real boards have no twin |
| 1: the boot self-test | ❌ no | no rung runs `pixi run check` or reads `/safety/self_test/status`. The stands preflight counts every sensor's rate; the e-stop press is stands step 5h |
| 2: stands (phase A) | ✅ yes, 12 of 14 steps | **ran: 12 PASS, 2 SKIPPED**, the heartbeat fault included. Skipped: a Pi's link, a cable (no Pi, no cables). Not there: the steering's ends on the hardware panel (B1-B9), the wheel watcher with a tachometer |
| 3: map the hallway | ❌ no | `record-drive --sim` starts its own simulator from a terminal; no rung, no button |
| 4: the hallway, empty (phase B) | ✅ yes | **ran: 12 of 12 passes, the fitted model matched all 12**. Not as the car: nobody turns the car round (no slope from both ways), no NDT, the "hallway" is open ground |
| 5: the hallway, a person aboard | 🟡 partly, not run | `pixi run dry-run payload:=80` then the hallway rung should do it; nothing records the weight (TODO 257) |
| 6: the lot | ✅ yes, in the simulator | the whole session passes with the `default` speed loop, 6 of 6 (23 Nov), since `speed-up`, `brake` and `throttle-map` hold their top speed 2.5 s before slowing ([why](actuator-tests.md#why-it-fails-23-nov), TODO 275). Not as the car: no room limit, and nobody turns it round |
| 7: a campus mapping drive | ❌ no | a person drives it; `record-drive --sim` is a terminal's |
| 8: offline processing | ❌ no | no car and no simulator in it: laptops, hours |
| 9: the car drives itself | 🟡 partly | the **route** rung runs one scored drive round the test lot through the whole stack (**ran: every goal reached, exit 0**), in its own simulator with **no picture**, not on the campus, not on a map of ours |

**Every test** ([Actuator tests](actuator-tests.md#the-tests)):

| Test | From the screen? | Ran 22 Nov, attached to the simulator in view |
|---|---|---|
| `preflight`, the sensors alone | ✅ | PASS, in the stands session |
| `steer-sweep`, `steer-rate`, `steer-centre` | ✅ | PASS, in the stands session; `steer-sweep` alone too, with its graph |
| `wheel-steps` | ✅ | PASS |
| the faults: heartbeat, GPS, IMU, camera, lidar, e-stop | ✅ | PASS. The camera's passes on FROZEN, not on lost (TODO 274) |
| the faults: a Pi's link, a cable | ❌ | no Pi and no cables in Ravensim |
| `hall-coast`, `hall-speed-up`, `hall-brake`, `hall-steer` | ✅ | 3 passes each, all PASS; `hall-brake` alone too |
| `coast`, `circles`, `straight` | ✅ | PASS, each alone |
| `speed-up`, `brake`, `throttle-map` | 🟡 they run, and stop themselves | FAIL: "the speed rose ... while the command fell" at 3, 2 and 1.5 m/s. Up to 1 m/s, the real car's cap, they pass |
| hold a speed, a steering step on the ground, a lane change | ❌ | not built (TODO 266) |

| Not run by a person yet | |
|---|---|
| the window's buttons | every command above was typed as the tool's command (`pixi run ladder run <rung> [--only <test>]`), with the windows open; a click on **Run** starts the same command (the window's tests cover that), but nobody has clicked it beside a simulator |
| the picture while a test runs | the developer window was open; nobody watched it |

## The rules of evidence

| Rule | Means |
|---|---|
| Write the claim first | one sentence a run could show to be wrong |
| Fix the pass mark first | the number that decides, before the run, not after |
| Always a baseline | the same run without the new thing |
| Repeat | one run is a story; three or more give a spread (mean ± sd) |
| Keep everything | the commit, the command, the settings, the recording |
| A failure is a result | written down the way a pass is |

## Set 1: the ladder

The chain of evidence below still holds. Since 23 Nov its steps are run as
[the ten rungs](wrap-up.md#1-the-rungs): steps 0 to 2 are the checks before you start,
step 3 is rung 1, steps 4 and 5 feed rungs 2 and 3, step 6 rungs 4 to 6.

Each step **uses** the numbers of the step before, and **proves** them by getting the
result the model said it would.

| Step | Where | It measures | It proves the step before by | Hands on |
|---|---|---|---|---|
| 0 | laptops: unit tests, the pretend car | nothing: it checks the code against the maths | — | code that does what we wrote |
| 1 | Ravensim, the whole stack | the scores of a drive | the code works together, not only in parts | a stack fit to put on the car |
| 2 | bench: the real boards, no car | messages, timing, the locks | the stack talks to the real electronics as it did to the simulator's | a car safe to switch on |
| 3 | stands (phase A) | steering: angle, rate, centre; the wheels follow a speed | the bench's commands move the real actuators, the right way | steering numbers → `vehicle.yaml` |
| 4 | hallway (phase B) | speed up, coast, brake: dead time, lag, stopping distance | the model with step 3's numbers predicts the real run | throttle and brake numbers → `vehicle.yaml` |
| 5 | lot | the same at 2 to 3 m/s; circles; a straight line | the hallway's numbers still hold at speed | a model good to 3 m/s |
| 6 | a route, the car driving itself | the same scores as step 1 | the simulator's drive (step 1) predicted the car's | the capstone's result |

**The loop that closes it:** after steps 3 to 5 the new numbers go into `vehicle.yaml`,
the simulator runs steps 0 and 1 again with them, and step 6's scores are compared with
step 1's. The pass mark that exists today: the model's speed within 10 % of the car's, its
stop within 0.2 m ([the model against the car](actuator-tests.md#the-model-against-the-car)).

## The same test, on the car and in the simulator

One command, with `--sim` for the twin. The report has the same form both ways.

| Test | The step input | What we read | Measured by | Tunes | Built |
|---|---|---|---|---|---|
| `speed-up` | speed: 0 to the cap | time to each speed, acceleration | wheels, IMU | `max_accel`, `throttle_lag` | ✅ |
| `brake` | speed: 1, 2, 3 m/s to 0 | stopping distance, deceleration | wheels, IMU | `max_brake`, `brake_lag` | ✅ |
| `coast` | pedals off at 2 m/s | how fast it slows | wheels | `drag` | ✅ |
| `throttle-map` | speed: ¼, ½, ¾, all of the cap | acceleration per throttle | wheels, IMU | `throttle_deadband` | ✅ |
| `steer-sweep`, `steer-rate`, `steer-centre` | steering: lock to lock, small steps | angle, rate, centre | the steering sensor (or by hand) | `steer_rate`, `steer_lag`, `steer_offset` | ✅ |
| `circles` | a fixed steering angle at 1 m/s | the circle's radius | the local EKF, GPS | the real angle per command | ✅ |
| `straight` | steering straight, 10 m | drift to the side | the local EKF, GPS | `steer_offset` | ✅ |
| `car-test --hallway` | all of the above, several passes | each number **with an error bar**; the model over the run | wheels, IMU, NDT | the transfer functions | ✅ |
| `hold` | 1 m/s for 30 s, then 2 | how far the speed wanders | wheels | the speed loop | ✅ 28 Nov (rung 3) |
| A steering step on the ground | 0 to 0.1 rad at 1 and 2 m/s | yaw rate: delay, overshoot, settling | IMU, the local EKF | `steer_lag` on the ground; the model's yaw | ⬜ to build |
| A lane change | 2 m to the side over 15 m, by the follower | sway: metres side to side, how often the steering changes side | the local EKF, GPS | the follower's tuning | ⬜ to build (the scorecard has the sway number) |

**The stands twin is on stands too** (TODO 272, 22 Nov). `car-test --stands --sim` starts
its Ravensim with the car on jacks and lowers it at the end: the rear wheels spin and steer,
the car stays put, and the wheels disagree with the IMU and the GPS, as on the real stands
([how](actuator-tests.md#the-simulated-car-on-stands-pixi-run-jacks)). Before, the simulated
car crawled in arcs and the stands checks ran backwards.

| The first honest run found | Fixed |
|---|---|
| "GPS still" failed on a still car: the receiver's noise passes 0.1 m/s one reading in seven | the median decides, not the largest |
| the live IMU watch stopped a still car one run in three (Ravensim's IMU noise, 0.2 m/s²) | the mark allows for the IMU's own noise at rest, never over 0.25 m/s; a quiet IMU keeps 0.15 |

Both would have shown up first on car day.

GPS and NDT are the **outside witnesses**: they do not pass through the wheels or the IMU,
so they catch a wrong wheel size or a drifting IMU.

## Set 2: the algorithm tests

Every algorithm for a job (a path follower, a planner) is a drop-in for the others, so
every one takes the same tests.

| Test | The question | Scored by | Built |
|---|---|---|---|
| The league's routes | which drives the route best? | `tools/score_drive.py`: time, metres off the plan, sway, holds; 3 or more runs | ✅ |
| A sideways step | started 1 m off the path, how does it come back? Overshoot, settling time | the same harness for every follower | ⬜ exists for `mpc_lag_rs` only |
| A speed step | asked from 1 to 2 m/s, how does it get there? | the same | ⬜ |
| A stop at the goal | how far from the mark, how hard the brake? | the scorecard | ✅ |
| A ghost ahead | does it stop, and how far before? | `sim-check --ghost` | 🟡 runs; it reports FAIL for every follower (it listens for the costmap on an old name) |
| The time of a tick | does it answer inside its period? | the follower's status | ✅ per follower; ⬜ one table |

A challenger replaces the default only by [the league's rules](league.md#how-a-challenger-wins).

## What is missing

| # | Gap | TODO |
|---|---|---|
| 1 | Two tests marked "to build" above: a steering step on the ground, a lane change (hold a speed was built 28 Nov) | 266 |
| 2 | One step-test harness for every follower (sideways step, speed step), with one table | 267 |
| 3 | `sim-check --ghost` listens on the costmap's old name | 268 |
| 4 | A run log: every test run's commit, command, settings and result in one place | 269 |
| 5 | Step 6 against step 1: the car's scores beside the simulator's for the same route | 270, after the car drives |
| 6 | ~~The lot and route rungs have no one-command simulator twin~~ built 22 Nov: `car-test --lot --sim`, `measure controllers --tours lot`. Left: the lot's twin does not judge the 10 % / 0.2 m rule; the route's is scored by the league's table, not by `score_drive.py` on a recording, and runs with no picture | 273 |
| 7 | ~~One command for the screens side by side~~ built 22 Nov: `pixi run dry-run` | 273 |
| 8 | The hardware panel and the debug screen do not show "on stands" (the ladder window and `pixi run jacks status --sim` do) | 273 |
| 10 | ~~The stage-4 tests stop themselves above 1 m/s in Ravensim~~: done 23 Nov, the tests hold their top speed 2.5 s; the runaway rule and the speed loop unchanged. Left: the `default` loop still overshoots (11 % at 1 m/s), TODO 27 | 275 |
| 11 | ~~Nobody puts the simulated car back on the start line~~ done 28 Nov: the ladder puts it at each rung's start (`tools/sim_place.py`). Left: a test run by hand still drives on from where the car is | 273, 309 |
| 9 | On stands the simulator's free-wheel mass (20 kg) and drag are guesses; its odometry reads the rear wheels, today's car the front | 49b, and a stands measurement |
