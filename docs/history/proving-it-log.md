# proving-it: the log

Sections moved out of [proving-it.md](../proving-it.md) to keep it short; word for word.

## Moved from proving-it.md on 2 Dec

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
  drift `slow` fixes grows over a longer straight ([league results](league-results-2026-11-29.md)).

**And in the whole suite**: `pixi run ladder all --sim` in the same simulator (run 5's,
domain 223): rungs 1, 2, 3, 4, **5** and 7 PASS, in order; rung 5 0.51 m from car 1, no
stop, 0 % left outside the zone.

Not run yet: on the car (needs the painted topic on the car, and a place to paint).
The tests window draws rung 5's two lines, not yet the painted cells under them (the
report page draws both).
