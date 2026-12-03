# own-planner: the log

Sections moved out of [own-planner.md](../own-planner.md) to keep it short; word for word.

## Moved from own-planner.md on 2 Dec

### The scores (16 Nov, our simulator, the University Drive tour)

`own_calm` (ours) with `behaviour:=true`, `--reversing`, 2.5 m/s; kept right by
`tools/lane_score.py`. Results in `/tmp/w148` (not in git).

| Variant | Runs | Legs reached | Sway (m/s²) | Left-right changes /100 m | Off the lane's centre (m) | Over the centre line | Crossings |
|---|---|---|---|---|---|---|---|
| As now | 3 | 7 of 9 | 0.093 | 9.7 | 1.51 | **68 %** | 32 |
| `lane_costs:=true` (the ramp) | 3 | 8 of 9 | 0.087 | 9.1 | 0.59 | 1 % | 2 |
| `path:=lane` | 6 | 11 of 18 | **0.063** | **6.5** | **0.10** | **0 %** | 2 |

| Leg, s each run (x: not reached) | Onto University Drive | Down it | Round the bend |
|---|---|---|---|
| As now | 43, x, 43 | 60, x, 60 | 69, 122, 68 |
| `lane_costs:=true` | 46, x, 41 | 60, 102, 60 | 68, 68, 68 |
| `path:=lane` | x, 43, 43, 43, 44, 45 | x, 60, x, x, 61, 61 | x, 67, x, x, 68, 68 |

**Read with care.**

- **Every leg missed, in every variant, was the computer, not the path.** Another
  session ran a second simulator at the same time (load 17-37 on 16 cores): the local
  costmap went over 0.8 s old and the follower gave up, the sensor watchdog went stale,
  or (2 runs) the global costmap never came, so the planner had nothing to plan on.
  On the quietest runs all three reached every leg (`path:=lane` 6 of 6, the others 3 of 3).
- **The time is the same** when a leg is reached: 43, 60 and 68 s.
- **The first version** joined the car with the lattice at every replan (once a second);
  on the bends it backed up now and then: 10 reversals in 2 runs, the bend leg 86-109 s.
  Now a car on its lane is joined straight: 0 reversals in 6 runs.
- The campus tour (2 runs each, the same load): 2, 1 and 4 of 6 legs; `path:=lane`
  fell back to the lattice there, as expected.

**The verdict then: a challenger, proposed for `ours`.** It kept the lane best and swayed
least, but its reached column was lower on paper (the load), and the league asks for 3
clean runs of each on the same routes.

### The scores (our simulator, 16 Nov)

`measure controllers --stacks own_calm_chunks --tours university_box --runs 3 --reversing
--launch behaviour:=true lane_route:=true`: the car starts in University Drive's right
lane, a 1 m box on the lane's centre 35 m ahead, the goal 90 m on. Scored by
`tools/lane_score.py --box 118.39 -145.69`. Load 6-12. Results in `/tmp/r3` (not in git).

| Variant | Runs | Reached | Over the centre line, most (m) | Over it (s) | Left the lane, m before the box | Back near the lane centre, m after | Closest to the box (m) | Sway (m/s²) | Stops, reversals |
|---|---|---|---|---|---|---|---|---|---|
| Before (the lattice, 12 m) | 3 | 3/3 | 1.20 (1.05-1.29) | 13.2 (8.5-22.5) | 0.4 | 18.5 | 0.84 | 0.093 | 0, 2 |
| The lattice, 18 m | 2 | 2/2 | 1.11 | 9.3 | 8.3 | 13.6 | 0.91 | 0.096 | 0, 0 |
| Pass, 12 m, clearance 0.3 | 3 | 3/3 | 0.74 | 4.0 | 0.7 | 8.5 | 0.46 | 0.063 | 1, 2 (one run stood 45 s) |
| **Pass, 18 m, clearance 0.5 (now)** | 3 | 3/3 | **0.78 (0.52-1.03)** | **4.8** | 3.4 | **9.1** | 0.58 (0.32-0.83) | **0.067** | **0, 0** |

| What it says | So |
|---|---|
| over the line a third as long, back in half the distance | the pass leaves the lane only beside the box |
| closer to the box (0.58 m, least 0.32) | it moves the least that clears; the box's place wanders with the EKF (0.35 m) |
| clearance 0.3 m came within 0.16 m once (seen far off, the box looked narrower) | hence 0.5 m |
| the first try, 12 m: one run stood 45 s at the stop zone, then backed | hence 18 m |

**A person crossing** (`sim-check --moving-only`, the road world): still waited for
(APPROACH, WAIT, GO, 0.61 m from the walker), goal reached. A parked box there
(`--behaviour-things-only`): passed, never waited for, 2.20 m clear. By the sums the
road world's one lane (4.5 m) has no room for a pass (1.45 m to the kerb, 1.5 m needed),
so that was the lattice, as before (the status wasn't recorded).

**Nothing worse without obstacles** (`--tours university --runs 2`, the same stack):

| | Legs | Time (s) | Sway (m/s²) | Off the path, mean / worst (m) | Off the lane's centre (m) | Over the centre line |
|---|---|---|---|---|---|---|
| Before (16 Nov, [chunks](../own-costmap.md#the-scores)) | 6 of 6 | 342 | 0.060 | 0.09 / 0.57 | 0.05-0.17 | 0 % |
| Now | 6 of 6 | 341 | 0.056 | 0.09 / 0.58 | 0.06-0.18 | 0 % |

**In `ours` since 16 Nov** (the defaults: `lane_pass:=true`, the 18 m layer).

**Left:** a car coming the other way (the costmap sees only where it is now); a
one-lane road (the lattice still leaves the road); a longer box (a parked car) and two in
a row; `lane_map:=` with `LaneCritic` driven; the car.

## Moved from own-planner.md on 3 Dec

### In our simulator (8 Nov)

`measure controllers --planners lattice own --reversing`, MPPI follows, 3 runs each.
Before each leg, both planners plan **from the same spot on the same map**.

#### The test lot (4 legs a tour)

| | Nav2's lattice | Ours |
|---|---|---|
| Legs reached | **12 / 12** | **12 / 12** |
| Tour time, 3 runs | 187, 186, 187 s | 182, 181, 189 s |
| Path length, all legs | 135-138 m | 136-138 m |
| Changes of direction, all legs | 2, 2, 2 | 3, 2, 4 |
| Tightest turn | 3.52-3.54 m | 3.52-3.57 m |
| Turns tighter than the car can | none | none |
| One plan, the whole call (wall) | 4-41 ms | 3-37 ms |

Same spot, same map, leg by leg: the lengths agree within 2 m (once 2.2 m: 44.2 against
42.0 m), and the times within a few ms.

#### The campus (3 legs, 2.5 m/s)

| | Nav2's lattice | Ours |
|---|---|---|
| Legs reached | 3 / 9 | 4 / 9 |
| "Out of the lot" (47 m), same spot | 7-12 ms | 2 ms |
| "Along the road" (254 m), same spot | 138-151 ms | **168-195 ms** |
| "Round the bend" (246 m, once), same spot | 780 ms | **914 ms** |

- **Both failed the same way:** at the start of "along the road" MPPI said "Optimizer
  fail to compute path" and Nav2 gave up (Nav2's planner 3 of 3, ours 2 of 3). The
  follower, not the planner: both planned the same 254 m path. Then "round the bend"
  started from wherever the car stopped, often too near the kerb to fit (both planners
  said "start occupied").
- **Ours is about 20 % slower on long legs.** Likely the per-move collision checks
  (above). Both are far inside the 1 s replanning period and the 5 s limit.
- TODO 140's P4-to-Fieldhouse route was not run: these legs already fail before the
  planner matters.

#### The verdict

- **As good on the test lot:** the same legs, paths and times as Nav2's lattice.
- **A little slower on the campus's long legs;** nothing there decides between them yet.
- Nav2's lattice stays the default. Next: make ours faster (remember each node's check,
  as Nav2 does, where it is safe), and Hybrid-A* for forward only.
