# Trials: a challenger beside the champion

A **trial** is a new algorithm that runs **beside** today's default, chosen at launch, and
is **scored on the same routes**. It becomes the default only once it wins (Ben, 29 Oct).

**The current list of areas, champions and challengers, and how they are scored, is
[The league](league.md).** This page keeps the commands and the fair-scoring rules for
localizers.

| You want | Go to |
|---|---|
| Which algorithm leads each area, and its challengers | [The league](league.md) |
| The latest scores (2 Dec) | [League results, 2 Dec](league-results-2026-12-02.md) |
| Every trial's dated results (29 Oct-15 Nov, most in Gazebo inside Nav2) | [The trials' log](history/trials-log.md) |
| The followers | [MPPI that knows the lag](mppi-lag.md), [the one MPC](../ros/drivers/aav_mpc_lag/README.md) |
| The first design | [`designs/2026-10-29_trials.md`](designs/2026-10-29_trials.md) |

## Run it

```bash
pixi run sim world:=test_lot tracker:=mpc_lag_rs                # watch the one MPC
pixi run sim world:=test_lot amcl:=true                         # AMCL beside the EKF
pixi run measure controllers --trackers mppi_lag mpc_lag_rs --runs 3
pixi run measure controllers --amcl                              # score AMCL too
pixi run ndt-map drive                                          # NDT's map, once (~6 min)
pixi run measure controllers --amcl --ndt                        # score NDT beside AMCL
pixi run measure controllers --ndt-ekf --runs 3 --tours lot      # NDT into the global EKF
pixi run sim-check --lidar-obstacle --voxels                     # the cubes stop for a post?
pixi run measure controllers --voxels --tours lot                 # the lot tour on cubes
pixi install --locked -e kiss                                   # KISS-ICP, once
pixi run measure controllers --kiss-icp --tours lot --controllers mppi   # its drift vs ekf_local
pixi run measure controllers --kiss-ekf --tours lot --controllers mppi   # ekf_local with its twist
pixi run sim-check --kiss-ekf                                   # the road world, kiss_ekf:=true
```

| Localizer trial | Scored against | Switch |
|---|---|---|
| AMCL (ours in Rust, `aav_amcl_rs`) | the global EKF | `amcl:=true` |
| NDT on a saved lidar map | the global EKF, and AMCL | `ndt:=true` (after `pixi run ndt-map drive`) |
| NDT's pose into the global EKF | the global EKF on GPS alone | `ndt_ekf:=true` (`pose:=ndt_ekf`) |
| KISS-ICP lidar odometry | `ekf_local` (wheels and IMU) | `kiss_icp:=true` (after `pixi install --locked -e kiss`) |
| KISS-ICP's twist into the local EKF | `ekf_local` alone | `kiss_ekf:=true` (`pose:=kiss_ekf`) |
| The lidar as 0.25 m cubes (`aav_voxels`) | the flat scan | `voxels:=true` |

## Scoring a localizer fairly

| Number | Why |
|---|---|
| off: mean, worst; heading worst | each pose against the truth at its own stamp |
| the same on one 10 Hz grid (each pose held until the next) | one that publishes more often isn't scored on more samples |
| time over 1 m off, or no pose yet; the longest stretch | lost, and how long it took to recover |
| NDT: share of clouds that gave a pose; each match's wall-clock time | simulated time can hide a slow match |

## Scoring an odometry fairly (KISS-ICP, ekf_local)

An odometry says only **how far the car moved**, in its own frame. So:

| Number | Why |
|---|---|
| lined up with the truth at its first pose (position and heading) | its frame starts anywhere |
| drift per 100 m driven: the last pose's gap, over the distance | the usual odometry number (KITTI's is a % of distance) |
| worst gap; heading off at the end | a drift that comes back still steered the car wrong |
| per leg, and over the whole tour | short legs flatter it |
| KISS-ICP's match time (wall clock) | simulated time hides a slow match |

The simulated lidar has **no sweep** (one instant per turn), so KISS-ICP's deskew does
nothing there; the car's VLP-16 has a `time` field, and its scans are smeared by the car's
motion.

## Before a winner goes on the car

- The simulator's map is perfect and its GPS noise simple: **AMCL feeds the EKF only after
  it also wins on a bag from the real lot.** On the car, slam_toolbox's map needs aligning
  to the GPS `map` frame first.
- AMCL publishes only after the car moves (`update_min_d`): parked, few samples.
- A follower must also pass the obstacle tours: MPPI reads the costmap, the one MPC keeps
  off things by its barriers.

## On the car: the diffusion planner's trial

Car day's step A12 ([the order](car-day.md#the-order)), moved here on 3 Dec.

Ben, 7 Nov: "We want diffusion." Allowed on the car in 0.3 as a **trial**: low speed,
behind the guard and the locks. **Not run yet.** Its own day, after A11 and after
the lattice has driven the same goals on the ground ([4f](tests.md#4f-reversing-and-the-u-turn)).

**Who:** the safety driver, the e-stop person, the laptop person, the approver.
**How long:** 90 min. 🔒 A10 passed; 4.23-4.26 passed with the lattice.

#### What holds it

| Layer | What | Changed for the trial? |
|---|---|---|
| The switch | `diffusion_trial:=true`; without it `planner:=diffusion` is **refused** on the car | new |
| The speed | **0.5 m/s at most** for ego, navigation and the geofence; `max_speed:=` above 0.5 is **refused** | new |
| The guard | G1-G8 on every path the model draws; the lattice's path if none passes, or after 150 ms | no |
| Below it | `mppi_lag`, the stop zone (front and back), twist_mux's locks, ego, the geofence, the watchdog, the spine | **no** |
| A person | the joystick or keyboard outranks navigation; the Kar-Tech stop | no |

Why 0.5 m/s: walking pace, the car's reverse limit; it stops in about 0.2 m.

#### Before: the Orin's timing (no driving)

| # | Do (on the Orin) | You should see | If not |
|---|---|---|---|
| 1 | Copy `models/diffusion/planner.onnx` (and `planner_fp16.onnx`) from the laptop into `~/aav-jazzy/aav/models/diffusion/` | the files there | `pixi run diffusion train` on the laptop first |
| 2 | Make the model's Python (below): NVIDIA's ONNX Runtime, which sees JetPack's TensorRT | `~/ort-venv/bin/python -c "import onnxruntime as o; print(o.get_available_providers())"` lists `TensorrtExecutionProvider` | no internet, or it fails: no trial today (the car kit has no ONNX Runtime) |
| 3 | The CPU: `cd ~/aav-jazzy/aav && ~/ort-venv/bin/python ros/drivers/aav_diffusion_planner/training/measure.py` | a table: crop, model, guard, total against 2, 50, 10, 100 ms | write the table down |
| 4 | The GPU: the same with `--provider TensorrtExecutionProvider` | the first start builds TensorRT's engine (minutes) into `models/diffusion/engines/`, where the node finds it; then the table, `ran on TensorrtExecutionProvider` | `ran on CPUExecutionProvider`: no GPU in that ONNX Runtime; try `--provider CUDAExecutionProvider` |
| 5 | Pick: the total's 95th percentile under 100 ms, and the worst under 150 | write down the engine; the Python is `~/ort-venv/bin/python` | over 150 on every engine: **no trial**; every plan would be the lattice's anyway |

The model's Python, once (needs internet; the index is NVIDIA's Jetson AI Lab, as for
[car day 4d](car-day.md#4d-rf-detrs-tensorrt-engine)):

```bash
python3 -m venv --system-site-packages ~/ort-venv
~/ort-venv/bin/pip install numpy onnxruntime-gpu --index-url https://pypi.jetson-ai-lab.io/jp6/cu126
```

(JetPack 7.2 after the reflash: that index's `jp7` folder, if NVIDIA has one; check first.)

#### On stands

| ☐ | Before |
|---|---|
| ☐ | all four wheels off the ground; the e-stop person ready |
| ☐ | the Orin's timing above done; the engine written down |

| Where | Run |
|---|---|
| the Orin | `~/aav-jazzy/aav.sh ros2 launch aav_bringup car.launch.py machine:=orin diffusion_trial:=true stands:=true diffusion_provider:=<engine> diffusion_python:=$HOME/ort-venv/bin/python` |
| the laptop | `pixi run hud`; `ros2 topic echo /drivers/nav/diffusion/status` |

| # | Test | Expect | If not |
|---|---|---|---|
| D.1 | The same command **without** `diffusion_trial:=true` but with `planner:=diffusion` | refused at once: "a trial: on the car only with diffusion_trial:=true" | it starts: **stop**, no trial |
| D.2 | With `max_speed:=0.8` | refused: "at most 0.5 m/s" | it starts: **stop**, no trial |
| D.3 | The launch log | within a minute: `diffusion_planner: 16 samples, budget 150 ms, ... worker up` | `the lattice plans alone`: every plan the lattice's (the trial proves nothing): fix the model or Python |
| D.4 | A goal 10 m ahead (a click on the developer window's map) | the wheels turn forward, never over 0.5 m/s (the HUD) | faster: **e-stop** |
| D.5 | `status` while it plans | `source: model` or `lattice`, and why; `model_and_guard_ms` under 150 | every plan `late`: the engine is too slow |
| D.6 | The HUD's e-stop, then the joystick's trigger | brakes at once; the person drives | |

#### On the ground

| ☐ | Before |
|---|---|
| ☐ | the stands passed (D.1-D.6) |
| ☐ | an empty lot, cones for a 14 m lane; the safety driver in the seat; the e-stop person beside it, the Kar-Tech stop in hand; a person on the joystick |
| ☐ | recording: `tools/record.sh --lidar diffusion` |

`✍ Signed (approver): ________ at __:__`

| # | Test | Expect | If not |
|---|---|---|---|
| D.7 | A goal 15 m straight ahead | it drives there at walking pace; `status` says how many plans came from the model | swerves or stops short: Kar-Tech stop, write down `status` |
| D.8 | A goal round one cone | it drives round it, no cone touched | |
| D.9 | The U-turn: a goal behind the car in the cone lane (4.26) | forward, back, forward; never over 0.5 m/s; no cone touched | |
| D.10 | The same goals with the lattice (no `diffusion_trial`) | the times, to compare | |

**Stop point:** D.1-D.3 pass on stands, or no trial. Any cone touched: stop, and the
record goes to the team before another run.
