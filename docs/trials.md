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
