# Our own velocity smoother

The velocity smoother sits between the path follower and the stop zone. It caps the speed,
the acceleration and the steering's rate, so the car is only asked for what it can do.
Ours **knows it drives a car**: `aav_smoother`, in Rust, the only smoother in Ravensim and
on the car.

> **The short version**
> - **Package:** `aav_smoother` (Rust). `smoother:=own`, the only choice.
> - **What it is:** Nav2's `velocity_smoother` for the speed (limits, acceleration, the
>   timeout, the deadband, open or closed loop), and the car's steering for the turn.
> - **Drop-in:** Nav2's node name, parameters and topics. Nothing downstream can tell.
> - **Score (8 Nov, test lot):** ego clipped **0-0.1 %** of the steering against 9-15 %
>   behind Nav2's smoother ([the log](history/own-stack-log.md#the-smoothers-scores-8-nov-our-simulator)).

History: built 8 Nov beside Nav2's, the only one since Nav2 went on 17 Nov
([Nav2, as it was](history/nav2-as-it-was.md)).

## Why

Nav2's smoother (the one we started from) treats `v` and `w` as two separate dials, like a robot that turns on the
spot. A car can't:

| A car's limit | Nav2's smoother | Ours |
|---|---|---|
| The tightest turn at this speed: `w ≤ v tan(full lock) / L` | doesn't know it | never asks for more |
| How fast the steering actuator turns the wheels | doesn't know it: `w` jumps | the steering angle moves at most that fast |
| Slowing down keeps the same path | scales `v` and `w` together | keeps the bend `w / v` |
| A turn too tight for `max_velocity[2]` | cuts `w`: the car bends less | slows the car |
| Speeding up and braking | nav2.yaml's numbers | nav2.yaml's, never above the car model's |

Every car number comes from `vehicle.yaml` through the car model; the steering rate is
the tighter of the steering actuator's (`actuators.steer_rate`) and ego's ramp.

## How it fits

```
follower (MPPI, mppi_lag, ...) ─▶ cmd_vel_nav ─▶ velocity_smoother ─▶ stop zone ─▶ /drivers/nav/cmd_vel
                                                  (ours, under Nav2's
                                                   node name)
```

| Name | Type | For |
|---|---|---|
| `cmd_vel_nav` | TwistStamped | in: the follower's command |
| `/control/cmd_vel_smoothed` or `/drivers/nav/cmd_vel` | TwistStamped | out: to the stop zone, or to twist_mux |

**How it starts.** `navigation.launch.py` starts `car_smoother` with Nav2's node name,
`velocity_smoother`, so it reads that block of the tuned `nav2.yaml`. It is not a
lifecycle node.

## One tick (20 Hz)

| Step | What |
|---|---|
| 1 | No command for `velocity_timeout`: slow to a stop, then say nothing (Nav2's) |
| 2 | The wheels' target: `atan(L w / v)`, within full lock (held when `v` is about 0) |
| 3 | The speed: within `min/max_velocity`, slowed so the turn stays under `max_velocity[2]` |
| 4 | The speed moves at most `max_accel` faster, `max_decel` slower (Nav2's rule) |
| 5 | The wheels move at most `steering_rate` toward their target, once the car moves |
| 6 | Out: `(v, v tan(steer) / L)`; the deadband sends small values as 0 |

## Try it

| What | Command |
|---|---|
| See it | `pixi run sim` |
| Score it | `pixi run measure controllers --stacks own --tours lot --runs 3` |
| Its tests | `cd ros/drivers/aav_smoother && cargo test -p car-smoother` |

The score's new row, **"Steering commands ego had to clip"**: the share of ego's steering
commands more than 0.03 rad from the angle it was asked for (`atan(L w / v)` of
`/control/cmd_vel`). Fewer is better: the car was asked for what it can do.

## Where it came from

Nav2's `nav2_velocity_smoother` (Apache-2.0): what was kept and what is ours is in
`ros/drivers/aav_smoother/PROVENANCE.md`.
