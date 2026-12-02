# aav_joy_teleop_rs

## Overview

**The joystick as an Ackermann driver**, in Rust (rclrs): a challenger to stock
`teleop_twist_joy` (Ben, 1 Dec: "ackermann all the way down"). Off by default.

```
joy_node ─> joy_alive ─/drivers/joy/joy_checked─> teleop_twist_joy_node (ours) ─┬─/drivers/joy/cmd_vel─> twist_mux (100) ─> ego
                                                                                └─/drivers/joy/car_cmd──────────────────────> ego
                                                                                   (same stamp)
```

| | Stock `teleop_twist_joy` | Ours |
|---|---|---|
| The steering stick | a turn rate (`scale_angular.yaw` rad/s) | the front wheels' **angle**: stick x `max_steering_angle` |
| Standing still | the wheels can't turn (v = 0: no curvature) | they turn (with ego's `car_command:=true`) |
| The twist | `w` = stick x 0.35 rad/s | `w = v tan(angle) / wheelbase` |
| The car command | none | `/drivers/joy/car_cmd`, the same stamp and speed |

Pick it with `teleop.launch.py joy_teleop:=ackermann` (`sim.launch.py` and `car.launch.py`
pass it on). Ego steers by the car command only with `car_command:=true`.

## Interface

| Crate | Is | ROS? |
|---|---|---|
| `crates/joy-teleop-core` | the rules: `Settings` (checked), `JoyTeleop::on_joy`, `Command` | no: `cargo test` |
| `crates/joy-teleop-node` | the node, binary `teleop_ackermann` | yes (rclrs 0.8) |

The node: `teleop_twist_joy_node` in `/drivers/joy`, as stock, so the graph checks,
`joy_alive` and the contract see the same name.

| Direction | Topic | Type |
|---|---|---|
| sub | `joy` (remapped to `/drivers/joy/joy_checked`) | `sensor_msgs/Joy` |
| pub | `cmd_vel` (`/drivers/joy/cmd_vel`) | `geometry_msgs/TwistStamped` |
| pub | `car_cmd` (`/drivers/joy/car_cmd`) | `ackermann_msgs/AckermannDriveStamped` |

Parameters: `aav_teleop/config/teleop_twist_joy.yaml`'s, plus two of `vehicle.yaml`'s.
rclrs never matches the yaml's `/**/` section, so `teleop.launch.py` reads the file and
passes the values (`vehicle.joy_teleop_params`).

| Parameter | Used as |
|---|---|
| `enable_button` | the deadman. Required: a negative one is refused |
| `require_enable_button` | must be true (false is refused) |
| `publish_stamped_twist` | must be true: the car command pairs with its twist by the stamp |
| `axis_linear.x`, `scale_linear.x` | the speed: stick x scale (m/s) |
| `enable_turbo_button`, `scale_linear_turbo.x` | turbo (-1: none, today) |
| `axis_angular.yaw` | the steering stick |
| `inverted_reverse` | as stock: true, stick left steers left backing up too |
| `scale_angular.yaw` | read, not used: the stick is an angle |
| `frame` | the header's frame |
| `max_steering_angle`, `wheelbase` | from `vehicle.yaml`, through the launch file. No default |

## Invariants

- **The deadman, as stock**: a command for each Joy message while it is held; on release
  one zero, then nothing (also one at start-up). twist_mux's timeout and priorities see
  what they saw with stock. `joy_alive` still sits in front.
- The release's zero keeps the last angle: speed 0, the wheels left where they are.
- Each car command has its twist's stamp and speed; ego takes its angle only while
  twist_mux passes that twist. twist_mux still decides who drives.
- Safer than stock where they differ: turbo needs the deadman too; an axis past ±1 is cut
  to ±1; NaN is 0.
- `joy-teleop-core` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.

## Side Effects

- Publishes `/drivers/joy/cmd_vel` and `/drivers/joy/car_cmd`, only on a Joy message.

## Verification

```sh
cd ros/drivers/aav_joy_teleop_rs && cargo test -p joy-teleop-core   # tools/test.sh runs it
```

| Test | Covers |
|---|---|
| `joy-teleop-core` unit tests | the angle at a standstill, one zero on release keeping the angle, turbo, reverse, NaN, the turn rate gives back the angle, bad settings |
| `aav_teleop`'s `test_joy_chain.py` | the whole chain with each driver: a live hand drives, frozen and silent stop; with ours, ego (`car_command:=true`) turns the wheels standing still |
| `aav_teleop`'s `test_teleop_launch.py` | `joy_teleop:=` picks the node; ours gets the yaml's and the car's numbers |

Not yet run in Ravensim or on the car.
