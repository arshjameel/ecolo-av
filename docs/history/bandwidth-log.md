# Bandwidth: the log

Dated records moved out of [bandwidth.md](../bandwidth.md) on 3 Dec, word for word: measured
in Gazebo, our simulator until 16 Nov ([as it was](gazebo-as-it-was.md)), with Nav2 driving.

## Moved from bandwidth.md on 3 Dec

### Measured in Gazebo (23 Oct)

`pixi run measure bandwidth --local --seconds 30` beside `pixi run sim world:=road
rviz:=false` (Cyclone, its own ROS domain and Gazebo partition), parked; then again while
Nav2 drove 40 m. Gazebo ran at 0.92-0.98 x real time, so its 10 Hz sensors read 9.2-9.8 Hz.

**These are Gazebo's numbers, not the car's.** Gazebo's cameras are 640x360 (a third of
the car's), and its lidar is a 16-beam stand-in.

| Topic | Hz | Size | MB/s | Mbit/s |
|---|---:|---:|---:|---:|
| `/sensors/lidar/points` | 9.2 | 922 kB | 8.5 | 68 |
| `/sensors/camera/front_left/image_raw` | 9.2 | 691 kB | 6.4 | 51 |
| `/sensors/camera/front_right/image_raw` | 9.2 | 691 kB | 6.4 | 51 |
| `/sensors/camera/rear/image_raw` | 9.2 | 691 kB | 6.4 | 51 |
| `/local_costmap/static_layer` (and `_raw`) | 1.5 | 640 kB | 1.0 each | 7.9 each |
| `/global_costmap/costmap` (and 7 more layers) | 0.5 | 640 kB | 0.32 each | 2.6 each |
| `/joint_states` | 877 | 364 B | 0.32 | 2.6 |
| `/local_costmap/costmap` (and 5 more layers) | 1.5 | 40 kB | 0.06 each | 0.5 each |
| `/vehicle/sim/radar/points` (Gazebo's own) | 9.2 | 6.0 kB | 0.06 | 0.5 |
| `/vehicle/wheels` | 869 | 48 B | 0.04 | 0.3 |
| `/vehicle/odom` | 46 | 724 B | 0.03 | 0.3 |
| `/sensors/lidar/scan` | 9.2 | 2.9 kB | 0.03 | 0.2 |
| `/tf` | 74 | 243 B | 0.02 | 0.1 |
| `/sensors/imu/data_raw` | 46 | 324 B | 0.01 | 0.1 |
| `/ego/actuator_cmd` | 46 | 48 B | 0.002 | 0.02 |
| `/sensors/gps/fix` | 4.6 | 128 B | <0.001 | 0.005 |
| **All 56 topics that sent** | **3,660** | | **33** | **266** |

While driving: the same, plus `/control/cmd_vel` and Nav2's three command topics at 20 Hz
(76 B), and `/plan` at 1 Hz (4-5 kB): **35 MB/s** in all.

What Gazebo taught us:

| Seen | Means |
|---|---|
| 3 cameras and a lidar are 93% of the bytes | the same shape as the car, at a smaller size |
| `/joint_states` and `/vehicle/wheels` at ~880 Hz | Gazebo publishes the wheels every physics step. Gazebo only: the car's wheels are 100 Hz |
| Nav2's costmap layers add up to 5 MB/s | only because the meter subscribed to all 14. Nothing is sent to nobody |
| Nothing late: worst gaps 0.1-0.25 s at 10 Hz | with Cyclone, on a Mac also running other simulators |
