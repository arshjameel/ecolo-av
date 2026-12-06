# Try the car

How to test the car one step at a time, and how to debug it. Each step runs the same
software; only what plays the car changes. Written 2 Dec 2026 for Arsh; on 3 Dec it
became the testing guide (Ben: "a list of commands to run and what they do").

> **Where we are (3 Dec).** The car drove on the joystick and the RC: the hardware works.
> Not yet: the Orin on JetPack 7.2 with our stack, the speed control, the GPS. Nothing
> below has run whole on the car: "passes" means it passes in Ravensim.

Every command is `pixi run <command>` from the repository's folder, unless it says
`~/aav-jazzy/aav.sh` (on a car computer, from the car kit). The full list: README's
[Every command](../README.md#every-command). Set up a Mac first: [Your Mac](mac.md).

## The order: a ladder, with a gate between steps

**Never skip a gate.** A step that fails is written down (`pixi run ladder record ...`),
not retried until it passes. The rungs are [Wrap-up's](wrap-up.md#1-the-rungs); the car-day
steps (A6-A11) are [Car day's](car-day.md#the-order).

| Step | Where | Run | Record | Gate before the next step |
|---|---|---|---|---|
| **Virtual car** | a Mac or PC | `virtualcar`, then `check virtual`, then `ladder all --sim` | the ladder's report | `0 failed`; rungs 1-5 and 7 PASS |
| **Bench** | a Mac or PC | `bench-check`; the firmware: `esp qemu-check` | - | bench-check PASS; the ESP32 brakes within 0.2 s of a lost heartbeat |
| **After the install**, car still | each car computer, then a laptop | [After the install](after-install.md) parts 2 and 3 | - | every row ✅: every topic at its rate, the e-stop seen |
| **Rung S**, every sensor, car parked | laptop on the car's WiFi | `check car`; `record-drive --check`; `car-test --stands --only sensors gps imu camera lidar` | 5 min parked: `record.sh --lidar parked` on the Orin | each sensor at its rate; **still when the car is still**; the GPS in [section 11](#11-when-the-gps-or-the-lidar-isnt-working) |
| **Indoors, pushed by hand** | a hallway, motor off | on the Orin: `record.sh --mapping --name hallway`; at home: `map-drive` | the mapping bag | walls straight in the map; a walker shows on the world view's WHAT IT SEES |
| **Rung 1**, on stands | the car on stands | `car-test --stands` ([car day A6-A9](car-day.md#a9b-the-joystick-on-stands)) | its report folder | steering follows, positive = left; every fault on purpose stops it; the joystick-off test |
| **A10**, walking pace | an empty lot | the joystick, with `max_speed:=0.3` | `record.sh --lidar ground` | let go: it stops; the Kar-Tech stop's distance written down |
| **Rungs 2, 3**, speed and straight | the lot | `actuator-test speed-up`, `brake`, `hold`, `straight` (the Orin at `max_speed:=1.0`) | `ladder record 2 pass --car` | each rung's pass mark ([Proving it](proving-it.md)) |
| **Mapping drive** (phase C) | the lot, by hand | on the Orin: `record.sh --mapping --name lot` | the bag | its summary: NDT map and SLAM **good** |
| **Rung 4 and up**: our stack drives | the lot, **another day** | a goal from the map window | `record.sh --lidar rung4`, then `score_drive.py` | reaches the goal; under 0.3 m off the plan |

### Before the computer drives (rung 4)

| Rule | How |
|---|---|
| A person always outranks the computer | joystick (100), RC (95), keyboard (90) beat every program (60 or less) in the mux; the safety driver holds one |
| Two stops | the **Kar-Tech stop** in a hand (hardware); `pixi run estop` (software); `pixi run clear estop` after |
| A speed cap | `~/aav-jazzy/aav.sh car orin -- max_speed:=0.3`; walking pace first |
| A fence | a 30 m circle round the start (`geofence_radius:=`); outside, every program is held ([Geofence](geofence.md)). It holds programs until `vehicle.yaml` has the measured stop (rung 2's `brake`) |
| The stop zone | stops for anything the lidar sees in the lane ([Stopping](stopping.md)) |
| No reversing yet | `reversing:=false` until test 3.2b passes; 6 m clear behind the car when it may back up |
| READY | the HUD's boot self-test says READY; NOT READY says why |
| Known bug first | the coasting bug (TODO 1.1): asked ~0 m/s, the car rolled on. Fixed and tested before rung 4 |

## 1. The virtual car on a Mac

| Do | Command | You should see |
|---|---|---|
| Start it (terminal 1) | `pixi run virtualcar` | no windows: Ravensim, the ESP32 stand-in, the Motor Pi's bridge, the Orin's stack, on campus |
| Check it (terminal 2) | `pixi run check virtual` | `0 failed` |
| Watch it | `pixi run ravensim` | the world view; a click sends a goal |
| The screens | `pixi run screens --sim` | the HUD and the map window |
| Drive it | `pixi run keyboard --sim` | hold `i` to go, `u` or `o` to turn |
| Break a sensor | `pixi run sim-fault gps stop`, then `sim-fault gps ok` | the watchdog says STALE, the car stops |

It never reaches a real car on the same WiFi. The Rust ESP32 instead of the C++ one:
`pixi run virtualcar esp32_impl:=rust`.

## 2. The web pages

A browser is enough: no ROS.

| Page | Virtual car | Real car |
|---|---|---|
| The Orin's page | <http://localhost:8780> | <http://192.168.1.140:8780> |
| The ESP32's page | <http://127.0.0.1:8766/bench> | below |
| The front cameras (WebRTC) | - | <http://192.168.1.108:8889/front_left> |

The Orin's page has five tabs ([Your Mac](mac.md#watch-without-ros-a-browser)): **CAR**
(each sensor OK, STALE or NEVER), **HOPS** (what ROS asked, what the Motor Pi wrote, what
the ESP32 got), **Nodes** (every node expected, and why one is missing), **ROS** (every
topic against the contract), **Drive** (off on the car unless `drive:=true`).

The real ESP32 joins the car's WiFi by DHCP (it was .132 on 6 Nov) and prints its IP on
its USB serial at boot (`pixi run esp first-check` reads it). A fixed address on the router
is the hardware lead's (TODO 5.3).

| Firmware | Pages |
|---|---|
| Today's C++ (the 2025-26 team's) | `http://<the ESP32's IP>/`, `/status`, `/scan`, `/update`; the live log `ws://<IP>:81/` |
| Ours, in Rust (`wifi-status`) | port 80: `/`, `/status`, `/status.json`, `/health`, `/config`, `/scan`, WebSockets `/ws` and `/log`; `/update` on port 8080 with `wifi-update` ([the board](../firmware/spine/boards/esp32-umod/README.md)) |

## 3. The debugging screens

| Screen | Command | For | More |
|---|---|---|---|
| The world view (Bevy) | `pixi run ravensim`; the real car: `pixi run screens --car` | 3D, the lidar, the map; pages SENSORS, WHERE AM I, WHAT IT SEES, PLAN | [aav_dev_window](../ros/hud/aav_dev_window/README.md) |
| The HUD (raylib) | `pixi run hud` | speed, who drives, READY / NOT READY | [HUD](hud.md#the-hud-in-rust-raylib) |
| The map window | `pixi run map` | the street map; F2 the hardware page; D who is driving | [map window](hud.md#the-map-window-big-screen) |
| The hardware panel | `pixi run hw-panel` | every sensor's number; GRAPHS: the hops (this computer only) | [hardware panel](hud.md#the-graphs-page) |
| The tests window | `pixi run ladder` | the rungs, Run and Stop, each answer | [Proving it](proving-it.md) |

Add `--demo` to `hud`, `map` or `hw-panel` for pretend data. On the dash: [Car screens](car-screens.md).

## 4. Bench mode

The real car's software, with stand-ins for the hardware, on this computer ([Bench mode](bench.md)).

| Do | Command |
|---|---|
| Start it | `pixi run bench` |
| Drive it | `pixi run keyboard --local` |
| Test the whole graph (2 min) | `pixi run bench-check` |

## 5. The real car, rung by rung

The order is the ladder above. At the car:

| Do | Command | Runs on |
|---|---|---|
| Can this laptop join the car? | `pixi run doctor` | laptop |
| Every machine on the WiFi, and the ROS domains heard | `pixi run bash tools/net_map.sh` | laptop |
| Start our stack | `~/aav-jazzy/aav.sh car orin` (or `motor_pi`, `localization`) | that computer |
| Where the ladder stands | `pixi run ladder table` | laptop |
| Write down a car result | `pixi run ladder record <rung> pass --car` | laptop |
| Stop every driver | `pixi run estop` | laptop |

## 6. Car day

| Read | For |
|---|---|
| [Before the car](before-the-car.md) | the one page before the next car day |
| [Car day](car-day.md) | the runbook, session by session; the machines and their addresses |
| `pixi run car-day-check` | is this laptop ready? |
| [Hardware debug](hardware-debug.md) | one part at a time |

## 7. When a screen says NEVER

NEVER: the topic has not arrived once since the screen opened.

| The screen says | Check |
|---|---|
| Street map **NO MAP YET**; `/map` and the EKFs NEVER | the Orin needs JetPack 7.2 and our stack first (TODO 5.1) |
| GPS STALE or NEVER | [section 11](#11-when-the-gps-or-the-lidar-isnt-working) |
| the ESP32's page won't open | its IP on the USB serial at boot |
| one sensor NEVER, the rest OK | the CAR tab on the Orin's page; then [Hardware debug](hardware-debug.md) |
| a node missing, or you don't know which | the **Nodes** tab on the Orin's page (`/#nodes`): every node the contract expects; open a red line for the likely cause and the command to run |
| everything NEVER | this laptop isn't on the car's ROS network: `pixi run doctor` |

## 8. Upgrade the car's computers for a full test

Order and sign-offs: [Car day, Day B](car-day.md#day-b-upgrades-and-the-reflash), after a
backup and a proven restore. Each computer: [Car setup](car-setup.md). Logins: the team's
vault ([Logins](car-day.md#logins)), typed, never written down.

| Computer | Address | Job in our stack | For the full test |
|---|---|---|---|
| The Orin (AGX Orin) | .140 | localization, planning, the lidar, the web page, recording | **reflash to JetPack 7.2** ([step 6](car-setup.md#step-6-the-orin-to-jetpack-72)), then our kit; the TensorRT engine again |
| The Motor Pi (CORTEX) | .145 | the ESP32's bridge, the joystick, the RC | already ours at boot (`motor_pi_alone`); 24.04 after the Rust ESP32 |
| The localization Pi | .113 | the IMU and GPS drivers | 24.04, ours; check its service runs |
| The dash Pi | .196 | the HUD and the map | 24.04 Desktop |
| The camera Pis | .108, .118 | MediaMTX | `apt full-upgrade`, our `mediamtx.yml` |

Addresses as [Car day](car-day.md#the-machines) found them; DHCP can move them: `net_map.sh`.

| Command | Where | Does | Good |
|---|---|---|---|
| `pixi run car-kit`, then `scp -r car-kit <user>@<address>:~/` | Mac | the offline installer | `car-kit/`, about 2.3 GB |
| `bash ~/car-kit/car_setup.sh <role>` | that computer | a dry run: prints every step | no STOP line |
| `bash ~/car-kit/car_setup.sh <role> install --apply`, then `services --apply` | that computer | our code, then our stack at boot | `done` |
| `bash ~/car-kit/car_setup.sh <role> check` | that computer | read-only check | Ubuntu 24.04 (JetPack 7.2), no STOP |
| `systemctl --user status aav-car`; `journalctl --user -u aav-car -f` | that computer | is our stack running; its log | `active (running)`, no restart loop |
| `~/aav-jazzy/aav.sh tools/car_listen.sh` | that computer | the devices, and who holds each | each found; held by ours, not the 2025-26 code |

Then [After the install](after-install.md), all of it.

## 9. Recording, and the work at home

Record on **the Orin**, beside the lidar: a laptop on WiFi drops the lidar and cameras
(up to 87 GB an hour). Bags go in `bags/<date>_<name>/`; they stay out of git.

| Command | Where | Records | Good |
|---|---|---|---|
| `~/aav-jazzy/aav.sh tools/record.sh --lidar <session>` | Orin | every session: inputs, commands, what the stack decided, the lidar | a folder in `bags/` |
| `... tools/record.sh --video <session>` | Orin | the cameras' H.264 too | `video/*.ts` play |
| `~/aav-jazzy/aav.sh tools/record.sh --mapping --name lot` | Orin | a mapping drive: every raw sensor, checked first | `summary.md`: **good** for NDT, SLAM |
| `pixi run record-drive --check` | laptop | only the checks: disk, rates, clocks, frames | every check OK |
| `rsync -a <user>@192.168.1.140:aav-jazzy/aav/bags/ ~/aav-bags/jetson/` | Mac | copy home | the folders |

At home, no car ([Recording](recording.md), [Maps from drives](maps-from-drives.md)):

| Command | Does |
|---|---|
| `pixi run record-drive --summary bags/<folder>` | the summary again |
| `pixi run map-drive bags/<folder>` | KISS-SLAM's path, NDT's map and a 2D map |
| `pixi run ndt-map --out maps/ndt/<place> build bags/<folder>/bag --poses /localization/odom/global` | NDT's map from the EKF's poses (blurrier) |
| `pixi run map-edit bags/<folder>/map` | look at the map, fix it |
| `pixi run tools/ros.sh python3 tools/score_drive.py bags/<folder>` | one scorecard for the drive |
| `pixi run -e rerun view-bag bags/<folder>/bag/<file>.mcap` | the recording in Rerun |
| Replay: `pixi run tools/ros.sh --local ros2 launch aav_bringup replay.launch.py`, then `ros2 bag play <bag> --clock` (topics: the launch file's top) | the car's own EKFs on yesterday's drive; `pixi run check replay` |
| `pixi run replay <bag>`: one command | **not built yet** (TODO.md, section 2) |

## 10. Every debug link

| What | Real car | Virtual car |
|---|---|---|
| The Orin's page (CAR, HOPS, ROS) | <http://192.168.1.140:8780> | <http://localhost:8780> |
| The ESP32's page | `http://<its IP>/` (Rust: `/status.json`, `/ws`, `/log`) | <http://127.0.0.1:8766/bench> |
| The ESP32's log | USB: `pixi run esp first-check [port]`; C++: `ws://<IP>:81/` | the virtual ESP32's `/ws` |
| The hops as graphs | the Orin's HOPS tab | `pixi run hw-panel` (GRAPHS), or HOPS |
| The world view | `pixi run screens --car` (listen only) | `pixi run ravensim` |
| The HUD and the map | the dash Pi's screens | `pixi run screens --sim` |
| Every topic against the contract | `pixi run check car` | `pixi run check virtual` |
| This laptop on the network | `pixi run doctor` | - |

## 11. When the GPS or the lidar isn't working

Run these from a laptop on the car's WiFi (`pixi run tools/ros.sh ros2 ...`), or on the
car (`~/aav-jazzy/aav.sh ros2 ...`). The GPS: the u-blox on the localization Pi
(`ublox_gps`, `machines/localization.yaml`) → `/sensors/gps/fix`, frame `gps_link`.

| Symptom | Command | Read it | Likely cause |
|---|---|---|---|
| No `/sensors/gps/fix` at all | `ros2 topic list \| grep gps`; `pixi run bash tools/net_map.sh` | `/aav/gps/fix` in domain 0 instead | the 2025-26 driver (Humble) runs, not ours in domain 42: on the Pi, `systemctl --user status aav-car` |
| Still none | on the Pi: `~/aav-jazzy/aav.sh tools/car_listen.sh` | `/dev/aav/gps` missing, or held | the cable, the udev rule, or another driver has the port |
| Messages, but `status: -1` | `ros2 topic echo --once /sensors/gps/fix` | `status.status` -1 = no fix | indoors, no sky, the antenna; a cold start outside can take minutes |
| A fix that jumps metres | `ros2 topic echo /sensors/gps/fix` for 2 min, parked | lat/lon wander; `position_covariance` big or 0 | buildings (multipath), a bad antenna place; covariance 0 = unknown |
| Topic there, nothing uses it | `ros2 topic info -v /sensors/gps/fix`; `ros2 topic hz /sensors/gps/fix` | QoS, publishers; about 1 Hz (`ublox_gps.yaml`) | a wrong name or QoS mismatch |
| The Orin page's Nodes tab shows the GPS amber | `ros2 topic hz /sensors/gps/fix` | ~1 Hz; the contract expects 4.5 Hz | the receiver (ZED-F9R) still at 1 Hz: the hardware lead sets it to 5 Hz (Ben, 3 Dec; TODO.md, section 8) |
| The health check warns | `ros2 topic echo /localization/health` | `gps_quality`, `timestamps`, `frames` | no fix, a bad sigma, a clock off (`chronyc sources`) |
| navsat_transform: "more than 20d from N pole" | `ros2 topic echo --once /sensors/gps/fix` | lat/lon 0 or NaN | a fix with no position, or a wrong datum in `navsat.yaml` (a placeholder on campus today) |
| The geofence holds every program | `ros2 topic echo /safety/geofence/state` | no fix, OUTSIDE or JUMP | wait for a fix; `pixi run clear geofence` once back inside |

The lidar: the Velodyne (.201) sends UDP 2368 to the Orin → `/sensors/lidar/packets` →
`/sensors/lidar/points` (10 Hz, `lidar_link`).

| Symptom | Command | Likely cause |
|---|---|---|
| No `packets` | on the Orin: `~/aav-jazzy/aav.sh tools/car_listen.sh` | the 2025-26 driver still holds port 2368; the cable; the lidar's power |
| `packets` but no `points` | `ros2 topic hz /sensors/lidar/points` | the cloud node not running: our stack's log |
| Points, but no screen shows them | `ros2 run tf2_ros tf2_echo base_link lidar_link` | `lidar_link` missing: the description isn't running |
| Under 10 Hz | `pixi run drop-in` | the network, or the Orin busy (`tegrastats`) |

Not built yet: a parked GPS report (fix rate, status, spread over 2 min, one verdict) (TODO.md, section 8).

## 12. Hardware in the loop

Real parts, a pretend rest. What exists:

| Part | Real | Pretend |
|---|---|---|
| The car's body | on stands | `spine_sim`'s model car (`bench`), Ravensim (`virtualcar`), `jacks up --sim` |
| The ESP32 | the board, on its USB | `sim_esp32` (C++ rules) or `esp32_impl:=rust`; QEMU (`esp qemu-check`) |
| The RC | the FS-i6X | a PS4 pad (`rc-pad`) |
| Sensors | the drivers | Ravensim; `sim-fault` breaks one |
| A drive | a bag (replay) | Ravensim |

Ideas, each with what it proves:

| Test | How | Passes when |
|---|---|---|
| The wire, Pi to ESP32 | the car on stands, the joystick; the Orin's HOPS tab; `pixi run link-check <bag> --esp32 <file>` | every hop OK; frames lost 0 |
| The heartbeat | on stands, unplug the Motor Pi's UART | the ESP32 brakes within 0.1 s ([ESP32 bench](esp32-bench.md)) |
| Faults on purpose | `car-test --stands`'s fault steps (GPS, lidar unplugged); the same in Ravensim first with `sim-fault` | the watchdog stops the car within 1 s, both worlds |
| The same test, both worlds | `car-test --sim --attach`, then `car-test --stands` | the two reports agree ([Proving it](proving-it.md#the-same-test-on-the-car-and-in-the-simulator)) |
| Real sensors, real stack, no motion | the car parked, our stack on the Orin, the motor power off | `check car` all live; the world view shows the room |
| Yesterday's drive, today's code | replay a bag (section 9) | the EKFs' path matches the drive's |

## 13. Debugging with or without hardware

| Problem | No hardware | On the bench | On the car |
|---|---|---|---|
| A topic missing | `virtualcar`, `check virtual` | `bench`, `bench-check` | `check car`; the CAR tab |
| The car won't move | `screens --sim`, map window D: who drives, which lock | `bench`, `keyboard --local` | the HUD's NOT READY line; HOPS |
| Steering or throttle wrong | `ladder run 1` | `rc-pad`; `esp qemu-check` | `car-test --stands`; HOPS |
| A sensor drops out | `sim-fault <sensor> stop` | the stand-ins in `bench` | `car_listen.sh`; section 11 |
| Position wrong | `sim-fault gps drift`; replay a bag | - | `/localization/health`; record and replay |
| Speed overshoots | `actuator-test hold --sim` | `bench speed_loop:=...` | rung 3's `hold` |
| A stop too late | `sim-check --ghost` | `bench-check --geofence` | rung 2's `brake`; the Kar-Tech stop |
