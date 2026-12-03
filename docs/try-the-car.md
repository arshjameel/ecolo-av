# Try the car

From a laptop to the real car, one step at a time. Each step is the same software; only
what plays the car changes. Written 2 Dec 2026 for Arsh and anyone new.

```text
 1. the virtual car      2. its web pages       3. the screens        4. bench mode
 (Ravensim, a Mac)  ──▶  (Orin, ESP32)    ──▶  (HUD, map, world) ──▶ (stand-ins)
                                                                         │
 7. when a screen says NEVER  ◀──  6. car day  ◀──  5. the real car, rung by rung
```

Every command is `pixi run <command>` from the repository's folder. The full list is
README's [Every command](../README.md#every-command). Set up a Mac first:
[Your Mac](mac.md), then [Your first day](first-day.md).

## 1. The virtual car on a Mac

| Do | Command | You should see |
|---|---|---|
| Start it (terminal 1) | `pixi run virtualcar` | no windows: Ravensim, the ESP32 stand-in, the Motor Pi's bridge, the Orin's stack, on Carleton's campus |
| Check it (terminal 2) | `pixi run check virtual` | `0 failed` |
| Watch it | `pixi run ravensim` | the world view: the scene, the lidar, the map; a click sends a goal |
| Open the screens | `pixi run screens --sim` | the HUD and the map window |
| Drive it by keyboard | `pixi run keyboard --sim` | hold `i` to go, `u` or `o` to turn |

The virtual car stays on this computer: it never reaches a real car on the same WiFi.
The Rust ESP32 instead of today's C++ one: `pixi run virtualcar esp32_impl:=rust`.

## 2. The web pages

No ROS needed: a browser is enough.

| Page | Virtual car | Real car |
|---|---|---|
| The Orin's page | <http://localhost:8780> | `http://<the Orin's IP>:8780` |
| The ESP32's page | <http://127.0.0.1:8766/bench> | see the table below |

The Orin's page has four tabs ([Your Mac](mac.md#watch-without-ros-a-browser)):

| Tab | Shows |
|---|---|
| CAR | each sensor and actuator: OK, STALE or NEVER, its rate, its numbers |
| HOPS | what ROS asked, what the Motor Pi wrote, what the ESP32 got: graphs and a verdict a hop |
| ROS | every topic against the contract: LIVE, MISSING, WRONG TYPE, QUIET |
| Drive | the hardware panel's buttons; **off on the car** unless started with `drive:=true` |

The real ESP32's pages. It joins the car's WiFi by DHCP and prints its IP on its USB
serial at boot (`pixi run esp first-check` reads that log).

| Firmware | Pages |
|---|---|
| Today's C++ (the 2025-26 team's) | `http://<the ESP32's IP>/` or `/status`, `/scan`, `/update`; the live log on the WebSocket `ws://<IP>:81/` |
| Ours, in Rust (built with `wifi-status`) | port 80: `/`, `/status`, `/status.json`, `/health`, `/config`, `/scan`, WebSockets `/ws` and `/log`; `/update` on port 8080 with `wifi-update` ([the board](../firmware/spine/boards/esp32-umod/README.md)) |

Find the Orin's IP: `pixi run bash tools/net_map.sh`, on the car's WiFi.

## 3. The debugging screens

| Screen | Command | What it is for | More |
|---|---|---|---|
| The world view (Bevy) | `pixi run ravensim`, or `pixi run dev-window` | the scene in 3D, the lidar, the map; pages SENSORS, WHERE AM I, WHAT IT SEES, PLAN | [aav_dev_window](../ros/hud/aav_dev_window/README.md) |
| The HUD (raylib) | `pixi run hud` | the in-car screen: speed, who drives, READY / NOT READY | [HUD](hud.md#the-hud-in-rust-raylib) |
| The map window | `pixi run map` | the big screen's street map; F2 its hardware page; LADDER its test bench | [the map window](hud.md#the-map-window-big-screen) |
| The hardware panel | `pixi run hw-panel` | every sensor's number, simple buttons (hold Space to drive) on SIM and BENCH | [the hardware panel](hud.md#the-hardware-panel) |
| The tests window | `pixi run ladder` | the ten rungs, Run and Stop, each rung's answer | [Proving it](proving-it.md) |

Add `--demo` to `hud`, `map` or `hw-panel` for pretend data: no ROS, no car. On the car's
own screens: [Car screens](car-screens.md).

## 4. Bench mode

The real car's software with stand-ins for the hardware, on this computer
([Bench mode](bench.md)).

| Do | Command |
|---|---|
| Start it | `pixi run bench` |
| Drive it | `pixi run keyboard --local` |
| Test the whole graph (2 min) | `pixi run bench-check` |
| The full suite on the virtual car | `pixi run ladder all --sim` |

## 5. The real car, rung by rung

A rung opens only when the ones under it pass. A person runs each rung on the car, one at
a time, and records it. The rungs: [Wrap-up](wrap-up.md#1-the-rungs); how each is judged:
[Proving it](proving-it.md).

| Rung | Where | On the car |
|---|---|---|
| 1 · accelerate, brake, turn | on stands | `pixi run car-test --stands` |
| 2 · speed up, slow down | the ground | `pixi run actuator-test speed-up`, then `brake` |
| 3 · a straight line | the ground | `pixi run actuator-test hold`, then `straight` |
| 4 · navigate, empty costmap | the lot, another day | a goal from the map window, recorded on the Orin |

| Do | Command |
|---|---|
| Where the ladder stands | `pixi run ladder table` |
| Write down a car result | `pixi run ladder record ...` |
| Can this laptop join the car's network? | `pixi run doctor` |
| Start our stack on a car computer | `pixi run car orin` (or `motor_pi`, `laptop`) |
| Stop every driver | `pixi run estop` |

## 6. Car day

| Read | For |
|---|---|
| [Before the car](before-the-car.md) | the one page before the next car day: the order, what changed, what to measure |
| [Car day](car-day.md) | the full runbook, session by session |
| `pixi run car-day-check` | is this laptop ready? OK, MISSING, REMIND |
| [Hardware debug](hardware-debug.md) | one part at a time, when something doesn't answer |

## 7. When a screen says NEVER

NEVER means the topic has not arrived once since the screen opened.

| The screen says | Where it comes from | Check |
|---|---|---|
| Street map: **NO MAP YET**; `/map` and the EKFs NEVER | the Orin: our map server and both EKFs | the Orin needs JetPack 7.2 and our stack first (TODO 5.1); later the Pi reads the map tiles from its own disk (TODO 4.4) |
| GPS STALE or NEVER | the GPS driver on the car's ROS | is it running? a fix needs the sky (TODO 5.2) |
| the ESP32's page won't open | the ESP32 on the car's WiFi | its IP on the USB serial at boot; a fixed address on the router (TODO 5.3) |
| one sensor NEVER, the rest OK | that sensor's driver | the CAR tab on the Orin's page; then [Hardware debug](hardware-debug.md) |
| everything NEVER | this laptop is not on the car's ROS network | `pixi run doctor` |

On the virtual car, `pixi run check virtual` names any topic that is missing.
