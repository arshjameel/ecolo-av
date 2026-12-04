# Your first day

New to the team? Start here. In about an hour you'll have ROS on your laptop, drive a
turtle that steers like the car, see every node and topic in rqt_graph, drive the
simulated car in Ravensim, and watch our stack plan a path through a costmap. Each step says what
you should see.

## What you need

| | |
|---|---|
| A laptop | a Mac (macOS 14 or newer) or a 64-bit Linux laptop |
| Disk space | about 30 GB free: the environment (`.pixi`) 5.5 GB, the build (`build/`, a compile folder for each Rust package) 9.4 GB, and `pixi run test`, which also builds the firmware for each board (a Mac, 20 Nov: 20 GB ran out) |
| Time | about an hour, most of it the first download |
| Admin rights | not needed |
| The code | a GitHub account with an SSH key, and your own fork of `AAV-2025-2026/ecolo-av` (public) |

## 1. Install everything (once, about 20 minutes)

```bash
xcode-select --install                        # Mac only: Apple's git and compiler
curl -fsSL https://pixi.sh/install.sh | sh    # Pixi; then open a new terminal
git clone git@github.com:<you>/ecolo-av.git ~/ecolo-av   # your fork
cd ~/ecolo-av
git remote add upstream https://github.com/AAV-2025-2026/ecolo-av.git   # the team's repo
pixi install                                  # ROS 2 Jazzy, about 7 GB
pixi run build                                # our packages, about 20 s
pixi run test                                 # every test
```

Fork first: on GitHub, open `AAV-2025-2026/ecolo-av` and click **Fork**. How changes get
in: [CONTRIBUTING.md](../CONTRIBUTING.md).

**You should see** at the end of the tests: `0 errors, 0 failures`. Then your
laptop is set up. If not, see [When something doesn't work](#when-something-doesnt-work).

!!! note "What did that install?"
  Pixi put ROS 2 Jazzy, Python, Rust and the compilers inside the `.pixi`
  folder of the repo. Nothing else on your laptop changed, except one line in your shell
  settings so that the `pixi` command is found.

## 2. Drive the turtle (10 minutes)

| Terminal 1 | Terminal 2 |
|---|---|
| `pixi run turtle` | `pixi run keyboard --local` |

**You should see:** a blue window with a turtle. Click into terminal 2 and hold `i`: the
turtle drives forward. `u` and `o` curve left and right. Let go, and it stops within about
half a second.

The turtle steers like the car: it can't turn on the spot. Your key press took the same
path a real drive takes:

| # | Step | Topic |
|---|---|---|
| 1 | The keyboard proposes a speed and a turn rate | `/drivers/keyboard/cmd_vel` |
| 2 | `twist_mux` picks the highest-priority driver | `/control/cmd_vel` |
| 3 | `ego` turns it into a speed and a steering angle the car can do | `/ego/actuator_cmd` |
| 4 | `turtlesim_adapter` moves the turtle | `/turtle1/cmd_vel` |

## 3. See the graph (5 minutes)

Leave the turtle running. In terminal 3:

```bash
pixi run graph      # rqt_graph
```

**You should see** boxes (nodes) joined by arrows (topics). To make it readable:
- pick **Nodes/Topics (active)** in the drop-down at the top left;
- tick **Hide: Debug** and **Hide: tf**;
- click the refresh button after you start or stop something.

Follow the chain from section 2: `teleop_twist_keyboard` → `/drivers/keyboard/cmd_vel` →
`twist_mux` → `/control/cmd_vel` → `ego` → `/ego/actuator_cmd` → `output_mux` →
`/control/turtle/actuator_cmd` → `turtlesim_adapter`.

Then check the graph against the team's contract:

```bash
pixi run check turtle
```

**You should see** `0 failed` at the end. The contract is `docs/interfaces.yaml`: every
topic, its type, and who publishes and reads it.

## 4. Ravensim: the simulated car (15 minutes)

Stop the turtle first (Ctrl-C in each terminal).

```bash
pixi run virtualcar                 # the virtual car: the same on Linux and on a Mac
tools/software_gl.sh pixi run virtualcar # a computer with no GPU (slower than real time)
pixi run screens                    # terminal 2: the world view, the HUD and the map
```

**You should see:**
- **The world view:** the car on the road, what its lidar sees, the map from above.
- **The HUD and the map window:** the car's two screens, as the car shows them.

Ravensim is our own simulator, in Rust ([its page](own-simulator.md)). `pixi run virtualcar` (its old name: `pixi run sim`) starts
it as today's car (`setup:=car`): every topic the real car has.

Drive it with `pixi run keyboard --sim` in another terminal. Then run
`pixi run check virtual`: it should say `0 failed`.

## 5. A goal through a costmap (10 minutes)

In the developer window (`pixi run ravensim`, in another terminal):
1. Find the car on its map (Follow car, F).
2. Click on the map about 8 m ahead of the car.

**You should see** a planned path appear, and the car drive along it and stop at the goal.
Any keyboard or joystick input overrides the navigator at once.

Our stack (`stack:=ours`) does it, all in Rust:

| Part | Package | Job |
|---|---|---|
| navigator | `aav_navigator` | takes the goal, replans, recovers |
| planner | `aav_planner` | the path, through the costmap |
| path follower | `aav_mppi_lag` | follows the path |
| costmap | `aav_costmap` | the grids it plans through: **local** (20 m × 20 m around the car) and **global** (the whole map) |

For walls to plan around, start Ravensim with the test lot instead:
`pixi run virtualcar world:=test_lot`. [Costmaps](costmaps.md) explains how to draw your own.

!!! note "The same goal from a terminal"
  The navigator serves Nav2's action name and message, so goal senders stay the same:
  `pixi run tools/ros.sh ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 8.0, y: 0.0}, orientation: {w: 1.0}}}}"`

## What's been tested

| Step | Linux | Mac |
|---|---|---|
| 1. Install, build, test | [[works]] | [[works]] 10 Oct, on an Apple Silicon Mac |
| 2. Turtle, and driving it the keyboard's way | [[works]] | [[works]] (the real keys are [[untested]]) |
| 3. rqt_graph, and the graph check | [[works]] | [[works]] the check. The window opened; a person still has to look at it |
| 4. Ravensim, headless (`sim-check`) | [[untested]] with software GL (TODO 240) | [[works]] |
| 4. Ravensim with the developer window (`pixi run ravensim`) | [[untested]] (no screen on oirp-spss) | [[untested]] (new, 17 Nov) |
| 4. The developer window | [[untested]] (no screen on oirp-spss) | [[works]] on Ben's MacBook, 28 Nov (RViz before) |
| 5. A goal | [[untested]] (TODO 240) | [[works]] (`sim-check`'s drive) |

## Where next

| You want to | Read |
|---|---|
| Know what to work on | [Starting points](team.md) |
| Understand the whole stack | [How it fits](how-it-fits.md), then [Infrastructure](infrastructure.md) |
| Know what each package does | [Packages](history/packages.md) |
| Write a driver | [Build a driver](howto-driver.md) |
| Draw a map or tune a costmap | [Costmaps](costmaps.md) |
| Look up a command | README's [Every command](../README.md#every-command) |
| Try the virtual car, then the real one | [Try the car](try-the-car.md) |

## When something doesn't work

| Symptom | Try |
|---|---|
| `pixi: command not found` | open a new terminal, or run `~/.pixi/bin/pixi` |
| "Not built yet" | `pixi run build` |
| A test fails | run `pixi run test` again. If it still fails, paste the last 20 lines into the team chat or into Claude |
| The turtle doesn't move | click into the keyboard terminal and hold the key; see [when nothing moves](simulation.md#when-nothing-moves) |
| macOS asks whether `python3` or a ROS program may accept connections | click Allow |
| Two laptops see each other's robots | give each its own `ROS_DOMAIN_ID`, 0–101 (safe on Linux; Fast DDS breaks above 232) |
| Odd build errors after `git pull` | delete `build/`, `install/` and `log/`, then `pixi run build` |
| Two computers can't see each other | the same `ROS_DOMAIN_ID` on both: see [Platforms](platforms.md) |
| Another computer can't see my sim or bench | on purpose: the stand-ins stay on their computer. To share one: `AAV_DISCOVERY=SUBNET pixi run sim` |
| Nodes hang at start-up (only with `AAV_RMW=fastdds`) | stop every ROS program, then `pixi run fastdds shm clean` |
| Something else | `pixi run doctor` checks the network and the setup ([Your Mac](mac.md)) |
