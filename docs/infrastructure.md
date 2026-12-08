# Infrastructure: how the project is put together

For whoever puts the whole thing together. [How it fits](how-it-fits.md) explains the
car's software: sensors, drivers, the mux, ego, backends. This page explains everything
around it: the repo, the environment, the contracts, the profiles, the computers, the
tests, and how a change goes from an idea to the car.

## The pieces at a glance

| Piece | What it is | Where |
|---|---|---|
| The car's software | ROS 2 Jazzy packages, one folder per area | `ros/` |
| The car's firmware | the CAN contract, the Rust spine logic and its board programs (the ESP32, the Pico 2s), the 2025-26 boards' code | `firmware/` |
| The environment | ROS, compilers, Python and Rust, all from Pixi | `pixi.toml`, `pixi.lock` |
| The tools | tests, the graph check, the network doctor, recording, docs, the mailer, the MCP server | `tools/` |
| The docs | short markdown pages, built into web pages and one PDF | `docs/` |
| The docs site | those pages and PDFs, published from `main` by CI (GitHub Pages) | <https://aav-2025-2026.github.io/ecolo-av/> |
| The rules | names, units, secrets, git, testing | `CLAUDE.md` |
| The decisions | Decided, Tentative, Proposed, and Q1–Q34 | the design doc: summary in [Decisions](decisions.md) |

## The repo, folder by folder

```text
ecolo-av/
  CLAUDE.md           the rules, for people and Claude sessions alike
  README.md, TODO.md  the front page; the current work list
  pixi.toml           the environment, and the one-word tasks (pixi run <task>)
  pixi.lock           the exact version of every package: committed, so every laptop matches
  ros/                ROS 2 packages, one folder per area (colcon builds these)
    bringup/            aav_bringup (the profiles: turtle, sim, bench, car, carla, replay)
                        and aav_description (the URDF and vehicle.yaml, the car's measurements)
    ecolo_msgs/         aav_interfaces: our own messages and actions
    sources/            drivers that turn devices into standard messages: IMU, GPS, lidar, cameras, radar
    localization/       the two EKFs and navsat_transform, the GPS heading, NDT and KISS-ICP
    perception/         the detector (RF-DETR, YOLO), radar clustering, lanes, the lidar, voxels
    drivers/            everything that proposes a command: teleop, RC, actuator tests, scripted,
                        drive to point, plain English, navigation (ours, in Rust: costmap,
                        planner, navigator, smoother, MPPI with lag), street routes, trials
    command_mux/        twist_mux: picks one command
    io_mux/             the sensor mux and the output mux: real or simulated, never mixed
    ego/                the virtual car: one command into speed and steering
    can_bridge/         the real car: the spine bridge (CAN) and today's ESP32 link
    sim/                whatever plays the car instead: Ravensim, turtlesim, CARLA,
                        bench mode
    safety/             the sensor watchdog and the ghost obstacles
    hud/                the in-car screens: the raylib HUD and the map window; the developer
                        window (Bevy, for laptops)
  firmware/           microcontroller code (colcon ignores it)
    can/                aav.dbc, the CAN contract, and its test vectors
    spine/              Rust: spine-core (the spine's logic), aav-inputs, the device drivers,
                        and boards/: esp32-umod (today's ESP32 board), pico2 (the spine),
                        the wheel encoder and the status display
    legacy/             the 2025-26 ESP32 and Pico code that runs the car today
  models/             trained model files, not in git: pixi run get models
  tools/              scripts: see the table below
  docs/               these pages; docs/history/ keeps the Q&A, Ben's requests and the audits
  archive/            reference only, never built: the older teams' repos, the Flutter HUD
```

## The three contracts

Three files say how the parts must talk. Change the contract first, then the code, and
the checks tell you if the two disagree.

| Contract | Holds | Checked by | After you change it |
|---|---|---|---|
| `docs/interfaces.yaml` | every topic: its type, who publishes it, who reads it, and in which profiles it must be live | `pixi run check <profile>` on a running system; `pixi run test` checks that the Topics page matches | `pixi run python tools/gen_interfaces_md.py > docs/interfaces.md` |
| `firmware/can/aav.dbc` | every CAN frame between ROS and the spine | test vectors, shared by the Python codec and the Rust tests | update `can_codec.py` and `protocol.rs`, run `firmware/can/gen_test_vectors.py`, run both test suites |
| `ros/bringup/aav_description/config/vehicle.yaml` | every measurement of the car | its unit test; ego, the URDF, navigation and the simulator all read it | measure the car: [Car numbers](car_measurements.md) |

## The environment: Pixi

Pixi installs ROS 2 Jazzy and every tool into the repo's own `.pixi` folder, from
RoboStack and conda-forge. No admin rights, and the same versions on every computer,
because `pixi.lock` pins them all.

| Platform in `pixi.toml` | Who uses it |
|---|---|
| `linux-64` | Linux laptops and oirp-spss |
| `linux-aarch64` | the car's ARM computers (Orin, Pis), to run Jazzy before a reflash |
| `osx-arm64`, `osx-64` | Macs, Apple Silicon and Intel (macOS 14 or newer) |

| Command | Does |
|---|---|
| `pixi install` | downloads and installs everything in `pixi.lock` (about 7 GB the first time) |
| `pixi run <task>` | runs a task inside the environment: see the next table |
| `pixi run <any command>` | runs any command inside it, e.g. `pixi run tools/ros.sh ros2 topic list` |
| `pixi shell` | a terminal inside it; then `source install/setup.zsh` (Mac) or `setup.bash` (Linux) |
| `pixi run -e ml <task>` | the same, in the `ml` environment: PyTorch, RF-DETR and YOLO on top of everything else |

| Environment | Holds | Who uses it |
|---|---|---|
| `default` | ROS 2 Jazzy, Rust, the compilers | everyone |
| `ml` | the default, plus PyTorch, RF-DETR, Ultralytics (YOLO) and, on Macs, Core ML tools | whoever runs the detector: `pixi run detect`, `pixi run -e ml bench perception:=true`. Linux PCs and Macs only |
| `docs` | Markdown and WeasyPrint | `pixi run docs` |
| `mcp` | the default, plus the MCP Python SDK | an AI app, through `.mcp.json`: [AI apps (MCP)](mcp.md) |
| `firmware` | Python and PlatformIO, no ROS | the 2025-26 C++ ESP32 firmware: `pixi run -e firmware legacy-esp32` |
| `llm` | `mcp`, plus MLX (Macs with Apple silicon) | plain-English driving: `pixi run -e llm talk` ([Plain English](plain-english.md)) |
| `routes` | Valhalla, no ROS | the street router: `pixi run -e routes router` ([Routes](routes.md)) |
| `gst` | GStreamer, no ROS | the camera stream's fast decoder ([camera pipeline](camera-pipeline.md)) |
| `calib` | ROS's camera_calibration | `pixi run calibrate-camera` ([camera calibration](camera-calibration.md)) |
| `kiss`, `learn` | the KISS-ICP and diffusion-planner trials' own packages, no ROS | see `pixi.toml` |

!!! note "Macs only: GNU coreutils"
  On a Mac, macOS's System Integrity Protection deletes `DYLD_LIBRARY_PATH` whenever
  `/bin/sh` or `/usr/bin/env` starts, and ROS needs that setting to load our own messages.
  So the Mac environment adds GNU `coreutils` for `colcon test`, and scripts that run ROS
  commands go through `tools/ros.sh`. Details: [Your Mac](mac.md).

## The one-word tasks

All defined in `pixi.toml`, and run from the repo's top folder: `pixi run <task>`.
Every one, with what it does: README's [Every command](../README.md#every-command).

## The scripts in tools/

| Script | Purpose | How to run it |
|---|---|---|
| `test.sh` | the tests that don't need ROS: Python logic, Rust spine, the Topics page | inside `pixi run test` |
| `lint.sh` | `ament_flake8` and `ament_pep257` on our Python | `pixi run lint` |
| `ros.sh` | runs a command with the workspace sourced | used by most tasks |
| `keyboard.sh` | teleop_twist_keyboard into `/drivers/keyboard/cmd_vel` | `pixi run keyboard` |
| `check_graph.py` | compares a running system with `docs/interfaces.yaml` | `pixi run check <profile>` |
| `gen_interfaces_md.py` | makes the Topics page from the contract | see the contracts table |
| `doctor.py` | network checks for joining the car | `pixi run doctor` |
| `bandwidth.py`, `topic_load.py` | measures every topic's rate and load; the numbers (no ROS) | `pixi run measure bandwidth` |
| `can_load.py` | the CAN bus load from the DBC's frames and rates (no ROS) | `pixi run python3 tools/can_load.py` |
| `record.sh` | records a drive into `bags/` | `pixi run tools/record.sh <name>` |
| `replay_commands.sh` | plays a recorded drive's commands back into the mux | `pixi run tools/ros.sh tools/replay_commands.sh <bag>` |
| `make_map.py` | draws a map (PGM and YAML, Nav2's format) from a short spec | `pixi run python tools/make_map.py <spec>` |
| `build_docs.py` | builds the docs pages and the PDF | `pixi run docs` |
| `progress_mail.py` | emails a blue-and-white progress report: Ben only | see its docstring |
| `bench_check.py` | starts bench mode and tests the whole graph | `pixi run bench-check` |
| `graph_picture.py` | draws the running graph, grouped by layer | `pixi run tools/ros.sh python3 tools/graph_picture.py` |
| `mcp_server.py`, `mcp_parts.py` | the read-only MCP server for AI apps, and its parts | an AI app, through `.mcp.json` |
| `legacy_firmware.sh` | builds today's ESP32 firmware with PlatformIO | `pixi run -e firmware legacy-esp32` |
| `tests/` | the tools' own tests: the MCP server's parts and its smoke test, the UF2 converter | inside `pixi run test` |
| `get_models.sh` | downloads the stock RF-DETR Nano and YOLO models, checksums pinned | `pixi run get models` |
| `build_engine.py` | builds the Orin's TensorRT model, RF-DETR Nano by default, on the Orin itself (JetPack's Python) | `python3 tools/build_engine.py` on the Orin |
| `export_model.py` | exports a detector model to Core ML or ONNX (RF-DETR through rfdetr, YOLO through Ultralytics) | `pixi run -e ml python3 tools/export_model.py --format coreml` |
| `get_places.sh` | downloads the place database into `maps/places/`, for the map window's search, checksum pinned | `pixi run get places` |
| `get_street_map.sh` | cuts Ottawa out of Protomaps' world street map, checksums pinned | `pixi run get street-map` |
| `elf2uf2.py` | turns the Pico 2 program into a UF2 file | `pixi run pico spine build` |
| `vendor.py` | downloads the source in `vendor/*.repos` | `pixi run get vendor` |
| `udev/99-aav.rules` | stable device names on the car (`/dev/aav/imu`, ...) | install on the car's Linux computers |

## Launch profiles: the same nodes, a different car

Everything above the backend is the same in every profile. Only what plays the car
changes.

| Profile | Start it with | The car is | Runs |
|---|---|---|---|
| `turtle` | `pixi run turtle` | the turtlesim turtle | mux, ego, scripted driver, the car's model, `ekf_local` |
| `sim` | `pixi run sim` | Ravensim, our own simulator (with no GPU: `tools/software_gl.sh` in front, the cameras in lockstep) | the whole stack: both EKFs, `navsat_transform`, our navigation |
| `car` | `pixi run car <machine>` | the real car | the parts its machine file switches on |
| `carla` | `pixi run carla-car host:=<the CARLA computer>` | a CARLA car (untested against a server) | the same as `sim` ([CARLA](carla.md)) |
| `replay` | `ros2 launch aav_bringup replay.launch.py`, with a bag playing | a recorded drive | localization (and navigation) on real sensor data |
| `bench` | `pixi run bench` | a model car, driven by the spine's own firmware logic | the car's whole graph: the spine bridge, both EKFs with GPS, navigation, and pretend sensors |

## The computers, and what runs where

The car runs one ROS graph across several computers. Each one starts `pixi run car
<machine>`, and `ros/bringup/aav_bringup/config/machines/<machine>.yaml` switches its parts on.

| Machine | Runs | Today |
|---|---|---|
| `orin` (Jetson AGX Orin) | the car's model, mux, ego, scripted and point drivers, the roof lidar, the two camera streams (RF-DETR inside), the stop-sign watcher, localization, our navigation, the CAN bus (wheels), the web page | JetPack 6 (Ubuntu 22.04; JetPack 7.2 or newer next, the hardware lead's call) and the 2025-26 Humble software. Ours goes on beside it from the car kit; not yet run on the real Orin ([Rolling out](history/rollout.md)) |
| `motor_pi` | the legacy bridge to today's ESP32 (UART); the 2025-26 UDP encoder is off since 23 Oct. `motor_pi_alone`: the same Pi without the Orin, for the stands | Ubuntu 22.04; the 2025-26 Humble bridge was running it on 6 Nov (the audit) |
| `localization` | the IMU and GPS drivers, on the Pi they are plugged into | 13 Nov: the car drove with only the localization update installed ([Ben's messages](history/messages-2026-11-13.md)) |
| `laptop` | the safety driver's joystick, and its own detector (`-e ml`) | any laptop with Pixi |
| `all` | everything on one computer: for a bench test | |
| the spine | a microcontroller on CAN: throttle, brake, steering, watchdog | a Pico 2 program builds; no record of a flash. The car's chip is Q10–Q17. Today's ESP32: [Firmware](firmware.md) |

The development computers:

| Computer | Use |
|---|---|
| oirp-spss | Ben's AlmaLinux workstation: builds and tests headless (no screen) |
| Ben's Mac | development, rqt_graph, the simulators, the screens; reading the car's computers at the car (the audits) |
| team laptops | the same, with Pixi: [Your first day](first-day.md) |

## How a change goes from an idea to the car

| # | Step | Where |
|---|---|---|
| 1 | Change the contract first, if the change touches one | the contracts table above |
| 2 | Write the logic in a plain module, with tests | `ros/<area>/<package>/` |
| 3 | Keep the node thin, with a docstring of what it reads and writes | the same package |
| 4 | Register it: a launch profile, the mux (drivers), `tools/test.sh` (tests) | [Build a driver](howto-driver.md) |
| 5 | `pixi run test`, then the turtle, then `pixi run check sim` in the simulator | [Simulation](simulation.md) |
| 6 | Update the docs page, then `pixi run docs` | `docs/` |
| 7 | Commit small, each commit passing the tests; inherited code gets a `PROVENANCE.md` line | `git` |
| 8 | On the car: stands first, then the ground at walking pace, with a safety driver | the test ladder |

## Sharing the code

The repo is on GitHub: `git@github.com:AAV-2025-2026/ecolo-av.git`, public: anyone can read it.
Changes reach `main` only through a pull request from your own fork and the merge queue:
[Contributing](../CONTRIBUTING.md) has the steps.

| Task | Command |
|---|---|
| Get it, take newer work, share yours | fork, clone, branch, pull request: [Contributing](../CONTRIBUTING.md) |
| Hand it to a laptop with no GitHub access | `git bundle create ../aav.bundle HEAD main` (keep `HEAD`, or a clone checks out nothing), then `git clone aav.bundle aav` there |

CI (`.github/workflows/test.yml`) runs `pixi run test` on Linux (x86_64 and 64-bit ARM) for every push to `main`,
every pull request and every merge-queue entry, and on a Mac every night. The results are
on the repo's Actions tab. A docs-only pull request runs only the docs' checks (below).
A second workflow, `docs` (`.github/workflows/docs.yml`), builds the docs and publishes
them to <https://aav-2025-2026.github.io/ecolo-av/> on every push to `main` ([below](#the-docs-pages-and-pdfs)).

Inside `pixi run test`, `tools/test.sh` leaves the packages' Python tests to `colcon test`,
which runs them right after, so each runs once (24 Nov: 2.5 min a run on Linux, 3.5 on ARM).
`tools/tests/test_colcon_runs_the_tests.py` checks that colcon has every test file of a CMake
package. `tools/test.sh` on its own still runs them all.

`colcon test` then runs through `tools/colcon_test.sh`: three packages at a time on CI's
4 cores (one package at a time until 24 Nov: 17 min on Linux, 18 on ARM).

| What | How |
|---|---|
| No cross-talk | `tools/pytest_plugins/aav_ros_domain.py` gives each pytest run a ROS domain no other process here holds (ROS's `domain_coordinator`, 1 to 100) and sets `ROS_DOMAIN_ID`; a test that picks its own domain takes `AAV_TEST_DOMAIN` first (`tools/tests/test_test_domains.py` checks) |
| Run alone, after the rest | `aav_mppi_lag` (its closed-loop runs use 4 threads each: beside other packages they passed its 600 s limit); the tests marked `timing`, which run or time a tracker on the wall clock (`aav_track`'s planning-time checks, and its node driving a pretend car) |
| One at a time again | `AAV_COLCON_TEST_WORKERS=1 pixi run test` |

**In your fork too.** Turn Actions on once in your fork (its Actions tab, then "I
understand my workflows, go ahead and enable them"). From then on every push to a branch
there runs `linux`, `arm` and `car-kit`, so you see green or red before you open the pull
request. The nightly `mac` and `sim` runs stay in the team's repo.

| Job | Computer | When | What |
|---|---|---|---|
| `linux` | Ubuntu 24.04, x86_64 | every push to `main`, every pull request, the merge queue, a push to a fork's branch | `pixi run test`, the MCP server |
| `arm` | Ubuntu 24.04, **64-bit ARM**, like the Orin and the Pis | the same | 12 min: `pixi run test`; the HUD and the map window built as ARM programs, and each drawn once on a virtual screen (picture: the artifact `arm-screens`) |
| `mac` | macOS 15, Apple Silicon | every night (team's repo) | `pixi run test`, the MCP server; the packages' Python tests twice, from their source folders too (`AAV_PYTEST_LOOP=1`), as `tools/test.sh` runs them on a laptop |
| `car-kit` | Ubuntu 24.04, 64-bit ARM | the same as `linux` | `pixi run car-kit`, then `car_install.sh --all` with **no network** (its own network namespace), as on the car ([car install](car-install.md)): 6 min |
| `car-kit-22.04` | Ubuntu **22.04**, 64-bit ARM: the car's own OS (JetPack 6) | the same | the same kit, installed offline on the car's Ubuntu. New 26 Oct: still allowed to fail (`continue-on-error`) |
| `sim` | Ubuntu 24.04, x86_64 | every night (team's repo) | `sim-check --obstacle` on Ravensim, its cameras in software and in lockstep, and with no cameras, below |

Every job also runs from the Actions tab (Run workflow).

Every night the job `sim` runs `sim-check --obstacle` (headless) on Linux, on Ravensim.
GitHub's computers have no GPU, so the pictures are drawn in software, through
`tools/software_gl.sh`, with the clock waiting for each one (camera lockstep, 16 Nov). A
failure there doesn't fail the night yet (`continue-on-error`).

| Step | Pictures drawn by | Since |
|---|---|---|
| 1. `sim-check --obstacle`, with the cameras | Mesa's lavapipe (Vulkan), in lockstep | 16 Nov, [[untested]] on GitHub yet |
| 2. `sim-check --no-cameras --obstacle` | none | 14 Nov |
| 3. the cameras' picture tests (`tests/render.rs`) | lavapipe | 15 Nov, [[untested]] on GitHub yet |

Gazebo's step went with Gazebo (16 Nov): its last nights in [Gazebo, as it
was](history/gazebo-as-it-was.md).

### CI and the docs-only run

A pull request or merge-queue entry whose every changed file is a Markdown file (anywhere),
or in `docs/img/`, is docs only (`docs/html/` is built, never committed: not a doc here, #50). The job `changes` decides, with main's copy
of `tools/ci_docs_only.py`; then:

| Job | A docs-only change | Anything else |
|---|---|---|
| `linux` | the docs' checks only: `tools/tests`, `docs/interfaces.md` and `docs/codemap.md` in sync. No build | the full run |
| `arm` | skipped (GitHub counts it as passed) | the full run |
| `car-kit`, `car-kit-22.04` | runs, every step skipped | the full run |

One other file (code, a YAML such as `docs/interfaces.yaml`, `pixi.lock`, the workflow
itself) and it's the full run. In the merge queue the change counts from `main`, so a code
change ahead in the queue gives the entries behind it the full run too. A push to `main`,
the nights and Run workflow always get the full run, and so does any run where `changes`
fails or can't list the files: a fault only makes a run longer. A change to
`tools/ci_docs_only.py` is code: the full run.

### The docs' pages and PDFs

The docs are published at **<https://aav-2025-2026.github.io/ecolo-av/>**, built from `main` (issue #50, Arsh's idea).
`docs/html/` is not in git (Ben, 26 Nov: anything generated goes; the last committed copy
is the tag `save/docs-html-2026-11-26`).

| Where | What |
|---|---|
| the site | workflow `docs` (`.github/workflows/docs.yml`): every push to `main` that touches `docs/`, `tools/build_docs.py` or the pixi files, and Run workflow by hand. It builds the pages and every PDF, then publishes them with GitHub Pages |
| a pull request | nothing (Ben, 2 Dec): to look first, `pixi run docs` on your own computer |
| your computer | `pixi run docs` (`--no-pdf`: pages only), then open `docs/html/index.html`. Works offline (car day) |

It is not a pull request check, so it never slows one down.

**What's on the site**

| Address | What |
|---|---|
| `https://aav-2025-2026.github.io/ecolo-av/` | opens the start page |
| `…/html/<page>.html` | each page; the menu and the links between pages |
| `…/html/aav-docs.pdf` | every page in one PDF; the shared PDFs beside it (`aav-what-we-built.pdf`, `aav-testing-plan.pdf`...) |
| `…/img/` | the pictures, beside `html/` as in `docs/` |

**Links on the site.** The site holds only `docs/html/` and `docs/img/`, so the build runs
with `--site`: links to code (`../ros/...`, `../tools/...`, `docs/interfaces.yaml`) go to
the file on GitHub, on `main`. Pictures keep `../img/`. A build on your computer (no
`--site`) keeps every link relative, to the files in your copy
(`site_link()` in `tools/build_docs.py`, tested in `tools/tests/test_build_docs.py`).

**Turning Pages on (once, by Arsh, who manages the GitHub org).** Settings, Pages, Build and deployment,
Source: **GitHub Actions**. Then Actions, workflow `docs`, Run workflow on `main` (or the
next push to `main` publishes). The first deploy creates the `github-pages` environment;
its link is on the run's summary. Until Pages is on, the `docs` run on `main` fails at
"Set up Pages"; pull requests and the rest of CI don't care.

### CI's caches

Every run starts on a clean computer. Caches carry the Rust builds from one run to the
next, each saved under a key made from `pixi.lock` and every `Cargo.lock`:

| Cache | Holds | Jobs | Size | Saved |
|---|---|---|---|---|
| `rust-*` | cargo's downloads; what `pixi run build` compiles (`build/*/target`) | `linux`, `arm` | 3.9 GB each | straight after the build, even if a test fails later |
| `rust-tests-*` | what `tools/test.sh` compiles: every Rust workspace in one folder, `target/tests`, so their libraries compile once; with no debug info (`CARGO_PROFILE_DEV_DEBUG=0`), to keep it small | `arm` only | 1.9 GB | after the tests, even if one fails |

**Why `linux` has no test cache** (8 Dec). With all four caches, the total was 11.6 GB,
over GitHub's 10 GB, so GitHub kept dropping some. One run with the caches and one
without (main, 8 Dec):

| Job | Build, with / without | Tests, with / without |
|---|---|---|
| `linux` | 23.3 / 25.0 min | 27.2 / 26.3 min |
| `arm` | 19.3 / 24.3 min | 20.1 / 27.2 min |

`linux`'s test cache saved nothing, so it went: three caches, 9.7 GB. That is close to
10 GB: if the build caches grow, look here first.

**Only a push to `main` saves them.** Pull requests and the merge queue read `main`'s (the
queue can't see a pull request's caches anyway). GitHub keeps 10 GB of caches for the
repo and drops the least recently used past that:
when every pull request saved its own copies too, they pushed `main`'s out within hours,
and every run built cold (22 Nov). A key is saved once: a new `Cargo.lock` or `pixi.lock`
starts a new cache, from the newest older one, once `main` has run with it.

No other caches (22 Nov). Pixi's packages: restoring them took as long as downloading them
(`car-kit`, about 100 s either way), and their 1.75 GB a computer pushed the Rust caches
out. The Mac: it runs once a night, and its Rust caches were gone by the next night every
time while saving them pushed out `linux`'s and `arm`'s.

The cache only saves compiling: every test still runs, every time. cargo rebuilds what
changed by itself. **To clear one**, when CI fails with a link error a laptop doesn't
have (a build script's saved answer gone stale, like `rclrs`'s on 20 Nov):
`gh cache list --repo AAV-2025-2026/ecolo-av`, then `gh cache delete <key>`, or the
repo's Actions tab, Caches. The next run builds that part cold.

On a laptop, `tools/test.sh` uses `target/tests` too (set `CARGO_TARGET_DIR` to put it
elsewhere). The `target/` folders it used before, inside each `ros/` workspace and in
`firmware/spine/`, can be deleted by hand.

### Reading a CI failure without signing in

A job's log needs a GitHub sign-in. Its **annotations** don't: when the test step fails,
`tools/ci_annotate.py` prints one annotation per failing test, with its error message.

| Step | Open this (`curl -s` works too) |
|---|---|
| 1. Find the job | `https://api.github.com/repos/AAV-2025-2026/ecolo-av/commits/<sha>/check-runs`: note the `linux` job's `id` |
| 2. Read its failures | `https://api.github.com/repos/AAV-2025-2026/ecolo-av/check-runs/<id>/annotations` |

Without a sign-in GitHub allows 60 of these calls an hour, so don't poll fast. A step keeps
at most 10 annotations: 9 failing tests, then the rest by name, or the log's last 40 lines.

The `sim` job's annotations (`ci_annotate.py --sim`): each `FAIL` line of sim-check, then
the launch log's last errors (a simulator crash, a node that died). Its whole logs (sim-check's
output, the launch log, every node's ROS log) are kept 14 days as the artifact `sim-logs`.
Anyone can list artifacts
(`https://api.github.com/repos/AAV-2025-2026/ecolo-av/actions/artifacts`), but downloading one
needs a sign-in: on the run's page, or `gh run download <run id> -n sim-logs`.

!!! note "PowerShell on the Linux runner"
  GitHub's Ubuntu runners set `PSModulePath`, which makes colcon set each package's
  environment through PowerShell; our own packages then go missing from later builds. The
  workflow empties `PSModulePath`, so colcon uses `sh`, as on a laptop.

!!! warning "What never goes in git"
  Build output (`build/`, `install/`, `log/`, `.pixi/`, `target/`), recordings (`bags/`),
  and secrets. `.gitignore` lists them. Downloaded third-party source, such as ROS's own
  code, lives in `vendor/`, which git doesn't track: `pixi run get vendor`.

## Where to find what happened

| Want | Look in |
|---|---|
| Why something is the way it is | `docs/history/conversation.md`: the Q&A record, by topic, with its open threads |
| Ben's requests, word for word | `docs/history/messages-*.md` |
| The audits of the inherited code, the firmware and the live system | `docs/history/audit-2026-10-10-*.md` |
| The audits at the car (16 Oct, 21 Oct, 6 Nov) | `docs/history/audit-*-car.md` |
| What's next | `TODO.md` and [Work](history/work.md) |
| What changed, and why | `git log` |
