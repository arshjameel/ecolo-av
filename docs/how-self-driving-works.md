# How a self-driving car works: every algorithm, explained

Ben, 19 Nov: "if I was going to teach everything about the car and all the known algos
related to building a self driving car." This page is that lesson, **top to bottom**, from
the sensors to the wheels. Each algorithm gets the same short card: the idea, how it works,
good at, bad at, and where it is in our car. Our scores live in
[The stack, surveyed](stack-survey.md).

> **The short version**
>
> - A self-driving car does six jobs, many times a second: **sense, localize, perceive,
>   plan, control, and keep safe**.
> - **Plan** has three levels: **route** (which streets), **path** (a line the car can
>   drive), **motion** (the next few seconds). **Behaviour** decides what to do now.
> - **Safety locks** sit under everything and are never swapped out.
> - **We stay modular** (one part per job) rather than end-to-end (one big network).

## Every algorithm on one page

| Level | The question | Algorithms on this page |
|---|---|---|
| [Sensors](#2-sensors-what-the-car-can-measure) | what can I measure? | lidar, cameras, radar, GPS and RTK, IMU, wheel encoders |
| [Localization](#3-localization-where-am-i) | where am I? | dead reckoning, Kalman filter and EKF, ICP, **NDT**, **AMCL**, SLAM, KISS-ICP and KISS-SLAM, place recognition, learned MCL |
| [Perception](#4-perception-whats-around-me) | what is around me? | ground removal, voxels, clustering, YOLO, DETR, Kalman tracking, SORT, lane finding, camera-lidar fusion |
| [Maps](#5-maps-what-the-car-remembers) | what do I remember? | occupancy grids, NDT maps, Lanelet2, costmaps, chunks, multi-drive merging |
| [Route](#61-route-planning-which-streets) | which streets? | Dijkstra, **A\***, OpenStreetMap, Valhalla |
| [Path](#62-path-planning-a-line-the-car-can-drive) | which line? | A\* on a grid, **Hybrid-A\***, state lattice, RRT and RRT\*, Dubins and Reeds-Shepp, smoothing |
| [Motion](#63-motion-planning-and-control-the-next-few-seconds) | the next few seconds? | Pure Pursuit, Stanley, PID, **MPC**, **MPPI**, **diffusion** |
| [Behaviour](#7-behaviour-deciding-what-to-do) | what should I do now? | **state machines**, hierarchical state machines, behaviour trees, traffic-rule modules (Apollo, Autoware), speed round obstacles and **hysteresis**, gap acceptance and yielding, POMDPs and games, imitation and reinforcement learning, **our behaviour planner** |
| [Control](#8-control-and-the-car) | how do I move the wheels? | Ackermann, bicycle model, transfer functions, feed-forward plus PID, braking with a load |
| [Safety](#9-safety-the-locks-under-everything) | what if it goes wrong? | watchdogs, e-stops, geofences, stop zones, simplex fallback |
| [End-to-end](#10-end-to-end-learning-one-big-network) | why not one network? | UniAD, world models, Tesla, Wayve |

**The status words** ([how to read them](stack-survey.md#how-to-read-this-page)):
**Default** (runs in `stack:=ours`), **Car champion** (what `car.launch.py` runs, where it
differs), **In use** (always runs), **Challenger** (scored beside the default), **Retired**,
**Studied** (read, not built).

## 1. The big picture

![The pipeline: sense, localize, perceive, plan, control, the car; and plan's three levels: route, path, motion](img/teach/pipeline.svg)

**Sense** what is there, **localize** the car to centimetres, **perceive** the road, kerbs,
people and cars, **plan** the way and the next seconds, **control** the steering, throttle
and brake. **Safety** watches all of it, and can stop the car at any step.

### Planning's three levels

Ben, 14 Nov: "Zoomed out is routes, middle is how we get from cube to cube and finally
close up is obstical avoidance".

| Level | Size | How often | Question | Example answer |
|---|---|---|---|---|
| **Route** | kilometres | once a trip | which streets? | "University Drive, then left at the library" |
| **Path** | tens of metres | about once a second | which line, round what's parked? | a smooth curve along the right lane |
| **Motion** | a few metres | 20 times a second | which steering and speed now? | "0.12 rad left, 1.4 m/s" |

How our nodes join up: [How it fits](how-it-fits.md).

## 2. Sensors: what the car can measure

No one sensor is enough: each fails in its own way, so the car carries several.
Ours, with rates and topics: [Learn: sensors](learn-sensors.md).

| Sensor | Measures | Good at | Weakness |
|---|---|---|---|
| **Lidar** | a **point cloud**: thousands of 3D dots, by timing laser pulses | exact distances, day or night | rain, snow and dust; costly; sparse far away (our VLP-16 has 16 rings) |
| **Cameras** | pictures | colour: paint, signs, lights; cheap | no direct distance; glare, dark |
| **Radar** | points, and **each point's speed** (Doppler) | speed of other cars; works in rain and fog | few points; blurry shapes |
| **GPS / GNSS** | latitude and longitude from satellites | anywhere with sky; no map needed | 2-5 m alone; trees and buildings block it; it can drift slowly |
| **RTK GPS** | the same, corrected by a base station nearby | 1-2 cm when "fixed" | needs a corrections service; drops to float near buildings |
| **IMU** | turn rate (gyro) and acceleration | fast (hundreds a second); never blocked | drifts when integrated; bias |
| **Wheel encoders** | how far each wheel turned | smooth, exact over short distances | slip; a tyre's size changes; drifts over long ones |

More: [Learn: lidar](learn-lidar.md), [Learn: GPS](learn-gps.md) (fix types and RTK),
[How the car knows how fast it's going](learn-speed.md).

## 3. Localization: "where am I?"

Localization answers three things: **where** the car is, **which way** it faces, and
**how fast** it moves. Our frames follow REP-105: `map → odom → base_link`
([the frames](learn-localization.md#6-frames-map-odom-base_link-rep-105)).

| Kind | Example | Drifts? | Needs a map? |
|---|---|---|---|
| Counting motion | dead reckoning, KISS-ICP | yes, slowly | no |
| Pinned to the earth | GPS | no, but jumpy | no |
| Pinned to a map | NDT, ICP, AMCL | no | yes |
| Blending them | the EKF | no, if one input is pinned | no |

### 3.1 Dead reckoning (odometry)

**The idea:** count your steps. Add up how far the wheels turned and how much the IMU
says you turned.

**How it works:** every tick, move the pose forward by speed × time ("1.0 m/s"), turned
by turn rate × time ("0.1 rad/s"). Small errors add up.

| Good at | Bad at |
|---|---|
| smooth, never jumps; works anywhere, no map, no sky | drifts (1.2 m by a tour's end in the simulator); wheel slip, a wrong tyre size |

**In our car:** `ekf_local` (wheels + IMU), **in use**. More: [Learn: localization](learn-localization.md#1-odometry-counting-your-steps).

### 3.2 The Kalman filter and the EKF

**The idea:** two unsure answers make one surer answer, if you weigh each by how sure it is.

![A Kalman filter's step: predict from the wheels, measure with the GPS, and blend; and over many steps, the EKF smooth and true between drifting odometry and jumpy GPS](img/teach/kalman.svg)

**How it works**

1. **Start** with a guess and how unsure you are (a bell curve).
2. **Predict:** move the guess by the wheels and IMU. The curve gets wider: less sure.
3. **Measure:** a GPS fix arrives, with its own bell curve.
4. **Update:** the new guess lies between the two, nearer the surer one. The curve gets
   narrower: surer than either alone.
5. Repeat for every reading. The **EKF** (extended Kalman filter) does the same for a
   car that turns, by straightening the maths a little around the current guess.

| Good at | Bad at |
|---|---|
| any sensor with a stated uncertainty; carries on when one sensor stops; refuses readings far off (ours: 5 sigma) | only as true as its pinned input (the GPS); a slow drift in the GPS goes unnoticed; wrong uncertainties give wrong blends |

**In our car:** two EKFs (robot_localization): `ekf_local` and `ekf_global`, **in use**.

![Our two EKFs: ekf_local on wheels and IMU, ekf_global adding the GPS](img/ekf.svg)

Numbers: [survey](stack-survey.md#3-localization-where-am-i). A worked example in
numbers: [Learn: localization](learn-localization.md#4-the-kalman-filter-in-one-tiny-example).

From: R. E. Kalman, 1960; T. Moore, D. Stouch, IAS-13, 2014 (robot_localization).

### 3.3 ICP: Iterative Closest Point

**The idea:** line up two point clouds by pairing each point with its nearest partner,
moving to close the gaps, and repeating.

![ICP: pair each scan point with its nearest map point, move to close the pairs, repeat until lined up](img/teach/icp.svg)

**How it works:** pair each point of the new scan with the **nearest** map point (or the
last scan's), find the one slide and turn that closes the pairs best, move the scan, and
repeat until it stops moving. The total slide = how the car moved.

| Good at | Bad at |
|---|---|
| exact when it starts close; simple; no map needed (scan to scan) | starts far off: it locks onto the wrong wall; slower as the map grows (every point kept) |

**In our car:** inside KISS-ICP (below), and to merge two drives' maps. More: [Learn: localization](learn-localization.md#8-next-matching-the-lidar-to-a-map-ndt-and-icp).

From: P. J. Besl, N. D. McKay, "A Method for Registration of 3-D Shapes", IEEE T-PAMI, 1992.

### 3.4 NDT: the Normal Distributions Transform

Ben wrote "normilziation". The real name is **Normal Distributions Transform**: each
cube of the map keeps a **normal distribution** (a bell curve, a "blob") of its points.

**The idea:** turn the map's point cloud into **voxels** (cubes), keep one blob per cube,
then slide each new lidar scan until its points sit inside the blobs.

![NDT in four steps: the map's points, cut into cubes, one blob per cube, and a scan slid into the blobs](img/teach/ndt.svg)

**How it works**

1. **Map once:** drive the place and keep the lidar's points.
2. **Cut into cubes** (voxels). Big cubes first, then smaller: big ones see far, small
   ones are precise.
3. **One blob per cube:** keep only the points' centre and spread (an ellipse in 2D, an
   ellipsoid in 3D). The map gets small and smooth.
4. **A new scan arrives.** The EKF's guess puts it slightly wrong.
5. **Slide and turn the scan** until its points land where the blobs are thickest. Each
   step uses the blobs' slope, so it knows which way to move.
6. The slide = the car's error. The match **score** says how good the fit is.

| Good at | Bad at |
|---|---|
| centimetres, with no RTK GPS; **GPS dropouts**: it doesn't need the sky; fast, the same for any map size; its score says how good the match is | needs a map of every place it drives; **it can find the wrong place**: a confident match in the wrong spot (below); places that change (parked cars, snow, building works); a scan that starts far off |

#### NDT's weakness: the right shape, the wrong place

Ben's point: NDT can be **sure and wrong**. If two places look alike to the lidar, a
scan fits both equally well.

![Two ways NDT finds the wrong place: a long corridor where the scan fits anywhere along it, and two buildings alike](img/teach/ndt-wrong-place.svg)

| Where | Why it slips | Our fix |
|---|---|---|
| a long corridor or a road between parallel walls | nothing tells "here" from "2 m on" | the GPS and the wheels check it; ours slipped 0.25-0.4 m along a lane (about 2 % of fits) |
| repeated buildings, rows of trees | two places look the same | start near the right place (GPS); place recognition (3.8) |
| a car parked where the map had none | the scan doesn't match the map | maps from several drives (5.6) |

**In our car:** `aav_ndt` (Rust). NDT into the EKF: **challenger**. NDT leads, the GPS
checks (TODO 210): **challenger**: it drove every GPS fault in Ravensim, 12 of 12 legs.
Numbers: [survey](stack-survey.md#3-localization-where-am-i),
[what we decided](history/decisions-2026-11-19.md#4-where-am-i-ndt-leads-the-gps-checks).

From: P. Biber, W. Straßer, IROS 2003; M. Magnusson, PhD thesis, Örebro, 2009.

### 3.5 AMCL: Monte Carlo localization

"Monte Carlo" means: **use many random guesses**. AMCL is Adaptive Monte Carlo Localization.

**The idea:** scatter thousands of guesses of the car's pose (**particles**) over a 2D
map, keep the ones that explain what the lidar sees, and let them gather on the truth.

![AMCL in three steps: guesses everywhere, a few places fit the scan, then one place fits every scan](img/teach/amcl.svg)

**How it works**

1. **Spread particles:** each is one guess: "I'm at x, y, facing this way".
2. **Move them all** with the wheels and IMU, plus a little random noise.
3. **Weigh them:** for each particle, imagine the scan from its pose. Does it line up
   with the map's walls? Good fit = heavy, bad fit = light.
4. **Resample:** draw a new set, picking heavy particles more often. Bad guesses die out;
   good ones get copied.
5. **Repeat.** After a few moves, only the places that fit **every** scan survive.
6. **KLD sampling** (the "adaptive" part): use many particles while lost, few once found.

| Good at | Bad at |
|---|---|
| finds the car from far off, even when lost ("kidnapped"); needs only a 2D map; holds several guesses at once | wide open spaces give it little to match; tuning matters a lot: default settings lost the car (21 m worst); less exact than NDT |

**In our car:** `aav_amcl_rs` (our Rust port of Nav2's `nav2_amcl`), **challenger**
(`amcl:=true`): NDT's restart when it is lost. Tuned: 0.05-0.09 m a leg in Ravensim.
Numbers: [survey](stack-survey.md#3-localization-where-am-i).

From: D. Fox, W. Burgard, F. Dellaert, S. Thrun, AAAI 1999; D. Fox, IJRR 2003 (KLD);
S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, 2005.

### 3.6 SLAM: making the map while you drive

SLAM = **Simultaneous Localization And Mapping**. NDT and AMCL need a map; SLAM makes it.

**The idea:** chain the scans together into a map, and when you come back somewhere you
have been, use that to pull out the drift.

![SLAM's loop closure: drive a loop and the errors add up; recognise the start; the pose graph pulls the loop true](img/teach/slam-loop.svg)

**How it works**

1. **Odometry:** line up each scan with the last few (ICP). Each pose is a dot.
2. **The pose graph:** the dots, joined by lines: "pose 7 is 1.2 m ahead of pose 6".
3. **Loop closure:** the car is back at the start. The scans match: "pose 25 is at pose 0".
   That adds one more line.
4. **Optimise:** bend every line a little, so all of them agree as well as they can. The
   drift spreads out and the loop closes.
5. **Build the map** from every scan at its corrected pose.

| Good at | Bad at |
|---|---|
| maps of real places, from our own drives; about ten times sharper than maps from the EKF's poses | loop closure needs features (trees, kerbs); plain walls give few; a false loop closure bends the whole map |

**In our car:** `pixi run map-drive` (KISS-SLAM, offline, on a laptop), **in use** as a
tool. In Ravensim its map was **2.3 cm** off the truth, against 27-33 cm from the EKF's
poses. See [Maps from drives](maps-from-drives.md).

### 3.7 KISS-ICP and KISS-SLAM

**The idea:** "Keep It Small and Simple": ICP done carefully, scan after scan, with few
settings to tune.

| | KISS-ICP | KISS-SLAM |
|---|---|---|
| What | lidar odometry: "how far did I move?" | KISS-ICP + loop closure + a pose graph |
| Map needed? | no | makes one |
| Drift | slow (0.04 m per 100 m on Gazebo's lot) | pulled out by loop closures |
| Ours | `kiss_ekf`, **challenger** | `map-drive`, **in use** offline |

From: I. Vizzo et al., RA-L 2023; T. Guadagnino et al., IROS 2025 (both PRBonn, MIT).

### 3.8 Place recognition: "have I been here before?"

**The idea:** turn one scan into a short **fingerprint**, so two visits to one place can
be matched quickly, even after a long drift.

Squash each scan into a small picture or vector, and compare it with every place seen so
far: a close match is a loop closure for SLAM, or a restart for NDT when lost.

**Scan Context** (G. Kim, A. Kim, IROS 2018: rings and wedges round the car, the highest
point in each) and **OverlapNet** (X. Chen et al., RSS 2020: a network that guesses how much
two scans overlap). Good at: finding the place after big drift. Bad at: places that look alike (the same
weakness as NDT). **In our car:** **studied** ([survey](stack-survey.md#studied-only-localization)).

### 3.9 Learned MCL

**The idea:** keep AMCL's particles, but let a **neural network** judge how well a scan
fits each guess.

**IR-MCL** (PRBonn, 2023: no licence stated, so the idea only) and transformer MCL:
**studied**. Our AMCL's scan model is a swappable part, so one can be tried later
([what we decided](history/decisions-2026-11-19.md#learned-localization-studied-not-built)).

## 4. Perception: "what's around me?"

The full story: [Perception](perception.md), [Learn: lidar](learn-lidar.md), [Kerbs](kerbs.md).

```text
 lidar points ─▶ remove the ground ─▶ cubes (voxels) ─▶ groups (clusters) ─▶ tracked things
 camera picture ─▶ detector (boxes + names) ──────────────────────▲ names them (fusion)
 camera picture ─▶ lane finder ─▶ the lane's lines
```

### 4.1 Ground removal, voxels and clustering

**The idea:** throw away the road, chop what's left into cubes, and group touching cubes
into things.

**How it works:** fit the road's surface near the car and remove it; cut the rest into
small cubes (**voxels**, ours 0.25 m); join full cubes that touch: each group is one thing.
**DBSCAN** does the same for scattered points.

| Good at | Bad at |
|---|---|
| finds anything solid, trained on nothing; exact distances | doesn't know **what** a thing is; two things touching become one; kerbs hide near the ground |

**In our car:** `aav_voxels` (cubes), the kerb step finder (**default**), radar DBSCAN
(**in use**). Ground finding was learned from Patchwork++ (S. Lee et al., IROS 2022).
Numbers: [survey](stack-survey.md#4-perception-what-is-around-me).

### 4.2 Object detection: YOLO and DETR

**The idea:** a neural network looks at a picture and draws a box round each thing it
knows, with a name: "person, 92 %".

**How it works:** the picture goes into a network trained on many labelled pictures.
**YOLO** ("You Only Look Once") predicts boxes on a grid in one pass, then removes
duplicates; **DETR** (DEtection TRansformer) predicts a short list of boxes directly.
**RF-DETR** is a fast, small DETR.

| Good at | Bad at |
|---|---|
| names things: person, car, stop sign; cheap cameras | needs training data; misses what it never saw; guesses distance badly from one picture |

**In our car:** RF-DETR Nano, **default**: saw the stop sign from 20 m, YOLO11n from
10 m. YOLO: **challenger**.

From: J. Redmon et al., CVPR 2016 (YOLO); N. Carion et al., ECCV 2020 (DETR); RF-DETR (Roboflow).

### 4.3 Tracking: Kalman per thing, and SORT

**The idea:** give each thing an id, and guess where it goes next, so one frame's person
is the next frame's same person.

**How it works:** each thing has its own small **Kalman filter** (position and speed).
Predict each one into the next frame, match the new detections to the predictions, update
the matched ones, start new tracks, drop old ones. **SORT** is exactly this, with boxes
matched by overlap (A. Bewley et al., ICIP 2016).

| Good at | Bad at |
|---|---|
| speeds and ids: "that person is walking left"; simple and cheap | two people crossing can swap ids; one motion model for everything |

**In our car:** the things tracker (`aav_things_rs`), **default**, after AB3DMOT
(X. Weng et al., IROS 2020).

### 4.4 Lane finding

**The idea:** find the painted lines in the picture and fit a curve to each.

Warp the picture as if seen from above, keep the white and yellow pixels, follow each
line up the picture in sliding windows, and fit a curve to each.

| Good at | Bad at |
|---|---|
| no training; fast | worn paint, snow, shadows, glare |

**In our car:** `aav_lane_finder_rs`, **default**. The lane pose uses it to cut the
sideways error.

### 4.5 Camera-lidar fusion

**The idea:** the **lidar says where**, the **camera says what**.

Project each lidar thing's box into the calibrated camera's picture; where it overlaps a
detector box, the thing takes that name.

Good at: exact distances with names. Bad at: needs exact calibration; one sensor late.
**In our car:** in the things tracker, after Autoware's `roi_cluster_fusion` idea,
**default**. Learned all-in-one fusion (BEVFusion): **studied**.

## 5. Maps: what the car remembers

| Map | What each piece holds | Made by | Used by |
|---|---|---|---|
| **Occupancy grid** | a square: free, full or unknown | SLAM, or drawn | AMCL, planners |
| **NDT map** | a cube's blob | SLAM from drives | NDT |
| **Lane map** (Lanelet2) | lanes, their edges, neighbours, stop lines | drawn or imported | the lane path, the lane pose |
| **Street map** | roads and names | OpenStreetMap | routes |
| **Costmap** | a square's cost, 0 to 254 | the sensors, live | the planners, MPPI |

More: [Maps and position](maps-and-position.md), [Costmaps](costmaps.md).

### 5.1 Occupancy grids

**The idea:** chop the ground into squares (our AMCL's map: 5 cm) and mark each free,
full or unknown. Each lidar beam marks the squares it passed through as free and the one
it hit as full. Good at: simple, fast to search. Bad at: flat (no height); big for big places.

### 5.2 NDT maps

The blobs of 3.4, saved. Small and smooth. Ours are built by KISS-SLAM from our own
drives ([Maps from drives](maps-from-drives.md)).

### 5.3 Lane maps: Lanelet2

**The idea:** the road as small lane pieces (**lanelets**), each with a left edge, a
right edge, the pieces it leads to, and its rules (one way, a stop line).

Good at: planning by lanes, like a driver. Bad at: someone must draw it.
**In our car:** our own Rust reader (`lanelet-map`); `path:=lane_lanelet2`, **challenger**.
From: F. Poggenhans et al., ITSC 2018.

### 5.4 Costmaps: layers and inflation

**The idea:** a grid where each square's number says **how bad it is to drive there**.

![A costmap: lethal squares where things are, an orange ring the car would touch, and inflation fading away; and the cost against distance](img/teach/costmap.svg)

**How it works**

1. **Layers**, each drawing into the grid:
   - the **static** layer: the saved map's walls;
   - the **obstacle** layer: what the lidar sees now;
   - our extra layers: kerbs, lanes.
2. **Lethal** (254): something is there.
3. **Inscribed** (253): the car's centre here means its body touches it.
4. **Inflation:** the cost fades with distance: "close is risky, far is fine". So paths
   keep a margin.
5. The planners and MPPI add up the costs along each path and pick low ones.

| Good at | Bad at |
|---|---|
| any sensor can draw into it; the margin comes for free | a grid: a lane is only what the layers draw; too much inflation closes narrow gaps |

**In our car:** `aav_costmap` (Rust, from Nav2), **default**, in 64 m chunks.
Numbers: [survey](stack-survey.md#5-planning-which-way-and-how-fast).

### 5.5 Map chunks

**The idea:** keep only the map near the car in memory, in tiles (ours: 64 m), and load
the next ones as it drives. Good at: big maps on a small computer (memory 474 → 145 MB).
Bad at: a seam between tiles must match. From: Autoware's map loading idea.

### 5.6 Removing moving things across several drives

**The idea:** a parked car or a walker is in **one** drive, not in all. Keep only what
every drive saw.

![Merging two drives: a parked car in drive 1, a person in drive 2; the merged map keeps only what both saw](img/teach/multi-drive.svg)

**How it works:** drive the same route on different days, build a map from each (SLAM),
line them up (ICP), and keep what every pass saw; occupancy across passes also counts where
a beam passed **through** a cell. A person checks the result in the map editor.

| Good at | Bad at |
|---|---|
| no network needed; parked cars and walkers drop out | a car parked in the same spot every time stays |

**In our car:** `pixi run map-area` (and `map-drive --merge`), **in use** offline
([Maps from drives](maps-from-drives.md#many-drives-of-one-area)). Learned methods (MapMOS,
PRBonn): **studied**.

## 6. Planning

### 6.1 Route planning: which streets?

The road network is a **graph**: crossings are dots, roads are lines, each line has a
cost (length, or time).

#### Dijkstra and A\*

**The idea:** grow outwards from the start, always from the cheapest place found so far,
until you reach the goal. **A\*** adds a guess of the distance left, so it leans toward
the goal and looks at far fewer places.

![Dijkstra spreads evenly and looks at 315 squares; A* leans toward the goal and looks at 145, with a path of the same length](img/teach/astar.svg)

**How it works:** keep a list, starting with the start at cost 0. Take the place with the
lowest **score** (Dijkstra: the cost so far; A\*: the cost so far + the straight-line
distance left), note any neighbour this way reaches more cheaply, and repeat until the goal
comes out. Walk back from the goal to read the path.

| Good at | Bad at |
|---|---|
| always finds the shortest way; A\*: fast, if the guess never overestimates | a grid ignores the car's turning circle; big maps need many squares |

The same search works on a road graph (route), on a grid (path), and on car moves
(Hybrid-A\*, the lattice).

**In our car:** Dijkstra on the campus road graph (`aav_routes`), **in use**. From:
E. W. Dijkstra, 1959; P. Hart, N. Nilsson, B. Raphael, 1968.

#### OpenStreetMap and Valhalla

| | What |
|---|---|
| **OpenStreetMap** | the world's free street map, drawn by volunteers (ODbL) |
| **Valhalla** | a router: A\* style search on OpenStreetMap's roads, offline |

Ask "drive to Lansdowne", get waypoints every 10-30 m. Good at: real streets, offline.
Bad at: streets, not lanes. **In our car:** Valhalla, **in use**, on request
([Routes](routes.md)).

### 6.2 Path planning: a line the car can drive

A car can't turn on the spot. Our tightest turn is about **2.9 m** radius
(wheelbase 1.56 m, steering at most 0.5 rad). A path planner must respect that.

#### A\* on a grid

As in 6.1, on the costmap's squares. Good at: fast, simple. Bad at: **ignores the
turning circle** (it planned a U-turn as a straight line back). **In our car:** retired
(Nav2's Smac 2D, NavFn and Theta\*, until 17 Nov).

#### Hybrid-A\*

**The idea:** A\*, but each step is a **real car move** (full left, straight, full right),
so every path can be driven.

![Hybrid-A*: from the start, three car moves at each step; faint arcs are every move tried, orange is the path found to the goal](img/teach/hybrid-astar.svg)

**How it works:** from each pose try three short arcs (full left, straight, full right;
and in reverse, if allowed), drop those that hit something, score each end as A\* does, and
keep one pose per small cell and heading. Near the goal, try a **Reeds-Shepp** curve
straight to it (below); if it's free, done.

| Good at | Bad at |
|---|---|
| smooth paths in open space, parking lots; reversing | slower than a grid; knows no lanes: on roads it took the wrong side (74 % over the centre line) |

**In our car:** `path:=hybrid_rs` (ported from Nav2's Smac Hybrid), **challenger**.
From: D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, IJRR 2010.

#### State lattices

**The idea:** work out a **list of car moves** once, each ending on a grid dot and
heading, then join them with A\*.

![A state lattice: a ready-made list of car moves from one pose, and A* joining them dot to dot round a box](img/teach/lattice.svg)

**How it works:** **offline**, for each heading (ours: 16), make short drivable moves that
end exactly on a grid dot and heading (straight, gentle, sharp, reverse); **online**, A\*
joins them round the costmap's obstacles, and a smoother rounds off the joins.

| Good at | Bad at |
|---|---|
| fast (3-5 ms a plan in ours); every path drivable, reversing too | only as good as its list of moves; knows no lanes on its own |

**In our car:** `aav_planner`, `path:=lattice_rs`, **car champion**; the default joins
it to the lane's centre. Our moves: [Controllers](controllers.md).
From: M. Pivtoraiko, R. Knepper, A. Kelly, J. Field Robotics 2009.

#### RRT and RRT\*

**The idea:** grow a tree of random steps from the start until a branch reaches the goal.

![RRT: a tree of random steps grows from the start, round two walls, until a branch reaches the goal](img/teach/rrt.svg)

Pick a random spot, step a little toward it from the tree's nearest point, keep the step
if it is free, and repeat until a branch nears the goal. **RRT\*** also rewires nearby
branches when a shorter way appears.

| Good at | Bad at |
|---|---|
| big, many-dimension spaces (robot arms); no grid needed | wiggly paths that need smoothing; random: a different path each time |

**In our car:** not built; on roads a lattice suits better. From: S. M. LaValle, 1998
(RRT); S. Karaman, E. Frazzoli, IJRR 2011 (RRT\*).

#### Dubins and Reeds-Shepp curves

**The idea:** the shortest way between two poses for a car with a fixed turning circle
is always a few simple pieces: **turn, straight, turn**.

| | Dubins (1957) | Reeds-Shepp (1990) |
|---|---|---|
| Moves | forward only | forward **and** reverse |
| Pieces | 3: such as left-straight-left | up to 5, with cusps (stop, change direction) |
| Used for | joining poses quickly | finishing Hybrid-A\*, parking |

Good at: exact and instant. Bad at: ignore obstacles (check them after); the curvature
jumps where pieces meet. **In our car:** inside Hybrid-A\*.

#### Smoothing

**The idea:** a searched path is jagged; bend it gently, keeping clear of obstacles and
within the steering's limits.

Ways: move each point toward its neighbours and away from obstacles (ours, after Nav2's);
**clothoids**, curvature that ramps, not jumps (our smooth lattice moves; T. Fraichard,
A. Scheuer, 2004); an optimisation along the lane (Apollo's piecewise-jerk: our `lane_jerk`).

### 6.3 Motion planning and control: the next few seconds

These run 20 times a second. They take the path and decide **the steering and the speed
now**.

#### Pure Pursuit

**The idea:** pick a point on the path a little ahead, and steer the circle arc that
reaches it.

![Pure Pursuit: a lookahead circle round the rear axle meets the path at the point ahead; the car steers the arc to it](img/teach/pure-pursuit.svg)

**How it works:** where a circle of radius **lookahead** (2-3 m) round the rear axle
meets the path is the **point ahead**; with α the angle to it from the car's heading,
steer δ = atan(2 × wheelbase × sin α ÷ lookahead). Again next tick.

| Good at | Bad at |
|---|---|
| very simple, very stable; easy to explain | cuts corners; a short lookahead wobbles, a long one cuts more; knows nothing of obstacles or the car's lag |

**In our car:** **in use** in drive-to-point (A to B); as a path follower, retired 26 Nov.
From: R. C. Coulter, CMU, 1992.

#### Stanley

**The idea:** steer by the heading error, plus a correction for the sideways error at the
front axle that is strong at low speed and gentle at high speed.

δ = heading error + atan(k × sideways error ÷ speed).

Good at: close tracking, no lookahead to tune. Bad at: noisy at very low speed; forward only.
**In our car:** retired 26 Nov. From: S. Thrun et al., J. Field Robotics 2006 (the DARPA
Grand Challenge winner).

#### PID

**The idea:** push in proportion to the error (**P**), to the error that has built up
(**I**), and to how fast the error changes (**D**).

By feel: P "I'm 0.5 m/s too slow: press harder"; I "I've been slow for a while: press
harder still" (beats a hill); D "I'm catching up fast: ease off" (stops overshoot).
Good at: everywhere, cheap, no model. Bad at: no look ahead; tuning by hand.
**In our car:** the speed loop (PI), the steering motor's own PID.
[Learn: control](learn-control.md#2-pid-by-feel) teaches it with our numbers.

#### MPC: Model Predictive Control

**The idea:** with a model of the car, plan the best steering for the next few seconds,
**send only the first step**, then plan again.

![MPC: the plan over a 2.4 s horizon, step by step, toward the path; only the first step is sent, then the window slides on](img/teach/mpc.svg)

**How it works:** predict the car over the next N steps (the **horizon**) with its
model, solve a small optimisation (a **QP**: stay close to the path, steer gently, respect
the limits), send only the **first** step, and slide the window on next tick (**receding
horizon**).

| Good at | Bad at |
|---|---|
| closest to the path; knows the limits and the lag; plans ahead for bends | needs a good model; a QP every tick |

**In our car:** **the one MPC**, `mpc_lag_rs` (3 Dec), **challenger**: it plans the steering
and the speed through the car's lags, smooths its line, keeps off things by barriers, and
reverses. It follows closer than MPPI, but swayed more ([The league](league.md)).

#### MPPI: Model Predictive Path Integral

**The idea:** try **thousands of random futures** through a model of the car, score each,
and send the **weighted average** of the good ones.

![MPPI: hundreds of sampled futures coloured by cost, darker cheaper; their weighted average follows the path round something in the way](img/teach/mppi.svg)

**How it works**

1. Start from last tick's plan of steering and speed.
2. Add random wobbles to it: thousands of slightly different plans (ours: 2000, 2.8 s long).
3. Run each through the car's model, lag included: a possible future.
4. **Score** each: far from the path, near obstacles on the costmap, jerky steering = costly.
5. **Weigh:** cheap futures count a lot, costly ones almost nothing.
6. The **weighted average** is the new plan. Send its first step; repeat.

| Good at | Bad at |
|---|---|
| avoids obstacles and reverses, with no special case; any cost, any model, no derivatives | heavy: thousands of futures each tick; many settings; random, so a little noisy |

**In our car:** `aav_mppi_lag` (ported from Nav2, with our lag model): **default**. Every leg of every tour in the league; it predicts
the car 70 times better with the lag. Numbers:
[survey](stack-survey.md#5-planning-which-way-and-how-fast), [MPPI with lag](mppi-lag.md).
From: G. Williams, A. Aldrich, E. Theodorou, J. Guidance, Control, and Dynamics 2017.

#### The diffusion planner (learned)

**The idea:** a small network, trained on our planners' paths, **draws** paths from noise;
a guard checks every one before use.

**How it works:** trained on thousands of our lattice's and Hybrid-A\*'s paths, it
turns random noise, step by step, into 16 paths at once (ours uses **flow matching**, a
faster cousin of diffusion). Each must pass the guard's eight checks (no collision, never
tighter than full lock...); the cheapest that passes is used, else the lattice's.

| Good at | Bad at |
|---|---|
| quick tours (171-175 s against 180-185 s, 8 Nov); learns what is hard to write as rules | copies its teachers: at best it equals them; needs a GPU on the car |

**In our car:** `planner:=diffusion`, **challenger**, a **path** planner, not a rival to
MPPI ([what we decided](history/decisions-2026-11-19.md#mppi-and-diffusion-are-not-rivals)).

#### Which follower, at a glance

| | Pure Pursuit | Stanley | MPC | MPPI |
|---|---|---|---|---|
| Needs a car model | no | no | yes | yes |
| Avoids obstacles itself | no | no | yes (barriers) | **yes** (the costmap) |
| Reverses | no | no | yes | **yes** |
| CPU | tiny | tiny | small | big |
| Ours | A to B only | retired | **challenger** | **default** |

## 7. Behaviour: deciding what to do

Ben, 19 Nov: "Behaviour might be good too."

The planners answer "**how** do I get there?". Behaviour answers "**what** should I do
now?": keep going, slow for a stop sign, wait for a person, go again.

Each idea below, and which we use: [at a glance](#behaviour-at-a-glance).

### 7.1 Where behaviour sits

**The idea:** behaviour sits **between the route and the motion planner**. The route says
which streets; behaviour looks at what perception sees (people, cars, signs, stop lines)
and picks **what to do** (follow, slow, stop, yield, wait, go); it hands the motion planner
a stop point or a speed limit for the next seconds.

![Where behaviour sits: route, behaviour, motion planner, control; in our car, the path, then behaviour writes the road ahead, and ego holds every follower under it](img/teach/behaviour-place.svg)

**In our car** the path planner draws `/plan` first; the behaviour planner reads it and
writes **the road ahead** (`/world/road_ahead`): the plan's next 40 m, its stops and its
speed limits, and (since 3 Dec, the default) **the trajectory**, the speed planned along
it. Ego holds every follower under it. **It caps the speed; it never steers.**

### 7.2 Finite state machines

**The idea:** a short list of **states** (modes), and the **events** that move the car from
one to the next.

**How it works:** write down the states (DRIVE, APPROACH, STOPPED, WAIT, GO), what the car
does in each (its speed cap), and the events that leave each one ("stop sign ahead":
APPROACH). Each tick, take the first event that is true. Every path through the machine is
on paper. Ours: [7.10](#710-our-behaviour-planner-aav_behaviour_rs).

| Good at | Bad at |
|---|---|
| simple; every state and arrow can be tested and shown on a screen | grows messy with many rules: every new rule touches many states |

**In our car:** the behaviour planner (`aav_behaviour_rs`) and the navigator
(`aav_navigator`: plan, follow, replan, recover), both **default**. The DARPA Urban
Challenge cars (2007) drove on state machines too.

### 7.3 Hierarchical state machines

**The idea:** states **inside** states, so a big mode (ON THE ROAD) holds small ones
(FOLLOW LANE, STOP AT LINE), and a rule written once on the big one ("e-stop: SAFE STOP")
holds for all of them (statecharts, D. Harel, 1987).

```text
 ┌ ON THE ROAD ───────────────────────────────┐        ┌ PARKING ──────────┐
 │  FOLLOW LANE ─▶ APPROACH LINE ─▶ STOP ─▶ GO │ ─────▶ │  FIND ─▶ PARK     │
 └──────────────── e-stop: from any inner state ─▶ SAFE STOP ◀──────────────┘
```

Good at: far fewer arrows; each level tested alone. Bad at: deep nests hide where the car
really is. **In our car:** **studied**. Ours is flat, but each state carries a **reason**
(`APPROACH(obstacle)`), and "from any state" rules sit above it.

### 7.4 Behaviour trees

**The idea:** a tree of small tasks, **ticked** from the top many times a second; each
returns *success*, *failure* or *running*.

![A behaviour tree: Nav2's navigate-to-pose tree as we ran it for a car: a recovery node over plan-and-follow and the fixes; plan at most once a second, keep a good path; fixes in turn: clear costmaps, wait 5 s, back up 1 m](img/teach/behaviour-tree.svg)

**How it works:** **leaves** do the work (an action, "ComputePathToPose", or a condition,
"is the path still valid?"); a **sequence** (→) runs its children until one fails; a
**fallback** (?) until one succeeds; **decorators** wrap one child ("at most once a
second", "retry 6 times"). Each tick walks down from the root to what is running.

| Good at | Bad at |
|---|---|
| big behaviours from small, reusable parts; easy to add a fix | "what state is it in?" has no one answer |

**In our car:** **retired** with Nav2 (17 Nov, [as it was](history/nav2-as-it-was.md)). Our
navigator is one state machine that does the same steps; its table sets them beside the
trees' ([our navigator](own-navigator.md#what-it-does)). From: Nav2 (Apache-2.0), BehaviorTree.CPP.

### 7.5 Rule-based traffic logic

**The idea:** each traffic rule is its own small module. Each one adds a **stop point** or
a **speed limit** to the path ahead; the **strictest wins**; when a rule is satisfied
(stood 2 s, the crosswalk is clear), it lets go.

| Rule | What it asks |
|---|---|
| **Stop line, stop sign** | stop with the bumper at the line, stand, then go |
| **Crosswalk** | slow; stop if a person is on it or walking to it |
| **Right of way** | at a junction, who came first, or who is on the main road, goes first |
| **Traffic light** | stop on red or amber if there's room; go on green |

**The big stacks:** **Apollo** (Apache-2.0) has **scenarios** (lane follow, stop sign,
pull over...), each in **stages** (approach, stop, creep, cross). **Autoware**
(Apache-2.0) has a behaviour **path** planner (modules that change the line: lane change,
going round) and a behaviour **velocity** planner (modules that change the speed: stop line,
crosswalk, traffic light).

| Good at | Bad at |
|---|---|
| each rule tested alone; easy to say why the car stopped | a module per rule; rules that clash need an order |

**In our car:** stop signs, **in use** (a safety lock: the watcher holds the car 4 s at
4.7 m, then ignores signs 10 s); stop lines from the route's lane map (stand 2 s, then go),
**challenger**. Crosswalks, traffic lights and right of way: **not built**. Ours is
Autoware's shape in small: each rule adds a stop to the road ahead.

### 7.6 Speed planning round obstacles: approach, follow, stop

**The idea:** for each thing ahead, pick the **speed** that lets the car stop (or keep a
gap) in the room left: the stopping law's `v_cap(left)`. To **follow** a thing moving the
same way, keep a gap that grows with speed (for example the **IDM**, M. Treiber et al.,
2000). And **don't flip-flop**: slow down at once, speed up only once the thing has
**stayed gone** a while.

#### Hysteresis: why the hold

A person at the lane's edge drops **in and out** of the lane, tick by tick: without a hold
the car speeds up and slows again, over and over (one crossing flipped
`APPROACH > GO > DRIVE` four times, 15 Nov). Our fix: a **1 s `release_hold`**: an obstacle
must stay gone 1 s before APPROACH lets go. **Slowing is never held.**

![Hysteresis, a sketch: a person flickering in and out of the lane. Without the hold the cap goes APPROACH > GO > DRIVE four times; with release_hold 1 s it stays in APPROACH until the person has really gone](img/teach/behaviour-hysteresis.svg)

**In our car:** approach and stop with the stopping law, and the 1 s hold: **default**.
Following a moving car at a gap: **not built**; ours waits for anything moving
([How the car stops](stopping.md)).

### 7.7 Prediction-aware decisions: gaps and yielding

**The idea:** decide from where things **will be**: predict each thing a few seconds ahead
(simplest: it keeps its speed and heading) and the car along its path; if they meet, with
some slack, **yield**. At a junction, **gap acceptance**: go only if the gap before the next
car is longer than the time to cross, plus a margin.

| Good at | Bad at |
|---|---|
| sees a person walking in before they're in the lane; slows early | a prediction's error grows with time; people change their minds |

**In our car:** two straight-line predictions, **default** with the things (`things:=true`):

| Rule | What it does |
|---|---|
| **Walking into the lane** (`Crossing`) | a thing 0.2 m/s or more toward the lane counts if it is in the lane before the car gets there, plus 2 s, within 6 s |
| **Anything moving near** | a thing moving 0.3 m/s or more within 10 m, or on the road ahead within 3 s: WAIT (moving); go 1 s after it has gone (Ben, 16 Nov: "we should likely just stop") |

Gap acceptance at junctions: **not built**.

### 7.8 Decisions under uncertainty: POMDPs and games

**The idea:** the car can't see what others **intend**, so keep a **belief** (odds: "will
cross" 30 %, "will wait" 70 %), update it after each look (a Bayes filter), and take the
action (go, creep, wait) that is best over those odds. **Games:** other drivers react to
us too; a car that creeps forward can make the other yield (D. Sadigh et al., RSS 2016).

Good at: honest about what it doesn't know; the polite dance at a four-way stop. Bad at:
heavy, and the odds and rewards need data. **In our car:** **studied**. A POMDP:
L. P. Kaelbling, M. L. Littman, A. R. Cassandra, 1998.

### 7.9 Learned behaviour: imitation and reinforcement

**The idea:** **learn** the rules: copy good drivers (**imitation**: ALVINN, D. Pomerleau,
1989; ChauffeurNet, M. Bansal et al., RSS 2019; **DAgger**, S. Ross et al., 2011, for the
mistakes it never saw), or try in a simulator and learn from a **reward**
(**reinforcement**). The safety locks still stop the car whatever it decides.

Good at: rules that are hard to write down (a polite merge). Bad at: hard to explain; needs
much data; rewards are easy to get wrong. **In our car:** **studied only**. Our learned part
is a **path** planner (diffusion, 6.3), behind a guard; behaviour stays rules we can read.

### 7.10 Our behaviour planner (`aav_behaviour_rs`)

**The idea:** six states and one stopping law: know **why** the car should slow, and put a
**speed cap** and a **stop** in the road ahead. It **can't stop the car** itself: a lock,
ego at the road ahead's end, or the navigator's goal check makes every final stop.

![Our behaviour planner's six states: DRIVE, APPROACH, STOPPED, WAIT, GO, ASK, and what moves between them](img/teach/behaviour-states.svg)

| State | Its cap | Enters when |
|---|---|---|
| **DRIVE** | no cap | the start; GO reaches the top speed; the sign passed; the goal ended |
| **APPROACH** | `v_cap(left)`, never below 0.3 m/s, falling no faster than 2 m/s² | a stop **binds** |
| **STOPPED** | the floor | its own lock is on and the car stands |
| **WAIT** | the floor | any lock on with the car standing; the e-stop; something moving near |
| **GO** | rises at 0.5 m/s² | no lock left; or what APPROACH slowed for has gone (an obstacle: for 1 s) |
| **ASK** | the floor; a person is told | the fence says NEAR; a lock over 30 s; the goal aborted |

It stops for a `sign`, an `obstacle`, something `moving`, a `stop_line`, the `fence` and the
`goal`; the stop with the **lowest** cap binds. **The stopping law**
(`stop_law.py`, Rust `stop_law.rs`):

```text
   v_cap(d) = a·( √(τ² + 2d/a) − τ )      the fastest speed that can still stop in d metres
   a = 1.0 m/s² (planned braking)   τ = 1.47 s (every delay, plus easing in the brake)
```

| Distance left | 0.5 m | 1 m | 2 m | 5 m | 10 m |
|---|---|---|---|---|---|
| `v_cap` | 0.31 m/s | 0.57 m/s | 1.01 m/s | 2.02 m/s | 3.24 m/s |

Every number is a **guess** until the car tests. **Why it caps and doesn't steer:** a parked
thing is the **path planner's** to go round; behaviour only waits for what **moves**. The cap
**only ever slows** the car, and never clears a lock.

| Good at | Bad at |
|---|---|
| one law for every planned stop; the reason is on screen; the locks still make every final stop | holds for anyone walking within 10 m; no traffic lights, crosswalks or right of way yet; not yet on the car |

**In our car:** **default** in `stack:=ours`; the car champion: off. Every state, stop and
setting: [its README](../ros/drivers/aav_behaviour_rs/README.md),
[How the car stops](stopping.md#2-the-behaviour-planner); numbers:
[survey](stack-survey.md#the-behaviour-planner-and-the-stopping-law-aav_behaviour_rs).

### Behaviour, at a glance

| Idea | Decides by | Ours |
|---|---|---|
| Finite state machine | the current state's events | **default** (behaviour planner, navigator) |
| Hierarchical state machine | states inside states | studied |
| Behaviour tree | ticking small tasks | **retired** (Nav2's `bt_navigator`) |
| Traffic-rule modules | one module per rule, lowest stop wins | stop signs **in use** (a lock); stop lines **challenger** |
| Speed round obstacles, with a hold | the stopping law; hysteresis | **default** |
| Prediction-aware | where things will be | **default** (crossing, moving near) |
| POMDP, games | odds over intentions | studied |
| Imitation, reinforcement | learned from data | studied |

## 8. Control and the car

The full story: [Learn: control](learn-control.md), [Car model](car-model.md),
[The car as a linear model](vehicle-model.md), [Learn: state space](learn-state-space.md).

![Where each loop closes on our car: the path at 20 Hz, the speed loop, the steering motor](img/control-loops.svg)

### 8.1 Ackermann steering

**The idea:** in a turn, the inner front wheel turns more than the outer one, so both
roll round the same centre, on the line of the rear axle. The steering linkage does this
by itself; our software sends **one** angle. [Learn: control](learn-control.md#4-ackermann-and-the-bicycle-model)
has the picture and our numbers.

### 8.2 The bicycle model

**The idea:** merge the two front wheels into one in the middle, and the two rear wheels
likewise. Then:

```text
 turn rate  ω = v × tan(δ) ÷ L          steering  δ = atan(L × ω ÷ v)
```

v = speed, δ = steering angle, L = wheelbase (1.56 m, `vehicle.yaml`). Good at: right at
our low speeds. Bad at: no tyre slip (fine below a few m/s). **In our car:** ego
(`aav_ego_rs`), **in use**, and inside MPPI, MPC and Ravensim.

### 8.3 Transfer functions: dead time plus a lag

**The idea:** each actuator is modelled as **wait, then ease toward the command**.

```text
 command ─▶ dead time (nothing happens) ─▶ first-order lag (eases in) ─▶ what the car does
            e.g. 0.1 s                      time constant T: 63 % there after T
```

Fit both numbers to a recorded step ("throttle to 30 %"): every planner that knows them
predicts the car better. **In our car:** the shared car model (Python and Rust);
`car-test --hallway` measures them, with error bars. **Untested on the car**: the numbers
in `vehicle.yaml` are guesses until then
([testing plan, phase B](testing-plan.md#phase-b-the-transfer-functions-in-the-hallway)).

### 8.4 Feed-forward plus PID

**The idea:** **feed-forward** gives the push you expect to need, from the car's model
("this speed on the flat needs this much throttle"); a **PI** on the speed error fixes
what's left; a negative sum becomes brake. Good at: fast and calm. Bad at: a wrong model
makes the PI work harder. **In our car:** the speed loop, **default**; it overshoots
10-16 % today ([survey](stack-survey.md#6-control-and-the-car)).

### 8.5 Braking with a heavier load

**The idea:** the same brake slows a heavier car less (a = F ÷ m). Measure the slowing,
compare it with the **empty** car's (the brake's **effectiveness**), and brake harder by
1 ÷ effectiveness, never above the safe limit; remember it from stop to stop. With 150 kg
aboard our 181 kg car brakes at 55 % of its empty strength; in the simulator this cut a
0.87 m overrun to 0.21 m, then 0.05 m. **In our car:** the adaptive brake, a switch
([How the car stops](stopping.md#4-a-heavier-car-the-adaptive-brake)).

### 8.6 The look-ahead: where the car will actually go

**The idea:** run the car model a couple of seconds ahead, from how the car is **now**
(its speed, where the steering and pedals are), holding what is being asked: through the
speed loop, the dead times and lags (8.3), the steering motor and the bicycle model (8.2).
A pose every 0.1 s for 2 s. The general name: a **predicted trajectory** (a rollout).

![The squiggly line in the developer window: the bold line is the look-ahead](img/dev-window-squiggly.png)

Good at: shows the lag before it matters; shorter when braking, longer when speeding up,
like a Tesla's squiggly line. Bad at: only as right as the car model's guesses. **In our
car:** ego's look-ahead, `/ego/trace` (`aav_ego_rs`, **default**), drawn by the HUD and the
developer window ([the squiggly line](hud.md#the-squiggly-line-ahead)).

## 9. Safety: the locks under everything

**The idea:** no planner is trusted alone. Simple, separate checks can always stop the car.

| Lock | The idea | Ours |
|---|---|---|
| **Watchdog** | if a sensor or a command goes quiet, frozen or wild: stop | the sensor watchdog; ego's 0.3 s timeout; the firmware's 100 ms |
| **E-stop** | a person, a button or a program stops everything, at once | the joystick deadman, `/safety/estop`, the hardware stop |
| **Geofence** | a fence on the map: stop before the stopping path reaches it | `geofence`: stops every program, never a person |
| **Stop zone** | anything in the box just ahead: stop | `aav_stop_zone` (from Nav2's collision monitor) |
| **Simplex fallback** | a clever controller runs, but a simple, proven one takes over if it misbehaves | the diffusion planner's guard falls back to the lattice; the locks override every driver |

All **in use**; never swapped (`CLAUDE.md`). Layer by layer: [The safety case](safety-case.md),
[survey](stack-survey.md#7-safety-the-locks-that-are-never-swapped).

## 10. End-to-end learning: one big network

**The idea:** skip the separate parts; train one large network from **pictures to steering**,
on huge amounts of human driving.

Examples: **UniAD** (Y. Hu et al., CVPR 2023: perceive, predict and plan trained together),
**world models** (Wayve's GAIA-1: a network that imagines the next seconds of video),
**Tesla** (FSD v12 on: cameras only, trained on its fleet), **Wayve** (end-to-end on city
streets).

### Why we stay modular

| | Modular (us) | End-to-end |
|---|---|---|
| Testing | each part alone, scored the same way | the whole car at once |
| Explaining a mistake | look at the part | hard |
| Data needed | little | fleets of cars, many GPUs |
| Safety rules | written down, never swapped | learned |

Ben, 4 Nov: "we can't use end to end like tesla because we are a school project". We use
learning in parts, behind a guard (the detector, the diffusion planner).
More: [survey](stack-survey.md#two-schools).

## Where to go next

| To | Read |
|---|---|
| see our scores for each algorithm | [The stack, surveyed](stack-survey.md) |
| see how the parts join up | [How it fits](how-it-fits.md) |
| learn one area slowly | [Learn: localization](learn-localization.md), [Learn: lidar](learn-lidar.md), [Learn: control](learn-control.md), [Learn: navigation](learn-navigation.md) |
| know where each idea came from | [Acknowledgements](acknowledgements.md) |

The pictures on this page are drawn by `tools/teach_figures.py`, from small made-up
worlds: `pixi run python3 tools/teach_figures.py` rebuilds them.
