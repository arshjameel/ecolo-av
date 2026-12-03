# The car as a linear model: the log

Dated records moved out of [vehicle-model.md](../vehicle-model.md) on 3 Dec, word for word:
Gazebo's car against the model, before Gazebo went on 16 Nov ([as it was](gazebo-as-it-was.md)).

## Moved from vehicle-model.md on 3 Dec

### 6. Gazebo's car against the model (a record: Gazebo went on 16 Nov)

Gazebo's car runs our car model (`aav_description` `car_model.py`, [One car model](../car-model.md), the same
numbers), then Gazebo's own Ackermann plugin:

| | Speed | Steering |
|---|---|---|
| the actuator model | `vehicle.yaml`'s lags, a_max, drag | rate limit, then `steer_lag` |
| Gazebo's plugin, after it | `max_acceleration` ±10 m/s²: no extra lag to speak of | each joint turns at `steer_p_gain` × error: **one more lag, 1/`steer_p_gain`** |
| the actuator tests in Gazebo (15 Oct) | give back 1.496 m/s², 0.100 s, 0.100 /s | give back 0.817 rad/s, 0.105 s: they read the model's angle, not Gazebo's wheels |

#### Measured, and fixed (TODO 52c, 24-25 Oct)

How: `actuator-test steer-rate --sim` drives the steps (centre → full lock → centre, each
way) in the empty world, headless, on a ROS domain of its own, while
`tools/gazebo_steering.py` (deleted with Gazebo) recorded Gazebo's two steering joints (`/joint_states`, made into
the centre wheel's angle) and the model's angle (`/vehicle/steering`), and fits the lag
between them (`analysis.fit_follower`).

| Gazebo's settings | Lag behind the model | Left over (rms) | Runs |
|---|---|---|---|
| `steer_p_gain` 10 (before) | **0.111 s** | 0.5 mrad | 2 |
| gain 50, joint speed limit 1.0 rad/s | 0.164 s | 19 mrad: not a lag | 1 |
| gain 100 or 200, joint speed limit 1.0 | 0.07 s | 3 mrad: not a lag | 2 |
| gain 50, joint speed limit 5.0 | 0.032 s | 0.4 mrad | 1 |
| **gain 100, joint speed limit 5.0 (now)** | **0.022 s** | 0.4-0.5 mrad | 2 (a third, on a busy Mac: 0.063 s) |
| gain 200, joint speed limit 5.0 | 0.017 s | 0.5 mrad | 1 |

What it showed:

| Found | Why | Fix |
|---|---|---|
| A higher gain alone made it worse | the URDF's steering joints had a 1.0 rad/s speed limit, which Gazebo enforces: its wheels then turned at only 0.63 rad/s, slower than the model's 0.8 | the limit 1.0 → 5.0 rad/s (`aav.urdf.xacro`), far over `steer_rate`, so the model limits, not Gazebo |
| The lag is 1/gain + 11-12 ms | the adapter sends the model's angle 50 times a second: holding each for 20 ms delays it by 10 ms on average, plus the messaging | `steer_p_gain` 10 → **100** (`aav.gazebo.xacro`) |
| A busy computer adds more | sim_adapter's ticks stall (up to 0.2 s of Gazebo's time) when other simulators run | none needed: run it twice |

**Why gain 100, not the other proposal** (take 0.1 s off the adapter's `steer_lag` and let
Gazebo's gain-10 lag be the linkage):

| | gain 100 (chosen) | the adapter's lag less 0.1 s |
|---|---|---|
| Off the model | 22 ms | 11 ms |
| `/vehicle/steering` | still the wheels' angle, within 0.5 mrad | the motor's, 0.1 s ahead of the wheels: the actuator tests in Gazebo would fit a lag of 0 |
| A new `steer_lag` from the car day | nothing to change | the xacro's gain must change with it |
| Gain 200 | would save 5 ms more, but the joint's catch-up after each 20 ms hold nears the 5 rad/s limit if `steer_rate` grows | |

Lateral phase margin (`pixi run python3 tools/vehicle_model.py`, typical delays):

| v (m/s) | The model | Gazebo before (+0.11 s) | Gazebo now (+20 ms) |
|---|---|---|---|
| 1 | 45° | 37° | 43° |
| 3 | 43° | 34° | 41° |

`tools/tests/test_vehicle_model_tool.py` keeps it so: Gazebo's extra lag (1/gain + the
hold) at most a quarter of `vehicle.yaml`'s `steer_lag`, and the joints' speed limit at least
4 × `steer_rate`. Next: the same step on the car (T2.7), for the sim-versus-real report.
Speed: the 15 Oct runs match (0 to 3 m/s in 6.2 s), except that Gazebo's car starts
rolling about 0.3 s late.

### In Gazebo (25 Oct)

`pixi run sim-check --speed-steps-only --speed-loop <profile>`: Gazebo's empty world,
headless, a scripted drive ramped at 1 m/s² and held 20 s at each speed; Gazebo's truth.
Three runs of each profile on Ben's Mac, beside two other helpers' simulators:

| Step | Today: peak (overshoot) | Today: within 5 % after | `smooth`: peak (overshoot) | `smooth`: within 5 % after |
|---|---|---|---|---|
| reverse 0.5 m/s | 0.579 (15.9 %) | 10.9 s | 0.500 (0 %) | 4.2 s |
| forward 1.0 m/s | 1.152 (15.2 %) | 11.0 s | 0.999 (0 %) | 4.7 s |
| forward 2.0 m/s | 2.202 (10.1 %) | 13.3 s | 1.999 (0 %) | 5.3 s |

- Runs 2 and 3 of today's gains gave the same numbers; so did all three of `smooth`. Run 1 of today's was spoiled by the Mac's load (late commands made
  sim_adapter brake: sim-check reports that, and drives the step again, up to 3 times).
- At 2 m/s today's loop passes the coast band (2.2), brakes, and the brake resets the
  integral: the car then sags to 1.76 m/s and takes 10 s to come back. `smooth` never
  gets there.
- "After" counts from the moment the car moves: ego, twist_mux and the adapter add about a
  second before that.
- **The spine in the loop** (`spine:=true`: spine_sim runs spine-core's Rust), one run
  each: today's peaks 0.579, 1.151 and 2.194, the same as the actuator model's port;
  `smooth` 0.500, 0.999 and 1.999.
- `pixi run sim-check --speed-loop smooth`, the road world with Nav2: all 10 checks pass.
