# The trajectory: where AND when. The road ahead's line with a planned speed, acceleration
# and time at each point (the trajectories design, step 1:
# docs/designs/2026-11-30_trajectories.md, 3.1). Published on /world/trajectory by the
# behaviour planner, with each road ahead and the same stamp (behaviour's `trajectory`
# parameter, off by default). Autoware's Trajectory as the idea.
#
#   car ● ─── a point every `spacing` m ───────────────────► ■ the first stop: the arrays
#   speed  0.4   0.7   1.0   1.0   0.6   0.3   0.0             end here; past it is never
#   accel  0.5   0.5   0     -0.8  -0.8  -0.8  0               reached
#   time   0     0.8   1.3   1.8   2.4   3.5   5.1  (s from header.stamp)
#
# The planned speed is never above the road ahead's speed_limit at the same point, nor
# above what the curve allows sideways (max_lateral_accel), and it changes no faster than
# max_acceleration and max_deceleration. One exception: a car already too fast for a limit
# slows at max_deceleration (it can't do better); the guards still hold it.
#
# Forward only for now: speed >= 0. A reversing car's trajectory starts at 0 m/s.
# The arrays have one length. Empty: no trajectory (no line, or no speed for the car).

std_msgs/Header header      # frame_id map; stamp: when it was made (the road ahead's stamp)

float32 spacing             # m between points (the road ahead's)
float32[] x                 # m, in header.frame_id; the first point is the car's foot on the line
float32[] y                 # m
float32[] heading           # rad, the line's direction at each point
float32[] speed             # m/s planned (>= 0, forward)
float32[] accel             # m/s^2 planned from this point to the next (+ speeding up); 0 at a stop
float32[] time              # s from header.stamp to reach the point; strictly rising while moving
float32[] curvature         # 1/m, + left: the heading's change between neighbouring points

string source               # who made it (behaviour)
