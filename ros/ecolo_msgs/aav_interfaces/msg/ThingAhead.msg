# Where a thing will be some seconds on: its constant-velocity Kalman filter run on with no
# new sightings, so the doubt grows with time. Part of Thing (aav_things_rs's ahead.rs;
# rung 7 of the test ladder). The likely place, not the worst case: the behaviour
# planner's stop for people takes a person's top speed instead (docs/stopping.md).

float32 t           # s on from Things' header.stamp
float32 x           # m, odom
float32 y           # m, odom
float32 sigma       # m: one sigma along the doubt's widest direction
