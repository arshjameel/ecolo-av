"""
A light lane keeper for the speed holds (test 4.27, the ladder's rung 3).

No ROS here. Rung 3 drives about 100 m holding a speed. With the steering held at 0
open loop, a 2 deg wander took the car off the proving ground's 6 m road (29 Nov). The
holds judge the speed, not the steering, so during them this keeper steers back toward
the start line: the line through where the hold began, along the heading it began on.
On the real car it also keeps the car in the lot.

The law is proportional, on the local odometry's pose (localization/odom/local):

    steering = -(CROSS_GAIN * sideways + HEADING_GAIN * heading error)

clipped to +/- LIMIT rad. Sideways is + left of the line, the heading error + left of
it, steering + left (REP-103). On a kinematic car (wheelbase L) at speed v it gives
e'' + (v HEADING_GAIN / L) e' + (v^2 CROSS_GAIN / L) e = 0: at 1 m/s and L = 1.57 m,
a natural frequency of 0.3 rad/s and a damping ratio of 0.8; slow and gentle, and the
small LIMIT keeps it so after a big offset. Test 4.7 (`straight`) never uses it: it
measures the drift with the steering at 0.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

CROSS_GAIN = 0.14     # rad of steering per m sideways
HEADING_GAIN = 0.75   # rad of steering per rad of heading error
LIMIT = 0.08          # rad (4.6 deg): the most it steers either way

Pose = Tuple[float, float, float]   # x, y (m), yaw (rad)


def wrap(angle: float) -> float:
    """Return an angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def offsets(pose: Pose, line: Pose) -> Tuple[float, float]:
    """Return (sideways m, + left; heading error rad, + left) of a pose from a line."""
    x, y, yaw = pose
    x0, y0, heading = line
    sideways = -(x - x0) * math.sin(heading) + (y - y0) * math.cos(heading)
    return sideways, wrap(yaw - heading)


def steer(pose: Optional[Pose], line: Optional[Pose], cross_gain: float = CROSS_GAIN,
          heading_gain: float = HEADING_GAIN, limit: float = LIMIT) -> float:
    """
    Return the steering angle (rad, + left) back toward the line.

    0.0 when the pose or the line is unknown (or not finite): the hold then runs open
    loop, as before.
    """
    if pose is None or line is None or not all(math.isfinite(v) for v in (*pose, *line)):
        return 0.0
    sideways, heading = offsets(pose, line)
    angle = -(cross_gain * sideways + heading_gain * heading)
    return max(-limit, min(limit, angle))
