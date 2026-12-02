"""
Does the car know where it is yet? The transforms a path follower needs, heard on /tf.

A follower (`mppi_lag`, `mpc_lag_rs`) refuses a path in the map frame until it has a
`map -> odom` no older than its `transform_tolerance` + 1 s (0.5 + 1 s), and it needs the
local odometry. The league's runner (`controller_compare.py`) sent its first goal before
that (2 Dec: "FollowPath refused: no map -> odom yet", the leg aborted in 0 s); now it
waits for this to say nothing is missing.

| Needs | Why |
|---|---|
| `map -> odom`, fresh | the global EKF's: a path in map comes into odom by it |
| `odom -> base_link`, fresh | the local EKF's: where the car is |
| the local odometry, fresh | the follower's speed and pose |

No ROS here: the runner feeds it what it hears (tested in `tests/test_frames_ready.py`).
"""

# s: as old as each may be (the followers' transform_tolerance 0.5 s + 1 s).
MAX_AGE = 1.5
# (parent, child) the follower looks up.
CHAIN = (('map', 'odom'), ('odom', 'base_link'))
ODOMETRY = '/localization/odom/local'


class FramesHeard:
    """The newest stamp (s) of each transform and of the odometry heard."""

    def __init__(self, chain=CHAIN, max_age=MAX_AGE):
        self.chain = tuple(chain)
        self.max_age = max_age
        self.stamps = {}
        self.odometry = None

    def transform(self, parent, child, stamp):
        """Take one transform heard on /tf (a leading '/' on a frame is dropped)."""
        key = (parent.lstrip('/'), child.lstrip('/'))
        if key in self.chain:
            self.stamps[key] = max(stamp, self.stamps.get(key, stamp))

    def odom(self, stamp):
        """Take one local odometry message heard."""
        self.odometry = stamp if self.odometry is None else max(stamp, self.odometry)

    def missing(self, now):
        """Say what is not there yet, or too old at `now` (s); [] when ready."""
        out = []
        for parent, child in self.chain:
            out += self._stale(f'{parent} -> {child}', self.stamps.get((parent, child)), now)
        return out + self._stale(f'odometry on {ODOMETRY}', self.odometry, now)

    def _stale(self, what, stamp, now):
        if stamp is None:
            return [f'no {what} yet']
        if now - stamp > self.max_age:
            return [f'{what} is {now - stamp:.1f} s old']
        return []


RETRY_WITHIN = 2.0   # s: a goal refused this soon, the car not moved, is the start-up race
RETRY_MOVED = 0.2    # m: moved less than this is not moved
RETRIES = 5          # goals sent again at most, 2 s apart


def refused_before_ready(why, seconds, moved_m, tries):
    """
    Return True if a goal's failure is the follower not yet having map -> odom (2 Dec).

    The runner's own wait (FramesHeard) can hear /tf a moment before the follower does;
    then each goal comes back in a fraction of a second with "error 102" (TF_ERROR) or
    "no map -> odom". Such a failure, before the car moved, is sent again (at most RETRIES
    times); any other failure is the run's own and stands.
    """
    early = seconds < RETRY_WITHIN and moved_m < RETRY_MOVED and tries < RETRIES
    return early and ('error 102' in why or 'no map -> odom' in why)
