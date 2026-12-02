"""frames_ready: when the league's runner may send its first goal (2 Dec)."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import frames_ready  # noqa: E402


def test_nothing_heard_names_every_part():
    heard = frames_ready.FramesHeard()
    assert heard.missing(10.0) == [
        'no map -> odom yet', 'no odom -> base_link yet',
        'no odometry on /localization/odom/local yet']


def test_ready_once_each_is_heard_and_fresh():
    heard = frames_ready.FramesHeard()
    heard.transform('odom', 'base_link', 9.9)
    heard.odom(9.95)
    # The 2 Dec failure: the local EKF up, the global one not yet.
    assert heard.missing(10.0) == ['no map -> odom yet']
    heard.transform('/map', 'odom', 9.8)
    assert heard.missing(10.0) == []


def test_too_old_is_missing_and_other_frames_are_ignored():
    heard = frames_ready.FramesHeard()
    heard.transform('map', 'odom', 5.0)
    heard.transform('odom', 'base_link', 10.0)
    heard.transform('base_link', 'lidar', 10.0)
    heard.odom(10.0)
    assert heard.missing(10.0) == ['map -> odom is 5.0 s old']
    # An older stamp arriving late never makes it look older.
    heard.transform('map', 'odom', 9.0)
    heard.transform('map', 'odom', 8.0)
    assert heard.missing(10.0) == []
    assert heard.missing(10.0 + frames_ready.MAX_AGE + 0.1)[0].startswith('map -> odom is')


def test_a_goal_refused_for_map_to_odom_before_moving_is_sent_again():
    race = 'FollowPath refused: no map -> odom yet (error 102)'
    assert frames_ready.refused_before_ready(race, 0.1, 0.0, 0)
    assert frames_ready.refused_before_ready('error 102', 1.0, 0.05, 4)
    # Too late, moved, too many tries, or another failure: the run's own.
    assert not frames_ready.refused_before_ready(race, 3.0, 0.0, 0)
    assert not frames_ready.refused_before_ready(race, 0.1, 1.0, 0)
    assert not frames_ready.refused_before_ready(race, 0.1, 0.0, frames_ready.RETRIES)
    assert not frames_ready.refused_before_ready('no valid path (error 204)', 0.1, 0.0, 0)
