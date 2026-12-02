"""Watching the computer while a rung runs (tools/load_watch.py). No ROS."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import load_watch as lw  # noqa: E402


def test_the_peak_is_kept_and_over_the_cores_is_busy():
    seen = lw.Seen(cores=16)
    for load in (3.0, 25.0, 4.0):
        seen.add(load)
    assert seen.now == 4.0 and seen.peak == 25.0 and seen.samples == 3
    assert seen.limit == 16.0 and seen.busy
    assert seen.why() == 'the load peaked at 25.0, over 16 (16 cores)'
    quiet = lw.Seen(cores=16)
    quiet.add(16.0)
    assert not quiet.busy and quiet.why() == '', 'at the limit is not over it'


def test_another_simulator_is_busy_and_said_once():
    seen = lw.Seen(cores=16)
    line = 'another simulator runs on this computer (ROS domain 0): 42 simulator'
    seen.add(1.0, [line])
    seen.add(1.0, [line])
    assert seen.busy and seen.others == [line]
    assert seen.as_dict() == {'now': 1.0, 'peak': 1.0, 'limit': 16.0, 'cores': 16,
                              'others': [line], 'busy': True}


def test_a_fail_under_load_says_run_it_again_and_stays_a_fail():
    seen = lw.Seen(cores=16)
    seen.add(25.04)
    fields = lw.record_fields('fail', seen)
    assert fields['under_load'] is True and fields['load_peak'] == 25.0
    assert fields['load_note'].startswith(
        'FAIL (under load: peak 25.0): the computer was busy: run it again on a quiet computer')
    assert 'result' not in fields, 'the result is never changed'
    passed = lw.record_fields('pass', seen)
    assert passed['under_load'] and passed['load_note'].startswith('PASS (under load')


def test_a_quiet_run_keeps_only_its_peak_and_no_look_keeps_nothing():
    seen = lw.Seen(cores=8)
    seen.add(2.0)
    assert lw.record_fields('fail', seen) == {'load_peak': 2.0, 'load_limit': 8.0}
    assert lw.record_fields('fail', lw.Seen(cores=8)) == {}
    assert lw.record_fields('fail', None) == {}


def test_a_result_in_words():
    assert lw.shown('fail', True, 25.0) == 'FAIL (under load: peak 25.0)'
    assert lw.shown('pass', True, 20.0) == 'PASS (under load: peak 20.0)'
    assert lw.shown('fail') == 'FAIL' and lw.shown('shut', True, 3.0) == 'SHUT'


def test_the_runs_own_programs_are_found_under_it():
    pairs = lw.parents('  1 0\n 10 1\n 11 10\n 12 11\n 20 1\n bad line\n')
    assert pairs[:2] == [(1, 0), (10, 1)]
    assert lw.descendants(pairs, 10) == {11, 12}
    assert lw.descendants(pairs, 99) == set()


def test_the_watch_looks_at_start_and_stop_and_tells_each_look():
    loads = iter([3.0, 30.0, 5.0])
    told = []
    watch = lw.Watch(every=60.0, sample=lambda: (next(loads), []), on_sample=told.append,
                     cores=16)
    with watch:
        pass
    assert watch.seen.samples == 2 and watch.seen.peak == 30.0, 'first look, then a last'
    assert len(told) == 2 and watch.seen.busy


def test_a_failed_look_is_skipped():
    def broken():
        raise OSError('no ps')
    watch = lw.Watch(every=60.0, sample=broken, cores=4)
    watch.look()
    assert watch.seen.samples == 0
