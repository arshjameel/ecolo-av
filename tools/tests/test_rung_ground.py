"""The answers of rungs 2 to 4 (tools/rung_ground.py) from pretend runs' folders: no ROS."""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(ROOT, 'ros', 'drivers', 'aav_actuator_tests', 'test'))

import conftest  # noqa: E402,F401  (the actuator tests' source tree)
from aav_actuator_tests import procedures as pr  # noqa: E402,I100
from aav_actuator_tests.reports import COLUMNS  # noqa: E402
import fake_car  # noqa: E402
import ladder  # noqa: E402
import rung_answer as ra  # noqa: E402
import yaml  # noqa: E402

RUNGS = {r['id']: r for r in ladder.load_rungs()}
ENTRY = {'commit': 'abc1234', 'when': '2026-11-28 20:00'}
# The pretend car's own numbers (aav_sim_models' defaults): the model then is the car.
META = {'test': '', 'wheelbase': 1.57, 'max_steering': 0.5,
        'vehicle_yaml': {'actuators.max_accel': 1.5, 'actuators.throttle_lag': 0.1,
                         'actuators.max_brake': 3.0, 'actuators.brake_lag': 0.2,
                         'actuators.drag': 0.1, 'vehicle.wheelbase': 1.57,
                         'vehicle.max_steering_angle': 0.5}}


def write_test(folder, test, rows=None):
    """Write one actuator_test run, as it keeps it: log.csv and meta.yaml."""
    rows = rows if rows is not None else fake_car.drive(
        pr.plan(test, pr.Settings(cap=3.0)).steps)[0]
    os.makedirs(folder)
    with open(os.path.join(folder, 'log.csv'), 'w', newline='') as f:
        out = csv.DictWriter(f, COLUMNS)
        out.writeheader()
        out.writerows(rows)
    with open(os.path.join(folder, 'meta.yaml'), 'w') as f:
        yaml.safe_dump(dict(META, test=test), f)


def write_rung(base, rung, tests, status=None, skipped=()):
    """Write a rung's run folder: report.yaml, each test's own run inside it."""
    folder = os.path.join(base, f'2026-11-28-200000-{rung}-sim')
    steps = []
    for name in tests:
        files = f'{name}/2026-11-28-200001-{name}-sim'
        if name not in skipped:
            write_test(os.path.join(folder, files), name)
        steps.append({'step': name, 'number': pr.TESTS[name].number,
                      'status': 'SKIPPED' if name in skipped else (status or 'PASS'),
                      'detail': 'ran to the end', 'files': '' if name in skipped else files})
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, 'report.yaml'), 'w') as f:
        yaml.safe_dump({'started': '2026-11-28 20:00:00', 'where': 'a pretend lot',
                        'counts': {}, 'steps': steps}, f)
    return folder


def test_rung_2_passes_when_the_model_is_the_car(tmp_path):
    folder = write_rung(str(tmp_path), 'speed', ('speed-up', 'brake'))
    a = ra.answer(RUNGS['speed'], folder, ENTRY)
    assert a['found'] and a['verdict']['state'] == 'PASS', a['verdict']
    assert [g['id'] for g in a['graphs']] == ['speed-up', 'brake', 'stops']
    assert all(not g['missing'] and len(g['t']) == len(g['measured']) for g in a['graphs'])
    stops = a['graphs'][2]
    assert [row[-1] for row in stops['rows']] == ['yes', 'yes', 'yes']
    assert stops['x_label'].startswith('speed') and a['faults'] is None
    assert a['command'] == RUNGS['speed']['sim'] and a['car'] == ra.NO_CAR


def test_rung_2_one_test_alone_does_not_count(tmp_path):
    folder = write_rung(str(tmp_path), 'speed', ('speed-up', 'brake'), skipped=('brake',))
    a = ra.answer(RUNGS['speed'], folder, ENTRY)
    assert a['verdict']['state'] == 'ONE TEST ONLY'
    assert 'speed-up alone' in a['verdict']['words']


def test_a_test_that_failed_fails_the_rung(tmp_path):
    folder = write_rung(str(tmp_path), 'straight', ('hold', 'straight'), status='FAIL')
    a = ra.answer(RUNGS['straight'], folder, ENTRY)
    assert a['verdict']['state'] == 'FAIL' and 'did not run to its end' in a['verdict']['words']


def test_rung_3_judges_the_hold_and_the_drift(tmp_path):
    folder = write_rung(str(tmp_path), 'straight', ('hold', 'straight'))
    a = ra.answer(RUNGS['straight'], folder, ENTRY)
    hold, drift = a['graphs']
    assert [row[0] for row in hold['rows']] == ['1 m/s', '2 m/s']
    assert drift['x_label'].startswith('along') and not drift['missing']
    # The pretend car's speed loop wanders a little over 0.1 m/s: the verdict says so.
    assert a['verdict']['state'] in ('PASS', 'FAIL')
    assert 'wandered at most' in a['verdict']['words'] and 'drifted' in a['verdict']['words']


def write_drive(base, poses, plan, reached):
    folder = os.path.join(base, '2026-11-28-200000-navigate-sim')
    os.makedirs(folder)
    with open(os.path.join(folder, 'drive.yaml'), 'w') as f:
        yaml.safe_dump({'world': 'test_lot', 'goal': [20.0, 0.0, 0.0], 'reached': reached,
                        'poses': [list(p) for p in poses],
                        'plans': [[0.0, [list(q) for q in plan]]]}, f)
    with open(os.path.join(folder, 'report.yaml'), 'w') as f:
        yaml.safe_dump({'started': '2026-11-28 20:00:00', 'where': 'a pretend lot',
                        'counts': {}, 'steps': [{'step': 'navigate', 'number': '4',
                                                 'status': 'PASS' if reached else 'FAIL',
                                                 'detail': '', 'files': ''}]}, f)
    return folder


def test_rung_4_draws_the_path_over_the_plan_and_judges_it(tmp_path):
    plan = [(float(x), 0.0) for x in range(21)]
    poses = [(0.1 * i, 0.1 * i, 0.1) for i in range(200)]
    a = ra.answer(RUNGS['navigate'], write_drive(str(tmp_path), poses, plan, True), ENTRY)
    assert a['verdict']['state'] == 'PASS', a['verdict']
    path, off = a['graphs']
    assert path['asked_t'] and len(path['asked_t']) == len(path['asked'])
    assert off['rows'][0][1] == '0.10 m'
    page = ra.save(RUNGS['navigate'], os.path.dirname(os.path.join(
        str(tmp_path), '2026-11-28-200000-navigate-sim', 'x')), ENTRY)
    text = open(page).read()
    assert page.endswith('rung-4-report.html') and text.count('<svg') == 2
    assert 'Faults on purpose' not in text and 'No car run yet' in text


def test_rung_4_not_reached_is_a_fail_with_its_numbers(tmp_path):
    plan = [(float(x), 0.0) for x in range(21)]
    poses = [(0.1 * i, 0.05 * i, 0.0) for i in range(100)]
    a = ra.answer(RUNGS['navigate'], write_drive(str(tmp_path), poses, plan, False), ENTRY)
    assert a['verdict']['state'] == 'FAIL' and 'did NOT reach' in a['verdict']['words']


def test_a_rung_4_run_refused_before_its_drive_is_not_finished(tmp_path):
    folder = tmp_path / '2026-11-28-200000-navigate-sim'
    folder.mkdir()
    (folder / 'report.yaml').write_text(yaml.safe_dump({
        'started': '', 'where': 'refused', 'counts': {},
        'steps': [{'step': 'navigate', 'number': '4', 'status': 'NOT RUN',
                   'detail': 'its e-stop is set', 'files': ''}]}))
    a = ra.answer(RUNGS['navigate'], str(folder), ENTRY)
    assert a['verdict']['state'] == 'NOT FINISHED' and 'e-stop' in a['verdict']['words']
