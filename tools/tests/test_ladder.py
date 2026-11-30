"""The test ladder's rules (tools/ladder.py): the ten rungs, what opens one, what is kept."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import ladder  # noqa: E402
import load_watch  # noqa: E402
import pytest  # noqa: E402
import yaml  # noqa: E402

REAL_WATCH = load_watch.Watch


@pytest.fixture(autouse=True)
def quiet(monkeypatch):
    """Every test's computer is quiet unless it says otherwise (tools/quiet_machine.py)."""
    import load_watch
    import quiet_machine
    monkeypatch.setattr(quiet_machine, 'look', lambda: [])
    monkeypatch.setattr(load_watch, 'Watch', quiet_watch(load=1.0))


def quiet_watch(load, others=()):
    """Return a load watch that sees `load` and `others` at each look, and reads no ps."""
    class Seeing(REAL_WATCH):
        def __init__(self, on_sample=None, **_):
            super().__init__(every=60.0, sample=lambda: (load, list(others)),
                             on_sample=on_sample, cores=16)
    return Seeing


@pytest.fixture
def progress(tmp_path, monkeypatch):
    path = tmp_path / 'ladder.yaml'
    monkeypatch.setenv('AAV_LADDER_FILE', str(path))
    monkeypatch.setenv('AAV_TESTS_DIR', str(tmp_path))
    monkeypatch.setattr(ladder.tempfile, 'gettempdir', lambda: str(tmp_path))
    return path


def test_the_rungs_are_the_plans_ten_each_with_its_question():
    rungs = ladder.load_rungs()
    assert [str(r['number']) for r in rungs] == ['1', '2', '3', '4', '5', '6', '7', '8', '9', 'S']
    for r in rungs:
        assert {'id', 'title', 'question', 'graphs', 'passes', 'chapter', 'built', 'sim',
                'car', 'how'} <= set(r), r['id']
        assert r['question'].strip().endswith('?') and r['graphs'], r['id']
        assert os.path.exists(os.path.join(ladder.ROOT, r['how'])), r['how']
    # The plan's own table (docs/wrap-up.md) names the same rungs.
    with open(os.path.join(ladder.ROOT, 'docs', 'wrap-up.md')) as f:
        plan = f.read()
    for r in rungs:
        assert f"| {r['number']} | {r['title']} |" in plan, r['title']


def test_a_rung_is_found_by_its_id_or_its_number():
    rungs = ladder.load_rungs()
    assert ladder.find(rungs, '1')['id'] == ladder.find(rungs, 'stands')['id'] == 'stands'
    assert ladder.find(rungs, 's')['id'] == ladder.find(rungs, 'S')['id'] == 'sensors'
    assert ladder.find(rungs, 'hallway') is None and ladder.find(rungs, '10') is None


def test_a_rung_not_built_is_never_run_recorded_passed_or_failed(progress, capsys):
    rungs = ladder.load_rungs()
    unbuilt = [r for r in rungs if not ladder.built(r)]
    assert [r['id'] for r in rungs if ladder.built(r)] == [
        'stands', 'speed', 'straight', 'navigate', 'painted', 'things']
    assert all(not r['sim'] and not r['car'] and r['today'] for r in unbuilt)
    for args in (['run', '6'], ['record', 'lidar', 'pass'],
                 ['record', 'lidar', 'pass', '--override', 'because'],
                 ['record', 'lidar', 'fail', '--car']):
        assert ladder.main(args) == 2
        assert 'not built yet' in capsys.readouterr().err
    assert ladder.load_progress() == []
    # Even a line written into the file by hand shows as "not built".
    progress.write_text(yaml.safe_dump({'results': [
        {'rung': 'lidar', 'place': 'sim', 'result': 'pass', 'when': '2026-11-23 10:00'}]}))
    row = ladder.table(rungs, ladder.load_progress())[5]
    assert row['sim']['state'] == row['car']['state'] == 'not built'
    assert row['sim']['command'] == '' and row['built'] is False


def test_a_rung_is_shut_until_the_one_below_has_passed(progress):
    rungs = ladder.load_rungs()
    assert ladder.blockers(rungs, [], 'stands', 'sim') == []
    assert ladder.blockers(rungs, [], 'speed', 'sim') == ['rung 1 (stands) has not passed (sim)']
    ladder.record('stands', 'sim', 'pass')
    assert ladder.blockers(rungs, ladder.load_progress(), 'speed', 'sim') == []


def test_the_checks_are_not_rungs_and_never_shut_one(progress, capsys):
    rungs, checks = ladder.load_rungs(), ladder.load_checks()
    assert [c['id'] for c in checks] == ['code', 'stack', 'bench']
    assert not {c['id'] for c in checks} & {r['id'] for r in rungs}
    for check in ('code', 'stack', 'bench'):
        ladder.record(check, 'sim', 'fail')
    results = ladder.load_progress()
    assert ladder.blockers(rungs, results, 'stands', 'sim') == []
    assert ladder.next_rung(rungs, results, 'sim')['id'] == 'stands'
    before = ladder.checks_table(checks, results)
    assert [c['state'] for c in before] == ['fail', 'fail', 'fail']
    assert before[0]['command'] == 'pixi run bash tools/test.sh'
    # A check is run by the ladder, never recorded by hand as a rung.
    with pytest.raises(SystemExit):
        ladder.main(['record', 'code', 'pass'])


def test_results_saved_under_the_old_rungs_names_are_read_forward(progress):
    """The file from before 23 Nov is never rewritten: stands is rung 1, the rest is said."""
    old = [{'rung': name, 'place': 'sim', 'result': result, 'when': f'2026-11-23 18:0{i}',
            'commit': 'abc'}
           for i, (name, result) in enumerate((
               ('code', 'pass'), ('stack', 'pass'), ('bench', 'fail'), ('stands', 'pass'),
               ('hallway', 'fail'), ('hallway', 'pass'), ('lot', 'pass'), ('route', 'pass')))]
    text = yaml.safe_dump({'results': old})
    progress.write_text(text)
    results = ladder.load_progress()
    rows = ladder.table(ladder.load_rungs(), results)
    assert rows[0]['id'] == 'stands' and rows[0]['sim']['state'] == 'pass'
    assert all(r['sim']['state'] == 'not run' for r in rows[1:4])
    built = ('painted', 'things')
    assert all(r['sim']['state'] == 'not built' for r in rows[4:] if r['id'] not in built)
    assert all(r['sim']['state'] == 'not run' for r in rows if r['id'] in built)
    checks = ladder.checks_table(ladder.load_checks(), results)
    assert [c['state'] for c in checks] == ['pass', 'pass', 'fail']
    note = ladder.old_results(results)
    assert 'hallway (2)' in note and 'lot (1)' in note and 'route (1)' in note
    assert ladder.old_results(results[:4]) == ''
    assert ladder.main([]) == 0 and ladder.main(['--json']) == 0
    assert progress.read_text() == text, 'reading never rewrites the file'


def test_a_pass_in_the_simulator_never_marks_the_car(progress):
    rungs = ladder.load_rungs()
    ladder.record('stands', 'sim', 'pass')
    results = ladder.load_progress()
    assert ladder.passed(results, 'stands', 'sim')
    assert not ladder.passed(results, 'stands', 'car')
    assert ladder.next_rung(rungs, results, 'car')['id'] == 'stands'
    assert ladder.next_rung(rungs, results, 'sim')['id'] == 'speed'
    for rung in ('speed', 'straight', 'navigate', 'painted', 'things'):
        ladder.record(rung, 'sim', 'pass')
    results = ladder.load_progress()
    assert ladder.next_rung(rungs, results, 'sim') is None
    assert ladder.next_rung(rungs, results, 'car')['id'] == 'stands'


def test_a_car_rung_needs_its_own_simulator_run(progress):
    rungs = ladder.load_rungs()
    shut = ladder.blockers(rungs, [], 'stands', 'car')
    assert shut == ['rung 1 (stands) has not passed in the simulator']
    ladder.record('stands', 'sim', 'pass')
    assert ladder.blockers(rungs, ladder.load_progress(), 'stands', 'car') == []


def test_the_newest_result_counts_and_the_history_stays(progress):
    ladder.record('stands', 'sim', 'pass')
    ladder.record('stands', 'sim', 'fail', note='a fault did not stop it')
    results = ladder.load_progress()
    assert len(results) == 2
    assert not ladder.passed(results, 'stands', 'sim')
    assert ladder.next_rung(ladder.load_rungs(), results, 'sim')['id'] == 'stands'


def test_a_pass_on_a_shut_rung_needs_an_override_and_it_is_kept(progress):
    assert ladder.main(['record', '1', 'pass', '--car']) == 2
    assert ladder.load_progress() == []
    assert ladder.main(['record', '1', 'pass', '--car', '--override', 'checked by hand']) == 0
    kept = ladder.load_progress()[0]
    assert kept['override'] == 'checked by hand' and kept['rung'] == 'stands'


def test_a_car_test_report_gives_the_rung_the_place_and_the_result(tmp_path):
    for name, counts, want in (
            ('2026-11-20-222702-stands-sim', {'PASS': 12, 'FAIL': 0, 'NOT RUN': 0},
             ('stands', 'sim', 'pass')),
            ('2026-11-21-111500-stands', {'PASS': 5, 'FAIL': 0, 'NOT RUN': 2},
             ('stands', 'car', 'fail'))):
        folder = tmp_path / name
        folder.mkdir()
        (folder / 'report.yaml').write_text(yaml.safe_dump({'counts': counts}))
        assert ladder.from_report(str(folder)) == want
    hallway = tmp_path / '2026-11-21-101500-hallway'
    hallway.mkdir()
    (hallway / 'report.yaml').write_text(yaml.safe_dump({'counts': {'PASS': 5}}))
    with pytest.raises(ValueError, match='not the run of a rung that is built'):
        ladder.from_report(str(hallway))


def test_the_table_has_both_places_and_says_what_blocks(progress):
    rows = ladder.table(ladder.load_rungs(), [])
    assert rows[0]['id'] == 'stands' and rows[0]['number'] == '1'
    assert rows[0]['sim']['state'] == rows[0]['car']['state'] == 'not run'
    assert rows[0]['sim']['blocked_by'] == [] and rows[0]['car']['blocked_by']
    assert rows[0]['question'] == 'Do the actuators follow a command, the right way?'
    assert rows[0]['chapter'] == 'The car and its model'


def test_the_json_keeps_the_shape_the_window_reads(progress, capsys):
    """The window (ladder-core) parses --json: a field renamed here breaks it there."""
    fixture = os.path.join(ladder.ROOT, 'ros', 'hud', 'aav_dev_window', 'crates',
                           'ladder-core', 'tests', 'ladder.json')
    with open(fixture) as f:
        want = json.load(f)
    assert ladder.main(['--json']) == 0
    got = json.loads(capsys.readouterr().out)
    assert set(got) == set(want) == {'file', 'rungs', 'checks', 'note', 'live'}
    assert [r['id'] for r in got['rungs']] == [r['id'] for r in want['rungs']]
    for mine, theirs in zip(got['rungs'], want['rungs']):
        assert mine == {**theirs, 'sim': mine['sim'], 'car': mine['car']}, \
            'the fixture is stale: see its comment in ladder-core/src/ladder.rs'
        for place in ladder.PLACES:
            assert set(mine[place]) == set(theirs[place])
            assert mine[place]['state'] in ('pass', 'fail', 'not run', 'not built')
            assert isinstance(mine[place]['blocked_by'], list)
    for mine, theirs in zip(got['checks'], want['checks']):
        assert set(mine) == set(theirs) and mine['id'] == theirs['id']


def test_the_text_lists_the_top_rung_first_and_the_checks_on_one_line(progress, capsys):
    ladder.record('code', 'sim', 'pass', when='2026-11-23 09:00')
    assert ladder.main([]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert lines[1].startswith('9  Rules of the road') and 'not built yet' in lines[1]
    assert lines[9].startswith('1  On stands')
    before = next(line for line in lines if line.startswith('Before you start'))
    assert "the code's own tests: PASS 2026-11-23" in before and 'not run' in before


def test_a_run_finds_the_report_folder_it_made(tmp_path):
    for name in ('2026-11-22-100000-stands-sim', '2026-11-22-120000-stands-sim',
                 '2026-11-22-130000-hallway-sim', '2026-11-22-140000-stands'):
        (tmp_path / name).mkdir()
        (tmp_path / name / 'report.yaml').write_text('counts: {PASS: 1}\n')
    (tmp_path / '2026-11-22-150000-stands-sim').mkdir()        # no report: not a session
    import datetime
    noon = datetime.datetime(2026, 11, 22, 11, 0, 0).timestamp()
    found = ladder.newest_session('stands', noon, str(tmp_path))
    assert found.endswith('2026-11-22-120000-stands-sim')
    late = datetime.datetime(2026, 11, 22, 16, 0, 0).timestamp()
    assert ladder.newest_session('stands', late, str(tmp_path)) == ''
    assert ladder.newest_session('stands', None, str(tmp_path)).endswith('120000-stands-sim')
    assert ladder.newest_session('lot', None, str(tmp_path)) == ''


def test_a_session_where_nothing_passed_is_not_a_pass(tmp_path):
    folder = tmp_path / '2026-11-22-120000-stands-sim'
    folder.mkdir()
    (folder / 'report.yaml').write_text('counts: {PASS: 0, FAIL: 0, SKIPPED: 2}\n')
    assert ladder.from_report(str(folder)) == ('stands', 'sim', 'fail')
    (folder / 'report.yaml').write_text('counts: {PASS: 3, FAIL: 0, SKIPPED: 2}\n')
    assert ladder.from_report(str(folder)) == ('stands', 'sim', 'pass')


def test_a_run_records_the_result_and_where_its_report_page_is(
        progress, tmp_path, monkeypatch, capsys):
    """`run` with a stand-in for the rung's command: the page is saved, and remembered."""
    rungs = ladder.load_rungs()
    folder = tmp_path / '2099-01-01-000000-stands-sim'

    def fake_run(command, **_):
        assert command == rungs[0]['sim']
        folder.mkdir()
        (folder / 'report.yaml').write_text(yaml.safe_dump({
            'started': '2099-01-01 00:00:00', 'where': 'a test', 'counts': {'PASS': 1},
            'steps': [{'step': 'estop', 'number': '5h', 'status': 'PASS', 'files': '',
                       'detail': 'still 0.52 s after the e-stop (limit 2 s)'}]}))

        class Done:
            returncode = 0
        return Done()

    monkeypatch.setattr(ladder.subprocess, 'run', fake_run)
    monkeypatch.setattr(ladder, 'commit', lambda: 'abc1234')
    placed = []
    monkeypatch.setattr(ladder, 'place_in_sim',
                        lambda rung, **kw: placed.append((rung['id'], kw)) or (True, 'ok'))
    assert ladder.main(['run', '1']) == 0
    assert placed == [('stands', {'none_ok': True})], 'the car at its start first'

    kept = ladder.load_progress()[-1]
    page = str(folder / 'rung-1-report.html')
    assert kept['report'] == str(folder) and kept['report_file'] == page
    assert os.path.isfile(page) and 'abc1234' in open(page).read()
    assert f'Its report: {page}' in capsys.readouterr().out
    assert ladder.table(rungs, ladder.load_progress())[0]['sim']['report_file'] == page
    assert ladder.main(['report', 'stands']) == 0
    assert capsys.readouterr().out.strip() == page


def test_a_second_run_is_refused_while_one_is_going_and_records_nothing(progress, capsys):
    with ladder.only_run() as free:
        assert free
        assert ladder.main(['run', '1']) == 2
        assert ladder.main(['run', '1', '--only', 'estop']) == 2
    assert 'one car, one run at a time' in capsys.readouterr().err
    assert ladder.load_progress() == []
    with ladder.only_run() as again:      # the first is over: the place is free
        assert again


def test_a_run_is_recorded_under_its_own_folder_not_one_started_over_it(tmp_path, progress):
    for name in ('2026-11-24-003107-stands-sim', '2026-11-24-003358-stands-sim'):
        (tmp_path / name).mkdir()
        (tmp_path / name / 'report.yaml').write_text('counts: {}')
    began = ladder.datetime.datetime(2026, 11, 24, 0, 31, 5).timestamp()
    assert ladder.newest_session('stands', began, first=True).endswith('003107-stands-sim')
    assert ladder.newest_session('stands', None).endswith('003358-stands-sim')


def fake_stands_run(folder, code=0):
    """Return a stand-in for rung 1's command: it writes a run's folder, as car-test does."""
    def run(command, **_):
        if command == ladder.CLEAR_ESTOP:
            return 0
        folder.mkdir()
        (folder / 'report.yaml').write_text(yaml.safe_dump({
            'started': '2099-01-01 00:00:00', 'where': 'a test',
            'counts': {'PASS': 1} if code == 0 else {'FAIL': 1},
            'steps': [{'step': 'estop', 'number': '5h',
                       'status': 'PASS' if code == 0 else 'FAIL', 'files': '',
                       'detail': 'still 0.52 s after the e-stop (limit 2 s)'}]}))
        return code
    return run


def test_all_runs_every_built_rung_and_writes_one_report(progress, tmp_path, monkeypatch,
                                                         capsys):
    rungs = ladder.load_rungs()
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    asked = []

    def run(command, on_line=None):
        asked.append(command)
        if on_line:
            on_line('=== Step 1: the preflight ===')
        if command == rungs[0]['sim']:
            return fake_stands_run(folder)(command)
        if command == ladder.CLEAR_ESTOP:
            return 0
        return 5                # rung 2's run fails: it leaves no folder

    monkeypatch.setattr(ladder, 'run_waiting', run)
    monkeypatch.setattr(ladder, 'commit', lambda: 'abc1234')
    # One simulator, already open; the car placed before each rung that runs.
    monkeypatch.setattr(ladder, 'open_session_sim',
                        lambda opened, picture=True: ('the open one (ROS domain 7)', ''))
    placed = []
    monkeypatch.setattr(ladder, 'place_in_sim',
                        lambda rung, ready=0: placed.append(rung['id']) or (True, 'put'))
    # The pretend stands run is its one step, the whole rung (its answer: PASS).
    import ladder_report
    monkeypatch.setattr(ladder_report, 'single_tests', lambda kind: [('estop', '5h', '')])
    assert ladder.main(['all', '--sim']) == 1
    assert placed == ['stands', 'speed']
    # Bottom first: rung 1 passes, rung 2 runs and fails, so 3 and 4 above it are shut.
    clear = ladder.CLEAR_ESTOP
    assert asked == [rungs[0]['sim'], clear, rungs[1]['sim'], clear]
    kept = ladder.load_progress()
    assert [(r['rung'], r['place'], r['result']) for r in kept] == [
        ('stands', 'sim', 'pass'), ('speed', 'sim', 'fail')]
    out = capsys.readouterr().out
    assert 'NOT BUILT YET' in out
    page = out.strip().splitlines()[-1].split('Its report: ')[1]
    assert page.endswith('-all-sim/ladder-all.html') and os.path.isfile(page)
    with open(os.path.join(os.path.dirname(page), 'ladder-all.yaml')) as f:
        session = yaml.safe_load(f)
    states = {x['id']: x['state'] for x in session['rungs']}
    assert states['stands'] == 'pass' and states['speed'] == 'fail'
    assert states['straight'] == states['navigate'] == 'shut'
    assert all(states[r['id']] == 'not built yet' for r in rungs if not ladder.built(r))
    assert session['rungs'][0]['report_file'].endswith('rung-1-report.html')
    assert session['rungs'][0]['verdict'] == 'PASS'
    assert session['where'] == 'the open one (ROS domain 7)'
    assert 'rung-1-report.html' in open(page).read()
    assert 'Where: the open one (ROS domain 7)' in out
    # The live status, in the same folder: done, every rung's answer, the page.
    live = ladder.live_status()
    assert live['state'] == 'done' and live['report_file'] == page
    assert [x['state'] for x in live['rungs']][:2] == ['pass', 'fail']


def test_all_headless_starts_a_simulator_a_rung_and_places_nothing(progress, monkeypatch):
    rungs = ladder.load_rungs()
    asked = []
    monkeypatch.setattr(ladder, 'run_waiting', lambda command, **_: asked.append(command) or 5)
    monkeypatch.setattr(ladder, 'open_session_sim', lambda *a, **k: pytest.fail('opened'))
    monkeypatch.setattr(ladder, 'place_in_sim', lambda *a, **k: pytest.fail('placed'))
    assert ladder.main(['all', '--sim', '--headless']) == 1
    assert asked[0] == rungs[0]['sim'].replace(' --attach', '')
    assert all('--attach' not in a for a in asked)
    assert ladder.live_status()['where'].endswith('(--headless)')


def test_all_is_refused_beside_something_that_is_not_a_simulator(progress, monkeypatch,
                                                                 capsys):
    monkeypatch.setattr(ladder, 'open_session_sim',
                        lambda opened, picture=True: ('', '/system/source says REAL'))
    monkeypatch.setattr(ladder, 'run_waiting', lambda *a, **k: pytest.fail('it ran'))
    assert ladder.main(['all', '--sim']) == 2
    assert 'REFUSED: /system/source says REAL' in capsys.readouterr().err
    assert ladder.live_status()['state'] == 'refused'
    assert ladder.load_progress() == []


def test_a_rung_whose_car_was_not_placed_does_not_run(progress):
    rungs = ladder.load_rungs()
    ran = []
    lines = ladder.all_in_sim([dict(rungs[0])], run=lambda c, **_: 0,
                              run_one=lambda rung, run: ran.append(rung) or (0, {}, ''),
                              place=lambda rung: (False, 'the jacks: refused, it moves'))
    assert ran == [] and lines[0]['state'] == 'not run'
    assert 'not put at its start' in lines[0]['why'] and 'it moves' in lines[0]['why']


def test_the_live_status_keeps_the_step_and_its_newest_lines(tmp_path):
    clock = [0.0]
    live = ladder.Live(str(tmp_path), clock=lambda: clock[0])
    live.rung({'number': '2', 'id': 'speed', 'title': 'speed up'})
    live.line('=== Step 1: speed up (4.1) ===')
    for n in range(20):
        live.line(f'line {n}')
    clock[0] = 1.0
    live.line('last')
    with open(tmp_path / 'status.yaml') as f:
        status = yaml.safe_load(f)
    assert status['rung']['id'] == 'speed' and status['state'] == 'running'
    assert status['step'] == 'Step 1: speed up (4.1)'
    assert status['lines'][-1] == 'last' and len(status['lines']) == ladder.Live.LINES
    assert not os.path.exists(tmp_path / 'status.yaml.new'), 'renamed into place'
    live.line('=== Step 2: brake (4.3) ===')
    assert live.state['lines'] == ['=== Step 2: brake (4.3) ==='], 'a new step, new lines'


def test_a_session_whose_process_died_reads_lost(progress, tmp_path):
    folder = tmp_path / '2099-01-01-000000-all-sim'
    folder.mkdir()
    (folder / 'status.yaml').write_text(yaml.safe_dump({'state': 'running',
                                                        'pid': 999999999}))
    assert ladder.live_status(str(tmp_path))['state'] == 'lost'
    (folder / 'status.yaml').write_text(yaml.safe_dump({'state': 'running',
                                                        'pid': os.getpid()}))
    assert ladder.live_status(str(tmp_path))['state'] == 'running'
    assert ladder.live_status(str(tmp_path / 'none')) is None


def test_run_waiting_passes_each_line_on(capsys):
    seen = []
    assert ladder.run_waiting('echo one; echo "=== two ==="', on_line=seen.append) == 0
    assert seen == ['one', '=== two ===']
    assert 'one\n=== two ===\n' in capsys.readouterr().out


def test_placing_reads_the_tools_json_and_a_missing_simulator_is_ok_only_alone(monkeypatch):
    rung = ladder.load_rungs()[0]

    def answer(code, said, world=''):
        class Done:
            stdout = 'noise\n' + json.dumps({'code': code, 'said': said, 'world': world})
            stderr = ''
        return lambda *a, **k: Done()

    monkeypatch.setattr(ladder.subprocess, 'run', answer(0, ['the car put at (-180, 0)']))
    assert ladder.place_in_sim(rung) == (True, 'the car put at (-180, 0)')
    none = ['no simulator heard on this computer (nothing on /system/source)']
    monkeypatch.setattr(ladder.subprocess, 'run', answer(2, none))
    assert not ladder.place_in_sim(rung)[0]
    assert ladder.place_in_sim(rung, none_ok=True)[0]
    monkeypatch.setattr(ladder.subprocess, 'run', answer(2, ['/system/source says REAL']))
    assert not ladder.place_in_sim(rung, none_ok=True)[0], 'a real car is never ok'
    assert ladder.headless(rung)['sim'] == 'pixi run car-test --stands --sim --no-manual'


def test_a_clean_exit_is_a_pass_only_when_the_answer_says_so():
    assert ladder.result_of(0, '') == ladder.result_of(0, 'PASS') == 'pass'
    for judged in ('FAIL', 'NOT FINISHED', 'ONE TEST ONLY'):
        assert ladder.result_of(0, judged) == 'fail'
    assert ladder.result_of(5, 'PASS') == ladder.result_of(1, '') == 'fail'


def test_all_refuses_the_real_car_and_records_nothing(progress, capsys):
    assert ladder.main(['all', '--car']) == 2
    assert 'never moves the car' in capsys.readouterr().err
    assert ladder.load_progress() == []


def test_all_is_refused_while_another_run_goes_on(progress, capsys):
    with ladder.only_run() as free:
        assert free
        assert ladder.main(['all', '--sim']) == 2
    assert 'one car, one run at a time' in capsys.readouterr().err


def test_all_stops_on_ctrl_c_records_nothing_and_skips_the_rest(progress):
    rungs = ladder.load_rungs()
    built_too = [dict(rungs[0]), dict(rungs[0], id='stands2', number='1b', needs=[])]

    def stopped(rung, run):
        raise ladder.Stopped()

    lines = ladder.all_in_sim(built_too, run_one=stopped)
    assert [x['state'] for x in lines] == ['stopped', 'not run']
    assert 'Ctrl-C' in lines[1]['why']
    assert ladder.load_progress() == []


def test_all_skips_a_rung_shut_by_a_failed_one_below(progress, tmp_path):
    rungs = ladder.load_rungs()
    two = [dict(rungs[0]), dict(rungs[0], id='next', number='2', needs=['stands'])]
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    lines = ladder.all_in_sim(two, run=fake_stands_run(folder, code=1))
    assert [x['state'] for x in lines] == ['fail', 'shut']
    assert 'has not passed' in lines[1]['why']


def test_all_releases_the_sim_estop_after_each_rung(progress):
    """Rung 1 ends on the e-stop: the session clears it (sim only) before the next rung."""
    rungs = ladder.load_rungs()
    two = [dict(rungs[0]), dict(rungs[0], id='stands2', number='1b', needs=[])]
    commands = []

    def ran(rung, run):
        commands.append(rung['id'])
        return 0, {'result': 'pass'}, ''

    def run(command, **_):
        commands.append(command)
        return 0

    ladder.all_in_sim(two, run=run, run_one=ran)
    assert commands == ['stands', ladder.CLEAR_ESTOP, 'stands2', ladder.CLEAR_ESTOP]
    assert '--sim' in ladder.CLEAR_ESTOP


def test_run_waiting_waits_for_the_command_after_ctrl_c(monkeypatch):
    """Ctrl-C: the command (which got it too) is waited for, then Stopped is raised."""
    calls = []

    class Proc:
        def wait(self, timeout=None):
            calls.append(timeout)
            if len(calls) == 1:
                raise KeyboardInterrupt
            return 0

        def terminate(self):
            calls.append('terminate')

    monkeypatch.setattr(ladder.subprocess, 'Popen', lambda *a, **k: Proc())
    with pytest.raises(ladder.Stopped):
        ladder.run_waiting('true', wait=5)
    assert calls == [None, 5]


def test_a_busy_computer_refuses_a_rung_unless_anyway():
    said = []
    busy = ['another simulator runs on this computer (ROS domain 12): 4242 simulator']
    assert not ladder.quiet_enough(False, look=lambda: busy, say=said.append)
    assert said[0].startswith('BUSY: another simulator') and 'REFUSED' in said[-1]
    said.clear()
    assert ladder.quiet_enough(True, look=lambda: busy, say=said.append)
    assert '--anyway' in said[-1]
    assert ladder.quiet_enough(False, look=lambda: [], say=said.append)


def test_all_and_run_refuse_on_a_busy_computer(progress, monkeypatch, capsys):
    import quiet_machine
    monkeypatch.setattr(quiet_machine, 'look', lambda: ['the load is 20.0, over 16 (16 cores)'])
    monkeypatch.setattr(ladder, 'open_session_sim', lambda *a, **k: pytest.fail('opened'))
    monkeypatch.setattr(ladder, 'run_waiting', lambda *a, **k: pytest.fail('it ran'))
    assert ladder.main(['all', '--sim']) == 2
    assert ladder.main(['run', 'stands']) == 2
    err = capsys.readouterr().err
    assert 'BUSY: the load is 20.0' in err and 'REFUSED' in err


def test_a_rung_that_failed_on_a_busy_computer_says_so_and_stays_a_fail(
        progress, tmp_path, monkeypatch, capsys):
    """Ben, 29 Nov: the load went to 25 mid-run and rungs 2 and 7 failed on their timing."""
    import load_watch
    monkeypatch.setattr(load_watch, 'Watch', quiet_watch(load=25.0))
    rungs = ladder.load_rungs()
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    code, entry, _ = ladder.run_rung_in_sim(rungs[0], run=fake_stands_run(folder, code=1))
    assert code == 1 and entry['result'] == 'fail', 'no pass mark is loosened'
    kept = ladder.load_progress()[-1]
    assert kept['under_load'] is True and kept['load_peak'] == 25.0
    assert kept['load_note'].startswith('FAIL (under load: peak 25.0): the computer was busy: '
                                        'run it again on a quiet computer')
    side = ladder.table(rungs, ladder.load_progress())[0]['sim']
    assert side['state'] == 'fail' and side['under_load'] and side['load_peak'] == 25.0
    assert 'BUSY: FAIL (under load: peak 25.0)' in capsys.readouterr().out


def test_a_pass_on_a_busy_computer_stays_a_pass_with_its_peak(progress, tmp_path, monkeypatch):
    import load_watch
    monkeypatch.setattr(load_watch, 'Watch', quiet_watch(load=20.0))
    monkeypatch.setattr(ladder, 'verdict_of', lambda *_: 'PASS')
    rungs = ladder.load_rungs()
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    _, entry, _ = ladder.run_rung_in_sim(rungs[0], run=fake_stands_run(folder))
    assert entry['result'] == 'pass' and entry['under_load'] and entry['load_peak'] == 20.0
    assert ladder.passed(ladder.load_progress(), 'stands', 'sim')


def test_a_quiet_run_keeps_only_its_peak(progress, tmp_path):
    rungs = ladder.load_rungs()
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    _, entry, _ = ladder.run_rung_in_sim(rungs[0], run=fake_stands_run(folder))
    assert entry['load_peak'] == 1.0 and 'under_load' not in entry
    assert not ladder.table(rungs, ladder.load_progress())[0]['sim']['under_load']


def test_another_simulator_mid_run_is_busy_too(progress, tmp_path, monkeypatch):
    import load_watch
    other = 'another simulator runs on this computer (ROS domain 0): 4242 simulator'
    monkeypatch.setattr(load_watch, 'Watch', quiet_watch(load=2.0, others=[other]))
    rungs = ladder.load_rungs()
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    _, entry, _ = ladder.run_rung_in_sim(rungs[0], run=fake_stands_run(folder, code=1))
    assert entry['under_load'] and other in entry['load_note']


def test_the_session_status_keeps_the_load_and_its_line_says_busy(
        progress, tmp_path, monkeypatch):
    monkeypatch.setattr(load_watch, 'Watch', quiet_watch(load=25.0))
    rungs = ladder.load_rungs()
    live = ladder.Live(str(tmp_path))
    folder = tmp_path / '2099-01-01-000000-stands-sim'
    lines = ladder.all_in_sim(
        [dict(rungs[0])], run=fake_stands_run(folder, code=1), live=live,
        run_one=lambda rung, run: ladder.run_rung_in_sim(rung, run, on_load=live.load))
    assert lines[0]['state'] == 'fail' and lines[0]['under_load']
    assert 'run it again on a quiet computer' in lines[0]['why']
    with open(tmp_path / 'status.yaml') as f:
        status = yaml.safe_load(f)
    assert status['load']['peak'] == 25.0 and status['load']['busy'] is True
    assert status['load']['limit'] == 16.0 and status['load_peak'] == 25.0
    assert status['seconds'] >= 0.0
    page = ladder.write_session(lines, folder=str(tmp_path))
    assert 'FAIL (under load: peak 25.0)' in open(page).read()
