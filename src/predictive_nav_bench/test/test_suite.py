"""Exercise the installed-style CLI using isolated subprocesses without a ROS graph."""
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'scripts'
LAUNCH = runpy.run_path(str(ROOT / 'launch/baseline.launch.py'))

FAKE_ROS = '''#!/usr/bin/env python3
import json, os, sys
from pathlib import Path
args = dict(arg.split(':=', 1) for arg in sys.argv if ':=' in arg)
name, seed = args['scenario'], int(args['seed'])
root = Path(args['output'])
key = f'{name}-{seed}'
case = json.loads(os.environ['CASES']).get(key, 'success')
with (root / 'order').open('a') as f:
    print(key, os.environ['GZ_PARTITION'], file=f)
if case == 'missing':
    sys.exit(7)
folder = root / key
folder.mkdir()
status = case if case in ['aborted', 'timeout', 'collision', 'invalid'] else 'success'
row = dict(status=status, scenario=name, seed=seed, success=status=='success',
           collision=status=='collision', path_length_m=3, recovery_times_s=[],
           min_clearance_m=-0.01 if status=='collision' else 0.3,
           completion_s=17 if status=='success' else None, detail='simulated error')
if case == 'collision_abort':
    row.update(status='collision', collision=True, success=False,
               min_clearance_m=-0.008, completion_s=None)
if case == 'wrong_seed':
    row['seed'] += 1
if case == 'incomplete':
    del row['min_clearance_m']
(folder / 'result.json').write_text('{' if case == 'malformed' else json.dumps(row))
with (folder / 'processes.jsonl').open('w') as f:
    print(json.dumps(dict(process='trial', first=True, trial=True, code=0)), file=f)
    print(json.dumps(dict(process='container', first=False, trial=False,
                          code=-9 if case=='killed' else 0)), file=f)
    if case == 'collision_abort':
        print(json.dumps(dict(process='controller_server', first=False, trial=False, code=-6)), file=f)
sys.exit(1 if case == 'launch_error' else 0)
'''


def sweep(tmp_path, cases, expected):
    stub = tmp_path / 'ros2'
    stub.write_text(FAKE_ROS)
    stub.chmod(0o755)
    root = tmp_path / 'suite'
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", CASES=json.dumps(cases))
    cmd = ['bash', SCRIPTS / 'run_suite.sh', root, '42', '43']
    run = subprocess.run(cmd, env=env, timeout=20, text=True, capture_output=True)
    assert run.returncode == expected, run.stderr + run.stdout
    order = [line.split() for line in (root / 'order').read_text().splitlines()]
    assert [key for key, _ in order] == [f'{s}-{n}' for n in (42, 43)
        for s in ('static', 'crossing', 'head_on', 'multiple', 'occluded')]
    assert len({partition for _, partition in order}) == 10
    summary = subprocess.run([sys.executable, SCRIPTS / 'report.py', root],
                             text=True, capture_output=True, timeout=5)
    assert summary.returncode == expected
    return json.loads(summary.stdout)


def test_navigation_failures_are_valid(tmp_path):
    result = sweep(tmp_path, {'static-42': 'collision', 'multiple-42': 'aborted',
                              'head_on-43': 'timeout'}, 0)
    assert result['valid_trials'] == 10
    assert result['collision_rate'] == 0.1
    assert result['success_rate'] == 0.7
    assert not result['infrastructure_errors']


def test_keep_valid_measurements_after_shutdown_errors(tmp_path):
    result = sweep(tmp_path, {'static-42': 'launch_error', 'crossing-42': 'killed'}, 2)
    assert result['valid_trials'] == 10
    assert result['infrastructure_errors'] == {
        'static-42': ['launch exit 1'], 'crossing-42': ['container exit -9']}
    assert json.loads((tmp_path / 'suite/static-42/result.json').read_text())['success']
    schedule = json.loads((tmp_path / 'suite/suite.json').read_text())
    killed = schedule['crossing-42']
    assert killed['group_exited'] and not killed['clean'] and killed['launch_code'] == 0
    assert killed['errors'] == ['container exit -9']
    assert schedule['multiple-43']['clean']


def test_collision_and_process_abort_are_both_reported(tmp_path):
    result = sweep(tmp_path, {'multiple-42': 'collision_abort'}, 2)
    assert result['outcomes'] == {'success': 9, 'collision': 1}
    assert result['infrastructure_errors'] == {'multiple-42': ['controller_server exit -6']}
    entry = json.loads((tmp_path / 'suite/suite.json').read_text())['multiple-42']
    assert entry['measurement'] == 'collision' and not entry['clean']
    assert entry['launch_code'] == 0 and entry['group_exited']


def test_missing_invalid_and_mismatched_results(tmp_path):
    result = sweep(tmp_path, {'static-42': 'missing', 'crossing-42': 'invalid',
                              'multiple-42': 'malformed', 'static-43': 'wrong_seed',
                              'head_on-43': 'incomplete'}, 2)
    assert result['valid_trials'] == 5
    assert len(result['invalid_or_incomplete']) == 5
    assert 'launch exit 7' in result['infrastructure_errors']['static-42']


@pytest.mark.parametrize('trial_first', [True, False])
def test_shutdown_latches_before_event_is_processed(tmp_path, trial_first):
    trial, gz = object(), object()
    stop = LAUNCH['exit_handler'](tmp_path, trial, gz)
    context = SimpleNamespace(is_shutdown=False)
    actions = [trial, gz] if trial_first else [gz, trial]
    events = [SimpleNamespace(action=a, process_name='child', returncode=0) for a in actions]
    assert len(stop(events[0], context)) == 1
    assert stop(events[1], context) is None
    context.is_shutdown = True
    assert LAUNCH['exit_handler'](tmp_path, trial, gz)(events[0], context) is None


def test_interrupted_schedule(tmp_path):
    (tmp_path / 'suite.json').write_text(json.dumps({'static-42': {'state': 'pending'}}))
    report = runpy.run_path(str(SCRIPTS / 'report.py'))['summarize'](tmp_path)
    assert report['invalid_or_incomplete'] == [['static-42', 'not started']]


def test_real_launch_shutdown_once(tmp_path):
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, RegisterEventHandler
    from launch.event_handlers import OnProcessExit, OnShutdown

    trial = ExecuteProcess(cmd=[sys.executable, '-c', 'import time; time.sleep(0.35)'])
    gz = ExecuteProcess(cmd=[sys.executable, '-c',
        'import signal, sys; signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); signal.pause()'])
    shutdowns = []
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=LAUNCH['exit_handler'](tmp_path, trial, gz))),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda e, c: shutdowns.append(e.reason))),
        gz, trial]))
    assert service.run() == 0
    assert len(shutdowns) == 1
    events = [json.loads(line) for line in (tmp_path / 'processes.jsonl').read_text().splitlines()]
    assert [(e['trial'], e['first'], e['code']) for e in events] == [
        (True, True, 0), (False, False, 0)]


def test_wall_timeout_reaps_process_group(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    import suite
    stub = tmp_path / 'ros2'
    stub.write_text("""#!/usr/bin/env python3
import signal, subprocess, sys
child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
def stop(*args):
    child.wait(timeout=3)
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
signal.pause()
""")
    stub.chmod(0o755)
    monkeypatch.setenv('PATH', f"{tmp_path}:{os.environ['PATH']}")
    monkeypatch.setattr(suite, 'WALL_LIMIT', 0.6)
    entry = {'errors': []}
    suite.run_one(tmp_path, 'static', 42, entry)
    assert entry['group_exited'] and entry['launch_code'] == 0
    assert entry['errors'] == ['launch wall timeout', 'supervisor sent SIGINT']

def test_short_teardown_check(tmp_path):
    stub = tmp_path / 'ros2'
    stub.write_text(FAKE_ROS)
    stub.chmod(0o755)
    root = tmp_path / 'short'
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", CASES='{}')
    subprocess.run(['bash', SCRIPTS / 'run_suite.sh', root, '42', '43', '--scenario', 'multiple'],
                   env=env, check=True, timeout=10)
    assert list(json.loads((root / 'suite.json').read_text())) == ['multiple-42', 'multiple-43']
