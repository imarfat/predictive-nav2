import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

root = Path(__file__).resolve().parents[1]
launch = runpy.run_path(str(root / 'launch/baseline.launch.py'))
defaults = launch['ARGS']


@pytest.mark.parametrize('name,count', [
    ('static', 0), ('crossing', 1), ('head_on', 1), ('multiple', 3), ('occluded', 1)])
def test_world(tmp_path, name, count):
    run = tmp_path / 'run'
    _, spec = launch['generate_files'](run, dict(defaults, scenario=name), True)
    assert len(spec['movers']) == count
    world = ET.parse(run / 'world.sdf')
    assert world.find(".//sensor[@type='gpu_lidar']") is not None
    robot = world.find(".//model[@name='turtlebot3_waffle']")
    assert len(robot.findall(".//sensor[@type='imu']")) == 1
    imu = robot.find("link[@name='base_footprint']/sensor[@type='imu']")
    assert imu is not None
    assert imu.findtext('gz_frame_id') == 'imu_link'
    assert imu.findtext('topic') == '/imu'
    assert float(imu.findtext('pose').split()[2]) == pytest.approx(0.078)
    assert len(world.findall(".//plugin[@name='gz::sim::systems::VelocityControl']")) == count
    assert len(world.findall(".//model")) == count + len(spec['walls']) + 2
    subprocess.run(['gz', 'sdf', '-k', run / 'world.sdf'], check=True, timeout=10)
    with pytest.raises(FileExistsError):
        launch['generate_files'](run, defaults, True)


def test_repeat_interactive_launch(tmp_path):
    base = tmp_path / 'inspect/static-42'
    base.mkdir(parents=True)
    (base / 'world.sdf').write_text('previous world')
    for suffix in ('-2', '-3'):
        folder, _ = launch['generate_files'](base, defaults, False)
        assert folder.name == 'static-42' + suffix
        assert (folder / 'world.sdf').is_file()
    assert (base / 'world.sdf').read_text() == 'previous world'


def test_seed_and_static_prior(tmp_path):
    for name, seed in [('a', 1), ('b', 1), ('c', 2)]:
        args = dict(defaults, scenario='crossing', seed=seed)
        launch['generate_files'](tmp_path / name, args, True)
    for artifact in ('trial.json', 'world.sdf', 'floor.pgm', 'nav2.yaml'):
        assert (tmp_path / 'a' / artifact).read_bytes() == (tmp_path / 'b' / artifact).read_bytes()
    assert (tmp_path / 'a/trial.json').read_bytes() != (tmp_path / 'c/trial.json').read_bytes()
    static = tmp_path / 'static'
    launch['generate_files'](static, defaults, True)
    assert (tmp_path / 'a/floor.pgm').read_bytes() == (static / 'floor.pgm').read_bytes()
    assert b'mover' not in (tmp_path / 'a/nav2.yaml').read_bytes()


def test_input_and_tf_ownership():
    for key, value in [('start', '0,4,0'), ('goal', '2,1.8,0'), ('timeout', 'nan')]:
        with pytest.raises(ValueError):
            launch['scenario'](dict(defaults, **{key: value}))
    bridge = yaml.safe_load((root / 'config/bridge.yaml').read_text())
    topics = {item.get('topic_name', item.get('ros_topic_name')) for item in bridge}
    assert topics == {'/clock', '/joint_states', '/wheel/odom', '/imu', '/scan', '/cmd_vel'}
    params = launch['parameters'](launch['scenario'](defaults), False)
    controller = params['controller_server']['ros__parameters']
    assert controller['FollowPath']['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert controller['FollowPath']['model_dt'] * controller['controller_frequency'] == 1
    assert 'Stop' in params['collision_monitor']['ros__parameters']['polygons']


@pytest.mark.parametrize('name', ['static', 'crossing'])
def test_installed_plugins(tmp_path, name):
    run = tmp_path / name
    launch['generate_files'](run, dict(defaults, scenario=name), True)
    result = subprocess.run([os.environ['CHECK_NAV'], run, '--ros-args', '--params-file',
                             run / 'nav2.yaml'], timeout=30, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    assert result.returncode == 0, result.stdout[-3000:]
    check = json.loads(next(s[6:] for s in result.stdout.splitlines() if s.startswith('CHECK ')))
    assert check['poses'] > 10
    assert check['reached'] and check['steps'] == check['samples'] > 100
    assert check['p95_ms'] > 0


def test_filter_and_robot_tf():
    subprocess.run([os.environ['CHECK_EKF'], root / 'config/ekf.yaml',
                    launch['TB3'] / 'urdf/turtlebot3_waffle.urdf'], timeout=10, check=True)


def test_rates_and_missing_results(tmp_path):
    summarize = runpy.run_path(str(root / 'scripts/report.py'))['summarize']
    for status in ('success', 'collision', 'aborted', 'invalid', 'missing'):
        folder = tmp_path / status
        folder.mkdir()
        if status != 'missing':
            data = dict(status=status, success=status == 'success', collision=status == 'collision',
                        detail='fixture', path_length_m=2.0, recovery_times_s=[],
                        min_clearance_m=-0.01 if status == 'collision' else 0.3,
                        completion_s=16 if status == 'success' else None)
            (folder / 'result.json').write_text(json.dumps(data))
    result = summarize(tmp_path)
    assert len(result['invalid_or_incomplete']) == 2
    assert result['success_rate'] == result['collision_rate'] == 1/3
    assert result['mean_completion_s'] == 16


@pytest.mark.parametrize('benchmark', [True, False])
def test_nav2_process_layout(tmp_path, benchmark):
    from launch import LaunchContext
    from launch.actions import ExecuteProcess, IncludeLaunchDescription
    from launch_ros.actions import LoadComposableNodes, Node
    from launch_ros.substitutions import ExecutableInPackage

    context = LaunchContext()
    context.launch_configurations.update(defaults, output=str(tmp_path), benchmark=str(benchmark))
    bringup = next(a for a in launch['setup'](context) if isinstance(a, IncludeLaunchDescription))

    # Resolve installed Nav2 includes and conditions without starting any processes.
    def executables(action):
        if isinstance(action, ExecuteProcess):
            if isinstance(action, Node) and (not action.condition or action.condition.evaluate(context)):
                name = action.node_executable
                package = action.node_package
                assert os.access(ExecutableInPackage(package=package, executable=name).perform(context),
                                 os.X_OK)
                yield name
        elif not isinstance(action, LoadComposableNodes):
            for child in action.visit(context) or []:
                yield from executables(child)

    names = list(executables(bringup))
    assert context.launch_configurations["autostart"] == str(not benchmark)
    spec = json.loads((tmp_path / 'static-42/trial.json').read_text())
    assert spec['use_composition'] is not benchmark
    if benchmark:
        assert not any('component_container' in name for name in names)
        assert names.count('lifecycle_manager') == 2
        assert {'amcl', 'map_server', 'controller_server', 'planner_server',
                'bt_navigator', 'collision_monitor'} <= set(names)
    else:
        assert names == ['component_container_isolated']


def test_stage1_lock_and_split(tmp_path):
    import hashlib
    config = root / 'config'
    lock = json.loads((config / 'stage1.lock.json').read_text())
    # Compatibility runs must record the installed versions accurately.
    # Only benchmark reproduction requires the exact locked versions.
    installed = {}
    for package in lock['versions']:
        manifest = Path(get_package_share_directory(package)) / 'package.xml'
        installed[package] = ET.parse(manifest).findtext('version')
        assert installed[package], package
    for name, digest in lock['config'].items():
        assert hashlib.sha256((config / name).read_bytes()).hexdigest() == digest
    assert set(lock['development_seeds']).isdisjoint(lock['held_out_seeds'])
    held = yaml.safe_load((config / 'held_out.yaml').read_text())
    dev = yaml.safe_load((config / 'development.yaml').read_text())
    assert held['walls'] != dev['walls']
    assert held['scenarios'].keys() == dev['scenarios'].keys()
    for name, case in dev['scenarios'].items():
        assert held['scenarios'][name] != case
        folder = tmp_path / name
        _, spec = launch['generate_files'](folder, dict(defaults, scenario=name), True)
        assert spec['versions'] == installed
        expected = lock['nav2']['dynamic' if spec['movers'] else 'static']
        assert hashlib.sha256((folder / 'nav2.yaml').read_bytes()).hexdigest() == expected
        # Geometry validation only. Never run the held-out scenarios in CI.
        launch['scenario'](dict(defaults, scenario=name, layout=str(config / 'held_out.yaml')))


def test_benchmark_rejects_version_drift(tmp_path, monkeypatch, capsys):
    benchmark = runpy.run_path(str(root / 'test/stage1.py'))
    generate = benchmark['LAUNCH']['generate_files']

    def changed_version(*args):
        folder, spec = generate(*args)
        spec['versions']['gz_sim_vendor'] = '999.0.0'
        return folder, spec

    monkeypatch.setitem(benchmark['LAUNCH'], 'generate_files', changed_version)
    monkeypatch.setattr(sys, 'argv', ['benchmark', str(tmp_path / 'run')])
    with pytest.raises(SystemExit) as error:
        benchmark['main']()
    assert error.value.code == 2
    assert 'package versions differ' in capsys.readouterr().err


def test_installed_monitor_braking(tmp_path):
    stage = runpy.run_path(str(root / 'test/stage1.py'))
    folder = tmp_path / 'brake'
    launch['generate_files'](folder, defaults, True)
    probe = stage['run'](os.environ['CHECK_NAV'], folder, 'brake')
    for key in ('clear', 'release', 'fresh'):
        assert probe[key]['action'] == 0
        assert probe[key]['out'] == pytest.approx(.46)
    assert probe['approach']['action'] == 3
    assert 0 < probe['approach']['out'] < probe['approach']['in']
    for key in ('stop', 'stale'):
        assert probe[key]['action'] == 1 and probe[key]['out'] == 0
    assert probe['stop']['zone'] == 'Stop'
    assert probe['stale']['zone'] == 'invalid source'
    assert probe['first_zero_s'] == 0 and probe['rest_tick_s'] == pytest.approx(.50)
    assert probe['travel_m'] == pytest.approx(.46**2 / 2)
    assert probe['remaining_m'] > 0


def test_encounter_geometry(tmp_path):
    analyze = runpy.run_path(str(root / 'scripts/encounters.py'))
    row = [0, 0, 0, 0, 1, 0]
    assert not analyze['visible'](row, 0, [[.5, 0, .1, .1]])
    assert analyze['visible'](row, 0, [[.5, .5, .1, .1]])
    (tmp_path / 'trial.json').write_text(json.dumps(dict(walls=[], movers=[dict(radius=.26)])))
    (tmp_path / 'result.json').write_text(json.dumps(dict(status='collision')))
    (tmp_path / 'poses.jsonl').write_text('[0,0,0,0,1,0]\n[0.2,0.08,0,0,0.57,0]\n')
    result = analyze['encounter'](tmp_path)
    assert result['speed_mps'] == pytest.approx(.4)
    assert result['gap_m'] == pytest.approx(-.01)
    assert result['fixed_gap_m'] == pytest.approx(.07)


def test_response_window():
    response = runpy.run_path(str(root / 'scripts/encounters.py'))['response']
    events = [[1., 'state', 1, 'Stop'], [1.01, 'wheel', .98, 0, 0],
              [1.02, 'cmd_vel', 0, 0], [1.06, 'wheel', 1.05, .2, 0],
              [1.25, 'state', 0, ''], [1.3, 'wheel', 1.29, 0, 0]]
    assert response(events, .9)['stops'] == 0
    stop = response(events, 1.1)
    assert stop['zero_receipt_s'] == 1.02
    assert stop['low_wheel_speed_stamp_s'] is None
    events.append([1.23, 'wheel', 1.22, -.005, 0])
    assert response(events, 1.1)['low_wheel_speed_stamp_s'] == 1.22
