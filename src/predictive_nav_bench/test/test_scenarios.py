import json
import os
from pathlib import Path
import runpy
import subprocess
from xml.etree import ElementTree as ET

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
                        detail='fixture', recovery_times_s=[], min_clearance_m=-0.01,
                        completion_s=16 if status == 'success' else None)
            (folder / 'result.json').write_text(json.dumps(data))
    result = summarize(tmp_path)
    assert len(result['invalid_or_incomplete']) == 2
    assert result['success_rate'] == result['collision_rate'] == 1/3
    assert result['mean_completion_s'] == 16
