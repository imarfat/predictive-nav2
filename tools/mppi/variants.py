"""Paired Gazebo development variants. Run again with the same path to resume."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_prefix

from report import summarize
from run import CASES, MODES, ROOT, fixture, layout

SEEDS = range(101, 109)
SCENES = tuple(c for c in CASES if c != 'turn')
HERE = Path(__file__).resolve()
LOCK = json.loads(next((ROOT / 'src/predictive_nav_bench/config').glob('*.lock.json')).read_text())


def variant(base, seed):
    if seed not in SEEDS or seed in LOCK['held_out_seeds'] + LOCK['development_seeds']:
        raise ValueError('Expected a fresh development seed')
    data = yaml.safe_load(base.read_text())
    scenes = data['scenarios']
    # Preserve the start pose used by the frozen AMCL configuration.
    scenes['static']['goal'][0] += random.Random(f'{seed}:static').uniform(-.45, .45)
    for case in SCENES:
        rng = random.Random(f'{seed}:{case}')
        for row in scenes[case]['movers']:
            row[5] *= rng.uniform(.85, 1.15)
            # Shift parallel lanes within the available rack clearance.
            axis = 1 if row[1] == row[3] else 0
            limit = dict(crossing=.35, head_on=.18, multiple=.04, occluded=.10, pair=.12)[case]
            offset = rng.uniform(-limit, limit)
            row[axis] += offset
            row[axis+2] += offset
    return yaml.safe_dump(data)


def launch(root, mode, case, seed):
    from launch import LaunchService
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node

    os.environ.setdefault('ROS_DOMAIN_ID', '89')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = f'variants_{time.time_ns()}'
    module = fixture(mode)
    module.ARGS.update(scenario=case, seed=str(seed), output=str(root / mode),
                       layout=str(root / f'layout-{seed}.yaml'))
    description = module.generate_launch_description()
    for package, executable in [('predictive_nav_tracking', 'tracker'),
                                ('predictive_nav_prediction', 'predictor')]:
        description.add_action(Node(package=package, executable=executable,
                                    parameters=[{'use_sim_time': True}]))
    if mode != 'standard':
        description.add_action(ExecuteProcess(cmd=[
            sys.executable, str(HERE.with_name('record.py')), str(root / mode / f'{case}-{seed}')]))
    service = LaunchService()
    service.include_launch_description(description)
    return service.run()


def prepare(root):
    base = Path(layout(fixture('standard'), root))
    expected = {}
    module = fixture('standard')
    for seed in SEEDS:
        path = root / f'layout-{seed}.yaml'
        path.write_text(variant(base, seed))
        for case in SCENES:
            scene = module.scenario(dict(module.ARGS, layout=str(path), scenario=case, seed=seed))
            expected[case, seed] = dict(scene, versions=LOCK['versions'], use_composition=False)
    for case in SCENES:
        if len({json.dumps(expected[case, s]['movers'] or expected[case, s]['goal'])
                for s in SEEDS}) != len(SEEDS):
            raise ValueError(f'Duplicate {case} variant')
    return expected


def validate(folder, scene, params):
    if (json.loads((folder / 'trial.json').read_text()) != scene
            or (folder / 'nav2.yaml').read_text() != params):
        raise RuntimeError(f'Scene, package versions or controller mismatch in {folder}')
    row = json.loads((folder / 'result.json').read_text())
    if any(row[k] != scene[k] for k in ('scenario', 'seed')):
        raise RuntimeError(f'Unexpected trial in {folder}')
    summarize([folder], gazebo=True)
    return row['status']


def run(root, report_only, modes=MODES):
    subprocess.run(['sha256sum', '--quiet', '-c', *[f'tools/{p}/frozen.sha256'
                    for p in ('tracking', 'prediction', 'mppi')]], cwd=ROOT, check=True)
    library = Path(get_package_prefix('predictive_nav_mppi')) / 'lib/libpredictive_critic.so'
    digest = hashlib.sha256(library.read_bytes() + HERE.read_bytes()).hexdigest()
    marker = root / 'variants.sha256'
    if not root.exists() and not report_only:
        root.mkdir(parents=True)
        marker.write_text(digest + '\n')
    if not marker.exists() or marker.read_text().strip() != digest:
        raise ValueError('Unknown suite or changed runner/plugin. Use a new directory.')
    with marker.open() as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        expected = prepare(root)
        params = {}
        with tempfile.TemporaryDirectory() as tmp:
            for mode in MODES:
                module = fixture(mode)
                for case in ('static', 'crossing'):
                    path, spec = module.generate_files(Path(tmp) / mode / case, dict(
                        module.ARGS, layout=str(root / 'layout-101.yaml'), scenario=case, seed=101), True)
                    key = 'dynamic' if spec['movers'] else 'static'
                    params[mode, key] = (path / 'nav2.yaml').read_text()
                    if spec != expected[case, 101] or (mode == 'standard' and
                            hashlib.sha256(params[mode, key].encode()).hexdigest() != LOCK['nav2'][key]):
                        raise RuntimeError('Unexpected benchmark versions or Nav2 configuration')
        paths = {m: [] for m in modes}
        total = len(expected) * len(modes)
        for (case, seed), scene in expected.items():
            for mode in modes:
                folder = root / mode / f'{case}-{seed}'
                paths[mode].append(folder)
                config = params[mode, 'dynamic' if scene['movers'] else 'static']
                if folder.exists() or report_only:
                    try:
                        validate(folder, scene, config)
                    except (ValueError, KeyError, TypeError, IndexError, FileNotFoundError):
                        if report_only:
                            raise
                        archive = root / 'incomplete' / mode / f'{folder.name}-{time.time_ns()}'
                        archive.parent.mkdir(parents=True, exist_ok=True)
                        folder.rename(archive)
                    else:
                        continue
                print(f'[{sum(map(len, paths.values()))}/{total}] {mode} {case}-{seed}', flush=True)
                subprocess.run([sys.executable, HERE, root, '--trial', mode, case, str(seed)], check=True)
                print(validate(folder, scene, config), flush=True)
        print(json.dumps({m: summarize(paths[m], gazebo=True) for m in modes}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--critic-only', action='store_true',
                        help='Run or report only the 48 Gaussian critic trials')
    parser.add_argument('--report', action='store_true')
    parser.add_argument('--trial', nargs=3, help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = args.output.resolve()
    if args.trial:
        mode, case, seed = args.trial
        if mode not in MODES or case not in SCENES or int(seed) not in SEEDS:
            parser.error('Invalid development trial')
        sys.exit(launch(root, mode, case, int(seed)))
    run(root, args.report, ('gaussian',) if args.critic_only else MODES)
