"""Replay the observed development suite for all three controllers in Gazebo."""
import argparse
from collections import Counter
import fcntl
import hashlib
import json
import math
from pathlib import Path
import os
import runpy
from statistics import mean
import subprocess
import sys
import time

import yaml
from ament_index_python.packages import get_package_prefix

from report import latency
from variants import LOCK, MODES, ROOT, fixture
from encounters import AISLE, PLAZA, extra, scripted

HERE = Path(__file__).resolve()
BENCH = ROOT / 'src/predictive_nav_bench'
CHECK = runpy.run_path(str(BENCH / 'scripts/report.py'))
RESERVED = tuple(LOCK['held_out_seeds'])
SEEDS = RESERVED + PLAZA + AISLE
BASE = BENCH / 'config/held_out.yaml'



def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify():
    subprocess.run(['sha256sum', '--quiet', '-c', *[f'tools/{p}/frozen.sha256'
                    for p in ('tracking', 'prediction', 'mppi')], 'tools/mppi/evaluation.sha256'],
                   cwd=ROOT, check=True)
    for name, value in LOCK['config'].items():
        if digest(BENCH / 'config' / name) != value:
            raise RuntimeError(f'Configuration mismatch: {name}')
    files = {'mppi': ['libpredictive_critic.so'], 'tracking': ['predictive_nav_tracking/tracker'],
             'prediction': ['predictive_nav_prediction/predictor'],
             'bench': ['libtimed_controller.so', 'predictive_nav_bench/trial']}
    return {name: digest(Path(get_package_prefix('predictive_nav_' + pkg)) / 'lib' / name)
            for pkg, names in files.items() for name in names}


def layout(seed):
    if seed in RESERVED:
        return BASE.read_text()
    return extra(seed, yaml.safe_load(BASE.read_text()))


def launch(root, mode, case, seed):
    from launch import LaunchService
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node

    os.environ.setdefault('ROS_DOMAIN_ID', '89')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = f'evaluation_{time.time_ns()}'
    module = scripted(fixture(mode))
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


def schedule():
    for index, seed in enumerate(SEEDS):
        for j, case in enumerate(yaml.safe_load(layout(seed))['scenarios']):
            k = (index * 5 + j) % len(MODES)
            for mode in MODES[k:] + MODES[:k]:
                yield mode, case, seed


def prepare(root):
    import tempfile
    modules = {m: fixture(m) for m in MODES}
    base = scripted(modules['standard'])
    with tempfile.TemporaryDirectory() as tmp:
        for case in ('static', 'crossing'):
            path, spec = base.generate_files(Path(tmp) / case, dict(base.ARGS, scenario=case), True)
            kind = 'dynamic' if spec['movers'] else 'static'
            if spec['versions'] != LOCK['versions'] or digest(path / 'nav2.yaml') != LOCK['nav2'][kind]:
                raise RuntimeError('Frozen package versions or Nav2 baseline mismatch')
    scenes, configs = {}, {}
    for seed in SEEDS:
        path = root / f'layout-{seed}.yaml'
        text = layout(seed)
        if path.exists() and path.read_text() != text:
            raise RuntimeError(f'Changed layout: {path}')
        if not path.exists():
            path.write_text(text)
        for case in yaml.safe_load(text)['scenarios']:
            spec = base.scenario(dict(base.ARGS, scenario=case, seed=seed, layout=str(path)))
            scenes[case, seed] = dict(spec, versions=LOCK['versions'], use_composition=False)
            kind = tuple(spec['start'])
            for mode, module in modules.items():
                if (mode, kind) not in configs:
                    configs[mode, kind] = yaml.safe_dump(module.parameters(spec, True))
    return scenes, configs


def inspect(folder, scene, config):
    if json.loads((folder/'trial.json').read_text()) != scene or (folder/'nav2.yaml').read_text() != config:
        raise RuntimeError(f'Mismatched trial inputs: {folder}')
    row = CHECK['read_result'](folder, scene)
    errors = CHECK['process_errors'](folder, None)
    events = [json.loads(line) for line in (folder/'processes.jsonl').read_text().splitlines()]
    # The evaluator finished first. Keep its outcome even if gz needed SIGKILL on teardown.
    if errors and not (errors == ['gz-1 exit -9'] and events[0]['code'] == 0
                       and events[-1]['process'] == 'gz-1' and not events[-1]['first']):
        raise ValueError(str(errors))
    stats = []
    if folder.parent.name != 'standard':
        for line in (folder/'critic.csv').read_text().splitlines():
            ms, count, stamp = map(float, line.split(','))
            if not all(math.isfinite(x) and x >= 0 for x in (ms, count, stamp)):
                raise ValueError('Invalid critic timing')
            stats.append((ms, count))
        if not stats or (scene['movers'] and not any(n for _, n in stats)):
            raise ValueError('Missing critic diagnostics')
    if not row['controller_ms']:
        raise ValueError('Missing controller timings')
    return dict(row, stats=stats, shutdown_warning=bool(errors))


def summary(rows):
    ok = [r for r in rows if r['success']]
    return dict(trials=len(rows), outcomes=dict(Counter(r['status'] for r in rows)),
                success_rate=len(ok)/len(rows), collision_rate=mean(int(r['collision']) for r in rows),
                mean_gap_m=mean(r['min_clearance_m'] for r in rows),
                worst_gap_m=min(r['min_clearance_m'] for r in rows),
                successful_time_s=mean(r['completion_s'] for r in ok) if ok else None,
                successful_path_m=mean(r['path_length_m'] for r in ok) if ok else None,
                recoveries=sum(len(r['recovery_times_s']) for r in rows),
                controller_ms=latency([x for r in rows for x in r['controller_ms']]),
                active_critic_ms=latency([x for r in rows for x,n in r['stats'] if n]),
                failures=[f"{r['scenario']}-{r['seed']} {r['status']}" for r in rows if not r['success']],
                shutdown_warnings=[f"{r['scenario']}-{r['seed']}" for r in rows if r['shutdown_warning']])


def run(root, action, modes=MODES):
    binaries = verify()
    root.mkdir(exist_ok=True, parents=True)
    with (root/'.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        marker = root/'manifest.json'
        plan = [trial for trial in schedule() if trial[0] in modes]
        signature = json.dumps(dict(binaries=binaries, freeze=digest(HERE.with_name('evaluation.sha256')),
                                    trials=plan), indent=2)
        if not marker.exists() and not any(p.name != '.lock' for p in root.iterdir()):
            marker.write_text(signature)
        if not marker.exists() or marker.read_text() != signature:
            raise RuntimeError('Output belongs to a different build or schedule')
        scenes, configs = prepare(root)
        print(f'Validated {len(scenes)} configurations, {len(plan)} trials.', flush=True)
        if action == 'check':
            return
        rows = {m: [] for m in modes}
        for i, (mode, case, seed) in enumerate(plan, 1):
            folder = root/mode/f'{case}-{seed}'
            scene = scenes[case, seed]
            config = configs[mode, tuple(scene['start'])]
            for attempt in range(3):
                if folder.exists():
                    try:
                        row = inspect(folder, scene, config)
                    except (ValueError, KeyError, TypeError, IndexError, FileNotFoundError) as exc:
                        if action == 'report' or attempt == 2:
                            raise
                        archive = root/'incomplete'/mode/f'{folder.name}-{time.time_ns()}'
                        archive.parent.mkdir(parents=True, exist_ok=True)
                        folder.rename(archive)
                        print(f'Archived {archive}: {exc}', flush=True)
                    else:
                        rows[mode].append(row)
                        if action != 'report':
                            print(f'[{i}/{len(plan)}] {mode} {folder.name} {row["status"]}', flush=True)
                        break
                if action == 'report' or attempt == 2:
                    raise RuntimeError(f'Incomplete trial: {folder}')
                log = root/'logs'/mode/f'{folder.name}.log'
                log.parent.mkdir(parents=True, exist_ok=True)
                print(f'[{i}/{len(plan)}] Running {mode} {folder.name} ({log})', flush=True)
                with log.open('a') as output:
                    subprocess.run([sys.executable, HERE, root, '--trial', mode, case, str(seed)],
                                   stdout=output, stderr=subprocess.STDOUT)
        if verify() != binaries:
            raise RuntimeError('Installed binaries changed during evaluation')
        report = {name: {m: summary([r for r in rows[m] if r['seed'] in seeds]) for m in modes}
                  for name, seeds in [('overall', SEEDS), ('reserved', RESERVED),
                                      ('plaza', PLAZA), ('aisle', AISLE)]}
        report['by_case'] = {
            case: {m: summary([r for r in rows[m] if r['scenario'] == case]) for m in modes}
            for case in sorted({c for c, _ in scenes})}
        (root/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report['overall'], indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--critic-only', action='store_true',
                        help='Run the same 50 development cases with Gaussian scoring only')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check', action='store_true')
    group.add_argument('--report', action='store_true')
    group.add_argument('--trial', nargs=3, help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = args.output.resolve()
    if args.trial:
        mode, case, seed = args.trial
        if (mode, case, int(seed)) not in schedule():
            parser.error('Unscheduled trial')
        sys.exit(launch(root, mode, case, int(seed)))
    run(root, 'check' if args.check else 'report' if args.report else 'run',
        ('gaussian',) if args.critic_only else MODES)
