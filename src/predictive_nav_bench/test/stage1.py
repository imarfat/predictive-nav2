#!/usr/bin/env python3
"""Run the in-process development benchmark. Keep it separate from Gazebo suites."""
import argparse
import hashlib
import json
from pathlib import Path
import runpy
import subprocess
from statistics import mean

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH = runpy.run_path(str(PACKAGE / 'launch/baseline.launch.py'))
CASES = ('static', 'crossing', 'head_on', 'multiple', 'occluded')


def run(binary, folder, mode):
    params = folder / 'nav2.yaml'
    with (folder / f'{mode}.log').open('w') as log:
        subprocess.run([binary, folder, '--' + mode, '--ros-args', '--params-file', params],
                       stdout=log, stderr=subprocess.STDOUT, check=True, timeout=90)
    prefix = mode.upper() + ' '
    lines = (folder / f'{mode}.log').read_text().splitlines()
    return json.loads(next(line[len(prefix):] for line in lines if line.startswith(prefix)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--binary', type=Path, default=Path('build/predictive_nav_bench/check_nav'))
    args = parser.parse_args()
    config = PACKAGE / 'config'
    lock = json.loads((config / 'stage1.lock.json').read_text())
    for name, digest in lock['config'].items():
        if hashlib.sha256((config / name).read_bytes()).hexdigest() != digest:
            parser.error(f'{name} differs from Stage 1 lock')
    args.output.mkdir(parents=True)
    schedule = [(case, seed) for seed in lock['development_seeds'] for case in CASES]
    report = dict(backend='in-process', schedule=schedule, trials={})
    path = args.output / 'summary.json'
    path.write_text(json.dumps(report, indent=2) + '\n')
    for case, seed in schedule:
        key = f'{case}-{seed}'
        folder = args.output / key
        inputs = dict(LAUNCH['ARGS'], scenario=case, seed=seed)
        _, spec = LAUNCH['generate_files'](folder, inputs, True)
        digest = hashlib.sha256((folder / 'nav2.yaml').read_bytes()).hexdigest()
        expected = lock['nav2']['dynamic' if spec['movers'] else 'static']
        if digest != expected or spec['versions'] != lock['versions']:
            parser.error(f'{key} parameters or package versions differ from Stage 1 lock')
        if 'brake' not in report:
            report['brake'] = run(args.binary, folder, 'brake')
        row = run(args.binary, folder, 'stage1')
        row['nav2_sha256'] = digest
        report['trials'][key] = row
        print(key, row['status'], round(row['min_clearance_m'], 3), row['stop_ticks'],
              row['approach_ticks'], flush=True)
        path.write_text(json.dumps(report, indent=2) + '\n')
    rows = list(report['trials'].values())
    completed = [r['completion_s'] for r in rows if r['success']]
    report['aggregate'] = dict(
        successes=len(completed), collisions=sum(r['collision'] for r in rows),
        timeouts=sum(r['status'] == 'timeout' for r in rows),
        mean_completion_s=mean(completed) if completed else None,
        mean_path_m=mean(r['path_length_m'] for r in rows),
        mean_controller_ms=mean(r['controller_mean_ms'] for r in rows),
        calls=sum(r['controller_calls'] for r in rows),
        over_50ms=sum(r['calls_over_50ms'] for r in rows))
    print(report['aggregate'])
    path.write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
