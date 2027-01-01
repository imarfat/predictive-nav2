"""One isolated Gazebo development trial with the full navigation stack."""
import argparse
import os
from pathlib import Path
import runpy
import sys
import time

from launch import LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

from run import CASES, MODES, ROOT, fixture, layout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('mode', choices=MODES)
    parser.add_argument('case', choices=[case for case in CASES if case != 'turn'])
    parser.add_argument('seed', choices=[42, 43], type=int)
    args = parser.parse_args()
    root = args.output.resolve() / args.mode
    folder = root / f'{args.case}-{args.seed}'
    if folder.exists():
        parser.error(f'Trial already exists at {folder}')
    os.environ.setdefault('ROS_DOMAIN_ID', '89')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = f'comparison_{time.time_ns()}'
    module = fixture(args.mode)
    module.ARGS.update(scenario=args.case, seed=str(args.seed), output=str(root),
                       layout=layout(module, root))
    description = module.generate_launch_description()
    for package, executable in [('predictive_nav_tracking', 'tracker'),
                                ('predictive_nav_prediction', 'predictor')]:
        description.add_action(Node(package=package, executable=executable,
                                    parameters=[{'use_sim_time': True}]))
    if args.mode != 'standard':
        description.add_action(ExecuteProcess(cmd=[
            sys.executable, str(Path(__file__).with_name('record.py')), str(folder)]))
    service = LaunchService()
    service.include_launch_description(description)
    code = service.run()
    if code or not (folder / 'result.json').is_file():
        return code or 1
    check = runpy.run_path(str(ROOT / 'src/predictive_nav_bench/scripts/report.py'))
    result = check['read_result'](folder)
    errors = check['process_errors'](folder, None)
    if errors or not (folder / 'processes.jsonl').exists():
        raise RuntimeError(f'Incomplete trial or process errors in {folder}: {errors}')
    print(args.mode, args.case, args.seed, result['status'], flush=True)
    if args.mode != 'standard':
        stats = folder / 'critic.csv'
        if not stats.exists() or not stats.stat().st_size:
            raise RuntimeError('No critic diagnostics received')
        if args.case != 'static' and not any(float(r.split(',')[1]) for r in stats.read_text().splitlines()):
            raise RuntimeError('No aligned forecasts. Check tracking, prediction, clock and TF.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
