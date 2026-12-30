"""Run one isolated launch process group at a time and retain every outcome."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from report import print_report, process_errors, read_result

SCENARIOS = ('static', 'crossing', 'head_on', 'multiple', 'occluded')
# 120 s startup + 390 s trial watchdog + cancellation and lifecycle teardown.
WALL_LIMIT = 600


def group_exists(pid):
    try:
        os.killpg(pid, 0)
    except ProcessLookupError:
        return False
    return True


def cleanup(proc, errors):
    """Only signal the process group created for this invocation."""
    proc.poll()
    if not group_exists(proc.pid):
        return True
    if proc.returncode is not None:
        errors.append('launch left child processes')
    for sig, grace in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            proc.wait()
            return True
        errors.append(f'supervisor sent {sig.name}')
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            proc.poll()
            if not group_exists(proc.pid):
                return True
            time.sleep(0.1)
    errors.append('cleanup unconfirmed, remaining trials not started')
    return False


def run_one(root, name, seed, entry):
    command = ['ros2', 'launch', 'predictive_nav_bench', 'baseline.launch.py',
               f'scenario:={name}', f'seed:={seed}', f'output:={root}', 'headless:=true']
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               GZ_PARTITION=f'predictive_{os.getpid()}_{name}_{seed}')
    env.setdefault('ROS_DOMAIN_ID', '73')
    proc = subprocess.Popen(command, env=env, start_new_session=True)
    entry['group_exited'] = False  # Clear the interlock only after confirming group exit.
    folder = root / f'{name}-{seed}'
    deadline = time.monotonic() + WALL_LIMIT
    try:
        while proc.poll() is None:
            now = time.monotonic()
            if (folder / 'processes.jsonl').exists():
                deadline = min(deadline, now + 25)
            elif (folder / 'result.json').exists():
                deadline = min(deadline, now + 65)
            if now >= deadline:
                entry['errors'].append('launch wall timeout')
                break
            try:
                proc.wait(timeout=0.25)
            except subprocess.TimeoutExpired:
                continue
    finally:
        entry['group_exited'] = cleanup(proc, entry['errors'])
        entry['launch_code'] = proc.returncode
        if proc.returncode != 0:
            entry['errors'].append(f'launch exit {proc.returncode}')


def save(root, schedule):
    temp = root / 'suite.tmp'
    temp.write_text(json.dumps(schedule, indent=2) + '\n')
    temp.replace(root / 'suite.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, nargs='?',
                        default=Path(datetime.now(timezone.utc).strftime('runs/dev-%Y%m%dT%H%M%SZ')))
    parser.add_argument('seeds', type=int, nargs='*', default=[42])
    parser.add_argument('--scenario', choices=SCENARIOS,
                        help='Limit the sweep to one scenario for quick infrastructure checks')
    args = parser.parse_args()
    scenarios = [args.scenario] if args.scenario else SCENARIOS
    if len(set(args.seeds)) != len(args.seeds) or not all(0 <= s < 2**31 for s in args.seeds):
        parser.error('seeds must be unique integers in [0, 2147483647]')
    root = args.output.resolve()
    try:
        root.mkdir(parents=True)
    except OSError as exc:
        parser.error(str(exc))
    schedule = {f'{name}-{seed}': dict(scenario=name, seed=seed, state='pending', errors=[])
                for seed in args.seeds for name in scenarios}
    save(root, schedule)
    interrupted = False
    for key, entry in schedule.items():
        print(f'Running {key}', flush=True)
        entry['state'] = 'running'
        save(root, schedule)
        try:
            run_one(root, entry['scenario'], entry['seed'], entry)
        except OSError as exc:
            entry['errors'].append(str(exc))
        except KeyboardInterrupt:
            interrupted = True
            entry['errors'].append('interrupted by operator')
        entry['state'] = 'finished'
        entry['errors'] = process_errors(root / key, entry)
        entry['clean'] = entry.get('group_exited', False) and not entry['errors']
        try:
            status = read_result(root / key, entry)['status']
        except (OSError, ValueError, KeyError) as exc:
            status = f'invalid or incomplete: {exc}'
            entry['clean'] = False
        entry['measurement'] = status
        save(root, schedule)
        print(f"{key}: {status}, launch exit {entry.get('launch_code')}", flush=True)
        for issue in entry['errors']:
            print(f'{key} infrastructure error: {issue}', flush=True)
        if interrupted or entry.get('group_exited') is False:
            break
    code = print_report(root)
    return 130 if interrupted else code


if __name__ == '__main__':
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    raise SystemExit(main())
