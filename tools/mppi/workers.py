"""Run the observed Gaussian suite in isolated Gazebo workers."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import yaml

import gaussian200 as suite

PILOT = 20
WORKERS = 4
# Original manifests predate the worker count and always used four slots.
FOUR_SLOT_RUNNER = '376116eba21f11de964b6043c4b4120f889928eec163c2703a55a669d370cd35'


def write(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2) + '\n')
    tmp.replace(path)


def prepare(root, base, workers):
    module = suite.scripted(suite.bench.fixture('gaussian'))
    plan = list(suite.schedule())
    signature = dict(binaries=suite.bench.verify(), generator=suite.bench.digest(suite.HERE),
                     benchmark=suite.bench.digest(suite.bench.HERE.with_name('evaluation.sha256')),
                     runner=suite.bench.digest(Path(__file__)), workers=workers,
                     base_domain=base, trials=[list(c) for c in plan])
    marker = root/'workers.json'
    if not marker.exists() and not any(p.name != '.lock' for p in root.iterdir()):
        write(marker, signature)
    saved = json.loads(marker.read_text()) if marker.exists() else {}
    if saved.get('runner') == FOUR_SLOT_RUNNER and 'workers' not in saved:
        saved.update(workers=4, runner=signature['runner'])
    if saved != signature:
        raise RuntimeError('Choose a separate output directory for each build, worker count and schedule')
    jobs = []
    for case in plan:
        scene = suite.build(module, root, *case)
        jobs.append((scene, yaml.safe_dump(module.parameters(scene, True))))
    if (len(jobs) != 200 or len({s['seed'] for s, _ in jobs}) != 200 or
            len({json.dumps(s['walls']) for s, _ in jobs}) != 200):
        raise RuntimeError('Expected 200 distinct seeds and layouts')
    return jobs, signature['binaries']


def launch(root, log, seed, domain, stop):
    # evaluate.launch sets a unique GZ_PARTITION before launching each process tree.
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_LOG_DIR=str(log.with_suffix('.ros')), OPENBLAS_NUM_THREADS='1')
    with log.open('a') as stream:
        proc = subprocess.Popen([sys.executable, suite.HERE, root, '--trial', str(seed)],
                                env=env, stdout=stream, stderr=subprocess.STDOUT,
                                start_new_session=True)
        while proc.poll() is None:
            if stop.wait(.25):
                for sig, grace in ((signal.SIGINT, 25), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
                    try:
                        os.killpg(proc.pid, sig)
                        proc.wait(timeout=grace)
                        break
                    except ProcessLookupError:
                        break
                    except subprocess.TimeoutExpired:
                        continue
                raise InterruptedError('Launch interrupted')


def worker(root, jobs, slot, count, base, stop, report):
    logdir = root/'logs'/f'worker-{slot+1}'
    logdir.mkdir(parents=True, exist_ok=True)
    rows = []
    for scene, config in jobs[slot::count]:
        if stop.is_set():
            raise InterruptedError('Stopped')
        seed = scene['seed']
        name = f"{scene['scenario']}-{seed}"
        folder = root/'gaussian'/name
        log = logdir/f'{name}.log'
        if folder.exists():
            try:
                row = suite.inspect(folder, scene, config)
            except (ValueError, KeyError, TypeError, IndexError, FileNotFoundError) as exc:
                if report:
                    raise
                archive = root/'incomplete'/f'{name}-{time.time_ns()}'
                archive.parent.mkdir(exist_ok=True)
                folder.rename(archive)
                print(f'Archived {archive} ({exc})', flush=True)
        if not folder.exists():
            if report:
                raise RuntimeError(f'Missing {folder}')
            print(f'[worker {slot+1}] Starting {name}', flush=True)
            launch(root, log, seed, base+slot, stop)
            try:
                row = suite.inspect(folder, scene, config)
            except Exception as exc:
                raise RuntimeError(f'Unhealthy trial {name}, see {log}: {exc}') from exc
            print(f'[worker {slot+1}] {name} {row["status"]}', flush=True)
        rows.append(row)
    return rows


def execute(root, jobs, count, base, stop, report=False):
    # Include startup and teardown in throughput. Keep interrupted sessions separate.
    started = time.monotonic()
    with ThreadPoolExecutor(max_workers=count) as pool:
        futures = [pool.submit(worker, root, jobs, i, count, base, stop, report)
                   for i in range(count)]
        try:
            rows = [r for f in as_completed(futures) for r in f.result()]
        except BaseException:
            stop.set()
            raise
    seconds = time.monotonic()-started
    rows.sort(key=lambda r: r['seed'])
    if [r['seed'] for r in rows] != sorted(s['seed'] for s, _ in jobs):
        raise RuntimeError('Incomplete or duplicate trial results')
    stats = suite.bench.summary(rows)
    stats['real_time_factor'] = sum(r['elapsed_s'] for r in rows)/sum(r['wall_s'] for r in rows)
    stats['no_tracks'] = [r['seed'] for r in rows if r['no_tracks']]
    return stats, seconds


def run(root, action, base, workers):
    jobs, binaries = prepare(root, base, workers)
    print(f'Validated {len(jobs)} cases across {workers} workers.', flush=True)
    if action == 'check':
        return
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    pilot = root/'pilot.json'
    if action in ('full', 'compare') and not pilot.exists():
        raise RuntimeError('Complete --pilot first')
    count = 1 if action == 'compare' else workers
    dest = root/('serial' if count == 1 else 'parallel')
    dest.mkdir(exist_ok=True)
    subset = jobs[:PILOT] if action in ('pilot', 'compare') else jobs
    report = action == 'report'
    if not report:
        # Fail before launching ROS if the host cannot use Gazebo Transport.
        if subprocess.run(['gz', 'topic', '-l'], stdout=subprocess.DEVNULL, timeout=15).returncode:
            raise SystemExit('Gazebo Transport unavailable. No simulations started.')
    fresh = not (dest/'gaussian').exists() and not (dest/'logs').exists()
    for scene, _ in subset:
        layout = f"layout-{scene['seed']}.yaml"
        if (dest/layout).exists() and (dest/layout).read_bytes() != (root/layout).read_bytes():
            raise RuntimeError(f'Layout mismatch: {dest/layout}')
    stats, seconds = execute(dest, subset, count, base, stop, report)
    stats['workers'] = count
    if stop.is_set() or suite.bench.verify() != binaries:
        raise RuntimeError('Interrupted or installed build changed')
    output = root/({'pilot': 'pilot', 'compare': 'serial'}.get(action, 'summary')+'.json')
    if fresh:
        stats['batch_seconds'] = seconds
    elif output.exists():
        stats['batch_seconds'] = json.loads(output.read_text()).get('batch_seconds')
    if action in ('pilot', 'compare') and stats.get('batch_seconds'):
        stats['trials_per_hour'] = len(subset)*3600/stats['batch_seconds']
    write(output, stats)
    print(json.dumps(stats, indent=2))
    if action == 'compare':
        parallel = json.loads(pilot.read_text())
        for label, result in [('serial', stats), ('parallel', parallel)]:
            timing = result['controller_ms']
            print(f"{label}: RTF {result['real_time_factor']:.3f}, p99 {timing['p99']:.2f} ms, "
                  f"over 50 ms {timing['over_50']}/{timing['calls']}, {result['outcomes']}")
        if parallel.get('batch_seconds') and stats.get('batch_seconds'):
            print(f"Throughput speedup: {stats['batch_seconds']/parallel['batch_seconds']:.2f}x")
        else:
            print('Interrupted batch, throughput comparison unavailable.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--base-domain', type=int, default=89, choices=range(0, 98), metavar='0-97')
    parser.add_argument('--workers', type=int, default=WORKERS, choices=range(2, 9))
    mode = parser.add_mutually_exclusive_group(required=True)
    for name in ('check', 'pilot', 'compare', 'full', 'report'):
        mode.add_argument('--'+name, dest='action', action='store_const', const=name)
    args = parser.parse_args()
    if args.base_domain + args.workers > 101:
        parser.error('Choose a lower base domain so that the last worker uses domain 100 or below')
    directory = args.output.resolve()
    directory.mkdir(exist_ok=True, parents=True)
    with (directory/'.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run(directory, args.action, args.base_domain, args.workers)
