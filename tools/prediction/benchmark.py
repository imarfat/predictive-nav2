#!/usr/bin/env python3
"""Forecast evaluator. C++ gets time-stamped noisy sensor streams only."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import linear_sum_assignment
import yaml

from scenes import NAMES, positions, render

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools/tracking'))
from evaluate import CONFIG, reference, rotate, sensors

STEP_NS = 50_000_000
OFFSETS = np.arange(1, 57)*STEP_NS
H = OFFSETS*1e-9
MODELS = ('stationary', 'cv', 'predictor', 'cv_ignoring_age')
BINARY = ROOT/'build/predictive_nav_prediction/forecast_replay'


def replay(stream, lag, fixed=False):
    """Read one header per scan and one row per emitted obstacle."""
    delay = round(lag*1e9)
    command = [BINARY, str(delay)] + (["fixed"] if fixed else [])
    result = subprocess.run(command, input=stream, text=True, capture_output=True,
                            timeout=60, check=True)
    lines = iter(result.stdout.splitlines())
    for source in stream.splitlines():
        stamp, us, tracks, size = map(float, next(lines).split())
        if abs(float(source.split(' ', 1)[0])-stamp) > 1e-8:
            raise ValueError('Replay timestamp mismatch')
        forecasts = []
        for _ in range(int(size)):
            row = np.fromstring(next(lines), sep=' ')
            samples = row[8:].reshape(len(H), 6)
            if not np.array_equal(samples[:, 0], round(stamp*1e9)+delay+OFFSETS):
                raise ValueError('Expected controller timestamps')
            if not np.isfinite(row).all() or row[7] <= 0 or stamp+lag-row[6]*1e-9 > .700001:
                raise ValueError('Invalid or stale forecast')
            forecasts.append((row[:8], samples))
        yield stamp, us, int(tracks), forecasts
    if next(lines, None) is not None:
        raise ValueError('Unexpected replay output')


def errors(state, samples, truth, lag):
    pos, vel = state[1:3], state[3:5]
    forecast = samples[:, 1:3]
    paths = [np.broadcast_to(pos, truth.shape), pos+(H+lag)[:, None]*vel,
             forecast, pos+H[:, None]*vel]
    distances = np.linalg.norm(np.array(paths)-truth, axis=2)
    dx, dy = (forecast-truth).T
    xx, xy, yy = samples[:, 3:].T
    det = xx*yy-xy**2
    if np.any(det <= 0) or np.any(xx <= 0):
        raise ValueError('Non-positive covariance')
    d2 = (yy*dx*dx-2*xy*dx*dy+xx*dy*dy)/det
    return np.vstack((distances, d2, np.sqrt(5.99146*np.sqrt(det))))


def summarize(rows, detailed=False):
    if not rows:
        return {'origins': 0, 'full': 0}
    data = np.array(rows)
    full = data[np.isfinite(data[:, 0, -1])]
    result = dict(origins=len(rows), full=len(full))
    if len(full):
        result['ade_m'] = full[:, :4].mean(axis=(0, 2)).round(5).tolist()
        result['fde_m'] = full[:, :4, -1].mean(axis=0).round(5).tolist()
        result['coverage'] = [round(float(np.mean(full[:, 4] <= q)), 5)
                              for q in (1.38629, 4.60517, 5.99146)]
        result['mean_mahalanobis_squared'] = round(float(full[:, 4].mean()), 5)
    if detailed:
        result['horizons'] = {}
        for k in (3, 9, 19, 39, 55):
            d = data[:, :, k]
            d = d[np.isfinite(d[:, 0])]
            if len(d):
                result['horizons'][str(round(H[k], 2))] = dict(
                    count=len(d), error_m=d[:, :4].mean(axis=0).round(5).tolist(),
                    coverage95=round(float(np.mean(d[:, 4] <= 5.99146)), 5),
                    equivalent_radius95_m=round(float(d[:, 5].mean()), 5))
    return result


def score(outputs, current, future, lag, group, pool, stride=1, metric=errors, time_scale=1.):
    """Assign once at the source time. Future observations never change that assignment."""
    first, acquired, matches = {}, {}, {}
    emitted = matched = expired = 0
    latency = []
    for k, ((t, us, count, tracks), (ref_t, targets)) in enumerate(zip(outputs, current, strict=True)):
        if abs(t-ref_t) > 1e-7:
            raise ValueError('Reference timestamp mismatch')
        for j, (pos, visible) in targets.items():
            if visible:
                first.setdefault(j, (t, pos))
        emitted += len(tracks)
        expired += count-len(tracks)
        if tracks:
            latency.append(us)
        if not targets or not tracks:
            continue
        keys = list(targets)
        cost = np.array([[np.linalg.norm(targets[j][0]-s[1:3]) for s, _ in tracks] for j in keys])
        for a, b in zip(*linear_sum_assignment(np.where(cost <= .4, cost, 1e6))):
            if cost[a, b] > .4:
                continue
            j = keys[a]
            matched += 1
            state, samples = tracks[b]
            if j in first and j not in acquired:
                start, p = first[j]
                acquired[j] = [round(t-start, 4), round(float(np.linalg.norm(targets[j][0]-p)), 4)]
            truth = future(t+lag+H, j)
            row = metric(state, samples, truth, lag)
            pool['all'].append(row)
            pool[group].append(row)
            pool['coasting' if state[5] else 'fresh'].append(row)
            if j in first and abs(t-first[j][0]-acquired[j][0]) < 1e-5:
                pool['initial'].append(row)
            if group == 'brake' and 2 <= t*time_scale < 5:
                pool['during_braking'].append(row)
            if group == 'corner' and 2 <= t*time_scale < 4:
                pool['near_corner'].append(row)
            if k % stride == 0:
                matches[k//stride, j] = row
    return dict(emitted=emitted, matched=matched, expired=expired,
                acquisition_s_m=list(acquired.values())), matches, latency


def report(pool, cases, timings):
    acquisitions = [a for c in cases.values() for a in c['acquisition_s_m']]
    result = {k: sum(c[k] for c in cases.values()) for k in ('emitted', 'matched', 'expired')}
    result.update(runs=len(cases), acquisition_count=len(acquisitions),
                  acquisition_s_m_p50_max=np.round(np.percentile(acquisitions, [50, 100], axis=0), 5).tolist(),
                  active_us_p50_p95_max=np.round(np.percentile(timings, [50, 95, 100]), 3).tolist(),
                  metrics={k: summarize(rows, k == 'all') for k, rows in pool.items()})
    return result


def check_config(folder):
    params = yaml.safe_load((folder/'nav2.yaml').read_text())['controller_server']['ros__parameters']
    mppi = params['FollowPath']
    sensor = ET.parse(folder/'world.sdf').find(".//sensor[@type='gpu_lidar']")
    if (mppi['time_steps'], mppi['model_dt'], params['controller_frequency'],
            float(sensor.findtext('update_rate'))) != (len(H), STEP_NS/1e9, 20, 5):
        raise ValueError('Unexpected controller or sensor timing')


def recordings(suite, seeds):
    dev = yaml.safe_load((CONFIG/'development.yaml').read_text())
    for seed in seeds:
        for name in dev['scenarios']:
            folder = suite/f'{name}-{seed}'
            spec = json.loads((folder/'trial.json').read_text())
            if (spec['walls'] != dev['walls'] or spec['scenario'] != name or spec['seed'] != seed
                    or spec['start'] != dev['scenarios'][name].get('start', dev['start'])):
                raise ValueError('Expected development recording')
            check_config(folder)
            scans, stream = sensors(folder)
            rows = np.array([json.loads(l) for l in (folder/'poses.jsonl').read_text().splitlines()])
            start = np.array(spec['start'])

            def future(times, j, rows=rows, start=start):
                # Censor trial ends. Keep the mover in the target set after it stops.
                x, y = [np.interp(times, rows[:, 0], rows[:, i], left=np.nan, right=np.nan)
                        for i in (4+2*j, 5+2*j)]
                return rotate(np.array([x, y])-start[:2, None], -start[2]).T

            current = [(t, {j: (v[0], v[3]) for j, v in targets.items()})
                       for t, targets in reference(folder, scans, spec)]
            yield folder.name, name, stream, current, future


def recorded(suite, seeds, lag):
    common = {}
    pool, cases, timings = defaultdict(list), {}, []
    for key, name, stream, current, future in recordings(suite, seeds):
        cases[key], matches, us = score(replay(stream, lag), current, future, lag, name, pool)
        common.update({(key, k): row for k, row in matches.items()})
        timings.extend(us)
    return dict(report(pool, cases, timings), cases=cases), common


def synthetic(seeds, repeats=3):
    runs = {hz: (defaultdict(list), {}, []) for hz in (5, 10)}
    paired = {hz: [] for hz in runs}
    missing = {hz: defaultdict(list) for hz in runs}
    for name in NAMES:
        for seed in seeds:
            for i in range(repeats):
                lines, visible = render(name, seed, i)
                times = np.arange(161)/20
                xy = np.array([positions(name, t) for t in times])
                # Keep the stationary test as a negative control for the frozen tracker.
                current = [(k/10, {j: (p, visible[k, j]) for j, p in enumerate(xy[2*k])
                                    if name != 'stationary'}) for k in range(len(lines))]

                def future(t, j):
                    indices = np.rint(t*20).astype(int)
                    arr = np.full((len(t), 2), np.nan)
                    valid = indices < len(xy)
                    arr[valid] = xy[indices[valid], j]
                    return arr

                shared = {}
                for hz, (pool, cases, timing) in runs.items():
                    step = 10//hz
                    out = replay('\n'.join(lines[::step])+'\n', 0)
                    case, shared[hz], us = score(out, current[::step], future, 0, name, pool, hz//5)
                    cases[name, seed, i] = case
                    timing.extend(us)
                    if name.endswith('_screen'):
                        # Score availability independently from displacement errors.
                        missing[hz][name].append(sum((k, 0) not in shared[hz]
                                                      for k in range(10, 21)))
                for key in sorted(shared[5].keys() & shared[10].keys()):
                    for hz in paired:
                        paired[hz].append(shared[hz][key])
    result = {}
    for hz, (pool, cases, timing) in runs.items():
        pool['paired'] = paired[hz]
        result[str(hz)] = report(pool, cases, timing)
        result[str(hz)]['screen_missing_of_11_per_run'] = dict(missing[hz])
        result[str(hz)]['stationary_outputs'] = sum(c['emitted'] for key,c in cases.items()
                                                   if key[0] == 'stationary')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', type=Path, help='Also score these recorded development trials')
    args = parser.parse_args()
    lock, = CONFIG.glob('*.lock.json')
    split = json.loads(lock.read_text())
    seeds = split['development_seeds']
    if seeds != [42, 43] or set(seeds) & set(split['held_out_seeds']):
        raise ValueError('Development split changed')
    result = dict(models=MODELS, coverage_levels=[.5, .9, .95], step_ns=STEP_NS, steps=len(H),
                  seeds=seeds, synthetic_hz=synthetic(seeds))
    if args.suite:
        records, matched = {}, {}
        for ms in (0, 100, 200, 400):
            records[ms], matched[ms] = recorded(args.suite, seeds, ms/1000)
        keys = sorted(set.intersection(*(set(data) for data in matched.values())))
        full = [k for k in keys if all(np.isfinite(data[k][0, -1]) for data in matched.values())]
        for ms, data in matched.items():
            records[ms]['metrics']['paired'] = summarize([data[k] for k in full])
        result['recorded_lag_ms'] = records
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
