#!/usr/bin/env python3
"""Replay development sensors in a separate process, then score against recorded poses."""
import argparse
import json
import math
from pathlib import Path
import subprocess

import numpy as np
from scipy.optimize import linear_sum_assignment
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src/predictive_nav_bench/config'
OFFSET = -0.064  # recording rig, base_footprint -> base_scan
GATE = .40


def rotate(xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]]) @ xy


def sensors(folder):
    events = [json.loads(line) for line in (folder / 'safety.jsonl').read_text().splitlines()]
    odom = np.array([e[2:] for e in events if e[1] == 'odom'])
    scans = [e for e in events if e[1] == 'scan']
    if len(odom) < 2 or not scans or np.any(np.diff(odom[:, 0]) < 0):
        raise ValueError(f'Incomplete or unordered sensor log in {folder}')
    # Integrate EKF body twist. Interpolate speeds at each scan boundary.
    stamps = np.array([e[2] for e in scans])
    if np.any(np.diff(stamps) <= 0):
        raise ValueError("Non-increasing scan time")
    times = np.unique(np.r_[0, odom[:, 0], stamps])
    dt = np.diff(times)
    if max(np.diff(odom[:, 0])) > .15 or stamps[-1] > odom[-1, 0] + .15:
        raise ValueError('Odometry gap')
    v, w = [np.interp(times[:-1] + dt/2, odom[:, 0], a) for a in odom[:, 1:].T]
    yaw = np.r_[0, np.cumsum(w*dt)]
    mid = yaw[:-1] + w*dt/2
    x = np.r_[0, np.cumsum(v*dt*np.cos(mid))] + OFFSET*np.cos(yaw)
    y = np.r_[0, np.cumsum(v*dt*np.sin(mid))] + OFFSET*np.sin(yaw)
    lines = []
    for e, j in zip(scans, np.searchsorted(times, stamps)):
        values = [e[2], x[j], y[j], yaw[j], *e[3:7], len(e[7]), *(r or 0 for r in e[7])]
        lines.append(' '.join(map(str, values)))
    return scans, '\n'.join(lines) + '\n'


def replay(binary, stream):
    stdout = subprocess.run([binary], input=stream, text=True, capture_output=True,
                            check=True, timeout=60).stdout
    for line in stdout.splitlines():
        a = np.fromstring(line, sep=' ')
        yield a[0], a[1], a[3:].reshape(-1, 11)


def reference(folder, scans, spec):
    rows = np.array([json.loads(l) for l in (folder / 'poses.jsonl').read_text().splitlines()])
    start = np.array(spec['start'])
    rows[:, 3] = np.unwrap(rows[:, 3])
    def at(t):
        return np.array([np.interp(t, rows[:, 0], col) for col in rows[:, 1:].T])
    for scan in scans:
        t, angle, step, low, high, ranges = scan[2:]
        a = angle + np.arange(len(ranges))*step
        r = np.array(ranges, dtype=float)
        pose = at(t)
        laser = pose[:2] + rotate([OFFSET, 0], pose[2])
        hits = laser[:, None] + rotate([r*np.cos(a), r*np.sin(a)], pose[2])
        left, right = max(t-.1, rows[0, 0]), min(t+.1, rows[-1, 0])
        velocity = (at(right) - at(left))/(right-left)
        targets = {}
        for i, mover in enumerate(spec['movers']):
            sl = slice(3+2*i, 5+2*i)
            pos, vel = pose[sl], velocity[sl]
            if np.linalg.norm(vel) < .18 or np.linalg.norm(pos-laser) > 10:
                continue
            err = np.abs(np.linalg.norm(hits-pos[:, None], axis=0) - mover['radius'])
            seen = np.count_nonzero((r >= low) & (r <= high) & (err <= .04)) >= 5
            targets[i] = (rotate(pos-start[:2], -start[2]), rotate(vel, -start[2]),
                          mover['radius'], seen)
        yield t, targets


def score(scans, truth, outputs, fresh_ids=None):
    errors, timing, last, first, acquired = [], [], {}, {}, {}
    switches = fragments = matched = visible = moving = emitted = fresh = supported = 0
    longest_miss = 0
    missed = {}
    coasts = measured = inside = 0
    normalized = []
    for k, ((t, targets), (wall, cpu, tracks)) in enumerate(zip(truth, outputs, strict=True)):
        timing.append([wall, cpu])
        moving += len(targets)
        emitted += len(tracks)
        coasts += int(tracks[:, 6].sum())
        keys = list(targets)
        for i, (_, _, _, seen) in targets.items():
            visible += int(seen)
            if seen:
                first.setdefault(i, t)
        cost = np.zeros((len(keys), len(tracks)))
        for j, i in enumerate(keys):
            cost[j] = np.linalg.norm(tracks[:, 1:3]-targets[i][0], axis=1)
        pairs = linear_sum_assignment(np.where(cost <= GATE, cost, 1e6))
        found = set()
        for j, b in zip(*pairs):
            if cost[j, b] > GATE:
                continue
            i = keys[j]
            found.add(i)
            pos, vel, radius, seen = targets[i]
            tr = tracks[b]
            if fresh_ids is not None and not tr[6]:
                fresh_ids[k, i] = int(tr[0])
            matched += 1
            measured += int(not tr[6])
            # Independent x and y filters with isotropic measurement noise.
            if not np.all(np.isfinite(tr)) or min(tr[7:11]) <= 0:
                raise ValueError('Invalid state or covariance')
            z = (np.r_[pos, vel] - tr[1:5])**2 / tr[7:11]
            normalized.append([z[:2].sum(), z[2:].sum()])
            inside += int(normalized[-1][0] <= 5.9915)
            supported += int(seen)
            fresh += int(seen and not tr[6])
            errors.append([cost[j, b], np.linalg.norm(tr[3:5]-vel), abs(tr[5]-radius)])
            if i in last:
                switches += int(last[i][0] != tr[0])
                fragments += int(last[i][1] != k-1)
            if i in first:
                acquired.setdefault(i, round(t-first[i], 4))
            last[i] = (tr[0], k)
        for i in keys:
            missed[i] = 0 if i in found else missed.get(i, 0)+1
            longest_miss = max(longest_miss, missed[i])
    return dict(scans=len(scans), moving=moving, visible=visible, emitted=emitted,
                measured_matches=measured, measured_tracks=emitted-coasts, inside_ellipse=inside,
                matched=matched, supported=supported, fresh=fresh, coasting=coasts,
                switches=switches, fragments=fragments, longest_miss_scans=longest_miss,
                acquisition_s=acquired), errors, timing, normalized


def interruption(binary, stream, scans, truth, outputs, name):
    """Mask two successive scans at fixed times, independent of the recorded poses."""
    windows = {'crossing': 11., 'head_on': 6., 'multiple': 1.3, 'occluded': 10.}
    if name not in windows:
        return None
    k = next((j for j, scan in enumerate(scans) if scan[2] >= windows[name]), len(scans))
    if k < 1 or k+2 >= len(scans):
        return {'unavailable': True}
    i = 0  # first mover in each recorded encounter

    def match(n, ts):
        pos = truth[n][1][i][0]
        return next((int(tr[0]) for tr in ts if not tr[6] and
                     np.linalg.norm(tr[1:3]-pos) <= GATE), None)
    if i not in truth[k-1][1]:
        return {'unavailable': True}
    before = match(k-1, outputs[k-1][2])
    lines = stream.splitlines()
    for n in (k, k+1):
        header = lines[n].split()[:9]
        lines[n] = ' '.join(header + ['0']*int(header[-1]))
    masked = list(replay(binary, '\n'.join(lines)+'\n'))
    result = dict(mask_start_s=round(scans[k][2], 4), prior_id=before)
    for n in range(k+2, len(scans)):
        if i not in truth[n][1]:
            break
        after = match(n, masked[n][2])
        if after is not None:
            result.update(return_id=after, same_id=after == before,
                          delay_after_return_s=round(scans[n][2]-scans[k+2][2], 4))
            break
    return result


def summarize(cases, errors, timing, periods, normalized):
    total = {k: sum(c[k] for c in cases.values()) for k in next(iter(cases.values()))
             if k not in ('acquisition_s', 'longest_miss_scans', 'interruption')}
    wall, cpu = np.array(timing).T
    def ratio(a, b):
        return round(total[a]/total[b], 5) if total[b] else None
    summary = dict(total, precision=ratio('matched','emitted'), recall=ratio('matched','moving'),
                   detection_precision=ratio('measured_matches','measured_tracks'),
                   detection_recall=ratio('measured_matches','moving'),
                   position_ellipse_coverage=ratio('inside_ellipse','matched'),
                   visible_recall=ratio('supported','visible'), fresh_visible_recall=ratio('fresh','visible'),
                   median_period_s=round(np.median(periods), 4),
                   latency_us_p50_p95_p99_max=np.round(np.percentile(wall,[50,95,99,100]),3).tolist(),
                   mean_cpu_us=round(cpu.mean(),3), one_core_percent=round(cpu.mean()/np.mean(periods)/1e4,5))
    if errors:
        rmse = np.sqrt(np.mean(np.square(errors),axis=0))
        summary.update(zip(['position_rmse_m','velocity_rmse_mps','radius_rmse_m'], rmse.round(5)))
    acquisitions = [a for c in cases.values() for a in c['acquisition_s'].values()]
    summary['acquired'] = len(acquisitions)
    summary['median_acquisition_s'] = round(float(np.median(acquisitions)), 4) if acquisitions else None
    if normalized:
        for label, z in zip(('position', 'velocity'), np.asarray(normalized).T):
            summary[label + '_calibration'] = dict(
                mean_squared_mahalanobis=round(float(np.mean(z)), 4),
                coverage_50_90_95=[round(float(np.mean(z <= q)), 5)
                                   for q in (1.3863, 4.6052, 5.9915)])
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path)
    parser.add_argument('--binary', type=Path, default=ROOT/'build/predictive_nav_tracking/replay')
    parser.add_argument('--lock', type=Path, help='Benchmark lock file')
    args = parser.parse_args()
    if args.lock is None:
        args.lock, = CONFIG.glob('*.lock.json')
    lock = json.loads(args.lock.read_text())
    if set(lock['development_seeds']) & set(lock['held_out_seeds']):
        raise ValueError('Overlapping development and reserved seeds')
    dev = yaml.safe_load((CONFIG/'development.yaml').read_text())
    cases, errors, timing, periods, normalized = {}, [], [], [], []
    for seed in lock['development_seeds']:
        for name in dev['scenarios']:
            folder = args.suite/f'{name}-{seed}'
            spec = json.loads((folder/'trial.json').read_text())
            if (spec['walls'] != dev['walls'] or spec['scenario'] != name or spec['seed'] != seed
                    or spec['start'] != dev['scenarios'][name].get('start', dev['start'])):
                raise ValueError('Expected development layout')
            scans, stream = sensors(folder)
            out = list(replay(args.binary, stream))
            truth = list(reference(folder, scans, spec))
            counts, err, times, z = score(scans, truth, out)
            normalized.extend(z)
            counts['interruption'] = interruption(args.binary, stream, scans, truth, out, name)
            cases[folder.name] = counts
            errors.extend(err)
            timing.extend(times)
            periods.extend(np.diff([s[2] for s in scans]))
    summary = summarize(cases, errors, timing, periods, normalized)
    tests = [c['interruption'] for c in cases.values() if c['interruption']]
    summary['interruption_tests'] = len(tests)
    summary['same_id_on_return'] = sum(bool(t.get('same_id')) and
                                       t['delay_after_return_s'] == 0 for t in tests)
    print(json.dumps(dict(summary=summary, cases=cases), indent=2))


if __name__ == '__main__':
    main()
