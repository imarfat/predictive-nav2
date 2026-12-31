#!/usr/bin/env python3
"""Paired development-only scan rates from independently rendered 10 Hz scenes."""
import argparse
import json
from pathlib import Path

import numpy as np

from evaluate import ROOT, replay, score, summarize

CASES = ('stationary', 'three_movers', 'crossing', 'short_screen', 'long_screen', 'turn')
STEP = 2*np.pi/360
ANGLES = np.arange(360)*STEP


def scene(name, t):
    """Return center, velocity and radius. Six seconds per scene."""
    if name == 'stationary':
        return [(2, 1, 0, 0, .23), (4, -1.5, 0, 0, .31), (-2, 0, 0, 0, .20)]
    if name == 'three_movers':
        return [(2+.5*t, 1.8, .5, 0, .22), (5-.6*t, -1.8, -.6, 0, .28),
                (-2, -2+.75*t, 0, .75, .25)]
    if name == 'crossing':
        # The nearer object briefly masks the other. The paths never touch.
        return [(2, -2.7+.9*t, 0, .9, .18), (3.3, 2.7-.9*t, 0, -.9, .19)]
    if name in ('short_screen', 'long_screen'):
        return [(3, -3+t, 0, 1, .22), (1.5, 0, 0, 0, .08 if name == 'short_screen' else .31)]
    if name == 'turn':
        return [(3+np.cos(t), np.sin(t), -np.sin(t), np.cos(t), .25)]
    raise ValueError(name)


def render(name, seed, repeat):
    # Generate every 100 ms. The 5 Hz stream uses exactly the even samples,
    # including the same measurement noise and pose errors at common times.
    rng = np.random.default_rng([seed, repeat, CASES.index(name)])
    result = []
    for k in range(60):
        t = k/10
        x, y, yaw = .10*t, .04*np.sin(t), .15*t
        if name.endswith('_screen'):
            x = y = yaw = 0.
        c, s = np.cos(ANGLES+yaw), np.sin(ANGLES+yaw)
        # Background walls, with foreground objects taking the nearest return.
        r = np.minimum((7-np.sign(c)*x)/np.maximum(abs(c), 1e-12),
                       (5-np.sign(s)*y)/np.maximum(abs(s), 1e-12))
        owner = np.full(360, -1)
        bodies = scene(name, t)
        for j, (px, py, vx, vy, radius) in enumerate(bodies):
            along = (px-x)*c + (py-y)*s
            disc = radius**2 - ((px-x)*s - (py-y)*c)**2
            distance = along - np.sqrt(np.maximum(0., disc))
            hit = (disc > 0) & (distance > 0) & (distance < r)
            owner[hit], r[hit] = j, distance[hit]
        r += rng.normal(0, .01, 360)
        r[rng.random(360) < .005] = 0
        # The C++ replay receives only noisy sensor pose and ranges.
        pose = np.array([x, y, yaw]) + rng.normal(0, [.005, .005, .002])
        header = [t, *pose, 0, STEP, .05, 12, 360]
        line = ' '.join(map(str, header)) + ' ' + ' '.join(map(str, np.round(r, 6)))
        targets = {j: (np.array([px, py]), np.array([vx, vy]), radius,
                       np.count_nonzero((owner == j) & (r > 0)) >= 5)
                   for j, (px, py, vx, vy, radius) in enumerate(bodies) if vx or vy}
        result.append((line, (t, targets)))
    return result


def recovery(truth, fresh_ids, target):
    """Compare measured IDs either side of the central loss of five-ray support."""
    middle = next(k for k, (t, _) in enumerate(truth) if t == 3.)
    if truth[middle][1][target][3]:
        raise ValueError('Expected occlusion at three seconds')
    start = max(k for k in range(middle) if truth[k][1][target][3])
    end = next(k for k in range(middle+1, len(truth)) if truth[k][1][target][3])
    before = next((fresh_ids[k, target] for k in range(start, -1, -1)
                   if (k, target) in fresh_ids), None)
    after = next((k for k in range(end, len(truth)) if (k, target) in fresh_ids), None)
    if before is None or after is None:
        return None
    return before == fresh_ids[after, target], truth[after][0] - truth[end][0]


def compare(binary, repeats=5):
    results = {}
    for rate in (5, 10):
        per_case = {}
        pooled, all_errors, all_times, all_z = {}, [], [], []
        common, common_errors = {}, []
        for name in CASES:
            cases, errors, timing, normalized, returns = {}, [], [], [], []
            for seed in (42, 43):
                for i in range(repeats):
                    rows = render(name, seed, i)[::10//rate]
                    lines, truth = zip(*rows)
                    out = list(replay(binary, '\n'.join(lines)+'\n'))
                    ids = {}
                    counts, err, times, z = score(rows, truth, out, ids)
                    if rate == 10:
                        # Keep all filter updates, score only timestamps shared with 5 Hz.
                        shared, shared_err, _, _ = score(rows[::2], truth[::2], out[::2])
                        common[name, seed, i] = shared
                        common_errors.extend(shared_err)
                    if name.endswith('_screen') or name == 'crossing':
                        returns.append(recovery(truth, ids, 1 if name == 'crossing' else 0))
                    cases[seed, i] = pooled[name, seed, i] = counts
                    errors.extend(err)
                    timing.extend(times)
                    normalized.extend(z)
            metrics = summarize(cases, errors, timing, [1/rate], normalized)
            metrics['runs'] = len(cases)
            metrics['runs_with_switch'] = sum(bool(c['switches']) for c in cases.values())
            metrics['runs_with_fragment'] = sum(bool(c['fragments']) for c in cases.values())
            if returns:
                valid = [item for item in returns if item is not None]
                metrics['occlusion'] = dict(
                    trials=len(returns), measured_on_both_sides=len(valid),
                    same_id=sum(same for same, _ in valid),
                    first_scan_same_id=sum(same and delay == 0 for same, delay in valid),
                    median_delay_s=round(float(np.median([d for _, d in valid])), 4)
                    if valid else None)
            per_case[name] = metrics
            all_errors.extend(errors)
            all_times.extend(timing)
            all_z.extend(normalized)
        per_case['pooled'] = summarize(pooled, all_errors, all_times, [1/rate], all_z)
        if common:
            tracked = sum(c['matched'] for c in common.values())
            targets = sum(c['moving'] for c in common.values())
            rmse = np.sqrt(np.mean(np.square(common_errors), axis=0))
            per_case['pooled']['at_5hz_timestamps'] = dict(
                matched=tracked, moving=targets, recall=round(tracked / targets, 5),
                position_rmse_m=round(float(rmse[0]), 5),
                velocity_rmse_mps=round(float(rmse[1]), 5))
        results[str(rate)] = per_case
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, default=ROOT/'build/predictive_nav_tracking/replay')
    print(json.dumps(compare(parser.parse_args().binary), indent=2))
