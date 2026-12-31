#!/usr/bin/env python3
"""Compare covariance estimates on identical, complete 5 Hz forecast origins."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from benchmark import CONFIG, H, errors, recordings, replay, score
from scenes import NAMES, bodies, render

DEVELOPMENT = (42, 43)
VALIDATION = (101, 102)
LEVELS = np.array([.50, .90, .95])
THRESHOLDS = -2*np.log1p(-LEVELS)
HORIZONS = (3, 9, 19, 39, 55)


def check_splits():
    lock, = CONFIG.glob('*.lock.json')
    split = json.loads(lock.read_text())
    if (tuple(split['development_seeds']) != DEVELOPMENT or set(DEVELOPMENT) & set(VALIDATION)
            or set(DEVELOPMENT + VALIDATION) & set(split['held_out_seeds'])):
        raise ValueError('Unexpected or overlapping splits')


def geometry_for(seed, repeat):
    if seed in DEVELOPMENT:
        return bodies, 1.
    if seed not in VALIDATION:
        raise ValueError('Unknown validation seed')
    # Different paths and maneuver times as well as independent ray noise.
    rate = (.82, .93, 1.06)[repeat] if seed == 101 else (.87, .96, 1.04)[repeat]
    theta = (.12 if seed == 101 else -.15) * (1+repeat/4)
    c, s = np.cos(theta), np.sin(theta)
    scale = 1.06 if seed == 101 else .92

    def transformed(name, t):
        return [(scale*(c*x+s*y), scale*(s*x-c*y), r)
                for x, y, r in bodies(name, rate*t)]
    return transformed, rate


def synthetic_inputs(seeds):
    for seed in seeds:
        for i in range(3):
            geometry, rate = geometry_for(seed, i)
            for name in NAMES:
                lines, visible = render(name, seed, i, geometry)
                size = 1 if name.endswith('_screen') else len(geometry(name, 0))
                xy = np.array([geometry(name, k/20)[:size] for k in range(161)])[:, :, :2]
                current = [(k/10, {j: (p, visible[k, j]) for j, p in enumerate(xy[2*k])
                                    if name != 'stationary'}) for k in range(0, 81, 2)]

                def future(t, j, xy=xy):
                    indices = np.rint(t*20).astype(int)
                    valid = indices < len(xy)
                    arr = np.full((len(t), 2), np.nan)
                    arr[valid] = xy[indices[valid], j]
                    return arr

                yield name, '\n'.join(lines[::2])+'\n', current, future, rate


def paired(a, b):
    """Compare every output before matching, including any false positives."""
    if a[0] != b[0] or a[2] != b[2] or len(a[3]) != len(b[3]):
        raise ValueError('Changed timestamp, track count or expiry')
    result = []
    for (state, fixed), (other, adaptive) in zip(a[3], b[3], strict=True):
        if not np.array_equal(state, other) or not np.array_equal(fixed[:, :3], adaptive[:, :3]):
            raise ValueError('Changed identity, footprint, observation, time or center')
        result.append((state, (fixed, adaptive)))
    return a[0], a[1], a[2], result


def compare(state, samples, truth, lag):
    fixed, adaptive = samples
    # Analytic diagnostic only. All other covariance terms stay identical.
    low = fixed.copy()
    low[:, [3, 5]] -= .15*(H[:, None]+lag)**3/3
    return np.array([errors(state, path, truth, lag)[[2, 4, 5]]
                     for path in (fixed, low, adaptive)])


def metrics(data):
    # Rows are [displacement, squared Mahalanobis distance, equal-area radius].
    err, d2, radius = data.reshape(-1, 3).T
    coverage = np.mean(d2[:, None] <= THRESHOLDS, axis=0)
    # radius^2 = chi2(2, .95) * sqrt(det(Sigma)).
    log_det_half = np.log(radius**2 / 5.99146)
    nll = np.log(2*np.pi) + log_det_half + .5*d2
    return np.round([*coverage, np.abs(coverage-LEVELS).mean(), radius.mean(),
                     np.pi*np.mean(radius**2), nll.mean(), d2.mean(), err.mean()], 6).tolist()


def summarize(rows):
    a = np.array(rows)
    full = a[np.isfinite(a[:, 0, 0, -1])]
    result = dict(matched=len(a), complete=len(full))
    if len(full):
        for model, x in zip(('fixed', 'low_fixed', 'adaptive'), full.transpose(1, 0, 3, 2)):
            result[model] = dict(all=metrics(x))
            for k in HORIZONS:
                result[model][str(round(H[k], 2))] = metrics(x[:, k])
    return result


def evaluate(inputs, lag=0.):
    pool = defaultdict(list)
    timing = {'fixed': [], 'adaptive': []}
    runs = scans = emitted = expired = 0
    for name, stream, current, future, rate in inputs:
        # Alternate order to distribute startup and cache effects.
        order = ('fixed', 'adaptive') if runs%2 == 0 else ('adaptive', 'fixed')
        outputs = {key: list(replay(stream, lag, fixed=(key == 'fixed'))) for key in order}
        runs += 1
        scans += len(current)
        for key in timing:
            timing[key].extend(frame[1] for frame in outputs[key] if frame[3])
        frames = map(lambda ab: paired(*ab), zip(outputs['fixed'], outputs['adaptive'], strict=True))
        case, _, _ = score(frames, current, future, lag, name, pool, metric=compare, time_scale=rate)
        emitted += case['emitted']
        expired += case['expired']
    return dict(runs=runs, scans=scans, equal_trajectories=emitted, expired=expired,
                active_us_p50_p95_p99={k: np.percentile(t, [50, 95, 99]).round(3).tolist()
                                       for k, t in timing.items()},
                groups={k: summarize(rows) for k, rows in pool.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--split', choices=['development', 'validation'], required=True)
    parser.add_argument('--suite', type=Path, help='Optional development recordings')
    args = parser.parse_args()
    check_splits()
    if args.suite and args.split != 'development':
        parser.error('Previously inspected recordings are development only')
    seeds = DEVELOPMENT if args.split == 'development' else VALIDATION
    result = dict(split=args.split, seeds=seeds, hz=5, steps=56, step_s=.05,
                  columns=['coverage50', 'coverage90', 'coverage95', 'mean_abs_coverage_error',
                           'mean_radius95_m', 'mean_area95_m2', 'gaussian_nll_nats',
                           'mean_mahalanobis_squared', 'mean_displacement_m'],
                  synthetic=evaluate(synthetic_inputs(seeds)))
    if args.suite:
        for ms in (0, 200):
            inputs = ((name, stream, current, future, 1.)
                      for _, name, stream, current, future in recordings(args.suite, seeds))
            result[f'recorded_{ms}ms'] = evaluate(inputs, ms/1000)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
