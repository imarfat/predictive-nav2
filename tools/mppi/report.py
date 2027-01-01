"""Summarize paired development results without mixing simulation backends."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

import yaml

from run import MODES, ROOT, CASES


def verify_inputs(root, cases):
    config = ROOT / 'src/predictive_nav_bench/config'
    lock_path, = config.glob('*.lock.json')
    lock = json.loads(lock_path.read_text())
    for case in cases:
        for seed in lock['development_seeds']:
            key = f'{case}-{seed}'
            folder = root / 'standard' / key
            scene = json.loads((folder / 'trial.json').read_text())
            baseline = (folder / 'nav2.yaml').read_bytes()
            expected = lock['nav2']['dynamic' if scene['movers'] else 'static']
            if hashlib.sha256(baseline).hexdigest() != expected or scene['versions'] != lock['versions']:
                raise ValueError(f'{key} differs from the frozen Nav2 configuration or package versions')
            for mode in MODES[1:]:
                other = root / mode / key
                params = yaml.safe_load((other / 'nav2.yaml').read_text())
                controller = params['controller_server']['ros__parameters']['FollowPath']
                critic = controller.pop('PredictiveRiskCritic')
                if (controller['critics'].pop() != 'PredictiveRiskCritic'
                        or critic['mode'] != mode or not critic['enabled']
                        or params != yaml.safe_load(baseline)
                        or json.loads((other / 'trial.json').read_text()) != scene):
                    raise ValueError(f'Unmatched configuration in {other}')



def latency(values):
    if not values:
        return None
    data = sorted(values)
    result = {f'p{q}': data[math.ceil(q * len(data) / 100) - 1] for q in (50, 95, 99)}
    return dict(calls=len(data), mean=mean(data), **result, maximum=max(data),
                over_50=sum(t > 50 for t in data))


def summarize(paths, gazebo):
    rows, critic, active, usage = [], [], [], []
    if gazebo:
        import runpy
        check = runpy.run_path(str(ROOT / 'src/predictive_nav_bench/scripts/report.py'))
    for folder in paths:
        if gazebo:
            errors = check['process_errors'](folder, None)
            if errors or not (folder / 'processes.jsonl').exists():
                raise ValueError(f'{folder} incomplete or unhealthy {errors}')
            row = check['read_result'](folder)
            if folder.parent.name != 'standard':
                stats = (folder / 'critic.csv').read_text().splitlines()
                for line in stats:
                    ms, count, _ = map(float, line.split(','))
                    critic.append(ms)
                    if count:
                        active.append(ms)
                if not stats or (row['scenario'] != 'static' and not any(
                        float(s.split(',')[1]) for s in stats)):
                    raise ValueError(f'No usable critic diagnostics in {folder}')
        else:
            row = json.loads((folder / 'result.json').read_text())
            usage.append(list(map(float, (folder / 'usage.txt').read_text().split())))
            critic.extend(row['critic_ms'])
            active.extend(t for t, n in zip(row['critic_ms'], row['aligned_counts']) if n)
        rows.append(row)
    ok = [r for r in rows if r['success']]
    result = dict(trials=len(rows), outcomes=dict(Counter(r['status'] for r in rows)),
                  success_rate=len(ok)/len(rows), collision_rate=mean(int(r['collision']) for r in rows),
                  worst_gap_m=min(r['min_clearance_m'] for r in rows),
                  mean_gap_m=mean(r['min_clearance_m'] for r in rows),
                  successful_time_s=mean(r['completion_s'] for r in ok) if ok else None,
                  successful_path_m=mean(r['path_length_m'] for r in ok) if ok else None,
                  controller_ms=latency([t for r in rows for t in r['controller_ms']]),
                  critic_ms=latency(critic), active_critic_ms=latency(active))
    if usage:
        result.update(peak_rss_mib=max(r[3] for r in usage)/1024,
                      process_cpu_pct=100*sum(r[0]+r[1] for r in usage)/sum(r[2] for r in usage),
                      stop_ticks=sum(r['stop_ticks'] for r in rows),
                      approach_ticks=sum(r['approach_ticks'] for r in rows))
    else:
        result['recoveries'] = sum(len(r['recovery_times_s']) for r in rows)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--gazebo', action='store_true')
    args = parser.parse_args()
    cases = CASES[:-1] if args.gazebo else CASES
    verify_inputs(args.root, cases)
    summary = {}
    for mode in MODES:
        paths = [args.root / mode / f'{case}-{seed}' for case in cases for seed in (42, 43)]
        summary[mode] = summarize(paths, args.gazebo)
    print(json.dumps(summary, indent=2))
