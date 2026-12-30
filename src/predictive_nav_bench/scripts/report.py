#!/usr/bin/env python3
"""Summarize one output directory. Incomplete runs are always reported."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import mean


def summarize(root):
    trials = []
    invalid = []
    for folder in sorted(p for p in root.iterdir() if p.is_dir()):
        try:
            row = json.loads((folder / 'result.json').read_text())
            if row['status'] == 'invalid':
                invalid.append([folder.name, row['detail']])
            else:
                trials.append(row)
        except (OSError, ValueError, KeyError) as error:
            invalid.append([folder.name, str(error)])
    summary = {'valid_trials': len(trials), 'invalid_or_incomplete': invalid,
               'outcomes': dict(Counter(r['status'] for r in trials))}
    if trials:
        summary.update(success_rate=mean(int(r['success']) for r in trials),
                       collision_rate=mean(int(r['collision']) for r in trials),
                       min_clearance_m=min(r['min_clearance_m'] for r in trials),
                       recoveries=sum(len(r['recovery_times_s']) for r in trials))
        for key in ('completion_s', 'path_length_m', 'controller_mean_ms'):
            values = [r[key] for r in trials if r.get(key) is not None]
            summary['mean_' + key] = mean(values) if values else None
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    result = summarize(parser.parse_args().directory)
    print(json.dumps(result, indent=2))
    raise SystemExit(2 if result['invalid_or_incomplete'] or not result['valid_trials'] else 0)
