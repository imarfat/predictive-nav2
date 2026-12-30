#!/usr/bin/env python3
"""Aggregate valid navigation outcomes independently of process health."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import mean

OUTCOMES = {'success', 'collision', 'timeout', 'aborted', 'canceled', 'rejected', 'goal_miss'}


def number(value):
    return type(value) in (float, int) and math.isfinite(value)


def read_result(folder, entry=None):
    row = json.loads((folder / 'result.json').read_text())
    if not isinstance(row, dict):
        raise ValueError('expected a JSON object')
    status = row['status']
    if status == 'invalid':
        raise ValueError(row.get('detail') or 'invalid trial')
    if not isinstance(status, str) or status not in OUTCOMES:
        raise ValueError('unknown outcome')
    if entry and (row.get('scenario') != entry['scenario'] or row.get('seed') != entry['seed']):
        raise ValueError('result does not match scheduled scenario and seed')
    if row['success'] is not (status == 'success') or row['collision'] is not (status == 'collision'):
        raise ValueError('inconsistent outcome flags')
    if (not number(row['min_clearance_m']) or not number(row['path_length_m'])
            or row['path_length_m'] < 0 or (row['min_clearance_m'] <= 0) != row['collision']):
        raise ValueError('invalid clearance or path length')
    if not isinstance(row['recovery_times_s'], list) or not all(map(number, row['recovery_times_s'])):
        raise ValueError('invalid recovery timestamps')
    if row['success']:
        if not number(row['completion_s']) or row['completion_s'] < 0:
            raise ValueError('missing completion time')
    elif row['completion_s'] is not None:
        raise ValueError('unexpected completion time')
    if 'controller_mean_ms' in row and (
            not number(row['controller_mean_ms']) or row['controller_mean_ms'] < 0):
        raise ValueError('invalid controller latency')
    return row


def process_errors(folder, entry):
    errors = list(entry['errors']) if entry else []
    journal = folder / 'processes.jsonl'
    if not entry and not journal.exists():
        return errors  # Standalone results from before process accounting.
    try:
        events = [json.loads(line) for line in journal.read_text().splitlines()]
        if not events or not events[0]['first'] or not events[0]['trial']:
            errors.append('launch stopped before the evaluator exited')
        if sum(bool(event['first']) for event in events) > 1:
            errors.append('duplicate shutdown requests')
        for event in events:
            if event['code'] != 0:
                errors.append(f"{event['process']} exit {event['code']}")
    except (OSError, ValueError, TypeError, KeyError) as exc:
        errors.append(f'process journal: {exc}')
    return list(dict.fromkeys(errors))


def summarize(root):
    manifest = root / 'suite.json'
    schedule = (json.loads(manifest.read_text()) if manifest.exists() else
                {p.name: None for p in sorted(root.iterdir()) if p.is_dir()})
    trials, invalid, infrastructure = [], [], {}
    for key, entry in schedule.items():
        folder = root / key
        if entry and entry['state'] == 'pending':
            invalid.append([key, 'not started'])
            continue
        errors = process_errors(folder, entry)
        if entry and entry['state'] != 'finished':
            errors.append('launch did not finish')
        if errors:
            infrastructure[key] = errors
        try:
            trials.append(read_result(folder, entry))
        except (OSError, ValueError, KeyError) as exc:
            invalid.append([key, str(exc)])
    summary = {'scheduled': len(schedule) if manifest.exists() else None,
               'valid_trials': len(trials),
               'invalid_or_incomplete': invalid, 'infrastructure_errors': infrastructure,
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


def print_report(root):
    result = summarize(root)
    print(json.dumps(result, indent=2))
    if result['infrastructure_errors'] or result['invalid_or_incomplete'] or not result['valid_trials']:
        return 2
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    raise SystemExit(print_report(parser.parse_args().directory))
