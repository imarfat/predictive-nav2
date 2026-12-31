#!/usr/bin/env python3
"""Attribute closure near minimum mover separation using recorded Gazebo poses."""
import argparse
import json
import math
from pathlib import Path


def response(events, closest):
    """Align the last named stop with observer-side command and wheel evidence."""
    events = sorted(events, key=lambda e: e[0])
    states = [e for e in events if e[1] == 'state']
    stops = [e[0] for e in states if e[2:] == [1, 'Stop'] and e[0] <= closest]
    evidence = dict(approaches=sum(e[2] == 3 for e in states), stops=len(stops))
    if not stops:
        return evidence
    start = stops[-1]
    end = next((e[0] for e in states if e[0] > start), float('inf'))
    during = [e for e in events if start <= e[0] < end]
    zero = next((e[0] for e in during if e[1] == 'cmd_vel' and e[2:] == [0, 0]), None)
    wheel = next((e[2] for e in during if e[1] == 'wheel' and e[2] >= start
                  and abs(e[3]) < .01), None)
    evidence.update(stop_receipt_s=start, zero_receipt_s=zero, low_wheel_speed_stamp_s=wheel)
    return evidence


def visible(row, mover, walls):
    """Test line of sight to the center only, from the SDF laser mount."""
    x = row[1] - .064 * math.cos(row[3])
    y = row[2] - .064 * math.sin(row[3])
    u, v = row[4 + 2*mover:6 + 2*mover]
    for cx, cy, w, h in walls:
        low, high = 0., 1.
        for start, delta, center, size in ((x, u-x, cx, w), (y, v-y, cy, h)):
            if delta == 0:
                if abs(start-center) > size/2:
                    low, high = 1., 0.
                continue
            bounds = [(center + sign*size/2 - start)/delta for sign in (-1, 1)]
            low, high = max(low, min(bounds)), min(high, max(bounds))
        if low <= high:
            return False
    return True


def encounter(folder):
    spec = json.loads((folder / 'trial.json').read_text())
    result = json.loads((folder / 'result.json').read_text())
    if not spec['movers'] or result['status'] == 'invalid':
        return None
    rows = [json.loads(line) for line in (folder / 'poses.jsonl').read_text().splitlines()]

    def gap(row, i):
        return math.dist(row[1:3], row[4+2*i:6+2*i]) - .24 - spec['movers'][i]['radius']

    g, index, i = min((gap(r, i), n, i) for n, r in enumerate(rows)
                      for i in range(len(spec['movers'])))
    end = rows[index]
    history = rows[:index+1]
    prev = min(history, key=lambda r: abs(end[0] - .2 - r[0]))
    speed = math.dist(prev[1:3], end[1:3]) / (end[0] - prev[0]) if end[0] > prev[0] else None
    # Hold the robot at the earlier sample and keep the measured mover endpoint.
    fixed = gap([end[0], *prev[1:3], *end[3:]], i)
    first = next((r[0] for r in history if visible(r, i, spec['walls'])), None)
    threshold = next((r[0] for r in history if gap(r, i) <= .06), None)
    record = dict(case=folder.name, status=result['status'], mover=i, closest_s=end[0],
                  gap_m=g, speed_mps=speed, window_s=end[0]-prev[0], fixed_gap_m=fixed,
                  first_center_visible_s=first, legacy_zone_lead_s=end[0]-threshold
                  if threshold is not None else None)
    safety = folder / 'safety.jsonl'
    if safety.exists():
        record['response'] = response(map(json.loads, safety.read_text().splitlines()), end[0])
    return record


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path)
    args = parser.parse_args()
    print(json.dumps([row for folder in sorted(args.suite.iterdir())
                      if (folder / 'result.json').exists() and (row := encounter(folder))], indent=2))
