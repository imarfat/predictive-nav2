"""Fixed evaluation layouts. Positions in metres and segment times in seconds."""
import math
import random

import yaml

PLAZA = tuple(range(301, 305))
AISLE = tuple(range(305, 309))
# A segment is [duration, initial vx, initial vy, final vx, final vy].
PROFILES = {
    'turn': [[4, 0, .75, 0, .75], [6, -.65, 0, -.65, 0]],
    'stop_go': [[3, 0, .8, 0, .8], [2, 0, 0, 0, 0], [4.5, 0, .8, 0, .8]],
    'accelerating': [[6, 0, .2, 0, .8], [3.75, 0, .8, 0, .8]],
    'braking': [[5, -.8, 0, -.2, 0], [6, -.2, 0, 0, 0]],
}


def extra(seed, base):
    plaza = seed in PLAZA
    walls = base['walls'][:4] + ([
        [-3, 2.7, 1, 1], [3, -2.7, 1, 1], [2.4, 2.3, .7, .7],
        [-2.5, -2.4, .8, .8]] if plaza else [
        [-2.8, 1.8, 3.2, 1.6], [-2.8, -1.8, 3.2, 1.6],
        [2.8, 1.8, 3.2, 1.6], [2.8, -1.8, 3.2, 1.6]])
    # x, y, end x, end y, radius, speed, delay
    cases = {
        'turn': [[.45, -3, .45, 0, .26, .75, 6.5]],
        'stop_go': [[-.45, -3, -.45, 3, .26, .8, 5.7]],
        'accelerating': [[.1, -3, .1, 3, .25, .2, 6.8]],
        'braking': [[3, .16, -.1, .16, .26, .8, 5.2]],
        'overtake': [[-2.7, -.1, 2.9, -.1, .25, .16, .3]],
        'rear_pass': [[-5.22, .76, 4.9, -.42, .24, .69, 3.5]],
        'group': [[x, y, x, -y, .23, .68, t] for x, y, t in
                  [(-1.35, -3, 4.5), (-.45, 3, 6.4), (.45, -3, 7.7), (1.35, 3, 9.6)]],
        'narrow_pass': [[4, .14, -5.2, -.12, .26, .5, 1.4]],
    }
    names = (('rear_pass', 'group', 'turn', 'accelerating', 'overtake') if plaza else
             ('narrow_pass', 'braking', 'stop_go', 'turn', 'overtake'))
    scenes = {}
    for case in names:
        rng = random.Random(f'comparison:{seed}:{case}')
        movers = cases[case]
        for m in movers:
            if case not in PROFILES:
                m[5] *= rng.uniform(.86, 1.14)
            m[6] = max(0, m[6] + rng.uniform(-.6, .6))
        scenes[case] = dict(movers=movers)
    return yaml.safe_dump(dict(walls=walls, start=[-4.6, 0, 0], goal=[4.6, 0, 0],
                               delay_jitter_s=.3, scenarios=scenes))


def scripted(module):
    original = module.scenario

    def scenario(args):
        scene = original(args)
        parts = PROFILES.get(scene['scenario'])
        if parts:
            mover = scene['movers'][0]
            mover['segments'] = parts
            x, y = mover['x'], mover['y']
            for duration, vx, vy, wx, wy in parts:
                for i in range(1, math.ceil(duration * 100) + 1):
                    t = min(duration, i * .01)
                    px = x + t * (vx + (wx - vx) * t / (2 * duration))
                    py = y + t * (vy + (wy - vy) * t / (2 * duration))
                    if not module.clear(px, py, mover['radius'] + .03, scene['walls']):
                        raise ValueError(f"Blocked path in {scene['scenario']}")
                x, y = px, py
            mover.update(end_x=x, end_y=y)
        return scene

    module.scenario = scenario
    return module
