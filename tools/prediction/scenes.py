"""Development sensor fixtures. Only the serialized scan and noisy pose reach C++."""
import numpy as np

NAMES = ('stationary', 'three_movers', 'crossing', 'accelerate', 'brake', 'turn',
         'corner', 'short_screen', 'long_screen')
STEP = 2*np.pi / 360
ANGLES = np.arange(360)*STEP


def bodies(name, t):
    """Planar discs (x, y, radius). Screens are fixed background."""
    if name == 'stationary':
        return [(2., .7, .23), (3., -1.5, .28)]
    if name == 'three_movers':
        return [(1.8+.4*t, 1.8, .22), (5-.46*t, -1.8, .28), (-2., -2+.55*t, .25)]
    if name == 'crossing':
        return [(2., -2.8+.8*t, .18), (3.3, 2.8-.8*t, .19)]
    if name == 'accelerate':
        # Speed increases from 0.25 to 1.05 m/s in five seconds.
        return [(2.4, -2.6+.25*t+.08*min(t, 5.)**2+.8*max(0., t-5.), .25)]
    if name == 'brake':
        # 1.2 m/s until 2 s, then brake to rest over three seconds.
        return [(2.6, -2.5+1.2*min(t, 5.)-.2*np.clip(t-2., 0, 3)**2, .24)]
    if name == 'turn':
        return [(3+np.cos(t), np.sin(t), .25)]
    if name == 'corner':
        return [(2.+.75*max(t-3., 0.), -2.25+.75*min(t, 3.), .24)]
    if name.endswith('_screen'):
        return [(3., t-3., .22), (1.5, 0., .08 if name == 'short_screen' else .31)]
    raise ValueError(name)


def positions(name, t):
    objects = bodies(name, t)
    if name.endswith('_screen'):
        objects = objects[:1]
    return np.array(objects)[:, :2]


def render(name, seed, repeat, geometry=bodies):
    rng = np.random.default_rng([seed, repeat, NAMES.index(name)])
    lines, support = [], []
    for k in range(81):
        t = k/10
        x, y, yaw = (.05*t, .04*np.sin(t), .1*t) if not name.endswith('_screen') else (0, 0, 0)
        c, s = np.cos(ANGLES+yaw), np.sin(ANGLES+yaw)
        r = np.minimum((7-np.sign(c)*x)/np.maximum(abs(c), 1e-12),
                       (6-np.sign(s)*y)/np.maximum(abs(s), 1e-12))
        owner = np.full(360, -1)
        objects = geometry(name, t)
        for j, (px, py, radius) in enumerate(objects):
            along = (px-x)*c + (py-y)*s
            disc = radius**2 - ((px-x)*s - (py-y)*c)**2
            distance = along - np.sqrt(np.maximum(0., disc))
            hit = (disc > 0) & (distance > 0) & (distance < r)
            owner[hit], r[hit] = j, distance[hit]
        r += rng.normal(0, .01, 360)
        r[rng.random(360) < .005] = 0
        pose = np.array([x, y, yaw]) + rng.normal(0, [.005, .005, .002])
        header = [t, *pose, 0, STEP, .05, 12, 360]
        lines.append(' '.join(map(str, header)) + ' ' + ' '.join(map(str, np.round(r, 6))))
        support.append([np.count_nonzero((owner == j) & (r > 0)) >= 5
                        for j in range(1 if name.endswith('_screen') else len(objects))])
    return lines, np.array(support)
