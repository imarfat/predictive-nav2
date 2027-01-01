"""Generate and run a fixed, independent 200-case Gaussian Gazebo suite."""
import argparse
import fcntl
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time

import numpy as np
from scipy.ndimage import label
import yaml

import evaluate as bench
from encounters import PROFILES, scripted

HERE = Path(__file__).resolve()
FAMILIES = ('static_control crossing fast_crossing diagonal screened acceleration '
            'deceleration pause_resume reversal turn_in turn_out swerve head_to_head '
            'oblique slow_leader rear_approach tandem opposing_pair crowd mixed').split()
MAPS = ['islands', 'corridor', 'doorways', 'staggered', 'junction']
BOUNDARY = [[0, 3.9, 12, .2], [0, -3.9, 12, .2], [5.9, 0, .2, 8], [-5.9, 0, .2, 8]]


def generate(family, index, seed):
    rng = random.Random(seed)
    u = rng.uniform
    layout = MAPS[index % len(MAPS)]
    side = 1 if index < 5 else -1
    direction = rng.choice([-1, 1])
    width = u(1.05, 1.48)
    if family in ('crowd', 'mixed'):
        width = u(1.55, 1.88)
    if family == 'screened':
        width = u(.57, .75)
    walls = list(BOUNDARY)
    for end in (-1, 1):
        for sign in (-1, 1):
            inner, outer = width+u(0, .14), u(3.55, 4.12)
            gap, top = u(.94, 1.38), u(2.6, 3.5)
            if layout == 'islands':
                gap, top = u(1.52, 2.12), u(2.62, 3.36)
                outer = inner+u(.65, 1.42)
            elif layout == 'corridor':
                gap = u(.90, 1.08)
            elif layout == 'doorways':
                outer = inner+u(.32, .68)
                top = 3.75
            elif layout == 'staggered':
                if end == sign:
                    inner += .7
                    gap = u(.64, .88)
                else:
                    gap = u(1.45, 1.7)
            elif end != sign:
                outer = inner+u(.5, 1.)
            if family in ('rear_approach','turn_out','slow_leader') and end == direction and sign == -side:
                gap = max(gap, 1.55)
            if family == 'rear_approach':
                gap = max(gap, 1.12)
            if family == 'screened' and end == -direction and sign == -side:
                gap, top = .78, 3.55
            walls.append([end*(inner+outer)/2, sign*(gap+top)/2, outer-inner, top-gap])
    yaw = 0 if direction == 1 else math.pi
    start = [-direction*u(4.35, 4.75), u(-.32, .32), yaw]
    goal = [direction*u(4.65, 4.92), u(-.20, .20), yaw]
    movers = []
    parts = []
    x, speed, r = u(-.18, .18), u(.56, .96), u(.19, .29)
    arrival = abs(start[0])/.4+u(-1.75, 1.75)

    def add(a, b, c, d, v, delay, radius=r):
        movers.append([direction*a, side*b, direction*c, side*d, radius, v, max(0., delay)])

    def segment(t, vx, vy, wx=None, wy=None):
        parts.append([t, direction*vx, side*vy, direction*(vx if wx is None else wx),
                      side*(vy if wy is None else wy)])

    if family in ('crossing','fast_crossing','diagonal','screened'):
        if family == 'fast_crossing':
            speed = u(1.1, 1.65)
        drift = u(.35,.68) if family == 'diagonal' else 0
        add(x-drift,-3.15,x+drift,3.15,speed,arrival-math.hypot(3.15,drift)/speed)
    elif family in ('acceleration','deceleration'):
        lo, hi = u(.15,.38), u(.95,1.35)
        a,b = (lo,hi) if family == 'acceleration' else (hi,lo)
        t = 6/(a+b)
        add(x,-3,x,3,a,arrival-t)
        segment(t,0,a,0,b)
        segment(3/b,0,b)
    elif family in ('pause_resume','reversal','turn_in','turn_out','swerve'):
        distance = u(2.2,2.65) if family == 'pause_resume' else u(2.92,3.12)
        pause = u(.75,2.55) if family == 'pause_resume' else 0
        t = distance/speed
        add(x,-3,x,distance-3,speed,arrival-t-pause)
        segment(t,0,speed)
        if pause:
            segment(pause,0,0)
            segment((6-distance)/speed,0,speed)
        elif family == 'reversal':
            segment(t,0,-speed)
        elif family == 'swerve':
            segment(1.,.51,.45,-.51,.45)
            segment(2.8,0,.78)
        else:
            v = u(.48,.89)*(-1 if family == 'turn_in' else 1)
            distance = x+5.05 if v < 0 else u(2.5,3.18)
            segment(distance/abs(v),v,0)
    elif family in ('head_to_head','oblique'):
        y = u(.03,.18) if family == 'head_to_head' else u(.3,.54)
        add(3.95,y,-4.95,-y*.64,u(.42,.88),u(.25,4.2))
    elif family == 'slow_leader':
        add(-u(1.9,2.9),.18,2.85,.1,u(.13,.31),u(.1,2.6))
    elif family == 'rear_approach':
        add(-5.3,.73,3.0,.2,u(.65,1.12),u(1.5,4.6))
    elif family in ('tandem','opposing_pair','crowd'):
        lanes = [-1.,0.,1.] if family == 'crowd' else [-.46,.46]
        for j,lane in enumerate(lanes):
            sign = -1 if j == 1 and family != 'tandem' else 1
            v = u(.55,1.09)
            add(lane,-3*sign,lane,3*sign,v,arrival+lane*1.7-3/v,u(.19,.28))
    elif family == 'mixed':
        add(-1.05,-3,-1.05,3,speed,arrival-2.6-3/speed)
        add(1.05,3,1.05,-3,u(.62,.95),arrival-1.)
        add(4.,.14,-4.95,.14,.56,arrival-5.)
    elif family != 'static_control':
        raise ValueError(family)
    return dict(walls=walls, start=start, goal=goal, delay_jitter_s=0,
                scenarios={family:dict(movers=movers)}, segments=parts, geometry=layout)


def validate(scene):
    """Check nominal motion through the full time limit independently of navigation."""
    t = np.arange(0, scene['timeout']+.01, .02)
    paths = []
    start, goal = scene['start'][:2], scene['goal'][:2]
    for m in scene['movers']:
        x,y = m['x'],m['y']
        u = t-m['delay']
        if 'segments' in m:
            for duration,a,b,c,d in m['segments']:
                h = np.clip(u,0,duration)
                x = x+h*(a+(c-a)*h/(2*duration))
                y = y+h*(b+(d-b)*h/(2*duration))
                u = u-duration
        else:
            dx,dy = m['end_x']-x,m['end_y']-y
            h = np.clip(u*m['speed']/math.hypot(dx,dy),0,1)
            x,y = x+h*dx,y+h*dy
        r = m['radius']
        if math.dist((x[0],y[0]),start)<r+.54:
            raise ValueError('Occupied start')
        for a,b,w,h in scene['walls']:
            if np.min(np.hypot(np.maximum(abs(x-a)-w/2,0),np.maximum(abs(y-b)-h/2,0)))<r+.06:
                raise ValueError('Wall conflict')
        for a,b,radius in paths:
            if np.min(np.hypot(x-a,y-b))<r+radius+.12:
                raise ValueError('Mover conflict')
        paths.append((x,y,r))
    # Require the entire goal tolerance disk plus Stop and a 10 cm reserve.
    # Check connectivity with all movers parked, from inside the approach
    # (a departing oncoming mover may park behind the robot at the spawn).
    X, Y = np.meshgrid(np.arange(-5.8,5.81,.05), np.arange(-3.8,3.81,.05))
    margin = np.full(X.shape, np.inf)
    for a,b,w,h in scene['walls']:
        margin = np.minimum(margin, np.hypot(np.maximum(abs(X-a)-w/2,0),
                                            np.maximum(abs(Y-b)-h/2,0)))
        if math.hypot(max(abs(goal[0]-a)-w/2,0), max(abs(goal[1]-b)-h/2,0)) < .76:
            raise ValueError('Wall too close to goal')
    for x,y,r in paths:
        if math.dist((x[-1],y[-1]),goal) < r+.76:
            raise ValueError('Parked mover too close to goal')
        margin = np.minimum(margin, np.hypot(X-x[-1],Y-y[-1])-r)
    regions,_ = label(margin >= .48+.05)
    def region(p):
        return regions[round((p[1]+3.8)/.05),round((p[0]+5.8)/.05)]
    if not region(goal) or region(goal)!=region((math.copysign(3.35,start[0]),0)):
        raise ValueError('No connected approach after movers stop')
    # Every layout has a clear horizontal center strip and clear endpoints.
    for a,b,w,h in scene['walls']:
        if abs(a)-w/2 <= max(abs(start[0]),abs(goal[0])) and abs(b)-h/2 < .6:
            raise ValueError('Blocked center strip')


def schedule():
    # One of every family per block, alternating layouts and sides.
    for block in range(10):
        for i in range(20):
            j = (7*i+3*block)%20
            yield FAMILIES[j], (block+j)%10, 2001+block*20+i


def build(module, root, family, index, seed):
    data = generate(family,index,seed)
    PROFILES[family] = data['segments']
    file = root/f'layout-{seed}.yaml'
    text = json.dumps(data,sort_keys=True,indent=2)+'\n'
    if file.exists() and file.read_text()!=text:
        raise RuntimeError(f'Changed input {file}')
    if not file.exists():
        file.write_text(text)
    scene = module.scenario(dict(module.ARGS,scenario=family,seed=seed,layout=str(file)))
    validate(scene)
    return dict(scene,versions=bench.LOCK['versions'],use_composition=False)


def inspect(folder, scene, config):
    if json.loads((folder/'trial.json').read_text()) != scene or (folder/'nav2.yaml').read_text() != config:
        raise RuntimeError(f'Changed inputs in {folder}')
    row = bench.CHECK['read_result'](folder, scene)
    errors = bench.CHECK['process_errors'](folder, None)
    events = [json.loads(line) for line in (folder/'processes.jsonl').read_text().splitlines()]
    if errors and not (errors == ['gz-1 exit -9'] and events[0]['code'] == 0
                       and events[-1]['process'] == 'gz-1' and not events[-1]['first']):
        raise ValueError(str(errors))
    stats = []
    for line in (folder/'critic.csv').read_text().splitlines():
        ms,count,stamp = map(float,line.split(','))
        if not all(math.isfinite(x) and x >= 0 for x in (ms,count,stamp)):
            raise ValueError('Invalid critic diagnostics')
        stats.append((ms,count))
    if not stats or not row['controller_ms']:
        raise ValueError('Missing timing data')
    # A missed detection is a valid observation, never grounds for rerunning.
    return dict(row, stats=stats, shutdown_warning=bool(errors),
                no_tracks=bool(scene['movers']) and not any(n for _,n in stats))


def run(root, action):
    module = scripted(bench.fixture('gaussian'))
    plan = list(schedule())
    signature = dict(binaries=bench.verify(), generator=bench.digest(HERE),
                     benchmark=bench.digest(bench.HERE.with_name('evaluation.sha256')),
                     trials=plan)
    marker = root/'manifest.json'
    text = json.dumps(signature,indent=2)
    if not marker.exists() and not any(f.name!='.lock' for f in root.iterdir()):
        marker.write_text(text)
    if not marker.exists() or marker.read_text()!=text:
        raise RuntimeError('Directory belongs to a different suite or build')
    scenes = [build(module,root,*case) for case in plan]
    if len({json.dumps(s['walls']) for s in scenes})!=200 or len({s['seed'] for s in scenes})!=200:
        raise RuntimeError('Duplicate layouts or seeds')
    print('Validated 200 Gaussian trials.',flush=True)
    if action=='check':
        return
    results = {}
    for i,((family,index,seed),scene) in enumerate(zip(plan,scenes),1):
        name = f'{family}-{seed}'
        folder = root/'gaussian'/name
        config = yaml.safe_dump(module.parameters(scene,True))
        for attempt in range(3):
            if folder.exists():
                try:
                    row = inspect(folder,scene,config)
                except (ValueError, KeyError, TypeError, IndexError, FileNotFoundError) as exc:
                    if attempt==2 or action=='report':
                        raise
                    archive = root/'incomplete'/f'{name}-{time.time_ns()}'
                    archive.parent.mkdir(exist_ok=True)
                    folder.rename(archive)
                    print(f'Archived {archive} ({exc})',flush=True)
                else:
                    results[seed] = dict(row,geometry=MAPS[index%len(MAPS)])
                    if action!='report':
                        print(f'[{i}/200] {name} {row["status"]}',flush=True)
                    break
            if action=='report' or attempt==2:
                raise RuntimeError(f'Incomplete {name}, see {root}/logs/{name}.log')
            log = root/'logs'/f'{name}.log'
            log.parent.mkdir(exist_ok=True)
            print(f'[{i}/200] Running {name}',flush=True)
            with log.open('a') as output:
                subprocess.run([sys.executable,HERE,root,'--trial',str(seed)],
                               stdout=output,stderr=subprocess.STDOUT)
    if signature['binaries']!=bench.verify():
        raise RuntimeError('Installed build changed')
    rows = list(results.values())
    report = dict(gaussian=bench.summary(rows),
                  by_family={f:bench.summary([r for r in rows if r['scenario']==f]) for f in FAMILIES},
                  by_layout={g:bench.summary([r for r in rows if r['geometry']==g]) for g in MAPS},
                  no_tracks=[s for s,r in results.items() if r['no_tracks']])
    (root/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['gaussian'],indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path,nargs='?',default=bench.ROOT/'runs/gaussian-200')
    opts = parser.add_mutually_exclusive_group()
    opts.add_argument('--check',action='store_true')
    opts.add_argument('--report',action='store_true')
    opts.add_argument('--trial',type=int,help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = args.output.resolve()
    if args.trial is not None:
        family,index,seed = next(case for case in schedule() if case[2]==args.trial)
        build(scripted(bench.fixture('gaussian')),root,family,index,seed)
        sys.exit(bench.launch(root,'gaussian',family,seed))
    root.mkdir(exist_ok=True,parents=True)
    with (root/'.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(root,'check' if args.check else 'report' if args.report else 'run')
