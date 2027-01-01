"""Generate development-only navigation trials with isolated output directories."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import time

import yaml

ROOT = Path(__file__).resolve().parents[2]
MODES = ('standard', 'grid', 'gaussian')
CASES = ('static', 'crossing', 'head_on', 'multiple', 'occluded', 'pair', 'turn')


def fixture(mode):
    source = ROOT / 'src/predictive_nav_bench/launch/baseline.launch.py'
    spec = importlib.util.spec_from_file_location('fixture', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    base = module.parameters

    def parameters(scene, measured):
        params = base(scene, measured)
        if mode != 'standard':
            controller = params['controller_server']['ros__parameters']['FollowPath']
            controller['critics'].append('PredictiveRiskCritic')
            controller['PredictiveRiskCritic'] = dict(
                mode='gaussian' if mode == 'disabled' else mode, enabled=mode != 'disabled',
                diagnostics=True, robot_radius=0.24, cost_weight=60.0)
            if mode == 'gaussian':
                controller['PredictiveRiskCritic']['clearance_margin'] = 0.25
                controller['PredictiveRiskCritic']['clearance_guard'] = True
                controller['PredictiveRiskCritic']['yield_in_corridors'] = True
                controller['PredictiveRiskCritic']['time_aware_passing'] = True
        return params

    module.parameters = parameters
    return module


def layout(module, root):
    data = yaml.safe_load(Path(module.ARGS['layout']).read_text())
    data['scenarios']['pair'] = dict(movers=[
        [-.55, -3.1, -.55, 3.1, .24, .65, 5.4],
        [.55, 3.1, .55, -3.1, .24, .65, 6.4]])
    # The in-process scene generator turns this mover west at t=10 s.
    data['scenarios']['turn'] = data['scenarios']['crossing'].copy()
    root.mkdir(exist_ok=True, parents=True)
    path = root / 'development.yaml'
    path.write_text(yaml.safe_dump(data))
    return str(path)


def run(root, case, seed, mode, domain):
    module = fixture(mode)
    args = dict(module.ARGS, scenario=case, seed=seed, layout=layout(module, root))
    folder, _ = module.generate_files(root / f'{case}-{seed}', args, True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_LOG_DIR=str(folder / 'log'))
    cmd = ['/usr/bin/time', '-f', '%U %S %e %M', '-o', folder / 'usage.txt',
           ROOT / 'build/comparison/compare', folder, '--ros-args', '--params-file',
           folder / 'nav2.yaml']
    start = time.monotonic()
    with (folder / 'console.log').open('w') as log:
        subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=180)
    r = json.loads((folder / 'result.json').read_text())
    if mode in MODES[1:] and not r['critic_ms']:
        raise RuntimeError(f'Missing critic diagnostics in {folder}')
    print(mode, case, seed, r['status'], round(r['min_clearance_m'], 3),
          r['max_tracks'], round(time.monotonic()-start, 2), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--cases', nargs='+', choices=CASES, default=CASES)
    parser.add_argument('--modes', nargs='+', choices=(*MODES, 'disabled'), default=MODES)
    parser.add_argument('--seeds', nargs='+', type=int, choices=[42, 43], default=[42, 43])
    parser.add_argument('--domain', type=int, default=89)
    args = parser.parse_args()
    for seed in args.seeds:
        for case in args.cases:
            for mode in args.modes:
                run(args.output.resolve() / mode, case, seed, mode, args.domain)
