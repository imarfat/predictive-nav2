"""Run or resume a development suite, keeping invalid attempts for diagnosis."""
import argparse
import fcntl
import hashlib
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix

from report import summarize
from run import CASES, MODES


def run(root):
    tools = Path(__file__).parent
    library = Path(get_package_prefix('predictive_nav_mppi')) / 'lib/libpredictive_critic.so'
    digest = hashlib.sha256(library.read_bytes()).hexdigest()
    marker = root / 'critic.sha256'
    if not root.exists():
        root.mkdir(parents=True)
        marker.write_text(digest + '\n')
    if not marker.exists() or marker.read_text().strip() != digest:
        raise ValueError('Unrecognized suite or changed plugin. Choose a new output directory.')
    with marker.open() as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        for seed in (42, 43):
            for case in CASES:
                if case == 'turn':
                    continue
                for mode in MODES:
                    trial = root / mode / f'{case}-{seed}'
                    if trial.exists():
                        try:
                            summarize([trial], gazebo=True)
                        except (ValueError, KeyError, TypeError, IndexError, FileNotFoundError) as e:
                            archive = root / 'incomplete' / mode / f'{trial.name}-{time.time_ns()}'
                            archive.parent.mkdir(parents=True, exist_ok=True)
                            trial.rename(archive)
                            print(f'Archived {archive} ({e})', flush=True)
                        else:
                            print(f'Keeping {trial}', flush=True)
                            continue
                    subprocess.run([sys.executable, tools / 'gazebo.py', root, mode, case,
                                    str(seed)], check=True)
        subprocess.run([sys.executable, tools / 'report.py', root, '--gazebo'], check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    run(parser.parse_args().output.resolve())
