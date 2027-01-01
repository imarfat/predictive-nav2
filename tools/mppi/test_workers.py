"""Exercise scheduling, resume and output checks without starting Gazebo."""
from collections import Counter
import json
import threading

import pytest

import workers


@pytest.mark.parametrize('count', [4, 5, 6, 8])
def test_parallel_pilot_resume_and_report(tmp_path, monkeypatch, count):
    jobs = [(dict(scenario=name, seed=seed), 'config')
            for name, _, seed in workers.suite.schedule()]
    launched = {}
    ready = threading.Barrier(count, timeout=10)

    def simulate(root, log, seed, domain, stop):
        if seed <= 2000 + count:
            ready.wait()
        assert seed not in launched
        launched[seed] = domain
        name = jobs[seed-2001][0]['scenario']
        folder = root/'gaussian'/f'{name}-{seed}'
        folder.mkdir(parents=True)
        status = {2001: 'collision', 2002: 'timeout', 2003: 'aborted'}.get(seed, 'success')
        row = dict(seed=seed, status=status, scenario=name, success=status == 'success',
                   collision=status == 'collision', min_clearance_m=-.01 if seed == 2001 else .2,
                   wall_s=2, elapsed_s=1, controller_ms=[1, 51], stats=[(1, 1)],
                   completion_s=1, path_length_m=1, recovery_times_s=[], no_tracks=False,
                   shutdown_warning=False)
        (folder/'result.json').write_text(json.dumps(row))

    def inspect(folder, scene, config):
        return json.loads((folder/'result.json').read_text())

    monkeypatch.setattr(workers, 'launch', simulate)
    monkeypatch.setattr(workers.suite, 'inspect', inspect)

    def run(plan, report=False):
        return workers.execute(tmp_path, plan, count, 89, threading.Event(), report)[0]

    def distribution(size):
        return Counter(89 + i % count for i in range(size))

    assert run(jobs[:20])['trials'] == 20
    assert Counter(launched.values()) == distribution(20)
    with pytest.raises(RuntimeError, match='Missing'):
        run(jobs, True)
    interrupted = tmp_path/'gaussian'/f"{jobs[20][0]['scenario']}-2021"
    interrupted.mkdir()
    stats = run(jobs)
    assert len(list((tmp_path/'incomplete').iterdir())) == 1
    assert stats['outcomes'] == dict(success=197, collision=1, timeout=1, aborted=1)
    assert stats['real_time_factor'] == .5
    assert stats['controller_ms']['over_50'] == 200
    assert Counter(launched.values()) == distribution(200)
    assert run(jobs, True) == stats
    assert run(jobs) == stats
