"""Small scorer fixtures independent of the simulator and of the C++ estimator."""
import json

import numpy as np
import pytest

from evaluate import score, sensors


def test_one_to_one_coasting_and_identity():
    target = (np.zeros(2), np.zeros(2), .25, True)
    truth = [(k*.2, {0: target}) for k in range(4)]
    track = [1, .01, 0, 0, 0, .25, 0, .001, .001, .02, .02]
    other = [2, .08, 0, 0, 0, .25, 0, .001, .001, .02, .02]
    coast = track.copy()
    coast[6] = 1
    outputs = [(1., 1., np.array(ts).reshape(-1, 11))
               for ts in ([track, other], [coast], [], [other])]
    counts, errors, _, normalized = score(range(4), truth, outputs)
    assert counts['matched'] == 3 and counts['emitted'] == 4
    assert counts['measured_matches'] == 2 and counts['measured_tracks'] == 3
    assert counts['switches'] == counts['fragments'] == 1
    assert counts['inside_ellipse'] == 2
    assert len(errors) == len(normalized) == 3
    assert normalized[0] == pytest.approx([.1, 0])


def test_sensor_stream_without_truth(tmp_path):
    records = [[0, 'odom', 0., 1., 0.], [.05, 'scan', .05, 0., .1, .01, 10., [None, 2.]],
               [.1, 'odom', .1, 1., 0.], [.2, 'cmd_vel', 10., 10.]]
    log = tmp_path / 'safety.jsonl'
    log.write_text('\n'.join(map(json.dumps, records)))
    _, stream = sensors(tmp_path)
    assert list(map(float, stream.split())) == pytest.approx(
        [.05, -.014, 0., 0., 0., .1, .01, 10., 2, 0., 2.])
    records[2][2] = .5
    log.write_text('\n'.join(map(json.dumps, records)))
    with pytest.raises(ValueError, match='Odometry gap'):
        sensors(tmp_path)


def test_marginal_covariance_coverage():
    from evaluate import summarize

    rows = [(0., {0: (np.zeros(2), np.zeros(2), .25, True)})]
    out = [(2., 1., np.array([[7, .1, 0, .5, 0, .25, 0, .002, .002, .25, .25]]))]
    counts, err, timing, z = score(rows, rows, out)
    metrics = summarize({'test': counts}, err, timing, [.2], z)
    assert metrics['position_calibration']['coverage_50_90_95'] == [0, 0, 1]
    assert metrics['velocity_calibration']['coverage_50_90_95'] == [1, 1, 1]
    assert metrics['position_calibration']['mean_squared_mahalanobis'] == 5


def test_paired_noisy_scans_and_concurrent_motion():
    from compare_rates import render

    frames = render('three_movers', 42, 0)
    assert len(frames) == 60
    assert [s for s, _ in frames[::2]] == [s for s, _ in render('three_movers', 42, 0)[::2]]
    assert all(len(targets) == 3 for _, (_, targets) in frames)
    assert all(len(line.split()) == 9 + 360 for line, _ in frames)
    assert frames[0][0] != render('three_movers', 42, 1)[0][0]


def test_screen_recovery_counts_fresh_matches_only():
    from compare_rates import recovery, render

    rows = [r for _, r in render('short_screen', 42, 0)[::2]]
    assert rows[15][0] == 3 and not rows[15][1][0][3]
    assert recovery(rows, {(14, 0): 2, (16, 0): 2}, 0) == (True, 0)
    assert recovery(rows, {(14, 0): 2, (17, 0): 3}, 0) == (False, pytest.approx(.2))
    assert recovery(rows, {(14, 0): 2}, 0) is None
    long_rows = render('long_screen', 42, 0)[::2]
    assert sum(not targets[0][3] for _, (_, targets) in long_rows) > 3
