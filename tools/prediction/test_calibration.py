"""Distribution scoring and split isolation, independent of ROS."""
import numpy as np
import pytest

from calibration import (DEVELOPMENT, VALIDATION, check_splits, compare, geometry_for,
                         metrics, paired, summarize)
from benchmark import H


def test_disjoint_paths_and_noise():
    check_splits()
    assert set(DEVELOPMENT).isdisjoint(VALIDATION)
    base, _ = geometry_for(DEVELOPMENT[0], 0)
    for seed in VALIDATION:
        variant, rate = geometry_for(seed, 0)
        assert rate != 1
        assert variant('three_movers', 0) != base('three_movers', 0)
    with pytest.raises(ValueError):
        geometry_for(999, 0)


def test_gaussian_log_density_and_area():
    # Unit Gaussian displacement (1, 1) has d²=2, outside 50% but inside 90%.
    data = np.array([[np.sqrt(2.), 2., np.sqrt(5.99146)]])
    result = metrics(data)
    assert result[:3] == [0, 1, 1]
    assert result[5] == pytest.approx(np.pi*5.99146)
    assert result[6] == pytest.approx(np.log(2*np.pi)+1.)


def test_low_noise_diagnostic_and_incomplete_horizons():
    state = np.array([3, 0, 0, 1, 0, 0, 0, .25])
    fixed = np.zeros((len(H), 6))
    fixed[:, 1] = H
    fixed[:, 3] = fixed[:, 5] = 1+.2*H**3/3
    truth = fixed[:, 1:3].copy()
    a = compare(state, (fixed, fixed), truth, 0.)
    assert a[1, 2, -1] == pytest.approx(np.sqrt(5.99146*(1+.05*2.8**3/3)))
    truth[-1] = np.nan
    summary = summarize([a, compare(state, (fixed, fixed), truth, 0.)])
    assert summary['complete'] == 1
    assert summary['fixed'] == summary['adaptive']


def test_pairing_rejects_changed_trajectory_and_expiry():
    state = np.array([3, 0, 0, 1, 0, 0, 0, .25])
    path = np.zeros((len(H), 6))
    frame = (0., .1, 1, [(state, path)])
    other = path.copy()
    other[:, 3] = 2.
    paired(frame, (0., .2, 1, [(state, other)]))
    other[0, 1] = 1e-6
    with pytest.raises(ValueError):
        paired(frame, (0., .2, 1, [(state, other)]))
    with pytest.raises(ValueError):
        paired(frame, (0., .1, 1, []))


def test_frozen_predictor():
    import hashlib
    from benchmark import ROOT

    for line in (ROOT/'tools/prediction/frozen.sha256').read_text().splitlines():
        digest, name = line.split('  ')
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest() == digest, name
