"""Regression tests for the scorer and the frozen input boundary."""
from collections import defaultdict
import hashlib

import numpy as np
import pytest

from benchmark import H, ROOT, errors, score, summarize
from scenes import positions, render


def test_frozen_tracking_inputs():
    manifest = ROOT/'tools/tracking/frozen.sha256'
    for line in manifest.read_text().splitlines():
        digest, name = line.split('  ')
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest() == digest, name


def fixture(lag=0.):
    state = np.array([3, 0, 0, 1, 0, 0, 0, .25])
    samples = np.zeros((56, 6))
    samples[:, 1] = H+lag
    samples[:, 3:] = [2, 1, 2]
    return state, samples


def test_alignment_censoring_and_baselines():
    state, samples = fixture(.2)
    truth = samples[:, 1:3].copy()
    a = errors(state, samples, truth, .2)
    b = a.copy()
    b[:, 20:] = np.nan
    summary = summarize([a, b], True)
    assert summary['full'] == 1
    assert summary['ade_m'] == pytest.approx([1.625, 0, 0, .2])
    assert summary['fde_m'] == pytest.approx([3., 0, 0, .2])
    assert summary['horizons']['1.0']['count'] == 2
    assert summary['horizons']['2.8']['count'] == 1


def test_correlated_gaussian_and_bad_covariance():
    state, samples = fixture()
    truth = samples[:, 1:3]+np.array([2., -1.])
    summary = summarize([errors(state, samples, truth, 0)])
    assert summary['mean_mahalanobis_squared'] == pytest.approx(14/3, abs=1e-5)
    assert summary['coverage'] == [0, 0, 1]
    samples[2, 4] = 3
    with pytest.raises(ValueError):
        errors(state, samples, truth, 0)


def test_same_target_through_crossing_and_no_duplicate_credit():
    outputs = [(0., 1., 2, [fixture(), fixture()])]
    current = [(0., {0: (np.zeros(2), True), 1: (np.ones(2), True)})]
    pool = defaultdict(list)

    def future(t, j):
        assert j == 0
        return np.zeros((len(t), 2))

    case, _, _ = score(outputs, current, future, 0, 'crossing', pool)
    assert case['emitted'] == 2 and case['matched'] == 1
    assert summarize(pool['all'])['fde_m'][2] == 2.8


def test_synthetic_geometry_and_input_separation():
    lines, support = render('three_movers', 42, 0)
    assert all(len(line.split()) == 9+360 for line in lines)
    assert support.shape == (81, 3) and np.any(support.all(axis=1))
    assert np.allclose(positions('brake', 5.), positions('brake', 8.))
    assert np.allclose(positions('stationary', 0.), positions('stationary', 8.))
    assert not render('long_screen', 43, 0)[1][30, 0]
