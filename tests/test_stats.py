import math

import numpy as np
import pytest

from robo_arm_mjcf import stats as ST

def test_wilson_known_values():
    p, lo, hi = ST.wilson(0, 10)
    assert p == 0 and lo == 0 and hi == pytest.approx(0.2775, abs = 1e-3)
    p, lo, hi = ST.wilson(10, 10)
    assert p == 1 and hi == pytest.approx(1.0) and lo == pytest.approx(0.7225, abs = 1e-3)
    p, lo, hi = ST.wilson(50, 100)
    assert (lo, hi) == (pytest.approx(0.4038, abs = 1e-3), pytest.approx(0.5962, abs = 1e-3))
    assert math.isnan(ST.wilson(0, 0)[0])

def test_wilson_contains_rate_and_narrows_with_n():
    for k, n in ((3, 20), (97, 100), (250, 500)):
        p, lo, hi = ST.wilson(k, n)
        assert 0 <= lo <= p <= hi <= 1
    assert ST.wilson(250, 500)[2] - ST.wilson(250, 500)[1] < ST.wilson(25, 50)[2] - ST.wilson(25, 50)[1]

def test_paired_difference_is_exact_and_reproducible():
    c0 = np.array([1] * 90 + [0] * 10, bool)
    x = np.array([1] * 60 + [0] * 40, bool)
    d, lo, hi = ST.paired_difference(x, c0)
    assert d == pytest.approx(-0.3)
    assert lo < d < hi and hi < 0
    assert ST.paired_difference(x, c0) == (d, lo, hi)             # fixed generator seed
    assert ST.BOOTSTRAP_SEED == 12345 and ST.BOOTSTRAP_RESAMPLES == 10_000

def test_paired_difference_identical_vectors_has_zero_width():
    v = np.random.default_rng(0).random(200) < 0.7
    assert ST.paired_difference(v, v) == (0.0, 0.0, 0.0)

def test_paired_difference_rejects_unpaired():
    with pytest.raises(ValueError):
        ST.paired_difference([True, False], [True])

def test_summary_ignores_nan():
    s = ST.summary([1, 2, 3, 4, float("nan"), 100])
    assert s["n"] == 5 and s["median"] == 3 and s["iqr"] == pytest.approx(s["q3"] - s["q1"])
    assert s["p95"] == pytest.approx(np.percentile([1, 2, 3, 4, 100], 95))
    assert ST.summary([float("nan")])["n"] == 0