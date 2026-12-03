"""
Statistics of `docs/PROTOCOL.md` section 6.

* Success rate with the 95 % Wilson score interval.
* Paired difference of two configurations on the same seeds (X minus C0) with a 95 % percentile bootstrap interval over seeds
  (10,000 resamples, generator seed 12345).
* Median, interquartile range and 95th percentile of the secondary metrics.
"""

from __future__ import annotations

import math
from typing import Dict, Sequence, Tuple

import numpy as np

Z95 = 1.959963984540054
BOOTSTRAP_RESAMPLES = 10_000
BOOTSTRAP_SEED = 12345

def wilson(k: int, n: int, z: float = Z95) -> Tuple[float, float, float]:
    """(rate, low, high) of k successes in n trials. n = 0 gives NaNs."""
    if n <= 0:
        return float("nan"), float("nan"), float("nan")
    p = k / n
    d = 1.0 + z * z / n
    centre = (p + z * z / (2 * n)) / d
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, centre - half), min(1.0, centre + half)

def paired_difference(x: Sequence[bool], c0: Sequence[bool], resamples: int = BOOTSTRAP_RESAMPLES,
                      seed: int = BOOTSTRAP_SEED) -> Tuple[float, float, float]:
    """Success rate of `x` minus that of `c0` over the same seeds: (difference, low, high), 95 % percentile bootstrap over seeds."""
    a, b = np.asarray(x, float), np.asarray(c0, float)
    if a.shape != b.shape or a.ndim != 1:
        raise ValueError("the two result vectors must be paired (same seeds, same length)")
    n = len(a)
    if n == 0:
        return float("nan"), float("nan"), float("nan")
    d = a - b
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, n, size = (resamples, n))
    means = d[idx].mean(axis = 1)
    lo, hi = np.percentile(means, [2.5, 97.5])
    return float(d.mean()), float(lo), float(hi)

def summary(values: Sequence[float]) -> Dict[str, float]:
    """Median, quartiles (IQR = q3 - q1), 95th percentile and the number of finite values, NaNs are left out."""
    v = np.asarray(values, float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        nan = float("nan")
        return dict(n = 0, median = nan, q1 = nan, q3 = nan, iqr = nan, p95 = nan)
    q1, med, q3, p95 = np.percentile(v, [25, 50, 75, 95])
    return dict(n = int(len(v)), median = float(med), q1 = float(q1), q3 = float(q3), iqr = float(q3 - q1), p95 = float(p95))