"""Overlapping Allan statistics on one uninterrupted, uniformly sampled SI axis."""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class AllanPoint:
    tau_s: float
    cluster_size: int
    pairs: int
    disjoint_clusters: int
    variance: float

    @property
    def deviation(self):
        return math.sqrt(self.variance)


def overlapping_allan(values, rate_hz, taus_s):
    """Return OA variance for rate or acceleration, not integrated angle.

    Check the source clock, sequence, stationarity and configuration first.
    Do not concatenate across gaps. Taus round to unique sample counts.
    Pair counts overlap and are not independent degrees of freedom.
    """
    y = np.asarray(values, dtype=float)
    if y.ndim != 1 or len(y) < 2 or not np.isfinite(y).all():
        raise ValueError("expected one finite axis")
    if not math.isfinite(rate_hz) or rate_hz <= 0:
        raise ValueError("invalid measured rate")
    clusters = set()
    for tau in taus_s:
        size = tau * rate_hz
        if not math.isfinite(size) or not 1 <= round(size) <= len(y) // 2:
            raise ValueError("invalid Allan averaging time")
        clusters.add(round(size))
    if not clusters:
        raise ValueError("no averaging times")
    # One prefix array plus bounded differences, even for multi-hour runs.
    s = np.empty(len(y) + 1)
    s[0] = 0
    np.subtract(y, y.mean(), out=s[1:])
    np.cumsum(s[1:], out=s[1:])
    points = []
    for m in sorted(clusters):
        pairs = len(s) - 2 * m
        ss = 0.0
        for i in range(0, pairs, 131072):
            j = min(i + 131072, pairs)
            d = s[i + 2 * m : j + 2 * m] - s[i + m : j + m]
            d -= s[i + m : j + m] - s[i:j]
            ss += float(d @ d)
        variance = ss / (2 * pairs * m * m)
        if not math.isfinite(variance):
            raise ValueError("Allan variance overflow")
        points.append(AllanPoint(m / rate_hz, m, pairs, len(y) // m, variance))
    return points


@dataclass(frozen=True)
class NoiseFit:
    slope: float
    coefficient: float | None
    log_rmse: float


def fit_noise(points, *, kind):
    """Fit a preselected band. Return no coefficient if the shape is unsupported.

    SI continuous-time Kalibr convention. White N = sigma sqrt(tau),
    bias random walk K = sigma sqrt(3/tau). Screening is diagnostic only.
    """
    if kind not in ("white", "walk"):
        raise ValueError("unknown noise model")
    rows = list(points)
    t = np.array([p.tau_s for p in rows])
    y = np.array([p.deviation for p in rows])
    if (
        len(rows) < 5
        or not np.all(np.isfinite(t) & np.isfinite(y) & (t > 0) & (y > 0))
        or not np.all(np.diff(t) > 0)
        or t[-1] < 3.99 * t[0]
        or min(p.disjoint_clusters for p in rows) < 20
    ):
        raise ValueError("insufficient noise fit support")
    x, z = np.log(t), np.log(y)
    slope, intercept = np.polyfit(x, z, 1)
    rmse = float(np.mean((z - intercept - slope * x) ** 2) ** 0.5)
    target = -0.5 if kind == "white" else 0.5
    coef = None
    if abs(slope - target) <= 0.1 and rmse <= 0.08:
        coef = float(
            np.exp(np.mean(z - target * x)) * (1 if kind == "white" else math.sqrt(3))
        )
    return NoiseFit(float(slope), coef, rmse)
