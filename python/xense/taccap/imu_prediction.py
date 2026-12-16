"""Short-horizon gyro forecasts from stationary one-second block means.

No external runtime dependencies beyond the optional fusion extra. The input
series must be generated from verified contiguous V3, never interpolated.
"""

from dataclasses import dataclass, field
from itertools import combinations

import numpy as np

from .imu_fusion import _require, _vec, binding

_TIMES = np.array([2.0, 15.0, 120.0, 900.0])
_LAGS = (1, 2, 4, 8, 15, 30, 60, 120, 240)


def _fit_variances(means):
    # Half the mean squared increment removes the unknown DC offset.
    v = np.array([np.mean((means[k:] - means[:-k]) ** 2, axis=0) / 2 for k in _LAGS])
    _require(np.all(v > 0) and np.isfinite(v).all(), "degenerate gyro increments")
    basis = np.column_stack(
        (np.ones(len(v)), -np.expm1(-np.array(_LAGS)[:, None] / _TIMES))
    )
    out = []
    for target in v.T:
        # Five components. Enumerating all active sets gives a small NNLS
        # problem without adding scipy as an acquisition dependency.
        a = basis / target[:, None]
        best = np.inf
        result = None
        for n in range(1, 6):
            for active in combinations(range(5), n):
                x = a[:, active]
                coef = np.linalg.lstsq(x, np.ones(len(v)), rcond=None)[0]
                loss = np.linalg.norm(x @ coef - 1)
                if (coef >= 0).all() and loss < best:
                    best = loss
                    result = np.zeros(5)
                    result[list(active)] = coef
        _require(
            result is not None and best / np.sqrt(len(v)) <= 0.25, "poor gyro noise fit"
        )
        out.append(tuple(map(float, result)))
    return tuple(out)


def _kernel(variances, include_seed):
    # Ordinary kriging of the next 30 one-second rates. The unknown mean
    # is unrestricted. Common weights minimize summed XYZ prediction variance.
    # First 15 one-second samples are available only as one seed average.
    n = 74 if include_seed else 59
    lag = np.abs(np.subtract.outer(np.arange(n), np.arange(n)))
    design = np.eye(n)
    if include_seed:
        design = np.vstack((design[:15].mean(0), design[15:]))
    basis = np.exp(-lag[:, :, None] / _TIMES)
    cov = np.array(
        [
            design @ (v[0] * np.eye(n) + basis @ v[1:]) @ design.T
            for v in np.array(variances)
        ]
    )
    common = cov.mean(0)
    past = common[:-30, :-30]
    u = np.linalg.solve(past, np.ones(len(past)))
    weights = np.linalg.solve(past, common[:-30, -30:])
    weights += u[:, None] * (1 - weights.sum(axis=0)) / u.sum()
    _require(
        np.isfinite(weights).all() and np.abs(weights).sum(0).max() < 2,
        "unstable gyro predictor",
    )
    error = np.concatenate((-weights.sum(1), np.ones(30)))
    variance = error @ cov @ error
    _require((variance > 0).all(), "degenerate forecast uncertainty")
    return weights.T, tuple(map(float, np.sqrt(variance)))


@dataclass(frozen=True)
class GyroForecast:
    """Per-device diagnostic model. Column 0 is uncorrelated one-second
    variance. Columns 1..4 are colored variances at 2, 15, 120 and 900 s.
    These are not Kalibr bias random walk coefficients.
    """

    identity: str
    session: int
    end_us: int
    temperature_c: float
    variances: tuple
    sigma_angle_rad: tuple
    sigma_without_seed_rad: tuple
    _kernels: tuple = field(default=(), init=False, compare=False, repr=False)
    _evidence: tuple = field(default=(), init=False, compare=False, repr=False)

    def _data(self):
        return (
            self.identity,
            self.session,
            self.end_us,
            self.temperature_c,
            self.variances,
            self.sigma_angle_rad,
            self.sigma_without_seed_rad,
            self._kernels,
        )

    @classmethod
    def fit(
        cls,
        device_id,
        trace,
        *,
        time_us,
        gyro_radps,
        temperature_c,
        confirmed_stationary,
    ):
        """Input one row per second after checking every source V3 sample.

        time_us marks the *end* of each non-overlapping window in MCU time.
        Use an externally verified static interval of at least 30 minutes.
        """
        ident = binding(device_id, trace)
        t = np.asarray(time_us)
        w = np.asarray(gyro_radps, dtype=float)
        c = np.asarray(temperature_c, dtype=float)
        _require(
            confirmed_stationary is True
            and t.ndim == 1
            and t.size >= 1800
            and t.dtype.kind in "iu"
            and (t > 0).all()
            and (t < 2**63).all()
            and np.max(np.abs(np.diff(t.astype(np.int64)) - 1000000)) < 15000
            and w.shape == (len(t), 3)
            and c.shape == t.shape
            and np.isfinite(w).all()
            and np.isfinite(c).all()
            and c.min() >= -40
            and c.max() <= 85
            and np.ptp(c) <= 1
            and np.linalg.norm(w, axis=1).max() <= np.deg2rad(3)
            and np.linalg.norm(w - np.median(w, axis=0), axis=1).max()
            <= np.deg2rad(0.1),
            "invalid stationary gyro series",
        )
        var = _fit_variances(w)
        seeded, sigma = _kernel(var, True)
        unseeded, no_seed_sigma = _kernel(var, False)
        model = cls(
            ident, trace.session, int(t[-1]), float(c.mean()), var, sigma, no_seed_sigma
        )
        # Fit off the acquisition path. Store immutable, contiguous coefficients.
        object.__setattr__(model, "_kernels", (unseeded.tobytes(), seeded.tobytes()))
        object.__setattr__(model, "_evidence", model._data())
        return model

    def check_seed(self, seed):
        _require(
            self._evidence == self._data()
            and self.identity == seed.identity
            and (self.session != seed.session or self.end_us < seed.first_us)
            and abs(self.temperature_c - seed.temperature_c) <= 1,
            "gyro forecast identity, temperature or training overlap",
        )

    def predict(self, means, *, seed=None):
        """Return next 30 rates (rad/s) from the last 29 completed one-second observations."""
        data = np.asarray(means, dtype=float)
        _require(
            self._data() == self._evidence
            and data.shape == (29, 3)
            and np.isfinite(data).all(),
            "invalid forecast history",
        )
        if seed is not None:
            data = np.vstack((_vec(seed), data))
        weights = np.frombuffer(
            self._kernels[int(seed is not None)], dtype=np.float64
        ).reshape(30, -1)
        return weights @ data
