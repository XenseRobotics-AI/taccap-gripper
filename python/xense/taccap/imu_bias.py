"""Volatile, externally gated zero-rate updates for one raw V3 interval."""

import math
from collections import deque

import numpy as np

from .imu_fusion import (
    SessionGyroBias,
    _interval,
    _require,
    _sample,
    _temp,
    _vec,
    binding,
)


class DynamicGyroBias:
    """Causal diagonal covariance filter. All rates and sigmas are SI.

    A caller must confirm stillness independently for every training sample.
    No Flash I/O, temperature extrapolation, angle reset or in-place correction.
    Create a new tracker after an invalid interval. Use feed OR Attitude.feed.
    """

    def __init__(
        self, device_id, trace, seed, *, density, process_noise, forecast=None
    ):
        _require(isinstance(seed, SessionGyroBias), "expected a session bias")
        seed._bind(binding(device_id, trace), trace)
        if forecast is not None:
            from .imu_prediction import GyroForecast

            _require(type(forecast) is GyroForecast, "invalid gyro forecast")
            forecast.check_seed(seed)
        self._forecast = forecast
        self._can_use_seed = (
            seed.holdout_end is None
            and 14_980_000 <= seed.last_us - seed.first_us <= 15_020_000
        )
        self._trajectory = None
        self._elapsed = 0.0
        self._trace = trace
        _require(seed.holdout_end is None or seed.qualified, "unverified qualification")
        self._seed = seed
        self._id = device_id
        self._n = _vec(density).copy()
        self._q = _vec(process_noise).copy()
        self._limit = math.radians(0.05)
        _require(
            np.all((self._n > 0) & (self._n < self._limit))
            and np.all((self._q > 0) & (self._q < self._limit)),
            "invalid filter uncertainty",
        )
        self._bias = _vec(seed.bias_radps).copy()
        self._last = seed.holdout_end or (seed.last_us, seed.last_seq)
        self._var = np.maximum(
            self._n**2 / ((seed.last_us - seed.first_us) * 1e-6),
            math.radians(0.01) ** 2,
        )
        self._var += self._q**2 * ((self._last[0] - seed.last_us) * 1e-6)
        self._period = (trace.accel_div + 1) / 1125
        self._window = []
        self._settled = self._bias.copy()
        self._means = deque(maxlen=30)
        self._tracking = False
        self._broken = False
        self.reason = "initial"
        self.updates = 0
        self.rejections = 0
        self.innovation_squared = None

    @property
    def seed(self):
        return self._seed

    def _invalidate(self):
        self._broken = True
        self._trajectory = None
        self.reason = "invalidated"
        self._window.clear()
        self._means.clear()

    @property
    def bias_radps(self):
        return tuple(map(float, self._bias))

    @property
    def sigma_radps(self):
        return tuple(map(float, np.sqrt(self._var)))

    @property
    def motion_bias_radps(self):
        """Stable fallback for motion. Use bias_radps for the actual applied forecast."""
        return tuple(map(float, self._settled))

    @property
    def forecast_enabled(self):
        """Diagnostic predictor configured. Not qualified for magnetic fusion."""
        return self._forecast is not None

    @property
    def predicting(self):
        """Inside the forecast horizon. The last rate is held after expiry."""
        return self._trajectory is not None and self._elapsed < 30

    def _release(self, *, allow_prediction=False):
        if self._trajectory is not None and not allow_prediction:
            self._bias = self._settled.copy()
            self._trajectory = None
        if self._tracking:
            if (
                allow_prediction
                and self._forecast is not None
                and len(self._means) >= 29
            ):
                seed = (
                    self.seed.bias_radps
                    if self._can_use_seed and len(self._means) == 29
                    else None
                )
                self._trajectory = self._forecast.predict(
                    list(self._means)[-29:], seed=seed
                )
                self._elapsed = 0.0
        self._can_use_seed = False
        self._means.clear()
        if self._tracking:
            self._bias = self._settled.copy()
            # Handoff is not another independent observation.
            self._var = np.maximum(self._var, math.radians(0.01) ** 2)
            self._tracking = False

    def _predict(self, dt):
        self._var += self._q**2 * dt
        _require(np.max(self._var) <= self._limit**2, "uncertain bias, reinitialize")

    def _observe(self, a, w, temperatures, duration):
        # A rejected block carries the full prediction covariance forward.
        mean = w.mean(0)
        gravity = a.mean(0)
        delta = mean - self._bias
        self.innovation_squared = None
        if (
            abs(np.linalg.norm(gravity) / 9.80665 - 1) > 0.03
            or a.std(0).max() > 0.008 * 9.80665
            or np.linalg.norm(a - gravity, axis=1).max() >= 0.05 * 9.80665
            or w.std(0).max() > math.radians(0.22)
            or np.linalg.norm(w - mean, axis=1).max() >= math.radians(1.5)
            or np.linalg.norm(w, axis=1).max() > math.radians(3)
            or np.linalg.norm(delta) > math.radians(0.06)
            or np.linalg.norm(mean - _vec(self.seed.bias_radps)) > math.radians(0.10)
            or abs(
                temperatures[: len(w) // 2].mean() - temperatures[len(w) // 2 :].mean()
            )
            > 0.5
        ):
            self.reason = "motion or temperature"
            self._release()
            self.rejections += 1
            return
        # Non-overlapping averages. Use the larger of the modeled white
        # floor and observed variance of the mean. Never train on outliers.
        r = np.maximum(self._n**2 / duration, w.var(0) / len(w))
        total = self._var + r
        self.innovation_squared = float(np.sum(delta**2 / total))
        if self.innovation_squared > 11.345:
            self.reason = "innovation"
            self._release()
            self.rejections += 1
            return
        gain = self._var / total
        self._bias += gain * delta
        self._var = (1 - gain) ** 2 * self._var + gain**2 * r
        self._trajectory = None
        self._tracking = True
        self._means.append(mean)
        if len(self._means) >= 15:
            self._settled = np.mean(self._means, axis=0)
        self.updates += 1
        self.reason = "updated"

    def feed(self, sample, *, confirmed_stationary=False):
        """Return gyro corrected with the *prior*, then update for future samples."""
        _require(not self._broken, "tracker invalidated")
        try:
            s = self.seed
            trace = self._trace
            a, w = _sample(sample, trace)
            temp = _temp(sample)
            dt = _interval(self._last, sample)
            _require(
                abs(dt - self._period) < 0.5 * self._period
                and abs(temp - s.temperature_c) <= 1
                and s.session == trace.session
                and s.generation == trace.generation
                and binding(self._id, trace) == s.identity,
                "stale bias or interval",
            )
            now = sample.mcu_timestamp_us
            self._last = (now, sample.seq)
            if confirmed_stationary is not True:
                self._release(allow_prediction=True)
            if (
                self._trajectory is not None
                and abs(temp - self._forecast.temperature_c) > 1
            ):
                self._trajectory = None
                self._bias = self._settled.copy()
            if self._trajectory is not None:
                # No gyro or acceleration measurement enters the open-loop forecast.
                self._bias = self._trajectory[min(int(self._elapsed), 29)].copy()
                self._elapsed += dt
            prior = w - self._bias
            self._predict(dt)
            if confirmed_stationary is not True:
                self._window.clear()
                self.reason = "unconfirmed"
                self.innovation_squared = None
                return prior
            self._window.append((now, *a, *w, temp))
            span = now - self._window[0][0]
            if span >= 1_000_000:
                data = np.asarray(self._window)
                self._observe(data[:, 1:4], data[:, 4:7], data[:, 7], span * 1e-6)
                self._window.clear()
            return prior
        except (ValueError, TypeError, AttributeError, OverflowError):
            self._invalidate()
            raise
