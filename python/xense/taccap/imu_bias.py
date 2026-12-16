"""Volatile, confidence-gated zero-rate updates for one raw V3 interval."""

import math
from collections import deque

import numpy as np

from .imu_fusion import (
    GyroModel,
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

    Start with an independently verified rest seed. Further learning requires
    explicit confirmation unless auto_rest is enabled. False always vetoes it.
    No Flash I/O, temperature extrapolation, angle reset or in-place correction.
    Create a new tracker after an invalid interval. Use feed OR Attitude.feed.
    """

    def __init__(
        self,
        device_id,
        trace,
        seed,
        *,
        density,
        process_noise,
        forecast=None,
        auto_rest=False,
        strict=False,
        calibration=None,
    ):
        _require(isinstance(seed, SessionGyroBias), "expected a session bias")
        seed._bind(binding(device_id, trace), trace)
        _require(
            type(auto_rest) is bool and type(strict) is bool, "invalid tracker mode"
        )
        self._auto = auto_rest
        self._strict = strict

        self._gyro_model = None
        if isinstance(calibration, GyroModel):
            _require(
                calibration.identity == seed.identity and forecast is None,
                "thermal identity or mode mismatch",
            )
            self._gyro_model = calibration
            calibration = None
        self._calibration = calibration
        self._filtered_temp = seed.temperature_c
        self._degraded = False
        self.degradations = self.recoveries = 0
        self._stable = 0.0
        self._rest_sum = np.zeros(3)
        self._recent = deque(maxlen=6)
        self._from_seed = seed.holdout_end is None
        self._mode = None
        self._tilt = deque(maxlen=50)
        self.reanchors = 0
        self._turn = deque(maxlen=15)
        self._turning = False
        self.corrected_accel = None
        self.applied_radps = self.applied_quality = None
        if forecast is not None:
            _require(
                not auto_rest and calibration is None,
                "forecast needs raw explicit updates",
            )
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
        self.thermal = self._gyro_model is not None
        if self._gyro_model is not None:
            self._bias -= self._gyro_model.bias(seed.temperature_c)
        if calibration is not None:
            from .imu_calibration import Model
            from .imu_fusion import _check_calibration
            from .imu_precision import correct

            _require(type(calibration) is Model, "expected a calibration model")
            _check_calibration(trace, calibration)
            self.thermal = bool(calibration.flags & 8)
            # Rebase the RAW seed into the same SI frame as every later measurement.
            _, self._bias = correct(
                calibration, np.zeros(3), self._bias, seed.temperature_c
            )
        self._reference = self._bias.copy()
        self._anchor = self._reference.copy()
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

    @property
    def quality(self):
        if self._broken:
            return "invalid"
        if self._degraded:
            return "degraded"
        if self._var.max() >= (0.8 * self._limit) ** 2:
            return "warning"
        return "tracking" if self._tracking else "coasting"

    def status(self):
        """Post-update diagnostics. Applied bias is from the most recent output."""
        return dict(
            time_us=self._last[0],
            quality=self.quality,
            reason=self.reason,
            sigma_radps=self.sigma_radps,
            bias_radps=self.bias_radps,
            applied_radps=self.applied_radps,
            applied_quality=self.applied_quality,
            thermal=self.thermal,
            updates=self.updates,
            rejections=self.rejections,
            degradations=self.degradations,
            recoveries=self.recoveries,
            reanchors=self.reanchors,
            innovation_squared=self.innovation_squared,
        )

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
        self._from_seed = False
        self._can_use_seed = False
        self._means.clear()
        self._stable = 0.0
        self._rest_sum.fill(0)
        if self._tracking:
            self._bias = self._settled.copy()
            # Handoff is not another independent observation.
            self._var = np.maximum(self._var, math.radians(0.01) ** 2)
            self._tracking = False

    def _predict(self, dt):
        self._var += self._q**2 * dt
        if self._var.max() > self._limit**2 and not self._degraded:
            _require(not self._strict, "uncertain bias, reinitialize")
            self._degrade()

    def _degrade(self):
        if not self._degraded:
            self._release()
            # Hold the vetted slow component, dropping only the fast estimate
            # and forecast. Removing the DC trim would introduce a rate step.
            self._bias = self._settled.copy()
            self._turn.clear()
            self._turning = False
            self._degraded = True
            self.degradations += 1
            self._recent.clear()
            self._window.clear()
            self.reason = "uncertain"

    def _accept(self, mean, r, duration, *, automatic):
        if self._degraded:
            self._stable += duration
            self._rest_sum += duration * mean
            if self._stable < 3.0:
                self.reason = "reacquiring"
                return
            # A fresh handoff anchor, not a revival of the pre-fault bias.
            # Keep the last block variance instead of assuming independent noise.
            mean = self._rest_sum / self._stable
        gain = self._var / (self._var + r)
        if automatic:
            # A fast rate is applied only during sustained quiescence. Account
            # for the actual gain in the Joseph covariance update.
            gain = np.maximum(gain, 0.80)
        if self._degraded:
            gain = np.ones(3)
        v = (1 - gain) ** 2 * self._var + gain**2 * r
        if v.max() >= self._limit**2:
            self._reject("noisy observation")
            return
        if self._degraded:
            self._degraded = False
            self.recoveries += 1
            self._settled = mean.copy()
        self._bias += gain * (mean - self._bias)
        self._var = v
        self._tracking = True
        self._trajectory = None
        if automatic:
            # Slow state follows only vetted rest observations, never motion.
            self._settled += (1 - math.exp(-duration / 20)) * (mean - self._settled)
        else:
            self._means.append(mean)
            if len(self._means) >= 15:
                self._settled = np.mean(self._means, axis=0)
        self.updates += 1
        self.reason = "updated"

    def _reject(self, reason):
        self.reason = reason
        self._release()
        self._recent.clear()
        self.rejections += 1

    def _check_tilt(self, mean, gravity, temp):
        """Test a sparse sensor-axis step against 10 s of measured gravity.

        The transverse discrepancy must predict a tilt that is clearly absent.
        Never infer a free yaw offset or accept an axis close to gravity.
        """
        if self._tracking or np.linalg.norm(mean - self._settled) > math.radians(0.20):
            self._tilt.clear()
            return
        self._tilt.append((mean, gravity / np.linalg.norm(gravity), temp))
        if len(self._tilt) < self._tilt.maxlen:
            return
        rates, directions, temps = map(np.asarray, zip(*self._tilt))
        g = directions.mean(0)
        g /= np.linalg.norm(g)
        if (
            np.ptp(temps) > 0.5
            or np.linalg.norm(directions - g, axis=1).max() > 0.003
            or np.linalg.norm(directions[:10].mean(0) - directions[-10:].mean(0))
            > 0.0015
        ):
            return
        delta = rates.mean(0) - self._settled
        transverse = delta - (g @ delta) * g
        if np.linalg.norm(transverse) < math.radians(0.05):
            return
        axis = int(np.argmax(abs(delta)))
        if abs(g[axis]) > 0.65:
            return
        offset = np.zeros(3)
        offset[axis] = transverse[axis] / (1 - g[axis] ** 2)
        if (
            np.linalg.norm(delta - offset) > math.radians(0.025)
            or np.linalg.norm(np.mean(rates[:25], 0) - np.mean(rates[25:], 0))
            > math.radians(0.025)
            or np.linalg.norm(self._settled + offset - self._reference)
            > math.radians(0.14)
        ):
            return
        # Reopen the gate with the one-axis hypothesis. Preserve prediction
        # uncertainty until new independent blocks support the estimate.
        self._settled += offset
        self._anchor = self._settled.copy()
        self._bias = self._settled.copy()
        self._release()
        self._turn.clear()
        self._turning = False
        self._recent.clear()
        self._tilt.clear()
        self.reanchors += 1

    def _observe(self, a, w, temperatures, duration, *, automatic=False):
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
            or abs(
                temperatures[: len(w) // 2].mean() - temperatures[len(w) // 2 :].mean()
            )
            > 0.5
        ):
            self._tilt.clear()
            self._turn.clear()
            self._reject("motion or temperature")
            return
        if automatic:
            self._check_tilt(mean, gravity, temperatures.mean())
            delta = mean - self._bias
        # Compare short innovations to the verified local step. The total
        # displacement of every new anchor stays bounded by the original seed.
        reference = self._anchor if automatic else self._reference
        if np.linalg.norm(delta) > math.radians(
            0.12 if automatic else 0.06
        ) or np.linalg.norm(mean - reference) > math.radians(
            0.14 if automatic else 0.10
        ):
            self._turn.clear()
            self._reject("motion or temperature")
            return
        # Non-overlapping averages. Use the larger of the modeled white
        # floor and observed variance of the mean. Never train on outliers.
        r = np.maximum(self._n**2 / duration, w.var(0) / len(w))
        total = self._var + r
        self.innovation_squared = float(np.sum(delta**2 / total))
        if automatic:
            g = gravity / np.linalg.norm(gravity)
            self._turn.append(float((mean - self._settled) @ g))
            if len(self._turn) == self._turn.maxlen:
                yaw = abs(sum(self._turn) / len(self._turn))
                self._turning = yaw > math.radians(0.018 if self._turning else 0.030)
            if self._turning:
                self._reject("sustained rotation")
                return
            if np.linalg.norm(mean - self._settled) > math.radians(0.03) and w.std(
                0
            ).max() < math.radians(0.01):
                self._reject("coherent rotation")
                return
            self._recent.append((mean, g, temperatures.mean()))
            # Immediately after a verified stationary seed there is recent
            # evidence. After any break, require the full entry interval.
            if len(self._recent) < (3 if self._from_seed else self._recent.maxlen):
                self.reason = "checking rest"
                return
            rates, directions, temps = zip(*self._recent)
            residual = np.mean(rates, axis=0) - self._settled
            if (
                abs(residual @ g) > math.radians(0.030)
                or np.linalg.norm(residual) > math.radians(0.055)
                or np.linalg.norm(directions[0] - g) > 0.003
                or np.ptp(temps) > 0.5
            ):
                self._reject("sustained motion or thermal transient")
                return
        elif self.innovation_squared > 11.345:
            self._reject("innovation")
            return
        self._accept(mean, r, duration, automatic=automatic)

    def _switch(self, mode):
        if self._mode == mode:
            return
        recent_rest = (
            mode == "auto" and self._mode == "manual" and len(self._means) >= 15
        )
        if self._mode is not None or mode == "hold":
            self._release(allow_prediction=mode == "hold")
            self._from_seed = recent_rest
        self._tilt.clear()
        self._turn.clear()
        self._turning = False
        self._mode = mode
        self._window.clear()
        self._recent.clear()

    def feed(self, sample, *, confirmed_stationary=None):
        """Use only prior state. None permits opt-in detection, False vetoes it."""
        _require(not self._broken, "tracker invalidated")
        try:
            s = self.seed
            trace = self._trace
            a, w = _sample(sample, trace)
            temp = _temp(sample)
            dt = _interval(self._last, sample)
            _require(
                abs(dt - self._period) < 0.5 * self._period
                and s.session == trace.session
                and s.generation == trace.generation
                and binding(self._id, trace) == s.identity,
                "stale bias or interval",
            )
            now = sample.mcu_timestamp_us
            self._last = (now, sample.seq)
            if self._calibration is not None:
                from .imu_precision import correct

                a, w = correct(self._calibration, a, w, temp)
            if self._gyro_model is not None:
                w = w - self._gyro_model.bias(temp)
            self.corrected_accel = a.copy()
            automatic = self._auto and confirmed_stationary is None
            mode = (
                "auto"
                if automatic
                else "manual"
                if confirmed_stationary is True
                else "hold"
            )
            self._switch(mode)
            self._predict(dt)
            # Smooth only the unmodelled thermal guard. Calibrated values
            # always use the actual temperature, including range checks.
            self._filtered_temp += (-math.expm1(-dt)) * (temp - self._filtered_temp)
            temp_bad = abs(temp - s.temperature_c) > 1
            if self._auto and not self._strict:
                temp_bad = (
                    abs(temp - s.temperature_c) > 1.5
                    or abs(self._filtered_temp - s.temperature_c) > 1
                )
            if (
                not (self._gyro_model or (self.thermal and self._calibration.flags & 4))
                and temp_bad
            ):
                _require(self._auto and not self._strict, "stale bias or interval")
                self._degrade()
                self._tilt.clear()
                self._reject("temperature outside seed range")
                self._window.clear()
                self.applied_quality = "degraded"
                self.applied_radps = (0.0, 0.0, 0.0)
                return w.copy()
            if (
                self._trajectory is not None
                and abs(temp - self._forecast.temperature_c) > 1
            ):
                self._release()
            if self._trajectory is not None:
                self._bias = self._trajectory[min(int(self._elapsed), 29)].copy()
                self._elapsed += dt
            self.applied_quality = self.quality
            self.applied_radps = self.bias_radps
            prior = w - self._bias
            if mode == "hold":
                self.reason = "uncertain" if self._degraded else "unconfirmed"
                self.innovation_squared = None
                return prior
            self._window.append((now, *a, *w, temp))
            span = now - self._window[0][0]
            if span >= (200_000 if automatic else 1_000_000):
                data = np.asarray(self._window)
                self._observe(
                    data[:, 1:4],
                    data[:, 4:7],
                    data[:, 7],
                    span * 1e-6,
                    automatic=automatic,
                )
                self._window.clear()
            return prior
        except (ValueError, TypeError, AttributeError, OverflowError):
            self._invalidate()
            raise
