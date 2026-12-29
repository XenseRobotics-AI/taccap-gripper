"""Volatile, confidence-gated zero-rate updates for one raw V3 interval."""

import math
from collections import deque
from typing import NamedTuple

import numpy as np

from .imu_fusion import (
    GyroModel,
    SessionGyroBias,
    _grid_period_ok,
    _interval,
    _require,
    _sample,
    _temp,
    _UnstableRest,
    _vec,
    binding,
)


def assess_recovery(status, *, release_us=None, timeout_us=5_000_000):
    """Classify one degraded recovery from a DynamicGyroBias.status() snapshot.

    Use the same MCU clock for an optional externally scheduled release. The
    first allowed sample is the default origin. Never move the deadline to a
    rejection or use a late disturbance to excuse an earlier timeout.
    """
    start = status["recovery_start_us"]
    now = status["time_us"]
    end = status["recovery_end_us"]
    hit = status["recovery_first_disturbance_us"]
    last = status["recovery_last_reject_us"]
    _require(type(timeout_us) is int and timeout_us > 0, "invalid recovery timeout")
    if release_us is None:
        release_us = start
    _require(
        start is not None
        and isinstance(release_us, (int, np.integer))
        and not isinstance(release_us, bool)
        and 0 <= release_us <= start <= now
        and (end is None or start <= end <= now)
        and all(
            t is None or start <= t <= (end if end is not None else now)
            for t in (hit, last)
        )
        and status["quality"] != "invalid",
        "invalid or missing recovery interval",
    )
    stop = end if end is not None else now
    deadline = int(release_us) + timeout_us
    late = stop > deadline
    if hit is not None and hit <= deadline:
        outcome = "disturbed"
    elif late:
        outcome = "late" if end is not None else "timeout"
    else:
        outcome = "recovered" if end is not None else "pending"
    return dict(
        outcome=outcome,
        timed_out=late,
        elapsed_us=stop - release_us,
        after_reject_us=None if last is None else stop - last,
        recovered=end is not None,
    )


class _RestBlock(NamedTuple):
    mean: np.ndarray
    direction: np.ndarray
    temp: float
    sigma: np.ndarray
    variance: np.ndarray
    duration: float
    end_us: int


class DynamicGyroBias:
    """Causal diagonal covariance filter. All rates and sigmas are SI.

    Start with an independently verified rest seed. Further learning requires
    explicit confirmation unless auto_rest is enabled. False always vetoes it.
    stable_only keeps provisional rest estimates out of the rate output.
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
        stable_only=False,
        allow_temperature_refit=False,
    ):
        _require(isinstance(seed, SessionGyroBias), "expected a session bias")
        seed._bind(binding(device_id, trace), trace)
        _require(
            type(auto_rest) is bool and type(strict) is bool, "invalid tracker mode"
        )
        _require(
            type(stable_only) is bool and (not stable_only or auto_rest),
            "stable_only requires automatic rest tracking",
        )
        _require(
            type(allow_temperature_refit) is bool
            and (
                not allow_temperature_refit
                or (auto_rest and not strict and seed.holdout_end is None)
            ),
            "temperature refit requires an unqualified automatic tracker",
        )
        self._allow_temperature_refit = allow_temperature_refit
        self._temperature_rows = []
        self.temperature_refits = 0
        self._temperature_reference = seed.temperature_c
        self._stable_only = stable_only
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
        self._recent = deque(maxlen=15)
        self._provisional = False
        self.last_candidate_us = None
        self.provisional_updates = 0
        self.rollbacks = 0
        self._from_seed = seed.holdout_end is None
        self._mode = None
        self._tilt = deque(maxlen=50)
        self.reanchors = 0
        self._turn = deque(maxlen=15)
        self._prior_turn = deque(maxlen=self._turn.maxlen)
        self._slow_step = 0
        self._shift = 0
        self._onset_us = None
        self._freeze_fast = False
        self._restarting = False
        self._veto_through = 0
        self._motion_through = 0
        self._tail = deque(maxlen=10)
        self._hold_checks = deque(maxlen=6)
        self._hold_parts = []
        self._hold_invalid = False
        self._drift_check = None
        self._fresh = []
        self.drift_recoveries = 0
        self._reset_recovery()
        self._turning = False
        self.corrected_accel = None
        self.applied_radps = self.applied_quality = None
        self.applied_motion_radps = None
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
        # Raw gyro scatter, per device/axis. Only confirmed blocks adapt it.
        self._scatter = self._n / math.sqrt(2 * self._period)
        self._pauses = deque(maxlen=10)
        self.noise_pauses = 0
        self.last_observation_us = seed.last_us
        self._gain = np.zeros(3)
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
            temperature_reference_c=self._temperature_reference,
            temperature_refits=self.temperature_refits,
            temperature_rest_us=(
                self._last[0] - self._temperature_rows[0].mcu_timestamp_us
                if self._temperature_rows
                else 0
            ),
            updates=self.updates,
            rejections=self.rejections,
            degradations=self.degradations,
            recoveries=self.recoveries,
            drift_recoveries=self.drift_recoveries,
            drift_check_active=self._drift_check is not None,
            fresh_blocks=len(self._fresh),
            reanchors=self.reanchors,
            noise_pauses=self.noise_pauses,
            last_observation_us=self.last_observation_us,
            candidate_blocks=len(self._recent),
            stable_only=self._stable_only,
            provisional=self._provisional,
            slow_turn_guard=bool(self._slow_step),
            veto_through_us=max(self._veto_through, self._motion_through),
            last_candidate_us=self.last_candidate_us,
            provisional_updates=self.provisional_updates,
            rollbacks=self.rollbacks,
            recovery_start_us=self._recovery_start,
            recovery_end_us=self._recovery_end,
            recovery_interruptions=self._interruptions,
            recovery_last_reject_us=self._rejected_at,
            recovery_last_reason=self._recovery_reason,
            recovery_first_disturbance_us=self._disturbance,
            recovery_evidence_s=(self._stable + sum(v.duration for v in self._fresh))
            if self._degraded
            else 0.0,
            gyro_scatter_radps=tuple(map(float, self._scatter)),
            last_gain=tuple(map(float, self._gain)),
            innovation_squared=self.innovation_squared,
        )

    def _invalidate(self):
        self._broken = True
        self._clear_drift()
        self._temperature_rows.clear()
        self._rollback()
        self._trajectory = None
        self.reason = "invalidated"
        self._window.clear()
        self._means.clear()
        self._recent.clear()
        self._pauses.clear()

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
        self._recent.clear()
        self._pauses.clear()
        self._from_seed = False
        self._can_use_seed = False
        self._means.clear()
        self._stable = 0.0
        self._rest_sum.fill(0)
        self._rollback()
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

    def _reset_recovery(self):
        self._recovery_start = self._recovery_end = None
        self._rejected_at = self._recovery_reason = self._disturbance = None
        self._interruptions = 0

    def _interrupt(self, reason, *, disturbed=False):
        if self._degraded and self._recovery_start is not None:
            self._interruptions += 1
            self._rejected_at = self._last[0]
            self._recovery_reason = reason
            if disturbed and self._disturbance is None:
                self._disturbance = self._last[0]

    def _degrade(self):
        if not self._degraded:
            self._release()
            # Hold the vetted slow component, dropping only the fast estimate
            # and forecast. Removing the DC trim would introduce a rate step.
            self._bias = self._settled.copy()
            self._clear_direction()
            self._turning = False
            self._degraded = True
            self._reset_recovery()
            self.degradations += 1
            self._recent.clear()
            if self._mode != "hold":
                self._window.clear()
            self.reason = "uncertain"

    def _accept(self, mean, r, duration, *, automatic, confidence=1.0):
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
            # Only the committed motion bias carries confidence forward. Limit
            # its bandwidth and propagate the actual gain, including delay.
            gain = np.minimum(gain, -math.expm1(-duration / 6.0) * confidence)
        if self._degraded:
            gain = np.ones(3)
        v = (1 - gain) ** 2 * self._var + gain**2 * r
        if v.max() >= self._limit**2:
            self._reject("noisy observation")
            return
        if self._degraded:
            self._degraded = False
            self.recoveries += 1
            self._recovery_end = self._last[0]
            self._settled = mean.copy()
        self._gain = gain
        if automatic:
            self._settled += gain * (mean - self._settled)
            if not self._provisional:
                self._bias = self._settled.copy()
        else:
            self._bias += gain * (mean - self._bias)
        self._var = v
        self._tracking = True
        self._trajectory = None
        if not automatic:
            self._means.append(mean)
            if len(self._means) >= 15:
                self._settled = np.mean(self._means, axis=0)
        self.updates += 1
        self.reason = "updated"

    def _reject(self, reason, *, disturbed=False):
        self._fresh.clear()
        if disturbed:
            self._clear_drift()
        self._interrupt(reason, disturbed=disturbed)
        self.reason = reason
        self._release()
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
        self._clear_direction()
        self._turning = False
        self._recent.clear()
        self._tilt.clear()
        self.reanchors += 1

    def _observe(self, a, w, temperatures, duration, *, automatic=False):
        # A rejected block carries the full prediction covariance forward.
        mean = w.mean(0)
        gravity = a.mean(0)
        sigma = w.std(0)
        noisy = sigma.max() > math.radians(0.22)
        self.innovation_squared = None
        if (
            abs(np.linalg.norm(gravity) / 9.80665 - 1) > 0.03
            or a.std(0).max() > 0.008 * 9.80665
            or np.linalg.norm(a - gravity, axis=1).max() >= 0.05 * 9.80665
            or (noisy and not automatic)
            or np.linalg.norm(w - mean, axis=1).max() >= math.radians(1.5)
            or np.linalg.norm(w, axis=1).max() > math.radians(3)
            or abs(
                temperatures[: len(w) // 2].mean() - temperatures[len(w) // 2 :].mean()
            )
            > 0.5
        ):
            self._tilt.clear()
            self._clear_direction()
            self._reject("motion or temperature", disturbed=True)
            return
        if automatic and not noisy and self._drift_check is None:
            self._check_tilt(mean, gravity, temperatures.mean())
        # A fast correction is for display only. It must never change
        # the motion gate, observation covariance, or subsequent commits.
        delta = mean - (self._settled if automatic else self._bias)
        # Compare short innovations to the verified local step. The total
        # displacement of every new anchor stays bounded by the original seed.
        reference = self._anchor if automatic else self._reference
        if automatic and self._drift_check is not None:
            predicted, g, axis = self._drift_check
            if axis is not None:
                expected = self._axis_offset(predicted, g, axis)
                delta -= expected
                reference = self._settled + expected
        if np.linalg.norm(delta) > math.radians(
            0.12 if automatic else 0.06
        ) or np.linalg.norm(mean - reference) > math.radians(
            0.14 if automatic else 0.10
        ):
            self._clear_direction()
            self._reject("motion or temperature")
            return
        # Non-overlapping averages. Use the larger of the modeled white
        # floor and observed variance of the mean. Never train on outliers.
        r = np.maximum(self._n**2 / duration, sigma**2 / len(w))
        total = self._var + r
        self.innovation_squared = float(np.sum(delta**2 / total))
        end_us = self._window[-1][0] if self._window else self._last[0]
        if automatic:
            block = _RestBlock(
                mean,
                gravity / np.linalg.norm(gravity),
                float(temperatures.mean()),
                sigma,
                r,
                duration,
                end_us,
            )
            if self._drift_check is not None:
                if noisy:
                    self._reject("excess gyro scatter")
                else:
                    self._check_fresh(block)
            else:
                self._auto_observe(block, noisy)
        elif self.innovation_squared > 11.345:
            self._reject("innovation")
        else:
            self._accept(mean, r, duration, automatic=False)
            if self.reason == "updated":
                self.last_observation_us = end_us

    def _clear_direction(self):
        self._turn.clear()
        self._prior_turn.clear()
        self._slow_step = 0
        self._shift = 0
        self._onset_us = None
        self._freeze_fast = False
        self._restarting = False

    def _check_shift(self, signed, now):
        previous = sum(self._prior_turn) / len(self._prior_turn)
        # A real onset can cancel preceding bias drift. Veto the entire
        # new window even when the absolute yaw is below the turn latch.
        if abs(signed - previous) > math.radians(0.020):
            self._motion_through = now
        if self._shift:
            # A single window drifting just below the release threshold
            # during a turn cannot certify its own return to rest.
            if self._shift * signed <= 0 or max(
                self._shift * signed, self._shift * previous
            ) < math.radians(0.010):
                self._shift = 0
                self._freeze_fast = False
            return
        step = signed - previous
        if (
            abs(signed) > math.radians(0.022)
            and abs(step) > math.radians(0.030)
            and signed * step > 0
        ):
            self._shift = 1 if signed > 0 else -1
            # A preceding short onset corroborates the independent slow
            # trend. Drop the temporary estimate without resetting the seed.
            self._freeze_fast = (
                self._onset_us is not None and now - self._onset_us <= 3_200_000
            )

    def _auto_observe(self, block, noisy):
        g = block.direction
        change = block.mean - self._settled
        if len(self._turn) == self._turn.maxlen:
            self._prior_turn.append(self._turn[0])
        self._turn.append(float(change @ g))
        if len(self._turn) == self._turn.maxlen:
            signed = sum(self._turn) / len(self._turn)
            yaw = abs(signed)
            # The full signed window disqualifies its own samples, not
            # just today's oldest candidate. Never let a quiet tail promote
            # the remaining motion blocks after the mean returns to zero.
            if yaw > math.radians(0.015):
                self._motion_through = block.end_us
            # Compare adjacent, disjoint windows. A local change can be
            # visible even if drift has cancelled much of the absolute rate.
            if len(self._prior_turn) == self._prior_turn.maxlen and not self._degraded:
                self._check_shift(signed, block.end_us)
            self._turning = yaw > math.radians(0.018 if self._turning else 0.030)
        # A short directional test can veto a candidate before the longer
        # hysteresis test enters. Both use the slow, not the fast, estimate.
        if (
            self._turning
            and len(self._turn) >= 6
            and all(abs(v) < math.radians(0.015) for v in list(self._turn)[-6:])
            # A corroborated shift also needs near-zero signed motion to
            # take this early exit. Otherwise retain both trend windows.
            and (
                not self._shift
                or abs(sum(list(self._turn)[-6:]) / 6) < math.radians(0.005)
            )
        ):
            self._turning = False
            self._clear_direction()
        if self._turning:
            self._reject("sustained rotation")
            return
        if np.linalg.norm(change) > math.radians(
            0.03
        ) and block.sigma.max() < math.radians(0.01):
            self._reject("coherent rotation")
            return
        if noisy:
            self._pause_noise(block, change)
            return
        self._pauses.append(False)
        self._propose(block)

    def _pause_noise(self, block, change):
        g = block.direction
        # Never fit a noisy observation. Permit two isolated, corroborated
        # pauses per ten blocks. An impact, consecutive noise or rotation
        # must discard candidates and reset accumulated recovery evidence.
        self._tilt.clear()
        limit = np.clip(1.6 * self._scatter, math.radians(0.22), math.radians(0.26))
        if (
            np.any(block.sigma > limit)
            or (self._pauses and self._pauses[-1])
            or sum(self._pauses) >= 2
            or np.linalg.norm(change) > math.radians(0.055)
            or abs(self._turn[-1]) > math.radians(0.025)
            or (self._recent and np.linalg.norm(g - self._recent[-1].direction) > 0.003)
        ):
            self._reject("excess gyro scatter")
            return
        self._pauses.append(True)
        self.noise_pauses += 1
        self.reason = "noise pause"

    def _propose(self, block):
        g = block.direction
        change = block.mean - self._settled
        self._recent.append(block)
        quiet = all(v.sigma.max() < math.radians(0.01) for v in self._recent)
        if (
            not self._from_seed
            and len(self._recent) < 6
            and abs(change @ g) > math.radians(0.015)
        ):
            self._veto_through = block.end_us
        if len(self._recent) < (3 if self._from_seed else 6):
            self.reason = "checking rest"
            return
        recent = list(self._recent)[-6:]
        residual = np.mean([v.mean for v in recent], axis=0) - self._settled
        yaw = abs(residual @ g)
        if (
            np.linalg.norm(residual) > math.radians(0.055)
            or np.linalg.norm(recent[0].direction - g) > 0.003
            or np.ptp([v.temp for v in recent]) > 0.5
        ):
            self._reject("sustained motion or thermal transient")
            return
        if self._degraded:
            if yaw > math.radians(0.025):
                # Reject ALL recovery evidence. For marginal yaw keep only
                # the sliding veto history. No block in this history is ever
                # averaged into the new bias or committed after recovery.
                if yaw > math.radians(0.030):
                    self._reject("recovery motion")
                else:
                    self._stable = 0.0
                    self._rest_sum.fill(0)
                    self.reason = "ambiguous recovery yaw"
                    self._interrupt(self.reason)
                    self.rejections += 1
                return
            # The last short window alone cannot prove rest. Check the
            # whole proposed handoff too, including the exact 0.025 dps edge.
            combined = self._stable + block.duration
            if combined >= 3.0:
                estimate = (self._rest_sum + block.duration * block.mean) / combined
                if abs((estimate - self._settled) @ g) >= math.radians(0.020):
                    self._reject("persistent recovery yaw")
                    return
            self._accept(block.mean, block.variance, block.duration, automatic=True)
            if self.reason == "updated":
                self.last_observation_us = block.end_us
                self._recent.clear()
            return
        # Apply only a reversible residual pending the longer directional test.
        # It cannot affect the fall-back, recovery, motion test or covariance.
        prev = recent[-2]
        # Test the onset against the preceding local baseline. A constant
        # small offset plus two noisy samples is not evidence of a new turn.
        history = list(self._turn)
        pair = ((block.mean + prev.mean - 2 * self._settled) @ g) * 0.5
        before = history[-8:-2]
        baseline = sum(before) / len(before) if len(before) >= 3 else 0.0
        onset = abs(pair) > math.radians(0.037) and (
            abs(pair - baseline) > math.radians(0.025) or yaw > math.radians(0.030)
        )
        if onset:
            self._onset_us = block.end_us
        # Two coherent signed blocks following a small local step may be
        # the beginning of a very slow yaw. Compare against the slow anchor
        # before the first moving block can become a provisional estimate.
        # Keep a separate hysteresis latch: the rolling baseline will itself
        # move during a turn and must not certify that turn as rest.
        a = float((prev.mean - self._settled) @ prev.direction)
        b = float(change @ g)
        # A two-block step must resolve above the local variation of
        # block means. Otherwise defer to the longer signed-rate tests.
        scatter = math.sqrt(
            sum((u - baseline) ** 2 for u in before) / max(1, len(before) - 1)
        )
        if (
            not self._slow_step
            and a * b > 0
            and min(abs(a), abs(b)) > math.radians(0.020)
            and abs(a - b) < math.radians(0.010)
            and abs(pair - baseline) > max(math.radians(0.020), 2.5 * scatter)
            and pair * (pair - baseline) > 0
        ):
            self._slow_step = 1 if pair > 0 else -1
        if self._slow_step:
            self._veto_through = block.end_us
            self._rollback()
            if max(self._slow_step * a, self._slow_step * b) < math.radians(0.012):
                self._slow_step = 0
            self.reason = "slow turn guard"
            return
        if self._freeze_fast:
            self._veto_through = block.end_us
            self._rollback()
            self.reason = "directional shift"
            return
        startup = (
            not self._tracking
            and len(self._turn) >= 12
            and abs(sum(self._turn) / len(self._turn)) > math.radians(0.022)
        )
        if onset or abs(change @ g) > math.radians(0.075) or startup:
            self._veto_through = block.end_us
            # Do not carry an opposite-sign correction into a possible turn.
            if (
                startup
                or yaw > math.radians(0.037)
                or pair * ((self._bias - self._settled) @ g) < 0
            ):
                self._rollback()
            self.reason = "suspected motion"
            return
        if self._shift:
            self._veto_through = block.end_us
        if not self._tracking and not self._from_seed:
            # The first evidence after a break straddles an unknown boundary.
            # Require a return to low yaw before enabling fast updates.
            level = abs(sum(history) / len(history))
            if level > math.radians(0.022):
                self._restarting = True
            elif level < math.radians(0.010):
                self._restarting = False
        if self._restarting:
            self._veto_through = block.end_us
            self._rollback()
            self.reason = "uncertain direction"
            return
        self.reason = "candidate"
        if (
            not self._stable_only
            and prev.end_us > self._veto_through
            and abs((prev.mean - self._settled) @ prev.direction) <= math.radians(0.075)
        ):
            gain = 0.80 / (1 + 0.05 * (yaw / math.radians(0.030)) ** 2)
            self._bias += gain * (prev.mean - self._bias)
            self.last_candidate_us = prev.end_us
            self._provisional = True
            self.provisional_updates += 1
        if len(self._recent) < (
            (3 if self._from_seed else 6) if quiet else self._recent.maxlen
        ):
            return
        candidate = self._recent.popleft()
        # Recheck the candidate and its local context before committing.
        # A quiet tail after stopping cannot certify the earlier motion.
        if (
            self._shift
            or candidate.end_us <= max(self._veto_through, self._motion_through)
            or abs((candidate.mean - self._settled) @ candidate.direction)
            > math.radians(0.055)
        ):
            return
        lag = (block.end_us - candidate.end_us) * 1e-6
        effective = candidate.variance + self._q**2 * lag
        if abs(sum(self._turn) / len(self._turn)) > math.radians(0.015):
            return
        self._accept(
            candidate.mean,
            effective,
            candidate.duration,
            automatic=True,
            confidence=max(0.5, 1 - 0.25 * (yaw / math.radians(0.03)) ** 2),
        )
        if self.reason == "updated":
            self.last_observation_us = candidate.end_us
            self._scatter += 0.15 * (candidate.sigma - self._scatter)

    def _rollback(self):
        if self._provisional:
            self._bias = self._settled.copy()
            self.rollbacks += 1
            self._provisional = False

    def _clear_drift(self):
        self._tail.clear()
        self._hold_checks.clear()
        self._hold_parts.clear()
        self._hold_invalid = False
        self._fresh.clear()
        self._drift_check = None

    def _check_hold(self, a, w, temp):
        """Veto-only context. Never feed a held sample into a bias or covariance."""
        self._window.append((*a, *w, temp))
        # Limit synchronous reductions to one nominal second at any ODR.
        if len(self._window) < round(1 / self._period):
            return
        values = np.asarray(self._window)
        self._window.clear()
        gravity = values[:, :3] / 9.80665
        g = gravity.mean(0)
        rates = values[:, 3:6] - self._settled
        mean = rates.mean(0)
        if (
            abs(np.linalg.norm(g) - 1) > 0.03
            or gravity.std(0).max() > 0.008
            or np.linalg.norm(gravity - g, axis=1).max() >= 0.05
            or rates.std(0).max() > math.radians(0.22)
            or np.linalg.norm(rates - mean, axis=1).max() >= math.radians(1.5)
            or np.linalg.norm(mean) > math.radians(0.20)
            or np.max(np.abs(values[:, 6] - values[:, 6].mean())) > 1
        ):
            self._hold_invalid = True
            self._tail.clear()
            return
        part = (mean, g, values[:, 6].mean())
        self._tail.append(part)
        if self._hold_invalid or np.linalg.norm(mean) > math.radians(0.10):
            self._hold_invalid = True
            return
        self._hold_parts.append(part)
        if len(self._hold_parts) < 10:
            return
        rates, directions, temperatures = map(np.asarray, zip(*self._hold_parts))
        self._hold_parts.clear()
        mean = rates.mean(0)
        g = directions.mean(0)
        g /= np.linalg.norm(g)
        yaw = float(mean @ g)
        # Reject a turn already present at the veto boundary or a subsequent
        # step. Only a gradual change from near the prior is admissible.
        previous, direction = (
            self._hold_checks[-1] if self._hold_checks else (np.zeros(3), g)
        )
        if (
            np.ptp(temperatures) > 0.5
            or np.linalg.norm(directions - directions.mean(0), axis=1).max() > 0.003
            or np.linalg.norm(mean) > math.radians(0.055)
            or abs(yaw) > math.radians(0.035)
            or abs((mean - previous) @ g) > math.radians(0.015)
            or np.linalg.norm(g - direction) > 0.0015
        ):
            self._hold_invalid = True
            return
        self._hold_checks.append((mean, g))

    @staticmethod
    def _axis_offset(delta, g, axis):
        # Solve only the observable component, never the free yaw term.
        transverse = delta - (delta @ g) * g
        offset = np.zeros(3)
        offset[axis] = transverse[axis] / (1 - g[axis] ** 2)
        return offset

    def _step_context(self):
        """Was the final held tilt stable despite a large transverse rate?"""
        if len(self._tail) < self._tail.maxlen:
            return None
        means, directions, temps = map(np.asarray, zip(*self._tail))
        directions /= np.linalg.norm(directions, axis=1)[:, None]
        g = directions.mean(0)
        g /= np.linalg.norm(g)
        delta = means.mean(0)
        axis = int(np.argmax(abs(delta)))
        if abs(g[axis]) > 0.65 or np.ptp(temps) > 0.5:
            return None
        offset = self._axis_offset(delta, g, axis)
        if (
            np.linalg.norm(directions - g, axis=1).max() > 0.0015
            or np.linalg.norm(means[:5].mean(0) - means[5:].mean(0))
            > math.radians(0.025)
            or np.linalg.norm(np.cross(delta, g)) < math.radians(0.050)
            or np.linalg.norm(delta - offset) > math.radians(0.020)
            or np.linalg.norm(self._settled + offset - self._reference)
            > math.radians(0.14)
        ):
            return None
        return delta, g, axis

    def _drift_context(self):
        if self._hold_invalid or len(self._hold_checks) < self._hold_checks.maxlen:
            return self._step_context()
        means, directions = map(np.asarray, zip(*self._hold_checks))
        g = directions[-1]
        residual = means[-3:].mean(0)
        yaw = float(residual @ g)
        # Independent transverse discrepancy without the predicted tilt.
        # Pure yaw, a changed pose and unstable history cannot authorize this path.
        if (
            abs(yaw) < math.radians(0.015)
            or (
                self._hold_parts
                and abs(
                    (np.mean([v[0] for v in self._hold_parts], axis=0) - residual) @ g
                )
                > math.radians(0.015)
            )
            or np.ptp(means[-3:] @ g) > math.radians(0.010)
            or np.linalg.norm(residual - yaw * g) < math.radians(0.015)
            or np.linalg.norm(directions - g, axis=1).max() > 0.0015
        ):
            return None
        return residual, g, None

    def _check_fresh(self, block):
        """Compare a new holdout to the drift hypothesis, never fit the veto."""
        predicted, g, axis = self._drift_check
        self._fresh.append(block)
        if np.linalg.norm(block.direction - g) > 0.003:
            self._clear_drift()
            self._reject("recovery tilt", disturbed=True)
            return
        if len(self._fresh) < 20:
            self.reason = "checking drift after hold"
            return
        means = np.array([v.mean for v in self._fresh])
        delta = means.mean(0) - self._settled
        split = means[:10].mean(0) - means[10:].mean(0)
        if (
            abs((delta - predicted) @ g) > math.radians(0.012)
            or np.linalg.norm(delta - predicted) > math.radians(0.025)
            or (axis is None and np.linalg.norm(delta) > math.radians(0.055))
            or np.linalg.norm(split) > math.radians(0.025)
            or np.ptp([v.temp for v in self._fresh]) > 0.5
        ):
            self._fresh.clear()
            self._reject("inconsistent drift")
            return
        estimate = means.mean(0)
        if axis is not None:
            # Fit the offset from released data only. A changing yaw in
            # either direction vetoes this handoff, including cancellation.
            offset = self._axis_offset(delta, g, axis)
            old = self._axis_offset(predicted, g, axis)
            estimate = self._settled + offset
            if (
                np.linalg.norm(np.cross(delta, g)) < math.radians(0.050)
                or np.linalg.norm(delta - offset) > math.radians(0.020)
                or abs((delta - offset - predicted + old) @ g) > math.radians(0.012)
                or np.linalg.norm(estimate - self._reference) > math.radians(0.14)
            ):
                self._reject("ambiguous transverse step")
                return
        evidence = self._fresh
        self._fresh = []
        self._drift_check = None
        self._accept(
            estimate,
            np.max([v.variance for v in evidence], axis=0),
            sum(v.duration for v in evidence),
            automatic=True,
        )
        if self.reason == "updated":
            self.last_observation_us = block.end_us
            self.drift_recoveries += 1
            if axis is not None:
                self._anchor = self._settled.copy()
                self.reanchors += 1

    def _switch(self, mode):
        if self._mode == mode:
            return
        context = (
            self._drift_context()
            if self._mode == "hold" and mode == "auto" and self._degraded
            else None
        )
        self._clear_drift()
        self._drift_check = context
        recent_rest = (
            mode == "auto" and self._mode == "manual" and len(self._means) >= 15
        )
        if self._mode is not None or mode == "hold":
            self._release(allow_prediction=mode == "hold")
            self._from_seed = recent_rest
        self._tilt.clear()
        self._clear_direction()
        self._turning = False
        if self._degraded:
            self._reset_recovery()
        self._mode = mode
        self._window.clear()
        self._recent.clear()

    def _refit_temperature(self, sample):
        """Out of seed range, never extrapolate or use auto-rest as authority."""
        rows = self._temperature_rows
        _require(not rows or rows[0] is not sample, "reused thermal sample")
        rows.append(sample)
        self.reason = "confirming rest at new temperature"
        if self._last[0] - rows[0].mcu_timestamp_us < 15_000_000:
            return
        try:
            fresh = SessionGyroBias.fit(
                self._id, self._trace, rows, confirmed_stationary=True
            )
        except _UnstableRest:
            self._reject("unstable thermal rest", disturbed=True)
            return
        finally:
            rows.clear()
        mean = _vec(fresh.bias_radps)
        if self._calibration is not None:
            from .imu_precision import correct

            _, mean = correct(self._calibration, np.zeros(3), mean, fresh.temperature_c)
        # Preserve the original seed for audit and all recovery deadlines.
        # Use the same uncertainty floor as startup. Apply from the NEXT row.
        self._filtered_temp = self._temperature_reference = fresh.temperature_c
        self._reference = mean.copy()
        self._anchor = mean.copy()
        self._settled = mean.copy()
        self._bias = mean.copy()
        self._var = np.maximum(
            self._n**2 / ((fresh.last_us - fresh.first_us) * 1e-6),
            math.radians(0.01) ** 2,
        )
        self._degraded = False
        self._recovery_end = self.last_observation_us = fresh.last_us
        self.recoveries += 1
        self.temperature_refits += 1
        self.reason = "confirmed rest at new temperature"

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
                _grid_period_ok(dt, trace.accel_div + 1)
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
            if self._degraded and mode != "hold" and self._recovery_start is None:
                self._recovery_start = now
            # Smooth only the unmodelled thermal guard. Calibrated values
            # always use the actual temperature, including range checks.
            self._filtered_temp += (-math.expm1(-dt)) * (temp - self._filtered_temp)
            temp_bad = abs(temp - self._temperature_reference) > 1
            if self._auto and not self._strict:
                temp_bad = (
                    abs(temp - self._temperature_reference) > 1.5
                    or abs(self._filtered_temp - self._temperature_reference) > 1
                )
            if (
                not (self._gyro_model or (self.thermal and self._calibration.flags & 4))
                and temp_bad
            ):
                _require(self._auto and not self._strict, "stale bias or interval")
                self._degrade()
                self._tilt.clear()
                self._window.clear()
                self._clear_drift()
                self._hold_invalid = True
                self.applied_quality = "degraded"
                self.applied_radps = (0.0, 0.0, 0.0)
                self.applied_motion_radps = self.applied_radps
                if self._allow_temperature_refit and confirmed_stationary is True:
                    if self._recovery_start is None:
                        self._recovery_start = now
                    self._refit_temperature(sample)
                else:
                    self._temperature_rows.clear()
                    self._reject("temperature outside seed range")
                return w.copy()
            self._temperature_rows.clear()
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
            # Capture BEFORE observing the current block. A rollback or
            # update at this boundary only affects the next sample.
            self.applied_motion_radps = (
                self.motion_bias_radps if self._provisional else self.applied_radps
            )
            prior = w - self._bias
            if mode == "hold":
                if self._auto and not self._strict:
                    self._check_hold(a, w, temp)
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
