"""Opt-in, single-consumer compensation of one uninterrupted raw V3 stream."""

import math
from typing import NamedTuple

from .imu_bias import DynamicGyroBias
from .imu_fusion import (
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


class CompensatedSample(NamedTuple):
    """Raw V3 plus optional derived SI values. Never substitute for a raw record."""

    raw: object
    quality: str
    accel_mps2: tuple | None = None
    gyro_radps: tuple | None = None
    applied_radps: tuple | None = None


class GyroOutputs(NamedTuple):
    """Two causal views of the same unmodified sample, advanced exactly once."""

    motion: CompensatedSample
    preview: CompensatedSample


class GyroCompensator:
    """One volatile startup fit followed by causal dynamic bias tracking.

    Supply True for 15 uninterrupted seconds of externally verified rest.
    A veto or lack of confirmation discards the partial fit. After startup
    None requests automatic detection, False forbids learning and True
    explicitly confirms rest. Never pass already compensated measurements.
    Discard the instance on stream changes or errors. No device I/O.
    """

    def __init__(
        self,
        device_id,
        trace,
        *,
        density,
        process_noise,
        stable_only=False,
        calibration=None,
    ):
        self._identity = binding(device_id, trace)
        _require(
            trace.accel_div == trace.gyro_div and 0 <= trace.accel_div <= 10,
            "invalid ODR",
        )
        _require(type(stable_only) is bool, "invalid stable_only")
        density, process_noise = _vec(density), _vec(process_noise)
        _require(
            all(0 < v < math.radians(0.05) for v in (*density, *process_noise)),
            "invalid filter uncertainty",
        )
        self._device_id = device_id
        self._trace = trace
        self._epoch = trace.session, trace.generation
        self._period = (trace.accel_div + 1) / 1125
        self._options = dict(
            density=tuple(density),
            process_noise=tuple(process_noise),
            stable_only=stable_only,
            auto_rest=True,
            allow_temperature_refit=True,
            calibration=calibration,
        )
        self._rows = []
        self._last = None
        self._tracker = None
        self._broken = False
        self._reason = "awaiting confirmed rest"
        self._rejections = 0
        self._interruptions = 0

    @property
    def ready(self):
        """A seed exists. Check the applied quality of each subsequent output."""
        return not self._broken and self._tracker is not None

    def status(self):
        """Return a snapshot. Runtime estimates are post-update, not retroactive."""
        result = dict(
            device_id=self._device_id,
            session=self._epoch[0],
            generation=self._epoch[1],
            ready=self.ready,
            startup_rejections=self._rejections,
            startup_interruptions=self._interruptions,
            time_us=self._last[0] if self._last else None,
            quality="invalid" if self._broken else "initializing",
            reason="invalidated" if self._broken else self._reason,
            rest_us=self._last[0] - self._rows[0].mcu_timestamp_us if self._rows else 0,
        )
        if self.ready:
            seed = self._tracker.seed
            result.update(
                self._tracker.status(),
                seed_start_us=seed.first_us,
                seed_end_us=seed.last_us,
                seed_radps=seed.bias_radps,
                seed_temperature_c=seed.temperature_c,
                rest_us=seed.last_us - seed.first_us,
            )
        return result

    def _bootstrap(self, sample, confirmed):
        trace = self._trace
        _require(
            (trace.session, trace.generation) == self._epoch
            and binding(self._device_id, trace) == self._identity,
            "changed stream binding",
        )
        _sample(sample, trace)
        _temp(sample)
        if self._last is not None:
            dt = _interval(self._last, sample)
            _require(
                _grid_period_ok(dt, trace.accel_div + 1),
                "discontinuous V3 period",
            )
        self._last = sample.mcu_timestamp_us, sample.seq
        if confirmed is not True:
            if self._rows:
                self._interruptions += 1
                self._rows.clear()
            self._reason = (
                "motion veto" if confirmed is False else "awaiting confirmed rest"
            )
            return
        _require(
            not self._rows or self._rows[0] is not sample, "reused bootstrap sample"
        )
        self._rows.append(sample)
        self._reason = "collecting confirmed rest"
        if self._last[0] - self._rows[0].mcu_timestamp_us < 15_000_000:
            return
        try:
            seed = SessionGyroBias.fit(
                self._device_id, trace, self._rows, confirmed_stationary=True
            )
        except _UnstableRest as exc:
            self._rejections += 1
            self._reason = str(exc)
            return
        finally:
            self._rows.clear()
        self._tracker = DynamicGyroBias(self._device_id, trace, seed, **self._options)

    def feed_dual(self, sample, *, confirmed_stationary=None):
        """Use instead of feed. Route motion to integration, preview to rest diagnostics.

        The preview may use reversible estimates that attenuate slow yaw. Both
        views inherit the same startup, invalidation and temperature limits.
        """
        preview = self.feed(sample, confirmed_stationary=confirmed_stationary)
        if preview.gyro_radps is None:
            return GyroOutputs(preview, preview)
        motion_bias = self._tracker.applied_motion_radps
        if motion_bias is preview.applied_radps:
            return GyroOutputs(preview, preview)
        motion = preview._replace(
            gyro_radps=tuple(
                w + fast - slow
                for w, fast, slow in zip(
                    preview.gyro_radps, preview.applied_radps, motion_bias
                )
            ),
            applied_radps=motion_bias,
        )
        return GyroOutputs(motion, preview)

    def feed(self, sample, *, confirmed_stationary=None):
        """The row completing the fit is still initialization, never scored in-sample."""
        _require(not self._broken, "compensator invalidated")
        try:
            _require(
                confirmed_stationary is None or type(confirmed_stationary) is bool,
                "stationary decision must be True, False or None",
            )
            if self._tracker is None:
                self._bootstrap(sample, confirmed_stationary)
                return CompensatedSample(sample, "initializing")
            tracker = self._tracker
            rate = tracker.feed(sample, confirmed_stationary=confirmed_stationary)
            return CompensatedSample(
                sample,
                tracker.applied_quality,
                tuple(tracker.corrected_accel),
                tuple(rate),
                tracker.applied_radps,
            )
        except Exception:
            self._rows.clear()
            self._broken = True
            raise
