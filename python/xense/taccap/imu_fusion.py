"""Opt-in V3 attitude in device axes. Keeps raw samples immutable.

Use one instance per verified stream, from a consumer thread. Snapshots are
already hard/soft iron corrected. A MagBatch or the cached prefix is not a
snapshot. Heading is relative to the first accepted local field, not true north.
"""

import hashlib
import json
import math
import os
import tempfile
from collections import deque
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import numpy as np


def _require(ok, why):
    if not ok:
        raise ValueError(why)


def _vec(value):
    v = np.asarray(value, dtype=float)
    _require(v.shape == (3,) and np.isfinite(v).all(), "invalid sensor vector")
    return v


def binding(device_id, trace):
    """Stable identity and actual hardware trim/config, excluding the boot epoch."""
    _require(
        isinstance(device_id, str) and device_id.strip() and "Z0000" not in device_id,
        "unique device or fixture asset ID required",
    )
    _require(
        trace.config_valid
        and trace.calibration_valid
        and trace.session
        and trace.generation
        and trace.build_id
        and len(trace.offset_words) == 6,
        "unverified hardware trim",
    )
    return json.dumps(
        [
            device_id,
            int(trace.role),
            list(map(int, trace.offset_words)),
            int(trace.accel_cfg),
            int(trace.gyro_cfg),
            int(trace.accel_div),
            int(trace.gyro_div),
            str(trace.build_id),
        ],
        separators=(",", ":"),
    )


def _sample(s, trace):
    _require(
        s.timestamp_is_64bit
        and s.timestamp_valid
        and not s.timestamp_discontinuity
        and s.boot_session_id == trace.session
        and s.mcu_timestamp_us > 0
        and 0 <= s.seq <= 65535
        and s.valid_flag & 3 == 3
        and not s.saturation_mask
        and s.accel_fs == (trace.accel_cfg >> 1) & 3
        and s.gyro_fs == (trace.gyro_cfg >> 1) & 3,
        "invalid V3 sample or session",
    )
    return _vec(s.accel_mps2), _vec(s.gyro_radps)


def _temp(s):
    _require(s.valid_flag & 8 and -40 <= s.temperature_c <= 85, "invalid temperature")
    return float(s.temperature_c)


def _interval(prev, s):
    dt = (s.mcu_timestamp_us - prev[0]) * 1e-6
    _require(0 < dt <= 0.03 and (s.seq - prev[1]) % 65536 == 1, "discontinuous V3")
    return dt


def _grid_period_ok(dt, divisor):
    """Firmware 1.3.4.13 native V3 grid interval, including a skipped tick.

    Normal grid steps are nominally divisor/1125 s; a slow chip skips a grid
    point without a fresh raw sample (~2 nominal periods). Match the firmware's
    exact integer microsecond bounds (0.5 .. 2.1 nominal periods).
    """
    us = round(dt * 1e6)
    return 500000 * divisor // 1125 <= us <= 2100000 * divisor // 1125


def _grid_diff_ok(diff_us, divisor):
    return bool(
        np.all(
            (diff_us >= 500000 * divisor // 1125)
            & (diff_us <= 2100000 * divisor // 1125)
        )
    )


class _UnstableRest(ValueError):
    """A valid stream with insufficient physical evidence of rest."""


def _require_rest(ok, why):
    if not ok:
        raise _UnstableRest(why)


def _window(rows, trace, *, session_fit=False):
    # The caller independently confirms physical stillness. Low constant
    # turn rate alone cannot be distinguished from gyroscope bias.
    a, w, temp = [], [], []
    last = None
    for s in rows:
        ai, wi = _sample(s, trace)
        if last:
            _interval(last, s)
        else:
            first = s.mcu_timestamp_us
        last = s.mcu_timestamp_us, s.seq
        a.append(ai)
        w.append(wi)
        temp.append(_temp(s))
    _require(len(a) >= 150 and last[0] - first >= 1500000, "short stationary window")
    a = np.array(a) / 9.80665
    w = np.rad2deg(w)
    if session_fit:
        _require(
            trace.accel_div == trace.gyro_div and 0 <= trace.accel_div <= 10,
            "invalid ODR",
        )
        times = np.array([s.mcu_timestamp_us - first for s in rows])
        # Instantaneous temperatures have quantization noise. Bound both
        # the excursions and drift of one-second averages. Never smooth the gyro.
        blocks = np.array_split(np.asarray(temp), max(1, int(times[-1] // 1_000_000)))
        _require(
            _grid_diff_ok(np.diff(times), trace.accel_div + 1),
            "discontinuous V3 stationary interval",
        )
        _require_rest(
            np.max(np.abs(temp - np.mean(temp))) <= 1
            and np.ptp([x.mean() for x in blocks]) <= 0.5
            and np.max(np.linalg.norm(a - a.mean(0), axis=1)) < 0.05
            and np.max(np.linalg.norm(w - w.mean(0), axis=1)) < 1.5,
            "unstable stationary interval",
        )
    _require_rest(
        (session_fit or np.ptp(temp) <= 1)
        and abs(np.linalg.norm(a.mean(0)) - 1) <= 0.03
        and a.std(0).max() <= 0.008
        and w.std(0).max() <= 0.22
        and np.linalg.norm(w, axis=1).max() <= 3,
        "unstable calibration window",
    )
    return first, last[0], float(np.mean(temp)), w.mean(0)


@dataclass(frozen=True)
class SessionGyroBias:
    """Fixed, volatile zero-rate estimate from an externally verified stationary interval."""

    identity: str
    session: int
    generation: int
    first_us: int
    last_us: int
    last_seq: int
    count: int
    temperature_c: float
    bias_radps: tuple
    holdout_end: tuple | None = None
    _accepted: tuple = field(default=(), init=False, repr=False, compare=False)

    def _snapshot(self):
        return (
            self.identity,
            self.session,
            self.generation,
            self.first_us,
            self.last_us,
            self.last_seq,
            self.count,
            self.temperature_c,
            self.bias_radps,
            self.holdout_end,
        )

    @property
    def qualified(self):
        return self.holdout_end is not None and self._accepted == self._snapshot()

    @classmethod
    def fit(cls, device_id, trace, rows, *, confirmed_stationary):
        """Use 15 s or more of contiguous, uncorrected V3 in this stream only."""
        _require(
            confirmed_stationary is True, "external stillness confirmation required"
        )
        identity = binding(device_id, trace)
        rows = list(rows)
        first, last, temp, mean = _window(rows, trace, session_fit=True)
        _require(last - first >= 15_000_000, "need 15 seconds of stationary V3")
        return cls(
            identity,
            trace.session,
            trace.generation,
            first,
            last,
            rows[-1].seq,
            len(rows),
            temp,
            tuple(map(float, np.deg2rad(mean))),
        )

    def _bind(self, identity, trace):
        _require(
            self.identity == identity
            and self.session == trace.session
            and self.generation == trace.generation
            and self.last_us - self.first_us >= 15_000_000
            and trace.gyro_div == trace.accel_div
            and 0 <= trace.accel_div <= 10
            and np.linalg.norm(_vec(self.bias_radps)) <= math.radians(3),
            "stationary identity or estimate mismatch",
        )

    def qualify(
        self, device_id, trace, rows, *, confirmed_stationary, max_net_deg, max_peak_deg
    ):
        """Gate the next live sample on a disjoint 30 s holdout, without refitting."""
        _require(self.holdout_end is None, "holdout already used")
        _require(
            math.isfinite(max_peak_deg) and 0 < max_net_deg <= max_peak_deg,
            "invalid drift limits",
        )
        rows = list(rows)
        report = self.validate(
            device_id, trace, rows, confirmed_stationary=confirmed_stationary
        )
        period = (trace.accel_div + 1) / 1125
        _require(
            report["duration_s"] <= 30 + 1.5 * period, "expected a 30 second holdout"
        )
        _require(
            abs(report["vertical_net_rad"]) <= math.radians(max_net_deg)
            and report["vertical_peak_rad"] <= math.radians(max_peak_deg),
            "stationary holdout exceeds drift limits",
        )
        end = rows[-1]
        checked = replace(self, holdout_end=(end.mcu_timestamp_us, end.seq))
        object.__setattr__(checked, "_accepted", checked._snapshot())
        return checked, report

    def validate(self, device_id, trace, rows, *, confirmed_stationary):
        """Measure a disjoint holdout. Return SI diagnostics without changing the fit."""
        _require(
            confirmed_stationary is True, "external stillness confirmation required"
        )
        self._bind(binding(device_id, trace), trace)
        rows = list(rows)
        start, end, temperature, _ = _window(rows, trace, session_fit=True)
        _require(end - start >= 30_000_000, "need 30 seconds of validation")
        gap = _interval((self.last_us, self.last_seq), rows[0])
        _require(
            _grid_period_ok(gap, trace.accel_div + 1)
            and all(abs(_temp(s) - self.temperature_c) <= 1 for s in rows),
            "validation outside fitted interval or temperature",
        )
        axis = np.mean([s.accel_mps2 for s in rows], axis=0)
        axis /= np.linalg.norm(axis)
        rates = np.asarray([s.gyro_radps for s in rows], dtype=float)
        dt = np.diff([s.mcu_timestamp_us for s in rows]) * 1e-6
        mid = (rates[1:] + rates[:-1]) * 0.5
        rotation = np.cumsum((mid - self.bias_radps) * dt[:, None], axis=0)
        projected = rotation @ axis
        duration = (end - start) * 1e-6
        return dict(
            duration_s=duration,
            temperature_c=temperature,
            residual_radps=tuple(map(float, rotation[-1] / duration)),
            vertical_raw_rad=float(dt @ (mid @ axis)),
            vertical_net_rad=float(projected[-1]),
            vertical_peak_rad=float(np.abs(projected).max()),
        )


@dataclass(frozen=True)
class GyroModel:
    """Residual dps after hardware trims. Never apply to hardware counts twice."""

    identity: str
    low_c: float
    high_c: float
    bias_dps: tuple
    slope_dps_c: tuple

    def __post_init__(self):
        _require(
            -40 <= self.low_c < self.high_c <= 85
            and self.high_c - self.low_c >= 8
            and np.linalg.norm(_vec(self.bias_dps)) <= 3
            and max(abs(_vec(self.slope_dps_c))) <= 0.1,
            "unsafe thermal model",
        )
        self.bias(self.low_c)
        self.bias(self.high_c)

    def bias(self, temperature):
        _require(self.low_c <= temperature <= self.high_c, "temperature outside fit")
        x = temperature - (self.low_c + self.high_c) / 2
        value = _vec(self.bias_dps) + x * _vec(self.slope_dps_c)
        _require(np.linalg.norm(value) <= 3, "unsafe bias")
        return np.deg2rad(value)

    @classmethod
    def fit(cls, device_id, trace, training, validation, *, confirmed_stationary):
        """Fit only independently stationary segments from one stream."""
        _require(
            confirmed_stationary is True, "external stillness confirmation required"
        )
        key = binding(device_id, trace)
        train = [_window(rows, trace) for rows in training]
        test = [_window(rows, trace) for rows in validation]
        _require(len(train) >= 3 and len(test) >= 2, "missing training or validation")
        spans = sorted((lo, hi) for lo, hi, _, _ in train + test)
        _require(
            all(a[1] < b[0] for a, b in zip(spans, spans[1:])), "overlapping windows"
        )
        t = np.array([x[2] for x in train])
        low, high = float(t.min()), float(t.max())
        _require(
            high - low >= 8
            and any(low + 2 <= v <= high - 2 for v in t)
            and np.ptp([x[2] for x in test]) >= (high - low) * 0.5,
            "temperature coverage",
        )
        z = np.column_stack([np.ones(len(t)), t - (high + low) / 2])
        b, k = np.linalg.lstsq(z, [x[3] for x in train], rcond=None)[0]
        model = cls(key, low, high, tuple(map(float, b)), tuple(map(float, k)))
        for _, _, temp, measured in train + test:
            _require(
                max(abs(measured - np.rad2deg(model.bias(temp)))) <= 0.03,
                "thermal residual exceeds 0.03 dps",
            )
        return model

    def save(self, path):
        path = Path(path)
        payload = json.dumps(asdict(self), sort_keys=True, allow_nan=False)
        doc = dict(
            version=1, data=payload, sha256=hashlib.sha256(payload.encode()).hexdigest()
        )
        tmp = tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False)
        try:
            with tmp:
                json.dump(doc, tmp)
                tmp.flush()
                os.fsync(tmp.fileno())
            os.replace(tmp.name, path)
            fd = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        finally:
            Path(tmp.name).unlink(missing_ok=True)

    @classmethod
    def load(cls, path, device_id, trace):
        d = json.loads(Path(path).read_text())
        _require(
            d["version"] == 1
            and hashlib.sha256(d["data"].encode()).hexdigest() == d["sha256"],
            "thermal model checksum",
        )
        model = cls(**json.loads(d["data"]))
        _require(
            model.identity == binding(device_id, trace), "thermal identity mismatch"
        )
        return model


def _step(v):
    """SO(3) exponential map for a rotation vector in radians."""
    x, y, z = v
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    theta = np.linalg.norm(v)
    if theta < 1e-7:
        return np.eye(3) + k + 0.5 * k @ k
    return (
        np.eye(3)
        + math.sin(theta) / theta * k
        + (1 - math.cos(theta)) / theta**2 * (k @ k)
    )


def _check_calibration(trace, residual):
    residual.encode()
    _require(
        residual.flags & 6
        and residual.divisor == trace.accel_div + 1 == trace.gyro_div + 1,
        "incompatible or duplicate compensation",
    )
    for cfg, fs, f in (
        (trace.accel_cfg, residual.accel_fs, residual.accel_filter),
        (trace.gyro_cfg, residual.gyro_fs, residual.gyro_filter),
    ):
        d = residual.divisor
        auto = 0 if d == 1 else 2 if d <= 3 else 3 if d <= 8 else 4
        _require(
            cfg == ((auto if f == 255 else f) << 3 | fs << 1 | 1),
            "residual profile mismatch",
        )


@dataclass(frozen=True)
class GravityPolicy:
    """Opt-in proportional tilt correction, in inverse seconds, degrees and seconds.

    A direction inconsistent with gyro propagation may be translation. The
    thresholds are engineering defaults, not a calibrated probability.
    """

    gain: float = 2.0
    full_deg: float = 1.0
    reject_deg: float = 2.5
    recovery_s: float = 0.25

    def __post_init__(self):
        _require(
            all(
                type(v) in (int, float) and math.isfinite(v)
                for v in (self.gain, self.full_deg, self.reject_deg, self.recovery_s)
            )
            and 0 < self.gain <= 30
            and 0 <= self.full_deg < self.reject_deg <= 90
            and self.recovery_s > 0,
            "invalid gravity policy",
        )


class Attitude:
    """Body to Z-up world. Feed each V3 once with an optional calibrated ImuReadback.

    Supply a validated local field magnitude in uT only after independently
    checking magnetometer calibration and axis alignment. Otherwise six-axis.
    """

    def __init__(
        self,
        device_id,
        trace,
        *,
        model=None,
        field_ut=None,
        residual=None,
        stationary_bias=None,
        dynamic_bias=None,
        magnetic_calibration=None,
        magnetic_survey=None,
        reject_degraded_bias=False,
        gravity_policy=None,
    ):
        _require(
            gravity_policy is None or type(gravity_policy) is GravityPolicy,
            "invalid gravity policy",
        )
        self.gravity_policy = gravity_policy
        _require(type(reject_degraded_bias) is bool, "invalid degraded bias policy")
        self.reject_degraded_bias = reject_degraded_bias
        key = binding(device_id, trace)
        _require(model is None or model.identity == key, "thermal identity mismatch")
        if magnetic_survey is not None:
            from .imu_magnetic import MagneticSurvey

            _require(
                type(magnetic_survey) is MagneticSurvey
                and magnetic_calibration is None
                and field_ut is None,
                "duplicate or invalid magnetic survey",
            )
            magnetic_calibration = magnetic_survey.validated(key)
        self._magnetic_calibration = magnetic_calibration
        if magnetic_calibration is not None:
            _require(
                magnetic_calibration.identity == key and field_ut is None,
                "magnetic identity or duplicate field reference",
            )
            from .imu_magnetic import MagneticCalibration

            _require(
                type(magnetic_calibration) is MagneticCalibration,
                "expected a validated magnetic sweep",
            )
            magnetic_calibration.check_quality(key)
            field_ut = magnetic_calibration.field_ut
        _require(field_ut is None or 20 <= field_ut <= 75, "invalid reference field")
        self.dynamic_bias = dynamic_bias
        if dynamic_bias is not None:
            from .imu_bias import DynamicGyroBias

            _require(
                isinstance(dynamic_bias, DynamicGyroBias)
                and model is None
                and residual is None
                and stationary_bias is None,
                "duplicate or invalid gyro compensation",
            )
            _require(
                field_ut is None or not dynamic_bias.forecast_enabled,
                "diagnostic gyro forecast not qualified for magnetic fusion",
            )
            dynamic_bias.seed._bind(key, trace)
        seed = stationary_bias if dynamic_bias is None else dynamic_bias.seed
        _require(
            field_ut is None
            or seed is None
            or (type(seed) is SessionGyroBias and seed.qualified),
            "unqualified session bias for magnetic fusion",
        )
        self.stationary_bias = stationary_bias
        if stationary_bias is not None:
            _require(model is None and residual is None, "duplicate gyro compensation")
            stationary_bias._bind(key, trace)
        self.residual = residual
        if residual is not None:
            _require(model is None, "duplicate compensation")
            _check_calibration(trace, residual)
        self.trace, self.model, self.field = trace, model, field_ut
        self.reset()

    @property
    def magnetic_calibration(self):
        return self._magnetic_calibration

    def reset(self):
        self.last = self.rotation = self.heading = self.dip = None
        self.history = deque(maxlen=64)
        self.mag_us = self.streak = 0
        self.trusted_field = None
        self._field_history = deque(maxlen=32)
        self._yaw_applied = 0.0
        self._independent = deque(maxlen=512)
        self.mode = "initializing"
        self.thermal = False
        self.reason = "no observation"
        self.gravity_weight = 0.0
        self.gravity_residual_deg = None
        self.gravity_reason = "initializing"

    def _rotation(self):
        _require(self.rotation is not None, "attitude unavailable")
        return self.rotation

    @property
    def quaternion_wxyz(self):
        """Unit body-to-world quaternion with nonnegative scalar component."""
        r = self._rotation()
        # Select the largest component before dividing, including near pi.
        skew = [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]
        diag = r.trace()
        m = np.empty((4, 4))
        m[0, 0] = 1 + diag
        m[1:, 0] = m[0, 1:] = skew
        m[1:, 1:] = r + r.T + (1 - diag) * np.eye(3)
        q = m[m.diagonal().argmax()]
        return q / math.copysign(np.linalg.norm(q), q[0])

    @property
    def rpy_deg(self):
        """ZYX Euler angles as roll, pitch, yaw in degrees. At the poles roll is zero."""
        r = self._rotation()
        c = math.hypot(r[0, 0], r[1, 0])
        if c < 1e-9:
            roll, yaw = 0.0, math.atan2(-r[0, 1], r[1, 1])
        else:
            roll = math.atan2(r[2, 1], r[2, 2])
            yaw = math.atan2(r[1, 0], r[0, 0])
        return np.rad2deg([roll, math.atan2(-r[2, 0], c), yaw])

    @property
    def linear_accel_world_mps2(self):
        """Relative world acceleration using standard gravity, for derived output only."""
        return self._rotation() @ self.corrected_accel - [0, 0, 9.80665]

    def _gravity_feedback(self, a, norm, w, dt):
        policy = self.gravity_policy
        self.gravity_residual_deg = None
        deviation = abs(norm / 9.80665 - 1)
        if deviation > 0.05:
            self.gravity_weight = 0.0
            self.gravity_reason = "magnitude"
            return w

        unit = a / norm
        if policy is None:
            self.gravity_weight = 1.0
            self.gravity_reason = "fixed"
            return w + 2 * np.cross(unit, self.rotation[2])

        # Compare at the current sample time. Using the previous orientation
        # would penalize rapid, genuine tilts that the gyro already measured.
        predicted = self.rotation[2] @ _step(w * dt)
        cross = np.cross(unit, predicted)
        angle = math.degrees(math.atan2(np.linalg.norm(cross), unit @ predicted))
        self.gravity_residual_deg = angle
        direction = (policy.reject_deg - angle) / (policy.reject_deg - policy.full_deg)
        magnitude = (0.05 - deviation) / 0.02
        target = max(0.0, min(1.0, direction, magnitude))
        # Veto immediately. Restore trust slowly, independent of sample rate.
        self.gravity_weight = min(target, self.gravity_weight + dt / policy.recovery_s)
        if self.gravity_weight < target:
            self.gravity_reason = "recovering"
        elif target < 1:
            self.gravity_reason = "direction" if direction <= magnitude else "magnitude"
        else:
            self.gravity_reason = "trusted"
        return w + policy.gain * self.gravity_weight * cross

    def feed(self, sample, snapshot=None, *, confirmed_stationary=None):
        try:
            a, w = _sample(sample, self.trace)
            dt = _interval(self.last, sample) if self.last else 0.0
            now = sample.mcu_timestamp_us
            if self.dynamic_bias is not None:
                _require(
                    self.trace.generation == self.dynamic_bias.seed.generation,
                    "stream changed",
                )
                w = self.dynamic_bias.feed(
                    sample, confirmed_stationary=confirmed_stationary
                )
                # Check the quality applied to this row before updating any
                # attitude state. A thermal refit may only help the next row.
                if self.reject_degraded_bias:
                    _require(
                        self.dynamic_bias.applied_quality != "degraded",
                        "degraded gyro bias: restart after confirmed rest",
                    )
                a = self.dynamic_bias.corrected_accel
            if self.stationary_bias is not None:
                b = self.stationary_bias
                elapsed = (
                    dt
                    if self.last
                    else _interval(b.holdout_end or (b.last_us, b.last_seq), sample)
                )
                _require(
                    _grid_period_ok(elapsed, self.trace.accel_div + 1),
                    "V3 period mismatch",
                )
                _require(
                    now > b.last_us
                    and self.trace.generation == b.generation
                    and self.trace.session == b.session
                    and abs(_temp(sample) - b.temperature_c) <= 1,
                    "stale stationary estimate",
                )
                w = w - b.bias_radps
            if self.model:
                w = w - self.model.bias(_temp(sample))
            self.thermal = self.model is not None or (
                self.dynamic_bias is not None and self.dynamic_bias.thermal
            )
            if self.residual is not None:
                from .imu_precision import correct

                self.thermal = bool(self.residual.flags & 8)
                a, w = correct(
                    self.residual, a, w, _temp(sample) if self.thermal else None
                )
            self.corrected_accel, self.corrected_gyro = a.copy(), w.copy()
            norm = np.linalg.norm(a)
            use_accel = abs(norm / 9.80665 - 1) <= 0.05
            if self.rotation is None:
                _require(use_accel, "gravity unavailable")
                self.gravity_weight = 1.0
                self.gravity_reason = "initial"
                g = a / norm
                axis = np.array([g[1], -g[0], 0.0])
                length = np.linalg.norm(axis)
                self.rotation = (
                    _step(axis / length * math.atan2(length, g[2]))
                    if length > 1e-9
                    else np.diag([1.0, np.sign(g[2]), np.sign(g[2])])
                )
            else:
                w = self._gravity_feedback(a, norm, w, dt)
                use_accel = self.gravity_weight > 0
                self.history.append(
                    (self.last[0], now, self.rotation, w, self._yaw_applied)
                )
                self.rotation = self.rotation @ _step(w * dt)
            self.last = now, sample.seq
            self.mode = "6axis" if use_accel else "gyro"
            if (
                self.dynamic_bias is not None
                and self.dynamic_bias.applied_quality == "degraded"
            ):
                self.streak = 0
                self.reason = "degraded gyro bias"
            else:
                self.reason = self._field(snapshot, now, self.gravity_weight == 1.0)
            return self.rotation.copy()
        except (ValueError, TypeError, AttributeError, OverflowError):
            if self.dynamic_bias is not None:
                self.dynamic_bias._invalidate()
            self.reset()
            raise

    def _field(self, mag, now, gravity_ok):
        if self.field is None:
            return "mag disabled"
        if mag is None:
            if not gravity_ok:
                self.streak = 0
                return "mag status or dynamics"
            if self.mag_us and now - self.mag_us > 30000:
                self.streak = 0
                return "mag stale"
            return "no new field"
        if (
            mag.session != self.trace.session
            or mag.generation != self.trace.generation
            or not 0 < mag.mag_us <= mag.sample_us <= now
            or now - mag.mag_us > 30000
            or mag.mag_us < self.mag_us
        ):
            self.streak = 0
            return "mag time or session"
        if not gravity_ok or mag.mag_status not in (0, 1):
            self.mag_us = mag.mag_us
            self.streak = 0
            return "mag status or dynamics"
        if mag.mag_us == self.mag_us:
            return "no new field"
        elapsed = mag.mag_us - self.mag_us
        self.mag_us = mag.mag_us
        if elapsed > 30000:
            self.streak = 0
        # Compare at the observation instant. Using the current rotation
        # would create a spurious heading error proportional to angular speed.
        applied = self._yaw_applied
        aligned = self.rotation if mag.mag_us == now else None
        if aligned is None:
            for start, end, before, rate, applied in reversed(self.history):
                if start <= mag.mag_us <= end:
                    aligned = before @ _step(rate * ((mag.mag_us - start) * 1e-6))
                    break
        if aligned is None:
            self.streak = 0
            return "mag outside pose history"
        try:
            value = (
                mag.mag_uT
                if self.magnetic_calibration is None
                else self.magnetic_calibration.correct_counts(mag.mag_raw)
            )
            world = aligned @ _vec(value)
        except (ValueError, AttributeError, TypeError, OverflowError):
            self.streak = 0
            return "invalid field"
        strength = np.linalg.norm(world)
        if (
            abs(strength - self.field) > 0.15 * self.field
            or np.linalg.norm(world[:2]) < 0.2 * strength
        ):
            self.streak = 0
            return "field strength"
        heading = math.atan2(world[1], world[0])
        dip = world[2] / strength
        if self.heading is None or (self.streak == 0 and self.dip is None):
            self.heading = heading
            self.candidate_dip = dip
            self.candidate_strength = strength
        err = math.remainder(self.heading - heading, 2 * math.pi)
        if (
            abs(err) > math.radians(20 if self.dip is not None else 3)
            or abs(dip - (self.dip if self.dip is not None else self.candidate_dip))
            > 0.1
        ):
            self.streak = 0
            return "field direction"
        # Compare with the last 100 ms of accepted observations. Only advance
        # the window on acceptance, so a sustained ramp cannot age out the
        # pre-disturbance reference while the filter is requalifying.
        if (
            abs(dip - self.candidate_dip) > 0.06
            or abs(strength - self.candidate_strength) > 0.08 * self.field
        ):
            self.streak = 0
            return (
                "unstable initial field" if self.dip is None else "magnetic disturbance"
            )
        # Subtract yaw feedback at the observation instant. Otherwise a slow
        # field rotation can look stationary after it has steered the pose.
        independent = heading - applied
        if self._independent and abs(
            math.remainder(independent - self._independent[0][1], 2 * math.pi)
        ) > math.radians(3):
            self.streak = 0
            return "magnetic disturbance"
        for stamp, (h, d, n) in self._field_history:
            if (
                abs(math.remainder(heading - h, 2 * math.pi)) > math.radians(5)
                or abs(dip - d) > 0.06
                or abs(strength - n) > 0.08 * self.field
            ):
                # Later accepted points can be the leading edge of this ramp.
                self.trusted_field = (h, d, n)
                self._field_history.clear()
                self._field_history.append((stamp, self.trusted_field))
                self.streak = 0
                return "magnetic disturbance"
        self.streak += 1
        if self.streak < 5:
            return "qualifying field"
        if self.dip is None:
            self.dip = self.candidate_dip
        self.trusted_field = (heading, dip, strength)
        self._field_history.append((self.mag_us, self.trusted_field))
        while self.mag_us - self._field_history[0][0] > 100_000:
            self._field_history.popleft()
        self._independent.append((self.mag_us, independent))
        while self.mag_us - self._independent[0][0] > 2_000_000:
            self._independent.popleft()
        # Apply yaw only. Rate limit after disturbance, never replay stale values.
        correction = (
            np.clip(err * 0.8, -math.radians(2), math.radians(2)) * elapsed * 1e-6
        )
        self._yaw_applied += correction
        self.rotation = _step([0.0, 0.0, correction]) @ self.rotation
        self.mode = "9axis"
        return "accepted"
