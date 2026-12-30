"""Device-frame IMU calibration from independent static windows and indexed turns.

All vectors are SI. Measurements must be V3 data *after* chip trim, before
any residual correction. Fit once for the current UID, trim and profile.
"""

from dataclasses import replace

import numpy as np

from .imu_calibration import IDENTITY, Model
from .imu_fusion import _grid_diff_ok, _interval, _require, _sample, _temp

G = 9.80665


def observation(samples, trace, kind):
    """Produce an averaged static observation or bias-corrected turn integral."""
    rows = list(samples)
    _require(
        kind in ("face", "turn", "thermal") and len(rows) >= 50,
        "insufficient samples or unknown operation",
    )
    readings = np.array(
        [np.concatenate((*_sample(r, trace), [_temp(r)])) for r in rows]
    )
    dt = np.array(
        [_interval((p.mcu_timestamp_us, p.seq), r) for p, r in zip(rows, rows[1:])]
    )
    _require(
        dt.sum() >= 1 and np.ptp(readings[:, 6]) <= 1,
        "short interval or changing temperature",
    )

    _require(
        trace.accel_div == trace.gyro_div and 0 <= trace.accel_div <= 10,
        "inconsistent calibration ODR",
    )
    _require(
        _grid_diff_ok(np.rint(dt * 1e6).astype(np.int64), trace.accel_div + 1),
        "calibration sample period",
    )

    def stable(x):
        _require(
            np.max(np.std(x[:, :3], axis=0)) < 0.08
            and np.max(np.std(x[:, 3:6], axis=0)) < np.deg2rad(0.25)
            and np.linalg.norm(x[:, :3] - x[:, :3].mean(0), axis=1).max() < 0.07 * G
            and np.linalg.norm(x[:, 3:6] - x[:, 3:6].mean(0), axis=1).max()
            < np.deg2rad(1.5)
            and np.max(np.abs(np.mean(x[:, 3:6], axis=0))) < np.deg2rad(0.3)
            and abs(np.linalg.norm(x[:, :3].mean(0)) - G) < 0.15 * G,
            "unstable sample or missing hardware trim",
        )

    if kind != "turn":
        stable(readings)
        return tuple(readings.mean(0))
    times = np.r_[0, dt.cumsum()]
    start = readings[times < 0.4]
    end = readings[times > times[-1] - 0.4]
    stable(start)
    stable(end)
    bias = np.vstack([start, end])[:, 3:6].mean(0)
    rates = readings[:, 3:6] - bias
    _require(np.max(np.abs(rates)) > np.deg2rad(5), "no turn")
    return tuple((((rates[1:] + rates[:-1]) * 0.5) * dt[:, None]).sum(0))


def _array(rows, cols, minimum):
    a = np.asarray(rows, dtype=float)
    _require(
        a.ndim == 2
        and a.shape[1] == cols
        and len(a) >= minimum
        and np.isfinite(a).all(),
        "invalid observation set",
    )
    return a


def _axis_fit(training, validation, face):
    """Rows [signed axis 1..3, positive magnitude in SI, measured x,y,z]."""

    def unpack(rows):
        t = _array(rows, 5, 6)
        _require(set(t[:, 0]) == {-3, -2, -1, 1, 2, 3}, "need both signs of every axis")
        axis = t[:, 0].astype(int)
        mag = t[:, 1]
        _require(
            np.allclose(mag, G)
            if face
            else np.all((mag >= np.pi / 6) & (mag <= 4 * np.pi)),
            "invalid reference",
        )
        target = np.eye(3)[abs(axis) - 1] * (np.sign(axis) * mag)[:, None]
        return t[:, 2:], target

    values, truth = unpack(training)
    design = np.column_stack((values, np.ones(len(values)))) if face else values
    _require(np.linalg.cond(design) < 25, "ill-conditioned fixture")
    coef = np.linalg.lstsq(design, truth, rcond=None)[0]
    matrix = coef[:3].T
    _require(np.linalg.cond(matrix) < 2 and np.linalg.det(matrix) > 0, "wrong axes")
    bias = np.linalg.solve(matrix, -coef[3]) if face else np.zeros(3)

    def peak(x, y):
        errors = np.linalg.norm((x - bias) @ matrix.T - y, axis=1)
        _require(
            np.all(
                errors
                <= (
                    0.03 * G
                    if face
                    else np.deg2rad(0.5) + 0.01 * np.linalg.norm(y, axis=1)
                )
            ),
            "reference residual exceeds limit",
        )
        return float(np.max(errors))

    peak(values, truth)
    return matrix, bias, peak(*unpack(validation))


def fit_precision(
    profile,
    divisor,
    *,
    faces=None,
    turns=None,
    thermal=None,
    boot=True,
    strict_holdout=False,
):
    """Each nonempty argument is (training, holdout). Returns Model and peak validation errors."""
    if strict_holdout:
        for pair, width in ((faces, 5), (turns, 5), (thermal, 7)):
            if pair is not None:
                training, validation = pair
                known = {tuple(x) for x in _array(training, width, 1)}
                _require(
                    not any(tuple(x) in known for x in _array(validation, width, 1)),
                    "reused training observation in holdout",
                )
    m = Model.profile(profile, divisor, boot)
    flags = m.flags
    matrices = np.array(IDENTITY * 2).reshape(2, 3, 3)
    bias = np.zeros(6)
    slope = np.zeros(6)
    low = high = 0.0
    report = {}
    if faces is not None:
        matrices[0], bias[:3], report["accel_mps2"] = _axis_fit(*faces, True)
        flags |= 2
    if turns is not None:
        matrices[1], _, report["gyro_rad"] = _axis_fit(*turns, False)
        flags |= 4
    if thermal is not None:
        _require(
            faces is not None and turns is not None,
            "temperature requires both matrices",
        )

        def residual(rows, n):
            x = _array(rows, 7, n)
            expected = np.linalg.solve(matrices[0], [0, 0, G])
            return x[:, 6], x[:, :6] - np.r_[expected, 0.0, 0.0, 0.0]

        t, y = residual(thermal[0], 3)
        tv, yv = residual(thermal[1], 2)
        low, high = float(t.min()), float(t.max())
        mid = (low + high) / 2
        _require(
            high - low >= 8
            and np.min(np.diff(np.sort(t))) >= 1
            and np.ptp(tv) >= (high - low) * 0.5
            and tv.min() >= low
            and tv.max() <= high,
            "temperature coverage",
        )
        slope, bias = np.polyfit(t - mid, y, 1)
        for temp, obs in ((t, y), (tv, yv)):
            diff = obs - (temp[:, None] - mid) * slope - bias
            ae = np.linalg.norm(diff[:, :3] @ matrices[0].T, axis=1).max()
            ge = np.linalg.norm(diff[:, 3:] @ matrices[1].T, axis=1).max()
            _require(ae <= 0.03 * G and ge <= np.deg2rad(0.03), "temperature residual")
        report.update(thermal_mps2=float(ae), thermal_radps=float(ge))
        flags |= 8
    _require(flags & 6, "no observations")
    model = replace(
        m,
        flags=flags,
        low=low,
        high=high,
        bias=tuple(bias),
        slope=tuple(slope),
        matrix=tuple(matrices.flat),
    )
    model = Model.decode(model.encode())
    if strict_holdout and thermal is not None:
        # Thermal fitting replaces the face fit's bias. Recheck the final wire
        # coefficients at the midpoint temperature used for the indexed faces.
        for observations in faces:
            x = _array(observations, 5, 6)
            axes = x[:, 0].astype(int)
            expected = np.eye(3)[abs(axes) - 1] * (np.sign(axes) * x[:, 1])[:, None]
            corrected = (x[:, 2:] - model.bias[:3]) @ np.reshape(
                model.matrix[:9], (3, 3)
            ).T
            peak = float(np.linalg.norm(corrected - expected, axis=1).max())
            _require(peak <= 0.03 * G, "final thermal model inconsistent with faces")
        report["accel_mps2"] = peak
    return model, report


def correct(model, a, w, temperature):
    """Equivalent to MCU imu_compensate. Never extrapolate or alter the raw sample."""
    delta = 0
    if model.flags & 8:
        _require(
            temperature is not None and model.low <= temperature <= model.high,
            "temperature outside calibrated range",
        )
        delta = temperature - (model.low + model.high) / 2
    raw = np.array([a, w], dtype=float)
    residual = raw - (np.array(model.bias) + np.array(model.slope) * delta).reshape(
        2, 3
    )
    for i, mat in enumerate(np.reshape(model.matrix, (2, 3, 3))):
        if model.flags & (2 << i):
            raw[i] = mat @ residual[i]
    return tuple(raw)
