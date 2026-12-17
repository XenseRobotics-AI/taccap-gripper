"""Offline, opt-in gravity-axis integration of a continuous V3 motion interval."""

import math
from typing import NamedTuple

import numpy as np

from .imu_compensation import GyroOutputs
from .imu_fusion import _interval, _require, _sample, _temp, _vec


class MotionIntegral(NamedTuple):
    """Relative radians, indexed by input row. No reset or absolute heading."""

    motion_rad: np.ndarray
    reviewed_rad: np.ndarray
    reason: str
    sustained_radps: float
    step_radps: float
    pulse_radps: float


def _averages(values, width):
    sums = np.cumsum(np.r_[0.0, values])
    return (sums[width:] - sums[:-width]) / width


def _review(time, accel, gyro, motion, temperature, veto, guard):
    # A fixed reference is meaningful for this diagnostic only. In motion
    # it is still a projection, NOT an orientation estimator.
    gravity = accel.mean(0)
    length = np.linalg.norm(gravity)
    _require(length > 0, "undefined gravity axis")
    axis = gravity / length
    rate = motion @ axis
    seconds = (time - time[0]) * 1e-6

    def integral(values):
        return np.r_[
            0.0, np.cumsum((values[1:] + values[:-1]) * 0.5 * np.diff(seconds))
        ]

    original = integral(rate)
    # Near half-second blocks. Unequal sample counts are allowed; all native
    # timestamps are retained in the integral.
    _require(seconds[-1] >= 29.97, "need a full 30-second motion interval")
    count = round(seconds[-1] * 2)
    edges = np.searchsorted(seconds, np.linspace(0, seconds[-1], count + 1))
    edges[-1] = len(time)
    sizes = np.diff(edges)
    _require(sizes.min() > 0, "empty motion block")

    def blocks(values):
        return np.add.reduceat(values, edges[:-1], axis=0) / sizes

    means = blocks(rate)
    # A change in the underlying measurement must not disappear because the
    # live bias changed. Test both an edge and a return to the original rate.
    raw = _averages(blocks(gyro @ axis), 20)
    edges10 = raw[20:] - raw[:-20]
    step = float(np.max(np.abs(edges10)))
    pulse = float(np.max(np.abs(edges10[20:] - edges10[:-20])) / 2)
    sustained = float(np.max(np.abs(_averages(means, 40))))
    if veto:
        reason = "veto"
    elif guard is not None:
        reason = guard
    elif (
        abs(length / 9.80665 - 1) > 0.03
        or accel.std(0).max() > 0.008 * 9.80665
        or np.linalg.norm(accel - gravity, axis=1).max() >= 0.05 * 9.80665
        or gyro.std(0).max() > math.radians(0.22)
        or np.linalg.norm(gyro - gyro.mean(0), axis=1).max() >= math.radians(1.5)
        or np.linalg.norm(gyro, axis=1).max() > math.radians(3)
        or np.max(np.abs(temperature - temperature.mean())) > 1
        or np.ptp(blocks(temperature)) > 0.5
    ):
        reason = "disturbance"
    elif (
        sustained >= math.radians(0.020)
        or step >= math.radians(0.025)
        or pulse >= math.radians(0.015)
        or np.max(np.abs(_averages(means, 6))) >= math.radians(0.040)
    ):
        reason = "possible rotation"
    else:
        reason = "rest hypothesis"
    if reason != "rest hypothesis":
        return MotionIntegral(original, original.copy(), reason, sustained, step, pulse)
    # Leave out the entire block being integrated. Only adjacent observations
    # estimate its residual. No endpoint constraint, no feedback to the tracker.
    neighbors = np.empty_like(means)
    neighbors[0], neighbors[-1] = means[1], means[-2]
    neighbors[1:-1] = (means[:-2] + means[2:]) / 2
    reviewed = integral(rate - np.repeat(neighbors, sizes))
    return MotionIntegral(original, reviewed, reason, sustained, step, pulse)


def _boundary_guard(time, accel, gyro, start, end):
    # Scan *across* both ends. A sustained turn filling the whole interval can
    # have zero within-window contrast. Context is for vetoes only.
    if time[0] > start - 10_000_000 or time[-1] < end + 10_000_000:
        return "insufficient context"
    middle = (time >= start) & (time <= end)
    gravity = accel[middle].mean(0)
    if abs(np.linalg.norm(gravity) / 9.80665 - 1) > 0.03:
        return "disturbance"
    axis = gravity / np.linalg.norm(gravity)
    if np.linalg.norm(
        accel - gravity, axis=1
    ).max() >= 0.05 * 9.80665 or np.linalg.norm(
        gyro - gyro[middle].mean(0), axis=1
    ).max() >= math.radians(1.5):
        return "disturbance"
    # Stagger disjoint ten-second comparisons every half second. Also
    # check the actual endpoint when sample periods do not divide 500 ms.
    centers = np.r_[np.arange(start, end, 500_000), end]
    left, mid, right = np.searchsorted(
        time, [centers - 10_000_000, centers, centers + 10_000_000]
    )
    sums = np.cumsum(np.r_[0.0, gyro @ axis])
    change = (sums[right] - sums[mid]) / (right - mid) - (sums[mid] - sums[left]) / (
        mid - left
    )
    # Use the same 0.020 dps change limit as the live directional guard.
    # Opposite edges of a short turn can each be weaker than that; test
    # their combined excursion against twice the signed 0.015 dps limit.
    if np.max(abs(change)) >= math.radians(0.020) or np.ptp(change) >= math.radians(
        0.030
    ):
        return "directional change"
    return None


def motion_veto(samples, trace, *, before, after):
    """Check a recording BEFORE feeding the interval to an automatic tracker.

    Return a reason for confirmed_stationary=False, or None to permit ordinary
    autonomous detection. Never assert True based on this check. Supply at
    least ten seconds of continuous raw V3 either side, from the same stream.
    """
    samples = list(samples)
    _require(len(samples) > 1, "missing motion interval")
    _require(
        trace.accel_div == trace.gyro_div and 0 <= trace.accel_div <= 10, "invalid ODR"
    )
    period = (trace.accel_div + 1) / 1125
    previous = None
    values = []
    times = []
    for group in (before, samples, after):
        for row in group:
            a, w = _sample(row, trace)
            _temp(row)
            if previous is not None:
                _require(
                    abs(_interval(previous, row) - period) < period / 2,
                    "invalid period",
                )
            previous = row.mcu_timestamp_us, row.seq
            times.append(row.mcu_timestamp_us)
            values.append((*a, *w))
    data = np.asarray(values)
    return _boundary_guard(
        np.asarray(times),
        data[:, :3],
        data[:, 3:],
        samples[0].mcu_timestamp_us,
        samples[-1].mcu_timestamp_us,
    )


def review_motion(outputs, trace, *, before=(), after=(), allow_rest_correction=False):
    """Review a completed interval of feed_dual outputs, without advancing it.

    Call only after startup. Pass True only for an interval where autonomous
    rest detection is permitted on EVERY row. If motion is known or possible
    use the unmodified motion_rad. This noncausal diagnostic cannot distinguish
    all constant sub-threshold rotations from bias and must not drive control.
    """
    _require(type(allow_rest_correction) is bool, "invalid motion review option")
    _require(
        trace.accel_div == trace.gyro_div and 0 <= trace.accel_div <= 10, "invalid ODR"
    )
    raw_rows = []
    records = []
    times = []
    veto = not allow_rest_correction
    for pair in outputs:
        _require(isinstance(pair, GyroOutputs), "expected feed_dual outputs")
        row = pair.motion
        raw = row.raw
        _require(raw is pair.preview.raw, "mixed outputs")
        raw_rows.append(raw)
        _require(
            row.quality in ("coasting", "tracking", "warning", "degraded"),
            "uninitialized motion",
        )
        veto |= row.quality in ("warning", "degraded")
        rate = _vec(row.gyro_radps)
        untrimmed = rate + _vec(row.applied_radps)
        records.append((*_vec(row.accel_mps2), *untrimmed, *rate, _temp(raw)))
        times.append(raw.mcu_timestamp_us)
    _require(len(times) > 1, "missing motion interval")
    guard = motion_veto(raw_rows, trace, before=before, after=after)
    values = np.asarray(records)
    return _review(
        np.asarray(times),
        values[:, :3],
        values[:, 3:6],
        values[:, 6:9],
        values[:, 9],
        veto,
        guard,
    )
