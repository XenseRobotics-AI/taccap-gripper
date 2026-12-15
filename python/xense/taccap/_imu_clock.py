"""Piecewise mapping of unwrapped MCU microseconds to host monotonic ns."""

import csv
import math
import statistics
from bisect import bisect_right
from typing import NamedTuple


class _Point(NamedTuple):
    us: int
    ns: int
    rtt: int
    group: int


def _select(groups, session, max_rtt_ns, max_gap_us):
    if not session or len(groups) < 3:
        raise ValueError("Need start, in-stream and end probes")
    points = []
    for i, group in enumerate(groups):
        if not group:
            raise ValueError(f"Missing clock probes at group {i}")
        for left, right, us, sid in group:
            if (
                any(type(x) is not int for x in (left, right, us, sid))
                or right < left
                or us < 0
            ):
                raise ValueError(f"Invalid clock probe at group {i}")
            if sid != session:
                raise ValueError(f"Clock session changed at group {i}")
        left, right, us, _ = min(group, key=lambda p: p[1] - p[0])
        if right - left > max_rtt_ns:
            if i in (0, len(groups) - 1):
                raise ValueError(f"Missing low-RTT endpoint at group {i}")
            continue
        p = _Point(us, (left + right) // 2, right - left, i)
        if points:
            du = us - points[-1].us
            dn = p.ns - points[-1].ns
            if du <= 0 or dn <= 0:
                raise ValueError(f"MCU or host clock reset at group {i}")
            if du > max_gap_us:
                raise ValueError(f"Clock probe gap of {du} us at group {i}")
            if not 990 * du < dn < 1010 * du:
                raise ValueError(f"Implausible MCU clock scale at group {i}")
        points.append(p)
    if len(points) < 3:
        raise ValueError("Not enough low-RTT probes")
    return points


def _interpolate(a, b, us):
    # Nearest integer ns, including at epochs above float64 integer precision.
    du = b.us - a.us
    return a.ns + ((us - a.us) * (b.ns - a.ns) + du // 2) // du


def _prediction_error(window, target):
    """One-sided least squares on three *other* points."""
    x = [p.us - target.us for p in window]
    y = [p.ns - target.ns for p in window]
    xx = sum(t * t for t in x)
    xy = sum(t * v for t, v in zip(x, y))
    # Intercept at the target in centered coordinates. Never round an epoch.
    return round(abs(xx * sum(y) - sum(x) * xy) / (len(x) * xx - sum(x) ** 2))


def _step(left, right):
    """Compare local phases without estimating the rate across a possible jump."""
    slopes = [
        (b.ns - a.ns) / (b.us - a.us)
        for side in (left, right)
        for a, b in zip(side, side[1:])
    ]
    slope = statistics.median(slopes)
    ref = left[-1]

    def phase(side):
        return statistics.median(p.ns - ref.ns - (p.us - ref.us) * slope for p in side)

    # Allow for uncertainty on BOTH sides. A screening budget, not a bound
    # on physical sync accuracy. Median RTT limits sensitivity to a lone stall.
    margin = sum(statistics.median(p.rtt for p in side) / 2 for side in (left, right))
    return round(phase(right) - phase(left)), math.ceil(margin)


def _measure(points):
    for i, p in enumerate(points):
        # Leave this point out. Only validation may predict an endpoint.
        if i == 0:
            a, b = points[1:3]
        elif i == len(points) - 1:
            a, b = points[-3:-1]
        else:
            a, b = points[i - 1], points[i + 1]
        error = abs(_interpolate(a, b, p.us) - p.ns)
        before = _prediction_error(points[i - 3 : i], p) if i >= 3 else None
        after = (
            _prediction_error(points[i + 1 : i + 4], p) if i + 3 < len(points) else None
        )
        step = margin = None
        if i:
            step, margin = _step(points[max(0, i - 4) : i], points[i : i + 4])
        yield dict(
            group=p.group,
            mcu_us=p.us,
            mono_ns=p.ns,
            rtt_ns=p.rtt,
            residual_ns=error,
            forward_error_ns=before,
            backward_error_ns=after,
            step_ns=step,
            rtt_margin_ns=margin,
            segment_ppm=((p.ns - points[i - 1].ns) / (p.us - points[i - 1].us) - 1000)
            * 1000
            if i
            else None,
        )


def _validate(points, limit, *, directional=True):
    for row in _measure(points):
        error = row["residual_ns"]
        if directional:
            error = max(
                error, row["forward_error_ns"] or 0, row["backward_error_ns"] or 0
            )
        group = row["group"]
        if error > limit:
            raise ValueError(
                f"Clock mapping residual {error} ns exceeds {limit} ns at group {group}"
            )
        step, margin = row["step_ns"], row["rtt_margin_ns"]
        if step is not None and abs(step) + margin > limit:
            raise ValueError(
                f"Clock step {step} ns plus RTT margin {margin} ns exceeds budget {limit} ns at group {group}"
            )
        yield row


def _percentile(values, p):
    return sorted(values)[math.ceil(p * len(values)) - 1]


_RAW_MAX_WIDTH_NS = 100_000
_RAW_ATTEMPTS = 3


def _check_raw_interval(prev, current):
    mono, raw, width = current
    dt, dr = mono - prev[0], raw - prev[1]
    # Two read brackets, 1 us of rounding/jitter and at most 600 ppm slew.
    tolerance = (width + prev[2]) // 2 + 1000 + dt * 600 // 1_000_000
    if not (0 < dt <= 1_500_000_000 and dr > 0 and abs(dt - dr) <= tolerance):
        raise ValueError("Host RAW clock reset, gap or step")


def _verify_raw_retries(readings, retries):
    """Rejected brackets are diagnostics only. Never use one for mapping."""
    if not isinstance(retries, list):
        raise ValueError("Invalid host RAW retry log")
    index, count, previous = -1, 0, None
    for item in retries:
        if not (
            isinstance(item, list)
            and len(item) == 4
            and all(type(x) is int and x >= 0 for x in item)
        ):
            raise ValueError("Invalid host RAW retry")
        i, *probe = item
        if i < index or i >= len(readings) or probe[2] <= _RAW_MAX_WIDTH_NS:
            raise ValueError("Invalid host RAW retry index or width")
        if i != index:
            index, count = i, 0
            previous = readings[i - 1] if i else None
        count += 1
        if count >= _RAW_ATTEMPTS:
            raise ValueError("Host RAW retry budget exhausted")
        if previous is not None:
            _check_raw_interval(previous, probe)
        _check_raw_interval(probe, readings[i])
        previous = probe


class _HostClock:
    """MONOTONIC ↔ MONOTONIC_RAW. Both columns are host nanoseconds."""

    def __init__(self, readings):
        self.mono = []
        self.raw = []
        self.width = []
        previous = None
        for mono, raw, width in readings:
            if (
                any(type(v) is not int for v in (mono, raw, width))
                or min(mono, raw, width) < 0
                or width > _RAW_MAX_WIDTH_NS
            ):
                raise ValueError("Invalid host RAW probe")
            current = mono, raw, width
            if previous is not None:
                _check_raw_interval(previous, current)
            previous = current
            self.mono.append(mono)
            self.raw.append(raw)
            self.width.append(width)
        if len(self.raw) < 2:
            raise ValueError("Insufficient host RAW probes")

    @staticmethod
    def convert(x, y, t):
        if not x[0] <= t <= x[-1]:
            raise ValueError("Time outside host RAW probes")
        j = max(1, bisect_right(x, t, hi=len(x) - 1))
        dx = x[j] - x[j - 1]
        return y[j - 1] + ((y[j] - y[j - 1]) * (t - x[j - 1]) + dx // 2) // dx

    def to_raw(self, t):
        return self.convert(self.mono, self.raw, t)

    def to_mono(self, t):
        return self.convert(self.raw, self.mono, t)


def _rate_change(points, audit, limit):
    """Find a single continuous rate transition in a legacy clock.

    Require independent, well-supported lines on either side of the break.
    Only a transition crossed by every failed prediction can explain it.
    """
    failures = [
        i
        for i, row in enumerate(audit)
        if max(row["forward_error_ns"] or 0, row["backward_error_ns"] or 0) > limit
    ]
    if not failures:
        raise ValueError("No independent directional failure for shared rate check")
    candidates = []
    for j in range(max(4, max(failures) - 3), min(len(points) - 5, min(failures) + 3)):
        ref = points[j]

        def fit(side):
            x = [p.us - ref.us for p in side]
            y = [p.ns - ref.ns - 1000 * t for p, t in zip(side, x)]
            rate, intercept = statistics.linear_regression(x, y)
            error = max(abs(v - rate * t - intercept) for t, v in zip(x, y))
            return rate, intercept, error

        left, right = points[j - 4 : j + 1], points[j + 1 : j + 6]
        if min(side[-1].us - side[0].us for side in (left, right)) < 20_000_000:
            continue
        a, b, e = fit(left)
        c, d, f = fit(right)
        if max(e, f) > 100_000 or not 0 < abs(c - a) <= 0.5:
            continue
        cross = (b - d) / (c - a)
        span = right[0].us - ref.us
        if 0.1 * span <= cross <= 0.9 * span:
            candidates.append((ref.ns + round((1000 + a) * cross + b), (c - a) * 1000))
    if len(candidates) != 1:
        raise ValueError("No unique continuous rate change")
    return candidates[0]


def _shared_rate(points, audit, peer, limit):
    other = list(_validate(peer, limit, directional=False))
    t, rate = _rate_change(points, audit, limit)
    witness, ppm = _rate_change(peer, other, limit)
    if abs(t - witness) > 2_000_000_000 or abs(rate - ppm) > 20 or rate * ppm <= 0:
        raise ValueError("Wrist rate changes disagree")
    # Remove only the *other* device's continuous rate ramp for the
    # independent checks. Do not move any knot used for timestamp export.
    checked = [
        p._replace(ns=p.ns - round(max(0, p.ns - witness) * ppm / 1_000_000))
        for p in points
    ]
    return checked, dict(
        peer_break_mono_ns=witness,
        peer_rate_change_ppm=ppm,
        break_mono_ns=t,
        rate_change_ppm=rate,
    )


class ClockMap:
    """Map only bracketed samples. All checks are on independent predictions.

    The default gap limit allows scheduling jitter around 10 s probe bursts.
    Legacy scale/shift describe the endpoint chord for reporting only.
    """

    def __init__(
        self,
        groups,
        session,
        *,
        max_rtt_ns=5_000_000,
        max_residual_ns=1_000_000,
        max_gap_us=15_000_000,
        host_raw_clock=None,
        legacy_peer=None,
    ):
        if not all(
            isinstance(x, (int, float)) and math.isfinite(x) and x > 0
            for x in (max_rtt_ns, max_residual_ns, max_gap_us)
        ):
            raise ValueError("Invalid clock limits")
        pts = _select(groups, session, max_rtt_ns, max_gap_us)
        self._times = [p.us for p in pts]
        self._bridge = None
        self._mapping = pts
        detail = {}
        basis = "monotonic"
        if host_raw_clock is not None and legacy_peer is not None:
            raise ValueError("Legacy comparison forbidden with host RAW probes")
        if host_raw_clock is not None:
            self._bridge = bridge = _HostClock(host_raw_clock)
            self._mapping = [p._replace(ns=bridge.to_raw(p.ns)) for p in pts]
            basis = "monotonic_raw"
            detail = dict(
                host_raw_count=len(bridge.raw),
                host_raw_width_max_ns=max(bridge.width),
                host_raw_gap_max_ns=max(
                    b - a for a, b in zip(bridge.mono, bridge.mono[1:])
                ),
            )
            # A change in host slew can look like a step, even without a
            # single clock jump. Test every prediction in the interpolation
            # domain. Retain unadjusted MONOTONIC diagnostics for comparison.
            audit = list(_measure(pts))
            validation = list(_validate(self._mapping, max_residual_ns))
        elif legacy_peer is not None:
            peer_groups, peer_session = legacy_peer
            if peer_session == session:
                raise ValueError("Expected distinct time sessions")
            peer = _select(peer_groups, peer_session, max_rtt_ns, max_gap_us)
            audit = list(_validate(pts, max_residual_ns, directional=False))
            checked, detail = _shared_rate(pts, audit, peer, max_residual_ns)
            basis = "legacy_peer_rate"
            validation = list(_validate(checked, max_residual_ns))
        else:
            audit = validation = list(_validate(pts, max_residual_ns))
        self._audit = audit
        for row, validated in zip(audit, validation):
            row["validation_basis"] = basis
            for key in (
                "residual_ns",
                "forward_error_ns",
                "backward_error_ns",
                "step_ns",
            ):
                row["validated_" + key] = validated[key]
            if self._bridge:
                row["host_raw_ns"] = validated["mono_ns"]
        self.lo, self.origin, self.hi = pts[0].us, pts[0].ns, pts[-1].us
        self.scale = (pts[-1].ns - self.origin) / (self.hi - self.lo)
        self.shift = 0.0
        residual = [row["residual_ns"] for row in self._audit]
        rtts = [p.rtt for p in pts]
        segments = self._audit[1:]
        ppm = [row["segment_ppm"] for row in segments]
        self.report = dict(
            method="mcu_raw_monotonic" if self._bridge else "piecewise_linear",
            validation_basis=basis,
            validation_detail=detail,
            validated_directional_max_ns=max(
                (
                    row[k]
                    for row in validation
                    for k in ("forward_error_ns", "backward_error_ns")
                    if row[k] is not None
                ),
                default=None,
            ),
            validated_residual_max_ns=max(row["residual_ns"] for row in validation),
            validated_step_with_margin_max_ns=max(
                abs(row["step_ns"]) + row["rtt_margin_ns"] for row in validation[1:]
            ),
            residual_method="leave_one_out",
            used=len(pts),
            rejected=sum(map(len, groups)) - len(pts),
            dropped_groups=len(groups) - len(pts),
            ppm=(self.scale - 1000) * 1000,
            origin_us=self.lo,
            origin_ns=self.origin,
            scale=self.scale,
            shift_ns=self.shift,
            end_us=self.hi,
            segment_ppm_min=min(ppm),
            segment_ppm_max=max(ppm),
            gap_max_us=max(b.us - a.us for a, b in zip(pts, pts[1:])),
            gap_limit_us=max_gap_us,
            rtt_limit_ns=max_rtt_ns,
            rtt_p95_ns=_percentile(rtts, 0.95),
            rtt_max_ns=max(rtts),
            residual_limit_ns=max_residual_ns,
            residual_p95_ns=_percentile(residual, 0.95),
            residual_p99_ns=_percentile(residual, 0.99),
            residual_max_ns=max(residual),
            directional_max_ns=max(
                (
                    row[k]
                    for row in self._audit
                    for k in ("forward_error_ns", "backward_error_ns")
                    if row[k] is not None
                ),
                default=None,
            ),
            step_max_ns=max(abs(row["step_ns"]) for row in segments),
            step_with_margin_max_ns=max(
                abs(row["step_ns"]) + row["rtt_margin_ns"] for row in segments
            ),
            max_bracket_violation_ns=max(
                0, max(e - r // 2 for e, r in zip(residual, rtts))
            ),
        )

    def __call__(self, mcu_us):
        if not isinstance(mcu_us, int) or not self.lo <= mcu_us <= self.hi:
            raise ValueError("Sample outside clock probes or invalid MCU timestamp")
        i = max(1, bisect_right(self._times, mcu_us, hi=len(self._times) - 1))
        ns = _interpolate(self._mapping[i - 1], self._mapping[i], mcu_us)
        return self._bridge.to_mono(ns) if self._bridge else ns

    def write_audit(self, path):
        """Save selected knots and diagnostics, one row per retained burst."""
        with path.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, self._audit[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(self._audit)
