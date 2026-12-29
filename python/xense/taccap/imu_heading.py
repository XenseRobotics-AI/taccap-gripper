"""Independent, time-aligned heading aid for a continuous local yaw stream.

Consumer-side only. No feedback to IMU samples, attitude or bias learning.
All angles use the same non-singular local yaw convention, in radians.
"""

from collections import deque
from dataclasses import dataclass
from math import isfinite, radians, remainder, tau
from numbers import Integral, Real

from .imu_fusion import _require, binding


@dataclass(frozen=True)
class YawReference:
    device_id: str
    session: int
    generation: int
    source_id: str
    time_us: int
    yaw_rad: float
    sigma_rad: float
    independent: bool
    valid: bool


def _finite(value):
    return isinstance(value, Real) and not isinstance(value, bool) and isfinite(value)


def _tick(t):
    return isinstance(t, Integral) and not isinstance(t, bool) and 0 < int(t) < 2**63


class ReferencedHeading:
    """Apply bounded yaw-only corrections from an independent local heading.

    Start from an aligned frame (within one degree). Supply every continuous
    gyro-only yaw and at most one reference per call. Reference time is the
    observation time mapped onto the MCU timeline, not arrival time.
    """

    def __init__(self, device_id, trace, *, source_id):
        self._identity = binding(device_id, trace)
        _require(
            isinstance(source_id, str) and source_id.strip() and source_id != device_id,
            "invalid heading source",
        )
        self._ids = (device_id, int(trace.session), int(trace.generation), source_id)
        self._history = deque()
        self._last_seen = 0
        self._last_good = 0
        self._candidate = None
        self._count = 0
        self._offset = 0.0
        self.reason = "unreferenced"
        self.accepted = 0
        self.rejected = 0
        self._broken = False

    @property
    def locked(self):
        return not self._broken and self._count >= 3

    @property
    def offset_rad(self):
        return self._offset

    def _drop(self, reason):
        self.reason = reason
        self._count = 0
        self._candidate = None

    def _observe(self, ref, now):
        if (
            type(ref) is not YawReference
            or ref.valid is not True
            or ref.independent is not True
            or (ref.device_id, ref.session, ref.generation, ref.source_id) != self._ids
            or not _tick(ref.time_us)
            or not _finite(ref.yaw_rad)
            or not _finite(ref.sigma_rad)
            or not 0 < ref.sigma_rad <= radians(0.1)
        ):
            return "invalid reference"
        tick = int(ref.time_us)
        if (
            tick <= self._last_seen
            or not 0 <= now - tick <= 50_000
            or tick < self._history[0][0]
        ):
            return "stale reference"
        self._last_seen = tick
        previous, yaw = self._history[0]
        for t, value in self._history:
            if tick == t:
                yaw = value
                break
            if tick < t:
                yaw += remainder(value - yaw, tau) * (tick - previous) / (t - previous)
                break
            previous, yaw = t, value
        target = remainder(ref.yaw_rad - yaw, tau)
        innovation = remainder(target - self._offset, tau)
        if abs(innovation) > radians(1) or (
            self._candidate is not None
            and abs(remainder(target - self._candidate, tau))
            > max(radians(0.1), 4 * ref.sigma_rad)
        ):
            return "inconsistent reference"
        self._candidate = target
        self._count += 1
        self._last_good = tick
        if not self.locked:
            self.reason = "acquiring"
            return None
        # Limit a single correction, including on re-acquisition.
        limit = radians(0.05)
        self._offset = remainder(
            self._offset + max(-limit, min(limit, innovation * 0.25)), tau
        )
        self.accepted += 1
        self.reason = "referenced"
        return None

    def update(self, trace, time_us, yaw_rad, *, reference=None):
        """Return wrapped radians. On reference loss keep the last correction only.

        The base stream must be continuous. Discard this object on any base
        clock, stream or frame discontinuity, including a yaw reset.
        """
        _require(not self._broken, "heading invalidated")
        self._broken = True
        _require(
            binding(self._ids[0], trace) == self._identity
            and (trace.session, trace.generation) == self._ids[1:3]
            and _tick(time_us)
            and _finite(yaw_rad),
            "invalid base heading",
        )
        now = int(time_us)
        if self._history:
            _require(0 < now - self._history[-1][0] <= 20_000, "base heading gap")
        self._history.append((now, float(yaw_rad)))
        while len(self._history) > 1 and self._history[1][0] <= now - 50_000:
            self._history.popleft()
        self._broken = False
        if self._count and now - self._last_good > 200_000:
            self._drop("reference lost")
        if reference is not None:
            error = self._observe(reference, now)
            if error:
                self._drop(error)
                self.rejected += 1
        return remainder(yaw_rad + self._offset, tau)
