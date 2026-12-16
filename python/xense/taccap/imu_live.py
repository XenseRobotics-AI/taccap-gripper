"""Exclusive, cancellable native V3 intervals. Never execute commands in the callback."""

from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from queue import Empty, Full, Queue
from threading import Event
from time import monotonic
from typing import Callable

from .imu_bias import DynamicGyroBias
from .imu_calibration import Calibration, Model
from .imu_fusion import Attitude, SessionGyroBias, _check_calibration, _require, binding
from .imu_precision import observation


@dataclass(frozen=True)
class RestTracking:
    """Opt-in six-axis diagnostics. Authorize only a known stationary first 15 s."""

    density: tuple
    process_noise: tuple
    confirmed_initial_rest: bool
    diagnostics: Callable | None = None
    stationary: Callable | None = None
    stable_only: bool = False

    def __post_init__(self):
        _require(self.confirmed_initial_rest is True, "initial rest must be confirmed")
        _require(type(self.stable_only) is bool, "invalid stable_only")
        for fn in (self.diagnostics, self.stationary):
            _require(fn is None or callable(fn), "expected callback")

    def start(self, uid, trace, take, cancel, calibration):
        rows = []
        while not cancel.is_set():
            row = take()
            rows.append(row)
            if row.mcu_timestamp_us - rows[0].mcu_timestamp_us >= 15_000_000:
                seed = SessionGyroBias.fit(
                    uid, trace, rows, confirmed_stationary=self.confirmed_initial_rest
                )
                return DynamicGyroBias(
                    uid,
                    trace,
                    seed,
                    density=self.density,
                    process_noise=self.process_noise,
                    auto_rest=True,
                    stable_only=self.stable_only,
                    calibration=calibration,
                )
            _require(len(rows) < 20000, "invalid bootstrap interval")
        return None


@contextmanager
def _stream(g, state, profile, d, *, legacy_id=None):
    _require(not g.is_streaming and not g.is_exchanging, "stop existing stream first")
    _require(
        (state is None and legacy_id is not None)
        or (
            state is not None
            and state.saved.valid
            and state.flags & 1
            and not state.candidate
            and state.active == state.saved
        ),
        "check saved trims first",
    )
    q = Queue(4096)
    lost = Event()

    def receive(row):
        try:
            q.put_nowait(row)
        except Full:
            lost.set()

    def take():
        _require(not lost.is_set(), "V3 buffer overflow")
        try:
            return q.get(timeout=0.5)
        except Empty:
            raise ValueError("missing V3 data") from None

    token = g.imu.on_data_v3(receive)
    try:
        run = g.start_configured_imu_v3(profile, d, 0)
        try:
            trace = g.imu.native_trace(run.generation)
            binding(state.uid if state is not None else legacy_id, trace)
            _require(
                trace.session == run.session
                and trace.generation == run.generation
                and trace.accel_div == trace.gyro_div == d - 1,
                "session or configuration changed",
            )
            if state is not None:
                _require(
                    state.role == trace.role and state.session == trace.session,
                    "device changed",
                )
                state.check_trace(trace)
            else:
                from dataclasses import replace

                _check_calibration(trace, replace(Model.profile(profile, d), flags=6))
            yield trace, take
        finally:
            g.finish_native_imu()
        _require(not lost.is_set(), "V3 buffer overflow")
    finally:
        g.imu.off(token)


def capture(g, state, profile, d, kind, seconds, cancel):
    """A single independent observation, accepting only an intact sealed interval."""
    _require(
        2 <= seconds <= 60 and not cancel.is_set(), "cancelled or invalid duration"
    )
    _require(Calibration(g.imu).read() == state, "refresh device state")
    with _stream(g, state, profile, d) as (trace, take):
        samples = []
        deadline = monotonic() + seconds + 2
        while not cancel.is_set() and monotonic() < deadline:
            s = take()
            samples.append(s)
            if s.mcu_timestamp_us - samples[0].mcu_timestamp_us >= seconds * 1e6:
                break
        else:
            raise ValueError("capture cancelled or timed out")
        result = observation(samples, trace, kind)
    return result


def monitor(
    g,
    cancel,
    emit,
    *,
    field_ut=None,
    magnetic_calibration=None,
    magnetic_survey=None,
    tracking=None,
    legacy_v3=None,
):
    """emit(sample, rotation, mode, reason, mask, corrected_a, corrected_w). Relative heading."""
    _require(
        tracking is None or isinstance(tracking, RestTracking),
        "invalid tracking configuration",
    )
    if tracking is not None or legacy_v3 is not None:
        _require(
            field_ut is None
            and magnetic_calibration is None
            and magnetic_survey is None,
            "unqualified tracking or legacy V3 requires six-axis mode",
        )
    if legacy_v3 is None:
        state = Calibration(g.imu).read()
        uid = state.uid
        model = state.saved.model
        profile, d = model.settings()
    else:
        # Explicit diagnostics for V3 without 0x6B. Never retry management
        # failures or bypass the managed calibration capture path.
        uid, profile, d = legacy_v3
        _require(
            isinstance(uid, str) and uid.strip() and "Z0000" not in uid,
            "device ID required",
        )
        profile.validate(d)
        state = None
        model = Model()
    if field_ut is not None:
        from .imu_magnetic import check_device_field

        _require(magnetic_calibration is None, "duplicate magnetic calibration")
        check_device_field(state)
    magnetic = (
        field_ut is not None
        or magnetic_calibration is not None
        or magnetic_survey is not None
    )
    with _stream(g, state, profile, d, legacy_id=uid if state is None else None) as (
        trace,
        take,
    ):
        base = model if model.flags & 6 else None
        dynamic = None
        if tracking is not None:
            dynamic = tracking.start(uid, trace, take, cancel, base)
            if dynamic is None:
                return
        pose = Attitude(
            uid,
            trace,
            field_ut=field_ut,
            magnetic_calibration=magnetic_calibration,
            magnetic_survey=magnetic_survey,
            residual=base if dynamic is None else None,
            dynamic_bias=dynamic,
        )
        poll = display = 0
        fields = deque(maxlen=32)
        accepted = 0
        reason = "mag disabled" if not magnetic else "waiting for field"
        while not cancel.is_set():
            row = take()
            now = row.mcu_timestamp_us
            if magnetic and monotonic() >= poll:
                fields.append(g.imu.read_config(trace.generation))
                poll = monotonic() + 0.009
            mag = None
            while fields and fields[0].sample_us <= now:
                mag = fields.popleft()
            decision = None
            if tracking is not None and tracking.stationary is not None:
                decision = tracking.stationary(row)
            rotation = pose.feed(row, mag, confirmed_stationary=decision)
            if pose.mode == "9axis":
                accepted = pose.mag_us
            if pose.reason != "no new field":
                reason = pose.reason
                if pose.mode != "9axis":
                    accepted = 0
            if accepted and now - accepted > 30000:
                reason = "mag stale"
                accepted = 0
            if now >= display:
                if dynamic is not None and tracking.diagnostics is not None:
                    tracking.diagnostics(dynamic.status())
                emit(
                    row,
                    rotation,
                    "9axis" if accepted and pose.mode != "gyro" else pose.mode,
                    reason,
                    model.flags & 14,
                    pose.corrected_accel,
                    pose.corrected_gyro,
                )
                display = now + 30000
