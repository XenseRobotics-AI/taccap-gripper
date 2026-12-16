"""Exclusive, cancellable native V3 intervals. Never execute commands in the callback."""

from collections import deque
from contextlib import contextmanager
from queue import Empty, Full, Queue
from threading import Event
from time import monotonic

from .imu_calibration import Calibration
from .imu_fusion import Attitude, _require, binding
from .imu_precision import observation


@contextmanager
def _stream(g, state, profile, d):
    _require(not g.is_streaming and not g.is_exchanging, "stop existing stream first")
    _require(
        state.saved.valid
        and state.flags & 1
        and not state.candidate
        and state.active == state.saved,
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
            binding(state.uid, trace)
            _require(
                state.session == trace.session == run.session
                and state.role == trace.role
                and trace.generation == run.generation
                and trace.accel_div == trace.gyro_div == d - 1,
                "session or configuration changed",
            )
            a = state.saved
            trims = tuple((x * 2) & 65535 for x in a.accel_words) + tuple(
                x & 65535 for x in a.gyro_words
            )
            _require(
                tuple(
                    int(x) & (65534 if i < 3 else 65535)
                    for i, x in enumerate(trace.offset_words)
                )
                == trims,
                "hardware trim changed",
            )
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


def monitor(g, cancel, emit, *, field_ut=None):
    """emit(sample, rotation, mode, reason, mask, corrected_a, corrected_w). Relative heading."""
    state = Calibration(g.imu).read()
    model = state.saved.model
    profile, d = model.settings()
    _require(field_ut is None or state.flags & 4, "invalid magnetometer record")
    with _stream(g, state, profile, d) as (trace, take):
        pose = Attitude(
            state.uid,
            trace,
            field_ut=field_ut,
            residual=model if model.flags & 6 else None,
        )
        poll = display = 0
        fields = deque(maxlen=32)
        accepted = 0
        reason = "mag disabled" if not field_ut else "waiting for field"
        while not cancel.is_set():
            row = take()
            now = row.mcu_timestamp_us
            if field_ut and monotonic() >= poll:
                fields.append(g.imu.read_config(trace.generation))
                poll = monotonic() + 0.009
            mag = None
            while fields and fields[0].sample_us <= now:
                mag = fields.popleft()
            rotation = pose.feed(row, mag)
            if pose.mode == "9axis":
                accepted = now
            if pose.reason != "no new field":
                reason = pose.reason
                if pose.mode != "9axis":
                    accepted = 0
            if accepted and now - accepted > 30000:
                reason = "mag stale"
                accepted = 0
            if now >= display:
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
