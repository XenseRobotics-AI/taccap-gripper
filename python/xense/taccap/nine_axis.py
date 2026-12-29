"""Asynchronous V3 and independent magnetic observations on one open gripper."""

import threading
from queue import Empty, Full, Queue

from . import _taccap_native


class NineAxisStream:
    """Exclusive, single-use context manager for either gripper role.

    on_imu(ImuSampleV3) and on_mag(MagSample) run on one SDK worker, outside
    the transport dispatcher. Either callback can be omitted. Keep handlers
    short and non-blocking. Within each sensor events follow MCU time order.
    Magnetic time_us is the observation time. Raw uT precedes iron correction.
    The cached V3 mag_uT is never used to generate these events.

    Optional on_fusion(row) consumes read-only V3 rows on a separate worker.
    Failure or queue overflow disables just that consumer. Inspect fusion_error
    after exit. Callbacks must return in bounded time and never mutate samples.

    Instead of on_fusion, supply tracking=RestTracking(...) and
    on_compensated(result) for a separate, full-rate, volatile bias estimate.
    This path uses the V3 trace and device SN, without calibration management.
    It never replaces on_imu, learns from magnetic data or writes device state.

    Enter before using start (NativeImuStatus). Check periodically or call
    wait(seconds) to surface errors early. Normal exit drains both tails and
    joins the worker. Only after successful exit is finish valid. Keep the
    gripper open for this entire lifetime and do not issue stream commands.
    """

    def __init__(
        self,
        gripper,
        *,
        on_imu=None,
        on_mag=None,
        on_fusion=None,
        tracking=None,
        on_compensated=None,
        fusion_capacity=4096,
        divisor=1,
        profile=None,
        companion_hz=100,
        mag_period_ms=100,
    ):
        if on_imu is None and on_mag is None:
            raise ValueError("Supply on_imu or on_mag")
        if any(f is not None and not callable(f) for f in (on_imu, on_mag, on_fusion)):
            raise TypeError("Expected callable sensor handlers")
        if tracking is not None or on_compensated is not None:
            from .imu_live import RestTracking

            if (
                not isinstance(tracking, RestTracking)
                or not callable(on_compensated)
                or on_fusion is not None
            ):
                raise ValueError(
                    "Expected tracking and on_compensated without on_fusion"
                )
        self._tracking = tracking
        self._on_compensated = on_compensated
        for name, value, lo, hi in (
            ("fusion_capacity", fusion_capacity, 1, 65536),
            ("divisor", divisor, 1, 11),
            ("mag_period_ms", mag_period_ms, 10, 200),
            ("companion_hz", companion_hz, 0, 500),
        ):
            if type(value) is not int or not lo <= value <= hi:
                raise ValueError(f"{name} must be an integer in {lo}..{hi}")
        self._args = (gripper, divisor, profile, companion_hz, mag_period_ms)
        self._on_fusion = on_fusion
        self.fusion_error = None
        self._fusion = None
        if on_fusion is not None or tracking is not None:
            self._queue = Queue(fusion_capacity)
            self._fusion = threading.Thread(target=self._consume, name="taccap-fusion")
        self._on_imu = on_imu
        self._on_mag = on_mag
        self.start = self.finish = None
        self._error = None
        self._stop = threading.Event()
        self._ended = threading.Event()
        self._worker = threading.Thread(target=self._run, name="taccap-nine-axis")

    def __enter__(self):
        if self.start is not None:
            raise RuntimeError("NineAxisStream is single use")
        self._reader = _taccap_native._NineAxisReader(*self._args)
        try:
            self.start = self._reader.start
            if self._tracking is not None:
                # Bind before launching either worker, never issue I/O on a callback.
                try:
                    self._bind_compensation()
                except Exception as exc:
                    self.fusion_error = exc
            if self._fusion is not None:
                self._fusion.start()
            self._worker.start()
        except BaseException:
            self._ended.set()
            if self._fusion is not None and self._fusion.is_alive():
                self._fusion.join()
            self._reader.close()
            raise
        return self

    def _bind_compensation(self):
        from .imu_live import _RestSession

        gripper, divisor = self._args[:2]
        trace = gripper.imu.native_trace(self.start.generation)
        if (
            trace.session != self.start.session
            or trace.generation != self.start.generation
            or trace.accel_div != divisor - 1
        ):
            raise ValueError("V3 session or divisor changed")
        run = _RestSession(self._tracking, gripper.firmware_sn, trace)
        callback = self._on_compensated

        def consume(row):
            callback(run.feed(row))

        self._on_fusion = consume

    def _consume(self):
        while self.fusion_error is None:
            try:
                row = self._queue.get(timeout=0.02)
            except Empty:
                if self._ended.is_set() and self._queue.empty():
                    return
                continue
            try:
                self._on_fusion(row)
            except Exception as exc:
                self.fusion_error = exc
                return

    def _dispatch(self, batch):
        if self._on_imu is not None or self._fusion is not None:
            for row in batch.imu:
                if self._on_imu is not None:
                    self._on_imu(row)
                if self._fusion is not None and self.fusion_error is None:
                    try:
                        self._queue.put_nowait(row)
                    except Full:
                        self.fusion_error = BufferError(
                            "fusion backlog, interval aborted"
                        )
        if self._on_mag is not None:
            for field in batch.magnetic:
                self._on_mag(field)

    def _run(self):
        try:
            while not self._stop.is_set():
                self._dispatch(self._reader.poll())
                self._stop.wait(0.002)
            self._dispatch(self._reader.finish())
            self.finish = self._reader.status
        except BaseException as exc:
            self._error = exc
        finally:
            self._reader.close()
            self._ended.set()

    def check(self):
        """Raise any transport, continuity or application callback error."""
        if self.start is None:
            raise RuntimeError("Enter the stream context first")
        if self._error is not None:
            raise self._error

    def wait(self, seconds):
        """Wait for the requested observation time, raising early on failure."""
        self.check()
        if threading.current_thread() in (self._worker, self._fusion):
            raise RuntimeError("Cannot wait inside a callback")
        self._ended.wait(seconds)
        self.check()

    def __exit__(self, exc_type, exc, tb):
        self._stop.set()
        self._worker.join()
        if self._fusion is not None:
            self._fusion.join()
        if exc_type is None:
            self.check()
