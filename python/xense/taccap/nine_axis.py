"""Asynchronous V3 and independent magnetic observations on one open gripper."""

import threading

from . import _taccap_native


class NineAxisStream:
    """Exclusive, single-use context manager for either gripper role.

    on_imu(ImuSampleV3) and on_mag(MagSample) run on one SDK worker, outside
    the transport dispatcher. Either callback can be omitted. Keep handlers
    short and non-blocking. Within each sensor events follow MCU time order.
    Magnetic time_us is the observation time. Raw uT precedes iron correction.
    The cached V3 mag_uT is never used to generate these events.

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
        divisor=1,
        profile=None,
        companion_hz=100,
        mag_period_ms=100,
    ):
        if on_imu is None and on_mag is None:
            raise ValueError("Supply on_imu or on_mag")
        if any(f is not None and not callable(f) for f in (on_imu, on_mag)):
            raise TypeError("Expected callable sensor handlers")
        for name, value, lo, hi in (
            ("divisor", divisor, 1, 11),
            ("mag_period_ms", mag_period_ms, 10, 200),
            ("companion_hz", companion_hz, 0, 500),
        ):
            if type(value) is not int or not lo <= value <= hi:
                raise ValueError(f"{name} must be an integer in {lo}..{hi}")
        self._args = (gripper, divisor, profile, companion_hz, mag_period_ms)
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
            self._worker.start()
        except BaseException:
            self._reader.close()
            raise
        return self

    def _dispatch(self, batch):
        if self._on_imu is not None:
            for row in batch.imu:
                self._on_imu(row)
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
        if threading.current_thread() is self._worker:
            raise RuntimeError("Cannot wait inside a callback")
        self._ended.wait(seconds)
        self.check()

    def __exit__(self, exc_type, exc, tb):
        self._stop.set()
        self._worker.join()
        if exc_type is None:
            self.check()
