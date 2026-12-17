"""No devices needed. Native polling and faults are exercised in PTY tests."""

from threading import Event, current_thread
from types import SimpleNamespace

import pytest
import xense.taccap as t


class Reader:
    def __init__(self, owner, divisor, profile, companion, period):
        self.owner = owner
        owner.args = (divisor, profile, companion, period)
        self.start = SimpleNamespace(session=1234, generation=56)
        self.status = None

    def poll(self):
        if self.owner.broken:
            raise RuntimeError("history lost")
        if self.owner.read:
            return SimpleNamespace(imu=[], magnetic=[])
        self.owner.read = True
        return SimpleNamespace(imu=[1, 2, 3], magnetic=[(0, 8), (1, 8)])

    def finish(self):
        self.status = SimpleNamespace(published=4)
        return SimpleNamespace(imu=[4], magnetic=[(2, 9)])

    def close(self):
        self.owner.closed = True


@pytest.fixture
def device(monkeypatch):
    assert hasattr(t._taccap_native, "_NineAxisReader")
    monkeypatch.setattr(t._taccap_native, "_NineAxisReader", Reader)
    return SimpleNamespace(read=False, closed=False, broken=False)


def test_events_share_one_lifetime_and_keep_equal_values(device):
    ready = Event()
    ag, mag = [], []

    def field(m):
        assert current_thread().name == "taccap-nine-axis"
        mag.append(m)
        ready.set()

    with t.NineAxisStream(
        device, on_imu=ag.append, on_mag=field, divisor=4, mag_period_ms=50
    ) as stream:
        assert ready.wait(2)
        stream.check()
        assert stream.start.session == 1234
    assert stream.finish.published == 4
    assert device.closed and device.args == (4, None, 100, 50)
    assert ag == [1, 2, 3, 4] and mag == [(0, 8), (1, 8), (2, 9)]
    with pytest.raises(RuntimeError):
        with stream:
            pass


@pytest.mark.parametrize("broken", [True, False])
def test_errors_surface_and_release_reader(device, broken):
    device.broken = broken

    def fail(m):
        raise RuntimeError("bad callback")

    with pytest.raises(
        RuntimeError, match="history lost" if broken else "bad callback"
    ):
        with t.NineAxisStream(device, on_mag=fail) as stream:
            stream.wait(2)
    assert device.closed


def test_early_stop_and_body_failure_cleanup(device):
    with pytest.raises(KeyError):
        with t.NineAxisStream(device, on_mag=lambda _: None):
            raise KeyError("cancel")
    assert device.closed
    with pytest.raises(TypeError):
        t.NineAxisStream(device, on_mag=True)
    with pytest.raises(ValueError):
        t.NineAxisStream(device)


def test_optional_fusion_error_does_not_break_raw(device):
    raw, fields, received = [], [], []

    def fuse(row):
        received.append(row)
        raise ValueError("invalid estimate")

    with t.NineAxisStream(
        device, on_imu=raw.append, on_mag=fields.append, on_fusion=fuse
    ) as stream:
        stream.wait(0.02)
    assert raw == [1, 2, 3, 4] and len(fields) == 3 and received == [1]
    assert stream.finish.published == 4 and isinstance(stream.fusion_error, ValueError)


def test_slow_fusion_fails_only_side_channel(device):
    raw = []
    release = Event()
    complete = Event()

    def record(i):
        raw.append(i)
        if i == 3:
            complete.set()

    with t.NineAxisStream(
        device, on_imu=record, on_fusion=lambda _: release.wait(1), fusion_capacity=1
    ) as stream:
        assert complete.wait(1)
        release.set()
    assert raw == [1, 2, 3, 4] and isinstance(stream.fusion_error, BufferError)
    assert device.closed and stream.finish.published == 4
