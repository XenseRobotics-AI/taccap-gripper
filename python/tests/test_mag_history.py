"""Magnetic archive boundary, independent of any physical gripper."""

from types import SimpleNamespace

import pytest
import xense.taccap as t
from xense.taccap import imu_recording as rec


def test_surface():
    assert callable(t.IMU.supports_mag_history)
    assert callable(t.IMU.read_mag_batch)
    assert callable(t.ImuReadback.mag_fresh)
    assert hasattr(t.MagBatch, "next_cursor")
    assert hasattr(t.MagBatch, "age_over_20ms")
    assert hasattr(t.MagSample, "uT")


class FakeImu:
    sealed = False
    dropped = 0
    rewind = False

    def read_mag_batch(self, generation, session, cursor):
        n = 31 if self.sealed else 30
        end = min(cursor + 24, n)
        rows = [
            SimpleNamespace(
                index=i,
                raw=[32000, -32000, 1],
                status=1,
                time_us=10000 * (i + 1 - int(self.rewind and i == 24)),
            )
            for i in range(cursor, end)
        ]
        return SimpleNamespace(
            samples=rows,
            published=n,
            observations=n,
            first=cursor,
            generation=generation,
            session=session,
            next_cursor=end,
            sealed=self.sealed,
            fault=False,
            divisor=1,
            poll_us=n * 10000 + 200,
            latest_us=n * 10000,
            dor=0,
            hofl=0,
            bus_errors=0,
            incomplete=0,
            polls=350,
            age_count=320,
            age_over_20ms=0,
            max_age_us=9999,
            mode=8,
            slv0_ctrl=0x81,
            delay_ctrl=0x80,
            status=0,
            dropped=self.dropped,
        )


def test_mag_pages_and_audit(tmp_path):
    path = tmp_path / "mag_master.csv"
    imu = FakeImu()
    start = SimpleNamespace(session=2**63 + 7, generation=42)
    with path.open("x", newline="") as f:
        writer = rec.MagWriter(f, start)
        writer.drain(imu)
        assert writer.cursor == 30
        writer.drain(imu)
        imu.sealed = True
        stats = writer.drain(imu, sealed=True)
    finish = dict(
        vars(start), sealed=True, fault=False, divisor=1, first_us=100, last_us=310000
    )
    result = rec.audit_mag(path, finish, stats)
    assert result["rows"] == 31 and result["measured_hz"] == 100
    for key, value in dict(
        dor=1,
        hofl=1,
        incomplete=1,
        mode=6,
        bus_errors=1,
        age_over_20ms=4,
        max_age_us=30001,
        latest_us=0,
        generation=41,
        observations=30,
        sealed=False,
    ).items():
        with pytest.raises(ValueError):
            rec.audit_mag(path, finish, dict(stats, **{key: value}))
    path.write_text(path.read_text().replace(",24,250000,", ",24,240000,"))
    with pytest.raises(ValueError, match="Invalid magnetic"):
        rec.audit_mag(path, finish, stats)


@pytest.mark.parametrize("fault", ["dropped", "rewind"])
def test_mag_reject_overrun_and_cross_page_duplicate(tmp_path, fault):
    imu = FakeImu()
    setattr(imu, fault, 1)
    with (tmp_path / "mag_slave.csv").open("x", newline="") as f:
        writer = rec.MagWriter(f, SimpleNamespace(generation=1, session=42))
        with pytest.raises(ValueError, match="Magnetic"):
            writer.drain(imu)


def test_live_page_budget_and_sealed_tail(tmp_path):
    assert callable(t.IMU.mag_trace)
    assert hasattr(t.ImuMagTrace, "first_fault_us")
    imu = FakeImu()
    start = SimpleNamespace(generation=17, session=100)
    with (tmp_path / "mag.csv").open("x", newline="") as file:
        writer = rec.MagWriter(file, start)
        live = writer.poll(imu)
        assert writer.cursor == 24 and live["unread"] == 6 and live["max_backlog"] == 30
        assert writer.poll(imu)["unread"] == 0
        imu.sealed = True
        sealed = writer.drain(imu, sealed=True)
        assert sealed["live_polls"] == 2 and sealed["unread"] == 0
        assert writer.cursor == 31


@pytest.mark.parametrize(
    "expected,d,path", [("fifo", 1, 3), ("shadow", 1, 1), ("shadow", 11, 2)]
)
def test_magnetic_start_and_seal_binding(expected, d, path):
    identity = dict(generation=4, session=2**63 + 1, flags=1)
    trace = dict(
        identity,
        path=path,
        version=1,
        flush_reads=2,
        flush_elapsed_us=4000,
        flush_status=3,
        start_us=42,
        first_reason=0,
        window_reason=0,
        first_fault_us=0,
        window_us=0,
    )
    guard = dict(identity, mag_fifo=int(path == 3), mag_pending=0)
    info = dict(
        initial_guard=guard,
        initial_mag_trace=trace,
        finish=dict(identity, divisor=d),
        guard_trace=dict(guard, flags=3),
        mag_trace=dict(trace, flags=3, first_sample_us=520, max_records=2),
        magnetic=dict(latest_us=10000, slv0_ctrl=0x81 if path == 1 else 0x89),
    )
    cap = dict(mag_path=expected, require_mag_history=True)
    rec._verify_mag_trace(cap, info)
    with pytest.raises(ValueError, match="at seal"):
        rec._verify_mag_trace(
            cap,
            dict(
                info,
                magnetic=dict(info["magnetic"], slv0_ctrl=0x81 if path != 1 else 0x89),
            ),
        )
    if path == 1:
        rec._verify_mag_trace(
            cap,
            dict(
                info,
                guard_trace=dict(info["guard_trace"], mag_pending=1),
                magnetic=dict(info["magnetic"], slv0_ctrl=0x89),
            ),
        )
    wrong = "shadow" if expected == "fifo" else "fifo"
    with pytest.raises(ValueError):
        rec._verify_mag_trace(dict(cap, mag_path=wrong), info)
    for key, value in dict(
        generation=5,
        session=0,
        flags=1,
        flush_reads=0,
        start_us=500,
        first_reason=1,
        window_reason=5,
        first_sample_us=0,
    ).items():
        with pytest.raises(ValueError):
            rec._verify_mag_trace(
                cap, dict(info, mag_trace=dict(info["mag_trace"], **{key: value}))
            )


@pytest.mark.parametrize(
    "key", ["published", "polls", "dor", "incomplete", "max_age_us"]
)
def test_magnetic_fault_or_progress_cannot_disappear(tmp_path, key):
    imu = FakeImu()
    read = imu.read_mag_batch

    def bad_page(*args):
        page = read(*args)
        if not args[-1]:
            setattr(page, key, getattr(page, key) + 1)
        return page

    imu.read_mag_batch = bad_page
    with (tmp_path / "mag.csv").open("x", newline="") as file:
        writer = rec.MagWriter(file, SimpleNamespace(generation=1, session=1))
        writer.poll(imu)
        with pytest.raises(ValueError, match="regressed"):
            writer.poll(imu)
