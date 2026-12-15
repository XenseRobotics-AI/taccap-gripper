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
