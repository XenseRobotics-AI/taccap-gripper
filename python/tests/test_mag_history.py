"""Magnetic archive boundary, independent of any physical gripper."""

import io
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
    "expected,d,path",
    [
        ("fifo", 1, 3),
        ("shadow", 1, 1),
        ("shadow", 4, 1),
        ("shadow", 4, 2),
        ("shadow", 5, 1),
        ("shadow", 5, 2),
        ("shadow", 11, 2),
    ],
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
    if d in (4, 5):
        with pytest.raises(ValueError, match="changed"):
            rec._verify_mag_trace(
                cap, dict(info, mag_trace=dict(info["mag_trace"], path=3 - path))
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


def _startup(**kwargs):
    s = dict(
        version=1,
        path=1,
        flags=1,
        generation=42,
        session=2**63 + 1,
        start_us=10000,
        clear_us=14000,
        ready_us=27613,
        failed_us=0,
        startup_polls=16,
        dor_polls=5,
        dor_events=1,
        dor_recoveries=1,
        live_events=0,
        live_recoveries=0,
        state=3,
        reason=0,
        startup_status=3,
        retries=0,
    )
    s.update(kwargs)
    return s


def test_quarantine_wait_and_recovered_seal():
    assert callable(t.IMU.mag_startup)
    pages = iter(
        [
            _startup(state=1, ready_us=0, clear_us=0, dor_recoveries=0),
            _startup(state=2, ready_us=0),
            _startup(),
        ]
    )
    imu = SimpleNamespace(mag_startup=lambda g: SimpleNamespace(**next(pages)))
    info = {}
    rec.wait_mag_startup(imu, SimpleNamespace(**_startup()), "shadow", 1, info)
    assert info["mag_startup_checks"] == 3
    assert info["initial_mag_startup"] == _startup()
    trace = dict(
        path=1,
        generation=42,
        session=2**63 + 1,
        start_us=10000,
        first_sample_us=27613,
        first_reason=0,
        window_reason=0,
        first_fault_us=0,
        window_us=0,
    )
    info.update(initial_mag_trace=trace, mag_trace=trace, mag_startup=_startup(flags=3))
    rec.verify_mag_startup(info, False)
    rec.verify_mag_startup(info, True)
    for bad in (
        None,
        _startup(flags=3, dor_polls=6),
        _startup(flags=3, ready_us=27614),
        _startup(),
    ):
        with pytest.raises(ValueError):
            rec.verify_mag_startup(dict(info, mag_startup=bad), True)


@pytest.mark.parametrize(
    "change",
    [
        dict(state=4, reason=7, failed_us=60000, ready_us=0),
        dict(session=1),
        dict(generation=1),
        dict(clear_us=0),
        dict(ready_us=60000),
        dict(dor_recoveries=0),
        dict(live_events=1, live_recoveries=1),
        dict(path=3),
        dict(startup_status=1),
        dict(retries=4),
    ],
)
def test_bad_startup_stops_with_evidence(change):
    report = _startup(**change)
    imu = SimpleNamespace(mag_startup=lambda g: SimpleNamespace(**report))
    info = {}
    with pytest.raises(ValueError):
        rec.wait_mag_startup(imu, SimpleNamespace(**_startup()), "shadow", 1, info)
    assert info == dict(mag_startup_checks=1, initial_mag_startup=report)


def test_stuck_startup_host_timeout(monkeypatch):
    clock = iter([0, 0.25, 0.51])
    monkeypatch.setattr(rec.time, "monotonic", lambda: next(clock))
    imu = SimpleNamespace(
        mag_startup=lambda g: SimpleNamespace(**_startup(state=2, ready_us=0))
    )
    with pytest.raises(ValueError, match="timed out"):
        rec.wait_mag_startup(imu, SimpleNamespace(**_startup()), "shadow", 1, {})


def test_wait_first_must_get_clean_history(monkeypatch):
    writer = rec.MagWriter(io.StringIO(), SimpleNamespace(**_startup()))
    page = dict(dor=0, hofl=0, bus_errors=0, incomplete=0)
    monkeypatch.setattr(writer, "poll", lambda imu: dict(page, dor=1))
    with pytest.raises(ValueError, match="dirty"):
        writer.wait_first(None, 10, 20)
    clock = iter([0, 0.5])
    monkeypatch.setattr(rec.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(writer, "poll", lambda imu: page)
    with pytest.raises(ValueError, match="published"):
        writer.wait_first(None, 10, 20)


def test_first_published_conversion_and_warmup():
    for ready in (50, 10000):
        writer = rec.MagWriter(io.StringIO(), SimpleNamespace(**_startup()))
        assert writer.wait_first(FakeImu(), 100, ready)["published"] == 30
        assert writer.first_us == 10000
    for first_ag, ready in ((100, 9999), (100, 10001), (10001, 50)):
        writer = rec.MagWriter(io.StringIO(), SimpleNamespace(**_startup()))
        with pytest.raises(ValueError, match="coverage"):
            writer.wait_first(FakeImu(), first_ag, ready)
    with pytest.raises(ValueError, match="coverage"):
        rec._check_first_mag(30101, 100, 30101)


def test_mag_pumps_are_independent_and_join():
    from threading import Event

    stalled, release, caught_up = Event(), Event(), Event()

    class Writer:
        def __init__(self, blocked):
            self.blocked = blocked
            self.page = dict(dor=0, hofl=0, bus_errors=0, incomplete=0, unread=33)

        def poll(self, imu):
            if self.blocked:
                stalled.set()
                assert release.wait(3)
            return self.page

        def drain(self, imu):
            self.page["unread"] = 0
            caught_up.set()
            return self.page

    a = rec.MagPump(Writer(True), None, {})
    b = None
    try:
        assert stalled.wait(1)
        b = rec.MagPump(Writer(False), None, {})
        assert caught_up.wait(1)
        b.close()
        assert not b.snapshot()["unread"]
    finally:
        release.set()
        a.close()
        if b:
            b.close()
    assert not a.worker.is_alive() and not b.worker.is_alive()

    bad = FakeImu()
    bad.dropped = 1
    w = rec.MagWriter(io.StringIO(), SimpleNamespace(session=22, generation=1))
    pump = rec.MagPump(w, bad, {})
    pump.worker.join(1)
    pump.close()
    with pytest.raises(ValueError, match="overrun"):
        pump.snapshot()


@pytest.mark.parametrize("divisor", range(1, 12))
def test_strict_observation_gap_detects_renumbered_rows(tmp_path, divisor):
    path = tmp_path / "observations.csv"
    limit = max(18000, 2000 * divisor)
    finish = dict(
        session=5,
        generation=3,
        sealed=True,
        fault=False,
        divisor=divisor,
        first_us=100,
        last_us=320000,
    )
    with path.open("w") as f:
        imu = FakeImu()
        imu.sealed = True
        stats = rec.MagWriter(f, SimpleNamespace(**finish)).drain(imu, sealed=True)
    stats["divisor"] = divisor
    original = path.read_text()
    for delta in (limit, limit + 1):
        extra = delta - 10000
        data = original
        for index in range(10, 31):
            old = (index + 1) * 10000
            data = data.replace(f",{index},{old},", f",{index},{old + extra},")
        path.write_text(data)
        page = dict(stats, latest_us=310000 + extra, poll_us=310200 + extra)
        end = dict(finish, last_us=310000 + extra)
        assert rec.audit_mag(path, end, page)["suspect_gaps"] == int(delta > limit)
        if delta == limit:
            rec.audit_mag(path, end, page, strict=True)
        else:
            with pytest.raises(ValueError, match="Suspect magnetic gap"):
                rec.audit_mag(path, end, page, strict=True)


def test_ag_startup_freeze_and_retries():
    assert callable(t.IMU.ag_startup)
    assert hasattr(t.ImuAgStartup, "attempts")
    info = {}
    for sealed in (False, True):
        keys = dict(flags=3 if sealed else 1, warmup=128, generation=11, session=4)
        status = dict(keys, first_us=550000, divisor=1)
        a = dict(
            keys,
            state=2,
            version=1,
            start_us=10000,
            ready_us=550000,
            fifo_errors=1,
            attempts=2,
            first_reason=16,
            last_reason=16,
            recovery_us=410000,
            discarded=1,
            first_fault_us=11000,
            records=6,
            edges=3,
            duplicates=0,
        )
        info["finish" if sealed else "start"] = status
        name = "ag_startup" if sealed else "initial_ag_startup"
        info[name] = a
        rec.verify_ag_startup(info, sealed)
        for k, v in dict(
            first_reason=0,
            state=1,
            ready_us=550001,
            warmup=2,
            recovery_us=0,
            generation=10,
            attempts=5,
            fifo_errors=0,
        ).items():
            with pytest.raises(ValueError):
                rec.verify_ag_startup(dict(info, **{name: dict(a, **{k: v})}), sealed)
    for first, last, errors in [
        (6, 6, 1),
        (6, 16, 2),
        (16, 6, 3),
        (9, 9, 1),
        (9, 6, 2),
    ]:
        fields = dict(
            first_reason=first,
            last_reason=last,
            fifo_errors=errors,
            attempts=errors + 1,
        )
        changed = dict(
            info,
            initial_ag_startup=dict(info["initial_ag_startup"], **fields),
            ag_startup=dict(info["ag_startup"], **fields),
        )
        rec.verify_ag_startup(changed, True)
    for first, last in [(6, 16), (16, 6), (2, 2), (3, 3), (8, 8)]:
        with pytest.raises(ValueError, match="did not qualify"):
            rec.verify_ag_startup(
                dict(info, ag_startup=dict(a, first_reason=first, last_reason=last)),
                True,
            )
    with pytest.raises(ValueError, match="changed"):
        rec.verify_ag_startup(dict(info, ag_startup=dict(a, records=7)), True)


@pytest.mark.parametrize("divisor", [4, 5])
@pytest.mark.parametrize("path", [1, 2])
def test_shadow_handshake_and_legacy_auto_are_bound_to_one_path(divisor, path):
    report = _startup(path=path)
    imu = SimpleNamespace(mag_startup=lambda g: SimpleNamespace(**report))
    info = {}
    rec.wait_mag_startup(imu, SimpleNamespace(**report), "shadow", divisor, info)
    assert info["initial_mag_startup"]["path"] == path


def test_magnetic_handshake_cannot_change_path_during_startup():
    pages = iter([_startup(state=2, ready_us=0), _startup(path=2)])
    imu = SimpleNamespace(mag_startup=lambda g: SimpleNamespace(**next(pages)))
    with pytest.raises(ValueError, match="state or session"):
        rec.wait_mag_startup(imu, SimpleNamespace(**_startup()), "shadow", 4, {})
    assert not list(pages)


@pytest.mark.parametrize("cleared,stage", [(0, "clear"), (12000, "first observation")])
def test_startup_failure_reports_which_stage_timed_out(cleared, stage):
    report = _startup(state=4, clear_us=cleared, reason=7, failed_us=62851, ready_us=0)
    with pytest.raises(ValueError, match=f"during {stage} after 52851 us"):
        rec._startup_ready(report)


@pytest.mark.parametrize("divisor,path", [(1, 2), (3, 2), (6, 3), (11, 0)])
def test_reject_inconsistent_live_path_before_accepting_samples(divisor, path):
    imu = SimpleNamespace(mag_startup=lambda g: SimpleNamespace(**_startup(path=path)))
    with pytest.raises(ValueError, match="startup path"):
        rec.wait_mag_startup(imu, SimpleNamespace(**_startup()), "shadow", divisor, {})


def _transaction(**override):
    page = dict(
        version=1,
        flags=1,
        path=2,
        divisor=4,
        generation=42,
        session=2**63 + 1,
        begin_us=100,
        mode_us=5000,
        flush_us=10000,
        event_us=0,
        full_reads=11,
        empty_reads=6,
        accepted=4,
        detail=0,
        step=5,
        checks=2,
        writes=0,
        mst_status=64,
        slv4_ctrl=0,
        slv4_di=0,
        slv4_reg=24,
        st1=1,
        st2=0,
        slv0_ctrl=137,
        mode=8,
        first_mode=8,
        second_mode=8,
        cross_mode=0,
        who=9,
        poll_status=0,
        valid=29,
        reserved=0,
    )
    return dict(page, **override)


def test_exclusive_mode_probe_and_seal():
    assert callable(t.IMU.mag_io)
    page = _transaction(first_mode=0, second_mode=0, writes=2, checks=4, valid=31)
    start = _startup(path=2)
    imu = SimpleNamespace(
        mag_startup=lambda g: SimpleNamespace(**start),
        mag_io=lambda g: SimpleNamespace(**page),
    )
    info = {}
    rec.wait_mag_startup(
        imu, SimpleNamespace(**start), "shadow", 4, info, require_io=True
    )
    assert info["initial_mag_io"] == page
    sealed = dict(page, flags=3, full_reads=45, accepted=20)
    info.update(
        mag_startup=dict(start, flags=3),
        mag_io=sealed,
        magnetic=dict(observations=20, published=20),
    )
    rec.verify_mag_io(info, 4, True)
    for bad in (
        dict(accepted=19),
        dict(checks=5),
        dict(empty_reads=4),
        dict(mode_us=5020),
        dict(who=0),
    ):
        with pytest.raises(ValueError):
            rec.verify_mag_io(dict(info, mag_io=dict(sealed, **bad)), 4, True)


@pytest.mark.parametrize(
    "change",
    [
        dict(session=4),
        dict(generation=2),
        dict(divisor=1),
        dict(mode=0),
        dict(flags=3),
        dict(valid=21),
        dict(step=2),
        dict(path=1),
        dict(mst_status=0),
        dict(mst_status=80),
        dict(first_mode=0),
        dict(writes=1),
        dict(writes=2, checks=4),
        dict(flush_us=12000),
        dict(slv0_ctrl=129),
        dict(slv4_ctrl=128),
        dict(poll_status=1),
        dict(accepted=6),
    ],
)
def test_magnetic_transaction_rejects_conflicting_data(change):
    with pytest.raises(ValueError):
        rec.verify_mag_io(
            dict(
                initial_mag_startup=_startup(path=2),
                initial_mag_io=_transaction(**change),
            ),
            4,
            False,
        )


@pytest.mark.parametrize(
    "step,detail,why",
    [
        (1, 4, "unstable mode"),
        (1, 2, "completion"),
        (2, 5, "mode verification"),
        (4, 12, "startup timeout"),
        (5, 6, "live DOR"),
        (5, 10, "missing clear"),
        (5, 11, "request timeout"),
    ],
)
def test_rejected_transaction_keeps_first_evidence(step, detail, why):
    start = _startup(path=2, state=4, reason=3, ready_us=0, clear_us=0, failed_us=10000)
    page = _transaction(step=step, detail=detail, event_us=4100)
    imu = SimpleNamespace(
        mag_startup=lambda g: SimpleNamespace(**start),
        mag_io=lambda g: SimpleNamespace(**page),
    )
    info = {}
    with pytest.raises(ValueError, match=why):
        rec.wait_mag_startup(
            imu, SimpleNamespace(**start), "shadow", 4, info, require_io=True
        )
    assert info["initial_mag_io"] == page and info["initial_mag_startup"] == start


@pytest.mark.parametrize("divisor", range(4, 12))
@pytest.mark.parametrize("path", [1, 2])
def test_shadow_read_schedule_is_proved_by_both_snapshots(divisor, path):
    startup = _startup(path=path)
    page = _transaction(
        path=path,
        divisor=divisor,
        valid=21 if path == 1 else 29,
        slv0_ctrl=129 if path == 1 else 137,
        empty_reads=0 if path == 1 else 6,
    )
    info = dict(initial_mag_startup=startup, initial_mag_io=page)
    rec.verify_mag_io(info, divisor, False)
    info.update(
        mag_startup=dict(startup, flags=3),
        mag_io=dict(page, flags=3, accepted=5),
        magnetic=dict(observations=5, published=5),
    )
    rec.verify_mag_io(info, divisor, True)
    bad = dict(page, slv0_ctrl=129, valid=29)
    with pytest.raises(ValueError):
        rec.verify_mag_io(dict(info, initial_mag_io=bad), divisor, False)
    # A self-consistent but different path at seal must not be accepted.
    other = 3 - path
    change = dict(
        info,
        mag_startup=dict(startup, path=other, flags=3),
        mag_io=dict(info["mag_io"], path=other, slv0_ctrl=137, valid=29),
    )
    with pytest.raises(ValueError, match="startup changed"):
        rec.verify_mag_io(change, divisor, True)


@pytest.mark.parametrize(
    "change,reason",
    [
        ({"sealed": True, "fault": True}, "stream sealed.*fault=True"),
        ({"fault": True}, "device fault"),
        ({"fault": True, "fault_flags": 4}, "native stream fault"),
        ({"fault": True, "fault_flags": 8}, "magnetic history fault"),
        (
            {"fault": True, "fault_flags": 12},
            "native stream and magnetic history fault",
        ),
        ({"session": 43}, "wrong epoch"),
        ({"dropped": 1, "first": 1}, "reader overrun"),
    ],
)
def test_mag_page_failure_identifies_stream_boundary(change, reason):
    imu = FakeImu()
    writer = rec.MagWriter(io.StringIO(), SimpleNamespace(generation=376, session=42))
    page = imu.read_mag_batch(376, 42, 0)
    vars(page).update(change)
    imu.read_mag_batch = lambda *_: page
    with pytest.raises(ValueError, match=reason) as error:
        writer.poll(imu)
    assert "generation=376" in str(error.value)
    assert "cursor=0" in str(error.value)
    assert writer.cursor == 0
