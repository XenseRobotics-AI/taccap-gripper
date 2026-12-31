"""Public fixtures contain simulated values only, no hardware identifiers."""

import json
import runpy
import struct
from pathlib import Path

import numpy as np
import pytest
from test_imu_fusion import mag, sample, trace
from xense.taccap import IMU, ImuEvidence, ImuProfile, ProtocolError
from xense.taccap.imu_calibration import State
from xense.taccap.imu_evidence import (
    Interval,
    calibration_report,
    convert_affine,
    export_report,
    verify_report,
)
from xense.taccap.imu_fusion import Attitude
from xense.taccap.imu_precision import correct

DATA = json.loads(
    (
        Path(__file__).resolve().parents[2] / "scripts/imu_trace/evidence_v1.json"
    ).read_text()
)
RAW = bytes.fromhex(DATA["state"])
TRACE = ImuEvidence.decode_trace(bytes.fromhex(DATA["trace"]))
END = ImuEvidence.decode_status(bytes.fromhex(DATA["status"]))


def change(raw, i, v):
    return raw[:i] + bytes([v]) + raw[i + 1 :]


def row(index=0, *, us=None, seq=None, session=123, temp=3000, x=0, gz=0):
    b = bytearray.fromhex(DATA["v3"][index % 3])
    if us is not None:
        struct.pack_into("<I", b, 0, us)
        struct.pack_into("<Q", b, 28, us)
    struct.pack_into(
        "<hHQ",
        b,
        24,
        temp,
        index if seq is None else seq,
        us or 100000 + 889 * (index % 3),
    )
    struct.pack_into("<Qh", b, 36, session, x)
    struct.pack_into("<h", b, 54, gz)
    return ImuEvidence.decode_v3(bytes(b))


@pytest.mark.parametrize("role,batch", [("master", 8), ("slave", 6)])
def test_profile_table_matches_all_combinations(role, batch):
    wire = bytes.fromhex(DATA["capabilities"][role])
    caps = IMU.decode_capabilities(wire)
    assert (caps.max_batch, caps.frame_bytes, caps.base_hz, caps.mag_hz) == (
        batch,
        58,
        1125,
        100,
    )
    for d in range(1, 12):
        for a in range(8):
            for g in range(8):
                profile = ImuProfile(8, 2000, a, g)
                if caps.accel_dlpf[d - 1] & (1 << a) and caps.gyro_dlpf[d - 1] & (
                    1 << g
                ):
                    profile.validate(d)
                else:
                    with pytest.raises(Exception, match="IMU"):
                        profile.validate(d)
    for bad in (wire[:-1], change(wire, 1, 0), change(wire, 37, 128)):
        with pytest.raises(ProtocolError):
            IMU.decode_capabilities(bad)


@pytest.mark.parametrize("reason", range(7))
def test_paired_wire(reason):
    wire = bytes.fromhex(DATA["pairs"][reason])
    pair = IMU.decode_paired(wire)
    assert pair.reason == reason and pair.applied_mask == (0 if reason else 14)
    assert pair.revision == (0 if reason in (2, 3) else 42)
    assert pair.raw == [0, 0, 4096, 0, 0, 0] and pair.seq == (reason - 1) % 65536
    for bad in (
        wire[:56],
        change(wire, 73, 9),
        change(wire, 49, 1),
        change(wire, 50, 1),
        change(wire, 47, 1),
        change(wire, 72, 2),
    ):
        with pytest.raises(ProtocolError):
            IMU.decode_paired(bad)


def test_sealed_and_cross_language():
    audit = Interval(RAW, TRACE, requested=ImuProfile(8, 2000, 0, 0), poll_hz=200)
    for i, wire in enumerate(DATA["v3"]):
        x = ImuEvidence.decode_v3(bytes.fromhex(wire))
        y = audit.feed(x, 4)
        assert (
            y["seq"] == (65535 + i) % 65536
            and y["index"] == i
            and y["host_monotonic_s"] is None
        )
        assert y["si"][0] == 0 and y["corrected_si"][0] == -0.125
        if not i:
            pair = IMU.decode_paired(bytes.fromhex(DATA["pairs"][0]))
            assert y["counts"] == pair.raw and y["corrected_si"] == pair.corrected_si
            assert (pair.session, pair.timestamp_us, pair.seq, pair.revision) == (
                123,
                y["mcu_us"],
                y["seq"],
                y["revision"],
            )
        m = State.decode(RAW).active.model
        ref = correct(m, x.accel_mps2, x.gyro_radps, x.temperature_c)
        np.testing.assert_allclose(y["corrected_si"], np.array(ref).ravel())
    r = audit.finish(END, RAW)
    assert r["measured_hz"] == pytest.approx(2e6 / 1778)
    assert r["nominal_hz"] == 1125 and r["requested_poll_hz"] == 200
    with pytest.raises(ValueError, match="closed"):
        audit.feed(x, 4)


def test_grid_steps_and_skipped_tick_are_not_discontinuities():
    audit = Interval(RAW, TRACE)
    audit.feed(row(0, us=100000), 4)
    audit.feed(row(1, us=100889), 4)
    audit.feed(row(2, us=101778), 4)
    assert audit.status()["count"] == 3
    skipped = Interval(RAW, TRACE)
    skipped.feed(row(0, us=100000), 4)
    skipped.feed(row(1, us=101778), 4)
    assert skipped.status()["count"] == 2
    too_long = Interval(RAW, TRACE)
    too_long.feed(row(0, us=100000), 4)
    with pytest.raises(ProtocolError, match="Discontinuous"):
        too_long.feed(row(1, us=101867), 4)


@pytest.mark.parametrize(
    "kw",
    [
        dict(seq=0),
        dict(seq=2),
        dict(us=102000),
        dict(session=124),
        dict(x=32767),
        dict(temp=4100),
    ],
)
def test_fail_closed(kw):
    audit = Interval(RAW, TRACE)
    audit.feed(row(), 4)
    with pytest.raises(ProtocolError):
        audit.feed(row(1, **kw), 4)
    failure = audit.status()["failure"]
    assert failure and audit.status()["count"] == 1
    with pytest.raises(ValueError, match="closed"):
        audit.feed(row(1), 4)
    assert audit.status()["failure"] == failure


@pytest.mark.parametrize(
    "offset,value",
    [(1, 1), (2, 2), (3, 1), (16, 124), (44, 4), (48, 1), (109, 0), (110, 2)],
)
def test_identity_trim_pending_uncommitted(offset, value):
    with pytest.raises((ProtocolError, ValueError)):
        Interval(change(RAW, offset, value), TRACE)


def test_generation_and_seal_mismatch():
    with pytest.raises(ProtocolError):
        Interval(RAW, TRACE).feed(row(), 5)
    for end, state in (
        (END, change(RAW, 32, 43)),
        (ImuEvidence.decode_status(change(bytes.fromhex(DATA["status"]), 2, 7)), RAW),
    ):
        audit = Interval(RAW, TRACE)
        for wire in DATA["v3"]:
            audit.feed(ImuEvidence.decode_v3(bytes.fromhex(wire)), 4)
        with pytest.raises(ProtocolError):
            audit.finish(end, state)
        assert audit.status()["failure"] and audit.status()["closed"]


def test_noise_affine_and_reports(tmp_path):
    p = calibration_report(RAW, TRACE)["payload"]
    assert (
        p["noise"] is None
        and p["accel"]["reference_c"] == 30
        and p["startup_profile"] is None
    )
    noise = {k: p[k] for k in ("uid", "role", "profile", "revision")}
    noise.update(
        source="fixture",
        gyroscope_random_walk=0.0001,
        accelerometer_random_walk=0.001,
        gyroscope_noise_density=0.0005,
        accelerometer_noise_density=0.002,
    )
    for ext in ("json", "yaml"):
        dest = tmp_path / f"report.{ext}"
        export_report(dest, RAW, TRACE, noise=noise)
        assert verify_report(dest, RAW, TRACE)["payload"]["noise"] == noise
        with pytest.raises(FileExistsError):
            export_report(dest, RAW, TRACE)
        with pytest.raises(ValueError):
            verify_report(dest, change(RAW, 32, 43), TRACE)
        dest.write_text('{"payload":{}, "payload":{}}')
        with pytest.raises(ValueError, match="duplicate"):
            verify_report(dest, RAW, TRACE)
    for key, v in [
        ("uid", "other"),
        ("role", True),
        ("revision", 41),
        ("profile", {}),
        ("source", ""),
        ("gyroscope_random_walk", 0),
    ]:
        with pytest.raises(ValueError):
            calibration_report(RAW, TRACE, noise=noise | {key: v})
    m = np.array([[1, 0.05, 0], [0, 0.98, 0], [0, 0, 1.02]])
    b = np.array([0.1, 0.2, 0.3])
    a = convert_affine(m, b, b / 100, source="M*x-b")
    for t in (-5, 0, 5):
        np.testing.assert_allclose(
            m @ (1 - np.array(a["bias"]) - t * np.array(a["slope"])),
            m @ np.ones(3) - b - t * b / 100,
        )
    with pytest.raises(ValueError):
        convert_affine(np.zeros((3, 3)), b, b, source="M*x-b")


def test_magnetic_failure_and_slow_turn_are_excluded():
    pose = Attitude("synthetic", trace(), field_ut=50)
    for i in range(20):
        pose.feed(sample(i), mag(i))
    assert pose.mode == "9axis"
    pose.feed(sample(20), mag(20, mag_uT=[80, 0, 60]))
    assert pose.mode == "6axis"
    a = Interval(
        RAW, TRACE, tracking=dict(density=[0.00015] * 3, process_noise=[0.00008] * 3)
    )
    for i in range(17000):
        a.feed(row(i, us=100000 + i * 889), 4, confirmed_stationary=True)
    for i in range(17000, 17500):
        r = a.feed(row(i, us=100000 + i * 889, gz=1), 4)
    assert a.status()["runtime"]["updates"] == 0
    assert r["runtime"]["gyro_radps"][2] == pytest.approx(r["si"][5])
    assert r["runtime"]["confirmed"] is False


def test_same_instant_not_latest_or_another_revision():
    wire = bytes.fromhex(DATA["pairs"][0])
    x = ImuEvidence.decode_v3(bytes.fromhex(DATA["v3"][0]))
    r = Interval(RAW, TRACE).feed(x, 4, pair=IMU.decode_paired(wire))
    assert r["device_snapshot"]["corrected_si"] == r["corrected_si"]
    for i, v in [
        (0, 10),
        (8, 99),
        (44, 9),
        (68, 99),
        (74, 3),
        (76, 2),
        (19, 63),
        (42, 224),
    ]:
        audit = Interval(RAW, TRACE)
        with pytest.raises(ValueError, match="pair|differ"):
            audit.feed(x, 4, pair=IMU.decode_paired(change(wire, i, v)))
        assert audit.status()["failure"]


def test_paths_require_same_generation_and_capabilities():
    from types import SimpleNamespace

    from xense.taccap.imu_evidence import describe_stream

    diag = dict(session=123, generation=4, version=1, flags=1)
    guard = SimpleNamespace(
        **diag, source=1, mag_fifo=0, config_fault=0, edge_faults=0, mag_ambiguous=0
    )
    mag = SimpleNamespace(**diag, path=1)
    caps = IMU.decode_capabilities(bytes.fromhex(DATA["capabilities"]["master"]))
    assert describe_stream(caps, TRACE, guard, mag)["capture"] == 1
    assert describe_stream(None, TRACE, guard, mag)["features"] is None
    guard.source = 0
    with pytest.raises(ValueError, match="conflicts"):
        describe_stream(caps, TRACE, guard, mag)
    mag.generation = 3
    with pytest.raises(ValueError, match="unrelated"):
        describe_stream(caps, TRACE, guard, mag)


def test_backup_schema_and_profile_binding(tmp_path):
    from xense.taccap.imu_calibration import (
        _digest,
        export_calibration,
        import_calibration,
    )

    state = State.decode(RAW)
    path = tmp_path / "backup.json"
    export_calibration(state, path)
    assert import_calibration(state, path, trace=TRACE) == state.saved
    data = path.read_text()
    path.write_text(data.replace('"schema": 1', '"schema": 1, "schema": 1'))
    with pytest.raises(ValueError, match="duplicate"):
        import_calibration(state, path)
    for key, value in [
        ("bogus", 1),
        ("role", True),
        ("uid", "00" * 12),
        ("revision", -1),
        ("saved", {}),
    ]:
        doc = json.loads(data)
        doc["payload"][key] = value
        doc["sha256"] = _digest(doc["payload"])
        path.write_text(json.dumps(doc))
        with pytest.raises(ValueError):
            import_calibration(state, path)
    doc = json.loads(data)
    doc["payload"]["saved"]["model"]["gyro_fs"] = 1
    doc["sha256"] = _digest(doc["payload"])
    path.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="profile"):
        import_calibration(state, path, trace=TRACE)


@pytest.mark.parametrize(
    ("profile", "features"),
    [
        ("legacy", [0x007F, 0x007F]),
        ("release", [0x037F, 0x037F]),
        ("dev", [0x0F7F, 0x1F7F]),
        ("private", [0x0F7F, 0x3F7F]),
    ],
)
def test_firmware_wire_profiles(tmp_path, profile, features):
    script = Path(__file__).resolve().parents[2] / "scripts/imu_trace/check_evidence.py"
    check = runpy.run_path(str(script))["check"]
    legacy = profile == "legacy"
    caps = DATA["capabilities"] if legacy else DATA["firmware"][profile]
    pairs = DATA["pairs" if legacy else "base_pairs"]
    lines = []
    for role, mask in zip(("master", "slave"), features, strict=True):
        assert IMU.decode_capabilities(bytes.fromhex(caps[role])).features == mask
        lines.extend([f"IMU paired fixture {role.upper()}", caps[role], *pairs])
    for reason, payload in enumerate(pairs):
        pair = IMU.decode_paired(bytes.fromhex(payload))
        assert pair.reason == reason
        assert pair.raw[:3] == ([0, 0, 4096] if legacy else [-4096, 0, 0])
    log = tmp_path / "host.log"
    log.write_text("\n".join(lines))
    assert check(log) == check(log, profile) == profile
    other = "release" if profile != "release" else "dev"
    with pytest.raises(ValueError, match="capabilities"):
        check(log, other)
    for index, wrong in [
        (0, "missing"),
        (1, DATA["firmware"][other]["master"]),
        (2, lines[2][:-2] + "ff"),
        (10, "ff" + lines[10][2:]),
        (-1, ""),
    ]:
        damaged = lines.copy()
        damaged[index] = wrong
        log.write_text("\n".join(damaged))
        with pytest.raises(ValueError):
            check(log)
