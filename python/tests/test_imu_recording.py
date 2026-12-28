"""Offline tests. No serial devices, cameras or host clock changes."""

import csv
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from xense.taccap import NativeImuTrace
from xense.taccap import imu_recording as rec

SID = 2**63 + 7
MONO = 2**49
UTC = 1_800_000_000_000_000_000


def probes(us):
    mid = MONO + us * 1000 + round(us * 0.01)
    return [[mid - 30000, mid + 30000, us, SID], [mid - 20000, mid + 8000000, us, SID]]


def test_map():
    assert NativeImuTrace
    clock = rec.ClockMap([probes(t) for t in (1, 500001, 1000001)], SID)
    assert clock(100001) == MONO + 100002000
    assert clock.report["ppm"] == pytest.approx(10)
    assert clock.report["rejected"] == 3
    with pytest.raises(ValueError):
        clock(0)
    with pytest.raises(ValueError):
        rec.ClockMap([probes(0), probes(500000), probes(999999)], SID + 1)
    with pytest.raises(ValueError):
        rec.utc_offset([[0, UTC, 20], [20, UTC + 50000000, 40]])


def make_run(root):
    c = dict(
        host_clock=[[MONO, UTC, 20], [MONO + 100000000, UTC + 100000000, 30]],
        counts={},
        divisor=1,
        imu_format=3,
        firmware_commit="f" * 40,
        sdk_commit="a" * 40,
    )
    for i, role in enumerate(("master", "slave"), 1):
        with rec.ImuWriter(root / f"raw_{role}.csv") as writer:
            for k in range(4):
                writer(
                    SimpleNamespace(
                        seq=(65534 + k) % 65536,
                        mcu_timestamp_us=1000 + 889 * k,
                        host_time=0.001,
                        boot_session_id=SID,
                        valid_flag=11,
                        timestamp_is_64bit=True,
                        timestamp_valid=True,
                        timestamp_discontinuity=False,
                        accel_mps2=(0, 0, 9.80665),
                        gyro_radps=(0, 0, 0),
                        accel_raw=(0, 0, 4096),
                        gyro_raw=(0, 0, 0),
                        accel_fs=2,
                        gyro_fs=3,
                        saturation_mask=0,
                        temperature_c=26.5,
                    )
                )
        c["counts"][role] = writer.count
        status = dict(
            generation=4,
            session=SID,
            ready=True,
            sealed=True,
            fault=False,
            divisor=1,
            queue_drops=0,
            valid_records=4,
            published=4,
            first_us=1000,
            last_us=3667,
            first_seq=65534,
            last_seq=1,
            fifo_overflows=0,
            read_errors=0,
        )
        trace = dict(
            version=1,
            role=i,
            generation=4,
            session=SID,
            build_id="f" * 40,
            accel_cfg=5,
            gyro_cfg=7,
            accel_div=0,
            gyro_div=0,
            spi_errors=0,
            fifo_restarts=0,
            event_overflows=0,
            reinit_count=0,
            drdy_events=4,
            period_q8=227584,
            queue_capacity=512,
            queue_high_water=4,
            drdy_late=0,
            drdy_missed=0,
            clock_bounds=0,
            calibration_valid=1,
            clock_locked=1,
            config_valid=1,
            odr_align=1,
            queue_pending=0,
        )
        c[role] = dict(
            start=status.copy(),
            finish=status,
            trace=trace,
            sn=role,
            camera_serial="camera-" + role,
            pre=probes(10),
            during=[probes(2300)],
            post=probes(5000),
            callback_errors=[],
        )
        (root / f"frames_{role}.csv").write_text(
            f"seq,mono_ns,deque_ns,bytes,flags,error\n0,{MONO + 1100000},0,100,73729,0\n1,{MONO + 3500000},0,100,73729,0\n"
        )
    return c


def test_profile_archive_and_reject_mismatched_readback(tmp_path):
    c = make_run(tmp_path)
    p = dict(accel_g=8, gyro_dps=2000, accel_dlpf=0, gyro_dlpf=0)
    c["imu_profile"] = dict(p, gyro_dlpf=-1)
    for role in ("master", "slave"):
        for key in ("initial_profile", "final_profile"):
            c[role][key] = dict(
                profile=p.copy(),
                generation=4,
                session=SID,
                divisor=1,
                sample_us=3667,
                mag_us=932,
                mag_valid=True,
                mag_status=1,
                mag_raw=[32000, -32000, 0],
                mag_uT=[4800, -4800, 0],
            )
    output = tmp_path / "export"
    rec.export_wrist(tmp_path, output, c)
    m = json.loads((output / "metadata.json").read_text())
    assert m["imu"]["slave"]["effective_profile"] == p
    c["slave"]["final_profile"]["mag_raw"][0] = 32768
    with pytest.raises(ValueError, match="snapshot"):
        rec.export_wrist(tmp_path, tmp_path / "bad-mag", c)
    c["slave"]["final_profile"]["mag_raw"][0] = 32000
    c["master"]["final_profile"]["profile"]["gyro_dlpf"] = 2
    with pytest.raises(ValueError, match="snapshot"):
        rec.export_wrist(tmp_path, tmp_path / "wrong", c)


def test_export(tmp_path):
    c = make_run(tmp_path)
    output = tmp_path / "derived"
    rec.export_wrist(tmp_path, output, c)
    rows = list(csv.reader((output / "imu_master.csv").open()))
    assert rows[0] == ["time_ns", "ax", "ay", "az", "gx", "gy", "gz"]
    assert len(rows) == 5 and int(rows[1][0]) == UTC + 1000010
    assert json.loads((output / "quality.json").read_text())["slave"]["rows"] == 4
    assert not (output / "imu_umi_left.csv").exists()
    assert (output / "SHA256SUMS").exists()
    with pytest.raises(FileExistsError):
        rec.export_wrist(tmp_path, output, c)


def test_export_accepts_skipped_grid_tick_and_rejects_beyond_fault_bound(tmp_path):
    c = make_run(tmp_path)
    p = tmp_path / "raw_master.csv"
    template = list(csv.reader(p.open()))
    header = template[0]
    body = template[1]
    n = 50
    us = 1000
    grid_rows = []
    for k in range(n):
        if k:
            # One skipped grid tick at index 25 (~2 nominal periods).
            us += (1778 if k == 25 else (888 if (k - 1) % 9 < 4 else 889))
        row = list(body)
        row[header.index("seq")] = str((65534 + k) % 65536)
        row[header.index("mcu_us")] = str(us)
        row[header.index("sample_index")] = str(k)
        grid_rows.append(row)
    with p.open("w") as f:
        w = csv.writer(f)
        w.writerows([header, *grid_rows])
    for key, value in (
        ("first_us", 1000),
        ("last_us", us),
        ("first_seq", 65534),
        ("last_seq", (65534 + n - 1) % 65536),
        ("valid_records", n),
        ("published", n),
    ):
        c["master"]["finish"][key] = value
    c["master"]["trace"]["drdy_events"] = n
    c["counts"]["master"] = n
    c["master"]["start"].update(first_us=1000, last_us=us, valid_records=n, published=n)
    c["master"]["during"] = [probes(100000)]
    c["master"]["post"] = probes(300000)
    rec.export_wrist(tmp_path, tmp_path / "skip", c)
    # 2101 us exceeds the 2.1 nominal period limit at divisor 1.
    bad_rows = [list(r) for r in grid_rows]
    bad_rows[25][header.index("mcu_us")] = str(int(grid_rows[24][header.index("mcu_us")]) + 2101)
    for i in range(25, n):
        bad_rows[i][header.index("mcu_us")] = str(
            int(bad_rows[i][header.index("mcu_us")]) + 323
        )
    c["master"]["finish"]["last_us"] = int(bad_rows[-1][header.index("mcu_us")])
    with p.open("w") as f:
        w = csv.writer(f)
        w.writerows([header, *bad_rows])
    with pytest.raises(ValueError, match="Time discontinuity"):
        rec.export_wrist(tmp_path, tmp_path / "bad", c)


@pytest.mark.parametrize(
    "bad",
    [
        "count",
        "drop",
        "session",
        "seq",
        "range",
        "time",
        "video",
        "utc",
        "config",
        "callback",
        "build",
        "saturation",
    ],
)
def test_reject(tmp_path, bad):
    c = make_run(tmp_path)
    s = c["slave"]
    if bad == "count":
        s["finish"]["published"] += 1
    if bad == "drop":
        s["finish"]["queue_drops"] = 1
    if bad == "session":
        s["trace"]["session"] += 1
    if bad == "config":
        s["trace"]["gyro_cfg"] = 5
    if bad == "callback":
        s["callback_errors"].append("write")
    if bad == "build":
        s["trace"]["build_id"] = "e" * 40
    if bad == "utc":
        c["host_clock"][1][1] += 100000000
    if bad == "video":
        p = tmp_path / "frames_slave.csv"
        p.write_text(p.read_text().replace(str(MONO + 3500000), str(MONO + 7000000)))
    if bad in ("seq", "range", "time", "saturation"):
        p = tmp_path / "raw_slave.csv"
        rows = list(csv.reader(p.open()))
        field = {
            "seq": "seq",
            "range": "gyro_fs",
            "time": "mcu_us",
            "saturation": "saturation_mask",
        }[bad]
        rows[2][rows[0].index(field)] = "1"
        with p.open("w") as f:
            csv.writer(f).writerows(rows)
    with pytest.raises(ValueError):
        rec.export_wrist(tmp_path, tmp_path / "out", c)
    assert not (tmp_path / "out").exists()


def bindings():
    transform = [[1, 0, 0, 0.02], [0, 1, 0, 0], [0, 0, 1, 0.1], [0, 0, 0, 1]]
    return {
        r: dict(side=s, serial=r, camera_serial="camera-" + r, T_cam_imu=transform)
        for r, s in (("master", "right"), ("slave", "left"))
    }


def test_bound_wrist_export(tmp_path):
    c = make_run(tmp_path)
    binding = bindings()
    transform = binding["master"]["T_cam_imu"]
    dst = tmp_path / "customer"
    with pytest.raises(ValueError):
        rec.export_wrist(tmp_path, dst, c, bindings=binding)
    rec.export_wrist(
        tmp_path, dst, c, bindings=binding, world_anchor_mono_ns=MONO + 2_000_000
    )
    meta = json.loads((dst / "metadata.json").read_text())
    assert meta["world_anchor"]["time_ns"] == UTC + 2_000_000
    assert meta["imu"]["umi_left"]["serial"] == "slave"
    assert (dst / "imu_umi_left.csv").exists() and (dst / "imu_umi_right.csv").exists()
    assert meta["imu"]["umi_right"]["T_cam_imu"] == transform
    transform[0][0] = -1
    with pytest.raises(ValueError):
        rec.export_wrist(
            tmp_path,
            tmp_path / "other",
            c,
            bindings=binding,
            world_anchor_mono_ns=MONO + 2_000_000,
        )


@pytest.mark.parametrize(
    "kwargs",
    [
        dict(world_anchor_mono_ns=UTC + 2_000_000),
        dict(world_anchor_mono_ns=-1),
        dict(world_anchor_mono_ns=True),
        dict(world_anchor_mono_ns=float(MONO)),
        dict(world_anchor_mono_ns=MONO // 1000),
        dict(world_anchor_mono_ns=MONO - 1),
        dict(world_anchor_mono_ns=MONO + 100_000_001),
        dict(world_anchor_utc_ns=MONO + 2_000_000),
        dict(world_anchor_utc_ns=UTC // 1_000_000),
        dict(world_anchor_utc_ns=2**63),
        dict(world_anchor_utc_ns=UTC, world_anchor_mono_ns=MONO),
    ],
)
def test_wrong_anchor_domain_or_recording_never_published(tmp_path, kwargs):
    c = make_run(tmp_path)
    dst = tmp_path / "invalid"
    with pytest.raises(ValueError, match="anchor"):
        rec.export_wrist(tmp_path, dst, c, bindings=bindings(), **kwargs)
    assert not dst.exists()


def test_same_event_two_domains_no_double_offset(tmp_path):
    c = make_run(tmp_path)
    c["host_raw_clock"] = [[MONO, 42, 100], [MONO + 100_000_000, 100_000_042, 100]]
    (tmp_path / "capture.json").write_text(json.dumps(c))
    # A real event can precede video frame 0. Preserve the exact integer ns.
    delta = 1_050_003
    for domain, base in (("mono", MONO), ("utc", UTC)):
        dst = tmp_path / domain
        rec.reexport_wrist(
            tmp_path,
            dst,
            bindings=bindings(),
            **{f"world_anchor_{domain}_ns": base + delta},
        )
        m = json.loads((dst / "metadata.json").read_text())
        assert m["scope"] == "wrists_only"
        assert m["world_anchor"] == {"time_ns": UTC + delta}
        assert m["anchor_clock"]["input_ns"] == base + delta
        assert m["anchor_clock"]["mono_ns"] == MONO + delta
        assert m["host_clock"]["offset_ns"] == m["host_offset_ns"] == UTC - MONO
        assert m["host_clock"]["accepted"] == 2
        for label, role in (("umi_left", "slave"), ("umi_right", "master")):
            item = m["imu"][label]
            assert item["role"] == role
            assert item["video_timestamps"] == f"video_{label}_timestamps.csv"
            with (dst / item["video_timestamps"]).open() as frames:
                assert int(next(csv.DictReader(frames))["time_ns"]) == UTC + 1_100_000
            with (dst / item["file"]).open() as samples:
                reader = csv.DictReader(samples)
                assert reader.fieldnames == ["time_ns", *rec.AXES]
                assert int(next(reader)["time_ns"]) == UTC + 1_000_010
    for p in (tmp_path / "mono").glob("*.csv"):
        assert p.read_bytes() == (tmp_path / "utc" / p.name).read_bytes()
    with pytest.raises(ValueError, match="diagnosis only"):
        rec.reexport_wrist(
            tmp_path, tmp_path / "bad", verify_shared_rate=True, world_anchor_utc_ns=UTC
        )


@pytest.mark.parametrize("fault", ["late", "early", "gap", "wide", "wrong_epoch"])
def test_bound_export_requires_trusted_host_coverage(tmp_path, fault):
    c = make_run(tmp_path)
    probes = c["host_clock"]
    if fault == "late":
        probes[0] = [MONO + 1_100_000, UTC + 1_100_000, 10]
    if fault == "early":
        probes[-1] = [MONO + 3_600_000, UTC + 3_600_000, 10]
    if fault == "gap":
        probes[-1] = [MONO + 16_000_000_000, UTC + 16_000_000_000, 10]
    if fault == "wide":
        probes.insert(1, [MONO + 2_500_000, UTC + 2_500_000, 10])
        probes[-1][2] = 1_000_001
    if fault == "wrong_epoch":
        for p in probes:
            p[0] += 10**9
    with pytest.raises(ValueError, match="UTC|anchor"):
        rec.export_wrist(
            tmp_path,
            tmp_path / "bad",
            c,
            bindings=bindings(),
            world_anchor_mono_ns=MONO + 2_000_000,
        )
    assert not (tmp_path / "bad").exists()


@pytest.mark.parametrize(
    "fault", ["side", "serial", "camera_serial", "matrix", "missing"]
)
def test_bound_export_validates_both_bindings(tmp_path, fault):
    c = make_run(tmp_path)
    b = bindings()
    if fault == "matrix":
        b["slave"]["T_cam_imu"][1][1] = True
    elif fault == "missing":
        del b["slave"]["camera_serial"]
    else:
        b["master"][fault] = b["slave"][fault]
    with pytest.raises(ValueError):
        rec.export_wrist(
            tmp_path,
            tmp_path / "bad",
            c,
            bindings=b,
            world_anchor_mono_ns=MONO + 2_000_000,
        )
    assert not (tmp_path / "bad").exists()


def test_customer_replay_compares_archived_capture_and_raw_files(tmp_path):
    cap = make_run(tmp_path)
    rec.export_wrist(tmp_path, tmp_path / "derived", cap)
    dst = tmp_path / "out"

    def publish():
        rec.export_wrist(
            tmp_path, dst, cap, bindings=bindings(), world_anchor_utc_ns=UTC + 2_000_003
        )

    cap["host_clock"][1][1] += 1
    with pytest.raises(ValueError, match="original bench"):
        publish()
    cap["host_clock"][1][1] -= 1
    raw = tmp_path / "raw_slave.csv"
    raw.write_bytes(raw.read_bytes().replace(b"26.5", b"26.6"))
    with pytest.raises(ValueError, match="raw_sha256"):
        publish()
    assert not dst.exists() and not list(tmp_path.glob(".imu-*"))
    (tmp_path / "derived/quality.json").write_text("{}")
    with pytest.raises(ValueError, match="bench checksum"):
        publish()


def test_customer_checks_image_manifest_without_cli(tmp_path):
    cap = make_run(tmp_path)
    cap["images"] = True
    for role in ("master", "slave"):
        images = tmp_path / f"images_{role}"
        images.mkdir()
        for seq in (0, 1):
            (images / f"{seq}.jpg").write_bytes(b"\xff\xd8" + bytes(98))
        rec.audit_images(tmp_path, role, create=True)
    kw = dict(bindings=bindings(), world_anchor_utc_ns=UTC + 2_000_000)
    q = rec.export_wrist(tmp_path, tmp_path / "ok", cap, **kw)
    assert q["slave"]["images_sha256"] == rec._sha(tmp_path / "images_slave.sha256")
    (tmp_path / "images_slave/1.jpg").write_bytes(b"\xff\xd8" + bytes(97) + b"x")
    with pytest.raises(ValueError, match="Image checksum"):
        rec.export_wrist(tmp_path, tmp_path / "bad", cap, **kw)
    assert not (tmp_path / "bad").exists()


def test_customer_rejects_invalid_temperature_and_new_control_miss(tmp_path):
    cap = make_run(tmp_path)
    kw = dict(bindings=bindings(), world_anchor_mono_ns=MONO + 2_000_000)
    cap["slave"]["control_before"] = {"deadline_miss_count": 3}
    cap["slave"]["control_after"] = {"deadline_miss_count": 4}
    with pytest.raises(ValueError, match="control"):
        rec.export_wrist(tmp_path, tmp_path / "bad", cap, **kw)
    cap["slave"]["control_after"]["deadline_miss_count"] = 3
    raw = tmp_path / "raw_master.csv"
    raw.write_bytes(raw.read_bytes().replace(b"26.5", b"nan"))
    with pytest.raises(ValueError, match="temperature"):
        rec.export_wrist(tmp_path, tmp_path / "bad", cap, **kw)
    assert not (tmp_path / "bad").exists()


def test_customer_cli_is_offline_and_requires_complete_inputs(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[2] / "scripts/imu_trace")
    )
    import capture

    c = make_run(tmp_path)
    c.update(images=False, seconds=0.002)
    c["slave"]["control_before"] = c["slave"]["control_after"] = {
        "deadline_miss_count": 0
    }
    (tmp_path / "capture.json").write_text(json.dumps(c))
    path = tmp_path / "bindings.json"
    path.write_text(json.dumps(bindings()))
    dst = tmp_path / "cli"
    base = ["capture.py", "--output", str(dst), "--bindings", str(path)]
    replay = ["--replay", str(tmp_path)]
    utc = ["--world-anchor-utc-ns", str(UTC + 2_000_001)]
    mono = ["--world-anchor-mono-ns", str(MONO + 2_000_001)]
    for args in (
        utc,
        replay,
        replay + utc + mono,
        replay + utc + ["--verify-shared-rate"],
    ):
        monkeypatch.setattr(sys, "argv", base + args)
        with pytest.raises(SystemExit) as err:
            capture.main()
        assert err.value.code == 2 and not dst.exists()
    monkeypatch.setattr(sys, "argv", base + replay + utc)
    capture.main()
    assert (
        json.loads((dst / "metadata.json").read_text())["world_anchor"]["time_ns"]
        == UTC + 2_000_001
    )


def test_writer_failure_visible(tmp_path):
    with pytest.raises(RuntimeError, match="write incomplete"):
        with rec.ImuWriter(tmp_path / "broken.csv") as writer:
            writer(object())


def test_time_quality_and_overflow(tmp_path):
    c = make_run(tmp_path)
    c["master"]["exchange"] = dict(records_dropped=0, malformed=0, nacks=0, timeouts=0)
    c["slave"]["exchange"] = dict(imu_dropped=0, malformed=0, nacks=0, timeouts=0)
    c["slave"]["trace"]["drdy_missed"] = 1
    quality = rec.export_wrist(tmp_path, tmp_path / "out", c)
    assert quality["slave"]["timing_warnings"] == {"drdy_missed": 1}
    c["slave"]["trace"]["event_overflows"] = 1
    with pytest.raises(ValueError, match="restart"):
        rec.export_wrist(tmp_path, tmp_path / "bad", c)


def test_master_capture_matches_sealed_fifo_and_per_device_build(tmp_path):
    c = make_run(tmp_path)
    c["require_tim1"] = True
    c["slave_commit"] = "b" * 40
    master = c["master"]
    master["finish"]["warmup"] = 1
    master["trace"].update(model_records=0, drdy_events=5)
    with pytest.raises(ValueError, match="hardware capture"):
        rec.export_wrist(tmp_path, tmp_path / "missing", c)
    hw = master["capture_trace"] = dict(
        version=1,
        source=1,
        generation=4,
        session=SID,
        flags=3,
        arms=1,
        edges=6,
        paired=5,
        peak_pending=2,
        max_age_us=1600,
        overcaptures=0,
        dma_errors=0,
        overruns=0,
        time_errors=0,
        pair_errors=0,
    )
    with pytest.raises(ValueError, match="configuration"):
        rec.export_wrist(tmp_path, tmp_path / "wrong-build", c)
    c["slave"]["trace"]["build_id"] = c["slave_commit"]
    report = rec.export_wrist(tmp_path, tmp_path / "ok", c)
    assert report["master"]["capture_trace"] == hw
    meta = json.loads((tmp_path / "ok" / "metadata.json").read_text())
    assert meta["imu"]["slave"]["firmware_commit"] == "b" * 40
    assert meta["imu"]["master"]["time_source"] == "TIM1_CH1"
    master["trace"]["drdy_missed"] = 1
    with pytest.raises(ValueError, match="hardware capture"):
        rec.export_wrist(tmp_path, tmp_path / "edge", c)
    master["trace"]["drdy_missed"] = 0
    for key, bad in [
        ("source", 0),
        ("paired", 4),
        ("edges", 4),
        ("flags", 1),
        ("session", SID + 1),
        ("generation", 5),
        ("dma_errors", 1),
        ("overcaptures", 1),
        ("overruns", 1),
        ("time_errors", 1),
        ("pair_errors", 1),
        ("arms", 2),
    ]:
        saved = hw[key]
        hw[key] = bad
        with pytest.raises(ValueError, match="hardware capture"):
            rec.export_wrist(tmp_path, tmp_path / key, c)
        hw[key] = saved


def test_hardware_pairing_above_published_grid_frames(tmp_path):
    c = make_run(tmp_path)
    master = c["master"]
    master["finish"]["warmup"] = 1
    master["trace"].update(model_records=0, drdy_events=6)
    master["capture_trace"] = dict(
        version=1,
        source=1,
        generation=4,
        session=SID,
        flags=3,
        arms=1,
        edges=7,
        paired=6,
        peak_pending=2,
        max_age_us=1600,
        overcaptures=0,
        dma_errors=0,
        overruns=0,
        time_errors=0,
        pair_errors=0,
    )
    # valid_records=4 + warmup=1 <= paired=6: one raw record was skipped by
    # the grid selector when the chip ran fast.
    rec._verify_hardware(master)
    master["capture_trace"]["paired"] = 4
    master["trace"]["drdy_events"] = 4
    with pytest.raises(ValueError, match="hardware capture"):
        rec._verify_hardware(master)


def test_pair_evidence_and_partial_readback(tmp_path):
    info = {"finish": {"session": SID, "generation": 4, "divisor": 1}}
    with pytest.raises(ValueError, match="pair trace"):
        rec._verify_pairing(info)
    pairs = info["pair_trace"] = dict(
        version=1,
        session=SID,
        generation=4,
        flags=3,
        first_error=0,
        waits=2,
        recovered=2,
        gap_slots=0,
        max_dt_us=905,
        early=0,
        late=0,
        after_count=0,
        extra=0,
        missing=0,
        stalled=0,
    )
    rec._verify_pairing(info)
    for key in pairs:
        pairs[key] += 1 if key != "max_dt_us" else 1000
        with pytest.raises(ValueError, match="pair trace"):
            rec._verify_pairing(info)
        pairs[key] -= 1 if key != "max_dt_us" else 1000
    path = tmp_path / "raw_master.csv"
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rec.HEADER)
        writer.writeheader()
        us = 0
        for i, dt in enumerate((0, 882, 883, 4412, 5296, 2648, 883, 882)):
            us += dt
            writer.writerow({"seq": (65534 + i) % 65536, "mcu_us": us})
    result = rec.inspect_partial(path)
    assert result["diagnostic_only"] and result["rows"] == 8
    assert not result["seq_errors"] and result["time_errors"] == 3
    assert result["estimated_empty_slots"] == 11 and result["max_dt_us"] == 5296
    assert not (tmp_path / "derived").exists()


def test_clock_residual():
    groups = [probes(t) for t in (0, 500000, 1000000)]
    for sample in groups[1]:
        sample[0] += 2_000_000
        sample[1] += 2_000_000
    with pytest.raises(ValueError, match="residual"):
        rec.ClockMap(groups, SID)


def test_stationary_profile_is_explicit(tmp_path):
    c = make_run(tmp_path)
    c["stationary"] = True
    path = tmp_path / "raw_master.csv"
    rows = list(csv.reader(path.open()))
    for row in rows[1:]:
        row[rows[0].index("raw_az")] = "0"
        row[rows[0].index("az")] = "0"
    with path.open("w") as f:
        csv.writer(f).writerows(rows)
    with pytest.raises(ValueError, match="gravity"):
        rec.export_wrist(tmp_path, tmp_path / "bad", c)
    assert not (tmp_path / "bad").exists()


def clock_groups(times, shifts=(), half_rtt=30_000):
    groups = []
    for i, us in enumerate(times):
        # A high absolute epoch exposes rounding errors from float timestamps.
        mid = 2**61 + 17 + us * 1000 + (shifts[i] if shifts else 0)
        groups.append([[mid - half_rtt, mid + half_rtt, us, SID]])
    return groups


def test_long_clock_drift_and_exact_knot_times():
    # 90 min with continuously changing rate, crossing the 32-bit us wrap.
    times = [2**32 - 1 + i * 10_000_000 for i in range(541)]
    groups = clock_groups(times, [i * i * 540 for i in range(len(times))])
    clock = rec.ClockMap(groups, SID)
    assert clock.report["residual_max_ns"] == 1080
    assert clock.report["used"] == 541
    assert clock.report["segment_ppm_max"] > clock.report["segment_ppm_min"]
    for i, t in enumerate(times):
        assert clock(t) == groups[i][0][0] + 30_000
        if i:
            assert clock(t - 1) < clock(t)
        if i < len(times) - 1:
            assert clock(t) < clock(t + 1)
            assert clock(t + 5_000_000) == (clock(t) + clock(times[i + 1])) // 2
    with pytest.raises(ValueError, match="outside"):
        clock(times[-1] + 1)


@pytest.mark.parametrize("jump", [-1_100_000, 1_100_000])
def test_sustained_step_at_every_boundary(jump):
    times = [i * 10_000_000 for i in range(12)]
    for j in range(1, len(times)):
        # Simple interpolation through the other anchors sees only half the step.
        with pytest.raises(ValueError, match="residual|step"):
            rec.ClockMap(clock_groups(times, [0] * j + [jump] * (len(times) - j)), SID)


def test_uncertain_boundary_and_bad_probes():
    times = [i * 10_000_000 for i in range(10)]
    # Leave-one-out and one-sided estimates both stay below the limit.
    with pytest.raises(ValueError, match="step"):
        rec.ClockMap(clock_groups(times, [0] * 5 + [800_000] * 5, 150_000), SID)
    with pytest.raises(ValueError, match="gap"):
        rec.ClockMap(clock_groups(times[:2] + times[3:]), SID)
    groups = clock_groups(times)
    groups[2][0][1] += 6_000_000
    with pytest.raises(ValueError, match="gap"):
        rec.ClockMap(groups, SID)
    groups = clock_groups(times)
    groups[3][0][2] = times[2]
    with pytest.raises(ValueError, match="reset"):
        rec.ClockMap(groups, SID)
    groups = clock_groups(times)
    groups[2][0][0] = float(groups[2][0][0])
    with pytest.raises(ValueError, match="probe"):
        rec.ClockMap(groups, SID)


def test_replay_is_repeatable_and_preserves_bad_inputs(tmp_path):
    c = make_run(tmp_path)
    record = tmp_path / "capture.json"
    original = json.dumps(c)
    record.write_text(original)
    a, b = tmp_path / "a", tmp_path / "b"
    q = rec.reexport_wrist(tmp_path, a)
    assert q["master"]["clock"]["method"] == "piecewise_linear"
    assert q["master"]["clock"]["residual_max_ns"] == 0
    assert (
        json.loads((a / "metadata.json").read_text())["sdk_commit"] == c["sdk_commit"]
    )
    with (a / "clock_master.csv").open() as f:
        anchors = list(csv.DictReader(f))
    assert [int(p["mcu_us"]) for p in anchors] == [10, 2300, 5000]
    assert all(int(p["rtt_ns"]) == 60_000 for p in anchors)
    assert rec.reexport_wrist(tmp_path, b) == q
    assert (a / "SHA256SUMS").read_bytes() == (b / "SHA256SUMS").read_bytes()
    assert record.read_text() == original
    with pytest.raises(FileExistsError):
        rec.reexport_wrist(tmp_path, a)
    c["slave"]["finish"]["sealed"] = False
    record.write_text(json.dumps(c))
    with pytest.raises(ValueError, match="Unsealed"):
        rec.reexport_wrist(tmp_path, tmp_path / "bad")
    assert not (tmp_path / "bad").exists()
    assert not list(tmp_path.glob(".imu-*"))
    assert (tmp_path / "raw_slave.csv").is_file()


def test_clock_rejects_resets_spikes_and_uncovered_samples(tmp_path):
    times = [i * 5_000_000 for i in range(10)]
    for index in (0, 4, -1):
        shifts = [0] * 10
        shifts[index] = 2_000_000
        with pytest.raises(ValueError, match="step|residual"):
            rec.ClockMap(clock_groups(times, shifts), SID)
    bad = clock_groups(times)
    bad[0][0][1] += 6_000_000
    with pytest.raises(ValueError, match="endpoint"):
        rec.ClockMap(bad, SID)
    bad = clock_groups(times)
    bad[4][0][1] += 6_000_000
    assert rec.ClockMap(bad, SID).report["dropped_groups"] == 1
    bad[4][0][3] += 1
    with pytest.raises(ValueError, match="session"):
        rec.ClockMap(bad, SID)
    with pytest.raises(ValueError, match="scale"):
        rec.ClockMap(clock_groups(times, [i * 50_000_000 for i in range(10)]), SID)
    with pytest.raises(ValueError, match="UTC"):
        rec.utc_offset([[10, UTC, 10], [8, UTC + 10, 10]])
    with pytest.raises(ValueError, match="UTC"):
        rec.utc_offset([[10, float(UTC), 10], [20, UTC + 10, 10]])
    c = make_run(tmp_path)
    c["user_stopped"] = True
    with pytest.raises(ValueError, match="Interrupted"):
        rec.export_wrist(tmp_path, tmp_path / "bad", c)
    c["user_stopped"] = False
    c["slave"]["post"] = probes(3500)
    with pytest.raises(ValueError, match="slave: Sample outside"):
        rec.export_wrist(tmp_path, tmp_path / "bad", c)
    assert not (tmp_path / "bad").exists()


def slew(rate=140, sid=SID, start=85):
    # Rate in ppm, time in seconds. No change to the system clock.
    def mono(t):
        return 2**61 + 17 + t * 1_000_000_000 + max(0, t - start) * rate * 1000

    groups = [
        [[mono(t) - 30_000, mono(t) + 30_000, t * 1_000_000, sid]]
        for t in range(0, 181, 10)
    ]
    raw = [[mono(t), 2**60 + t * 1_000_000_000, 400] for t in range(181)]
    return groups, raw, mono


@pytest.mark.parametrize("rate", [-490, -140, 140, 490])
def test_raw_mapping_tracks_slew_inside_probe_interval(rate):
    groups, raw, mono = slew(rate)
    with pytest.raises(ValueError, match="residual|step"):
        rec.ClockMap(groups, SID)
    clock = rec.ClockMap(groups, SID, host_raw_clock=raw)
    assert clock.report["directional_max_ns"] > 1_000_000
    assert clock.report["validation_basis"] == "monotonic_raw"
    assert clock.report["validated_directional_max_ns"] == 0
    assert clock.report["validated_step_with_margin_max_ns"] == 60_000
    for t in range(181):
        assert clock(t * 1_000_000) == mono(t)
    assert clock(85_500_000) == (mono(85) + mono(86)) // 2


def test_raw_rejects_bad_reference_and_device_steps():
    groups, raw, _ = slew()
    for bad in ([], raw[1:], raw[:-1], raw[:80] + raw[81:], raw[:30] + raw[29:]):
        with pytest.raises(ValueError, match="RAW"):
            rec.ClockMap(groups, SID, host_raw_clock=bad)
    for k, delta in ((1, 1_050_000), (0, -1_100_000), (2, 101_000), (1, 0.5)):
        bad = [r.copy() for r in raw]
        bad[90][k] += delta
        with pytest.raises(ValueError, match="RAW"):
            rec.ClockMap(groups, SID, host_raw_clock=bad)
    for sign in (-1, 1):
        for boundary in range(1, len(groups)):
            bad = [
                [[left, right, us + (sign * 1100 if i >= boundary else 0), sid]]
                for i, ((left, right, us, sid),) in enumerate(groups)
            ]
            with pytest.raises(ValueError, match="residual|step"):
                rec.ClockMap(bad, SID, host_raw_clock=raw)


def test_raw_replay_and_missing_reference(tmp_path):
    cap = make_run(tmp_path)
    cap["host_raw_required"] = True
    with pytest.raises(ValueError, match="RAW"):
        rec.export_wrist(tmp_path, tmp_path / "missing", cap)
    cap["host_raw_clock"] = [[MONO, 42, 100], [MONO + 100_000_000, 100_000_042, 100]]
    out = tmp_path / "raw"
    result = rec.export_wrist(tmp_path, out, cap)
    meta = json.loads((out / "metadata.json").read_text())
    assert meta["clock_mapping"] == "mcu_raw_monotonic"
    for role in ("master", "slave"):
        assert result[role]["clock"]["validation_detail"]["host_raw_count"] == 2
        with (out / f"clock_{role}.csv").open() as f:
            for p in csv.DictReader(f):
                assert int(p["mono_ns"]) - int(p["host_raw_ns"]) == MONO - 42
    with pytest.raises(ValueError, match="forbidden"):
        rec.export_wrist(tmp_path, tmp_path / "mixed", cap, verify_shared_rate=True)


def test_legacy_rate_diagnosis_requires_independent_witness(tmp_path):
    groups, _, mono = slew()
    peer = slew(145, SID + 1)[0]
    clock = rec.ClockMap(groups, SID, legacy_peer=(peer, SID + 1))
    assert clock.report["validation_basis"] == "legacy_peer_rate"
    assert clock.report["validated_directional_max_ns"] < 100_000
    assert clock.report["directional_max_ns"] > 1_000_000
    # Diagnosis never changes the piecewise MONOTONIC interpolation.
    assert clock(85_000_000) == (mono(80) + mono(90)) // 2
    for rate, start in [(0, 85), (-140, 85), (175, 85), (140, 105)]:
        with pytest.raises(ValueError):
            rec.ClockMap(
                groups, SID, legacy_peer=(slew(rate, SID + 1, start)[0], SID + 1)
            )
    with pytest.raises(ValueError, match="distinct"):
        rec.ClockMap(groups, SID, legacy_peer=(groups, SID))
    with pytest.raises(ValueError, match="diagnosis only"):
        rec.export_wrist(
            tmp_path,
            tmp_path / "bad",
            make_run(tmp_path),
            world_anchor_mono_ns=MONO,
            verify_shared_rate=True,
        )


@pytest.mark.parametrize("jump", [-1_100_000, 1_100_000])
def test_legacy_diagnosis_rejects_jump_even_with_shared_slew(jump):
    groups = slew()[0]
    for boundary in range(1, len(groups)):
        bad = [
            [[left + jump, right + jump, us, sid]] if i >= boundary else row
            for i, row in enumerate(groups)
            for left, right, us, sid in row
        ]
        for witness in (groups, bad):
            peer = [[[left, right, t, SID + 1]] for ((left, right, t, _),) in witness]
            with pytest.raises(ValueError):
                rec.ClockMap(bad, SID, legacy_peer=(peer, SID + 1))


def test_host_clock_sampling_when_available(monkeypatch):
    cap = {}
    monkeypatch.delattr(rec.time, "CLOCK_MONOTONIC_RAW", raising=False)
    rec.record_raw_clock(cap)
    assert not cap
    monkeypatch.setattr(rec.time, "CLOCK_MONOTONIC_RAW", 23, raising=False)
    monkeypatch.setattr(rec.time, "clock_gettime_ns", lambda i: 999 + i, raising=False)
    stamps = iter([101, 109])
    monkeypatch.setattr(rec.time, "monotonic_ns", lambda: next(stamps))
    rec.record_raw_clock(cap)
    assert cap == {"host_raw_required": True, "host_raw_clock": [[105, 1022, 8]]}


def test_strict_dual_capture_and_guard(tmp_path):
    c = make_run(tmp_path)
    c["strict_imu"] = True
    for role in ("master", "slave"):
        info = c[role]
        info["finish"]["warmup"] = 0
        info["trace"]["model_records"] = 0
        identity = dict(version=1, generation=4, session=SID, flags=3)
        info["capture_trace"] = dict(
            **identity,
            source=1,
            arms=1,
            edges=4,
            paired=4,
            peak_pending=1,
            max_age_us=800,
            overcaptures=0,
            dma_errors=0,
            overruns=0,
            time_errors=0,
            pair_errors=0,
        )
        info["pair_trace"] = dict(
            **identity,
            waits=1,
            recovered=1,
            first_error=0,
            gap_slots=0,
            max_dt_us=889,
            early=0,
            late=0,
            after_count=0,
            extra=0,
            missing=0,
            stalled=0,
        )
        info["guard_trace"] = dict(
            **identity,
            source=1,
            checks=17,
            sweeps=1,
            reserved=0,
            config_fault=0,
            edge_faults=0,
            fault_us=0,
            mag_fifo=0,
            mag_pending=1,
            mag_ambiguous=0,
        )
    q = rec.export_wrist(tmp_path, tmp_path / "ok", c)
    assert q["slave"]["guard_trace"]["checks"] == 17
    assert q["slave"]["capture_trace"]["paired"] == 4
    with pytest.raises(ValueError, match="transport_before"):
        rec.export_wrist(
            tmp_path,
            tmp_path / "customer",
            c,
            bindings=bindings(),
            world_anchor_mono_ns=MONO + 2_000_000,
        )
    for role in ("master", "slave"):
        info = c[role]
        for key in ("guard_trace", "pair_trace", "capture_trace"):
            old = info.pop(key)
            with pytest.raises(ValueError):
                rec._verify_segment(c, role)
            info[key] = old
        for key, bad in (
            ("flags", 1),
            ("source", 0),
            ("session", SID + 1),
            ("generation", 5),
            ("sweeps", 0),
            ("config_fault", 1),
            ("edge_faults", 1),
            ("fault_us", 1),
        ):
            g = info["guard_trace"]
            saved, g[key] = g[key], bad
            with pytest.raises(ValueError, match="guard"):
                rec._verify_segment(c, role)
            g[key] = saved
        g["mag_ambiguous"] = 1
        rec._verify_segment(c, role)
        with pytest.raises(ValueError, match="Ambiguous"):
            rec._verify_segment(dict(c, require_mag_history=True), role)
        g["mag_ambiguous"] = 0
        info["trace"]["clock_locked"] = 0
        with pytest.raises(ValueError, match="guard"):
            rec._verify_segment(c, role)
        info["trace"]["clock_locked"] = 1


def test_model_cannot_hide_unmatched_edge(tmp_path):
    c = make_run(tmp_path)
    slave = c["slave"]
    slave["trace"].update(model_records=3, drdy_events=4)
    slave["finish"]["warmup"] = 1
    with pytest.raises(ValueError, match="DRDY"):
        rec._verify_segment(c, "slave")
    slave["trace"]["drdy_events"] = 5
    rec._verify_segment(c, "slave")
    # Firmware 1.3.4.13 native grid can skip extra raw FIFO records when the
    # chip is fast: DRDY/raw pairing may exceed emitted frames + warmup.
    slave["trace"]["drdy_events"] = 6
    rec._verify_segment(c, "slave")
    slave["trace"]["drdy_missed"] = 1
    with pytest.raises(ValueError, match="DRDY"):
        rec._verify_segment(c, "slave")


def test_dual_frame_window_rejects_first_gap_and_short_tail(tmp_path):
    from xense.taccap import imu_recording as recorder

    raw = tmp_path / "frames.csv"
    start = 1000000000
    window = dict(start_ns=start, seconds=4)
    for i, (gap, n) in enumerate(((0, 120), (408035000, 120), (0, 118))):
        with raw.open("w") as f:
            f.write("seq,mono_ns,deque_ns,bytes,flags,error\n")
            for j in range(n):
                stamp = start + j * 33333333 + (gap if j else 0)
                f.write(f"{j + 35},{stamp},{stamp},124,73729,0\n")
        q = dict(first_ns=0, last_ns=6 * 10**9)
        target = tmp_path / f"frame-{i}"
        if i:
            with pytest.raises(ValueError, match="Video interval|window"):
                recorder._export_frames(raw, target, 0, q, window)
        else:
            recorder._export_frames(raw, target, 0, q, window)
            assert q["frame_max_gap_ns"] == 33333333


def test_live_rejects_dirty_start_before_seal():
    from xense.taccap import imu_recording as rec

    ids = dict(session=4, generation=9, flags=1)
    status = dict(
        ids, first_us=1000, divisor=1, read_errors=0, fifo_overflows=0, queue_drops=0
    )
    trace = dict(
        ids,
        config_valid=True,
        reinit_count=0,
        fifo_restarts=0,
        spi_errors=0,
        event_overflows=0,
        model_records=0,
        drdy_late=0,
        drdy_missed=0,
        clock_bounds=0,
    )
    pair = dict(
        ids,
        first_error=0,
        gap_slots=0,
        early=0,
        late=0,
        extra=0,
        missing=0,
        stalled=0,
        after_count=0,
    )
    capture = dict(
        ids,
        arms=1,
        source=1,
        overcaptures=0,
        dma_errors=0,
        overruns=0,
        time_errors=0,
        pair_errors=0,
    )
    frame = dict(
        trace=trace,
        status=status,
        pair_trace=pair,
        capture_trace=capture,
        guard_trace=dict(ids, edge_faults=0, config_fault=0),
    )
    rec.verify_live_imu(frame, status)
    for name, k, v in [
        ("status", "read_errors", 1),
        ("capture_trace", "arms", 2),
        ("trace", "reinit_count", 1),
        ("pair_trace", "gap_slots", 469),
    ]:
        with pytest.raises(ValueError):
            rec.verify_live_imu(
                dict(frame, **{name: dict(frame[name], **{k: v})}), status
            )


def _replay_host_reads(monkeypatch, *probes):
    ticks = iter(t for start, _, width in probes for t in (start, start + width))
    raw = iter(r for _, r, _ in probes)
    monkeypatch.setattr(rec.time, "CLOCK_MONOTONIC_RAW", 23, raising=False)
    monkeypatch.setattr(
        rec.time, "clock_gettime_ns", lambda _: next(raw), raising=False
    )
    monkeypatch.setattr(rec.time, "monotonic_ns", lambda: next(ticks))


def test_host_raw_retry_at_observed_width(monkeypatch):
    # 3 h bench, attempt 91480. The first two brackets are from capture.json.
    a = [459328241883098, 459317029301066, 2357]
    b = [459328342054447, 459317129521735, 110017]
    cap = {"host_raw_clock": [a]}
    t = b[0] + 65000
    good = [t, a[1] + (t - a[0]) - 2600, 1800]
    _replay_host_reads(
        monkeypatch, (b[0] - b[2] // 2, b[1], b[2]), (t - 900, good[1], 1800)
    )
    rec.record_raw_clock(cap)
    assert cap["host_raw_clock"] == [a, good]
    assert cap["host_raw_retries"] == [[1, *b]]


def test_raw_retry_budget_and_step(monkeypatch):
    cap = {}
    _replay_host_reads(
        monkeypatch, *[(i * 200000, i * 200000 + 60000, 100001) for i in range(3)]
    )
    with pytest.raises(ValueError, match="RAW"):
        rec.record_raw_clock(cap)
    assert cap["host_raw_clock"] == [] and len(cap["host_raw_retries"]) == 3
    for shift in (-100000001, 1000000):
        cap = {"host_raw_clock": [[MONO, MONO, 200]]}
        _replay_host_reads(
            monkeypatch, (MONO + 100000000, MONO + 100000000 + shift, 100)
        )
        with pytest.raises(ValueError, match="RAW"):
            rec.record_raw_clock(cap)


def test_raw_retry_replay_keeps_strict_limits(tmp_path):
    cap = make_run(tmp_path)
    a, b = [MONO, 42, 100], [MONO + 100_000_000, 100_000_042, 100000]
    cap["host_raw_clock"] = [a, b]
    first = [1, MONO + 99_600_000, 99_600_042, 110017]
    second = [1, MONO + 99_800_000, 99_800_042, 110000]
    cap["host_raw_retries"] = [first, second]
    result = rec.export_wrist(tmp_path, tmp_path / "retry", cap)
    for role in ("master", "slave"):
        detail = result[role]["clock"]["validation_detail"]
        assert detail["host_raw_retry_count"] == 2
        assert detail["host_raw_retry_max_ns"] == 110017
        assert (
            detail["host_raw_count"] == 2 and detail["host_raw_width_max_ns"] == 100000
        )
    for bad in (
        [first, second, second],
        [second, first],
        [[2, *first[1:]]],
        [[1, *first[1:3], 90000]],
        [[1, first[1], first[2] - 500000, first[3]]],
        [None],
    ):
        cap["host_raw_retries"] = bad
        with pytest.raises(ValueError, match="RAW"):
            rec.export_wrist(tmp_path, tmp_path / "invalid", cap)
    cap["host_raw_retries"] = [first]
    b[2] = 100001
    with pytest.raises(ValueError, match="RAW"):
        rec.export_wrist(tmp_path, tmp_path / "invalid", cap)


def _with_magnetic(root):
    cap = make_run(root)
    cap["require_mag_history"] = True
    for role in ("master", "slave"):
        info = cap[role]
        info["post"] = probes(40000)
        info["magnetic"] = dict(
            sealed=True,
            fault=False,
            session=SID,
            generation=4,
            divisor=1,
            mode=8,
            slv0_ctrl=129,
            delay_ctrl=128,
            observations=3,
            published=3,
            dor=0,
            hofl=0,
            bus_errors=0,
            incomplete=0,
            status=0,
            age_count=20,
            polls=24,
            age_over_20ms=0,
            poll_us=22000,
            latest_us=21000,
            max_age_us=10000,
        )
        with (root / f"mag_{role}.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(rec.MAG_HEADER)
            for i in range(3):
                w.writerow([SID, 4, i, 1000 + i * 10000, -32768, 32767, 7, 1])
    return cap


def test_mag_utc_replay_is_opt_in_and_preserves_raw(tmp_path):
    c = _with_magnetic(tmp_path)
    raw = tmp_path / "mag_master.csv"
    original = raw.read_bytes()
    rec.export_wrist(tmp_path, tmp_path / "original", c)
    assert not list((tmp_path / "original").glob("mag_*.csv"))
    (tmp_path / "capture.json").write_text(json.dumps(c))
    dst = tmp_path / "export"
    q = rec.reexport_wrist(tmp_path, dst, export_mag=True)
    for role in ("master", "slave"):
        assert (dst / f"imu_{role}.csv").read_bytes() == (
            tmp_path / "original" / f"imu_{role}.csv"
        ).read_bytes()
        f = dst / f"mag_{role}.csv"
        rows = list(csv.reader(f.read_text().splitlines()))
        assert rows[0] == ["time_ns", "mx", "my", "mz"]
        assert [int(r[0]) for r in rows[1:]] == [
            UTC + 1000010,
            UTC + 11000110,
            UTC + 21000210,
        ]
        assert all(
            [float(s) for s in r[1:]] == [-4915.2, 4915.05, 1.05] for r in rows[1:]
        )
        m = json.loads((dst / "metadata.json").read_text())["imu"][role]["magnetometer"]
        assert m["file"] == f.name and m["units"] == "uT" and m["compensated"] is False
        assert q[role]["magnetic"]["first_ns"] == q[role]["first_ns"]
        assert rec._sha(f) in (dst / "SHA256SUMS").read_text()
    assert raw.read_bytes() == original


def test_mag_utc_sides_and_anchor(tmp_path):
    c = _with_magnetic(tmp_path)
    dst = tmp_path / "bound"
    rec.export_wrist(
        tmp_path,
        dst,
        c,
        bindings=bindings(),
        world_anchor_utc_ns=UTC + 2000000,
        export_mag=True,
    )
    for side in ("left", "right"):
        assert (dst / f"mag_umi_{side}.csv").is_file()
    assert not (dst / "mag_master.csv").exists()


@pytest.mark.parametrize(
    "bad", ["absent", "stale", "clock", "host", "corrupt", "wrong_format"]
)
def test_mag_utc_is_atomic(tmp_path, bad):
    c = _with_magnetic(tmp_path)
    if bad == "absent":
        c["require_mag_history"] = False
    if bad == "stale":
        c["slave"]["magnetic"]["dor"] = 1
    if bad == "clock":
        c["slave"]["post"] = probes(5000)
    if bad == "host":
        c["host_clock"][-1] = [MONO + 5000000, UTC + 5000000, 30]
    if bad == "corrupt":
        path = tmp_path / "mag_slave.csv"
        path.write_text(path.read_text().replace(",11000,", ",1000,"))
    dst = tmp_path / "bad"
    with pytest.raises(ValueError):
        rec.export_wrist(
            tmp_path, dst, c, export_mag=1 if bad == "wrong_format" else True
        )
    assert not dst.exists()


def test_mag_utc_bench_replay_checks_original_counts(tmp_path):
    c = _with_magnetic(tmp_path)
    rec.export_wrist(tmp_path, tmp_path / "derived", c)
    path = tmp_path / "mag_slave.csv"
    path.write_text(path.read_text().replace(",32767,", ",32766,"))
    dst = tmp_path / "changed"
    with pytest.raises(ValueError, match="Original magnetic checksum mismatch"):
        rec.export_wrist(tmp_path, dst, c, export_mag=True)
    assert not dst.exists()


@pytest.mark.parametrize(
    "rtts, calls",
    [
        ([350, 390, 380], 1),
        ([1019, 1798, 1614, 502, 337, 425], 2),
        ([1682, 1150, 863, 900, 805, 635, 550, 380, 430], 3),
        ([1050] * 15, 5),
    ],
)
def test_stream_clock_keeps_all_attempts_and_bounds_retries(monkeypatch, rtts, calls):
    rows = [
        [i * 2_000_000, i * 2_000_000 + x * 1000, i * 2000, SID]
        for i, x in enumerate(rtts)
    ]
    offset = 0

    def read(g, count=3):
        nonlocal offset
        offset += count
        return rows[offset - count : offset]

    monkeypatch.setattr(rec, "probe_clock", read)
    monkeypatch.setattr(rec.time, "sleep", lambda delay: None)
    assert rec.probe_stream_clock(None) == rows
    assert offset == calls * 3


def test_stream_clock_never_masks_a_session_change(monkeypatch):
    bursts = iter(
        [[[10, 1_100_010, 12, SID]] * 3, [[2_000_000, 2_300_000, 2012, SID + 1]] * 3]
    )
    monkeypatch.setattr(rec, "probe_clock", lambda g: next(bursts))
    with pytest.raises(ValueError, match="session"):
        rec.probe_stream_clock(None)


def test_stream_clock_never_retries_transport_fault(monkeypatch):
    def fail(g):
        raise TimeoutError("clock command")

    monkeypatch.setattr(rec, "probe_clock", fail)
    with pytest.raises(TimeoutError):
        rec.probe_stream_clock(None)


def vio_bindings():
    b = bindings()
    for i, (role, wrist) in enumerate(b.items(), 1):
        wrist["vio"] = dict(
            calibration_id=f"fixture-{role}",
            serial=wrist["serial"],
            camera_serial=wrist["camera_serial"],
            profile=dict(
                accel_g=8, gyro_dps=2000, accel_dlpf=0, gyro_dlpf=0, divisor=1
            ),
            rostopic=f"/wrist/{wrist['side']}/imu",
            timeshift_cam_imu=0.00005 if i == 1 else -0.00005,
            accelerometer_noise_density=i * 0.001,
            accelerometer_random_walk=1e-5,
            gyroscope_noise_density=0.0002,
            gyroscope_random_walk=i * 1e-6,
        )
    return b


def test_pair_kalibr_yaml_and_unshifted_utc(tmp_path):
    c = make_run(tmp_path)
    b = vio_bindings()
    dst, old = tmp_path / "vio", tmp_path / "old"
    for path, binding in ((old, bindings()), (dst, b)):
        quality = rec.export_wrist(
            tmp_path, path, c, bindings=binding, world_anchor_mono_ns=MONO + 2_000_000
        )
    meta = json.loads((dst / "metadata.json").read_text())
    assert meta["world_anchor"]["time_ns"] == UTC + 2_000_000
    assert not list(old.glob("*.yaml"))
    for role, binding in b.items():
        label = "umi_" + binding["side"]
        item = meta["imu"][label]
        vio = binding["vio"]
        assert item["vio_calibration"] == vio
        assert item["timeshift_cam_imu"] == vio["timeshift_cam_imu"]
        assert item["timeshift_applied"] is False
        for key in ("file", "video_timestamps", "clock_file"):
            assert (old / item[key]).read_bytes() == (dst / item[key]).read_bytes()
        path = dst / item["kalibr_imu_file"]
        assert path.name == f"imu_{label}.yaml"
        assert (
            f"{rec._sha(path)}  {path.name}"
            in (dst / "SHA256SUMS").read_text().splitlines()
        )
        params = dict(line.split(": ", 1) for line in path.read_text().splitlines())
        assert {k: json.loads(v) for k, v in params.items()} == {
            "rostopic": vio["rostopic"],
            "update_rate": quality[role]["mapped_hz"],
            "accelerometer_noise_density": vio["accelerometer_noise_density"],
            "accelerometer_random_walk": vio["accelerometer_random_walk"],
            "gyroscope_noise_density": vio["gyroscope_noise_density"],
            "gyroscope_random_walk": vio["gyroscope_random_walk"],
        }


def test_export_accepts_skipped_grid_tick_and_rejects_beyond_fault_bound(tmp_path):
    c = make_run(tmp_path)
    p = tmp_path / "raw_master.csv"
    template = list(csv.reader(p.open()))
    header = template[0]
    body = template[1]
    n = 50
    us = 1000
    grid_rows = []
    for k in range(n):
        if k:
            # One skipped grid tick at index 25 (~2 nominal periods).
            us += (1778 if k == 25 else (888 if (k - 1) % 9 < 4 else 889))
        row = list(body)
        row[header.index("seq")] = str((65534 + k) % 65536)
        row[header.index("mcu_us")] = str(us)
        row[header.index("sample_index")] = str(k)
        grid_rows.append(row)
    with p.open("w") as f:
        w = csv.writer(f)
        w.writerows([header, *grid_rows])
    for key, value in (
        ("first_us", 1000),
        ("last_us", us),
        ("first_seq", 65534),
        ("last_seq", (65534 + n - 1) % 65536),
        ("valid_records", n),
        ("published", n),
    ):
        c["master"]["finish"][key] = value
    c["master"]["trace"]["drdy_events"] = n
    c["counts"]["master"] = n
    c["master"]["start"].update(first_us=1000, last_us=us, valid_records=n, published=n)
    c["master"]["during"] = [probes(100000)]
    c["master"]["post"] = probes(300000)
    rec.export_wrist(tmp_path, tmp_path / "skip", c)
    # 2101 us exceeds the 2.1 nominal period limit at divisor 1.
    bad_rows = [list(r) for r in grid_rows]
    bad_rows[25][header.index("mcu_us")] = str(int(grid_rows[24][header.index("mcu_us")]) + 2101)
    for i in range(25, n):
        bad_rows[i][header.index("mcu_us")] = str(
            int(bad_rows[i][header.index("mcu_us")]) + 323
        )
    c["master"]["finish"]["last_us"] = int(bad_rows[-1][header.index("mcu_us")])
    with p.open("w") as f:
        w = csv.writer(f)
        w.writerows([header, *bad_rows])
    with pytest.raises(ValueError, match="Time discontinuity"):
        rec.export_wrist(tmp_path, tmp_path / "bad", c)


@pytest.mark.parametrize(
    "bad",
    [
        {"serial": "master"},
        {"camera_serial": "camera-master"},
        {"calibration_id": " "},
        {"rostopic": "/wrist/right/imu"},
        {"rostopic": "/wrong\nkey:"},
        {"timeshift_cam_imu": 0.001},
        {"timeshift_cam_imu": -0.001},
        {"timeshift_cam_imu": 1e200},
        {"timeshift_cam_imu": float("nan")},
        {"accelerometer_noise_density": True},
        {"gyroscope_noise_density": float("inf")},
        {"gyroscope_random_walk": 0},
        {"accelerometer_random_walk": -1},
        {"update_rate": 1125},
        "missing_side",
        "missing_field",
        "divisor",
        "dlpf",
        "bool",
    ],
)
def test_vio_rejects_wrong_pair_and_unverified_model(tmp_path, bad):
    c = make_run(tmp_path)
    b = vio_bindings()
    v = b["slave"]["vio"]
    if bad == "missing_side":
        del b["slave"]["vio"]
    elif bad == "missing_field":
        del v["accelerometer_random_walk"]
    elif bad == "divisor":
        v["profile"]["divisor"] = 4
    elif bad == "dlpf":
        v["profile"]["gyro_dlpf"] = 1
    elif bad == "bool":
        v["profile"]["divisor"] = True
    else:
        v.update(bad)
    with pytest.raises(ValueError, match="VIO"):
        rec.export_wrist(
            tmp_path,
            tmp_path / "bad",
            c,
            bindings=b,
            world_anchor_mono_ns=MONO + 2_000_000,
        )
    assert not (tmp_path / "bad").exists()
    assert not list(tmp_path.glob(".imu-*"))


def test_repeat_trace_keeps_dense_equal_window_and_rejects_stale_evidence():
    epoch = dict(session=42, generation=19, flags=3, divisor=1)
    info = dict(
        finish=dict(epoch, published=896, warmup=128, last_us=1600000),
        repeat_trace=dict(
            epoch,
            version=1,
            reason=0,
            fault_us=0,
            fifo_records=0,
            pending_edges=0,
            records=1024,
            duplicates=207,
            max_run=5,
            window_records=1024,
            window_duplicates=207,
            warnings=1,
            warning_records=1024,
            warning_duplicates=207,
            warning_us=1600000,
        ),
    )
    rec.verify_repeat_trace(info)
    for key, bad in dict(
        flags=7,
        session=24,
        generation=20,
        reason=1,
        records=1023,
        warning_us=0,
        warning_duplicates=200,
        max_run=209,
        divisor=5,
        pending_edges=2,
    ).items():
        with pytest.raises(ValueError, match="repeat evidence"):
            rec.verify_repeat_trace(
                dict(info, repeat_trace=dict(info["repeat_trace"], **{key: bad}))
            )


def test_repeat_trace_raw_records_may_exceed_published_grid_frames():
    epoch = dict(session=42, generation=19, flags=3, divisor=1)
    info = dict(
        finish=dict(epoch, published=896, warmup=128, last_us=1600000),
        capture_trace=dict(version=1, source=1, arms=1, paired=1088),
        trace=dict(drdy_events=1088),
        repeat_trace=dict(
            epoch,
            version=1,
            reason=0,
            fault_us=0,
            fifo_records=0,
            pending_edges=0,
            records=1088,
            duplicates=207,
            max_run=5,
            window_records=64,
            window_duplicates=10,
            warnings=1,
            warning_records=1024,
            warning_duplicates=207,
            warning_us=1600000,
        ),
    )
    rec.verify_repeat_trace(info)
    for key, bad in (("trace", 1087), ("capture_trace", 1087)):
        mutated = dict(info)
        mutated[key] = dict(info[key], **{"drdy_events" if key == "trace" else "paired": bad})
        with pytest.raises(ValueError, match="repeat evidence"):
            rec.verify_repeat_trace(mutated)


def test_optional_repeat_trace_does_not_obscure_start_failure(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[2] / "scripts/imu_trace")
    )
    import capture

    epoch = dict(session=3, generation=9)
    for result in (
        None,
        SimpleNamespace(session=4, generation=9),
        SimpleNamespace(**epoch),
    ):
        info = {}
        imu = SimpleNamespace(repeat_trace=lambda *_: result)
        capture.failure_repeat(SimpleNamespace(imu=imu), epoch, info)
        if result is None or result.session != 3:
            assert "repeat_trace_error" in info and "failure_repeat_trace" not in info
        else:
            assert info["failure_repeat_trace"] == epoch
