"""Replay through the actual SDK recorder and bench audit, without devices."""

import csv
import hashlib
import math
import tempfile
from pathlib import Path
from types import SimpleNamespace

from capture import audit, camera_gate, fields, profile_config, rec, require, t


def main():
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        cams = {
            role: SimpleNamespace(poll=lambda: None) for role in ("master", "slave")
        }
        (root / "master.ready").write_text("32 1 30 408035000")

        def service(seconds):
            require(not (root / "start.ns").exists(), "Released before both cameras")
            (root / "slave.ready").write_text("31 0 30 35000000")

        gate = camera_gate(root, cams, 4, service)
        require(
            gate["master"]["errors"] == 1
            and gate["slave"]["stable"] == 30
            and gate["start_ns"] == int((root / "start.ns").read_text()),
            "Invalid camera gate",
        )
        cams["slave"].poll = lambda: 8
        try:
            camera_gate(root, cams, 4, service)
        except RuntimeError as exc:
            require("slave camera failed" in str(exc), "Wrong camera failure")
        else:
            raise RuntimeError("Camera error accepted")

    n = 4501
    anchor = 1_800_000_000_000_000_000
    cap = dict(
        imu_format=3,
        divisor=1,
        seconds=4,
        images=True,
        counts={},
        firmware_commit="f" * 40,
        sdk_commit="a" * 40,
        host_clock=[[0, anchor, 0], [6 * 10**9, anchor + 6 * 10**9, 0]],
    )
    require(
        hasattr(t.IMU, "native_trace")
        and hasattr(t.IMU, "capture_trace")
        and hasattr(t.IMU, "on_data_v3"),
        "Wrong SDK",
    )
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        for i, role in enumerate(("master", "slave"), 1):
            session = (2**63) + i
            drift = 10 * i

            def probe(us, sid=session, ppm=drift):
                ns = us * 1000 + round(us * ppm / 1000)
                return [
                    [ns - 50_000, ns + 50_000, us, sid],
                    [ns - 2000, ns + 10_000_000, us, sid],
                ]

            flags = dict(
                queue_dropped=0,
                control_queue_dropped=0,
                callback_exceptions=0,
                crc_errors=0,
                ack_timeouts=0,
            )
            status = dict(
                ready=True,
                sealed=True,
                fault=False,
                generation=11,
                session=session,
                valid_records=n,
                published=n,
                queue_drops=0,
                fifo_overflows=0,
                read_errors=0,
                first_us=1000000,
                last_us=5000000,
                first_seq=65534,
                last_seq=n - 3,
                divisor=1,
            )
            cap[role] = dict(
                sn="synthetic-" + role,
                pre=probe(1),
                during=[probe(2500000), probe(4200000)],
                post=probe(6000000),
                start=status,
                finish=status,
                callback_errors=[],
                transport_before=flags,
                transport_after=flags,
                exchange=dict(
                    records_dropped=0, imu_dropped=0, malformed=0, nacks=0, timeouts=0
                ),
                trace=dict(
                    version=1,
                    build_id=cap["firmware_commit"],
                    generation=11,
                    session=session,
                    role=i,
                    accel_cfg=5,
                    gyro_cfg=7,
                    odr_align=1,
                    accel_div=0,
                    gyro_div=0,
                    config_valid=1,
                    clock_locked=1,
                    calibration_valid=1,
                    drdy_events=n,
                    drdy_late=0,
                    drdy_missed=0,
                    clock_bounds=0,
                    event_overflows=0,
                    reinit_count=0,
                    spi_errors=0,
                    fifo_restarts=0,
                    period_q8=227556,
                    queue_capacity=512,
                    queue_pending=0,
                    queue_high_water=12,
                ),
            )
            with rec.ImuWriter(root / f"raw_{role}.csv") as writer:
                for k in range(n):
                    writer(
                        SimpleNamespace(
                            seq=(65534 + k) % 65536,
                            mcu_timestamp_us=1000000 + round(k * 1e6 / 1125),
                            boot_session_id=session,
                            host_time=10,
                            valid_flag=11,
                            timestamp_is_64bit=True,
                            timestamp_valid=True,
                            timestamp_discontinuity=False,
                            accel_mps2=(0, 0, 9.80665),
                            gyro_radps=(math.radians(1000), 0, 0),
                            accel_raw=(0, 0, 4096),
                            gyro_raw=(16384, 0, 0),
                            accel_fs=2,
                            gyro_fs=3,
                            saturation_mask=0,
                            temperature_c=26.5,
                        )
                    )
            cap["counts"][role] = writer.count
            images = root / f"images_{role}"
            images.mkdir()
            with (root / f"frames_{role}.csv").open("w") as f:
                print("seq,mono_ns,deque_ns,bytes,flags,error", file=f)
                for j in range(120):
                    # The bench validates length, magic and digest, without decoding.
                    (images / f"{j}.jpg").write_bytes(b"\xff\xd8" + bytes(997))
                    print(
                        j,
                        1010000000 + round(j * 1e9 / 30),
                        0,
                        999,
                        73729,
                        0,
                        file=f,
                        sep=",",
                    )
        cap["slave"]["control_before"] = cap["slave"]["control_after"] = {
            "deadline_miss_count": 0
        }
        output = audit(root, cap)
        for role in ("master", "slave"):
            path = root / "derived" / f"imu_{role}.csv"
            with path.open() as f:
                rows = list(csv.DictReader(f))
            require(
                len(rows) == n and int(rows[-1]["time_ns"]) == output[role]["last_ns"],
                "Lost SDK rows",
            )
            require(abs(float(rows[0]["gx"]) - math.radians(1000)) < 1e-6, "V3 clipped")
        for line in (root / "derived/SHA256SUMS").read_text().splitlines():
            sha, name = line.split()
            require(
                hashlib.sha256((root / "derived" / name).read_bytes()).hexdigest()
                == sha,
                "Checksum mismatch",
            )
        replay = root / "replay"
        require(audit(root, cap, destination=replay) == output, "Replay differs")
        require(
            (replay / "SHA256SUMS").read_bytes()
            == (root / "derived/SHA256SUMS").read_bytes(),
            "Non-deterministic replay",
        )
        cap["require_mag_history"] = True
        for role in ("master", "slave"):
            sid = cap[role]["finish"]["session"]
            with (root / f"mag_{role}.csv").open("x", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(rec.MAG_HEADER)
                for k in range(401):
                    writer.writerow(
                        [sid, 11, k, 1000000 + k * 10000, 32000, -32000, 0, 1]
                    )
            cap[role]["magnetic"] = dict(
                generation=11,
                session=sid,
                divisor=1,
                mode=8,
                delay_ctrl=128,
                slv0_ctrl=0x81,
                status=0,
                published=401,
                observations=401,
                sealed=True,
                fault=False,
                latest_us=5000000,
                poll_us=5000100,
                age_count=n,
                age_over_20ms=0,
                max_age_us=9900,
                polls=n,
                dor=0,
                hofl=0,
                bus_errors=0,
                incomplete=0,
            )
        paired = audit(root, cap, destination=root / "magnetic")
        require(
            all(paired[r]["magnetic"]["measured_hz"] == 100 for r in paired),
            "Magnetic replay",
        )
        cap["imu_profile"] = {"accel_g": 8, "gyro_dps": 2000}
        cap["imu_profile"] = fields(profile_config(cap, 1))
        for role in ("master", "slave"):
            for key, stamp in (
                ("initial_profile", 1000000),
                ("final_profile", 5000000),
            ):
                cap[role][key] = dict(
                    profile=fields(t.ImuProfile(8, 2000, 0, 0)),
                    divisor=1,
                    generation=11,
                    session=cap[role]["finish"]["session"],
                    sample_us=stamp,
                    mag_us=stamp - 1000,
                    mag_status=1,
                    mag_valid=True,
                    mag_raw=[32000, -32000, 0],
                    mag_uT=[4800.0, -4800.0, 0.0],
                )
        configured = audit(root, cap, destination=root / "configured")
        require(
            configured["master"]["final_profile"]["mag_uT"][0] == 4800, "Clipped field"
        )
        final = cap["master"]["final_profile"]
        final["mag_us"] = cap["master"]["initial_profile"]["mag_us"]
        try:
            audit(root, cap, destination=root / "stale-field")
        except RuntimeError as exc:
            require("magnetic observation" in str(exc), str(exc))
        else:
            raise RuntimeError("Frozen magnetic timestamp accepted")
        final["mag_us"] = final["sample_us"] - 1000
        (root / "images_slave/0.jpg").write_bytes(b"\xff\xd8" + bytes(996) + b"x")
        try:
            audit(root, cap, destination=root / "changed")
        except RuntimeError as exc:
            require("checksum mismatch" in str(exc), str(exc))
            require(not (root / "changed").exists(), "Changed image published")
        else:
            raise RuntimeError("Changed JPEG accepted")
        cap["slave"]["trace"]["event_overflows"] = 1
        try:
            rec.export_wrist(root, root / "invalid", cap)
        except ValueError:
            require(not (root / "invalid").exists(), "Invalid segment leaked")
        else:
            raise RuntimeError("Bad segment accepted")
    print(
        "PASS synthetic dual V3 capture audit, SI range, sequence wrap, clock drift, frame coverage and rejection"
    )


if __name__ == "__main__":
    main()
