"""Dual V3 bench, no motion or firmware update. Linux V4L2 and local SDK required."""

import argparse
import csv
import hashlib
import json
import os
import shutil
import subprocess
import threading
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

from xense import taccap as t
from xense.taccap import imu_recording as rec


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def fields(obj):
    return {
        k: getattr(obj, k)
        for k in dir(obj)
        if not k.startswith("_")
        and isinstance(getattr(obj, k), (int, float, str, list, tuple))
    }


def profile_config(config, divisor):
    if "imu_profile" not in config:
        return None
    settings = config["imu_profile"]
    require(isinstance(settings, dict) and settings, "Expected a nonempty imu_profile")
    p = t.ImuProfile(**settings)
    p.validate(divisor)
    return p


def read_profile(g, info):
    r = g.imu.read_config(info["start"]["generation"])
    require(r.session == info["start"]["session"], "IMU session changed")
    return dict(fields(r), profile=fields(r.profile))


def inspect_device(stack, config, role):
    i, cls = {"master": (1, t.LeaderGripper), "slave": (2, t.FollowerGripper)}[role]
    spec = config[role]
    g = stack.enter_context(cls(mcu_device=spec["port"], open_cameras=False))
    require(
        g.firmware_sn == spec["sn"] and g.ota.get_status().state == 0,
        "Wrong device or OTA in progress",
    )
    if config.get("require_mag_history", False):
        require(g.imu.supports_mag_history(), "No native magnetic history support")
    if "imu_profile" in config:
        require(g.imu.supports_profile(), "Firmware lacks native profile support")
    trace = g.imu.native_trace()
    require(
        trace.role == i and trace.build_id == rec.expected_firmware(config, role),
        "Wrong firmware build or role",
    )
    sample = g.imu.read_once_v3(timeout_ms=500)
    require(
        sample.timestamp_valid
        and sample.valid_flag & 3 == 3
        and (sample.accel_fs, sample.gyro_fs) == (2, 3),
        "Expected +/-8 g and +/-2000 dps V3",
    )
    require(g.native_imu_status().version == 1, "Unknown native status")
    return g


def inspect_pair(stack, config):
    ports = [
        str(Path(config[r][key]).resolve(strict=True))
        for r in ("master", "slave")
        for key in ("port", "video")
    ]
    require(len(set(ports)) == 4, "Duplicated serial or video node")
    busy = subprocess.run(["fuser", *ports], capture_output=True)
    require(
        busy.returncode == 1 and not busy.stdout.strip() and not busy.stderr.strip(),
        "Device busy or fuser failed",
    )
    dev = {}
    for role in ("master", "slave"):
        spec = config[role]
        require(
            spec["camera_serial"] and spec["camera_serial"] in Path(spec["video"]).name,
            "Use the serial-specific camera path under /dev/v4l/by-id",
        )
        g = inspect_device(stack, config, role)
        dev[role] = g
        print(
            role,
            g.firmware_sn,
            rec.expected_firmware(config, role),
            spec["video"],
            flush=True,
        )
    return dev


def stop_camera(p):
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def diagnostics(g):
    d = g.exchange_diagnostics()
    return dict(fields(d), imu_per_reply=list(d.imu_per_reply))


def check_cameras(cams, warming=False):
    for role, proc in cams.items():
        code = proc.poll()
        require(
            code is None or (code == 0 and not warming),
            f"{role} camera failed (exit={code}, warmup={warming})",
        )


def camera_gate(root, cams, seconds, service):
    """Keep warmup evidence and release both processes at one future timestamp."""
    window = {"seconds": seconds}
    deadline = time.monotonic() + 6
    while True:
        check_cameras(cams, warming=True)
        for role in cams:
            marker = root / f"{role}.ready"
            if role in window or not marker.exists():
                continue
            fields = marker.read_text().split()
            if not fields:
                continue
            count, errors, stable, gap = map(int, fields)
            require(count > stable >= 30, f"{role} camera not stable")
            window[role] = dict(
                count=count, errors=errors, stable=stable, max_gap_ns=gap
            )
        if all(role in window for role in cams):
            break
        require(time.monotonic() < deadline, "Camera warmup timeout")
        service(0.05)
    window["start_ns"] = time.monotonic_ns() + 150000000
    signal = root / "start.tmp"
    signal.write_text(str(window["start_ns"]))
    signal.replace(root / "start.ns")
    return window


def live_record(g, start):
    generation = start["generation"]
    return dict(
        status=fields(g.native_imu_status()),
        guard_trace=fields(g.imu.guard_trace(generation)),
        capture_trace=fields(g.imu.capture_trace(generation)),
        pair_trace=fields(g.imu.pair_trace(generation)),
        trace=fields(g.imu.native_trace(generation)),
    )


@contextmanager
def startup_clock(cap):
    """Keep the independent RAW reference alive through blocking MCU recovery."""
    stop = threading.Event()

    def collect():
        while not stop.wait(0.25):
            rec.record_raw_clock(cap)

    rec.record_raw_clock(cap)
    reader = threading.Thread(target=collect, name="startup-clock")
    reader.start()
    try:
        yield
    finally:
        stop.set()
        reader.join()
        rec.record_raw_clock(cap)


def failure_repeat(g, epoch, info):
    """Best effort, never mask the original error on older firmware."""
    try:
        trace = fields(g.imu.repeat_trace(epoch["generation"]))
        require(
            trace["session"] == epoch["session"]
            and trace["generation"] == epoch["generation"],
            "Stale repeat trace",
        )
        info["failure_repeat_trace"] = trace
    except Exception as exc:
        info["repeat_trace_error"] = str(exc)


def begin(g, profile, d, role, info, qualified):
    try:
        return (
            g.start_configured_imu_v3(profile, d, 100)
            if profile is not None
            else g.start_native_imu_v3(d, 100)
        )
    except Exception as error:
        info["start_error"] = str(error)
        if qualified:
            try:
                status = g.native_imu_status()
                info["interrupted"] = fields(status)
                failure_repeat(g, info["interrupted"], info)
                info["failure_ag_startup"] = fields(g.imu.ag_startup(status.generation))
            except Exception as exc:
                info["ag_startup_error"] = str(exc)
        raise RuntimeError(f"{role} {info['sn']} IMU start failed: {error}") from error


def capture(root, config, seconds, d, frames, images, stationary=False):
    require(
        4 <= seconds <= 5400 and 1 <= d <= 11, "Invalid duration or hardware divisor"
    )
    profile = profile_config(config, d)
    root.mkdir(parents=True, exist_ok=False)
    reserve = int((seconds + 12) * 1125 / d * 2 * 540 + 1_500_000_000)
    magnetic = config.get("require_mag_history", False)
    require(type(magnetic) is bool, "require_mag_history must be a boolean")
    if magnetic:
        reserve += (seconds + 12) * 2 * 110 * 128
    if images:
        reserve += seconds * 60 * 1_000_000
    require(
        shutil.disk_usage(root).free >= reserve,
        f"Reserve {reserve} bytes before recording",
    )
    cap = dict(
        imu_format=3,
        divisor=d,
        firmware_commit=config["firmware_commit"],
        sdk_commit=config["sdk_commit"],
        sdk=t.__version__,
        host_clock=[],
        counts={},
        images=images,
        stationary=stationary,
        seconds=seconds,
        sdk_binary_sha256=hashlib.sha256(
            Path(t._taccap_native.__file__).read_bytes()
        ).hexdigest(),
    )
    if profile is not None:
        cap["imu_profile"] = fields(profile)
    if "slave_commit" in config:
        cap["slave_commit"] = config["slave_commit"]
    cap["strict_imu"] = config.get("strict_imu", False)
    require(type(cap["strict_imu"]) is bool, "strict_imu must be a boolean")
    cap["require_tim1"] = config.get("require_tim1", False)
    require(type(cap["require_tim1"]) is bool, "require_tim1 must be a boolean")
    cap["require_pair_trace"] = config.get("require_pair_trace", False)
    require(
        type(cap["require_pair_trace"]) is bool
        and (not cap["require_pair_trace"] or cap["require_tim1"] or cap["strict_imu"]),
        "Pair trace requires TIM1",
    )
    tim1_roles = {"master"} if cap["require_tim1"] else set()
    pair_trace_roles = {"master"} if cap["require_pair_trace"] else set()
    if cap["strict_imu"]:
        tim1_roles = pair_trace_roles = {"master", "slave"}
    cap["require_mag_history"] = magnetic
    if "mag_path" in config:
        require(
            cap["strict_imu"] and config["mag_path"] in ("shadow", "fifo"),
            "A/B requires strict IMU and a known magnetic path",
        )
        cap["mag_path"] = config["mag_path"]
    six_only = config.get("six_axis_only", False)
    require(
        type(six_only) is bool
        and (not six_only or (cap["strict_imu"] and not magnetic)),
        "six_axis_only requires strict IMU with no magnetic history",
    )
    if six_only:
        cap["six_axis_only"] = True
    startup = config.get("require_mag_startup", False)
    require(
        type(startup) is bool and (not startup or (magnetic and "mag_path" in cap)),
        "Magnetic startup requires strict history and path",
    )
    if startup:
        cap["require_mag_startup"] = True
    check_io = config.get("require_mag_io", False)
    require(
        type(check_io) is bool
        and (not check_io or (startup and cap["mag_path"] == "shadow")),
        "Magnetic I/O requires verified shadow startup",
    )
    if check_io:
        cap["require_mag_io"] = True
    for key in (
        "require_ag_startup",
        "require_repeat_trace",
        "require_frame_gate",
        "strict_mag_gaps",
    ):
        option = config.get(key, False)
        require(
            type(option) is bool and (not option or cap["strict_imu"]),
            f"{key} requires strict_imu",
        )
        if option:
            cap[key] = True
    qualified = cap.get("require_ag_startup", False)
    gated = cap.get("require_frame_gate", False)
    require(not cap.get("strict_mag_gaps") or magnetic, "Magnetic gaps require history")
    pumps = {}
    mag_writers = {}
    writers = {}
    started = set()
    cams = {}
    try:
        with ExitStack() as devices, ExitStack() as files:
            dev = inspect_pair(devices, config)
            rec.record_raw_clock(cap)
            cap["host_clock"].append(rec.wall_probe())
            for r, g in dev.items():
                spec = config[r]
                version = g.firmware_version
                info = cap[r] = dict(
                    spec,
                    callback_errors=[],
                    during=[],
                    pre=rec.probe_clock(g, 16),
                    fw=f"{version.major}.{version.minor}.{version.patch}.{version.build}",
                )
                writers[r] = files.enter_context(rec.ImuWriter(root / f"raw_{r}.csv"))
                sub = g.imu.on_data_v3(writers[r])
                files.callback(g.imu.off, sub)
                info["transport_before"] = fields(g.transport.stats)
            cap["slave"]["control_before"] = fields(
                dev["slave"].motor.control_stats(timeout_ms=500)
            )
            try:
                for r, g in dev.items():
                    with startup_clock(cap):
                        status = begin(g, profile, d, r, cap[r], qualified)
                    started.add(r)
                    cap[r]["start"] = fields(status)
                    if qualified:
                        cap[r]["initial_ag_startup"] = fields(
                            g.imu.ag_startup(status.generation)
                        )
                        rec.verify_ag_startup(cap[r], False)
                    if cap["strict_imu"]:
                        guard = cap[r]["initial_guard"] = fields(
                            g.imu.guard_trace(status.generation)
                        )
                        require(
                            guard["source"] == 1
                            and guard["session"] == status.session
                            and guard["flags"] == 1,
                            f"{r} requires active TIM1 capture and live guard",
                        )
                    if startup:
                        rec.wait_mag_startup(
                            g.imu,
                            status,
                            cap["mag_path"],
                            d,
                            cap[r],
                            require_io=check_io,
                        )
                    if "mag_path" in cap:
                        initial = cap[r]["initial_mag_trace"] = fields(
                            g.imu.mag_trace(status.generation)
                        )
                        rec.verify_mag_path(
                            initial,
                            cap[r]["initial_guard"],
                            cap["mag_path"],
                            d,
                            status.generation,
                            status.session,
                            False,
                        )
                        if magnetic:
                            require(
                                not initial["first_reason"]
                                and not initial["window_reason"],
                                f"{r} magnetic startup fault: {initial}",
                            )
                        if startup:
                            rec.verify_mag_startup(cap[r], False)
                    if magnetic:
                        stream = files.enter_context(
                            (root / f"mag_{r}.csv").open("x", newline="")
                        )
                        mag_writers[r] = rec.MagWriter(stream, status)
                        cap[r]["magnetic"] = (
                            mag_writers[r].wait_first(
                                g.imu,
                                status.first_us,
                                cap[r]["initial_mag_startup"]["ready_us"],
                            )
                            if startup
                            else mag_writers[r].poll(g.imu)
                        )
                        pumps[r] = rec.MagPump(
                            mag_writers[r], g.imu, cap[r]["magnetic"]
                        )
                        files.callback(pumps[r].close)
                    if profile is not None:
                        cap[r]["initial_profile"] = read_profile(g, cap[r])
                    if r in tim1_roles:
                        cap[r]["initial_capture"] = fields(
                            g.imu.capture_trace(cap[r]["start"]["generation"])
                        )
                    require(
                        g.exchange_diagnostics().protocol_version
                        == (1 if r == "master" else 2),
                        "Wrong exchange protocol",
                    )

                # Service the history during pre/post roll as well. With 100 Hz
                # magnetic output this normally collects ~10 observations per page.
                def service_for(seconds):
                    end = time.monotonic() + seconds
                    while True:
                        remaining = end - time.monotonic()
                        if remaining <= 0:
                            return
                        time.sleep(min(remaining, 0.1 if magnetic else seconds))
                        if magnetic:
                            for role, pump in pumps.items():
                                cap[role]["magnetic"] = pump.snapshot()
                        if gated:
                            rec.record_raw_clock(cap)

                rec.record_raw_clock(cap)
                service_for(1)
                rec.record_raw_clock(cap)
                if startup:
                    for r in dev:
                        page = cap[r]["magnetic"]
                        require(
                            not any(
                                page[k]
                                for k in ("dor", "hofl", "incomplete", "bus_errors")
                            )
                            and page["published"] > 0
                            and 0 <= page["poll_us"] - page["latest_us"] <= 30000,
                            f"{r} magnetic fault or stale page before camera start: {page}",
                        )
                if qualified:
                    for r, g in dev.items():
                        info = cap[r]
                        info["before_video"] = live_record(g, info["start"])
                        rec.verify_live_imu(info["before_video"], info["start"])
                for r, g in dev.items():
                    require(writers[r].count > 0, "No samples after READY")
                    cap[r]["during"].append(rec.probe_stream_clock(g))
                    f = files.enter_context((root / f"frames_{r}.csv").open("x"))
                    args = [str(frames), config[r]["video"], str(seconds), "1080"]
                    if images:
                        folder = root / f"images_{r}"
                        folder.mkdir()
                        args.append(str(folder))
                    env = None
                    if gated:
                        env = dict(
                            os.environ,
                            TCGU_FRAME_READY=str(root / f"{r}.ready"),
                            TCGU_FRAME_GO=str(root / "start.ns"),
                            TCGU_FRAME_WARM=str(root / f"warm_{r}.csv"),
                        )
                    cams[r] = subprocess.Popen(args, stdout=f, env=env)
                    files.callback(stop_camera, cams[r])
                if gated:
                    cap["frame_window"] = camera_gate(root, cams, seconds, service_for)
                    cap["host_clock"].append(rec.wall_probe())
                    for r, g in dev.items():
                        cap[r]["during"].append(rec.probe_stream_clock(g))
                start = time.monotonic()
                tick = 0
                ticks_per_second = 10 if magnetic else 4
                period = 1 / ticks_per_second
                deadline = start + period
                with (root / "diagnostics.jsonl").open("x") as log:
                    while any(p.poll() is None for p in cams.values()):
                        # Account for command RTT without replaying missed ticks
                        # in a burst after a slow disk write or diagnostic query.
                        if magnetic:
                            time.sleep(max(0, deadline - time.monotonic()))
                            now = time.monotonic()
                            deadline += period
                            if deadline <= now:
                                deadline = now + period
                        else:
                            time.sleep(period)
                        tick += 1
                        require(
                            time.monotonic() - start < seconds + 8, "Camera timeout"
                        )
                        check_cameras(cams)
                        require(
                            all(w.error is None for w in writers.values()),
                            "Writer stopped",
                        )
                        rec.record_raw_clock(cap)
                        if magnetic:
                            for r, pump in pumps.items():
                                cap[r]["magnetic"] = pump.snapshot()
                        if tick % ticks_per_second:
                            continue
                        cap["host_clock"].append(rec.wall_probe())
                        require(
                            shutil.disk_usage(root).free >= 1_000_000_000,
                            "Disk reserve reached",
                        )
                        snapshot = {r: diagnostics(g) for r, g in dev.items()}
                        if magnetic:
                            for r in dev:
                                mag = snapshot[r]["magnetic"] = cap[r]["magnetic"]
                                print(
                                    r,
                                    "AK09916",
                                    {
                                        key: mag[key]
                                        for key in (
                                            "published",
                                            "dor",
                                            "hofl",
                                            "bus_errors",
                                            "incomplete",
                                            "max_age_us",
                                        )
                                    },
                                    flush=True,
                                )
                        if profile is not None:
                            for r, g in dev.items():
                                reading = read_profile(g, cap[r])
                                require(
                                    reading["profile"]
                                    == cap[r]["initial_profile"]["profile"]
                                    and reading["divisor"] == d,
                                    "IMU settings changed during capture",
                                )
                                snapshot[r]["imu_config"] = reading
                        # Spread anchors across the video interval. A short
                        # baseline next to a ten-second gap amplifies RTT
                        # asymmetry in one-sided clock predictions. Keep the
                        # final probe separate from the post-roll endpoint.
                        if (
                            tick % (3 * ticks_per_second) == 0
                            and time.monotonic() - start < seconds - 1
                        ):
                            for r, g in dev.items():
                                cap[r]["during"].append(rec.probe_stream_clock(g))
                        if tick % (10 * ticks_per_second) == 0:
                            for r, g in dev.items():
                                status = g.native_imu_status()
                                snapshot[r]["status"] = fields(status)
                                if cap["strict_imu"]:
                                    snapshot[r]["guard_trace"] = fields(
                                        g.imu.guard_trace(status.generation)
                                    )
                                    if "mag_path" in cap:
                                        snapshot[r]["mag_trace"] = fields(
                                            g.imu.mag_trace(status.generation)
                                        )
                                    if startup:
                                        snapshot[r]["mag_startup"] = fields(
                                            g.imu.mag_startup(status.generation)
                                        )
                                snapshot[r]["trace"] = fields(
                                    g.imu.native_trace(status.generation)
                                )
                                if r in tim1_roles:
                                    snapshot[r]["capture_trace"] = fields(
                                        g.imu.capture_trace(status.generation)
                                    )
                                    print(
                                        r,
                                        "TIM1",
                                        snapshot[r]["capture_trace"],
                                        flush=True,
                                    )
                                if r in pair_trace_roles:
                                    snapshot[r]["pair_trace"] = fields(
                                        g.imu.pair_trace(status.generation)
                                    )
                                if qualified:
                                    rec.verify_live_imu(snapshot[r], cap[r]["start"])
                                require(
                                    not status.fault and not status.sealed,
                                    "IMU capture fault",
                                )
                            print(
                                "saved",
                                {k: w.count for k, w in writers.items()},
                                flush=True,
                            )
                        print(
                            json.dumps([time.monotonic_ns(), snapshot]),
                            file=log,
                            flush=True,
                        )
                check_cameras(cams)
                rec.record_raw_clock(cap)
                service_for(1)
                rec.record_raw_clock(cap)
                for r, g in dev.items():
                    info = cap[r]
                    info["diagnostics"] = diagnostics(g)
                    info["exchange"] = fields(g.exchange_stats())
                    if magnetic:
                        pumps[r].close()
                        info["magnetic"] = pumps[r].snapshot()
                    try:
                        info["finish"] = fields(g.finish_native_imu(timeout_ms=3000))
                    except Exception as error:
                        raise RuntimeError(
                            f"{r} {info['sn']} IMU seal failed: {error}"
                        ) from error
                    if qualified:
                        info["ag_startup"] = fields(
                            g.imu.ag_startup(info["finish"]["generation"])
                        )
                        rec.verify_ag_startup(info, True)
                    if cap.get("require_repeat_trace"):
                        info["repeat_trace"] = fields(
                            g.imu.repeat_trace(info["finish"]["generation"])
                        )
                        rec.verify_repeat_trace(info)
                    started.remove(r)
                    if cap["strict_imu"]:
                        info["guard_trace"] = fields(
                            g.imu.guard_trace(info["finish"]["generation"])
                        )
                    if "mag_path" in cap:
                        info["mag_trace"] = fields(
                            g.imu.mag_trace(info["finish"]["generation"])
                        )
                    if startup:
                        info["mag_startup"] = fields(
                            g.imu.mag_startup(info["finish"]["generation"])
                        )
                    if check_io:
                        info["mag_io"] = fields(
                            g.imu.mag_io(info["finish"]["generation"])
                        )
                    if magnetic:
                        info["magnetic"] = mag_writers[r].drain(g.imu, sealed=True)
                    if check_io:
                        rec.verify_mag_io(info, d, True)
                    if profile is not None:
                        info["final_profile"] = read_profile(g, info)
                    info["trace"] = fields(
                        g.imu.native_trace(info["finish"]["generation"])
                    )
                    if r in tim1_roles:
                        info["capture_trace"] = fields(
                            g.imu.capture_trace(info["finish"]["generation"])
                        )
                    if r in pair_trace_roles:
                        info["pair_trace"] = fields(
                            g.imu.pair_trace(info["finish"]["generation"])
                        )
                    info["transport_after"] = fields(g.transport.stats)
                    info["post"] = rec.probe_clock(g, 16)
                cap["slave"]["control_after"] = fields(
                    dev["slave"].motor.control_stats(timeout_ms=500)
                )
                cap["host_clock"].append(rec.wall_probe())
                rec.record_raw_clock(cap)
            finally:
                for pump in pumps.values():
                    pump.close()
                for r in started:
                    g = dev[r]
                    if cap.get("require_repeat_trace") or qualified:
                        failure_repeat(g, cap[r]["start"], cap[r])
                    if check_io:
                        try:
                            cap[r]["failure_mag_io"] = fields(
                                g.imu.mag_io(cap[r]["start"]["generation"])
                            )
                        except Exception as exc:
                            cap[r]["mag_io_error"] = str(exc)
                    try:
                        cap[r]["interrupted"] = fields(g.native_imu_status())
                        if qualified:
                            try:
                                cap[r]["failure_ag_startup"] = fields(
                                    g.imu.ag_startup(cap[r]["start"]["generation"])
                                )
                            except Exception as exc:
                                cap[r]["ag_startup_error"] = str(exc)
                        if cap["strict_imu"]:
                            cap[r]["failure_guard"] = fields(
                                g.imu.guard_trace(cap[r]["start"]["generation"])
                            )
                        if "mag_path" in cap:
                            cap[r]["failure_mag_trace"] = fields(
                                g.imu.mag_trace(cap[r]["start"]["generation"])
                            )
                        if startup:
                            try:
                                cap[r]["failure_mag_startup"] = fields(
                                    g.imu.mag_startup(cap[r]["start"]["generation"])
                                )
                            except Exception as exc:
                                cap[r]["mag_startup_error"] = str(exc)
                        cap[r]["failure_trace"] = fields(
                            g.imu.native_trace(cap[r]["start"]["generation"])
                        )
                        if r in tim1_roles:
                            cap[r]["failure_capture"] = fields(
                                g.imu.capture_trace(cap[r]["start"]["generation"])
                            )
                        if r in pair_trace_roles:
                            cap[r]["failure_pair"] = fields(
                                g.imu.pair_trace(cap[r]["start"]["generation"])
                            )
                    except Exception as exc:
                        cap[r]["trace_error"] = str(exc)
                    try:
                        g.stop_streaming()
                    except Exception as exc:
                        cap[r]["stop_error"] = str(exc)
    finally:
        cap["counts"] = {r: w.count for r, w in writers.items()}
        for r, w in writers.items():
            if w.error is not None:
                cap[r]["callback_errors"].append(str(w.error))
        for r in writers:
            if r in cap and "finish" not in cap[r]:
                try:
                    cap[r]["partial"] = rec.inspect_partial(root / f"raw_{r}.csv", d)
                except Exception as exc:
                    cap[r]["partial_error"] = str(exc)
        (root / "capture.json").write_text(json.dumps(cap, indent=2, allow_nan=False))
    return cap


def audit(
    root,
    cap,
    *,
    destination=None,
    verify_shared_rate=False,
    bindings=None,
    world_anchor_mono_ns=None,
    world_anchor_utc_ns=None,
    export_mag=False,
):
    """Apply the same bench checks on capture and offline replay."""
    replay = destination is not None
    if not replay:
        destination = root / "derived"
    require(not cap.get("user_stopped"), "Interrupted capture")
    require(all(cap[r].get("finish") for r in ("master", "slave")), "Unsealed capture")
    slave = cap["slave"]
    require(
        slave["control_before"]["deadline_miss_count"]
        == slave["control_after"]["deadline_miss_count"],
        "New control deadline miss",
    )
    for r in ("master", "slave"):
        info = cap[r]
        status = info["finish"]
        trace = info["trace"]
        require(
            status["last_us"] - status["first_us"] >= cap["seconds"] * 1_000_000,
            "Short IMU interval",
        )
        require(
            trace["calibration_valid"] and trace["clock_locked"],
            "Check offset registers or DRDY clock lock",
        )
        if "imu_profile" not in cap:
            require(
                (trace["accel_cfg"] >> 1 & 3, trace["gyro_cfg"] >> 1 & 3) == (2, 3),
                "Unexpected default range",
            )
        elif not cap.get("six_axis_only"):
            first, last = info["initial_profile"], info["final_profile"]
            require(
                last["mag_valid"] and last["mag_us"] > first["mag_us"],
                "No new valid magnetic observation during capture",
            )
        with (root / f"frames_{r}.csv").open() as f:
            rows = list(csv.DictReader(f))
        require(len(rows) >= cap["seconds"] * 29, "Short camera interval")
        # A bound export verifies the JPEGs in the SDK, including direct API use.
        if cap["images"] and (not replay or bindings is None):
            try:
                rec.audit_images(root, r, create=not replay)
            except ValueError as exc:
                raise RuntimeError(str(exc)) from exc
    quality = rec.export_wrist(
        root,
        destination,
        cap,
        verify_shared_rate=verify_shared_rate,
        bindings=bindings,
        world_anchor_mono_ns=world_anchor_mono_ns,
        world_anchor_utc_ns=world_anchor_utc_ns,
        export_mag=export_mag,
    )
    for r, q in quality.items():
        if "magnetic" in q:
            print(r, "AK09916", q["magnetic"])
        print(
            r,
            q["rows"],
            q["measured_hz"],
            q["gravity_mean_mps2"],
            q["clock"],
            q["timing_warnings"],
        )
    return quality


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path, nargs="?")
    parser.add_argument(
        "--replay",
        type=Path,
        help="Offline audit of a sealed capture directory. Requires a new --output.",
    )
    parser.add_argument(
        "--output", type=Path, help="New directory. Omit for preflight only."
    )
    parser.add_argument("--seconds", type=int)
    parser.add_argument("--divisor", type=int)
    parser.add_argument(
        "--images",
        action="store_true",
        help="Also retain MJPEG images for calibration replay",
    )
    parser.add_argument(
        "--stationary",
        action="store_true",
        help="Check mean gravity within 2%% and angular mean norm <= 0.01 rad/s",
    )
    parser.add_argument(
        "--verify-shared-rate",
        action="store_true",
        help="Diagnostic replay of paired legacy captures only. Cannot certify synchronization.",
    )
    parser.add_argument(
        "--bindings",
        type=Path,
        help="Wrist serials, sides and measured T_cam_imu JSON for offline export",
    )
    anchor = parser.add_mutually_exclusive_group()
    anchor.add_argument(
        "--world-anchor-mono-ns", type=int, help="Recording host MONOTONIC event ns"
    )
    anchor.add_argument(
        "--world-anchor-utc-ns",
        type=int,
        help="Event ns already on the recording UTC timeline",
    )
    parser.add_argument(
        "--export-mag",
        action="store_true",
        help="Export independent raw-field observations as UTC CSV (requires require_mag_history)",
    )
    args = parser.parse_args()
    if args.export_mag and args.verify_shared_rate:
        parser.error("--export-mag requires normal clock verification")
    has_anchor = (
        args.world_anchor_mono_ns is not None or args.world_anchor_utc_ns is not None
    )
    if args.bindings is not None or has_anchor:
        if (
            args.replay is None
            or args.verify_shared_rate
            or args.bindings is None
            or not has_anchor
        ):
            parser.error(
                "Customer export requires --replay, --bindings and exactly one world anchor. Diagnostic mode is not supported."
            )
    if args.verify_shared_rate and args.replay is None:
        parser.error("--verify-shared-rate requires --replay")
    if args.replay is not None:
        if args.config is not None or args.output is None:
            parser.error("--replay requires --output and no device config")
        if (
            args.seconds is not None
            or args.divisor is not None
            or args.images
            or args.stationary
        ):
            parser.error("--replay uses the recorded settings only")
        cap = json.loads((args.replay / "capture.json").read_text(encoding="utf8"))
        bindings = None
        if args.bindings is not None:
            bindings = json.loads(args.bindings.read_text(encoding="utf8"))
            if not isinstance(bindings, dict):
                parser.error("--bindings requires a JSON object")
        audit(
            args.replay,
            cap,
            bindings=bindings,
            world_anchor_mono_ns=args.world_anchor_mono_ns,
            world_anchor_utc_ns=args.world_anchor_utc_ns,
            destination=args.output,
            export_mag=args.export_mag,
            verify_shared_rate=args.verify_shared_rate,
        )
        return
    if args.config is None:
        parser.error("provide a device config or --replay")
    config = json.loads(args.config.read_text())
    if args.export_mag and config.get("require_mag_history") is not True:
        parser.error("--export-mag requires require_mag_history=true")
    if args.output is None:
        profile_config(config, 1 if args.divisor is None else args.divisor)
        with ExitStack() as stack:
            inspect_pair(stack, config)
        return
    cap = capture(
        args.output,
        config,
        30 if args.seconds is None else args.seconds,
        1 if args.divisor is None else args.divisor,
        Path(__file__).with_name("frames"),
        args.images,
        args.stationary,
    )
    audit(args.output, cap, export_mag=args.export_mag)
    print(
        "Complete wrist recording. Physical accuracy and calibration require separate tests."
    )


if __name__ == "__main__":
    main()
