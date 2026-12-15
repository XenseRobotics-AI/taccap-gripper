"""Isolate shadow failures on two wrists without cameras or motor commands."""

import argparse
import json
import subprocess
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

from capture import begin, fields, inspect_device, profile_config, rec, require


def failure_snapshot(imu, generation, data):
    # Preserve each readable page even when a sibling diagnostic command fails.
    for name in (
        "mag_io",
        "mag_startup",
        "mag_trace",
        "guard_trace",
        "ag_startup",
        "capture_trace",
        "pair_trace",
        "native_trace",
    ):
        try:
            data["failure_" + name] = fields(getattr(imu, name)(generation))
        except Exception as exc:
            data[name + "_error"] = str(exc)


def record(root, config, role, divisor, info):
    port = Path(config[role]["port"]).resolve(strict=True)
    busy = subprocess.run(["fuser", str(port)], capture_output=True)
    require(
        busy.returncode == 1 and not busy.stdout.strip() and not busy.stderr.strip(),
        "Device busy or fuser failed",
    )
    with ExitStack() as stack:
        g = inspect_device(stack, config, role)
        imu = g.imu
        writer = stack.enter_context(rec.ImuWriter(root / "raw.csv"))
        stack.callback(imu.off, imu.on_data_v3(writer))
        stream = stack.enter_context((root / "mag.csv").open("x", newline=""))
        profile = profile_config(config, divisor)
        status = begin(g, profile, divisor, role, info, True)
        info["start"] = fields(status)
        gen = status.generation
        active = True
        try:
            info["initial_ag_startup"] = fields(imu.ag_startup(gen))
            info["initial_guard"] = fields(imu.guard_trace(gen))
            rec.verify_ag_startup(info, False)
            rec.wait_mag_startup(imu, status, "shadow", divisor, info, require_io=True)
            info["initial_mag_trace"] = fields(imu.mag_trace(gen))
            rec.verify_mag_path(
                info["initial_mag_trace"],
                info["initial_guard"],
                "shadow",
                divisor,
                gen,
                status.session,
                False,
            )
            rec.verify_mag_startup(info, False)
            mag = rec.MagWriter(stream, status)
            info["magnetic"] = mag.wait_first(
                imu, status.first_us, info["initial_mag_startup"]["ready_us"]
            )
            until = time.monotonic() + 6
            while time.monotonic() < until:
                time.sleep(0.05)
                info["magnetic"] = page = mag.poll(imu)
                require(
                    not any(
                        page[k]
                        for k in ("dor", "hofl", "bus_errors", "incomplete", "fault")
                    ),
                    f"Magnetic error {page}",
                )
            finish = info["finish"] = fields(g.finish_native_imu(timeout_ms=3000))
            active = False
            for name in (
                "mag_io",
                "mag_startup",
                "mag_trace",
                "guard_trace",
                "ag_startup",
                "capture_trace",
                "pair_trace",
            ):
                info[name] = fields(getattr(imu, name)(gen))
            info["trace"] = fields(imu.native_trace(gen))
            info["magnetic"] = mag.drain(imu, sealed=True)
        except BaseException:
            failure_snapshot(imu, gen, info)
            raise
        finally:
            if active:
                try:
                    g.stop_streaming()
                except Exception as exc:
                    info["stop_error"] = str(exc)
    info["rows"] = writer.count
    require(
        writer.count == finish["published"] == finish["valid_records"] > 1,
        "Six-axis count mismatch",
    )
    rec.verify_ag_startup(info, True)
    rec._verify_hardware(info)
    rec._verify_pairing(info)
    rec._verify_guard(info, True)
    rec._verify_mag_trace(config, info)
    info["result"] = rec.audit_mag(
        root / "mag.csv",
        finish,
        info["magnetic"],
        ready_us=info["mag_startup"]["ready_us"],
        strict=True,
    )


def run(root, config):
    require(
        config.get("mag_path") == "shadow"
        and all(
            config.get(k) is True
            for k in (
                "require_mag_history",
                "require_mag_startup",
                "require_mag_io",
                "strict_imu",
            )
        ),
        "Verified shadow capture required",
    )
    require(
        config["master"]["port"] != config["slave"]["port"], "Duplicate serial path"
    )
    passed = True
    for role in ("master", "slave"):
        for index, divisor in enumerate((4, 5, 3, 4), 1):
            folder = root / f"{role}-{index}-d{divisor}"
            folder.mkdir()
            data = dict(
                diagnostic_only=True,
                camera=False,
                role=role,
                divisor=divisor,
                sn=config[role]["sn"],
                firmware_commit=rec.expected_firmware(config, role),
                sdk_commit=config["sdk_commit"],
                passed=False,
            )
            try:
                record(folder, config, role, divisor, data)
                data["passed"] = True
                print(role, divisor, data["result"], flush=True)
            except Exception as exc:
                data["error"] = str(exc)
                print(role, divisor, "FAILED", exc, flush=True)
                passed = False
                break  # Stop this device. Still take an independent trace of its peer.
            finally:
                (folder / "diagnostic.json").write_text(
                    json.dumps(data, indent=2, ensure_ascii=False) + "\n"
                )
    return passed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    output = args.destination / datetime.now().strftime("solo-%Y%m%d-%H%M%S-%f")
    output.mkdir(parents=True)
    print(output, flush=True)
    raise SystemExit(0 if run(output, json.loads(args.config.read_text())) else 1)
