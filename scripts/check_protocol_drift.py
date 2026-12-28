#!/usr/bin/env python3
# Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
"""Fail when the SDK's protocol mirror has drifted from the firmware headers.

The SDK hand-mirrors the firmware's wire protocol in
``cpp/include/taccap/protocol/{commands.hpp,payloads.hpp}``. The existing
``static_assert(sizeof(...) == N)`` lines catch *mirroring it wrong*; nothing
catches *forgetting to mirror it at all*. That is the failure this script
exists for — command set V2.2 landed in the firmware on 2026-07-31 and the SDK
did not notice until someone went looking two weeks later.

Three independent checks:

1. **Command / error tables** — parsed out of ``protocol_cmd.h`` and
   ``commands.hpp`` and compared *by wire value*. Zero maintenance: a new
   ``#define CMD_*`` fails the build until the enum gains it.

2. **Payload sizes** — a generated translation unit includes the firmware's C
   header *and* the SDK's C++ header and compares ``sizeof`` directly, so the
   numbers come from the compiler rather than from a regex. This needs the
   small ``STRUCT_MAP`` below, because the names genuinely diverge: the
   firmware's ``motor_status_t`` is the SDK's ``MotorStatusExt``, while the
   SDK's ``MotorStatus`` is ``motor_status_legacy_t``.

3. **Wire constants** -- payload lengths and op codes the SDK copies as
   ``constexpr`` (``CONSTANT_MAP`` below), evaluated by the compiler on both
   sides the same way.

Usage::

    scripts/check_protocol_drift.py                 # skip if no firmware clone
    scripts/check_protocol_drift.py --require       # absent clone is an error
    scripts/check_protocol_drift.py --firmware DIR

Exit codes: 0 = match (or skipped), 1 = drift, 2 = cannot run.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
DEFAULT_FIRMWARE = REPO / "third_party" / "firmware" / "tc-gu-01"

# Firmware macro name (prefix stripped) -> SDK enumerator, where a plain
# Title-case conversion does not already produce the right name. Keep this as
# short as possible: every entry is a place the two sides disagree on wording.
NAME_ALIASES = {
    "ImuTransaction": "ImuCalibration",
    "LenMismatch": "LengthMismatch",
}

# Firmware struct -> SDK struct. Only listed types are size-checked; a firmware
# type that is deliberately not mirrored (host-irrelevant, or represented
# differently) simply stays out of this table.
STRUCT_MAP = {
    "firmware_version_t": "FirmwareVersion",
    "sn_info_t": "SnInfo",
    "imu_data_packet_t": "ImuData",
    "imu_data_v3_t": "ImuDataV3",
    "imu_profile_snapshot_t": "ImuProfileSnapshot",
    "imu_mag_request_t": "MagRequest",
    "imu_mag_header_t": "MagHeader",
    "imu_mag_record_t": "MagRecord",
    "native_imu_status_t": "NativeImuStatus",
    "imu_ag_startup_t": "ImuAgStartup",
    "imu_mag_io_t": "ImuMagIo",
    "imu_mag_startup_t": "ImuMagStartup",
    "imu_mag_trace_t": "ImuMagTrace",
    "imu_guard_trace_t": "ImuGuardTrace",
    "imu_pair_trace_t": "ImuPairTrace",
    "imu_capture_trace_t": "ImuCaptureTrace",
    "native_imu_trace_t": "NativeImuTrace",
    "imu_config_t": "ImuConfig",
    "imu_mag_cal_t": "ImuMagCal",
    "encoder_data_packet_t": "EncoderData",
    "encoder_config_t": "EncoderConfig",
    "eskin_data_header_t": "EskinHeader",
    "eskin_config_t": "EskinConfig",
    "combined_sensor_header_t": "CombinedSensorHeader",
    "motor_pos_ctrl_t": "MotorPosCtrl",
    "motor_vel_ctrl_t": "MotorVelCtrl",
    "motor_torque_ctrl_t": "MotorTorqueCtrl",
    "motor_impedance_ctrl_t": "MotorImpedanceCtrl",
    # NOTE the crossover: 0x50 and the DATA stream carry the *legacy* struct.
    "motor_status_legacy_t": "MotorStatus",
    "motor_status_t": "MotorStatusExt",
    "motor_fault_report_t": "MotorFaultReport",
    "motor_control_stats_packet_t": "MotorControlStats",
    "motor_model_t": "MotorModel",
    "motor_version_t": "MotorVersion",
    "motor_fw_version_record_t": "MotorFwVersionRecord",
    "motor_can_xfer_req_t": "MotorCanXferReq",
    "motor_can_xfer_resp_t": "MotorCanXferResp",
    "gripper_config_t": "GripperConfig",
    "gripper_auto_cal_config_t": "GripperAutoCalConfig",
    "gripper_auto_cal_stall_param_t": "GripperAutoCalStallParam",
    "gripper_auto_cal_stall_param_ex_t": "GripperAutoCalStallParamEx",
    "stream_config_t": "StreamConfig",
    "exchange_request_header_t": "ExchangeRequestHeader",
    "exchange_response_header_t": "ExchangeResponseHeader",
    "exchange_diagnostics_t": "ExchangeDiagnosticsWire",
    "leader_exchange_request_t": "LeaderExchangeRequest",
    "leader_exchange_response_header_t": "LeaderExchangeResponseHeader",
    "key_status_payload_t": "KeyStatusPayload",
    "ack_payload_t": "AckPayload",
    "cal_set_payload_t": "CalSetPayload",
    "cal_set_all_payload_t": "CalSetAllPayload",
    "cal_get_response_t": "CalGetResponse",
    "sensor_error_report_t": "SensorErrorReport",
    "ota_start_t": "OtaStart",
    "ota_status_t": "OtaStatus",
    # 0x54. Was 32 B on the wire against a 36 B SDK struct until 1.2.11 --
    # tolerated by the decoder, invisible here because it was not listed.
    "uart_stats_packet_t": "UartStats",
}

# Firmware structs whose WIRE size is not sizeof(): the firmware declares a
# smaller C struct but memcpys a padded length onto the wire. The SDK models
# the wire form, so compare against the firmware's own size macro instead.
# Only add an entry when the firmware has such a macro and actually uses it as
# the transfer length — otherwise you are just muting a real mismatch.
WIRE_SIZE_MACRO = {
    # 10-byte struct, but ESKIN_HEADER_SIZE == 12 and task_data_stream sends
    # 12; the SDK's EskinHeader carries an explicit `_reserved2` for the gap.
    "eskin_data_header_t": "ESKIN_HEADER_SIZE",
}


# Wire constants that are not a struct size or an enum table: payload lengths
# and op codes the SDK hand-copies as ``constexpr``. Each row is
# (firmware C expression, SDK C++ expression with ``tp`` = the protocol
# namespace); both sides are evaluated by the compiler, as for STRUCT_MAP. A
# firmware that lacks a listed macro fails the probe build, which is the point:
# the SDK then speaks an op the firmware does not define.
CONSTANT_MAP = [
    ("IMU_MAG_CAPACITY", "tp::MAG_CAPACITY"),
    ("IMU_MAG_PAGE", "tp::MAG_PAGE_SIZE"),
    *[
        (f"offsetof({fw}, {field})", f"offsetof(tp::{sdk}, {field})")
        for fw, sdk, fields in (
            ("imu_mag_request_t", "MagRequest", "generation cursor session"),
            (
                "imu_mag_header_t",
                "MagHeader",
                "version count flags divisor generation session poll_us latest_us published first "
                "observations dor hofl bus_errors incomplete polls age_count age_over_20ms "
                "max_age_us mode slv0_ctrl delay_ctrl status",
            ),
            ("imu_mag_record_t", "MagRecord", "time_us raw status reserved"),
        )
        for field in fields.split()
    ],
    ("EXCHANGE_VERSION", "tp::EXCHANGE_VERSION"),
    ("EXCHANGE_VERSION_V2", "tp::EXCHANGE_VERSION_V2"),
    ("EXCHANGE_IMU_MAX", "tp::EXCHANGE_IMU_MAX"),
    ("EXCHANGE_IMU_MAX_V2", "tp::EXCHANGE_IMU_MAX_V2"),
    ("EXCHANGE_FLAG_TELEMETRY", "tp::ExchangeFlag::Telemetry"),
    ("EXCHANGE_FLAG_OMIT_MOTOR", "tp::ExchangeFlag::OmitMotor"),
    ("EXCHANGE_RESP_MOTOR", "tp::ExchangeRespFlag::Motor"),
    ("EXCHANGE_RESP_ALERT", "tp::ExchangeRespFlag::Alert"),
    *[
        (
            f"offsetof(exchange_diagnostics_t, {field})",
            f"offsetof(tp::ExchangeDiagnosticsWire, {field})",
        )
        for field in ("pending", "high_water", "prepare_us")
    ],
    ("STREAM_SRC_IMU_V3", "tp::StreamSrc::ImuV3"),
    ("sizeof(imu_profile_start_t)", "sizeof(tp::StreamConfig) + 5"),
    ("offsetof(imu_profile_start_t, version)", "sizeof(tp::StreamConfig)"),
    ("IMU_DLPF_AUTO", "255"),
    *[
        (
            f"offsetof(imu_profile_start_t, profile) + offsetof(imu_profile_t, {field})",
            f"sizeof(tp::StreamConfig) + {index}",
        )
        for index, field in enumerate(
            ("accel_fs", "gyro_fs", "accel_dlpf", "gyro_dlpf"), 1
        )
    ],
    *[
        (
            f"offsetof(imu_profile_snapshot_t, {field})",
            f"offsetof(tp::ImuProfileSnapshot, {field})",
        )
        for field in (
            "version divisor accel_cfg gyro_cfg generation session sample_us mag_us "
            "mag_raw mag_status reserved mag_ut"
        ).split()
    ],
    *[
        (f"offsetof(imu_data_v3_t, {field})", f"offsetof(tp::ImuDataV3, {field})")
        for field in ("accel_raw", "gyro_raw", "accel_fs", "gyro_fs")
    ],
    *[
        (
            f"offsetof(native_imu_trace_t, {field})",
            f"offsetof(tp::NativeImuTrace, {field})",
        )
        for field in (
            "generation",
            "session",
            "build_id",
            "accel_cfg",
            "offset_words",
            "period_q8",
            "drdy_missed",
            "temperature_age_us",
            "queue_pending",
        )
    ],
    *[
        (
            f"offsetof(imu_capture_trace_t, {field})",
            f"offsetof(tp::ImuCaptureTrace, {field})",
        )
        for field in (
            "version source flags generation session edges paired overcaptures dma_errors "
            "overruns time_errors pair_errors peak_pending max_age_us arms"
        ).split()
    ],
    *[
        (
            f"offsetof(imu_pair_trace_t, {field})",
            f"offsetof(tp::ImuPairTrace, {field})",
        )
        for field in (
            "version first_error flags generation session waits recovered early late after_count "
            "extra missing stalled gap_slots max_dt_us prior_us edge_us next_us count_us "
            "records before after cursor ccr raw_edge count_span_us index"
        ).split()
    ],
    *[
        (
            f"offsetof(imu_guard_trace_t, {field})",
            f"offsetof(tp::ImuGuardTrace, {field})",
        )
        for field in "version source flags generation session checks sweeps edge_faults bank reg expected actual fault_us mag_ambiguous mag_fifo mag_pending config_fault reserved".split()
    ],
    *[
        (f"offsetof(imu_mag_trace_t, {field})", f"offsetof(tp::ImuMagTrace, {field})")
        for field in (
            "version path flags generation session start_us first_fault_us window_us previous_us "
            "request_us first_sample_us max_poll_gap_us max_request_us records flush_reads "
            "flush_status first_reason first_status window_reason flush_elapsed_us max_records "
            "window_status pending_status"
        ).split()
    ],
    *[
        (f"offsetof(imu_ag_startup_t, {field})", f"offsetof(tp::ImuAgStartup, {field})")
        for field in (
            "version state flags generation session start_us ready_us first_fault_us "
            "recovery_us discarded fifo_errors warmup records edges duplicates "
            "attempts first_reason last_reason reserved"
        ).split()
    ],
    *[
        (
            f"offsetof(imu_mag_startup_t, {field})",
            f"offsetof(tp::ImuMagStartup, {field})",
        )
        for field in (
            "version path flags generation session start_us clear_us ready_us failed_us "
            "startup_polls dor_polls dor_events dor_recoveries live_events live_recoveries "
            "state reason startup_status retries"
        ).split()
    ],
    *[
        (f"offsetof(imu_mag_io_t, {field})", f"offsetof(tp::ImuMagIo, {field})")
        for field in (
            "version path flags generation session begin_us "
            "mode_us flush_us event_us full_reads empty_reads accepted "
            "detail step checks writes mst_status slv4_ctrl "
            "slv4_di slv4_reg st1 st2 slv0_ctrl mode "
            "first_mode second_mode cross_mode who poll_status valid "
            "divisor reserved "
        ).split()
    ],
    # 0x1A Native IMU v1. Include offsets to catch same-size field changes.
    ("IMU_NATIVE_FLAG", "tp::NATIVE_IMU_FLAG"),
    ("IMU_NATIVE_MAX_DIVISOR", "tp::NATIVE_IMU_MAX_DIVISOR"),
    ("IMU_NATIVE_READY", "tp::NativeImuFlag::Ready"),
    ("IMU_NATIVE_SEALED", "tp::NativeImuFlag::Sealed"),
    ("IMU_NATIVE_FAULT", "tp::NativeImuFlag::Fault"),
    *[
        (
            f"offsetof(native_imu_status_t, {field})",
            f"offsetof(tp::NativeImuStatus, {field})",
        )
        for field in (
            "version divisor flags generation valid_records published warmup read_errors "
            "fifo_overflows queue_drops first_seq last_seq first_us last_us session"
        ).split()
    ],
    # 0x2B CameraFisheyeCal -- legacy (V2.0) ops and lengths.
    ("CAMERA_FISHEYE_CAL_OP_READ", "(unsigned)tp::CalOp::Read"),
    ("CAMERA_FISHEYE_CAL_OP_WRITE", "(unsigned)tp::CalOp::Write"),
    ("CAMERA_FISHEYE_CAL_FULL_SIZE", "tp::CAMERA_FISHEYE_CAL_FULL_SIZE"),
    ("sizeof(camera_fisheye_cal_payload_t)", "tp::CAMERA_FISHEYE_CAL_FULL_SIZE"),
    # 0x2B -- V2.10 sized ops (calibration resolution).
    ("CAMERA_FISHEYE_CAL_OP_READ_SIZED", "tp::CAMERA_FISHEYE_CAL_OP_READ_SIZED"),
    ("CAMERA_FISHEYE_CAL_OP_WRITE_SIZED", "tp::CAMERA_FISHEYE_CAL_OP_WRITE_SIZED"),
    ("CAMERA_FISHEYE_CAL_SIZED_SIZE", "tp::CAMERA_FISHEYE_CAL_SIZED_SIZE"),
    ("sizeof(camera_fisheye_cal_sized_payload_t)", "tp::CAMERA_FISHEYE_CAL_SIZED_SIZE"),
    ("CAMERA_FISHEYE_CAL_OP_READ_SLOT", "tp::CAMERA_FISHEYE_CAL_OP_READ_SLOT"),
    ("CAMERA_FISHEYE_CAL_OP_CLEAR_SLOT", "tp::CAMERA_FISHEYE_CAL_OP_CLEAR_SLOT"),
    ("CAMERA_FISHEYE_CAL_REQ_SLOT_SIZE", "tp::CAMERA_FISHEYE_CAL_REQ_SLOT_SIZE"),
]


def pascal(macro_tail: str) -> str:
    """GET_MOTOR_STATUS_EXT -> GetMotorStatusExt (then apply aliases)."""
    name = "".join(part.title() for part in macro_tail.split("_") if part)
    return NAME_ALIASES.get(name, name)


def parse_firmware_macros(path: Path, prefix: str) -> dict[str, int]:
    """Collect ``#define <prefix>NAME <int>`` from a firmware header."""
    # The trailing [uUlL]* matters: the command/error tables are written without
    # an integer suffix, but MOTOR_STOP_REASON_* uses `0x00U`, and `\b` after
    # the digits never matches when a suffix letter follows.
    pattern = re.compile(
        r"^\s*#\s*define\s+" + prefix + r"(\w+)\s+(0[xX][0-9A-Fa-f]+|\d+)[uUlL]*\b"
    )
    out: dict[str, int] = {}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = pattern.match(line)
        if m:
            # Later #define wins, matching the preprocessor's own behaviour for
            # the #ifndef-guarded block at the bottom of protocol_cmd.h.
            out[m.group(1)] = int(m.group(2), 0)
    return out


def parse_sdk_enum(path: Path, enum_name: str) -> dict[str, int]:
    """Collect ``Name = 0xNN,`` from one ``enum class`` body in a header."""
    text = path.read_text(encoding="utf-8", errors="replace")
    m = re.search(
        r"enum\s+class\s+" + re.escape(enum_name) + r"\s*:\s*\w+\s*\{(.*?)\}\s*;",
        text,
        re.DOTALL,
    )
    if not m:
        die(f"could not find `enum class {enum_name}` in {path}")
    body = m.group(1)
    # Strip comments so a hex value mentioned in prose is never parsed.
    body = re.sub(r"//[^\n]*", "", body)
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.DOTALL)
    return {
        name: int(value, 0)
        for name, value in re.findall(r"(\w+)\s*=\s*(0[xX][0-9A-Fa-f]+|\d+)\s*,", body)
    }


def compare_tables(what: str, fw: dict[str, int], sdk: dict[str, int]) -> list[str]:
    """Compare by wire value; names are a secondary, warn-only signal."""
    errors: list[str] = []
    fw_by_value = {v: k for k, v in fw.items()}
    sdk_by_value = {v: k for k, v in sdk.items()}

    for value in sorted(set(fw_by_value) - set(sdk_by_value)):
        errors.append(
            f"{what} 0x{value:02X} ({fw_by_value[value]}) is in the firmware "
            f"but MISSING from the SDK — expected enumerator "
            f"`{pascal(fw_by_value[value])}`"
        )
    for value in sorted(set(sdk_by_value) - set(fw_by_value)):
        errors.append(
            f"{what} 0x{value:02X} ({sdk_by_value[value]}) is in the SDK but "
            f"NOT in the firmware — stale, or the firmware dropped it"
        )
    for value in sorted(set(fw_by_value) & set(sdk_by_value)):
        want, have = pascal(fw_by_value[value]), sdk_by_value[value]
        if want != have:
            print(
                f"  note: 0x{value:02X} named `{have}` in the SDK, "
                f"`{fw_by_value[value]}` in the firmware "
                f"(add an alias if intentional)"
            )
    return errors


def _emit_sizes(
    tmp: Path, tag: str, source: str, compiler: str, flags: list[str]
) -> tuple[dict[str, int], str | None]:
    """Compile and run a size-dumping program; return {name: size} or an error.

    The two headers CANNOT share a translation unit: the SDK deliberately
    reuses the firmware's macro names as ``constexpr`` (``ESKIN_MAX_ROWS``,
    ``MOTOR_STATUS_LEGACY_SIZE``, ``OTA_BLOCK_SIZE``, …), so including the C
    header first makes the preprocessor eat the C++ declarations. Compiling
    them separately sidesteps that entirely — and lets the firmware header be
    compiled as C11, where its ``_Static_assert`` is valid.
    """
    ext = ".c" if tag == "firmware" else ".cpp"
    src, exe = tmp / f"sizes_{tag}{ext}", tmp / f"sizes_{tag}"
    src.write_text(source, encoding="utf-8")
    build = subprocess.run(
        [compiler, *flags, "-o", str(exe), str(src)],
        capture_output=True,
        text=True,
    )
    if build.returncode != 0:
        return {}, (
            f"{tag} size probe failed to compile — a struct in STRUCT_MAP is "
            f"missing or renamed on that side:\n" + indent(build.stderr.strip())
        )
    run = subprocess.run([str(exe)], capture_output=True, text=True)
    if run.returncode != 0:
        return {}, f"{tag} size probe failed to run: {run.stderr.strip()}"
    sizes = {}
    for row in run.stdout.split():
        name, _, value = row.partition("=")
        sizes[name] = int(value)
    return sizes, None


def repeat_supported(firmware: Path) -> bool:
    # 0x1A/12 is optional. Old V3 releases have no corresponding wire type.
    header = firmware / "App" / "drivers" / "imu_rate.h"
    return header.is_file() and "imu_repeat_trace_t" in header.read_text()


def motor_diag_supported(firmware: Path) -> bool:
    # Both halves must be absent on a historical baseline. A partial backport
    # or a conflicting assignment of 0x5F must fail the comparison.
    protocol = firmware / "App" / "protocol"
    cmds = parse_firmware_macros(protocol / "protocol_cmd.h", "CMD_")
    return (
        "GET_MOTOR_CONTROL_DIAG" in cmds
        or 0x5F in cmds.values()
        or "motor_control_diag_t" in (protocol / "protocol_data.h").read_text()
    )


def struct_map(firmware: Path):
    structs = STRUCT_MAP.copy()
    if repeat_supported(firmware):
        structs["imu_repeat_trace_t"] = "ImuRepeatTrace"
    if motor_diag_supported(firmware):
        structs["motor_control_diag_t"] = "MotorControlDiag"
    return structs


def constant_map(firmware: Path):
    header = firmware / "App" / "protocol" / "protocol_data.h"
    constants = CONSTANT_MAP
    if "IMU_VALID_SAT_MASK" in header.read_text():
        constants = [
            (
                "offsetof(imu_profile_snapshot_t, saturation)"
                if c == "offsetof(imu_profile_snapshot_t, reserved)"
                else c,
                cpp,
            )
            for c, cpp in constants
        ]
    if not repeat_supported(firmware):
        return constants
    fields = (
        "version reason flags generation session fault_us warning_us records "
        "duplicates warnings equal_mask window_records window_duplicates max_run "
        "fifo_records pending_edges divisor warning_records warning_duplicates"
    )
    return [
        *constants,
        *[
            (f"offsetof(imu_repeat_trace_t, {k})", f"offsetof(tp::ImuRepeatTrace, {k})")
            for k in fields.split()
        ],
    ]


def check_sizes(firmware: Path, cc: str, cxx: str) -> list[str]:
    """Compare sizeof() for every STRUCT_MAP pair, as the compiler sees it."""
    structs = struct_map(firmware)
    c_names = sorted(structs)

    def fw_expr(name: str) -> str:
        macro = WIRE_SIZE_MACRO.get(name)
        return f"(size_t)({macro})" if macro else f"sizeof({name})"

    c_src = "\n".join(
        ["#include <stdio.h>", '#include "protocol_data.h"', "int main(void) {"]
        + [f'  printf("{n}=%zu\\n", {fw_expr(n)});' for n in c_names]
        + ["  return 0;", "}", ""]
    )
    cxx_src = "\n".join(
        [
            "#include <cstdio>",
            "#include <taccap/protocol/payloads.hpp>",
            "namespace tp = xense::taccap::protocol;",
            "int main() {",
        ]
        + [
            f'  std::printf("{structs[n]}=%zu\\n", sizeof(tp::{structs[n]}));'
            for n in c_names
        ]
        + ["  return 0;", "}", ""]
    )

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        fw_sizes, err = _emit_sizes(
            tmp,
            "firmware",
            c_src,
            cc,
            [
                "-std=c11",
                f"-I{firmware / 'App' / 'protocol'}",
                f"-I{firmware / 'App' / 'drivers'}",
            ],
        )
        if err:
            return [err]
        sdk_sizes, err = _emit_sizes(
            tmp,
            "sdk",
            cxx_src,
            cxx,
            ["-std=c++17", f"-I{REPO / 'cpp' / 'include'}"],
        )
        if err:
            return [err]

    errors = []
    for n in c_names:
        if fw_sizes[n] == sdk_sizes[structs[n]]:
            continue
        via = f" ({WIRE_SIZE_MACRO[n]})" if n in WIRE_SIZE_MACRO else ""
        errors.append(
            f"wire size mismatch: firmware {n}{via} = {fw_sizes[n]} B, "
            f"SDK {structs[n]} = {sdk_sizes[structs[n]]} B"
        )
    return errors


def check_constants(firmware: Path, cc: str, cxx: str) -> list[str]:
    """Compare every CONSTANT_MAP row's value, as the compiler sees it."""
    constants = constant_map(firmware)
    c_src = "\n".join(
        [
            "#include <stddef.h>",
            "#include <stdio.h>",
            '#include "protocol_data.h"',
            "int main(void) {",
        ]
        + [
            f'  printf("c{i}=%lu\\n", (unsigned long)({fw}));'
            for i, (fw, _) in enumerate(constants)
        ]
        + ["  return 0;", "}", ""]
    )
    cxx_src = "\n".join(
        [
            "#include <cstdio>",
            "#include <taccap/protocol/payloads.hpp>",
            "namespace tp = xense::taccap::protocol;",
            "int main() {",
        ]
        + [
            f'  std::printf("c{i}=%lu\\n", (unsigned long)({sdk}));'
            for i, (_, sdk) in enumerate(constants)
        ]
        + ["  return 0;", "}", ""]
    )
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        fw_vals, err = _emit_sizes(
            tmp,
            "firmware",
            c_src,
            cc,
            [
                "-std=c11",
                f"-I{firmware / 'App' / 'protocol'}",
                f"-I{firmware / 'App' / 'drivers'}",
            ],
        )
        if err:
            return [err.replace("STRUCT_MAP", "CONSTANT_MAP")]
        sdk_vals, err = _emit_sizes(
            tmp,
            "sdk",
            cxx_src,
            cxx,
            ["-std=c++17", f"-I{REPO / 'cpp' / 'include'}"],
        )
        if err:
            return [err.replace("STRUCT_MAP", "CONSTANT_MAP")]
    errors = []
    for i, (label, sdk) in enumerate(constants):
        fw, have = fw_vals[f"c{i}"], sdk_vals[f"c{i}"]
        if fw != have:
            errors.append(
                f"constant mismatch: firmware {label} = {fw}, SDK {sdk} = {have}"
            )
    return errors


def indent(text: str, pad: str = "    ") -> str:
    return "\n".join(pad + line for line in text.splitlines())


def die(msg: str) -> None:
    print(f"error: {msg}", file=sys.stderr)
    raise SystemExit(2)


def firmware_revision(firmware: Path) -> str:
    try:
        out = subprocess.run(
            ["git", "-C", str(firmware), "log", "-1", "--format=%h %s"],
            capture_output=True,
            text=True,
            timeout=10,
        )
        return out.stdout.strip() or "(not a git clone)"
    except (OSError, subprocess.SubprocessError):
        return "(unavailable)"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "--firmware",
        type=Path,
        default=Path(os.environ.get("TACCAP_FIRMWARE_DIR", DEFAULT_FIRMWARE)),
        help="firmware clone (default: third_party/firmware/tc-gu-01, "
        "or $TACCAP_FIRMWARE_DIR)",
    )
    ap.add_argument(
        "--require",
        action="store_true",
        help="treat a missing firmware clone as an error instead of skipping",
    )
    ap.add_argument(
        "--cc",
        default=os.environ.get("CC", "gcc"),
        help="C compiler for the firmware-side size probe",
    )
    ap.add_argument(
        "--cxx",
        default=os.environ.get("CXX", "g++"),
        help="C++ compiler for the SDK-side size probe",
    )
    ap.add_argument(
        "--require-motor-diag",
        action="store_true",
        help="require the RC12 motor diagnostics extension, including its wire size",
    )
    args = ap.parse_args()

    fw_dir = args.firmware
    cmd_h = fw_dir / "App" / "protocol" / "protocol_cmd.h"
    data_h = fw_dir / "App" / "protocol" / "protocol_data.h"

    if not cmd_h.is_file() or not data_h.is_file():
        msg = (
            f"no firmware headers under {fw_dir} — clone tc-gu-01 there "
            f"(see docs/FIRMWARE.md 'Firmware / PC GUI reference repos')"
        )
        if args.require or args.require_motor_diag:
            die(msg)
        print(f"SKIP: {msg}")
        return 0

    for tool, flag in ((args.cc, "--cc/$CC"), (args.cxx, "--cxx/$CXX")):
        if shutil.which(tool) is None:
            die(f"{tool} not found; set {flag}")

    print(f"firmware: {fw_dir}")
    print(f"revision: {firmware_revision(fw_dir)}")
    print()

    commands_hpp = REPO / "cpp" / "include" / "taccap" / "protocol" / "commands.hpp"
    errors: list[str] = []

    fw_cmds = parse_firmware_macros(cmd_h, "CMD_")
    sdk_cmds = parse_sdk_enum(commands_hpp, "Cmd")
    if sdk_cmds.get("GetMotorControlDiag") != 0x5F:
        errors.append("SDK GetMotorControlDiag must have wire value 0x5F")
    if motor_diag_supported(fw_dir) or args.require_motor_diag:
        if fw_cmds.get("GET_MOTOR_CONTROL_DIAG") != 0x5F:
            errors.append("firmware GET_MOTOR_CONTROL_DIAG must have wire value 0x5F")
    else:
        print("legacy firmware: comparing the pre-RC12 command set")
        sdk_cmds.pop("GetMotorControlDiag", None)
    print(f"commands:    firmware {len(fw_cmds):>3}   SDK {len(sdk_cmds):>3}")
    errors += compare_tables("command", fw_cmds, sdk_cmds)

    fw_errs = parse_firmware_macros(cmd_h, "ERR_")
    sdk_errs = parse_sdk_enum(commands_hpp, "ErrorCode")
    print(f"error codes: firmware {len(fw_errs):>3}   SDK {len(sdk_errs):>3}")
    errors += compare_tables("error code", fw_errs, sdk_errs)

    # Stop reasons. This table was NOT covered until a firmware change added
    # MOTOR_STOP_REASON_HOST_TIMEOUT (0x06) and the script still reported "OK":
    # exactly the "the firmware added something and we never noticed" case this
    # script exists to catch, just on a table nobody had wired up.
    payloads_hpp = REPO / "cpp" / "include" / "taccap" / "protocol" / "payloads.hpp"
    fw_stops = parse_firmware_macros(data_h, "MOTOR_STOP_REASON_")
    sdk_stops = parse_sdk_enum(payloads_hpp, "MotorStopReason")
    print(f"stop reasons: firmware {len(fw_stops):>2}   SDK {len(sdk_stops):>3}")
    errors += compare_tables("stop reason", fw_stops, sdk_stops)

    print(
        f"payloads:    {len(struct_map(fw_dir))} structs size-checked ({args.cc} / {args.cxx})"
    )
    errors += check_sizes(fw_dir, args.cc, args.cxx)

    print(f"constants:   {len(constant_map(fw_dir))} wire constants compared")
    errors += check_constants(fw_dir, args.cc, args.cxx)

    print()
    if errors:
        print(f"DRIFT: {len(errors)} problem(s)\n")
        for e in errors:
            print(f"  - {e}")
        print(
            "\nThe firmware headers are canonical. Update"
            "\n  cpp/include/taccap/protocol/{commands.hpp,payloads.hpp}"
            "\n  cpp/src/protocol/commands.cpp   (to_string)"
            "\nand add a test alongside cpp/tests/test_codec_v22.cpp."
        )
        return 1

    print("OK: SDK protocol mirror matches the firmware headers.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
