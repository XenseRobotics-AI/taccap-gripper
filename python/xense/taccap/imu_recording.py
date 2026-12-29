"""Strict two-wrist IMU V3 recording. No clock extrapolation or synthetic samples."""

import csv
import hashlib
import json
import math
import os
import queue
import re
import secrets
import statistics
import struct
import sys
import tempfile
import threading
import time
from pathlib import Path

from . import Cmd
from ._imu_clock import (
    _RAW_ATTEMPTS,
    _RAW_MAX_WIDTH_NS,
    ClockMap,
    _check_raw_interval,
    _verify_raw_retries,
)

AXES = "ax ay az gx gy gz".split()
RAW = ["raw_" + k for k in AXES]
HEADER = (
    "seq mcu_us arrival_ns callback_ns session flags is64 valid discontinuity".split()
    + AXES
    + RAW
    + "accel_fs gyro_fs saturation_mask temperature_c sample_index".split()
)


def _check(ok, why):
    if not ok:
        raise ValueError(why)


MAG_HEADER = "session generation index mcu_us raw_x raw_y raw_z status".split()


def _check_first_mag(first, first_ag, ready):
    # A conversion completed in warmup may predate the first retained A/G row.
    _check(
        0 < ready <= first
        and 0 <= first - first_ag <= 30000
        and (ready < first_ag or ready == first),
        "First magnetic row does not match startup or coverage",
    )


class MagWriter:
    """Poll on the application thread, never from a sensor callback."""

    def __init__(self, file, start):
        self.file = file
        self.writer = csv.writer(file, lineterminator="\n")
        self.writer.writerow(MAG_HEADER)
        self.session, self.generation = start.session, start.generation
        self.cursor = self.previous = self.first_us = 0

        self.live_polls = self.max_service_gap_us = self.max_backlog = 0
        self.last_live_ns = None
        self.last_counters = {}

    def poll(self, imu):
        """Read at most one page per live service tick, starting at READY."""
        now = time.monotonic_ns()
        if self.last_live_ns is not None:
            gap = (now - self.last_live_ns) // 1000
            self.max_service_gap_us = max(self.max_service_gap_us, gap)
        self.last_live_ns = now
        self.live_polls += 1
        return self._read(imu, sealed=False, single=True)

    def wait_first(self, imu, first_ag, ready):
        """A conversion during A/G warmup may precede history cursor zero."""
        deadline = time.monotonic() + 0.25
        while True:
            page = self.poll(imu)
            _check(
                not any(page[k] for k in ("dor", "hofl", "bus_errors", "incomplete")),
                f"Magnetic history dirty at startup: {page}",
            )
            if self.cursor:
                _check_first_mag(self.first_us, first_ag, ready)
                return page
            _check(time.monotonic() < deadline, "No published magnetic observation")
            time.sleep(0.004)

    def drain(self, imu, *, sealed=False):
        """Keep the existing full-drain API, including the final sealed tail."""
        return self._read(imu, sealed=sealed, single=False)

    def _read(self, imu, *, sealed, single):
        # Stop at the initial high-water mark even if the producer is busy.
        target = None
        while True:
            page = imu.read_mag_batch(self.generation, self.session, self.cursor)
            reason = None
            if page.session != self.session or page.generation != self.generation:
                reason = "wrong epoch"
            elif page.sealed != sealed:
                reason = (
                    "stream sealed unexpectedly" if page.sealed else "stream not sealed"
                )
            elif page.fault:
                reason = {
                    4: "native stream fault",
                    8: "magnetic history fault",
                    12: "native stream and magnetic history fault",
                }.get(getattr(page, "fault_flags", 0), "device fault")
            elif page.dropped or page.first != self.cursor:
                reason = "reader overrun or cursor mismatch"
            if reason:
                raise ValueError(
                    f"Magnetic history: {reason}, session={page.session} "
                    f"generation={page.generation} expected={self.session}/{self.generation} "
                    f"sealed={page.sealed} fault={page.fault} cursor={self.cursor} "
                    f"first={page.first} dropped={page.dropped} published={page.published}"
                )
            counters = {
                key: getattr(page, key)
                for key in (
                    "published observations latest_us poll_us polls dor hofl bus_errors "
                    "incomplete age_count age_over_20ms max_age_us"
                ).split()
            }
            _check(
                all(counters[k] >= v for k, v in self.last_counters.items())
                and (not sealed or target is None or counters == self.last_counters),
                "Magnetic producer changed or regressed",
            )
            self.last_counters = counters
            if single:
                self.max_backlog = max(self.max_backlog, page.published - self.cursor)
            if target is None:
                target = page.published
            for row in page.samples:
                _check(
                    row.time_us > self.previous
                    and row.index == self.cursor
                    and row.status in (1, 3),
                    "Magnetic sample discontinuity",
                )
                self.writer.writerow(
                    [
                        self.session,
                        self.generation,
                        row.index,
                        row.time_us,
                        *row.raw,
                        row.status,
                    ]
                )
                if not self.cursor:
                    self.first_us = row.time_us
                self.previous = row.time_us
                self.cursor += 1
            _check(
                page.next_cursor == self.cursor <= page.published
                and (self.cursor == page.published or self.cursor > page.first),
                "Magnetic page made no progress",
            )
            if single or self.cursor >= target:
                self.file.flush()
                result = {
                    key: getattr(page, key)
                    for key in (
                        "session generation divisor sealed fault poll_us latest_us observations published "
                        "dor hofl bus_errors incomplete polls mode status slv0_ctrl delay_ctrl "
                        "age_count age_over_20ms max_age_us"
                    ).split()
                }

                if self.live_polls:
                    result.update(
                        live_polls=self.live_polls,
                        max_service_gap_us=self.max_service_gap_us,
                        max_backlog=self.max_backlog,
                        unread=page.published - self.cursor,
                    )
                return result


class MagPump:
    """One reader per device. STOP joins the reader before sealing or closing."""

    def __init__(self, writer, imu, first_page):
        self.writer, self.imu = writer, imu
        self.stop = threading.Event()
        self.latest = first_page
        self.error = None
        self.worker = threading.Thread(target=self._run, name="imu-mag-reader")
        self.worker.start()

    def _run(self):
        try:
            while not self.stop.is_set():
                deadline = time.monotonic() + 0.1
                page = self.writer.poll(self.imu)
                if page["unread"]:
                    page = self.writer.drain(self.imu)
                self.latest = page
                _check(
                    not any(
                        page[k] for k in ("dor", "hofl", "incomplete", "bus_errors")
                    ),
                    f"Magnetic read error: {page}",
                )
                self.stop.wait(max(0, deadline - time.monotonic()))
        except Exception as exc:
            self.error = exc

    def snapshot(self):
        if self.error is not None:
            raise self.error
        return self.latest

    def close(self):
        self.stop.set()
        self.worker.join()


def audit_mag(path, finish, stats, *, ready_us=None, strict=False, emit=None):
    """Check MCU observations. These cannot prove the ADC lost exactly zero conversions."""
    _check(
        stats["sealed"]
        and finish["sealed"]
        and not stats["fault"]
        and not finish["fault"]
        and all(stats[k] == finish[k] for k in ("session", "generation", "divisor"))
        and stats["mode"] == 8
        and stats["slv0_ctrl"] in (0x81, 0x89)
        and stats["delay_ctrl"] & 0x81 == 0x80
        and stats.get("unread", 0) == 0
        and stats["observations"] == stats["published"] > 1,
        "Unsealed or inconsistent magnetic capture",
    )
    _check(
        not any(stats[k] for k in ("dor", "hofl", "bus_errors", "incomplete"))
        and stats["status"] & ~1 == 0,
        "Magnetic overrun, overflow, bus or read-window fault",
    )
    _check(
        0 < stats["age_count"] <= stats["polls"]
        and 0 <= stats["age_over_20ms"] * 100 <= stats["age_count"]
        and 0 <= stats["poll_us"] - stats["latest_us"] <= stats["max_age_us"] <= 30000,
        "Stale magnetic observations",
    )
    limit = max(18000, 2000 * finish["divisor"])
    suspect = 0
    first = last = n = max_gap = 0
    with Path(path).open(newline="") as source:
        rows = csv.reader(source)
        _check(next(rows, None) == MAG_HEADER, "Unexpected magnetic CSV header")
        for row in rows:
            session, generation, index, us, x, y, z, status = map(int, row)
            _check(
                session == finish["session"]
                and generation == finish["generation"]
                and index == n
                and us > last
                and status == 1
                and all(-32768 <= a <= 32767 for a in (x, y, z)),
                "Invalid magnetic observation",
            )
            if emit is not None:
                emit(us, x, y, z)
            if n:
                max_gap = max(max_gap, us - last)
                suspect += us - last > limit
            else:
                first = us
            n += 1
            last = us
    _check(
        n == stats["published"]
        and last == stats["latest_us"]
        and 0 <= first - finish["first_us"] <= 30000
        and 0 <= stats["poll_us"] - finish["last_us"] <= 30000
        and max_gap <= 30000,
        "Magnetic coverage or count mismatch",
    )
    _check(
        not strict or not suspect, f"Suspect magnetic gap: {max_gap} us > {limit} us"
    )
    if ready_us is not None:
        _check_first_mag(first, finish["first_us"], ready_us)
    hz = (n - 1) * 1e6 / (last - first)
    _check(95 <= hz <= 105, "Unexpected magnetic rate")
    return dict(
        rows=n,
        measured_hz=hz,
        max_gap_us=max_gap,
        gap_limit_us=limit,
        suspect_gaps=suspect,
        raw_sha256=_sha(path),
        diagnostics=stats,
    )


def probe_clock(gripper, count=3):
    """Call from a control thread. Record the complete RTT bracket for every request."""
    out = []
    for _ in range(count):
        request = struct.pack("<Q", secrets.randbits(64) or 1)
        left = time.monotonic_ns()
        ack = gripper.transport.send_cmd(Cmd.TimeSession, request, 500)
        right = time.monotonic_ns()
        _check(not ack.is_nack and len(ack.data) == 16, "Invalid TimeSession reply")
        us, session = struct.unpack("<QQ", bytes(ack.data))
        out.append([left, right, us, session])
    return out


def probe_stream_clock(gripper):
    """Collect one bounded burst, retaining every TimeSession RTT bracket.

    A serial stall can span three consecutive probes. Stagger extra requests
    across exchange periods only when no short bracket was found. The 400 us
    target controls acquisition effort, never the clock acceptance budget.
    """
    started = time.monotonic()
    rows = probe_clock(gripper)
    for delay in (0.0007, 0.0013, 0.0023, 0.0037):
        if min(r[1] - r[0] for r in rows) <= 400_000:
            break
        # Do not schedule more bursts if the link is already blocked.
        if time.monotonic() - started + delay >= 0.025:
            break
        time.sleep(delay)
        rows.extend(probe_clock(gripper))
    _check(all(p[3] == rows[0][3] for p in rows), "Clock session changed within burst")
    return rows


def record_raw_clock(cap):
    """Record the local slew reference without adding serial transactions."""
    if not hasattr(time, "CLOCK_MONOTONIC_RAW"):
        return
    cap["host_raw_required"] = True
    readings = cap.setdefault("host_raw_clock", [])
    previous = readings[-1] if readings else None
    for attempt in range(_RAW_ATTEMPTS):
        a = time.monotonic_ns()
        raw = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
        b = time.monotonic_ns()
        probe = [(a + b) // 2, raw, b - a]
        _check(0 <= a <= b and raw >= 0, "Invalid host RAW clock order")
        if previous is not None:
            _check_raw_interval(previous, probe)
        if b - a <= _RAW_MAX_WIDTH_NS:
            # The retained samples must pass the original slew budget on
            # their own, regardless of any wide intermediate bracket.
            if attempt and readings:
                _check_raw_interval(readings[-1], probe)
            readings.append(probe)
            return
        cap.setdefault("host_raw_retries", []).append([len(readings), *probe])
        previous = probe
    raise ValueError(f"Host RAW retry budget exhausted at probe {len(readings)}")


def wall_probe():
    a = time.monotonic_ns()
    b = time.time_ns()
    c = time.monotonic_ns()
    return [(a + c) // 2, b, c - a]


def utc_offset(probes, limit_ns=1_000_000):
    """One common UTC epoch for both devices, video and host-stamped anchors."""
    return _host_utc(probes, limit_ns)["offset_ns"]


def _host_utc(probes, limit_ns=1_000_000):
    """Keep the support of the accepted brackets, including on offline replay."""
    offsets = []
    times = []
    rejected = 0
    previous = None
    for mono, wall, width in probes:
        _check(
            all(type(x) is int for x in (mono, wall, width))
            and 0 <= mono < 2**63
            and 0 < wall < 2**63
            and (previous is None or mono > previous)
            and width >= 0,
            "Invalid host UTC probe or monotonic clock reset",
        )
        if width <= limit_ns:
            offsets.append(wall - mono)
            times.append(mono)
        else:
            rejected += 1
        previous = mono
    _check(
        len(offsets) >= 2 and max(offsets) - min(offsets) <= limit_ns,
        "Host UTC step or insufficient stable probes",
    )
    return dict(
        offset_ns=statistics.median_low(offsets),
        first_mono_ns=times[0],
        last_mono_ns=times[-1],
        accepted=len(times),
        rejected=rejected,
        offset_span_ns=max(offsets) - min(offsets),
        max_gap_ns=max(b - a for a, b in zip(times, times[1:])),
        limit_ns=limit_ns,
    )


def _anchor_time(host, mono_ns, utc_ns):
    """Resolve one explicit time domain without guessing units by magnitude."""
    _check(
        (mono_ns is None) != (utc_ns is None),
        "Supply exactly one world anchor in host MONOTONIC or Unix UTC ns",
    )
    is_utc = utc_ns is not None
    value = utc_ns if is_utc else mono_ns
    _check(type(value) is int and 0 < value < 2**63, "Invalid world anchor ns")
    if is_utc:
        mono_ns = value - host["offset_ns"]
    else:
        utc_ns = value + host["offset_ns"]
    _check(
        0 < utc_ns < 2**63 and host["first_mono_ns"] <= mono_ns <= host["last_mono_ns"],
        "World anchor outside accepted UTC probes. Check recording, clock domain and ns units",
    )
    return {"time_ns": utc_ns}, dict(
        input_domain="unix_utc_ns" if is_utc else "host_monotonic_ns",
        input_ns=value,
        mono_ns=mono_ns,
    )


class ImuWriter:
    """Start before subscribing. Unsubscribe/drain the SDK before closing.
    A failed writer never blocks the callback or silently loses data.
    """

    def __init__(self, path, capacity=20000):
        _check(capacity > 0, "Invalid IMU queue size")
        self.queue = queue.Queue(capacity)
        self.count = 0
        self.error = None
        self.closed = False
        self.file = Path(path).open("x", buffering=512 * 1024, newline="")
        self.thread = threading.Thread(target=self._save, daemon=True)
        self.thread.start()

    def __call__(self, sample):
        if self.closed:
            self.error = RuntimeError("Late IMU callback")
        elif self.error is None:
            try:
                self.queue.put_nowait((sample, time.monotonic_ns()))
            except queue.Full:
                self.error = RuntimeError("IMU writer queue full")

    def _save(self):
        try:
            with self.file as f:
                w = csv.writer(f, lineterminator="\n")
                w.writerow(HEADER)
                while (pair := self.queue.get()) is not None:
                    x, now = pair
                    w.writerow(
                        [
                            x.seq,
                            x.mcu_timestamp_us,
                            round(x.host_time * 1e9),
                            now,
                            x.boot_session_id,
                            x.valid_flag,
                            int(x.timestamp_is_64bit),
                            int(x.timestamp_valid),
                            int(x.timestamp_discontinuity),
                            *x.accel_mps2,
                            *x.gyro_radps,
                            *x.accel_raw,
                            *x.gyro_raw,
                            x.accel_fs,
                            x.gyro_fs,
                            x.saturation_mask,
                            x.temperature_c,
                            self.count,
                        ]
                    )
                    self.count += 1
                f.flush()
                os.fsync(f.fileno())
        except Exception as exc:
            self.error = exc

    def close(self):
        if not self.closed:
            self.closed = True
            while self.thread.is_alive():
                try:
                    self.queue.put(None, timeout=0.1)
                    break
                except queue.Full:
                    continue
            self.thread.join()
        if self.error is not None:
            raise RuntimeError("IMU write incomplete") from self.error
        return self.count

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def _sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def _json(path, obj):
    path.write_text(
        json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf8",
    )


def expected_firmware(config, role):
    if role == "slave" and "slave_commit" in config:
        return config["slave_commit"]
    return config["firmware_commit"]


def verify_repeat_trace(info):
    """Cross-check optional, sealed op 12. Equality by itself is not loss."""
    b = info["finish"]
    t = info.get("repeat_trace")
    _check(
        isinstance(t, dict)
        and t["version"] == 1
        and t["session"] == b["session"]
        and t["generation"] == b["generation"]
        and t["divisor"] == b["divisor"]
        and t["flags"] == b["flags"] == 3
        and not any(
            t[k] for k in ("reason", "fault_us", "pending_edges", "fifo_records")
        )
        and t["records"] >= b["published"] + b["warmup"]
        and all(
            t["records"] == src["paired"]
            for src in (info.get("capture_trace"),)
            if isinstance(src, dict)
        )
        and all(
            t["records"] == src["drdy_events"]
            for src in (info.get("trace"),)
            if isinstance(src, dict)
        )
        and 0 <= t["duplicates"] < t["records"]
        and 0 < t["max_run"] <= t["duplicates"] + 1
        and t["window_records"] == (t["records"] - 1) % 1024 + 1
        and 0 <= t["window_duplicates"] <= min(t["window_records"], t["duplicates"])
        and 0 <= t["warnings"] <= (t["records"] + 1023) // 1024
        and (
            0 < t["warning_us"] <= b["last_us"]
            and 8 <= t["warning_records"] <= min(1024, t["records"])
            and t["warning_duplicates"] <= min(t["warning_records"], t["duplicates"])
            and t["warning_duplicates"] * 5 > t["warning_records"]
            if t["warnings"]
            else not any(
                t[k] for k in ("warning_us", "warning_records", "warning_duplicates")
            )
        ),
        f"Invalid six-axis repeat evidence: {t}",
    )


def verify_ag_startup(info, sealed):
    """Match immutable qualification evidence with the actual V3 boundary."""
    b = info["finish" if sealed else "start"]
    a = info.get("ag_startup" if sealed else "initial_ag_startup")
    _check(
        isinstance(a, dict)
        and a["version"] == 1
        and a["state"] == 2
        and a["generation"] == b["generation"]
        and a["session"] == b["session"]
        and a["flags"] == b["flags"] == (3 if sealed else 1)
        and a["warmup"] == b["warmup"] == (127 + b["divisor"]) // b["divisor"]
        and 0 < a["start_us"] < a["ready_us"] == b["first_us"]
        and 0 <= a["recovery_us"] < a["ready_us"] - a["start_us"] < 2100000
        and 0 <= a["fifo_errors"] == a["attempts"] - 1 <= 3
        and (
            a["first_reason"] in (6, 9, 16)
            and a["last_reason"] in (6, 9, 16)
            and (a["fifo_errors"] > 1 or a["first_reason"] == a["last_reason"])
            and a["start_us"] <= a["first_fault_us"] < a["ready_us"]
            and a["recovery_us"] > 0
            if a["fifo_errors"]
            else not any(
                a[k]
                for k in (
                    "first_reason",
                    "last_reason",
                    "first_fault_us",
                    "recovery_us",
                    "discarded",
                    "records",
                    "edges",
                    "duplicates",
                )
            )
        ),
        f"Six-axis startup did not qualify: {a}",
    )
    if sealed:
        _check(
            a == dict(info["initial_ag_startup"], flags=3),
            "Six-axis startup evidence changed",
        )


def verify_live_imu(record, start):
    """In-flight samples may be pending. Latched errors are never transient."""
    status = record["status"]
    for key in ("status", "guard_trace", "capture_trace", "pair_trace", "trace"):
        src = record[key]
        _check(
            src["generation"] == start["generation"]
            and src["session"] == start["session"]
            and (key == "trace" or src["flags"] == 1),
            f"Unexpected live {key} epoch: {src}",
        )
    for key, counters in (
        ("status", "read_errors fifo_overflows queue_drops"),
        ("guard_trace", "edge_faults config_fault"),
        ("capture_trace", "overcaptures dma_errors overruns time_errors pair_errors"),
        (
            "pair_trace",
            "first_error gap_slots early late extra missing stalled after_count",
        ),
        (
            "trace",
            "reinit_count fifo_restarts spi_errors event_overflows model_records drdy_late drdy_missed clock_bounds",
        ),
    ):
        _check(
            not any(record[key][k] for k in counters.split()),
            f"Live {key} fault: {record[key]}",
        )
    _check(
        status["first_us"] == start["first_us"]
        and status["divisor"] == start["divisor"]
        and record["capture_trace"]["arms"] == record["capture_trace"]["source"] == 1
        and record["trace"]["config_valid"],
        "Unexpected IMU restart or configuration",
    )


def _verify_hardware(info):
    hw = info.get("capture_trace")
    b, d = info["finish"], info["trace"]
    _check(isinstance(hw, dict), "Missing hardware capture evidence")
    _check(
        hw.get("version") == hw.get("source") == hw.get("arms") == 1
        and hw.get("flags") == 3
        and hw.get("generation") == b["generation"]
        and hw.get("session") == b["session"]
        and "warmup" in b
        # Paired/DRDY counters cover raw FIFO records plus warmup. From
        # firmware 1.3.4.13 the published/valid_records counters cover emitted
        # MCU-grid frames, so a fast chip can leave extra raw records unpaired
        # to published frames. Raw pairing still cannot be below emitted+warmup.
        and hw.get("paired") == d["drdy_events"]
        and hw["paired"] >= b["valid_records"] + b["warmup"]
        and 0 <= hw.get("edges", -1) - hw["paired"] <= 64
        and 0 < hw.get("peak_pending", 0) <= 128
        and 0 <= hw.get("max_age_us", -1) <= 20000
        and d.get("model_records") == 0
        and not any(d[k] for k in ("drdy_late", "drdy_missed", "clock_bounds"))
        and all(
            hw.get(key) == 0
            for key in (
                "overcaptures",
                "dma_errors",
                "overruns",
                "time_errors",
                "pair_errors",
            )
        ),
        "Invalid hardware capture or FIFO pairing",
    )


def _mag_paths(expected, divisor):
    _check(
        1 <= divisor <= 11 and expected in ("shadow", "fifo"), "Invalid magnetic path"
    )
    if expected == "fifo":
        return (3,)
    # D4..11 can be status-gated (current) or continuous (legacy).
    # Bind all pages to the actual firmware path, not the requested divider.
    return (1,) if divisor <= 3 else (1, 2)


def verify_mag_path(trace, guard, expected, divisor, generation, session, sealed):
    """Bind an optional A/B experiment to actual device state, not its filename."""
    paths = _mag_paths(expected, divisor)
    _check(
        isinstance(trace, dict)
        and isinstance(guard, dict)
        and trace.get("version") == 1
        and trace.get("path") in paths
        and guard.get("mag_fifo") == int(expected == "fifo")
        and trace.get("generation") == guard.get("generation") == generation
        and trace.get("session") == guard.get("session") == session
        and trace.get("flags") == guard.get("flags") == (3 if sealed else 1)
        and 1 <= trace.get("flush_reads", 0) <= 3
        and trace.get("start_us", 0) > 0,
        "Missing or mismatched magnetic path, startup or session evidence",
    )


def _startup_identity(s, path, generation, session, sealed):
    _check(
        isinstance(s, dict)
        and s.get("version") == 1
        and s.get("path") == path
        and s.get("flags") == (3 if sealed else 1)
        and s.get("generation") == generation
        and s.get("session") == session
        and s.get("state") in (1, 2, 3, 4),
        f"Wrong magnetic startup state or session: {s}",
    )


def _startup_ready(s):
    if s.get("state") == 4:
        stage = "clear" if not s.get("clear_us") else "first observation"
        elapsed = s.get("failed_us", 0) - s.get("start_us", 0)
        raise ValueError(
            f"Magnetic startup failed during {stage} after {elapsed} us "
            f"(reason={s.get('reason')}, DOR={s.get('dor_events')}, "
            f"recovered={s.get('dor_recoveries')}): {s}"
        )
    _check(
        s["state"] == 3
        and s.get("reason") == s.get("failed_us") == 0
        and 0 < s.get("start_us", 0) <= s.get("clear_us", 0) < s.get("ready_us", 0)
        and s["ready_us"] - s["start_us"] < 50000
        and s.get("startup_polls", 0) > 0
        and 0
        <= s.get("dor_recoveries", -1)
        == s.get("dor_events", -1)
        <= s.get("dor_polls", -1)
        <= s["startup_polls"]
        and 0 <= s.get("retries", -1) <= min(3, s["dor_events"])
        and not s.get("startup_status", -1) & ~11
        and bool(s["startup_status"] & 2)
        == bool(s["dor_polls"])
        == bool(s["dor_events"])
        and s.get("live_events") == s.get("live_recoveries") == 0,
        f"Magnetic startup failed, late or dirty: {s}",
    )


_MAG_IO_NAMES = (
    "ok",
    "identity",
    "completion",
    "aux bus",
    "unstable mode",
    "mode verification",
    "live DOR",
    "overflow",
    "duplicate window",
    "gap",
    "missing clear",
    "request timeout",
    "startup timeout",
    "retry limit",
)
_MAG_IO_STEPS = (
    "unknown",
    "mode probe",
    "mode recovery",
    "pre-read",
    "first sample",
    "live",
)


def verify_mag_io(info, divisor, sealed):
    """Check an explicitly requested A-path transaction snapshot against the same generation."""
    prefix = "" if sealed else "initial_"
    s = info[prefix + "mag_startup"]
    io = info.get(prefix + "mag_io")
    _check(isinstance(io, dict), "Missing magnetic I/O evidence")
    detail, step = io.get("detail", -1), io.get("step", -1)
    _check(
        io.get("version") == 1
        and io.get("divisor") == divisor
        and 1 <= divisor <= 11
        and io.get("generation") == s["generation"]
        and io.get("session") == s["session"]
        and io.get("flags") == s["flags"] == (3 if sealed else 1)
        and io.get("path") == s["path"]
        and io["path"] in _mag_paths("shadow", divisor)
        and 0 <= detail < len(_MAG_IO_NAMES)
        and 1 <= step < len(_MAG_IO_STEPS)
        and 0
        < io.get("begin_us", 0)
        <= io.get("mode_us", 0)
        <= io.get("flush_us", 0)
        == s["start_us"],
        f"Wrong magnetic I/O identity or timeline: {io}",
    )
    if detail:
        raise ValueError(
            f"Magnetic I/O failed during {_MAG_IO_STEPS[step]} ({_MAG_IO_NAMES[detail]}) "
            f"at {io['event_us'] - io['begin_us']} us from configuration: {io}"
        )
    writes, checks = io.get("writes"), io.get("checks", 0)
    _check(
        not io.get("event_us", -1)
        and step in (4, 5)
        and io.get("valid", 0) & 21 == 21
        and not io["valid"] & ~31
        and io.get("mode") == 8
        and io.get("who") == 9
        and io.get("slv4_reg") == 0x18
        and io.get("mst_status", 0) & 0x71 == 0x40
        and not io.get("slv4_ctrl", -1) & 0x80
        and not io.get("poll_status", -1) & 0x21
        and (
            (writes == 0 and not io["valid"] & 2 and 2 <= checks <= 4)
            or (
                writes == 2
                and io["valid"] & 2
                and 4 <= checks <= 8
                and io.get("cross_mode") in (0, 1, 2, 4, 6)
            )
        )
        and (checks != 2 or io.get("first_mode") == io.get("second_mode") == 8)
        and (
            (io.get("slv0_ctrl") == 0x89 and (io["path"] == 1 or io["valid"] & 8))
            or (io["path"] == 1 and io.get("slv0_ctrl") == 0x81 and not io["valid"] & 8)
        )
        and 0 <= io.get("empty_reads", -1) <= io.get("full_reads", -1)
        and 0 <= io.get("accepted", -1) <= io["full_reads"] - io["empty_reads"],
        f"Unverified magnetic mode or counters: {io}",
    )
    if sealed:
        start = info["initial_mag_io"]
        m = info["magnetic"]
        _check(
            all(
                io[k] == start[k]
                for k in (
                    "path",
                    "divisor",
                    "session",
                    "generation",
                    "begin_us",
                    "mode_us",
                    "flush_us",
                    "checks",
                    "writes",
                    "first_mode",
                    "second_mode",
                    "cross_mode",
                    "who",
                    "mst_status",
                    "slv4_ctrl",
                    "slv4_reg",
                    "slv4_di",
                )
            )
            and all(
                io[k] >= start[k] for k in ("full_reads", "empty_reads", "accepted")
            )
            and io["accepted"] == m["observations"] == m["published"] > 0,
            "Magnetic I/O startup changed or counts differ at seal",
        )


def wait_mag_startup(imu, status, expected, divisor, info, *, require_io=False):
    """Poll outside callbacks. Host command allowance is separate from MCU time."""
    paths = _mag_paths(expected, divisor)
    path = None
    deadline = time.monotonic() + 0.5
    while True:
        report = imu.mag_startup(status.generation)
        s = info["initial_mag_startup"] = {
            k: getattr(report, k)
            for k in (
                "version path flags generation session start_us clear_us ready_us failed_us "
                "startup_polls dor_polls dor_events dor_recoveries live_events live_recoveries "
                "state reason startup_status retries"
            ).split()
        }
        info["mag_startup_checks"] = info.get("mag_startup_checks", 0) + 1
        if path is None:
            _check(s["path"] in paths, f"Wrong magnetic startup path: {s}")
            path = s["path"]
        _startup_identity(s, path, status.generation, status.session, False)
        if s["state"] in (3, 4):
            if require_io:
                page = imu.mag_io(status.generation)
                info["initial_mag_io"] = {
                    k: getattr(page, k)
                    for k in dir(page)
                    if not k.startswith("_") and isinstance(getattr(page, k), int)
                }
                verify_mag_io(info, divisor, False)
            _startup_ready(s)
            return
        _check(time.monotonic() < deadline, f"Magnetic startup timed out: {s}")
        time.sleep(0.004)


def verify_mag_startup(info, sealed):
    trace = info["mag_trace" if sealed else "initial_mag_trace"]
    s = info.get("mag_startup" if sealed else "initial_mag_startup")
    _startup_identity(s, trace["path"], trace["generation"], trace["session"], sealed)
    _startup_ready(s)
    _check(
        s["start_us"] == trace["start_us"]
        and s["ready_us"] == trace.get("first_sample_us")
        and not any(
            trace.get(k, -1)
            for k in ("first_reason", "window_reason", "first_fault_us", "window_us")
        ),
        f"Magnetic startup and observation trace disagree: {trace}",
    )
    if sealed:
        _check(
            s == dict(info["initial_mag_startup"], flags=3),
            "Magnetic startup evidence changed",
        )


def _verify_mag_trace(cap, info):
    b = info["finish"]
    for sealed in (False, True):
        trace = info.get("mag_trace" if sealed else "initial_mag_trace")
        guard = info.get("guard_trace" if sealed else "initial_guard")
        verify_mag_path(
            trace,
            guard,
            cap["mag_path"],
            b["divisor"],
            b["generation"],
            b["session"],
            sealed,
        )
        if cap.get("require_mag_startup"):
            if cap.get("require_mag_io"):
                verify_mag_io(info, b["divisor"], sealed)
            verify_mag_startup(info, sealed)
    start, trace = info["initial_mag_trace"], info["mag_trace"]
    _check(
        all(
            trace[k] == start[k]
            for k in (
                "path",
                "start_us",
                "flush_reads",
                "flush_elapsed_us",
                "flush_status",
            )
        ),
        "Magnetic start changed during capture",
    )
    if cap.get("require_mag_history"):
        pending = info["guard_trace"].get("mag_pending")
        gated = trace["path"] == 1
        _check(
            pending in (0, 1)
            and (gated or not pending)
            and info["magnetic"].get("slv0_ctrl")
            == (0x81 if gated and not pending else 0x89),
            "Inconsistent magnetic window at seal",
        )
        _check(
            all(
                x.get(k) == 0
                for x in (start, trace)
                for k in (
                    "first_reason",
                    "window_reason",
                    "first_fault_us",
                    "window_us",
                )
            )
            and trace["start_us"]
            <= trace.get("first_sample_us", 0)
            <= info["magnetic"]["latest_us"]
            and trace.get("max_records", 0) > 0,
            f"Magnetic fault or no fresh sample: {trace}",
        )


def _verify_guard(info, magnetic):
    g, b = info.get("guard_trace"), info["finish"]
    _check(
        isinstance(g, dict)
        and g.get("version") == g.get("source") == 1
        and g.get("flags") == 3
        and g.get("generation") == b["generation"]
        and g.get("session") == b["session"]
        and g.get("checks", 0) // 17 == g.get("sweeps", 0) >= 1
        and g.get("reserved") == 0
        and g.get("config_fault") == g.get("edge_faults") == g.get("fault_us") == 0
        and g.get("mag_fifo") in (0, 1)
        and g.get("mag_pending") in (0, 1)
        and not (g["mag_fifo"] and g["mag_pending"])
        and g.get("mag_ambiguous", -1) >= 0
        and info["trace"].get("clock_locked") == 1,
        "Invalid or missing IMU guard evidence",
    )
    if magnetic:
        _check(not g["mag_ambiguous"], "Ambiguous magnetic observation")


def _verify_pairing(info):
    pair, b = info.get("pair_trace"), info["finish"]
    _check(
        isinstance(pair, dict)
        and pair.get("version") == 1
        and pair.get("flags") == 3
        and pair.get("generation") == b["generation"]
        and pair.get("session") == b["session"]
        and pair.get("waits") == pair.get("recovered")
        and pair.get("waits", -1) >= 0
        and 0 < pair.get("max_dt_us", 0) <= 2100000 * b["divisor"] // 1125
        and all(
            pair.get(k) == 0
            for k in (
                "first_error",
                "early",
                "late",
                "after_count",
                "extra",
                "missing",
                "stalled",
                "gap_slots",
            )
        ),
        "Invalid or missing TIM1 pair trace",
    )


def inspect_partial(path, divisor=1):
    """Stream a failed raw CSV for diagnosis only. Never generate a valid export."""
    _check(1 <= divisor <= 11, "Invalid divisor")
    n = seq_errors = time_errors = too_short = 0
    prior = seq = first = None
    histogram = {}
    gaps = []
    maximum = 0
    with Path(path).open(newline="") as stream:
        reader = csv.DictReader(stream)
        _check(reader.fieldnames == HEADER, "Unexpected IMU record header")
        for row in reader:
            us, current = int(row["mcu_us"]), int(row["seq"])
            if not n:
                first = us
            else:
                dt = us - prior
                seq_errors += int(current != (seq + 1) % 65536)
                maximum = max(maximum, dt)
                if dt < 500000 * divisor // 1125 or dt > 2100000 * divisor // 1125:
                    time_errors += 1
                    too_short += int(dt < 500000 * divisor // 1125)
                    if len(gaps) < 32:
                        gaps.append(
                            {"seq": current, "elapsed_us": us - first, "dt_us": dt}
                        )
                else:
                    histogram[dt] = histogram.get(dt, 0) + 1
            prior, seq = us, current
            n += 1
    count = sum(histogram.values())
    period = sum(k * v for k, v in histogram.items()) / count if count else None
    return {
        "diagnostic_only": True,
        "rows": n,
        "seq_errors": seq_errors,
        "time_errors": time_errors,
        "too_short": too_short,
        "max_dt_us": maximum,
        "first_anomalies": gaps,
        "measured_hz": (n - 1) * 1e6 / (prior - first)
        if n > 1 and prior > first
        else None,
        "estimated_empty_slots": max(0, round((prior - first) / period) - (n - 1))
        if period and not too_short
        else None,
    }


def _resolved_profile(trace):
    a, g = trace["accel_cfg"], trace["gyro_cfg"]
    return dict(
        accel_g=2 << ((a >> 1) & 3),
        gyro_dps=250 << ((g >> 1) & 3),
        accel_dlpf=a >> 3,
        gyro_dlpf=g >> 3,
    )


def _verify_profile(cap, info):
    if "imu_profile" not in cap:
        _check(
            "initial_profile" not in info and "final_profile" not in info,
            "Missing requested IMU settings",
        )
        return
    from . import ImuProfile

    p = ImuProfile(**cap["imu_profile"])
    d = cap["divisor"]
    p.validate(d)
    auto = 0 if d == 1 else 2 if d <= 3 else 3 if d <= 8 else 4
    expected = dict(
        accel_g=p.accel_g,
        gyro_dps=p.gyro_dps,
        accel_dlpf=auto if p.accel_dlpf == -1 else p.accel_dlpf,
        gyro_dlpf=auto if p.gyro_dlpf == -1 else p.gyro_dlpf,
    )
    trace = info["trace"]
    _check(
        expected == _resolved_profile(trace)
        and trace["accel_cfg"] & 1
        and trace["gyro_cfg"] & 1,
        "Requested IMU profile differs from device registers",
    )
    status = info["finish"]
    for key in ("initial_profile", "final_profile"):
        r = info.get(key, {})
        _check(
            r.get("profile") == expected
            and r["divisor"] == d
            and r["generation"] == status["generation"]
            and r["session"] == status["session"]
            and status["first_us"] <= r["sample_us"] <= status["last_us"]
            and 0 <= r["mag_us"] <= r["sample_us"]
            and not r["mag_status"] & ~0x0B
            and r["mag_valid"] == bool(r["mag_us"] and not r["mag_status"] & 8)
            and len(r["mag_raw"]) == len(r["mag_uT"]) == 3
            and all(type(v) is int and -32768 <= v <= 32767 for v in r["mag_raw"])
            and all(math.isfinite(v) for v in r["mag_uT"])
            and (key != "final_profile" or r["sample_us"] == status["last_us"]),
            "IMU profile snapshot mismatch",
        )


def _verify_segment(cap, role, *, verify_shared_rate=False):
    info = cap[role]
    a, b, d = info["start"], info["finish"], info["trace"]
    _check(cap["imu_format"] == 3 and 1 <= cap["divisor"] <= 11, "Require native V3")
    _verify_profile(cap, info)
    if cap.get("require_repeat_trace"):
        verify_repeat_trace(info)
    if cap.get("require_ag_startup"):
        verify_ag_startup(info, False)
        verify_ag_startup(info, True)
        verify_live_imu(info["before_video"], a)
    _check(
        b["ready"]
        and b["sealed"]
        and not b["fault"]
        and b["generation"]
        and a["generation"] == b["generation"] == d["generation"]
        and a["session"] == b["session"] == d["session"],
        "Unsealed or discontinuous segment",
    )
    _check(
        b["divisor"] == cap["divisor"]
        and d["config_valid"]
        and d["accel_div"] == d["gyro_div"] == b["divisor"] - 1
        and d["odr_align"] == 1
        and d["version"] == 1
        and d["role"] == (1 if role == "master" else 2)
        and d["build_id"] == expected_firmware(cap, role)
        and len(d["build_id"]) == 40,
        "Firmware or sensor configuration mismatch",
    )
    _check(
        b["valid_records"] == b["published"] == cap["counts"][role] > 1
        and not info["callback_errors"]
        and not any(b[k] for k in ("queue_drops", "fifo_overflows", "read_errors"))
        and not d["queue_pending"],
        "Incomplete IMU stream",
    )
    for key in (
        "queue_dropped",
        "control_queue_dropped",
        "callback_exceptions",
        "crc_errors",
        "ack_timeouts",
    ):
        if "transport_before" in info:
            _check(
                info["transport_after"][key] == info["transport_before"][key],
                "Transport fault: " + key,
            )
    _check(
        not any(
            d[k]
            for k in ("spi_errors", "fifo_restarts", "event_overflows", "reinit_count")
        ),
        "Sensor transport failure or restart",
    )
    _check(
        d["drdy_events"] > 0
        and d["period_q8"] > 0
        and d["queue_capacity"] > 0
        and d["queue_high_water"] <= d["queue_capacity"],
        "Missing IMU timing or queue evidence",
    )
    strict = cap.get("strict_imu", False)
    _check(type(strict) is bool, "Invalid strict_imu setting")
    six_only = cap.get("six_axis_only", False)
    _check(
        type(six_only) is bool
        and (not six_only or (strict and cap.get("require_mag_history") is False)),
        "Invalid six-axis-only selection",
    )
    startup = cap.get("require_mag_startup", False)
    _check(
        type(startup) is bool
        and (
            not startup
            or (strict and cap.get("require_mag_history") is True and "mag_path" in cap)
        ),
        "Magnetic startup requires strict history and path",
    )
    require_io = cap.get("require_mag_io", False)
    _check(
        type(require_io) is bool
        and (not require_io or (startup and cap["mag_path"] == "shadow")),
        "Magnetic I/O requires verified shadow startup",
    )
    if d.get("model_records") and "warmup" in b:
        _check(
            d["drdy_events"] >= b["valid_records"] + b["warmup"]
            and not d["drdy_missed"],
            "DRDY loss or FIFO counts differ",
        )
    pairing = (
        strict
        or (role == "master" and cap.get("require_pair_trace"))
        or "pair_trace" in info
    )
    if (
        pairing
        or (role == "master" and cap.get("require_tim1"))
        or "capture_trace" in info
    ):
        _verify_hardware(info)
    if pairing:
        _verify_pairing(info)
    if "mag_path" in cap:
        _verify_mag_trace(cap, info)
    if strict or "guard_trace" in info:
        _verify_guard(info, cap.get("require_mag_history"))
    if "exchange" in info:
        _check(
            not any(
                info["exchange"][k]
                for k in (
                    "records_dropped" if role == "master" else "imu_dropped",
                    "malformed",
                    "timeouts",
                    "nacks",
                )
            ),
            "Exchange data loss",
        )
    try:
        options = {}
        if (
            "host_raw_clock" in cap
            or "host_raw_retries" in cap
            or cap.get("host_raw_required")
        ):
            _check(
                isinstance(cap.get("host_raw_clock"), list), "Invalid host RAW probes"
            )
            options["host_raw_clock"] = cap["host_raw_clock"]
        if verify_shared_rate:
            peer = cap["slave" if role == "master" else "master"]
            options["legacy_peer"] = (
                [peer["pre"], *peer["during"], peer["post"]],
                peer["finish"]["session"],
            )
        clock = ClockMap(
            [info["pre"], *info["during"], info["post"]], b["session"], **options
        )
        if "host_raw_retries" in cap:
            retries = cap["host_raw_retries"]
            _verify_raw_retries(cap["host_raw_clock"], retries)
            clock.report["validation_detail"].update(
                host_raw_retry_count=len(retries),
                host_raw_retry_max_ns=max((p[3] for p in retries), default=0),
            )
        return clock
    except ValueError as exc:
        raise ValueError(f"{role}: {exc}") from exc


def _export_samples(path, target, info, clock, offset, *, customer=False):
    status = info["finish"]
    trace = info["trace"]
    af = (trace["accel_cfg"] >> 1) & 3
    gf = (trace["gyro_cfg"] >> 1) & 3
    factors = [(2 << af) * 9.80665 / 32768] * 3 + [
        (250 << gf) * math.pi / (180 * 32768)
    ] * 3
    n = 0
    sums = [0.0] * 6
    squares = [0.0] * 6
    gravity = gyro2 = peak = 0.0
    intervals = {}
    dt_min, dt_max = 2**63, 0
    previous_us = previous_ns = None
    first_ns = None
    with path.open(newline="") as f, target.open("x", newline="") as out:
        reader = csv.DictReader(f)
        _check(reader.fieldnames == HEADER, "Unexpected IMU record header")
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(["time_ns", *AXES])
        for row in reader:
            us = int(row["mcu_us"])
            seq = int(row["seq"])
            ns = clock(us) + offset
            _check(
                int(row["sample_index"]) == n
                and seq == (status["first_seq"] + n) % 65536
                and int(row["session"]) == status["session"],
                "Sequence/session mismatch",
            )
            _check(
                0 < ns < 2**63
                and int(row["flags"]) & 3 == 3
                and row["is64"] == row["valid"] == "1"
                and row["discontinuity"] == "0",
                "Invalid timestamp or axes",
            )
            if n:
                dt = us - previous_us
                _check(
                    ns > previous_ns
                    and 500000 * status["divisor"] // 1125
                    <= dt
                    <= 2100000 * status["divisor"] // 1125,
                    "Time discontinuity",
                )
                intervals[dt] = intervals.get(dt, 0) + 1
                dt_min = min(dt_min, dt)
                dt_max = max(dt_max, dt)
            else:
                first_ns = ns
                _check(us == status["first_us"], "First timestamp mismatch")
            _check(
                int(row["accel_fs"]) == af and int(row["gyro_fs"]) == gf,
                "Range changed",
            )
            raw = [int(row[k]) for k in RAW]
            _check(
                not int(row["saturation_mask"])
                and all(-32768 < x < 32767 for x in raw),
                "Raw endpoint or clipping",
            )
            values = [float(row[k]) for k in AXES]
            if customer:
                _check(
                    math.isfinite(float(row["temperature_c"])),
                    "Invalid IMU temperature",
                )
            for i, (x, v, k) in enumerate(zip(raw, values, factors)):
                _check(
                    math.isfinite(v)
                    and math.isclose(x * k, v, rel_tol=3e-7, abs_tol=1e-8),
                    "Invalid SI conversion",
                )
                sums[i] += v
                squares[i] += v * v
            gravity += math.hypot(*values[:3])
            gyro = math.hypot(*values[3:])
            gyro2 += gyro * gyro
            peak = max(peak, gyro)
            writer.writerow([ns, *values])
            n += 1
            previous_ns, previous_us = ns, us
    _check(
        n == status["published"]
        and previous_us == status["last_us"]
        and seq == status["last_seq"],
        "Raw file truncated or wrong tail",
    )
    rate = (n - 1) * 1e6 / (previous_us - status["first_us"])
    _check(
        rate >= 100 and abs(rate * status["divisor"] / 1125 - 1) <= 0.05,
        "IMU rate outside test profile",
    )

    def interval_percentile(p):
        rank = math.ceil(p * (n - 1))
        for interval, k in sorted(intervals.items()):
            rank -= k
            if rank <= 0:
                return interval
        raise ValueError("Missing sample intervals")

    # Reopen after close so a full count in memory cannot certify a short file.
    with target.open(newline="") as saved:
        rows = csv.reader(saved)
        _check(next(rows) == ["time_ns", *AXES], "Wrong IMU columns")
        verified = last = 0
        for line in rows:
            stamp = int(line[0])
            _check(
                len(line) == 7 and stamp > last and (verified or stamp == first_ns),
                "Invalid saved IMU row",
            )
            verified += 1
            last = stamp
        _check(verified == n and last == previous_ns, "Saved IMU length mismatch")
    return dict(
        rows=n,
        verified_rows=verified,
        timing_warnings={
            k: trace[k]
            for k in ("drdy_late", "drdy_missed", "clock_bounds")
            if trace[k]
        },
        calibration_verified=bool(trace["calibration_valid"]),
        first_ns=first_ns,
        last_ns=previous_ns,
        measured_hz=rate,
        mapped_hz=(n - 1) * 1e9 / (previous_ns - first_ns),
        dt_min_us=dt_min,
        dt_p50_us=interval_percentile(0.50),
        dt_p95_us=interval_percentile(0.95),
        dt_p99_us=interval_percentile(0.99),
        gyro_mean_norm_radps=math.hypot(*sums[3:]) / n,
        dt_max_us=dt_max,
        gravity_mean_mps2=gravity / n,
        gyro_rms_radps=math.sqrt(gyro2 / n),
        gyro_peak_radps=peak,
        axis_mean=[s / n for s in sums],
        axis_std=[
            math.sqrt(max(0, q / n - (s / n) ** 2)) for s, q in zip(sums, squares)
        ],
        clock=clock.report,
        trace=trace,
        finish=status,
    )


def audit_images(root, role, *, create=False):
    """Create the initial JPEG manifest or verify all archived images in order."""
    root = Path(root)
    _check(role in ("master", "slave"), "Invalid image role")
    manifest = root / f"images_{role}.sha256"
    with (
        (root / f"frames_{role}.csv").open(newline="") as frames,
        manifest.open("x" if create else "r") as sums,
    ):
        for row in csv.DictReader(frames):
            path = root / f"images_{role}" / f"{int(row['seq'])}.jpg"
            data = path.read_bytes()
            _check(
                len(data) == int(row["bytes"]) and data[:2] == b"\xff\xd8",
                "Missing JPEG",
            )
            line = f"{hashlib.sha256(data).hexdigest()}  {path.relative_to(root)}"
            if create:
                print(line, file=sums)
            else:
                _check(sums.readline().rstrip() == line, "Image checksum mismatch")
        if not create:
            _check(not sums.readline(), "Unexpected image checksum")
    return _sha(manifest)


def _export_frames(path, target, offset, quality, window=None):
    max_gap = 0
    prev = seq = None
    soe = n = 0
    with path.open(newline="") as f, target.open("x", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(["seq", "time_ns", "v4l2_flags"])
        for row in csv.DictReader(f):
            i = int(row["seq"])
            ns = int(row["mono_ns"]) + offset
            flags = int(row["flags"])
            _check(
                flags & 0xE000 == 0x2000
                and not (flags & 0x40)
                and not int(row["error"])
                and int(row["bytes"]) > 0,
                "Invalid V4L2 frame or clock",
            )
            _check(
                prev is None or (i == (seq + 1) % 2**32 and ns > prev),
                "Video sequence or time gap",
            )
            _check(
                quality["first_ns"] <= ns <= quality["last_ns"],
                "IMU does not cover video",
            )
            if prev is not None:
                max_gap = max(max_gap, ns - prev)
                _check(
                    window is None or 16000000 <= ns - prev <= 50000000,
                    f"Video interval outside 16..50 ms at frame {i}: {ns - prev} ns",
                )
            if n == 0:
                quality["frame_first_ns"] = ns
            writer.writerow([i, ns, flags])
            soe += int(flags & 0x70000 == 0x10000)
            n += 1
            prev, seq = ns, i
    _check(n >= 2, "Missing video timestamps")
    if window is not None:
        start = window["start_ns"] + offset
        duration = window["seconds"]
        _check(
            duration > 0
            and 29 * duration <= n <= 31 * duration
            and 0 <= quality["frame_first_ns"] - start <= 50000000
            and 0 < start + duration * 1000000000 - prev <= 50000000,
            "Common camera window not covered",
        )
    quality.update(
        frames=n, soe_flags=soe, frame_last_ns=prev, frame_max_gap_ns=max_gap
    )


def _extrinsic(t):
    _check(
        isinstance(t, (list, tuple))
        and len(t) == 4
        and all(
            isinstance(r, (list, tuple))
            and len(r) == 4
            and all(type(x) in (int, float) and math.isfinite(x) for x in r)
            for r in t
        )
        and list(t[3]) == [0, 0, 0, 1],
        "Invalid T_cam_imu",
    )
    a, b, c = [r[:3] for r in t[:3]]
    cross = [
        a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3]
        for i in range(3)
    ]
    _check(
        all(abs(math.hypot(*v) - 1) < 1e-5 for v in (a, b, c))
        and abs(sum(x * y for x, y in zip(a, b))) < 1e-5
        and math.dist(c, cross) < 1e-5,
        "T_cam_imu must be a rigid right-handed transform",
    )


_NOISE_FIELDS = (
    "accelerometer_noise_density",
    "accelerometer_random_walk",
    "gyroscope_noise_density",
    "gyroscope_random_walk",
)


def _check_vio(binding, capture, role):
    """Require a measured, per-pair calibration for this sensor configuration."""
    vio = binding["vio"]
    required = {
        "serial",
        "camera_serial",
        "calibration_id",
        "profile",
        "rostopic",
        "timeshift_cam_imu",
        *_NOISE_FIELDS,
    }
    _check(
        isinstance(vio, dict) and set(vio) == required, f"{role}: Invalid VIO fields"
    )
    _check(
        vio["serial"] == binding["serial"]
        and vio["camera_serial"] == binding["camera_serial"]
        and isinstance(vio["calibration_id"], str)
        and vio["calibration_id"].strip(),
        f"{role}: VIO calibration mismatch",
    )
    expected = dict(
        _resolved_profile(capture[role]["trace"]), divisor=capture["divisor"]
    )
    profile = vio["profile"]
    _check(
        profile == expected and all(type(v) is int for v in profile.values()),
        f"{role}: VIO profile mismatch",
    )
    _check(
        isinstance(vio["rostopic"], str)
        and re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", vio["rostopic"]),
        f"{role}: Invalid VIO rostopic",
    )
    for key in (*_NOISE_FIELDS, "timeshift_cam_imu"):
        value = vio[key]
        _check(
            type(value) in (int, float)
            and abs(value) <= sys.float_info.max
            and (key == "timeshift_cam_imu" or value > 0),
            f"{role}: Invalid VIO {key}",
        )


def _export_vio(stage, item, vio, quality):
    # Kalibr defines t_imu = t_cam + shift. Preserve the original UTC timeline.
    shift = vio["timeshift_cam_imu"]
    _check(
        abs(shift) <= (quality["last_ns"] - quality["first_ns"]) / 1e9,
        "VIO time shift exceeds IMU duration",
    )
    delta = round(shift * 1_000_000_000)
    _check(
        quality["first_ns"] <= quality["frame_first_ns"] + delta
        and quality["frame_last_ns"] + delta <= quality["last_ns"],
        "VIO shifted frames outside paired IMU interval",
    )
    params = {k: vio[k] for k in _NOISE_FIELDS}
    params["update_rate"] = item["update_rate"]
    target = stage / Path(item["file"]).with_suffix(".yaml")
    # Explicit decimal point and exponent sign for YAML 1.1 and 1.2 readers.
    target.write_text(
        "".join(f"{k}: {v:.16e}\n" for k, v in params.items())
        + "rostopic: "
        + json.dumps(vio["rostopic"])
        + "\n",
        encoding="ascii",
    )
    item.update(
        timeshift_cam_imu=shift,
        timeshift_convention="t_imu = t_cam + timeshift_cam_imu (s)",
        timeshift_applied=False,
        kalibr_imu_file=target.name,
        vio_calibration=vio,
    )


def _check_bindings(capture, bindings):
    roles = ("master", "slave")
    _check(
        isinstance(bindings, dict) and set(bindings) == set(roles),
        "Missing wrist bindings",
    )
    for role in roles:
        b, info = bindings[role], capture[role]
        _check(
            isinstance(b, dict) and b.get("side") in ("left", "right"),
            f"{role}: Invalid wrist side",
        )
        for key, field in (("serial", "sn"), ("camera_serial", "camera_serial")):
            value = b.get(key)
            _check(
                isinstance(value, str) and value.strip() and value == info.get(field),
                f"{role}: Calibration {key} mismatch",
            )
        _extrinsic(b.get("T_cam_imu"))
        if "vio" in b:
            _check_vio(b, capture, role)
    if any("vio" in bindings[r] for r in roles):
        _check(
            all("vio" in bindings[r] for r in roles),
            "Both wrists require VIO calibration",
        )
        _check(
            bindings["master"]["vio"]["rostopic"]
            != bindings["slave"]["vio"]["rostopic"],
            "Duplicate VIO rostopic",
        )
    for key in ("side", "serial", "camera_serial"):
        _check(
            bindings["master"][key] != bindings["slave"][key], f"Duplicate wrist {key}"
        )


def _customer_evidence(source, capture):
    """Cross-check a sealed bench export when it exists. Never rewrite it."""
    _check(type(capture.get("images", False)) is bool, "Invalid images flag")
    if capture.get("strict_imu"):
        for role in ("master", "slave"):
            info = capture[role]
            for key in ("transport_before", "transport_after", "exchange"):
                _check(
                    isinstance(info.get(key), dict) and info[key],
                    f"{role}: Missing {key}",
                )
    slave = capture["slave"]
    if (
        capture.get("strict_imu")
        or "control_before" in slave
        or "control_after" in slave
    ):
        before = slave.get("control_before", {}).get("deadline_miss_count")
        after = slave.get("control_after", {}).get("deadline_miss_count")
        _check(
            type(before) is int and type(after) is int and before == after,
            "Missing control evidence or new control deadline miss",
        )
    bench = source / "derived"
    if not bench.exists():
        return None
    # Only read fixed filenames, never use a path supplied by the manifest.
    lines = (bench / "SHA256SUMS").read_text().splitlines()
    for name in ("capture.json", "quality.json"):
        _check(
            lines.count(f"{_sha(bench / name)}  {name}") == 1,
            f"Invalid bench checksum for {name}",
        )
    _check(
        json.loads((bench / "capture.json").read_text(encoding="utf8")) == capture,
        "Capture differs from original bench record",
    )
    return json.loads((bench / "quality.json").read_text(encoding="utf8"))


def _match_original(q, original):
    for key in ("raw_sha256", "frames_sha256"):
        _check(original.get(key) == q[key], f"Original {key} mismatch")
    if "magnetic" in q:
        _check(
            original.get("magnetic", {}).get("raw_sha256")
            == q["magnetic"]["raw_sha256"],
            "Original magnetic checksum mismatch",
        )


def _export_mag(source, target, info, clock, host, **checks):
    """Stream independent observations through the same validated clock as A/G."""
    first = last = max_gap = 0
    with target.open("x", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["time_ns", "mx", "my", "mz"])

        def emit(us, x, y, z):
            nonlocal first, last, max_gap
            mono = clock(us)
            ns = mono + host["offset_ns"]
            _check(
                host["first_mono_ns"] <= mono <= host["last_mono_ns"]
                and last < ns < 2**63,
                "Magnetic UTC outside host probes or non-increasing",
            )
            if last:
                max_gap = max(max_gap, ns - last)
            else:
                first = ns
            last = ns
            writer.writerow([ns, *(f"{v * 0.15:.2f}" for v in (x, y, z))])

        result = audit_mag(
            source, info["finish"], info["magnetic"], emit=emit, **checks
        )
    result.update(
        first_ns=first,
        last_ns=last,
        max_gap_ns=max_gap,
        mapped_hz=(result["rows"] - 1) * 1e9 / (last - first),
        csv_sha256=_sha(target),
    )
    return result


def export_wrist(
    source,
    destination,
    capture,
    *,
    bindings=None,
    world_anchor_mono_ns=None,
    world_anchor_utc_ns=None,
    export_mag=False,
    verify_shared_rate=False,
):
    """Publish both wrists together after validation. Keep the raw directory.
    In side-bound mode require per-device measured extrinsics and a host-stamped anchor.
    Pass the event on the recording host's monotonic timeline OR its Unix UTC
    equivalent from the same epoch. Neither argument accepts device or RAW time.
    Add vio to both bindings to validate time shifts and emit Kalibr IMU YAMLs.
    Set export_mag=True for separate, pre-compensation magnetometer UTC CSVs.
    This never certifies the head camera/IMU or supplies invented calibration values.
    """
    source, dest = Path(source), Path(destination)
    if dest.exists():
        raise FileExistsError(dest)
    roles = ("master", "slave")
    _check(type(export_mag) is bool, "Invalid export_mag switch")
    if export_mag:
        _check(
            capture.get("require_mag_history") is True and not verify_shared_rate,
            "Magnetic UTC export requires independent history and a verified clock",
        )
    _check(not capture.get("user_stopped"), "Interrupted capture")
    _check(all(capture[r].get("finish") for r in roles), "Unsealed capture")
    host = _host_utc(capture["host_clock"])
    offset = host["offset_ns"]
    anchored = world_anchor_mono_ns is not None or world_anchor_utc_ns is not None
    if verify_shared_rate:
        _check(
            bindings is None and not anchored,
            "Shared-rate replay is for bench diagnosis only",
        )
    if bindings is not None:
        _check_bindings(capture, bindings)
    metadata = dict(
        imu={},
        clock="Unix UTC ns",
        host_offset_ns=offset,
        host_clock=host,
        scope="wrists_only",
        strict_imu=capture.get("strict_imu", False),
        firmware_commit=capture["firmware_commit"],
        sdk_commit=capture["sdk_commit"],
        clock_mapping="piecewise_linear",
        exporter_sha256={
            name: _sha(Path(__file__).with_name(name))
            for name in ("imu_recording.py", "_imu_clock.py")
        },
        notes="One aligned six-axis FIFO record per row. Gravity retained. Only clock conversion uses interpolation. No resampled IMU values.",
    )
    if anchored or bindings is not None:
        metadata["world_anchor"], metadata["anchor_clock"] = _anchor_time(
            host, world_anchor_mono_ns, world_anchor_utc_ns
        )
    quality = {}
    _check(capture["master"]["sn"] != capture["slave"]["sn"], "Duplicate device")
    if verify_shared_rate:
        metadata["scope"] = "legacy_bench_diagnostic_only"
    original = None
    if bindings is not None or export_mag:
        original = _customer_evidence(source, capture)
        metadata["checked_against_bench"] = original is not None
        metadata["images_in_source"] = capture.get("images", False)
    clocks = {
        role: _verify_segment(capture, role, verify_shared_rate=verify_shared_rate)
        for role in roles
    }
    metadata["clock_mapping"] = clocks["master"].report["method"]
    for role, clock in clocks.items():
        b = capture[role]["finish"]
        _check(
            clock.lo <= b["first_us"] < b["last_us"] <= clock.hi,
            f"{role}: Sample outside clock probes",
        )
        if anchored or export_mag:
            # Both video intervals are checked against both IMUs below. Check
            # UTC coverage before reading potentially millions of raw rows.
            _check(
                host["first_mono_ns"] <= clock(b["first_us"])
                and clock(b["last_us"]) <= host["last_mono_ns"],
                f"{role}: UTC probes do not span the IMU recording",
            )
            _check(
                host["max_gap_ns"] <= clock.report["gap_limit_us"] * 1000,
                "UTC probe gap exceeds the device clock gap limit",
            )
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".imu-") as tmp:
        stage = Path(tmp)
        for role in roles:
            clock = clocks[role]
            info = capture[role]
            label = role
            item = dict(
                role=role,
                serial=info["sn"],
                firmware_commit=expected_firmware(capture, role),
                axes="device = (-chip_y, chip_x, chip_z)",
                units=["m/s^2", "rad/s"],
            )
            if bindings is not None:
                binding = bindings[role]
                item["camera_serial"] = info["camera_serial"]
                label = "umi_" + binding["side"]
                item.update(T_cam_imu=binding["T_cam_imu"])
            item["file"] = f"imu_{label}.csv"
            item["video_timestamps"] = f"video_{label}_timestamps.csv"
            item["clock_file"] = f"clock_{label}.csv"
            clock.write_audit(stage / item["clock_file"])
            raw = source / f"raw_{role}.csv"
            frames = source / f"frames_{role}.csv"
            q = _export_samples(
                raw,
                stage / item["file"],
                info,
                clock,
                offset,
                customer=bindings is not None,
            )
            window = capture.get("frame_window")
            if capture.get("require_frame_gate"):
                _check(
                    isinstance(window, dict)
                    and window["seconds"] == capture["seconds"]
                    and window[role]["stable"] >= 30,
                    "Missing camera warmup evidence",
                )
                q["frame_window"] = window
            _export_frames(frames, stage / item["video_timestamps"], offset, q, window)
            if capture.get("require_repeat_trace"):
                q["repeat_trace"] = info["repeat_trace"]
            if capture.get("require_ag_startup"):
                q["ag_startup"] = info["ag_startup"]
            if capture.get("stationary"):
                _check(
                    abs(q["gravity_mean_mps2"] / 9.80665 - 1) <= 0.02
                    and q["gyro_mean_norm_radps"] <= 0.01,
                    "Stationary gravity or angular rate outside screening limits",
                )
            if bindings is not None:
                _check(
                    q["calibration_verified"] and info["trace"]["clock_locked"],
                    "Unverified hardware offsets or clock not locked",
                )
                if capture.get("images"):
                    q["images_sha256"] = audit_images(source, role)
            q.update(raw_sha256=_sha(raw), frames_sha256=_sha(frames))
            if capture.get("require_mag_history"):
                mag_source = source / f"mag_{role}.csv"
                checks = dict(
                    strict=capture.get("strict_mag_gaps", False),
                    ready_us=info["mag_startup"]["ready_us"]
                    if capture.get("require_mag_startup")
                    else None,
                )
                if export_mag:
                    target = stage / f"mag_{label}.csv"
                    mag = q["magnetic"] = _export_mag(
                        mag_source, target, info, clock, host, **checks
                    )
                    mag["time_source"] = (
                        "fifo_slot"
                        if info.get("guard_trace", {}).get("mag_fifo")
                        else "mcu_observation"
                    )
                    item["magnetometer"] = dict(
                        file=target.name,
                        units="uT",
                        scale_uT_per_count=0.15,
                        axes="device",
                        compensated=False,
                        time_source=mag["time_source"],
                        update_rate=mag["mapped_hz"],
                        rows=mag["rows"],
                        session=info["finish"]["session"],
                        generation=info["finish"]["generation"],
                        raw_file=mag_source.name,
                        raw_sha256=mag["raw_sha256"],
                    )
                else:
                    q["magnetic"] = audit_mag(
                        mag_source, info["finish"], info["magnetic"], **checks
                    )
            if original is not None:
                _match_original(q, original[role])
            item["update_rate"] = q["mapped_hz"]
            if bindings is not None and "vio" in bindings[role]:
                _export_vio(stage, item, bindings[role]["vio"], q)
            if "imu_profile" in capture:
                item["requested_profile"] = capture["imu_profile"]
                item["effective_profile"] = _resolved_profile(info["trace"])
                q["final_profile"] = info["final_profile"]
            if "mag_path" in capture:
                q["mag_trace"] = info["mag_trace"]
                item["mag_path"] = capture["mag_path"]
                if capture.get("require_mag_startup"):
                    q["mag_startup"] = info["mag_startup"]
                    if capture.get("require_mag_io"):
                        q["mag_io"] = info["mag_io"]
                        item["mag_io"] = info["mag_io"]
                    item["mag_startup"] = info["mag_startup"]
            if "guard_trace" in info:
                guard = q["guard_trace"] = info["guard_trace"]
                if "magnetic" in q:
                    q["magnetic"]["time_source"] = (
                        "fifo_slot" if guard["mag_fifo"] else "mcu_observation"
                    )
                    q["magnetic"]["excluded_pending"] = guard["mag_pending"]
            if "capture_trace" in info:
                item["time_source"] = "TIM1_CH1"
                q["capture_trace"] = info["capture_trace"]
                if "pair_trace" in info:
                    q["pair_trace"] = info["pair_trace"]
            quality[role] = q
            metadata["imu"][label] = item
        _check(
            max(q["first_ns"] for q in quality.values())
            <= min(q["frame_first_ns"] for q in quality.values())
            and min(q["last_ns"] for q in quality.values())
            >= max(q["frame_last_ns"] for q in quality.values()),
            "Both IMUs must span the full video interval",
        )
        _json(stage / "quality.json", quality)
        _json(stage / "metadata.json", metadata)
        _json(stage / "capture.json", capture)
        files = sorted(stage.iterdir())
        (stage / "SHA256SUMS").write_text(
            "".join(f"{_sha(p)}  {p.name}\n" for p in files)
        )
        stage.rename(dest)
    return quality


def reexport_wrist(
    source,
    destination,
    *,
    bindings=None,
    world_anchor_mono_ns=None,
    world_anchor_utc_ns=None,
    export_mag=False,
    verify_shared_rate=False,
):
    """Replay a sealed capture offline. Never overwrite a previous export."""
    source = Path(source)
    capture = json.loads((source / "capture.json").read_text(encoding="utf8"))
    return export_wrist(
        source,
        destination,
        capture,
        bindings=bindings,
        world_anchor_mono_ns=world_anchor_mono_ns,
        world_anchor_utc_ns=world_anchor_utc_ns,
        export_mag=export_mag,
        verify_shared_rate=verify_shared_rate,
    )
