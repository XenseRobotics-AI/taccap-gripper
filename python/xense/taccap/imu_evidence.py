"""Read-only evidence for a single native V3 interval. No calibration writes."""

import json
import math
from dataclasses import asdict
from pathlib import Path

from . import ImuEvidence
from .imu_calibration import AG, MAG, State, _digest, _read_json

_NOISE = (
    "accelerometer_noise_density",
    "accelerometer_random_walk",
    "gyroscope_noise_density",
    "gyroscope_random_walk",
)


def read_state(imu):
    """Take before opening a stream, and once more after closing it."""
    raw = bytes(imu._calibration_rpc(b"\x01"))
    State.decode(raw)
    return raw


def _check(ok, message):
    if not ok:
        raise ValueError(message)


def convert_affine(matrix, bias, slope, *, source):
    """Convert M*x-b (including subtraction of the thermal slope) to M*(x-b)."""
    import numpy as np

    _check(source in ("M*x-b", "M*(x-b)"), "explicit matrix convention required")
    for v, shape in ((matrix, (3, 3)), (bias, (3,)), (slope, (3,))):
        a = np.asarray(v)
        _check(
            a.shape == shape and a.dtype.kind in "iuf" and np.isfinite(a).all(),
            "invalid affine model",
        )
    m = np.asarray(matrix, dtype=float)
    _check(np.linalg.det(m) > 0 and np.linalg.cond(m) < 100, "invalid sensor matrix")
    values = np.column_stack((bias, slope)).astype(float)
    if source == "M*x-b":
        values = np.linalg.solve(m, values)
    _check(np.isfinite(values).all(), "invalid converted residual")
    return dict(
        matrix=m.ravel().tolist(),
        bias=values[:, 0].tolist(),
        slope=values[:, 1].tolist(),
    )


def _profile(trace):
    return dict(
        accel_g=2 << ((trace.accel_cfg >> 1) & 3),
        gyro_dps=250 << ((trace.gyro_cfg >> 1) & 3),
        accel_dlpf=trace.accel_cfg >> 3,
        gyro_dlpf=trace.gyro_cfg >> 3,
        divisor=trace.accel_div + 1,
    )


def _sensor(model, k):
    if not model.flags & (2 << k):
        return None
    thermal = bool(model.flags & 8)
    return dict(
        bias=list(model.bias[k * 3 : k * 3 + 3]),
        matrix=list(model.matrix[k * 9 : k * 9 + 9]),
        slope_per_c=list(model.slope[k * 3 : k * 3 + 3]) if thermal else None,
        range_c=[model.low, model.high] if thermal else None,
        reference_c=(model.low + model.high) / 2 if thermal else None,
    )


def calibration_report(raw, trace, *, noise=None):
    """Per-device evidence. Unknown physical quantities are null. No writable ticket."""
    state = State.decode(raw)
    _check(
        state.session == trace.session
        and trace.role == state.role
        and trace.generation
        and trace.config_valid
        and trace.build_id,
        "identity or configuration mismatch",
    )
    _check(
        not state.candidate and not state.flags & 2,
        "calibration busy or storage blocked",
    )
    profile = _profile(trace)
    identity = dict(
        uid=state.uid, role=state.role, revision=state.revision, profile=profile
    )
    if noise is not None:
        _check(
            isinstance(noise, dict)
            and set(noise) == {*identity, "source", *_NOISE}
            and isinstance(noise["source"], str)
            and noise["source"].strip()
            and _digest({k: noise[k] for k in identity}) == _digest(identity)
            and all(
                type(noise[k]) in (int, float) and 0 < noise[k] < math.inf
                for k in _NOISE
            ),
            "noise source, identity, profile or units missing",
        )
    record = state.active
    for entry in (record, state.saved):
        entry.encode(AG | (MAG if state.flags & 4 else 0))
    _check(state.chip_factory[-1] in (0, 1), "invalid factory flag")
    model = record.model
    committed = bool(state.flags & 1)
    verified = (
        committed
        and state.saved == record
        and bool(record.valid)
        and bool(trace.calibration_valid)
    )
    if verified:
        state.check_trace(trace)
    if model.flags & 6:
        ImuEvidence(raw, trace)
    profile_default = None
    if state.saved.model.flags & 1:
        p, d = state.saved.model.settings()
        profile_default = dict(
            accel_g=p.accel_g,
            gyro_dps=p.gyro_dps,
            accel_dlpf=p.accel_dlpf,
            gyro_dlpf=p.gyro_dlpf,
            divisor=d,
        )
    payload = dict(
        schema="umi.imu.evidence/1",
        **identity,
        session=str(state.session),
        generation=trace.generation,
        build_id=trace.build_id,
        frame="device=(-chip_y,chip_x,chip_z)",
        units=dict(
            accel="m/s^2",
            gyro="rad/s",
            mag="uT",
            temperature="degC",
            density="SI/sqrt(Hz)",
            random_walk="SI/s/sqrt(Hz)",
        ),
        equation="M*(x-b-slope*(T-reference_c))",
        order="row-major",
        source="0x6B + native_trace",
        saved_revision=state.revision if committed else None,
        verified_trim_revision=state.revision if verified else None,
        saved_record_sha256=_digest(asdict(state.saved)) if committed else None,
        actual_trim_words=list(trace.offset_words) if trace.calibration_valid else None,
        chip_factory_words=list(state.chip_factory[:6])
        if state.chip_factory[-1]
        else None,
        factory_baseline_locked=bool(state.flags & 8),
        startup_profile=profile_default if committed else None,
        active_record_sha256=_digest(asdict(record)),
        active_matches_saved=committed and state.saved == record,
        model_revision=state.revision if verified and model.flags & 6 else None,
        model_mask=model.flags,
        accel=_sensor(model, 0),
        gyro=_sensor(model, 1),
        magnetic=dict(
            hard_iron_ut=list(record.hard_iron_ut),
            soft_iron=list(record.soft_iron_row_major),
        )
        if state.flags & 4
        else None,
        gravity_reference=None,
        noise=noise,
    )
    return dict(payload=payload, sha256=_digest(payload))


def export_report(path, raw, trace, *, noise=None):
    """JSON is also a YAML 1.2 document. Do not overwrite previous evidence."""
    doc = calibration_report(raw, trace, noise=noise)
    text = json.dumps(doc, indent=2, sort_keys=True, allow_nan=False)
    with Path(path).open("x", encoding="utf8") as f:
        f.write(text + "\n")


def verify_report(path, raw, trace):
    """Validate a report against its original snapshot. This does not import settings."""

    doc = _read_json(path)
    expected = calibration_report(raw, trace, noise=doc["payload"].get("noise"))
    _check(_digest(doc) == _digest(expected), "evidence mismatch")
    return expected


class Interval:
    """One serial consumer. Never mix the raw and corrected paths or feed the result back."""

    def __init__(self, raw, trace, *, requested=None, poll_hz=None, tracking=None):
        self.state = State.decode(raw)
        self._audit = ImuEvidence(raw, trace)
        self._trace = trace
        self._tracking = None
        self._failed = None
        self._closed = False
        self._temp_min = self._temp_max = None
        profile = _profile(trace)
        if requested is not None:
            d = profile["divisor"]
            requested.validate(d)
            automatic = 0 if d == 1 else 2 if d <= 3 else 3 if d <= 8 else 4
            for key in ("accel_g", "gyro_dps", "accel_dlpf", "gyro_dlpf"):
                v = getattr(requested, key)
                _check(
                    (automatic if v == -1 else v) == profile[key],
                    "requested profile mismatch",
                )
        _check(
            poll_hz is None or type(poll_hz) in (int, float) and 0 < poll_hz < math.inf,
            "invalid polling rate",
        )
        self._metadata = dict(
            session=str(trace.session),
            generation=trace.generation,
            revision=self.state.revision,
            role=trace.role,
            build_id=trace.build_id,
            profile=profile,
            requested={k: getattr(requested, k) for k in profile if k != "divisor"}
            if requested
            else None,
            nominal_hz=1125 / profile["divisor"],
            requested_poll_hz=poll_hz,
            measured_hz=None,
        )
        if tracking is not None:
            from .imu_compensation import GyroCompensator

            _check(
                isinstance(tracking, dict)
                and set(tracking) == {"density", "process_noise"},
                "invalid tracking options",
            )
            self._tracking = GyroCompensator(
                self.state.uid,
                trace,
                calibration=self.state.active.model,
                stable_only=True,
                **tracking,
            )

    def _verify_snapshot(self, row, pair):
        """Only a snapshot at the exact V3 timestamp can attest to that row."""
        from .imu_precision import correct

        _check(
            not pair.reason
            and pair.applied_mask == row["applied_mask"]
            and str(pair.session) == row["session"]
            and pair.timestamp_us == row["mcu_us"]
            and pair.seq == row["seq"]
            and pair.revision == row["revision"]
            and pair.raw == row["counts"]
            and pair.valid_flag == row["valid"]
            and pair.saturation_mask == row["saturation"]
            and pair.divisor == row["divisor"]
            and pair.accel_fs == row["accel_fs"]
            and pair.gyro_fs == row["gyro_fs"],
            "unmatched IMU pair",
        )
        # V3 encodes centidegrees. Recompute at the original full-precision temperature.
        t = None
        if row["temperature_c"] is not None:
            t = pair.temperature_c
            _check(
                abs(t - row["temperature_c"]) <= 0.01001, "pair temperature mismatch"
            )
        a, g = correct(self.state.active.model, row["si"][:3], row["si"][3:], t)
        _check(
            all(
                math.isclose(x, y, abs_tol=5e-5, rel_tol=1e-6)
                for x, y in zip((*a, *g), pair.corrected_si, strict=True)
            ),
            "MCU and host correction differ",
        )
        return dict(source="0x6C/1", temperature_c=t, corrected_si=pair.corrected_si)

    def feed(self, sample, generation, *, confirmed_stationary=False, pair=None):
        _check(not self._closed and self._failed is None, "closed interval")
        try:
            _check(
                type(confirmed_stationary) is bool, "explicit rest decision required"
            )
            row = self._audit.feed(sample, generation)
            t = sample.temperature_c if sample.valid_flag & 8 else None
            if t is not None:
                _check(-40 <= t <= 85, "invalid temperature")
                self._temp_min = t if self._temp_min is None else min(self._temp_min, t)
                self._temp_max = t if self._temp_max is None else max(self._temp_max, t)
            out = dict(
                session=str(sample.boot_session_id),
                generation=row.generation,
                revision=row.revision,
                index=row.index,
                seq=sample.seq,
                accel_fs=sample.accel_fs,
                gyro_fs=sample.gyro_fs,
                divisor=self._metadata["profile"]["divisor"],
                mcu_us=sample.mcu_timestamp_us,
                host_monotonic_s=sample.host_time or None,
                counts=[*sample.accel_raw, *sample.gyro_raw],
                si=[*sample.accel_mps2, *sample.gyro_radps],
                corrected_si=row.corrected_si,
                applied_mask=row.applied_mask,
                temperature_c=t,
                valid=sample.valid_flag,
                saturation=sample.saturation_mask,
                source="host_v3_static",
                device_snapshot=None,
                runtime=None,
            )
            if pair is not None:
                out["device_snapshot"] = self._verify_snapshot(out, pair)
            if self._tracking:
                # The tracker always starts from the original V3, never the static result.
                r = self._tracking.feed(
                    sample, confirmed_stationary=confirmed_stationary
                )
                out["runtime"] = dict(
                    quality=r.quality,
                    bias_radps=r.applied_radps,
                    confirmed=confirmed_stationary,
                    gyro_radps=r.gyro_radps
                    if r.quality in ("coasting", "tracking")
                    else None,
                )
            return out
        except Exception as exc:
            self._failed = str(exc)
            raise

    def status(self):
        lo, hi = self._temp_min, self._temp_max
        return dict(
            **self._metadata,
            count=self._audit.count,
            failure=self._failed,
            closed=self._closed,
            temperature_source="v3_valid_bit_3",
            temperature_range_c=[lo, hi] if lo is not None else None,
            temperature_span_c=hi - lo if lo is not None else None,
            runtime=self._tracking.status() if self._tracking else None,
        )

    def finish(self, end, after):
        _check(not self._closed and self._failed is None, "closed interval")
        self._closed = True
        try:
            self._metadata["measured_hz"] = self._audit.finish(end, after)
            return self.status()
        except Exception as exc:
            self._failed = str(exc)
            raise


def describe_stream(caps, trace, guard, magnetic):
    """Combine diagnostics from one generation. No inference from product versions."""
    _check(
        trace.session
        and trace.generation
        and trace.config_valid
        and trace.gyro_div == trace.accel_div
        and trace.odr_align
        and trace.role in (1, 2)
        and trace.build_id
        and trace.version == 1,
        "invalid native trace",
    )
    profile = _profile(trace)
    d = profile["divisor"]
    for item in (guard, magnetic):
        _check(
            item.session == trace.session
            and item.generation == trace.generation
            and item.version == 1
            and item.flags & 1,
            "unrelated IMU diagnostics",
        )
    _check(
        1 <= d <= 11
        and guard.source in (0, 1)
        and magnetic.path in (1, 2, 3)
        and guard.mag_fifo == (magnetic.path == 3),
        "inconsistent IMU path",
    )
    if caps is not None:
        _check(
            trace.role == caps.role
            and guard.source == caps.capture
            and (magnetic.path != 3 or caps.features & 128)
            and caps.accel_dlpf[d - 1] & (1 << profile["accel_dlpf"])
            and caps.gyro_dlpf[d - 1] & (1 << profile["gyro_dlpf"]),
            "profile conflicts with capability table",
        )
    return dict(
        session=str(trace.session),
        generation=trace.generation,
        build_id=trace.build_id,
        role=trace.role,
        profile=profile,
        native_hz=1125 / d,
        capabilities_version=None if caps is None else caps.version,
        features=None if caps is None else caps.features,
        capture=guard.source,
        magnetic_path=magnetic.path,
        config_fault=guard.config_fault,
        edge_faults=guard.edge_faults,
        guard_flags=guard.flags,
        mag_flags=magnetic.flags,
        mag_ambiguous=guard.mag_ambiguous,
        temperature_age_us=trace.temperature_age_us,
        drdy_late=trace.drdy_late,
        drdy_missed=trace.drdy_missed,
        fifo_restarts=trace.fifo_restarts,
        spi_errors=trace.spi_errors,
        event_overflows=trace.event_overflows,
    )
