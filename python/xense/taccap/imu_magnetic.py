"""Host-only, device-frame AK09916 hard/soft iron calibration for native MagSample.

All rows in both intervals are checked. No trimming, device writes, or inference
of the absolute field strength or sensor-to-IMU mounting rotation.
"""

from dataclasses import dataclass, field, replace

import numpy as np

from .imu_calibration import ALL, Record
from .imu_fusion import _require, _vec, binding


def _raw(counts):
    a = _vec(counts)
    _require(
        np.all(a == np.trunc(a)) and max(abs(a)) < 32767, "invalid magnetic counts"
    )
    return a * 0.15


def _measurements(rows, minimum, trace):
    _require(len(rows) >= minimum, "insufficient independent magnetic observations")
    for i, row in enumerate(rows):
        # Native MagSample inherits the interval from its stream. Archive rows
        # may also carry explicit session/generation, which must agree.
        _require(
            getattr(row, "session", trace.session) == trace.session
            and getattr(row, "generation", trace.generation) == trace.generation,
            "wrong magnetic interval",
        )
        _require(
            row.status == 1 and row.time_us > 0 and row.index >= 0,
            "bad magnetic status",
        )
        if i:
            _require(
                row.index == rows[i - 1].index + 1
                and 0 < row.time_us - rows[i - 1].time_us <= 30000,
                "discontinuous magnetic observations",
            )
    data = np.array([_raw(s.raw) for s in rows])
    _require(
        len(np.unique(data, axis=0)) >= minimum // 2,
        "insufficient distinct magnetic observations",
    )
    return data


def _fit(samples, field):
    # Center and scale before the algebraic sphere fit. The symmetric positive
    # square root corrects stretching without inventing an arbitrary rotation.
    origin = samples.mean(0)
    x, y, z = ((samples - origin) / field).T
    design = np.column_stack(
        (x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, x, y, z)
    )
    coef, _, rank, singular = np.linalg.lstsq(design, np.ones(len(x)), rcond=None)
    _require(rank == 9 and singular[0] / singular[-1] <= 30, "insufficient 3D coverage")
    a, b, c, d, e, f = coef[:6]
    q = np.array([[a, d, e], [d, b, f], [e, f, c]])
    eig, axes = np.linalg.eigh(q)
    _require(eig.min() > 0 and eig.max() / eig.min() <= 9, "invalid magnetic ellipsoid")
    center = np.linalg.solve(q, -coef[6:] / 2)
    gain = np.sqrt(eig / (1 + center @ q @ center))
    hard = origin + field * center
    _require(
        gain.min() >= 0.5 and gain.max() <= 2 and max(abs(hard)) <= 4800,
        "unsafe magnetic correction",
    )
    return hard, (axes * gain) @ axes.T


def _validate(samples, field, hard, soft):
    corrected = (samples - hard) @ soft.T
    strength = np.linalg.norm(corrected, axis=1)
    residual = abs(strength - field)
    rms, peak = float(np.sqrt(np.mean(residual**2))), float(max(residual))
    _require(
        rms <= 0.03 * field and peak <= 0.10 * field, "field residual exceeds limit"
    )
    direction = corrected / strength[:, None]
    _require(
        np.all(direction.max(0) > 0.75)
        and np.all(direction.min(0) < -0.75)
        and np.linalg.eigvalsh(np.cov(direction.T)).min() > 0.12,
        "insufficient angular coverage",
    )
    return rms, peak


@dataclass(frozen=True)
class MagneticCalibration:
    """Fit against an independently measured local field, using one native interval."""

    identity: str
    field_ut: float
    hard_iron_ut: tuple
    soft_iron_row_major: tuple
    validation_rms_ut: float
    validation_peak_ut: float
    session: int = 0
    generation: int = 0
    _evidence: tuple = field(default=(), init=False, repr=False, compare=False)

    _fit_counts: tuple = field(default=(), init=False, repr=False, compare=False)
    _last_observation: tuple = field(default=(), init=False, repr=False, compare=False)

    def _snapshot(self):
        return (
            self.identity,
            self.session,
            self.generation,
            self.field_ut,
            self.hard_iron_ut,
            self.soft_iron_row_major,
            self.validation_rms_ut,
            self.validation_peak_ut,
            self._last_observation,
            self._fit_counts,
        )

    def check_quality(self, identity):
        """Only use the immutable result of two accepted sweeps, never reconstructed fields."""
        _require(
            self.identity == identity and self._evidence == self._snapshot(),
            "missing or altered magnetic validation",
        )
        _require(
            20 <= self.field_ut <= 75
            and 0
            <= self.validation_rms_ut
            <= self.validation_peak_ut
            <= 0.1 * self.field_ut
            and self.validation_rms_ut <= 0.03 * self.field_ut,
            "invalid magnetic holdout",
        )

    @classmethod
    def fit(cls, device_id, trace, training, validation, *, field_ut, confirmed_clean):
        """Rotate in all directions twice, without changing the magnetic environment."""
        _require(
            confirmed_clean is True and 20 <= field_ut <= 75, "verified field required"
        )
        key = binding(device_id, trace)
        training, validation = list(training), list(validation)
        x = _measurements(training, 240, trace)
        hold = _measurements(validation, 120, trace)
        _require(
            training[-1].time_us < validation[0].time_us
            and training[-1].index < validation[0].index,
            "overlapping sweeps",
        )
        known = {tuple(s.raw) for s in training}
        _require(
            len({tuple(s.raw) for s in validation} - known) >= len(validation) / 2,
            "reused training observations",
        )
        hard, soft = _fit(x, field_ut)
        _validate(x, field_ut, hard, soft)
        rms, peak = _validate(hold, field_ut, hard, soft)
        model = cls(
            key,
            float(field_ut),
            tuple(map(float, hard)),
            tuple(map(float, soft.flat)),
            rms,
            peak,
            trace.session,
            trace.generation,
        )

        # Retain distinct codes so a later evaluation cannot replay the
        # training or holdout sweeps under fresh timestamps.
        known.update(tuple(s.raw) for s in validation)
        object.__setattr__(model, "_fit_counts", tuple(sorted(known)))
        # A dataclass copy with changed fields does not inherit this receipt.
        object.__setattr__(
            model,
            "_last_observation",
            (int(validation[-1].time_us), int(validation[-1].index)),
        )
        object.__setattr__(model, "_evidence", model._snapshot())
        return model

    def device_record(self, state, trace):
        """Prepare only. The caller retains the source trace and controls all I/O."""
        _require(
            self.identity == binding(state.uid, trace)
            and self.session == trace.session
            and self.generation == trace.generation
            and not state.candidate
            and state.flags & 3 == 1
            and state.saved == state.active,
            "stale magnetic fit or inconsistent device state",
        )
        state.check_trace(trace)
        self.check_quality(binding(state.uid, trace))
        target = replace(
            state.saved,
            hard_iron_ut=self.hard_iron_ut,
            soft_iron_row_major=self.soft_iron_row_major,
        )
        target = Record.decode(target.encode(ALL))
        _check_gain(target)
        return target

    def correct_counts(self, counts):
        """Return device-axis microtesla from counts before iron correction."""
        return np.reshape(self.soft_iron_row_major, (3, 3)) @ (
            _raw(counts) - self.hard_iron_ut
        )


def _check_gain(record):
    soft = np.reshape(record.soft_iron_row_major, (3, 3))
    _require(
        np.isfinite(soft).all() and np.allclose(soft, soft.T, atol=1e-6, rtol=0),
        "unsafe device magnetic matrix",
    )
    gains = np.linalg.eigvalsh(soft)
    _require(
        gains[0] >= 0.5 and gains[-1] <= 2 and gains[-1] <= 3 * gains[0],
        "unsafe device magnetic gain",
    )


def check_device_field(state):
    """Structural check only. A legacy field reference still requires independent validation."""
    _require(
        state.flags & 7 == 5
        and not state.candidate
        and state.active == state.saved
        and state.active.valid,
        "invalid magnetometer record",
    )
    state.active.encode(ALL)
    _check_gain(state.active)


@dataclass(frozen=True)
class FieldSweep:
    """Trace and paired external vectors in device coordinates and the MCU clock."""

    device_id: str
    trace: object
    rows: object
    reference_us: object
    reference_ut: object


@dataclass(frozen=True)
class FieldCheck:
    condition: str
    session: int
    generation: int
    max_skew_us: int
    first_us: int
    last_us: int
    count: int
    rms_ut: float
    peak_ut: float
    rms_deg: float
    peak_deg: float
    mean_error_ut: tuple
    passed: bool


@dataclass(frozen=True)
class MagneticSurvey:
    """Independent field-vector checks per gripper. Does not write or drive hardware."""

    calibration: MagneticCalibration
    reference_id: str
    checks: tuple
    _evidence: tuple = field(default=(), init=False, repr=False, compare=False)

    def _data(self):
        return self.calibration._snapshot(), self.reference_id, self.checks

    @property
    def passed(self):
        return (
            self._data() == self._evidence
            and len(self.checks) == 3
            and all(r.passed for r in self.checks)
        )

    def validated(self, identity):
        _require(self.passed, "unqualified magnetic survey")
        self.calibration.check_quality(identity)
        return self.calibration

    @classmethod
    def evaluate(
        cls,
        device_id,
        trace,
        calibration,
        *,
        reference_id,
        independent_reference,
        stages,
    ):
        """Each stage pairs an independent sweep with synchronized reference
        vectors in device axes (uT). Require an external pose/field reference,
        not the magnetometer or the fusion under evaluation.
        """
        names = ("standalone", "assembled", "powered")
        _require(
            independent_reference is True
            and isinstance(reference_id, str)
            and reference_id.strip()
            and reference_id.strip() != device_id.strip()
            and set(stages) == set(names)
            and type(calibration) is MagneticCalibration,
            "missing magnetic conditions or independent reference",
        )
        calibration.check_quality(binding(device_id, trace))
        last = {
            (calibration.session, calibration.generation): calibration._last_observation
        }
        seen = set(calibration._fit_counts)
        results = []
        for name in names:
            stage = stages[name]
            _require(
                isinstance(stage, FieldSweep)
                and binding(stage.device_id, stage.trace) == calibration.identity,
                "different magnetic survey device or profile",
            )
            source = stage.trace
            interval = (source.session, source.generation)
            end, idx = last.get(interval, (0, -1))
            rows = list(stage.rows)
            raw = _measurements(rows, 120, source)
            ticks = np.asarray(stage.reference_us)
            _require(
                ticks.shape == (len(rows),)
                and ticks.dtype.kind in "iu"
                and np.all(ticks > 0)
                and np.all(ticks < 2**63)
                and np.all(np.diff(ticks.astype(np.int64)) > 0),
                "invalid magnetic reference clock",
            )
            skew = max(abs(int(v) - int(r.time_us)) for v, r in zip(ticks, rows))
            _require(skew <= 1000, "misaligned field reference")
            distinct = {tuple(v.raw) for v in rows}
            _require(
                rows[0].time_us > end
                and rows[0].index > idx
                and len(distinct - seen) >= len(rows) / 2,
                "overlapping or repeated magnetic conditions",
            )
            end, idx = int(rows[-1].time_us), int(rows[-1].index)
            last[interval] = (end, idx)
            seen.update(distinct)
            ref = np.asarray(stage.reference_ut, dtype=float)
            _require(
                ref.shape == raw.shape and np.isfinite(ref).all(),
                "invalid reference vectors",
            )
            # The fixture reference itself must be stable and span 3D space.
            _validate(ref, calibration.field_ut, np.zeros(3), np.eye(3))
            measured = (raw - calibration.hard_iron_ut) @ np.reshape(
                calibration.soft_iron_row_major, (3, 3)
            ).T
            norms = np.linalg.norm(measured, axis=1)
            _require(np.min(norms) > 0, "zero corrected magnetic vector")
            error = measured - ref
            magnitude = abs(norms - np.linalg.norm(ref, axis=1))
            angle = np.rad2deg(
                np.arctan2(
                    np.linalg.norm(np.cross(measured, ref), axis=1),
                    np.sum(measured * ref, axis=1),
                )
            )
            rms = float(np.sqrt(np.mean(magnitude**2)))
            peak = float(magnitude.max())
            angular = float(np.sqrt(np.mean(angle**2)))
            worst = float(angle.max())
            passed = (
                rms <= 0.03 * calibration.field_ut
                and peak <= 0.1 * calibration.field_ut
                and angular <= 2
                and worst <= 5
            )
            results.append(
                FieldCheck(
                    name,
                    *interval,
                    int(skew),
                    int(rows[0].time_us),
                    end,
                    len(rows),
                    rms,
                    peak,
                    angular,
                    worst,
                    tuple(map(float, error.mean(0))),
                    passed,
                )
            )
        survey = cls(calibration, reference_id, tuple(results))
        object.__setattr__(survey, "_evidence", survey._data())
        return survey
