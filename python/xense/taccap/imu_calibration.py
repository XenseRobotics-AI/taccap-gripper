"""IMU calibration transactions. Each write is explicit and sent at most once.

Use Calibration(g.imu) with a stopped, exclusive connection. Only a read
can resolve a lost reply. A negative query does not authorize another write.
"""

import hashlib
import json
import math
import os
import secrets
import struct
import tempfile
from dataclasses import asdict, dataclass, replace
from pathlib import Path

_KEY = struct.Struct("<4B12sQQI")
_TRIM = struct.Struct("<6hB")
_RECORD = struct.Struct("<6hB12f")
AG, MAG, BOTH, MODEL, ALL = 1, 2, 3, 4, 7
GYRO_ONLY = 8  # Exclusive operation, never part of ALL.
_MODEL = struct.Struct("<6B2x32f")
IDENTITY = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Model:
    """Device SI units. bits 1 boot, 2 accel, 4 gyro, 8 temperature."""

    flags: int = 0
    divisor: int = 0
    accel_fs: int = 0
    gyro_fs: int = 0
    accel_filter: int = 0
    gyro_filter: int = 0
    low: float = 0.0
    high: float = 0.0
    bias: tuple = (0.0,) * 6
    slope: tuple = (0.0,) * 6
    matrix: tuple = (0.0,) * 18

    @classmethod
    def decode(cls, raw):
        a = _MODEL.unpack(raw)
        return cls(*a[:8], a[8:14], a[14:20], a[20:])

    @classmethod
    def profile(cls, profile, divisor, boot=True):
        profile.validate(divisor)
        return cls(
            int(boot),
            divisor,
            (2, 4, 8, 16).index(profile.accel_g),
            (250, 500, 1000, 2000).index(profile.gyro_dps),
            profile.accel_dlpf % 256,
            profile.gyro_dlpf % 256,
            matrix=IDENTITY * 2,
        )

    def settings(self):
        from . import ImuProfile

        if not self.flags:
            return ImuProfile(), 5
        return ImuProfile(
            2 << self.accel_fs,
            250 << self.gyro_fs,
            -1 if self.accel_filter == 255 else self.accel_filter,
            -1 if self.gyro_filter == 255 else self.gyro_filter,
        ), self.divisor

    def encode(self):
        from . import ImuProfile

        if (len(self.bias), len(self.slope), len(self.matrix)) != (6, 6, 18):
            raise ValueError("invalid compensation shape")
        data = _MODEL.pack(
            self.flags,
            self.divisor,
            self.accel_fs,
            self.gyro_fs,
            self.accel_filter,
            self.gyro_filter,
            self.low,
            self.high,
            *self.bias,
            *self.slope,
            *self.matrix,
        )
        if not any(data):
            return data
        if not 1 <= self.flags <= 15 or self.accel_fs > 3 or self.gyro_fs > 3:
            raise ValueError("invalid compensation mask or range")
        ImuProfile(
            accel_g=2 << self.accel_fs,
            gyro_dps=250 << self.gyro_fs,
            accel_dlpf=-1 if self.accel_filter == 255 else self.accel_filter,
            gyro_dlpf=-1 if self.gyro_filter == 255 else self.gyro_filter,
        ).validate(self.divisor)
        if not all(math.isfinite(x) for x in _MODEL.unpack(data)):
            raise ValueError("non-finite compensation")
        if self.flags & 8 and not (
            -40 <= self.low < self.high <= 85
            and self.high - self.low >= 8
            and self.flags & 6
        ):
            raise ValueError("invalid temperature range")
        for i, (b, k) in enumerate(zip(self.bias, self.slope, strict=True)):
            limit = 2 if i < 3 else 0.1
            if (
                abs(k) > limit * 0.025
                or abs(b)
                + (abs(k) * (self.high - self.low) * 0.5 if self.flags & 8 else 0)
                > limit
            ):
                raise ValueError("unsafe residual bias or slope")
        if any(
            abs(x - IDENTITY[i % 9]) > (0.3 if IDENTITY[i % 9] else 0.15)
            for i, x in enumerate(self.matrix)
        ):
            raise ValueError("unsafe scale matrix")
        return data


@dataclass(frozen=True)
class Record:
    gyro_words: tuple
    accel_words: tuple
    valid: int
    hard_iron_ut: tuple
    soft_iron_row_major: tuple
    model: Model = Model()

    @classmethod
    def decode(cls, raw):
        a = _RECORD.unpack(raw[:61])
        return cls(a[:3], a[3:6], a[6], a[7:10], a[10:], Model.decode(raw[61:]))

    def encode(self, groups=BOTH):
        g, a, h, m = (
            self.gyro_words,
            self.accel_words,
            self.hard_iron_ut,
            self.soft_iron_row_major,
        )
        if (len(g), len(a), len(h), len(m)) != (3, 3, 3, 9):
            raise ValueError("invalid dimensions")
        if groups & AG and (
            self.valid not in (0, 1)
            or any(abs(x) > 16383 and x != -16384 for x in a)
            or (not self.valid and any((*g, *a)))
        ):
            raise ValueError("invalid chip trims")
        if groups & MAG:
            if not all(math.isfinite(x) and abs(x) <= 4800 for x in h) or not all(
                math.isfinite(x) and abs(x) <= 10 for x in m
            ):
                raise ValueError("invalid magnetic parameters")
            det = (
                m[0] * (m[4] * m[8] - m[5] * m[7])
                - m[1] * (m[3] * m[8] - m[5] * m[6])
                + m[2] * (m[3] * m[7] - m[4] * m[6])
            )
            if det <= 1e-6:
                raise ValueError("singular magnetic matrix")
        return _RECORD.pack(*g, *a, self.valid, *h, *m) + self.model.encode()


@dataclass(frozen=True)
class State:
    uid: str
    role: int
    session: int
    revision: int
    candidate: int
    groups: int
    phase: int
    last_commit: int
    flags: int
    saved: Record
    active: Record
    chip_factory: tuple

    @property
    def identity(self):
        return self.uid, self.role, self.session

    def check_trace(self, trace):
        """Compare V3 register words with the active device trim, including signed offsets."""
        if (
            self.session != trace.session
            or self.role != trace.role
            or not self.active.valid
        ):
            raise ValueError("trace identity or trim mismatch")
        offsets = tuple((x * 2) & 65535 for x in self.active.accel_words) + tuple(
            x & 65535 for x in self.active.gyro_words
        )
        if (
            tuple(
                int(x) & (65534 if i < 3 else 65535)
                for i, x in enumerate(trace.offset_words)
            )
            != offsets
        ):
            raise ValueError("hardware trim changed")

    @classmethod
    def decode(cls, raw):
        if len(raw) != 455:
            raise ValueError("wrong calibration packet size")
        v, phase, role, groups, uid, session, tx, rev = _KEY.unpack_from(raw)
        last, flags = struct.unpack_from("<QI", raw, 36)
        if (
            v != 1
            or not session
            or role not in (1, 2)
            or phase > 2
            or groups > GYRO_ONLY
            or flags & ~15
            or not any(uid)
            or uid == b"\xff" * 12
            or bool(groups) != bool(tx)
            or bool(phase) != bool(tx)
        ):
            raise ValueError("invalid calibration identity or state")
        return cls(
            uid.hex(),
            role,
            session,
            rev,
            tx,
            groups,
            phase,
            last,
            flags,
            Record.decode(raw[48:245]),
            Record.decode(raw[245:442]),
            _TRIM.unpack(raw[442:]),
        )


def _digest(payload):
    return hashlib.sha256(
        json.dumps(payload, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()


def export_calibration(state, path):
    """Export only device records. Host thermal models have separate validity."""
    if state.candidate or not state.flags & 1:
        raise ValueError("no verified stored record or candidate in progress")
    state.saved.encode()
    payload = dict(
        schema=1,
        uid=state.uid,
        role=state.role,
        revision=state.revision,
        frame="chip-trims/device-uT-row-major",
        saved=asdict(state.saved),
    )
    data = json.dumps(dict(payload=payload, sha256=_digest(payload)), indent=2)
    path = Path(path)
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as tmp:
        try:
            tmp.write(data)
            tmp.flush()
            os.fsync(tmp.fileno())
            tmp.close()
            os.replace(tmp.name, path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def _read_json(path):
    def unique(pairs):
        doc = dict(pairs)
        if len(doc) != len(pairs):
            raise ValueError("duplicate field")
        return doc

    with Path(path).open("rb") as f:
        data = f.read(65537)
    if len(data) > 65536:
        raise ValueError("oversize calibration or report")
    doc = json.loads(data, object_pairs_hook=unique)
    if (
        not isinstance(doc, dict)
        or set(doc) != {"payload", "sha256"}
        or not isinstance(doc["payload"], dict)
    ):
        raise ValueError("invalid calibration document")
    return doc


def import_calibration(state, path, *, trace=None):
    """Decode a trusted backup. Optionally bind its residual to the target stream."""
    doc = _read_json(path)
    p = doc["payload"]
    if (
        set(p) != {"schema", "uid", "role", "revision", "frame", "saved"}
        or type(p["schema"]) is not int
        or p["schema"] != 1
        or type(p["revision"]) is not int
        or not 0 <= p["revision"] <= 0xFFFFFFFF
        or type(p["role"]) is not int
        or p["frame"] != "chip-trims/device-uT-row-major"
        or (p["uid"], p["role"]) != (state.uid, state.role)
        or doc["sha256"] != _digest(p)
    ):
        raise ValueError("calibration identity, schema or checksum mismatch")
    try:
        fields = p["saved"].copy()
        model = fields["model"]
        if not isinstance(model, dict) or set(model) != set(asdict(Model())):
            raise ValueError("incomplete model")
        for item in (*model.values(), *(v for k, v in fields.items() if k != "model")):
            for value in item if isinstance(item, list) else [item]:
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError("invalid calibration field")
        fields["model"] = Model(**model)
        record = Record.decode(Record(**fields).encode())
        if record.model.flags & 6 and not record.valid:
            raise ValueError("residual without hardware trim")
        record.encode()  # validate again at wire precision
    except (AttributeError, KeyError, TypeError, OverflowError, struct.error) as exc:
        raise ValueError("invalid calibration record") from exc
    if trace is not None:
        if (
            not trace.session
            or not trace.generation
            or not trace.config_valid
            or not trace.odr_align
            or (state.session, state.role) != (trace.session, trace.role)
        ):
            raise ValueError("target stream identity mismatch")
        if record.model.flags & 6:
            from .imu_fusion import _check_calibration

            _check_calibration(trace, record.model)
    return record


@dataclass(frozen=True)
class Ticket:
    base: State
    groups: int
    transaction: int


def gyro_target(base, candidate):
    """Derive the complete expected record independently of firmware output."""
    saved = base.saved
    gyro = candidate.gyro_words
    if base.candidate or base.flags & 2 or not base.active.valid:
        raise ValueError("busy or invalid active calibration")
    if saved.valid:
        if base.active != saved:
            raise ValueError("saved and active trims differ")
    elif (
        len(base.chip_factory) != 7
        or base.chip_factory[-1] != 1
        or any(saved.gyro_words + saved.accel_words)
        or saved.model.flags & 6
        or base.active
        != replace(
            saved,
            gyro_words=base.chip_factory[:3],
            accel_words=base.chip_factory[3:6],
            valid=1,
        )
    ):
        raise ValueError("factory trims missing or inconsistent")
    model = saved.model
    if gyro != base.active.gyro_words and model.flags & 4:
        if model.flags & 2:
            model = replace(
                model,
                flags=model.flags & ~4,
                bias=model.bias[:3] + (0.0,) * 3,
                slope=model.slope[:3] + (0.0,) * 3,
                matrix=model.matrix[:9] + IDENTITY,
            )
        else:
            model = Model.profile(*model.settings()) if model.flags & 1 else Model()
    target = replace(base.active, gyro_words=gyro, model=model)
    if target != candidate:
        raise ValueError("unexpected gyro-only calibration changes")
    return target


def save_gyro_receipt(path, ticket, verified):
    """Durable intent for an independent post-reboot read, including lost ACKs."""
    if ticket.groups != GYRO_ONLY:
        raise ValueError("gyro-only ticket required")
    # Validate the complete independently derived target first. Axis changes
    # can produce -0.0 in cleared gyro residuals. Rebuilding those as +0.0
    # loses the wire representation required by the exact restart check.
    _persistence_target(ticket, verified, verified.active)
    base = ticket.base
    payload = dict(
        schema=1,
        uid=base.uid,
        role=base.role,
        session=base.session,
        transaction=ticket.transaction,
        revision=base.revision + 1,
        flags=verified.flags | 1,
        factory=list(base.chip_factory),
        previous=base.saved.encode(ALL).hex(),
        expected=verified.active.encode(ALL).hex(),
    )
    with Path(path).open("x", encoding="utf-8") as f:
        json.dump(dict(payload=payload, sha256=_digest(payload)), f, indent=2)
        f.flush()
        os.fsync(f.fileno())


def _persistence_target(t, verified, expected):
    """Match a full intended Flash record to a verified on-chip candidate."""
    b = t.base
    if (
        b.candidate
        or b.flags & 2
        or b.revision == 0xFFFFFFFF
        or not t.transaction
        or t.transaction == b.last_commit
        or t.groups not in range(1, GYRO_ONLY + 1)
        or verified.identity != b.identity
        or verified.candidate != t.transaction
        or verified.groups != t.groups
        or verified.phase != 2
        or verified.revision != b.revision
        or verified.last_commit != b.last_commit
        or verified.saved != b.saved
        or verified.chip_factory != b.chip_factory
        or verified.flags != (b.flags | 4)
        or len(b.chip_factory) != 7
        or b.chip_factory[-1] != 1
    ):
        raise ValueError("invalid verified calibration candidate")
    # Compare float32 wire values, including every group that must stay unchanged.
    target = Record.decode(expected.encode(ALL))
    old = b.saved
    if t.groups == GYRO_ONLY:
        if target != verified.active:
            raise ValueError("unexpected verified gyro record")
        return gyro_target(b, target)
    if not t.groups & AG and (target.gyro_words, target.accel_words, target.valid) != (
        old.gyro_words,
        old.accel_words,
        old.valid,
    ):
        raise ValueError("unselected chip trim changed")
    if not t.groups & MAG and (target.hard_iron_ut, target.soft_iron_row_major) != (
        old.hard_iron_ut,
        old.soft_iron_row_major,
    ):
        raise ValueError("unselected magnetic correction changed")
    if not t.groups & MODEL:
        model = old.model
        if t.groups & AG:
            # Firmware drops residuals when trims change, preserving only boot settings.
            model = Model.profile(*model.settings()) if model.flags & 1 else Model()
        if target.model != model:
            raise ValueError("unexpected residual or boot profile change")
    if target.model.flags & 6 and not target.valid:
        raise ValueError("residuals require calibrated trims")
    # An empty saved trim selects the chip defaults. Live registers still have valid=1.
    live = (
        target
        if target.valid
        else replace(
            target,
            gyro_words=b.chip_factory[:3],
            accel_words=b.chip_factory[3:6],
            valid=1,
        )
    )
    if verified.active != live:
        raise ValueError("verified candidate differs from requested record")
    return target


class Calibration:
    """Call prepare before sending anything and keep the ticket across timeouts."""

    def __init__(self, imu):
        self.imu = imu

    def read(self):
        return State.decode(self.imu._calibration_rpc(b"\x01"))

    @staticmethod
    def prepare(state, groups=BOTH):
        if state.flags & 2 or state.candidate or groups not in range(1, GYRO_ONLY + 1):
            raise ValueError("storage blocked, busy or invalid group")
        return Ticket(state, groups, secrets.randbits(64) or 1)

    def _action(self, t, action, body=b""):
        b = t.base
        if t.groups == GYRO_ONLY and action not in (3, 4, 5, 9):
            raise ValueError("gyro-only group requires static_gyro")
        key = _KEY.pack(
            1,
            action,
            b.role,
            t.groups,
            bytes.fromhex(b.uid),
            b.session,
            t.transaction,
            b.revision,
        )
        result = State.decode(self.imu._calibration_rpc(key + body))
        if result.identity != b.identity:
            raise ValueError("device or session changed")
        if action in (4, 7):
            if self.query_commit(t, result) != "committed":
                raise ValueError("commit unconfirmed")
        elif action == 5:
            if result.candidate or result.revision != b.revision:
                raise ValueError("cancel unconfirmed")
        elif (
            result.candidate != t.transaction
            or result.groups != t.groups
            or result.revision != b.revision
            or result.phase != (2 if action == 3 else 1)
        ):
            raise ValueError("candidate mismatch")
        return result

    def stage(self, t, record):
        expected = Record.decode(record.encode(t.groups))
        if (
            t.groups & MODEL
            and not t.groups & AG
            and (expected.gyro_words, expected.accel_words, expected.valid)
            != (t.base.saved.gyro_words, t.base.saved.accel_words, t.base.saved.valid)
        ):
            raise ValueError("model trim mismatch")
        state = self._action(t, 1, expected.encode(t.groups))
        actual = state.active
        if (
            t.groups & AG
            and expected.valid
            and (actual.gyro_words, actual.accel_words)
            != (expected.gyro_words, expected.accel_words)
            or t.groups & MAG
            and (actual.hard_iron_ut, actual.soft_iron_row_major)
            != (expected.hard_iron_ut, expected.soft_iron_row_major)
            or t.groups & MODEL
            and actual.model != expected.model
        ):
            raise ValueError("device did not stage requested parameters")
        return state

    def stage_mag(self, t, hard, soft):
        if t.groups != MAG:
            raise ValueError("magnetic group required")
        return self.stage(
            t,
            replace(
                t.base.saved, hard_iron_ut=tuple(hard), soft_iron_row_major=tuple(soft)
            ),
        )

    def static(self, t):
        if t.groups != AG:
            raise ValueError("static calibration requires AG group")
        return self._action(t, 2)

    def static_gyro(self, t, *, confirmed_stationary=False):
        """Stage in any fixed orientation. No Flash write. Abort on failure."""
        if t.groups != GYRO_ONLY or confirmed_stationary is not True:
            raise ValueError(
                "gyro-only ticket and confirmed stationary fixture required"
            )
        gyro_target(t.base, t.base.active)
        if self.read() != t.base:
            raise ValueError("device or calibration changed")
        trial = self._action(t, 9)
        gyro_target(t.base, trial.active)
        return trial

    def verify_gyro_restart(self, path):
        """Read only. Match the complete saved and active records on a new boot."""
        path = Path(path)
        if path.stat().st_size > 8192:
            raise ValueError("oversize receipt")
        envelope = json.loads(path.read_text(encoding="utf-8"))
        p = envelope["payload"]
        if p["schema"] != 1 or envelope["sha256"] != _digest(p):
            raise ValueError("invalid receipt")
        s = self.read()
        if s.session == p["session"]:
            raise ValueError("power cycle required")
        if (
            s.uid != p["uid"]
            or s.role != p["role"]
            or s.revision != p["revision"]
            or s.last_commit != p["transaction"]
            or not s.last_commit
            or s.flags != p["flags"]
            or not s.flags & 1
            or s.candidate
            or s.phase
            or s.groups
            or list(s.chip_factory) != p["factory"]
            or not s.saved.valid
            or s.saved.encode(ALL).hex() != p["expected"]
            or s.active != s.saved
        ):
            raise ValueError("gyro persistence not confirmed")
        return s

    def verify(self, t):
        return self._action(t, 3)

    def commit(self, t, *, confirmed=False):
        if confirmed is not True:
            raise ValueError("explicit confirmation required")
        if t.groups == GYRO_ONLY:
            raise ValueError("use commit_verified for gyro-only")
        return self._action(t, 4)

    def commit_verified(self, t, verified, expected, *, confirmed=False):
        """Commit once after a fresh candidate check, then independently read back.

        expected is the full intended saved Record, including unchanged groups.
        On any error after sending, reconcile with verify_persistence. Never retry.
        """
        if confirmed is not True:
            raise ValueError("explicit confirmation required")
        target = _persistence_target(t, verified, expected)
        if self.read() != verified:
            raise ValueError("verified candidate changed or expired")
        if t.groups == GYRO_ONLY:
            self._action(t, 4)
        else:
            self.commit(t, confirmed=True)
        return self._check_persistence(t, verified, target, self.read(), False)

    def verify_persistence(self, t, verified, expected, *, require_restart=False):
        """One read only. Set require_restart=True after reconnecting to a new boot."""
        target = _persistence_target(t, verified, expected)
        return self._check_persistence(
            t, verified, target, self.read(), require_restart
        )

    def _check_persistence(self, t, verified, target, current, require_restart):
        if (current.session != t.base.session) != require_restart:
            raise ValueError("unexpected calibration boot session")
        if (
            self.query_commit(t, current) != "committed"
            or current.candidate
            or current.phase
            or current.groups
            or current.flags != (verified.flags | 1)
            or current.chip_factory != verified.chip_factory
            or current.saved != target
            or current.active != verified.active
        ):
            raise ValueError("calibration persistence not confirmed")
        return current

    def abort(self, t):
        return self._action(t, 5)

    def reset(self, t):
        """Stage chip defaults or identity magnetics. No factory assembly archive is assumed."""
        return self._action(t, 6)

    def query_commit(self, t, state=None):
        """Check the transaction receipt only. Use verify_persistence for record checks."""
        s = state or self.read()
        if (s.role, s.uid) != (t.base.role, t.base.uid):
            raise ValueError("different device")
        if (
            s.last_commit == t.transaction
            and s.revision == t.base.revision + 1
            and s.flags & 1
        ):
            return "committed"
        if s.identity == t.base.identity and s.candidate == t.transaction:
            return "pending"
        return "unknown"

    def provision_factory(self, t, *, confirmed_uid):
        """Manufacturing API only. Irreversibly designate the verified saved data as baseline."""
        if t.groups != ALL or t.base.flags & 8 or confirmed_uid != t.base.uid:
            raise ValueError("factory commissioning rejected")
        return self._action(t, 7)

    def restore_factory(self, t):
        """Stage an existing factory record, requiring separate verify and commit."""
        if t.groups != ALL or not t.base.flags & 8:
            raise ValueError("no assembly baseline")
        return self._action(t, 8)
