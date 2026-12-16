"""IMU calibration transactions. Each write is explicit and sent at most once.

Use Calibration(g.imu) with a stopped, exclusive connection. Only a read
can resolve a lost reply. A negative query does not authorize another write.
"""

import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import struct
import tempfile
from dataclasses import asdict, dataclass, replace

_KEY = struct.Struct("<4B12sQQI")
_TRIM = struct.Struct("<6hB")
_RECORD = struct.Struct("<6hB12f")
AG, MAG, BOTH, MODEL, ALL = 1, 2, 3, 4, 7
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
            or groups > 7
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


def import_calibration(state, path):
    """Validate only, with no device I/O. Never trust file-provided transaction keys."""
    path = Path(path)
    if path.stat().st_size > 65536:
        raise ValueError("oversize calibration")
    doc = json.loads(path.read_text())
    p = doc["payload"]
    if (
        p["schema"] != 1
        or p["frame"] != "chip-trims/device-uT-row-major"
        or (p["uid"], p["role"]) != (state.uid, state.role)
        or doc["sha256"] != _digest(p)
    ):
        raise ValueError("calibration identity, schema or checksum mismatch")
    fields = dict(p["saved"])
    fields["model"] = Model(**fields["model"])
    return Record.decode(Record(**fields).encode())


@dataclass(frozen=True)
class Ticket:
    base: State
    groups: int
    transaction: int


class Calibration:
    """Call prepare before sending anything and keep the ticket across timeouts."""

    def __init__(self, imu):
        self.imu = imu

    def read(self):
        return State.decode(self.imu._calibration_rpc(b"\x01"))

    @staticmethod
    def prepare(state, groups=BOTH):
        if state.flags & 2 or state.candidate or groups not in range(1, 8):
            raise ValueError("storage blocked, busy or invalid group")
        return Ticket(state, groups, secrets.randbits(64) or 1)

    def _action(self, t, action, body=b""):
        b = t.base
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

    def verify(self, t):
        return self._action(t, 3)

    def commit(self, t, *, confirmed=False):
        if confirmed is not True:
            raise ValueError("explicit confirmation required")
        return self._action(t, 4)

    def abort(self, t):
        return self._action(t, 5)

    def reset(self, t):
        """Stage chip defaults or identity magnetics. No factory assembly archive is assumed."""
        return self._action(t, 6)

    def query_commit(self, t, state=None):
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
