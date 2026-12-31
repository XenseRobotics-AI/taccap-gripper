"""Faults that can pass a transaction-ID-only check."""

from dataclasses import replace

import pytest
from xense.taccap.imu_calibration import (
    AG,
    ALL,
    IDENTITY,
    MAG,
    MODEL,
    Calibration,
    Model,
    Record,
    State,
    Ticket,
)

BASE = Record((0, 0, 0), (0, 0, 0), 0, (0.0,) * 3, IDENTITY)
CHIP = replace(BASE, accel_words=(0, -251, 0), valid=1)
BEFORE = State(
    "ab" * 12, 1, 77, 10, 0, 0, 0, 13, 5, BASE, CHIP, (0, 0, 0, 0, -251, 0, 1)
)
TICKET = Ticket(BEFORE, AG, 21)
TARGET = replace(CHIP, gyro_words=(-37, 0, 0))
VERIFIED = replace(BEFORE, phase=2, groups=AG, candidate=21, active=TARGET)
AFTER = replace(BEFORE, revision=11, last_commit=21, active=TARGET, saved=TARGET)
BAD = replace(TARGET, hard_iron_ut=(1.0, 0.0, 0.0))


class Link(Calibration):
    def __init__(self, pre=VERIFIED, post=AFTER):
        self.now = pre
        self.post = post
        self.writes = 0

    def read(self):
        return self.now

    def commit(self, t, *, confirmed=False):
        assert confirmed is True
        self.writes += 1
        self.now = self.post
        return AFTER


@pytest.mark.parametrize(
    "key, value",
    [
        ("phase", 1),
        ("candidate", 22),
        ("active", BAD),
        ("saved", TARGET),
        ("revision", 11),
        ("last_commit", 14),
        ("session", 88),
        ("groups", MAG),
        ("flags", 7),
        ("chip_factory", (0,) * 7),
    ],
)
def test_no_commit_on_stale_or_changed_candidate(key, value):
    link = Link(pre=replace(VERIFIED, **{key: value}))
    with pytest.raises(ValueError):
        link.commit_verified(TICKET, VERIFIED, TARGET, confirmed=True)
    assert link.writes == 0


@pytest.mark.parametrize(
    "key, value",
    [
        ("saved", BAD),
        ("active", BAD),
        ("revision", 12),
        ("last_commit", 22),
        ("session", 88),
        ("uid", "cd" * 12),
        ("role", 2),
        ("flags", 7),
        ("flags", 4),
        ("flags", 13),
        ("flags", 1),
        ("chip_factory", (0,) * 7),
        ("candidate", 22),
    ],
)
def test_false_successful_receipt_is_rejected_without_resend(key, value):
    link = Link(post=replace(AFTER, **{key: value}))
    with pytest.raises(ValueError):
        link.commit_verified(TICKET, VERIFIED, TARGET, confirmed=True)
    assert link.writes == 1


def test_immediate_and_post_restart_are_separate_checks():
    link = Link()
    with pytest.raises(ValueError):
        link.commit_verified(TICKET, VERIFIED, TARGET)
    with pytest.raises(ValueError):
        link.commit_verified(TICKET, VERIFIED, BAD, confirmed=True)
    assert link.commit_verified(TICKET, VERIFIED, TARGET, confirmed=True) == AFTER
    with pytest.raises(ValueError):
        link.verify_persistence(TICKET, VERIFIED, TARGET, require_restart=True)
    link.now = replace(AFTER, session=88)
    assert (
        link.verify_persistence(TICKET, VERIFIED, TARGET, require_restart=True)
        == link.now
    )
    assert link.writes == 1


@pytest.mark.parametrize("groups", [AG, MAG, MODEL, ALL])
def test_unselected_groups_and_auto_cleared_residuals(groups):
    model = Model(flags=7, divisor=1, matrix=IDENTITY * 2)
    old = replace(TARGET, model=model)
    base = replace(BEFORE, saved=old, active=old)
    t = Ticket(base, groups, 21)
    requested = replace(old, hard_iron_ut=(2.0, 0.0, 0.0))
    candidate = replace(VERIFIED, groups=groups, saved=old, active=requested)
    link = Link(pre=candidate, post=replace(AFTER, saved=requested, active=requested))
    if groups in (AG, MODEL):
        with pytest.raises(ValueError):
            link.commit_verified(t, candidate, requested, confirmed=True)
        assert not link.writes
    else:
        assert (
            link.commit_verified(t, candidate, requested, confirmed=True).saved
            == requested
        )
    if groups == AG:
        candidate = replace(candidate, active=old)
        link = Link(pre=candidate)
        with pytest.raises(ValueError):
            link.commit_verified(t, candidate, old, confirmed=True)
        assert not link.writes


def test_factory_registers_distinct_from_empty_saved_trim():
    candidate = replace(VERIFIED, active=CHIP)
    link = Link(pre=candidate, post=replace(AFTER, saved=BASE, active=CHIP))
    assert link.commit_verified(TICKET, candidate, BASE, confirmed=True).active == CHIP
    link.now = replace(link.now, saved=CHIP)
    with pytest.raises(ValueError):
        link.verify_persistence(TICKET, candidate, BASE)


def test_unsupported_extension_does_not_retry_or_fall_back():
    calls = []

    class Legacy:
        def _calibration_rpc(self, payload):
            calls.append(payload)
            raise RuntimeError("InvalidCmd")

    with pytest.raises(RuntimeError, match="InvalidCmd"):
        Calibration(Legacy()).commit_verified(TICKET, VERIFIED, TARGET, confirmed=True)
    assert calls == [b"\x01"]


def test_gyro_only_whitelist_and_restart(tmp_path):
    from xense.taccap.imu_calibration import GYRO_ONLY, save_gyro_receipt

    ticket = replace(TICKET, groups=GYRO_ONLY)
    verified = replace(VERIFIED, groups=GYRO_ONLY)
    path = tmp_path / "gyro.json"
    save_gyro_receipt(path, ticket, verified)
    link = Link(pre=verified)
    for change in [
        dict(accel_words=(0, 0, 0)),
        dict(valid=0),
        dict(hard_iron_ut=(1.0, 2.0, 3.0)),
        dict(soft_iron_row_major=tuple(x * 1.1 for x in IDENTITY)),
        dict(model=Model(flags=1, divisor=1, matrix=IDENTITY * 2)),
    ]:
        bad = replace(TARGET, **change)
        link.now = replace(verified, active=bad)
        with pytest.raises(ValueError):
            link.commit_verified(ticket, link.now, bad, confirmed=True)
    assert link.writes == 0
    cold = replace(AFTER, session=88)
    for change in [
        dict(session=77),
        dict(uid="ff" * 12),
        dict(role=2),
        dict(saved=BAD),
        dict(active=BAD),
        dict(last_commit=1),
        dict(revision=10),
        dict(chip_factory=(0,) * 7),
        dict(flags=13),
    ]:
        link.now = replace(cold, **change)
        with pytest.raises(ValueError):
            link.verify_gyro_restart(path)
    link.now = cold
    assert link.verify_gyro_restart(path) == cold
    path.write_text(path.read_text().replace("ab" * 12, "cd" * 12))
    with pytest.raises(ValueError):
        link.verify_gyro_restart(path)


def test_gyro_receipt_preserves_signed_zero_after_axis_change(tmp_path):
    from xense.taccap.imu_calibration import GYRO_ONLY, save_gyro_receipt

    model = Model(flags=7, divisor=1, matrix=IDENTITY * 2)
    original = replace(CHIP, model=model)
    before = replace(BEFORE, saved=original, active=original)
    ticket = replace(TICKET, base=before, groups=GYRO_ONLY)
    cleared = replace(model, flags=3, bias=(0.0,) * 3 + (-0.0, -0.0, 0.0))
    target = replace(TARGET, model=cleared)
    verified = replace(VERIFIED, groups=GYRO_ONLY, saved=original, active=target)
    path = tmp_path / "gyro.json"
    bad = replace(target, model=replace(cleared, bias=(0.01,) * 6))
    with pytest.raises(ValueError):
        save_gyro_receipt(path, ticket, replace(verified, active=bad))
    save_gyro_receipt(path, ticket, verified)
    cold = replace(AFTER, session=88, saved=target, active=target)
    assert Link(pre=cold).verify_gyro_restart(path) == cold
    # A changed wire record must still fail the post-reboot comparison.
    changed = replace(target, model=replace(cleared, bias=(0.0,) * 6))
    with pytest.raises(ValueError, match="not confirmed"):
        Link(pre=replace(cold, saved=changed, active=changed)).verify_gyro_restart(path)


def test_gyro_only_rejected_command_cannot_fall_back():
    from xense.taccap.imu_calibration import GYRO_ONLY

    sent = []

    class Old:
        def _calibration_rpc(self, payload):
            sent.append(payload)
            raise RuntimeError("InvalidCmd")

    api = Calibration(Old())
    api.read = lambda: BEFORE
    with pytest.raises(RuntimeError, match="InvalidCmd"):
        api.static_gyro(api.prepare(BEFORE, GYRO_ONLY), confirmed_stationary=True)
    assert len(sent) == 1 and sent[0][:4] == bytes([1, 9, 1, 8])
