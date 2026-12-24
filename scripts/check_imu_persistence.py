"""Exercise SDK calibration against the firmware's Linux RAM-only RPC harness.

Run tools/slave_imu_test/build_rpc.sh with a temporary output directory
in the firmware tree, then pass that directory to this script.
"""

import argparse
import subprocess
import tempfile
from dataclasses import replace
from pathlib import Path

from xense.taccap.imu_calibration import (
    AG,
    ALL,
    IDENTITY,
    MAG,
    MODEL,
    Calibration,
    Model,
    export_calibration,
    import_calibration,
)


class SimulatedIMU:
    def __init__(self, process):
        self.process = process
        self.lose_reply = False
        self.commits = 0

    def event(self, number):
        self.process.stdin.write(bytes([number]))
        self.process.stdin.flush()

    def _calibration_rpc(self, payload):
        self.process.stdin.write(bytes([len(payload)]) + payload)
        self.process.stdin.flush()
        reply = self.process.stdout.read(456)
        if len(reply) != 456:
            raise RuntimeError("truncated host RPC")
        if len(payload) > 1 and payload[1] == 4:
            self.commits += 1
            if self.lose_reply:
                self.lose_reply = False
                raise TimeoutError("injected lost response")
        if reply[0]:
            raise Rejected(reply[0])
        return reply[1:]


class Rejected(Exception):
    pass


def expect(exception, fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except exception:
        return
    raise RuntimeError(f"{exception.__name__} expected")


def exercise(wire, role, backup):
    api = Calibration(wire)
    state = api.read()
    assert state.role == role and not state.saved.valid
    t = api.prepare(state, AG)
    api.static(t)
    v = api.verify(t)
    expected = v.active
    assert expected.gyro_words[0] == -37
    wire.lose_reply = True
    expect(TimeoutError, api.commit_verified, t, v, expected, confirmed=True)
    state = api.verify_persistence(t, v, expected)
    assert wire.commits == 1
    wire.event(250)
    state = api.verify_persistence(t, v, expected, require_restart=True)
    assert wire.commits == 1

    def save(state, groups, record):
        t = api.prepare(state, groups)
        api.stage(t, record)
        v = api.verify(t)
        api.commit_verified(t, v, record, confirmed=True)
        wire.event(250)
        return api.verify_persistence(t, v, record, require_restart=True)

    state = save(state, MAG, replace(state.saved, hard_iron_ut=(0.1, -3.0, 5.0)))
    model = Model(
        flags=15, divisor=1, matrix=IDENTITY * 2, low=20, high=40, bias=(0.01,) * 6
    )
    state = save(state, MODEL, replace(state.saved, model=model))
    export_calibration(state, backup)
    original = state.saved
    assert original == import_calibration(state, backup)
    # Provisioning is simulated once, never on a device.
    state = api.provision_factory(api.prepare(state, ALL), confirmed_uid=state.uid)
    assert state.flags & 8
    t = api.prepare(state, AG)
    api.stage(t, replace(original, gyro_words=(99, 0, 0)))
    expect(Rejected, api.verify, t)
    assert api.abort(t) == state

    t = api.prepare(state, MAG)
    api.reset(t)
    v = api.verify(t)
    wire.event(251)
    expect(ValueError, api.commit_verified, t, v, v.active, confirmed=True)
    assert api.read() == state
    assert wire.commits == 3
    t = api.prepare(state, MAG)
    api.reset(t)
    v = api.verify(t)
    wire.event(252)
    expect(Rejected, api.commit_verified, t, v, v.active, confirmed=True)
    wire.event(250)
    expect(ValueError, api.verify_persistence, t, v, v.active, require_restart=True)
    current = api.read()
    assert (
        current == replace(state, session=current.session)
        and current.session != state.session
    )

    t = api.prepare(current, AG)
    api.reset(t)
    v = api.verify(t)
    assert v.active.model.flags == 1
    empty = replace(v.active, gyro_words=(0,) * 3, accel_words=(0,) * 3, valid=0)
    api.commit_verified(t, v, empty, confirmed=True)
    wire.event(250)
    current = api.verify_persistence(t, v, empty, require_restart=True)
    assert current.active != current.saved and current.saved.valid == 0
    # Magnetic-only change must preserve the empty saved trim, even with live factory offsets.
    current = save(current, MAG, replace(current.saved, hard_iron_ut=(11.0, 0.0, 0.0)))
    current = save(current, ALL, import_calibration(current, backup))
    assert current.saved == original
    current = save(current, MAG, replace(current.saved, hard_iron_ut=(-7.0, 0.0, 0.0)))
    t = api.prepare(current, ALL)
    api.restore_factory(t)
    v = api.verify(t)
    api.commit_verified(t, v, original, confirmed=True)
    wire.event(250)
    final = api.verify_persistence(t, v, original, require_restart=True)
    assert final.active == final.saved == original and final.flags & 8
    print(f"role={role} PASS revision={final.revision} commits={wire.commits}")


def exercise_gyro(wire, role, folder):
    from xense.taccap.imu_calibration import GYRO_ONLY, save_gyro_receipt

    api = Calibration(wire)
    initial = api.read()
    assert initial.role == role and not initial.saved.valid

    def stage(state):
        t = api.prepare(state, GYRO_ONLY)
        expect(ValueError, api.static_gyro, t)
        expect(ValueError, api.static, t)
        expect(ValueError, api.reset, t)
        expect(ValueError, api.commit, t, confirmed=True)
        v = api.static_gyro(t, confirmed_stationary=True)
        assert v.active.accel_words == state.active.accel_words
        assert v.active.gyro_words[1] == state.active.gyro_words[1] - 26
        return t, api.verify(t)

    t, v = stage(initial)
    api.abort(t)
    assert api.read() == initial
    t, v = stage(initial)
    wire.event(251)
    expect(ValueError, api.commit_verified, t, v, v.active, confirmed=True)
    assert api.read() == initial and wire.commits == 0
    t, v = stage(initial)
    api.commit_verified(t, v, v.active, confirmed=True)
    wire.event(250)
    base = api.verify_persistence(t, v, v.active, require_restart=True)
    assert base.saved.accel_words == initial.active.accel_words
    assert base.chip_factory == initial.chip_factory
    rich = replace(
        base.saved,
        hard_iron_ut=(1.0, 2.0, 3.0),
        soft_iron_row_major=(1.1, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.9),
        model=Model(
            flags=15,
            divisor=1,
            low=20,
            high=40,
            bias=(0.01,) * 6,
            slope=(0.0001,) * 6,
            matrix=(1.01,) + IDENTITY[1:] + IDENTITY,
        ),
    )
    t = api.prepare(base, ALL)
    api.stage(t, rich)
    v = api.verify(t)
    base = api.commit_verified(t, v, rich, confirmed=True)
    t, v = stage(base)
    wire.event(252)
    expect(Rejected, api.commit_verified, t, v, v.active, confirmed=True)
    wire.event(250)
    assert api.read().active == base.saved
    base = api.read()
    t, v = stage(base)
    assert v.active.model.flags == 11
    assert v.active.model.matrix[:9] == base.saved.model.matrix[:9]
    assert v.active.model.slope[:3] == base.saved.model.slope[:3]
    assert v.active.model.bias[:3] == base.saved.model.bias[:3]
    assert v.active.model.bias[3:] == (0.0,) * 3
    path = folder / "receipt.json"
    save_gyro_receipt(path, t, v)
    wire.lose_reply = True
    expect(TimeoutError, api.commit_verified, t, v, v.active, confirmed=True)
    actual = api.verify_persistence(t, v, v.active)
    expect(ValueError, api.verify_gyro_restart, path)
    wire.event(250)
    cold = api.verify_gyro_restart(path)
    assert cold == replace(actual, session=cold.session)
    assert cold.revision == base.revision + 1 and wire.commits == 4
    assert cold.saved.accel_words == base.saved.accel_words
    assert cold.saved.hard_iron_ut == base.saved.hard_iron_ut
    assert cold.saved.soft_iron_row_major == base.saved.soft_iron_row_major
    print(
        f"role={role} gyro-only PASS factory, expiry, abort, corruption, lost ACK, reboot, preserved accel/mag"
    )


def main():
    if not __debug__:
        raise RuntimeError("run with assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host_dir", type=Path)
    args = parser.parse_args()
    for role, name in enumerate(("MASTER", "SLAVE"), 1):
        program = args.host_dir.resolve() / f"txn-{name}"
        with (
            tempfile.TemporaryDirectory() as tmp,
            subprocess.Popen(
                [program], stdin=subprocess.PIPE, stdout=subprocess.PIPE
            ) as child,
        ):
            try:
                exercise_gyro(SimulatedIMU(child), role, Path(tmp))
            finally:
                child.stdin.close()
            if child.wait(timeout=5):
                raise RuntimeError(f"failed {name} host process")
        with (
            tempfile.TemporaryDirectory() as tmp,
            subprocess.Popen(
                [program], stdin=subprocess.PIPE, stdout=subprocess.PIPE
            ) as child,
        ):
            try:
                exercise(SimulatedIMU(child), role, Path(tmp) / "backup.json")
            finally:
                child.stdin.close()
            if child.wait(timeout=5):
                raise RuntimeError(f"failed {name} host process")


if __name__ == "__main__":
    main()
