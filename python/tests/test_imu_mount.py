"""Read-only 0x6B {01 0B} nominal IMU -> optical extrinsic (schema 2)."""

import struct

import pytest
import xense.taccap as t

MOUNT = struct.Struct("<8B3f4f")


def pack(
    schema=2,
    role=1,
    side=1,
    axes=1,
    source=1,
    t=(-0.02145, -0.0299, 0.0442),
    q=(0.0, 0.0, -0.70710678, 0.70710678),
):
    return MOUNT.pack(
        schema,
        role,
        side,
        axes,
        0,
        4,
        2,
        source,
        *t,
        *q,
    )


def test_decode_schema2_mount():
    m = t.IMU.decode_mount(pack())
    assert m.schema == 2
    assert (m.role, m.side, m.axes, m.source) == (1, 1, 1, 1)
    assert list(m.model_version) == [0, 4, 2]
    assert list(m.t_imu_optical_m) == pytest.approx([-0.02145, -0.0299, 0.0442])
    assert list(m.q_imu_from_optical) == pytest.approx(
        [0.0, 0.0, -0.70710678, 0.70710678]
    )


@pytest.mark.parametrize(
    "kwargs",
    [
        {"schema": 1},
        {"role": 0},
        {"side": 3},
        {"axes": 0},
        {"source": 0},
        {"t": (float("nan"), 0.0, 0.0)},
        {"q": (0.0, 0.0, 0.0, 2.0)},
    ],
)
def test_reject_invalid_mount(kwargs):
    with pytest.raises(t.ProtocolError):
        t.IMU.decode_mount(pack(**kwargs))


def test_reject_wrong_length():
    with pytest.raises(t.ProtocolError):
        t.IMU.decode_mount(pack()[:-1])


def test_read_mount_surface():
    assert callable(t.IMU.read_mount)
    assert hasattr(t, "ImuMount")


def test_base_mount_has_separate_schema_and_frame():
    raw = pack(schema=1, t=(-0.0014, 0.0299, 0.0285), q=(0, 0, 0, 1))
    mount = t.IMU.decode_base_mount(raw)
    assert isinstance(mount, t.ImuBaseMount)
    assert callable(t.IMU.read_base_mount)
    assert mount.t_base_imu_m == pytest.approx([-0.0014, 0.0299, 0.0285])
    assert mount.q_base_from_imu == [0, 0, 0, 1]
    with pytest.raises(t.ProtocolError):
        t.IMU.decode_mount(raw)
    for invalid in (pack(), raw[:-1], pack(schema=1, q=(0, 0, 0, 0))):
        with pytest.raises(t.ProtocolError):
            t.IMU.decode_base_mount(invalid)
