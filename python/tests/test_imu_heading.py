from dataclasses import replace
from math import radians, remainder, tau

import pytest
from test_imu_fusion import trace
from xense.taccap.imu_heading import ReferencedHeading, YawReference


def ref(i):
    return YawReference(
        "a",
        123,
        4,
        "encoder",
        int(i * 10000),
        remainder(radians(179 + 0.6 * i), tau),
        radians(0.01),
        True,
        True,
    )


def init():
    h = ReferencedHeading("a", trace(), source_id="encoder")
    for i in range(1, 8):
        r = ref(i)
        output = h.update(
            trace(),
            r.time_us,
            r.yaw_rad + radians(0.1),
            reference=ref(i - 1.5) if i > 2 else None,
        )
        assert abs(remainder(output - r.yaw_rad, tau)) <= radians(0.10001)
    assert h.locked and h.accepted == 3 and h.rejected == 0
    assert -0.1 < h.offset_rad / radians(1) < -0.05
    return h


def test_delayed_reference_wrap_and_coasting():
    h = init()
    offset = h.offset_rad
    for i in range(8, 40):
        angle = h.update(trace(), ref(i).time_us, ref(i).yaw_rad)
        assert remainder(angle - ref(i).yaw_rad, tau) == pytest.approx(offset)
    assert not h.locked
    for i in range(40, 43):
        h.update(trace(), ref(i).time_us, ref(i).yaw_rad, reference=ref(i))
        assert h.locked == (i == 42)


@pytest.mark.parametrize(
    "change",
    [
        dict(independent=False),
        dict(valid=False),
        dict(time_us=55000),
        dict(time_us=20000),
        dict(time_us=81000),
        dict(session=124),
        dict(generation=7),
        dict(source_id="bad"),
        dict(device_id="b"),
        dict(sigma_rad=0.02),
        dict(sigma_rad=0),
        dict(yaw_rad=float("nan")),
        dict(yaw_rad=0.0),
        dict(yaw_rad=ref(8).yaw_rad + radians(0.6)),
    ],
)
def test_bad_reference_never_changes_offset(change):
    h = init()
    offset = h.offset_rad
    h.update(trace(), 80000, ref(8).yaw_rad, reference=replace(ref(8), **change))
    assert not h.locked and h.offset_rad == offset and h.rejected == 1


def test_clock_gap_and_generation_require_restart():
    for tick, t in [
        (True, trace()),
        (70000, trace()),
        (110000, trace()),
        (80000, trace(generation=6)),
    ]:
        h = init()
        with pytest.raises(ValueError):
            h.update(t, tick, 0.0)
        with pytest.raises(ValueError, match="invalidated"):
            h.update(trace(), 80000, 0.0)
