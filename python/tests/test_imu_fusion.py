import math
from types import SimpleNamespace as Row

import numpy as np
import pytest
from xense.taccap.imu_fusion import Attitude, GravityPolicy, GyroModel


def trace(**kw):
    return Row(
        **(
            dict(
                role=1,
                session=123,
                generation=4,
                config_valid=True,
                calibration_valid=True,
                offset_words=[1, 2, 3, 4, 5, 6],
                build_id="abc",
                accel_cfg=4,
                gyro_cfg=6,
                accel_div=10,
                gyro_div=10,
            )
            | kw
        )
    )


def sample(i, temp=30, gyro=(0, 0, 0), **kw):
    return Row(
        **(
            dict(
                mcu_timestamp_us=(i + 1) * 10000,
                seq=(65500 + i) % 65536,
                valid_flag=15,
                boot_session_id=123,
                saturation_mask=0,
                timestamp_valid=True,
                timestamp_is_64bit=True,
                timestamp_discontinuity=False,
                accel_fs=2,
                gyro_fs=3,
                accel_mps2=[0, 0, 9.80665],
                gyro_radps=np.deg2rad(gyro),
                temperature_c=temp,
            )
            | kw
        )
    )


def mag(i, angle=0, **kw):
    a = math.radians(-angle)
    return Row(
        **(
            dict(
                session=123,
                generation=4,
                mag_us=(i + 1) * 10000,
                mag_status=1,
                sample_us=(i + 1) * 10000,
                mag_uT=[40 * math.cos(a), 40 * math.sin(a), 30],
            )
            | kw
        )
    )


def window(i, temp, off=0):
    return [
        sample(200 * i + j, temp, [0, 0, 0.1 + 0.01 * (temp - 30) + off])
        for j in range(160)
    ]


def fit(**changes):
    args = dict(
        training=[window(0, 20), window(1, 30), window(2, 40)],
        validation=[window(3, 38), window(4, 22)],
        confirmed_stationary=True,
    )
    return GyroModel.fit("fixture-1", trace(), **(args | changes))


def yaw(matrix):
    return math.degrees(math.atan2(matrix[1, 0], matrix[0, 0]))


def test_thermal_roundtrip(tmp_path):
    p = tmp_path / "bias.json"
    m = fit()
    m.save(p)
    m = GyroModel.load(p, "fixture-1", trace(session=456))
    assert np.rad2deg(m.bias(35))[2] == pytest.approx(0.15)
    for name, t in [
        ("other", trace()),
        ("fixture-1", trace(offset_words=[0] * 6)),
        ("fixture-1", trace(gyro_cfg=2)),
        ("fixture-1", trace(calibration_valid=False)),
    ]:
        with pytest.raises(ValueError):
            GyroModel.load(p, name, t)
    p.write_text(p.read_text().replace("fixture-1", "fixture-2"))
    with pytest.raises(ValueError, match="checksum"):
        GyroModel.load(p, "fixture-2", trace())


@pytest.mark.parametrize(
    "bad",
    [
        dict(confirmed_stationary=False),
        dict(validation=[]),
        dict(validation=[window(1, 30), window(3, 40)]),
        dict(validation=[window(3, 38, 0.05), window(4, 22)]),
        dict(training=[window(0, 28), window(1, 30), window(2, 31)]),
        dict(training=[window(0, 20)[:120], window(1, 30), window(2, 40)]),
        dict(training=[window(0, 20, 4), window(1, 30), window(2, 40)]),
    ],
)
def test_reject_bad_fit(bad):
    with pytest.raises(ValueError):
        fit(**bad)


def test_ramp_preserves_slow_rotation_and_raw_input():
    f = Attitude("fixture-1", trace(), model=fit())
    for i in range(2001):
        t = 20 + i / 100
        s = sample(i, t, [0, 0, 0.2 + 0.01 * (t - 20)])
        original = s.gyro_radps.copy()
        r = f.feed(s)
        assert np.array_equal(s.gyro_radps, original)
    assert yaw(r) == pytest.approx(4)
    assert f.thermal
    with pytest.raises(ValueError):
        f.feed(sample(2001, 41))
    assert f.rotation is None


@pytest.mark.parametrize(
    "changes",
    [
        dict(timestamp_discontinuity=True),
        dict(timestamp_valid=False),
        dict(seq=0),
        dict(boot_session_id=1),
        dict(saturation_mask=1),
        dict(temperature_c=float("nan")),
        dict(gyro_fs=2),
        dict(valid_flag=3),
        dict(valid_flag=0),
        dict(accel_mps2=[np.nan] * 3),
        dict(mcu_timestamp_us=10000),
        dict(mcu_timestamp_us=50000),
    ],
)
def test_bad_sample_breaks_integration(changes):
    f = Attitude("fixture-1", trace(), model=fit())
    f.feed(sample(0))
    with pytest.raises(ValueError):
        f.feed(sample(1, **changes))
    assert f.rotation is None


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_fixture_axis_and_heading_bias(axis):
    f = Attitude("a", trace(), field_ut=50)
    six = Attitude("a", trace())
    up = np.eye(3)[axis]
    for i in range(3001):
        angle = min(max(0, i - 10) * 0.1, 90)
        s = sample(
            i, gyro=up * (0.1 + (10 if 10 < i <= 910 else 0)), accel_mps2=up * 9.80665
        )
        six.feed(s)
        if i == 0:
            initial = six.rotation.copy()
        m = mag(i, angle)
        m.mag_uT = initial.T @ m.mag_uT
        r = f.feed(s, m)
    assert f.mode == "9axis"
    assert yaw(six.rotation @ initial.T) == pytest.approx(93)
    assert abs(yaw(r @ initial.T) - 90) < 0.14
    assert np.allclose(r @ r.T, np.eye(3))
    assert np.allclose(r @ up, [0, 0, 1])


@pytest.mark.parametrize(
    "fault",
    [
        dict(session=99),
        dict(generation=55),
        dict(mag_status=9),
        dict(mag_status=3),
        dict(mag_us=999999),
        dict(mag_us=10000),
        dict(mag_uT=[0, 0, 50]),
        dict(mag_uT=[0, 40, 30]),
        dict(mag_uT=[40, 0, -30]),
        dict(mag_uT=[1000, 0, 0]),
        dict(mag_uT=[math.inf, 0, 30]),
    ],
)
def test_magnetic_fault_and_recovery(fault):
    f = Attitude("a", trace(), field_ut=50)
    for i in range(10):
        f.feed(sample(i), mag(i))
    assert f.mode == "9axis"
    f.feed(sample(10), mag(10, **fault))
    assert f.mode == "6axis" and abs(yaw(f.rotation)) < 1e-9
    for i in range(11, 16):
        f.feed(sample(i), mag(i))
        assert f.mode == ("9axis" if i == 15 else "6axis")


def test_cache_not_a_new_field():
    f = Attitude("a", trace(), field_ut=50)
    for i in range(60):
        f.feed(sample(i, gyro=[0, 0, 10]), mag(0))
        assert f.mode == "6axis"
    assert yaw(f.rotation) == pytest.approx(5.9)


def test_delayed_magnetic_field_does_not_pull_back_a_real_turn():
    f = Attitude("a", trace(), field_ut=50)
    for i in range(221):
        rate = 90 if i > 20 else 0
        # Magnetic observation arrived 25 ms after its actual observation time.
        m = mag(i, max(i - 22.5, 0) * 0.9, mag_us=(i + 1) * 10000 - 25000)
        f.feed(sample(i, gyro=[0, 0, rate]), m if i >= 3 else None)
    assert f.mode == "9axis"
    assert abs(abs(yaw(f.rotation)) - 180) < 0.01


def stationary_fit(**kw):
    from xense.taccap.imu_fusion import SessionGyroBias

    inputs = dict(
        device_id="main",
        trace=trace(),
        rows=(sample(i, gyro=(0.11, -0.22, 0.36)) for i in range(1501)),
        confirmed_stationary=True,
    )
    return SessionGyroBias.fit(**(inputs | kw))


def test_session_bias_uses_only_stationary_past_and_preserves_slow_rotation():
    bias = stationary_fit()
    assert bias.count == 1501
    pose = Attitude("main", trace(), stationary_bias=bias)
    for i in range(1501, 1602):
        row = sample(i, gyro=(0.11, -0.22, 0.37))
        rotation = pose.feed(row)
    assert not pose.thermal
    assert yaw(rotation) == pytest.approx(0.01)
    assert np.rad2deg(pose.corrected_gyro) == pytest.approx([0, 0, 0.01])
    assert np.rad2deg(row.gyro_radps) == pytest.approx([0.11, -0.22, 0.37])
    assert pose.linear_accel_world_mps2 == pytest.approx([0, 0, 0])
    assert pose.rpy_deg == pytest.approx([0, 0, 0.01])
    theta = math.radians(0.01) / 2
    assert pose.quaternion_wxyz == pytest.approx(
        [math.cos(theta), 0, 0, math.sin(theta)]
    )


def test_session_bias_rejects_training_motion_gap_temperatures_and_missing_confirmation():
    with pytest.raises(ValueError):
        stationary_fit(confirmed_stationary=False)
    with pytest.raises(ValueError):
        stationary_fit(rows=[sample(i) for i in range(1499)])
    for bad in [
        sample(155, gyro=(0, 5, 0)),
        sample(155, temp=33),
        sample(155, saturation_mask=1),
        sample(155, timestamp_valid=False),
        sample(155, seq=0),
        sample(155, mcu_timestamp_us=1567000),
        sample(155, accel_mps2=[0, 0, 13]),
    ]:
        with pytest.raises(ValueError):
            stationary_fit(rows=(sample(i) if i != 155 else bad for i in range(1501)))


def test_session_bias_fails_closed_on_epoch_change_reuse_or_double_correction():
    bias = stationary_fit()
    for sn, t in [
        ("other", trace()),
        ("main", trace(session=2)),
        ("main", trace(generation=5)),
        ("main", trace(accel_div=2)),
    ]:
        with pytest.raises(ValueError):
            Attitude(sn, t, stationary_bias=bias)
    for extra in (dict(model=fit()), dict(residual=object())):
        with pytest.raises(ValueError):
            Attitude("main", trace(), stationary_bias=bias, **extra)
    pose = Attitude("main", trace(), stationary_bias=bias)
    for bad in [sample(1499), sample(1500), sample(1501, temp=32)]:
        with pytest.raises(ValueError):
            pose.feed(bad)
        with pytest.raises(ValueError):
            _ = pose.quaternion_wxyz


def test_pose_outputs_inverted_gravity_and_rotation_axes():
    pose = Attitude("main", trace())
    pose.feed(sample(0, accel_mps2=[0, 0, -9.80665]))
    assert pose.quaternion_wxyz == pytest.approx([0, 1, 0, 0])
    assert pose.linear_accel_world_mps2 == pytest.approx([0, 0, 0])
    pose.feed(sample(1, accel_mps2=[0, 0, -12]))
    assert pose.linear_accel_world_mps2 == pytest.approx([0, 0, 12 - 9.80665])
    pose.reset()
    pose.feed(sample(0, accel_mps2=[0, 9.80665, 0]))
    assert pose.rpy_deg == pytest.approx([90, 0, 0])
    pose.reset()
    pose.feed(sample(0, accel_mps2=[-9.80665, 0, 0]))
    assert pose.rpy_deg == pytest.approx([0, 90, 0])


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("degrees", [-179, -101, 50, 175])
def test_attitude_quaternion_all_rotations(axis, degrees):
    pose = Attitude("main", trace())
    pose.feed(sample(0))
    rate = np.zeros(3)
    rate[axis] = degrees
    for i in range(1, 101):
        pose.feed(sample(i, gyro=rate, accel_mps2=[0, 0, 0]))
    expected = np.zeros(4)
    expected[0] = math.cos(math.radians(degrees) / 2)
    expected[axis + 1] = math.sin(math.radians(degrees) / 2)
    assert pose.quaternion_wxyz == pytest.approx(expected)


@pytest.mark.parametrize("position", [1501, 1502])
def test_session_bias_rejects_a_time_gap_even_if_the_sequence_is_contiguous(position):
    pose = Attitude("main", trace(), stationary_bias=stationary_fit())
    if position == 1502:
        pose.feed(sample(1501))
    with pytest.raises(ValueError, match="period"):
        pose.feed(sample(position, mcu_timestamp_us=(position + 2) * 10000))
    with pytest.raises(ValueError):
        _ = pose.linear_accel_world_mps2


def test_session_bias_rejects_brief_rotation_inside_otherwise_stable_training():
    with pytest.raises(ValueError):
        stationary_fit(
            rows=[sample(i, gyro=(0, 0, 1.9 if i == 320 else 0)) for i in range(1501)]
        )


@pytest.mark.parametrize("variant", ["direction", "dip", "field", "unknown"])
def test_hold_last_trusted_direction_during_disturbance(variant):
    pose = Attitude("main", trace(), field_ut=50)
    for i in range(10):
        pose.feed(sample(i), mag(i))
    for i in range(10, 110):
        change = {
            "direction": dict(angle=10),
            "dip": dict(mag_uT=[37, 0, 33.630343]),
            "field": dict(mag_uT=[44, 0, 33]),
            "unknown": dict(mag_status=0x21),
        }[variant]
        pose.feed(sample(i), mag(i, **change))
        assert pose.mode == "6axis"
        assert abs(yaw(pose.rotation)) < 1e-8
    for i in range(110, 115):
        pose.feed(sample(i), mag(i))
        assert pose.mode == ("9axis" if i == 114 else "6axis")


def test_bias_holdout_quantifies_residual_without_retraining():
    bias = stationary_fit()
    rows = [sample(i, gyro=(0.11, -0.22, 0.361)) for i in range(1501, 4502)]
    report = bias.validate("main", trace(), rows, confirmed_stationary=True)
    assert report["duration_s"] == pytest.approx(30)
    assert report["vertical_raw_rad"] == pytest.approx(math.radians(10.83))
    assert report["vertical_net_rad"] == pytest.approx(math.radians(0.03))
    assert report["vertical_peak_rad"] == pytest.approx(math.radians(0.03))
    assert np.rad2deg(report["residual_radps"]) == pytest.approx([0, 0, 0.001])
    assert np.rad2deg(bias.bias_radps) == pytest.approx([0.11, -0.22, 0.36])
    for invalid in (rows[1:], rows[:-1], [sample(i) for i in range(3001)]):
        with pytest.raises(ValueError):
            bias.validate("main", trace(), invalid, confirmed_stationary=True)
    with pytest.raises(ValueError):
        bias.validate("main", trace(), rows, confirmed_stationary=False)
    with pytest.raises(ValueError):
        bias.validate("other", trace(), rows, confirmed_stationary=True)
    rows[-1].temperature_c = 32
    with pytest.raises(ValueError):
        bias.validate("main", trace(), rows, confirmed_stationary=True)


def test_qualified_bias_continues_only_after_holdout_with_no_refit():
    estimate = stationary_fit()
    rows = [sample(i, gyro=(0.11, -0.22, 0.3605)) for i in range(1501, 4502)]
    checked, report = estimate.qualify(
        "main",
        trace(),
        rows,
        confirmed_stationary=True,
        max_net_deg=0.03,
        max_peak_deg=0.05,
    )
    assert checked.bias_radps == estimate.bias_radps
    assert checked.last_us == estimate.last_us and checked.count == 1501
    assert math.degrees(report["vertical_net_rad"]) == pytest.approx(0.015)
    for wrong in (rows[0], rows[-1], sample(4503)):
        with pytest.raises(ValueError):
            Attitude("main", trace(), stationary_bias=checked).feed(wrong)
    pose = Attitude("main", trace(), stationary_bias=checked)
    pose.feed(sample(4502, gyro=(0.11, -0.22, 0.56)))
    np.testing.assert_allclose(np.rad2deg(pose.corrected_gyro), (0, 0, 0.2), atol=1e-9)


@pytest.mark.parametrize("issue", ["net", "peak", "duration", "invalid", "motion"])
def test_qualify_requires_independent_net_and_peak(issue):
    estimate = stationary_fit()

    def drift(i):
        if issue == "net":
            return -0.002
        if issue == "peak":
            return 0.005 if i < 3001 else -0.005
        if issue == "motion" and i == 2000:
            return 2
        return 0

    rows = [
        sample(i, gyro=(0.11, -0.22, 0.36 + drift(i)))
        for i in range(1501, 4502 + (5 if issue == "duration" else 0))
    ]
    with pytest.raises(ValueError):
        estimate.qualify(
            "main",
            trace(),
            rows,
            confirmed_stationary=True,
            max_net_deg=0.03,
            max_peak_deg=float("nan") if issue == "invalid" else 0.05,
        )


@pytest.mark.parametrize("change", ["angle", "strength", "dip"])
def test_cumulative_disturbance_cannot_walk_the_field_reference(change):
    pose = Attitude("main", trace(), field_ut=50)
    for i in range(216):
        ratio = np.clip((i - 10) / 8, 0, 1) if i < 210 else 0
        dip = 0.6 + (0.09 * ratio if change == "dip" else 0)
        strength = 50 + (6 * ratio if change == "strength" else 0)
        m = (
            mag(i, angle=10 * ratio)
            if change == "angle"
            else mag(i, mag_uT=[strength * math.sqrt(1 - dip**2), 0, strength * dip])
        )
        pose.feed(sample(i), m)
        if i >= 18:
            assert (pose.mode == "9axis") == (i >= 214)
        assert abs(yaw(pose.rotation)) < 0.1


def test_changing_field_strength_during_initial_lock_is_not_stable():
    pose = Attitude("main", trace(), field_ut=50)
    for i in range(20):
        pose.feed(sample(i), mag(i, mag_uT=[44, 0, 33]) if i % 2 else mag(i))
        assert pose.mode == "6axis"


@pytest.mark.parametrize("g", [0.05, 0.1, 0.2, 0.3])
def test_gravity_translation_and_reacquire(g):
    fixed = Attitude("SN", trace())
    guarded = Attitude("SN", trace(), field_ut=50, gravity_policy=GravityPolicy())
    for i in range(110):
        row = sample(i, accel_mps2=[9.80665 * g if i >= 10 else 0, 0, 9.80665])
        fixed.feed(row)
        guarded.feed(row, mag(i))
        if i >= 10:
            assert guarded.mode == "gyro"
            assert guarded.gravity_reason == "direction"
            assert guarded.gravity_weight == 0
            assert guarded.gravity_residual_deg == pytest.approx(
                math.degrees(math.atan(g))
            )
            assert guarded.rpy_deg[1] == pytest.approx(0)
            np.testing.assert_allclose(guarded.corrected_accel, row.accel_mps2)
    assert abs(fixed.rpy_deg[1]) > 2
    guarded.feed(sample(110), mag(110))
    assert guarded.gravity_weight == pytest.approx(0.04)
    assert guarded.gravity_reason == "recovering" and guarded.mode == "6axis"
    for i in range(111, 145):
        guarded.feed(sample(i), mag(i))
    assert guarded.gravity_weight == 1
    assert guarded.mode == "9axis"
    with pytest.raises(ValueError, match="discontinuous"):
        guarded.feed(sample(144))
    assert guarded.gravity_residual_deg is None
    assert guarded.gravity_weight == 0


def test_adaptive_gravity_retains_tilt_at_measured_sample_times():
    pose = Attitude("SN", trace(), gravity_policy=GravityPolicy())
    for i in range(51):
        angle = 0.02 * i
        pose.feed(
            sample(
                i,
                gyro=(math.degrees(2), 0, 0),
                accel_mps2=[0, 9.80665 * math.sin(angle), 9.80665 * math.cos(angle)],
            )
        )
        assert pose.gravity_weight == 1
        assert pose.quaternion_wxyz[1] == pytest.approx(math.sin(angle / 2), abs=1e-7)
    pose.feed(sample(51, accel_mps2=[0, 0, 0]))
    assert pose.gravity_reason == "magnitude" and pose.gravity_weight == 0


def test_gravity_partial_weight_and_policy():
    for kw in (
        {"reject_deg": 0.5},
        {"gain": False},
        {"recovery_s": 0},
        {"gain": math.inf},
        {"full_deg": math.nan},
    ):
        with pytest.raises(ValueError):
            GravityPolicy(**kw)
    with pytest.raises(ValueError):
        Attitude("SN", trace(), gravity_policy=True)
    pose = Attitude("SN", trace(), gravity_policy=GravityPolicy())
    pose.feed(sample(0))
    pose.feed(
        sample(1, accel_mps2=[9.80665 * math.tan(math.radians(1.75)), 0, 9.80665])
    )
    assert pose.gravity_weight == pytest.approx(0.5)
    assert pose.gravity_reason == "direction"


@pytest.mark.parametrize("extra,weight", [(0.025, 1.0), (0.04, 0.5), (0.06, 0)])
def test_gravity_magnitude_envelope(extra, weight):
    pose = Attitude("SN", trace(), gravity_policy=GravityPolicy())
    pose.feed(sample(0))
    pose.feed(sample(1, accel_mps2=[0, 0, 9.80665 * (1 + extra)]))
    assert pose.gravity_weight == pytest.approx(weight)
    assert pose.gravity_reason == ("trusted" if weight == 1 else "magnitude")
