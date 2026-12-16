import math
from dataclasses import replace

import numpy as np
import pytest
from test_imu_fusion import mag, sample, stationary_fit, trace
from test_imu_magnetic import fit
from xense.taccap.imu_fusion import Attitude


def tracker(**kw):
    from xense.taccap.imu_bias import DynamicGyroBias

    return DynamicGyroBias(
        "main",
        trace(),
        stationary_fit(),
        **({"density": [1.5e-4] * 3, "process_noise": [8e-5] * 3} | kw),
    )


def row(i, d=0.01, **kw):
    return sample(1501 + i, gyro=[0.11, -0.22, 0.36 + d], **kw)


def test_only_verified_stationarity_updates_future_samples():
    b = tracker()
    f = Attitude("main", trace(), dynamic_bias=b)
    for i in range(101):
        s = row(i)
        f.feed(s, confirmed_stationary=True)
        assert np.rad2deg(f.corrected_gyro[2]) == pytest.approx(0.01)
        assert np.rad2deg(s.gyro_radps[2]) == pytest.approx(0.37)
    assert b.updates == 1
    before = b.bias_radps
    sigma = b.sigma_radps
    assert 0.36 < np.rad2deg(before[2]) < 0.37
    for i in range(101, 401):
        f.feed(row(i))
    assert b.bias_radps == b.seed.bias_radps and b.updates == 1
    assert np.rad2deg(f.corrected_gyro[2]) == pytest.approx(0.01)
    assert all(x > y for x, y in zip(b.sigma_radps, sigma))
    assert b.reason == "unconfirmed"


def test_reject_unconfirmed_slow_spin_and_reset_partial_window():
    b = tracker()
    for i in range(201):
        velocity = b.feed(row(i), confirmed_stationary=(i != 100))
        assert np.rad2deg(velocity[2]) == pytest.approx(0.01)
    assert b.updates == 0
    for i in range(201, 405):
        b.feed(row(i, d=0.1), confirmed_stationary=(i != 201))
    assert b.updates == 0


@pytest.mark.parametrize(
    "fault",
    [
        dict(temp=33),
        dict(mcu_timestamp_us=15014000),
        dict(seq=12),
        dict(boot_session_id=111),
        dict(saturation_mask=1),
    ],
)
def test_discontinuity_invalidates_tracker(fault):
    b = tracker()
    with pytest.raises(ValueError):
        b.feed(row(0, **fault))
    with pytest.raises(ValueError):
        b.feed(row(0))


def test_no_double_compensation_or_unqualified_magnetic_input():
    b = tracker()
    for extra in [dict(stationary_bias=stationary_fit()), dict(field_ut=50)]:
        with pytest.raises(ValueError):
            Attitude("main", trace(), dynamic_bias=b, **extra)
    with pytest.raises(ValueError):
        Attitude("main", trace(generation=7), dynamic_bias=b)
    with pytest.raises(ValueError):
        tracker(process_noise=(1e-5, 0, 1e-4))
    with pytest.raises(ValueError):
        tracker(density=(1e-5, float("nan"), 1e-4))


def test_uncertainty_stops_stale_compensation():
    b = tracker(process_noise=(0.0008,) * 3, strict=True)
    with pytest.raises(ValueError, match="uncertain"):
        for i in range(400):
            b.feed(row(i))
    assert b.updates == 0


def test_mag_validation_cannot_be_replaced_by_good_looking_numbers():
    m = fit()
    for changed in [
        replace(m, validation_rms_ut=1e-9),
        replace(m, hard_iron_ut=(0, 0, 0)),
        replace(m, validation_peak_ut=6),
    ]:
        with pytest.raises(ValueError):
            Attitude("a", trace(), magnetic_calibration=changed)


def test_repeated_observations_do_not_make_an_independent_sweep():
    from test_imu_magnetic import observations

    data = observations(400)
    for i, s in enumerate(data):
        s.raw = data[i % 50].raw.copy()
    with pytest.raises(ValueError):
        fit(training=data)


@pytest.mark.parametrize("change", ["angle", "dip", "strength"])
def test_slow_ramp_and_bad_status_on_cache_hit(change):
    p = Attitude("a", trace(), field_ut=50)
    for i in range(620):
        part = min(1, max(0, (i - 50) / 240)) if i < 610 else 0
        strength = 50 + 6 * part if change == "strength" else 50
        dip = 0.6 + 0.09 * part if change == "dip" else 0.6
        m = (
            mag(i, angle=12 * part)
            if change == "angle"
            else mag(i, mag_uT=[strength * math.sqrt(1 - dip * dip), 0, strength * dip])
        )
        if i == 10:
            m = mag(i, mag_us=100000, mag_status=3)
        p.feed(sample(i), m)
        if 10 <= i <= 15:
            assert (p.mode == "9axis") == (i == 15)
        if i >= 295:
            assert (p.mode == "9axis") == (i >= 614)


def test_motion_handoff_uses_completed_means_not_last_transient():
    b = tracker()
    for i in range(16 * 101):
        b.feed(row(i, d=0.02 if i >= 15 * 101 else 0.004), confirmed_stationary=True)
    assert b.updates == 16
    assert np.rad2deg(b.motion_bias_radps[2]) == pytest.approx(0.365)
    assert b.bias_radps[2] > b.motion_bias_radps[2]
    corrected = b.feed(row(16 * 101, d=1.0))
    assert np.rad2deg(corrected[2]) == pytest.approx(0.995)
    assert b.bias_radps == b.motion_bias_radps
    assert b.updates == 16


def test_chi_square_rejection_does_not_refresh_confidence():
    b = tracker(density=[1e-5] * 3, process_noise=[1e-6] * 3)
    old = b.sigma_radps
    for i in range(101):
        b.feed(row(i, d=0.05), confirmed_stationary=True)
    assert b.rejections == 1 and b.reason == "innovation" and b.updates == 0
    assert b.innovation_squared > 11.345 and b.sigma_radps[0] > old[0]


def test_qualified_bias_cannot_be_copied_with_different_parameters():
    data = [row(i, d=0.0) for i in range(3001)]
    seed = stationary_fit()
    checked, _ = seed.qualify(
        "main",
        trace(),
        data,
        confirmed_stationary=True,
        max_net_deg=0.03,
        max_peak_deg=0.05,
    )
    assert checked.qualified
    Attitude("main", trace(), stationary_bias=checked, field_ut=50)
    for invalid in [
        seed,
        replace(checked, bias_radps=(0.0, 0.0, 0.0)),
        replace(seed, holdout_end=checked.holdout_end),
    ]:
        assert not invalid.qualified
        with pytest.raises(ValueError):
            Attitude("main", trace(), stationary_bias=invalid, field_ut=50)


def test_fresh_flag_cannot_resurrect_bad_sample():
    p = Attitude("a", trace(), field_ut=50)
    for i in range(6):
        p.feed(sample(i), mag(i))
    p.feed(sample(6), mag(6, mag_status=3))
    for i in range(7, 12):
        p.feed(sample(i), mag(i - 1))
        assert p.mode == "6axis"
    p.feed(sample(12), mag(11))
    assert p.mode == "9axis"


def test_saved_calibration_must_be_plausible_and_consistent():
    from xense.taccap.imu_calibration import IDENTITY, Record, State
    from xense.taccap.imu_magnetic import check_device_field

    record = Record((4, -5, 6), (0, 1, -2), 1, (0, 0, 0), IDENTITY)
    state = State("11" * 12, 1, 123, 1, 0, 0, 0, 3, 5, record, record, ())
    check_device_field(state)
    extreme = replace(record, soft_iron_row_major=(0.25, 0, 0, 0, 1, 0, 0, 0, 1))
    for s in [
        replace(state, candidate=3),
        replace(state, flags=7),
        replace(state, active=extreme, saved=extreme),
        replace(state, active=extreme),
    ]:
        with pytest.raises(ValueError):
            check_device_field(s)


def test_pose_failure_invalidates_dynamic_filter_even_before_update():
    b = tracker()
    pose = Attitude("main", trace(), dynamic_bias=b)
    with pytest.raises(ValueError):
        pose.feed(row(0, saturation_mask=3))
    with pytest.raises(ValueError, match="invalidated"):
        b.feed(row(0))


def test_delayed_magnetic_readback_expires_at_observation_time():
    pose = Attitude("main", trace(), field_ut=50)
    for i in range(12):
        pose.feed(sample(i), mag(i - 2) if i >= 2 else None)
    assert pose.mode == "9axis"
    pose.feed(sample(12))
    pose.feed(sample(13))
    assert pose.mode == "6axis" and pose.reason == "mag stale"


def test_profile_jump_and_false_holdout_do_not_start_updates():
    from xense.taccap.imu_bias import DynamicGyroBias

    with pytest.raises(ValueError):
        DynamicGyroBias(
            "main",
            trace(),
            replace(stationary_fit(), holdout_end=(1, 123)),
            density=(1.5e-4,) * 3,
            process_noise=(8e-5,) * 3,
        )
    b = tracker()
    b._trace.gyro_cfg = 4
    with pytest.raises(ValueError):
        b.feed(row(0, gyro_fs=2))
