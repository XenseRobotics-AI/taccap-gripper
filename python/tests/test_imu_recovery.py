import math

import numpy as np
import pytest
from test_imu_fusion import sample, trace
from test_imu_tracking import tracker
from xense.taccap.imu_bias import assess_recovery
from xense.taccap.imu_compensation import CompensatedSample, GyroOutputs
from xense.taccap.imu_integration import review_motion


def _rate(i, transverse, yaw):
    return sample(
        1501 + i,
        gyro=(0.11 + transverse, -0.22, 0.36 + yaw),
    )


@pytest.fixture(scope="module")
def drift():
    b = tracker(auto_rest=True)
    for i in range(13000):
        scale = min(1, i / 6000)
        b.feed(_rate(i, 0.020 * scale, -0.026 * scale), confirmed_stationary=False)
    assert b.quality == "degraded" and b.updates == 0
    np.testing.assert_allclose(b.bias_radps, b.seed.bias_radps)
    return b


def test_recover_on_fresh_holdout_only(drift):
    from copy import deepcopy

    b = deepcopy(drift)
    for i in range(13000, 13420):
        s = _rate(i, 0.021, -0.030)
        b.feed(s)
        if i < 13419:
            assert b.updates == 0 and b.quality == "degraded"
    status = b.status()
    assert status["drift_recoveries"] == 1 and status["fresh_blocks"] == 0
    assert assess_recovery(status)["outcome"] == "recovered"
    np.testing.assert_allclose(b.motion_bias_radps, s.gyro_radps, atol=1e-12)
    # The row completing the holdout still uses the old prior.
    np.testing.assert_allclose(b.applied_radps, b.seed.bias_radps)


@pytest.mark.parametrize("spin", [-0.04, -0.025, 0.025, 0.04])
def test_both_directions_veto_even_when_turn_cancels_residual(drift, spin):
    from copy import deepcopy

    b = deepcopy(drift)
    for i in range(13000, 13840):
        b.feed(_rate(i, 0.020, -0.026 + spin))
    assert assess_recovery(b.status())["outcome"] == "timeout"
    assert b.updates == b.recoveries == 0
    for i in range(13840, 14260):
        b.feed(_rate(i, 0.020, -0.026))
    assert b.recoveries == 1 and assess_recovery(b.status())["outcome"] == "late"


def test_hold_veto_interrupts_drift_evidence(drift):
    from copy import deepcopy

    b = deepcopy(drift)
    for i in range(13000, 13400):
        b.feed(_rate(i, 0.020, -0.026))
    assert b.status()["fresh_blocks"] == 19
    b.feed(_rate(13400, 0.020, -0.026), confirmed_stationary=False)
    assert not b.status()["drift_check_active"]
    assert b.status()["fresh_blocks"] == 0 and b.updates == 0


@pytest.mark.parametrize("rate", [-0.025, 0.025, 0.03])
def test_yaw_alone_never_establishes_drift_context(rate):
    b = tracker(auto_rest=True)
    for i in range(13000):
        b.feed(_rate(i, 0, rate * min(1, i / 5000)), confirmed_stationary=False)
    for i in range(13000, 13600):
        b.feed(_rate(i, 0, rate))
    assert b.updates == 0 and b.quality == "degraded"
    assert not b.status()["drift_check_active"]


def _stream(spin=0, *, start=1000, stop=2000):
    for i in range(3001):
        w = 0.003 * math.sin(i / 500) + (spin if start <= i < stop else 0)
        s = sample(1000 + i, gyro=(0, 0, w))
        row = CompensatedSample(s, "tracking", s.accel_mps2, s.gyro_radps, (0, 0, 0))
        yield GyroOutputs(row, row._replace(gyro_radps=(0, 0, 0)))


def _review_with_context(values, tr, **options):
    return review_motion(
        values,
        tr,
        before=(sample(i) for i in range(1000)),
        after=(sample(i) for i in range(4001, 5001)),
        **options,
    )


def test_review_without_both_flanks_cannot_claim_rest():
    result = review_motion(_stream(), trace(), allow_rest_correction=True)
    assert result.reason == "insufficient context"
    np.testing.assert_array_equal(result.motion_rad, result.reviewed_rad)


@pytest.mark.parametrize("spin", [-0.025, 0.025, 0.1])
@pytest.mark.parametrize(
    "start,stop", [(0, 3001), (1000, 2000), (0, 1000), (2000, 3001)]
)
def test_review_preserves_rotation_and_ignores_preview(spin, start, stop):
    result = _review_with_context(
        _stream(spin, start=start, stop=stop), trace(), allow_rest_correction=True
    )
    assert result.reason == "directional change"
    np.testing.assert_array_equal(result.reviewed_rad, result.motion_rad)
    assert abs(math.degrees(result.reviewed_rad[-1])) > 0.2


def test_integral_review_is_explicit_and_never_rewrites_motion():
    original = list(_stream())
    prior = _review_with_context(original, trace())
    revised = _review_with_context(original, trace(), allow_rest_correction=True)
    assert prior.reason == "veto" and revised.reason == "rest hypothesis"
    np.testing.assert_array_equal(prior.motion_rad, revised.motion_rad)
    assert 0 < max(abs(revised.reviewed_rad)) < max(abs(prior.motion_rad))
    assert revised.reviewed_rad[-1] != 0
    original[1224].motion.raw.saturation_mask = 1
    with pytest.raises(ValueError):
        _review_with_context(original, trace(), allow_rest_correction=True)


def test_invalid_review_boundary_and_quality():
    rows = list(_stream())
    with pytest.raises(ValueError):
        _review_with_context(rows[:100], trace(), allow_rest_correction=True)
    with pytest.raises(ValueError):
        _review_with_context(rows[:500] + rows[501:], trace())
    with pytest.raises(ValueError):
        _review_with_context([r.preview for r in rows], trace())
    rows[500] = rows[500]._replace(motion=rows[500].motion._replace(quality="degraded"))
    assert (
        _review_with_context(rows, trace(), allow_rest_correction=True).reason == "veto"
    )


def test_recovery_records_pending_time_and_discards_disrupted_history(drift):
    from copy import deepcopy

    b = deepcopy(drift)
    for i in range(13000, 13210):
        b.feed(_rate(i, 0.020, -0.026))
    assert b.status()["recovery_evidence_s"] == pytest.approx(2)
    for i in range(13210, 13231):
        b.feed(sample(i + 1501, accel_mps2=(3, 0, 9.81)))
    assert b.status()["recovery_evidence_s"] == 0
    assert not b.status()["drift_check_active"]
    assert b.updates == 0 and assess_recovery(b.status())["outcome"] == "disturbed"


def test_context_veto_precedes_learning_and_rejects_discontinuity():
    from xense.taccap.imu_integration import motion_veto

    values = [
        sample(i, gyro=(0, 0, 0.025 if 1000 <= i < 4000 else 0)) for i in range(5000)
    ]
    before, data, after = values[:1000], values[1000:4000], values[4000:]
    assert (
        motion_veto(data, trace(), before=before, after=after) == "directional change"
    )
    assert (
        motion_veto(data, trace(), before=before[1:], after=after)
        == "insufficient context"
    )
    with pytest.raises(ValueError):
        motion_veto(data, trace(), before=before, after=after[1:])


@pytest.mark.parametrize("spin, expected", [(0.0, 1), (-0.025, 0), (0.025, 0)])
def test_release_after_transverse_step_preserves_unobservable_axis(spin, expected):
    g = np.array([0, 0.35, math.sqrt(1 - 0.35**2)])
    b = tracker(auto_rest=True, process_noise=[0.0004] * 3)

    def point(i, step, yaw):
        return sample(
            1501 + i,
            gyro=np.array([0.11, -0.22 + step, 0.36]) + g * yaw,
            accel_mps2=9.80665 * g,
        )

    for i in range(1200):
        b.feed(point(i, -0.085, -0.008), confirmed_stationary=False)
    assert b.quality == "degraded" and b.updates == 0
    for i in range(1200, 1620):
        b.feed(point(i, -0.09, -0.008 + spin))
    assert b.reanchors == b.recoveries == expected
    if expected:
        assert assess_recovery(b.status())["outcome"] == "recovered"
        np.testing.assert_allclose(
            np.degrees(b.motion_bias_radps), [0.11, -0.31, 0.36], atol=1e-10
        )
    else:
        assert b.quality == "degraded" and b.updates == 0
