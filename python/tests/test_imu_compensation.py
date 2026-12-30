"""Boot changes, thermal recovery and a separate raw V3 path, without hardware."""

from types import SimpleNamespace as Row

import numpy as np
import pytest
from test_imu_fusion import sample, trace
from xense.taccap import NineAxisStream, _taccap_native
from xense.taccap.imu_bias import assess_recovery
from xense.taccap.imu_compensation import GyroCompensator
from xense.taccap.imu_live import RestTracking, _RestSession

NOISE = dict(density=(1.5e-4,) * 3, process_noise=(8e-5,) * 3)


def ready():
    boot = GyroCompensator("fixture", trace(), stable_only=True, **NOISE)
    for i in range(1501):
        boot.feed(sample(i), confirmed_stationary=True)
    assert boot.ready
    return boot


@pytest.mark.parametrize("bias", [0.272, 0.258, 0.061, 0.106, 0.011])
def test_boot_step_is_only_applied_after_proven_rest(bias):
    b = GyroCompensator("fixture", trace(), **NOISE)
    for i in range(1501):
        raw = sample(i, gyro=(0, bias, 0))
        out = b.feed(raw, confirmed_stationary=True)
        assert out.raw is raw and out.gyro_radps is None
    raw = sample(1501, gyro=(0, bias, 0.04))
    original = raw.gyro_radps.copy()
    out = b.feed(raw, confirmed_stationary=False)
    np.testing.assert_array_equal(raw.gyro_radps, original)
    np.testing.assert_allclose(np.rad2deg(out.gyro_radps), [0, 0, 0.04], atol=1e-12)
    assert out.accel_mps2 == (0, 0, 9.80665)
    assert out.applied_radps == b.status()["seed_radps"]
    assert (
        b.status()["updates"] == 0 and b.status()["seed_end_us"] < raw.mcu_timestamp_us
    )


def test_disturbance_then_veto_cannot_be_filled_with_unconfirmed_slow_turn():
    b = GyroCompensator("fixture", trace(), **NOISE)
    for i in range(1501):
        b.feed(sample(i, gyro=(0, 2 if i == 120 else 0, 0)), confirmed_stationary=True)
    assert not b.ready and b.status()["startup_rejections"] == 1
    for i in range(1501, 3600):
        b.feed(
            sample(i, gyro=(0, 0, 0.04)),
            confirmed_stationary=True if i < 1600 else None,
        )
    assert b.status()["rest_us"] == 0 and b.status()["startup_interruptions"] == 1
    for i in range(3600, 5101):
        b.feed(sample(i), confirmed_stationary=True)
    assert b.ready and b.status()["seed_start_us"] == sample(3600).mcu_timestamp_us
    assert b.status()["seed_radps"] == (0, 0, 0)


@pytest.mark.parametrize("after_seed", [False, True])
@pytest.mark.parametrize(
    "fault",
    ["seq", "period", "temp", "boot", "generation", "trim", "saturation", "decision"],
)
def test_invalidate_bad_stream_even_during_veto(fault, after_seed):
    tr = trace()
    b = GyroCompensator("fixture", tr, **NOISE)
    count = 1501 if after_seed else 1
    for i in range(count):
        b.feed(sample(i), confirmed_stationary=True)
    row = sample(count)
    if fault == "seq":
        row.seq += 1
    elif fault == "period":
        # At d=11 a skipped grid tick can reach ~2 nominal periods; exceed the
        # firmware's 2.1-period discontinuity bound instead.
        row.mcu_timestamp_us += 12000
    elif fault == "temp":
        row.temperature_c = float("nan")
    elif fault == "boot":
        row.boot_session_id += 1
    elif fault == "generation":
        tr.generation += 1
    elif fault == "trim":
        tr.offset_words[0] += 1
    elif fault == "saturation":
        row.saturation_mask = 1
    with pytest.raises(ValueError):
        b.feed(row, confirmed_stationary=1 if fault == "decision" else False)
    assert not b.ready and b.status()["quality"] == "invalid"
    with pytest.raises(ValueError, match="invalidated"):
        b.feed(sample(count))


def test_unconfirmed_temperature_change_needs_fresh_uninterrupted_external_rest():
    b = ready()
    for i in range(1501, 4603):
        decision = None if i < 3101 else i != 3102
        out = b.feed(
            sample(i, temp=32, gyro=(0, 0.27, 0)), confirmed_stationary=decision
        )
        assert out.quality == "degraded"
    assert b.status()["temperature_refits"] == 0
    assert b.status()["temperature_rest_us"] == 14_990_000
    last = b.feed(sample(4603, temp=32, gyro=(0, 0.27, 0)), confirmed_stationary=True)
    assert last.quality == "degraded" and last.applied_radps == (0, 0, 0)
    state = b.status()
    assert state["temperature_refits"] == 1 and state["temperature_reference_c"] == 32
    assert state["seed_temperature_c"] == 30 and state["seed_radps"] == (0, 0, 0)
    raw = sample(4604, temp=32, gyro=(0, 0.27, 0.04))
    out = b.feed(raw, confirmed_stationary=False)
    np.testing.assert_allclose(np.rad2deg(out.gyro_radps), [0, 0, 0.04], atol=1e-12)


def test_unstable_thermal_refit_rejected_without_old_evidence():
    b = ready()
    for i in range(1501, 3002):
        b.feed(
            sample(i, temp=33, gyro=(2 if i == 1601 else 0, 0, 0)),
            confirmed_stationary=True,
        )
    state = b.status()
    assert state["temperature_rest_us"] == state["temperature_refits"] == 0
    assert state["quality"] == "degraded" and state["temperature_reference_c"] == 30
    assert state["reason"] == "unstable thermal rest"


def test_coasting_preserves_motion_until_fresh_recovery_after_114s():
    b = ready()
    for i in range(1501, 14501):
        out = b.feed(sample(i, gyro=(0, 0, 0.04)), confirmed_stationary=False)
    assert b.status()["degradations"] == 1 and b.status()["updates"] == 0
    assert np.degrees(out.gyro_radps[2]) == pytest.approx(0.04)
    for i in range(14501, 15001):
        b.feed(sample(i))
    recovered = assess_recovery(b.status())
    assert recovered["outcome"] == "recovered" and not recovered["timed_out"]


def test_initial_authorization_expires_after_veto_and_times_out():
    opts = RestTracking(
        **NOISE,
        confirmed_initial_rest=True,
        stationary=lambda r: False if r.seq == 65502 else None,
        startup_timeout_s=15,
    )
    run = _RestSession(opts, "fixture", trace())
    for i in range(1501):
        assert run.feed(sample(i)).gyro_radps is None
    assert run.compensator.status()["startup_interruptions"] == 1
    with pytest.raises(ValueError, match="timed out"):
        run.feed(sample(1501))


def test_live_retries_only_with_new_evidence():
    def decision(row):
        if row.mcu_timestamp_us > 17_000_000:
            return True

    opts = RestTracking(**NOISE, confirmed_initial_rest=True, stationary=decision)
    run = _RestSession(opts, "fixture", trace())
    for i in range(3201):
        run.feed(sample(i, gyro=(2 if i == 1 else 0, 0, 0)))
    assert run.compensator.status()["seed_start_us"] == sample(1700).mcu_timestamp_us
    assert run.compensator.status()["startup_rejections"] == 1


@pytest.mark.parametrize("bad_trace", [False, True])
def test_stream_compensation_uses_only_trace_and_does_not_replace_raw(
    monkeypatch, bad_trace
):
    class Reader:
        def __init__(self, *args):
            self.start = Row(session=123, generation=4)
            self.status = Row(published=1502)

        def poll(self):
            return Row(imu=[], magnetic=[])

        def finish(self):
            return Row(
                imu=[sample(i, gyro=(0.1, 0, 0)) for i in range(1502)],
                magnetic=["field"],
            )

        def close(self):
            pass

    monkeypatch.setattr(_taccap_native, "_NineAxisReader", Reader)
    board = Row(
        imu=Row(native_trace=lambda g: trace(generation=g + int(bad_trace))),
        firmware_sn="fixture",
    )
    imu, mag, derived, diag = [], [], [], []
    opts = RestTracking(
        **NOISE,
        confirmed_initial_rest=False,
        stationary=lambda row: True,
        diagnostics=diag.append,
    )
    with NineAxisStream(
        board,
        on_imu=imu.append,
        on_mag=mag.append,
        tracking=opts,
        on_compensated=derived.append,
        divisor=11,
    ) as stream:
        pass
    assert len(imu) == stream.finish.published == 1502 and mag == ["field"]
    if bad_trace:
        assert isinstance(stream.fusion_error, ValueError) and not derived
    else:
        assert stream.fusion_error is None and len(derived) == len(imu)
        assert all(v.raw is row for v, row in zip(derived, imu))
        assert derived[-2].gyro_radps is None and diag[-1]["ready"]
        np.testing.assert_allclose(derived[-1].gyro_radps, 0, atol=1e-12)


def test_configuration_rejects_ambiguous_ownership():
    config = RestTracking(**NOISE, confirmed_initial_rest=True)
    with pytest.raises(ValueError, match="without on_fusion"):
        NineAxisStream(
            None, on_imu=print, on_fusion=print, tracking=config, on_compensated=print
        )
    with pytest.raises(ValueError, match="uncertainty"):
        GyroCompensator(
            "fixture", trace(), density=[0] * 3, process_noise=NOISE["process_noise"]
        )


def test_live_startup_progress_does_not_change_runtime_callback_schema():
    progress, estimates = [], []
    opts = RestTracking(
        **NOISE,
        confirmed_initial_rest=True,
        startup_diagnostics=lambda status: progress.append(status["rest_us"]),
        diagnostics=lambda status: estimates.append(status["sigma_radps"]),
    )
    run = _RestSession(opts, "fixture", trace())
    for i in range(1501):
        run.feed(sample(i))
    assert not estimates
    run.feed(sample(1501))
    assert max(progress) < 15_000_000 and len(progress) > 1
    assert len(estimates) == 1 and len(estimates[0]) == 3


def test_live_without_continued_authority_stops_after_first_rejection():
    opts = RestTracking(**NOISE, confirmed_initial_rest=True)
    run = _RestSession(opts, "fixture", trace())
    with pytest.raises(ValueError, match="unstable"):
        for i in range(1501):
            run.feed(sample(i, gyro=(0, 2 if i == 17 else 0, 0)))
    assert not run.compensator.ready


def test_reopen_has_no_inherited_boot_correction():
    first = ready()
    next_run = GyroCompensator("fixture", trace(generation=5), **NOISE)
    for i in range(1001):
        result = next_run.feed(sample(1501 + i), confirmed_stationary=True)
    assert first.ready and not next_run.ready and result.gyro_radps is None
    assert next_run.status()["rest_us"] == 10_000_000


def test_valid_thermal_model_is_applied_once_and_cannot_be_refit_beyond_its_range():
    from dataclasses import replace

    import xense.taccap as t
    from xense.taccap.imu_calibration import Model

    model = replace(
        Model.profile(t.ImuProfile(), 11),
        flags=15,
        low=20,
        high=40,
        slope=(0, 0, 0, 0, 0, 0.001),
        bias=(0, 0, 0, 0, 0, 0.003),
    )
    b = GyroCompensator(
        "fixture", trace(accel_cfg=37, gyro_cfg=39), calibration=model, **NOISE
    )
    for i in range(1501):
        b.feed(sample(i, gyro=(0, 0, np.degrees(0.004))), confirmed_stationary=True)
    result = b.feed(
        sample(1501, temp=35, gyro=(0, 0, np.degrees(0.009))),
        confirmed_stationary=False,
    )
    np.testing.assert_allclose(result.gyro_radps, 0, atol=1e-12)
    assert b.status()["thermal"] and not b.status()["temperature_refits"]
    with pytest.raises(ValueError, match="outside calibrated range"):
        b.feed(sample(1502, temp=41), confirmed_stationary=True)
    assert b.status()["quality"] == "invalid"


def test_strict_pose_does_not_integrate_uncompensated_thermal_step():
    from xense.taccap.imu_fusion import Attitude

    b = ready()
    pose = Attitude(
        "fixture", trace(), dynamic_bias=b._tracker, reject_degraded_bias=True
    )
    pose.feed(sample(1501))
    with pytest.raises(ValueError, match="degraded gyro bias"):
        pose.feed(sample(1502, temp=32, gyro=(0, 0.27, 0)))
    assert pose.rotation is None
    assert b.status()["quality"] == "invalid"


def test_strict_stream_stops_derived_output_at_first_degraded_row():
    opts = RestTracking(**NOISE, confirmed_initial_rest=True, reject_degraded_bias=True)
    run = _RestSession(opts, "fixture", trace())
    for i in range(1502):
        run.feed(sample(i))
    raw = sample(1502, temp=32, gyro=(0, 0.27, 0))
    with pytest.raises(ValueError, match="degraded gyro bias"):
        run.feed(raw)
    np.testing.assert_allclose(np.rad2deg(raw.gyro_radps), [0, 0.27, 0])
    with pytest.raises(ValueError, match="invalid"):
        RestTracking(**NOISE, confirmed_initial_rest=True, reject_degraded_bias=1)


def test_dual_outputs_advance_once_and_isolate_fast_corrections():
    tracker = GyroCompensator("fixture", trace(), **NOISE)
    stable = GyroCompensator("fixture", trace(), stable_only=True, **NOISE)
    saw_preview = False
    for i in range(3300):
        decision = True if i <= 1500 else False if i >= 3250 else None
        v = 0 if i <= 1500 else 0.008 if i < 2400 else 0.04 if i < 2850 else 0
        noise = (0.12 if i % 2 else -0.12) if i > 1500 else 0
        raw = sample(i, gyro=(0, 0, v + noise))
        motion, preview = tracker.feed_dual(raw, confirmed_stationary=decision)
        reference = stable.feed(raw, confirmed_stationary=decision)
        assert motion.raw is preview.raw is reference.raw is raw
        assert motion.quality == reference.quality
        assert motion.applied_radps == reference.applied_radps
        if i <= 1500:
            assert motion.gyro_radps is preview.gyro_radps is None
            continue
        np.testing.assert_allclose(motion.gyro_radps, reference.gyro_radps, atol=1e-15)
        if decision is False:
            assert motion is preview
        saw_preview |= motion.applied_radps != preview.applied_radps
    assert saw_preview
    assert tracker.status()["updates"] == stable.status()["updates"]
    with pytest.raises(ValueError):
        tracker.feed_dual(raw)
    assert not tracker.ready
