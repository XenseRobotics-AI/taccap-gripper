import math
from dataclasses import replace

import numpy as np
import pytest
from test_imu_fusion import sample, stationary_fit, trace
from test_imu_tracking import row, tracker
from xense.taccap.imu_calibration import IDENTITY, Model
from xense.taccap.imu_fusion import Attitude, GravityPolicy


def test_long_unobserved_motion_degrades_then_reacquires():
    b = tracker()
    for i in range(12000):
        w = b.feed(row(i), confirmed_stationary=False)
        if i == 10800:
            assert b.quality == "warning"
    assert b.quality == "degraded" and b.degradations == 1
    np.testing.assert_allclose(w, row(0).gyro_radps - b.seed.bias_radps)
    assert b.applied_radps == b.motion_bias_radps
    for i in range(12000, 12450):
        b.feed(row(i, d=0), confirmed_stationary=True)
    assert b.quality == "tracking" and b.recoveries == 1
    assert max(b.sigma_radps) < math.radians(0.05)
    with pytest.raises(ValueError):
        b.feed(row(12451))


def test_bad_rest_cannot_reset_confidence():
    b = tracker(process_noise=[0.0007] * 3)
    for i in range(520):
        b.feed(row(i, d=1), confirmed_stationary=i > 200)
    assert b.quality == "degraded" and b.recoveries == 0


def test_auto_respects_motion_and_explicit_veto():
    b = tracker(auto_rest=True)
    for i in range(400):
        b.feed(row(i, d=0))
    assert b.updates and b.quality == "tracking"
    for i in range(400, 705):
        b.feed(row(i, d=0.04))
    assert b.quality != "tracking"
    updates = b.updates
    for i in range(705, 1010):
        w = b.feed(row(i, d=0.04))
        assert w[2] == pytest.approx(math.radians(0.04), abs=1e-7)
    assert b.updates == updates
    for i in range(1010, 1310):
        b.feed(row(i, d=0), confirmed_stationary=False)
    assert b.updates == updates
    for i in range(1310, 1610):
        b.feed(row(i, d=0))
    assert b.updates > updates


def test_matrix_temperature_and_runtime_residual_applied_once():
    import xense.taccap as t

    model = replace(
        Model.profile(t.ImuProfile(), 11),
        flags=15,
        low=20,
        high=40,
        matrix=(1.1, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0) + IDENTITY,
        slope=(0, 0, 0, 0, 0, 0.001),
        bias=(0, 0, 0, 0, 0, 0.003),
    )
    from xense.taccap.imu_bias import DynamicGyroBias
    from xense.taccap.imu_fusion import binding

    tr = trace(accel_cfg=37, gyro_cfg=39)
    seed = replace(stationary_fit(), identity=binding("main", tr))

    def build(m):
        return DynamicGyroBias(
            "main",
            tr,
            seed,
            density=[0.00015] * 3,
            process_noise=[0.00008] * 3,
            calibration=m,
        )

    b = build(model)
    a = Attitude("main", tr, dynamic_bias=b)
    s = row(0, d=np.rad2deg(0.005), temp=35)
    s.accel_mps2 = [1.0, 0, 9.8]
    a.feed(s)
    np.testing.assert_allclose(a.corrected_gyro, 0, atol=1e-10)
    assert a.corrected_accel[0] == pytest.approx(1.1)
    assert a.thermal and s.accel_mps2[0] == 1.0
    with pytest.raises(ValueError):
        build(replace(model, divisor=1))


@pytest.mark.parametrize("stable_only", [False, True])
@pytest.mark.parametrize("guard", [None, GravityPolicy()])
def test_opt_in_monitor_v3_without_management(stable_only, guard):
    from threading import Event
    from types import SimpleNamespace

    import xense.taccap as t
    from xense.taccap.imu_live import RestTracking, monitor

    cancel = Event()

    class Board:
        is_streaming = is_exchanging = False

        def on_data_v3(self, cb):
            self.cb = cb
            return 25

        def off(self, token):
            self.released = token

        def start_configured_imu_v3(self, p, d, hz):
            for i in range(1800):
                self.cb(sample(i, gyro=[0.11, -0.22, 0.36]))
            return SimpleNamespace(session=123, generation=4)

        def native_trace(self, g):
            return trace(accel_cfg=37, gyro_cfg=39)

        def finish_native_imu(self):
            self.stopped = True

    board = Board()
    board.imu = board
    results = []
    diag = []

    def output(*data):
        results.append(data)
        if len(results) > 60:
            cancel.set()

    legacy = ("main", t.ImuProfile(), 11)
    with pytest.raises(ValueError):
        RestTracking([0.00015] * 3, [0.00008] * 3, confirmed_initial_rest=False)
    tracking = RestTracking(
        [0.00015] * 3,
        [0.00008] * 3,
        confirmed_initial_rest=True,
        diagnostics=diag.append,
        stable_only=stable_only,
    )
    with pytest.raises(ValueError, match="gravity policy"):
        monitor(None, cancel, output, gravity_policy=False)
    monitor(
        board, cancel, output, legacy_v3=legacy, tracking=tracking, gravity_policy=guard
    )
    if guard is None:
        assert "gravity_weight" not in diag[-1]
    else:
        assert diag[-1]["gravity_weight"] == 1
        assert diag[-1]["gravity_reason"] == "trusted"
        assert diag[-1]["gravity_residual_deg"] == pytest.approx(0)
    assert board.stopped and board.released == 25
    assert diag[-1]["quality"] == "tracking" and diag[-1]["updates"] > 0
    assert diag[-1]["stable_only"] is stable_only
    assert results[-1][2] == "6axis" and results[-1][4] == 0
    np.testing.assert_allclose(results[-1][-1], 0, atol=1e-12)
    with pytest.raises(ValueError):
        monitor(board, cancel, output, legacy_v3=legacy, tracking=tracking, field_ut=50)
    with pytest.raises(ValueError):
        monitor(board, cancel, output, legacy_v3=("main", t.ImuProfile(4, 250), 11))


def test_recovery_requires_consecutive_rest_and_refreshes_motion_bias():
    b = tracker(auto_rest=True, process_noise=(0.0004,) * 3)
    for i in range(600):
        b.feed(row(i), confirmed_stationary=False)
    assert b.quality == "degraded"
    for i in range(600, 840):
        b.feed(row(i, d=0.015), confirmed_stationary=True)
    b.feed(row(840), confirmed_stationary=False)
    for i in range(841, 1143):
        b.feed(row(i, d=0.015), confirmed_stationary=True)
    assert b.recoveries == 0
    b.feed(row(1143, d=0.015), confirmed_stationary=True)
    assert b.status()["applied_quality"] == "degraded" and b.recoveries == 1
    assert np.rad2deg(
        b.feed(row(1144, d=0.015), confirmed_stationary=False)[2]
    ) == pytest.approx(0, abs=1e-9)


def test_host_thermal_baseline_is_bound_and_never_extrapolates():
    from xense.taccap.imu_fusion import GyroModel

    curve = GyroModel(stationary_fit().identity, 23, 37, (0, 0, 0.31), (0, 0, 0.011))
    with pytest.raises(ValueError):
        tracker(calibration=replace(curve, identity="wrong"))
    b = tracker(calibration=curve, auto_rest=True)
    for i in range(300):
        temp = 30 + i * 0.01
        out = b.feed(row(i, d=0.011 * (temp - 30), temp=temp))
        np.testing.assert_allclose(out, 0, atol=1e-13)
    with pytest.raises(ValueError, match="temperature"):
        b.feed(row(300, temp=38))
    assert b.quality == "invalid"


def test_autonomy_rejects_vibration_and_heat_then_relocks():
    b = tracker(auto_rest=True)
    for i in range(400):
        b.feed(row(i, accel_mps2=[0.15 * (-1) ** i, 0, 9.80665]))
    assert b.updates == 0
    for i in range(400, 700):
        b.feed(row(i, temp=31.3))
    assert b.quality == "degraded"
    for i in range(700, 1300):
        b.feed(row(i))
    assert b.recoveries == 1 and b.quality == "tracking"


def test_veto_preserves_unobservable_slow_yaw():
    b = tracker(auto_rest=True)
    for i in range(1000):
        w = b.feed(row(i, d=0.004), confirmed_stationary=False)
        assert np.rad2deg(w[2]) == pytest.approx(0.004)
    assert b.updates == 0


@pytest.mark.parametrize(
    "tilt,yaw,expected", [(False, 0, 1), (True, 0, 0), (False, 0.04, 0)]
)
def test_recover_single_axis_step_only_with_independent_gravity_evidence(
    tilt, yaw, expected
):
    b = tracker(auto_rest=True)
    angle = 0.35
    g = np.array([0, math.sin(angle), math.cos(angle)])
    for i in range(2200):
        rate = np.array([0.11, -0.22 - 0.09, 0.36]) + g * yaw
        theta = math.radians(0.09) * i * 0.01 if tilt else 0.0
        acc = 9.80665 * np.array([math.sin(theta) * g[2], g[1], math.cos(theta) * g[2]])
        w = b.feed(sample(1501 + i, gyro=rate, accel_mps2=acc))
    assert b.reanchors == expected
    if expected:
        assert b.quality == "tracking" and np.linalg.norm(w) < 1e-7
    else:
        assert b.updates == 0 and abs(np.rad2deg(w[1])) > 0.07


def test_post_step_motion_gate_uses_new_anchor_and_veto_prevents_reanchor():
    b = tracker(auto_rest=True)
    for i in range(1300):
        b.feed(sample(1501 + i, gyro=[0.11, -0.32, 0.36]), confirmed_stationary=False)
    assert b.reanchors == 0
    for i in range(1300, 2770):
        b.feed(sample(1501 + i, gyro=[0.11, -0.32, 0.36]))
    assert b.reanchors == 1 and b.quality == "tracking"
    rejected = b.rejections
    # An isolated noisy block within 0.06 dps of the new stable rate.
    for i in range(2770, 2791):
        b.feed(sample(1501 + i, gyro=[0.11, -0.37 + (0.02 if i % 2 else -0.02), 0.36]))
    assert b.rejections == rejected


def _block(b, i, *, spin=0.0, noise=0.0, decision=None):
    # 21 samples spanning 200 ms at 100 Hz, zero mean alternating noise.
    for k in range(21):
        delta = noise * (-1) ** k if k < 20 else 0.0
        b.feed(row(i + k, d=spin + delta), confirmed_stationary=decision)
    return i + 21


def test_isolated_noise_pauses_recovery_but_never_counts_as_rest():
    b = tracker(auto_rest=True, process_noise=(0.0004,) * 3)
    i = 0
    for _ in range(30):
        i = _block(b, i, noise=0.17)
    for _ in range(30):
        i = _block(b, i, decision=False)
    assert b.quality == "degraded"
    for k in range(23):
        before = b.updates
        i = _block(b, i, noise={4: 0.23, 8: 0.25}.get(k, 0.17))
        if k in (4, 8):
            assert b.updates == before
        if k < 16:
            assert b.quality == "degraded"
    assert b.recoveries == 1 and b.quality == "tracking"
    assert b.status()["noise_pauses"] == 2


@pytest.mark.parametrize("spin", [0.04, -0.04, 0.1, -0.1])
def test_onset_does_not_train_bias_on_moving_samples(spin):
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(26):
        i = _block(b, i, noise=0.14)
    assert b.quality == "tracking"
    last_rest = b.status()["time_us"]
    for _ in range(30):
        i = _block(b, i, noise=0.14, spin=spin)
        np.testing.assert_allclose(b.bias_radps, b.seed.bias_radps, atol=1e-12)
        np.testing.assert_allclose(b.motion_bias_radps, b.seed.bias_radps, atol=1e-12)
    assert b.status()["last_observation_us"] <= last_rest
    assert b.quality == "coasting"
    for _ in range(22):
        i = _block(b, i, noise=0.14)
    assert b.quality == "tracking"


@pytest.mark.parametrize(
    "pattern", [(0.23, 0.23), (0.23, 0.17, 0.23, 0.17, 0.23), (0.28,)]
)
def test_noise_budget_drops_candidates_on_burst_or_excess(pattern):
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(25):
        i = _block(b, i, noise=0.17)
    assert b.status()["provisional"]
    for noise in pattern:
        i = _block(b, i, noise=noise)
    s = b.status()
    assert s["reason"] == "excess gyro scatter"
    assert s["candidate_blocks"] == 0 and not s["provisional"]
    assert b.quality == "coasting" and b.bias_radps == b.motion_bias_radps


def test_veto_rolls_back_provisional_before_applying_next_sample():
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(20):
        i = _block(b, i, noise=0.14, spin=0.008)
    s = b.status()
    assert s["last_observation_us"] < s["last_candidate_us"] < s["time_us"]
    assert s["provisional"] and b.bias_radps != b.motion_bias_radps
    moving = row(i, d=0.04)
    raw = np.array(moving.gyro_radps)
    corrected = b.feed(moving, confirmed_stationary=False)
    np.testing.assert_array_equal(moving.gyro_radps, raw)
    np.testing.assert_allclose(corrected, raw - b.motion_bias_radps)
    t = b.status()
    assert t["rollbacks"] == s["rollbacks"] + 1
    assert not t["provisional"] and t["candidate_blocks"] == 0
    assert t["last_observation_us"] == s["last_observation_us"]
    assert t["updates"] == s["updates"]


def test_expired_estimate_never_recovers_on_sustained_slow_yaw():
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(550):
        i = _block(b, i, decision=False)
    for _ in range(40):
        i = _block(b, i, spin=-0.04, noise=0.17)
    assert b.quality == "degraded" and b.recoveries == b.updates == 0
    for _ in range(35):
        i = _block(b, i, noise=0.17)
    assert b.quality == "tracking" and b.recoveries == 1


def test_stable_only_uses_only_confirmed_blocks_even_before_turn_detection():
    b = tracker(auto_rest=True, stable_only=True)
    i = 0
    for _ in range(10):
        i = _block(b, i, noise=0.14, spin=0.008)
    assert b.bias_radps == b.seed.bias_radps and b.updates == 0
    for _ in range(15):
        i = _block(b, i, noise=0.14, spin=0.008)
    s = b.status()
    assert s["stable_only"] and s["updates"] > 0 and b.bias_radps != b.seed.bias_radps
    for _ in range(30):
        i = _block(b, i, noise=0.14, spin=0.04)
        assert b.bias_radps == b.motion_bias_radps
    assert b.status()["provisional_updates"] == 0
    assert b.status()["last_observation_us"] <= s["time_us"]


def test_stable_only_requires_explicit_automatic_mode():
    with pytest.raises(ValueError):
        tracker(stable_only=True)
    with pytest.raises(ValueError):
        tracker(auto_rest=True, stable_only=1)


def test_ambiguous_yaw_keeps_only_a_veto_window_when_reacquiring():
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(550):
        i = _block(b, i, decision=False)
    for _ in range(6):
        i = _block(b, i, spin=0.027, noise=0.16)
    assert b.quality == "degraded" and b.updates == 0
    assert b.status()["recovery_evidence_s"] == 0
    for _ in range(14):
        i = _block(b, i, noise=0.16)
    assert b.quality == "degraded" and b.updates == 0
    _block(b, i, noise=0.16)
    assert b.recoveries == 1 and b.quality == "tracking"
    # No part of the earlier ambiguous observation trained the estimate.
    np.testing.assert_allclose(b.motion_bias_radps, b.seed.bias_radps, atol=1e-12)


@pytest.mark.parametrize("stable_only", [False, True])
@pytest.mark.parametrize("tail", [-0.045, -0.024])
def test_stop_does_not_confirm_a_pending_turn(stable_only, tail):
    b = tracker(auto_rest=True, stable_only=stable_only)
    i = 0
    for _ in range(20):
        i = _block(b, i, noise=0.14)
    rest_end = b.status()["time_us"]
    # An innovation reset near the end of a turn leaves only its last
    # block before rest. A trailing mean can dilute even a large rate.
    for spin in (-0.15, -0.084, tail):
        i = _block(b, i, spin=spin, noise=0.14)
    stop = b.status()["time_us"]
    for _ in range(35):
        i = _block(b, i, noise=0.14)
        assert not rest_end < b.last_observation_us <= stop
        assert not rest_end < (b.last_candidate_us or 0) <= stop
    assert b.last_observation_us > stop


@pytest.mark.parametrize("sign", [-1, 1])
def test_shifted_yaw_with_quiet_tail_cannot_confirm_motion(sign):
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(25):
        i = _block(b, i, spin=-sign * 0.007, noise=0.14)
    rest_end = b.status()["time_us"]
    # A 0.04 dps onset partly cancelled by slow drift. A brief low
    # rolling mean inside the turn is not independent rest evidence.
    for spin in [0.024] * 30 + [0.012] * 17 + [0.023] * 15:
        i = _block(b, i, spin=sign * spin, noise=0.14)
        assert b.last_observation_us <= rest_end


def test_recovery_preserves_deadline_and_distinguishes_input_disruption():
    b = tracker(auto_rest=True, process_noise=(0.0004,) * 3)
    i = 0
    for _ in range(30):
        i = _block(b, i, decision=False)
    assert b.quality == "degraded" and b.status()["recovery_start_us"] is None
    start = row(i).mcu_timestamp_us
    for _ in range(12):
        i = _block(b, i, noise=0.14)
    assert b.status()["recovery_evidence_s"] > 1
    i = _block(b, i, spin=4)
    hit = b.status()["time_us"]
    for _ in range(23):
        i = _block(b, i, noise=0.14)
    x = b.status()
    assert x["recovery_start_us"] == start
    assert x["recovery_interruptions"] == 1
    assert x["recovery_last_reason"] == "motion or temperature"
    assert x["recovery_first_disturbance_us"] == x["recovery_last_reject_us"] == hit
    assert x["recovery_end_us"] - start > 5_000_000
    assert x["recovery_end_us"] - hit < 5_000_000
    for _ in range(30):
        i = _block(b, i, decision=False)
    for _ in range(23):
        i = _block(b, i, noise=0.14)
    x = b.status()
    assert x["recovery_start_us"] > hit
    assert x["recovery_first_disturbance_us"] is None
    assert x["recovery_interruptions"] == 0 and x["recoveries"] == 2


def test_unresolved_yaw_does_not_restart_recovery_timer():
    b = tracker(auto_rest=True, process_noise=(0.0004,) * 3)
    i = 0
    for _ in range(30):
        i = _block(b, i, decision=False)
    start = row(i).mcu_timestamp_us
    for _ in range(30):
        i = _block(b, i, spin=0.04, noise=0.14)
    x = b.status()
    assert x["recovery_start_us"] == start and x["time_us"] - start > 5_000_000
    assert x["recovery_first_disturbance_us"] is x["recovery_end_us"] is None
    assert x["recovery_interruptions"] > 0


@pytest.mark.parametrize(
    "end,hit,expected,late",
    [
        (5_000_000, None, "recovered", False),
        (5_000_001, None, "late", True),
        (None, None, "timeout", True),
        (6_000_000, 2_000_000, "disturbed", True),
        (6_000_000, 5_000_001, "late", True),
        (4_000_000, 100_000, "disturbed", False),
    ],
)
def test_recovery_timeout_from_original_release(end, hit, expected, late):
    from xense.taccap.imu_bias import assess_recovery

    origin = 2**32 + 50
    status = tracker().status()
    with pytest.raises(ValueError):
        assess_recovery(status)
    status.update(
        time_us=origin + 7_000_000,
        recovery_start_us=origin + 880,
        recovery_end_us=origin + end if end else None,
        recovery_first_disturbance_us=origin + hit if hit else None,
        recovery_last_reject_us=origin + hit if hit else None,
    )
    verdict = assess_recovery(status, release_us=origin)
    assert verdict["outcome"] == expected and verdict["timed_out"] is late
    assert verdict["elapsed_us"] == (end or 7_000_000)
    with pytest.raises(ValueError):
        assess_recovery(status, release_us=origin + 900)
    with pytest.raises(ValueError):
        assess_recovery(status, timeout_us=-1)


def test_short_dip_within_rotation_does_not_rearm_candidates():
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(26):
        i = _block(b, i, spin=-0.006, noise=0.14)
    last_rest = b.status()["time_us"]
    for d in [0.028] * 26 + [0.007] * 15 + [0.013] * 30:
        i = _block(b, i, spin=d, noise=0.14)
        assert b.last_observation_us <= last_rest
    for _ in range(45):
        i = _block(b, i, noise=0.14)
    assert b.last_observation_us > last_rest


@pytest.mark.parametrize("spin", [-0.03, 0.03, -0.025, 0.025])
def test_slow_step_never_reuses_onset_or_stop_block(spin):
    b = tracker(auto_rest=True)
    i = 0
    for _ in range(26):
        i = _block(b, i, noise=0.14)
    rest_end = b.status()["time_us"]
    for _ in range(30):
        i = _block(b, i, noise=0.14, spin=spin)
        assert b.last_candidate_us <= rest_end
        assert b.last_observation_us <= rest_end
        np.testing.assert_allclose(b.bias_radps, b.seed.bias_radps, atol=1e-12)
    stop = b.status()["time_us"]
    for _ in range(45):
        i = _block(b, i, noise=0.14)
        assert not rest_end < b.last_candidate_us <= stop
        assert not rest_end < b.last_observation_us <= stop
    assert b.last_observation_us > stop


@pytest.mark.parametrize("sign", [-1, 1])
def test_long_direction_window_veto_survives_the_stop(sign):
    b = tracker(auto_rest=True, stable_only=True)
    i = 0
    for _ in range(30):
        i = _block(b, i, noise=0.14)
    start = b.status()["time_us"]
    # Alternating block means avoid the coherent pair detector. The
    # signed trend alone must veto the pending samples, including the tail.
    for k in range(25):
        i = _block(b, i, noise=0.14, spin=sign * (0.012 if k % 2 else 0.027))
        assert b.last_observation_us <= start
    stop = b.status()["time_us"]
    assert b.status()["veto_through_us"] == stop
    for _ in range(45):
        i = _block(b, i, noise=0.14)
        assert not start < b.last_observation_us <= stop
    assert b.last_observation_us > stop
