from dataclasses import replace

import numpy as np
import pytest
from test_imu_fusion import sample, stationary_fit, trace
from xense.taccap.imu_bias import DynamicGyroBias
from xense.taccap.imu_prediction import GyroForecast


def fit(**overrides):
    rng = np.random.default_rng(1)
    w = rng.normal(0, 1e-4, (1800, 3))
    for i in range(1, len(w)):
        w[i] += 0.7 * w[i - 1]
    args = dict(
        device_id="main",
        trace=trace(),
        time_us=1 + np.arange(len(w)) * 1000000,
        gyro_radps=w,
        temperature_c=np.full(len(w), 30.0),
        confirmed_stationary=True,
    )
    return GyroForecast.fit(**(args | overrides))


def test_model_uses_only_contiguous_confirmed_stationary_data():
    for kw in [
        dict(confirmed_stationary=False),
        dict(gyro_radps=np.zeros((1800, 3))),
        dict(time_us=np.arange(1800) * 2_000_000),
        dict(temperature_c=[30] * 1799 + [33]),
        dict(gyro_radps=np.ones((1800, 3)) * np.nan),
    ]:
        with pytest.raises(ValueError):
            fit(**kw)


def test_forecast_rejects_future_or_foreign_data():
    m = fit()
    for model in (m, fit(device_id="other"), replace(m, end_us=100)):
        with pytest.raises(ValueError):
            DynamicGyroBias(
                "main",
                trace(),
                stationary_fit(),
                density=[1.5e-4] * 3,
                process_noise=[8e-5] * 3,
                forecast=model,
            )


def test_constant_components_and_uncertainty():
    m = fit()
    assert np.all(np.array(m.variances) >= 0)
    for initial in (True, False):
        means = np.repeat([[0.001, -0.003, 0.005]], 29, axis=0)
        out = m.predict(means, seed=means[0] if initial else None)
        np.testing.assert_allclose(out, np.broadcast_to(means[0], (30, 3)), atol=1e-12)
    assert np.all(np.array(m.sigma_angle_rad) > 0)


def tracker():
    m = fit()
    s = stationary_fit()
    offset = 2000000000
    s = replace(s, first_us=s.first_us + offset, last_us=s.last_us + offset)
    return DynamicGyroBias(
        "main", trace(), s, density=[1.5e-4] * 3, process_noise=[8e-5] * 3, forecast=m
    )


def test_no_feedback_after_handoff_or_adaptation_to_slow_spin():
    a, b = tracker(), tracker()
    for i in range(29 * 101 + 3200):
        for tracker_, extra in ((a, 0.0), (b, 0.04)):
            rest = i < 29 * 101
            s = sample(1501 + i, gyro=[0.11, -0.22, 0.36 + (0.01 if rest else extra)])
            s.mcu_timestamp_us += 2000000000
            rate = tracker_.feed(s, confirmed_stationary=rest)
            if not rest:
                assert tracker_.updates == 29
                if tracker_ is a:
                    prev = rate
                else:
                    assert b.bias_radps == a.bias_radps
                    assert rate[2] - prev[2] == pytest.approx(np.deg2rad(0.04))
            if i == 29 * 101 + 100:
                assert tracker_.predicting
    assert not a.predicting


def test_invalidated_tracker_drops_open_loop_schedule():
    a = tracker()
    for i in range(29 * 101 + 2):
        s = sample(1501 + i, gyro=[0.11, -0.22, 0.36])
        s.mcu_timestamp_us += 2000000000
        a.feed(s, confirmed_stationary=i < 29 * 101)
    assert a.predicting
    with pytest.raises(ValueError):
        a.feed(s)
    assert not a.predicting


def test_reject_degenerate_fit_or_mutated_model():
    with pytest.raises(ValueError):
        fit(gyro_radps=np.tile(np.linspace(0.00005, 0.0001, 1800)[:, None], (1, 3)))
    with pytest.raises(ValueError):
        replace(fit(), temperature_c=30.2).predict(np.zeros((29, 3)))


def test_experimental_forecast_isolated_from_magnetic_fusion():
    from xense.taccap.imu_fusion import Attitude

    a = tracker()
    assert a.forecast_enabled
    Attitude("main", trace(), dynamic_bias=a)
    with pytest.raises(ValueError, match="diagnostic gyro forecast"):
        Attitude("main", trace(), dynamic_bias=a, field_ut=50.0)
