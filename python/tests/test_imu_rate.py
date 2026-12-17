from unittest.mock import Mock

import pytest
import xense.taccap as t


@pytest.mark.parametrize("d", range(1, 12))
def test_exact(d):
    p = t.resolve_imu_rate(1125 / d)
    assert p.native and p.divisor == d and p.nominal_hz == p.requested_hz


@pytest.mark.parametrize(
    "hz,d", [(1, 11), (100, 11), (200, 5), (400, 2), (500, 2), (1000, 1)]
)
def test_output_is_explicit(hz, d):
    with pytest.raises(ValueError):
        t.resolve_imu_rate(hz)
    p = t.resolve_imu_rate(hz, "at_least")
    assert p.native and p.divisor == d and p.nominal_hz == 1125 / d >= hz
    fixed = t.resolve_imu_rate(hz, "fixed")
    assert not fixed.native and fixed.divisor == 0 and fixed.nominal_hz == hz


@pytest.mark.parametrize(
    "bad", [True, None, "200", -1, 0, 1126, float("inf"), float("nan")]
)
def test_invalid_rate_never_starts(bad):
    g = Mock()
    with pytest.raises((ValueError, TypeError)):
        t.start_imu_rate(g, bad, "fixed")
    assert not g.mock_calls


def test_no_implicit_downgrade_or_profile_loss():
    g = Mock()
    profile = t.ImuProfile(8, 2000, 3, 3)
    for mode, hz in [("raw", 200), ("fixed", 225), ("fixed", 200.1), ("native", 200)]:
        with pytest.raises(ValueError):
            t.start_imu_rate(g, hz, mode, profile=profile)
    assert not g.mock_calls
    with pytest.raises(ValueError):
        t.resolve_imu_rate(200.1, "fixed")
    g.start_native_imu_v3.side_effect = RuntimeError("V3 required")
    with pytest.raises(RuntimeError, match="V3 required"):
        t.start_imu_rate(g, 200, "at_least")
    g.start_native_imu_v3.assert_called_once_with(5, 100)
    g.start_exchange.assert_not_called()
    plan, status = t.start_imu_rate(g, 200, "at_least", profile=profile)
    assert plan.divisor == 5 and status is g.start_configured_imu_v3.return_value
    g.start_configured_imu_v3.assert_called_once_with(profile, 5, 100)


@pytest.mark.parametrize("role", [t.LeaderGripper, t.FollowerGripper])
def test_fixed_role(role):
    g = Mock(spec=role)
    p, status = t.start_imu_rate(g, 400, "fixed", companion_hz=80)
    assert status is None and not p.native
    if role is t.LeaderGripper:
        g.start_exchange.assert_called_once_with(
            imu_hz=400, encoder_hz=80, fallback_to_streaming=False
        )
    else:
        g.start_exchange.assert_called_once_with(imu_hz=400, motor_hz=80)
