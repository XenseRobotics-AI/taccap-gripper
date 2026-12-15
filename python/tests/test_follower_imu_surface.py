"""The Python opt-in stays optional; the leader's existing signature is intact."""

import re

import xense.taccap as t


def test_configured_v3_profile_surface():
    import pytest

    for role in (t.LeaderGripper, t.FollowerGripper):
        assert callable(role.start_configured_imu_v3)
    for field in ("mag_us", "mag_valid", "mag_status", "mag_uT", "mag_raw", "profile"):
        assert hasattr(t.ImuReadback, field)
    for a in [2, 4, 8, 16]:
        for g in [250, 500, 1000, 2000]:
            for f in range(8):
                t.ImuProfile(a, g, f, 7 - f).validate(1)
    for d in range(1, 12):
        t.ImuProfile().validate(d)
    for p in (
        t.ImuProfile(3),
        t.ImuProfile(4, 400),
        t.ImuProfile(accel_dlpf=8),
        t.ImuProfile(gyro_dlpf=0),
        t.ImuProfile(gyro_dlpf=7),
        t.ImuProfile(accel_dlpf=7),
    ):
        with pytest.raises(t.IoError):
            p.validate(2)


def test_follower_keeps_motor_default_and_opts_in_to_imu():
    doc = t.FollowerGripper.start_streaming.__doc__
    assert re.search(r"motor_hz: [^,]* = 100", doc)
    assert re.search(r"imu_hz: [^,)]* = 0", doc)


def test_leader_signature_is_unchanged():
    doc = t.LeaderGripper.start_streaming.__doc__
    assert re.search(r"imu_hz: [^,]* = 100", doc)
    assert re.search(r"encoder_hz: [^,)]* = 100", doc)


def test_calibration_has_explicit_long_timeout():
    doc = t.IMU.calibrate_accel_gyro.__doc__
    assert "16000" in doc
    assert "disable" in doc


def test_native_fifo_is_opt_in_for_both_roles():
    for gripper in (t.LeaderGripper, t.FollowerGripper):
        assert "divisor" in gripper.start_native_imu.__doc__
        assert "timeout_ms" in gripper.finish_native_imu.__doc__
        assert callable(gripper.native_imu_status)
    assert int(t.Cmd.NativeImuStatus) == 0x1A
    assert hasattr(t.NativeImuStatus, "fifo_overflows")
    for field in ("valid_records", "published", "sealed", "fault", "measured_hz"):
        assert hasattr(t.NativeImuStatus, field)


def test_exchange_diagnostics_are_available_on_both_roles():
    for gripper in (t.LeaderGripper, t.FollowerGripper):
        assert callable(gripper.exchange_diagnostics)
    for field in (
        "protocol_version",
        "queue_high_water",
        "max_prepare_us",
        "pending",
        "rtt_p99_us",
        "telemetry_hz",
        "imu_per_reply",
        "motor_alerts",
    ):
        assert hasattr(t.ExchangeDiagnostics, field)


def test_native_imu_v3_is_available_on_both_roles():
    assert issubclass(t.ImuSampleV3, t.ImuSample)
    for field in ("gyro_raw", "accel_raw", "gyro_fs", "accel_fs", "saturation_mask"):
        assert hasattr(t.ImuSampleV3, field)
    for gripper in (t.LeaderGripper, t.FollowerGripper):
        assert hasattr(gripper, "start_native_imu_v3")
    assert hasattr(t.IMU, "read_once_v3")
    assert hasattr(t.IMU, "on_data_v3")
