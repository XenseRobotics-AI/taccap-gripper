"""The Python opt-in stays optional; the leader's existing signature is intact."""

import re

import xense.taccap as t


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
