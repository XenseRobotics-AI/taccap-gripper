#include "fake_follower.hpp"
#include <gtest/gtest.h>
#include <taccap/error.hpp>
#include <atomic>
#include <thread>

namespace tx = xense::taccap;
namespace tp = tx::protocol;
using namespace taccap_test;

TEST(FollowerImu, DefaultRemainsMotorOnlyWithoutProbe) {
    Pty pty; FakeFollower fw(pty); auto g = open_follower(pty);
    g->start_streaming();
    EXPECT_EQ(fw.imu_queries(), 0u);
    EXPECT_EQ(fw.stream_config().source_mask, tp::StreamSrc::MotorStatus);
    EXPECT_EQ(fw.stream_config().imu_rate, 0u);
    EXPECT_EQ(fw.stream_config().motor_rate, 100u);
    EXPECT_THROW(g->start_streaming(100, 50), tx::IoError);
}

TEST(FollowerImu, OldFirmwareFailsBeforeChangingStream) {
    Pty pty; FakeFollower fw(pty); auto g = open_follower(pty);
    const auto stops = fw.stream_stops();
    EXPECT_THROW(g->start_streaming(100, 50), tx::ProtocolError);
    EXPECT_EQ(fw.stream_stops(), stops);
    EXPECT_FALSE(g->is_streaming());
    EXPECT_EQ(fw.stream_config().source_mask, 0u);
    EXPECT_NO_THROW(g->start_streaming(100));
}

TEST(FollowerImu, OptInDeliversBothCallbacksWithUnchangedMotorRate) {
    Pty pty; FakeFollower fw(pty); fw.set_imu_supported(true);
    auto g = open_follower(pty);
    std::atomic<unsigned> imus{0}, motors{0};
    auto i = g->imu().on_data([&](const tx::ImuSample& s) {
        if (std::abs(s.accel_mps2[2] - 9.80665f) < .001f) ++imus;
    });
    auto m = g->motor().on_status([&](const auto&) { ++motors; });
    g->start_streaming(100, 50);
    for (int n = 0; n < 100 && (!imus || !motors); ++n)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    EXPECT_GT(imus.load(), 0u); EXPECT_GT(motors.load(), 0u);
    EXPECT_EQ(fw.stream_config().motor_rate, 100u);
    EXPECT_EQ(fw.stream_config().imu_rate, 50u);
    EXPECT_EQ(fw.stream_config().source_mask, tp::StreamSrc::Imu | tp::StreamSrc::MotorStatus);
    EXPECT_EQ(fw.stream_config().mode, static_cast<uint8_t>(tp::StreamMode::Separate));
    g->stop_streaming();
    g->imu().off(i); g->motor().off(m);
    g->close(); // Join dispatcher before callback captures go out of scope.
}

TEST(FollowerImu, ImuOnlyAndInvalidRates) {
    Pty pty; FakeFollower fw(pty); fw.set_imu_supported(true);
    auto g = open_follower(pty);
    EXPECT_THROW(g->start_streaming(0, 0), tx::IoError);
    EXPECT_THROW(g->start_streaming(100, 1126), tx::IoError);
    EXPECT_EQ(fw.imu_queries(), 0u);
    g->start_streaming(0, 25);
    EXPECT_EQ(fw.stream_config().source_mask, tp::StreamSrc::Imu);
    EXPECT_EQ(fw.stream_config().motor_rate, 0u);
    EXPECT_THROW(g->start_streaming(), tx::IoError);
}

TEST(FollowerImu, CalibrationSavesOnlyAfterSuccessfulVerification) {
    Pty pty; tx::bus::Transport transport(base_config(pty.slave_path()));
    tx::IMU imu(transport);
    std::vector<uint8_t> actions;
    std::thread device([&] {
        for (int n = 0; n < 2; ++n) {
            auto f = pty.expect_frame();
            if (!f) return;
            EXPECT_EQ(f->cmd, tp::Cmd::SetImuCal);
            actions.push_back(f->payload.at(0));
            pty.send_ack_ok(f->seq, f->cmd);
        }
    });
    EXPECT_NO_THROW(imu.calibrate_accel_gyro());
    device.join();
    EXPECT_EQ(actions, (std::vector<uint8_t>{1, 4}));
}

TEST(FollowerImu, CalibrationNackDoesNotSave) {
    Pty pty; tx::bus::Transport transport(base_config(pty.slave_path()));
    tx::IMU imu(transport);
    std::thread device([&] {
        auto f = pty.expect_frame();
        if (f) pty.send_nack(f->seq, tp::ErrorCode::SysBusy);
        EXPECT_FALSE(pty.expect_frame(50).has_value());
    });
    EXPECT_THROW(imu.calibrate_accel_gyro(), tx::ProtocolError);
    device.join();
}

TEST(FollowerImu, SaveRefusedCancelsWithoutRetryingSave) {
    Pty pty;
    tx::bus::Transport transport(base_config(pty.slave_path()));
    tx::IMU imu(transport);
    std::thread device([&] {
        for (uint8_t action : {1, 4, 2}) {
            auto f = pty.expect_frame();
            ASSERT_TRUE(f);
            EXPECT_EQ(f->payload, std::vector<uint8_t>{action});
            if (action == 4) pty.send_nack(f->seq, tp::ErrorCode::SysBusy);
            else pty.send_ack_ok(f->seq, f->cmd);
        }
    });
    EXPECT_THROW(imu.calibrate_accel_gyro(), tx::ProtocolError);
    device.join();
}

TEST(FollowerImu, BadMagCalibrationNeverTouchesBus) {
    Pty pty;
    tx::bus::Transport transport(base_config(pty.slave_path()));
    tx::IMU imu(transport);
    EXPECT_THROW(imu.set_mag_calibration({}, {}), tx::ProtocolError);
    EXPECT_THROW(imu.set_mag_calibration({}, {-1,0,0,0,1,0,0,0,1}), tx::ProtocolError);
    EXPECT_THROW(imu.set_mag_calibration({NAN,0,0}, {1,0,0,0,1,0,0,0,1}), tx::ProtocolError);
    EXPECT_FALSE(pty.expect_frame(50).has_value());
}

#include <taccap/components/imu_attitude.hpp>
TEST(ImuAttitude, TimedHeadingAndDisturbance) {
    tx::ImuAttitude pose(7,42,50);
    tx::ImuSampleV3 s{}; s.boot_session_id=7; s.valid_flag=3;
    s.timestamp_is_64bit=true; s.accel_mps2[2]=9.80665f;
    tx::ImuReadback m{}; m.session=7; m.generation=42;
    constexpr double pi=3.141592653589793;
    for(int i=0;i<=600;i++){
        s.mcu_timestamp_us=100000+i*5000; s.seq=i;
        s.gyro_radps[2]=i>200?float(pi/2):0;
        m.sample_us=s.mcu_timestamp_us; m.mag_us=m.sample_us-25000;
        double h=std::max(0,i-205)*pi/400;
        m.mag_uT={float(50*std::cos(h)),float(-50*std::sin(h)),0};
        if(i==150) m.mag_uT[0]=300;
        auto p=pose.feed(s,&m);
        if(i==150) EXPECT_FALSE(p.magnetic);
        if(i==600) { EXPECT_TRUE(p.magnetic); EXPECT_NEAR(std::abs(p.wxyz[3]),1.,1e-7); }
    }
    EXPECT_THROW(pose.feed(s),std::invalid_argument);
}

TEST(ImuAttitude, RejectsPersistentEqualStrengthStepUntilOriginalFieldReturns) {
    tx::ImuAttitude pose(7, 42, 50);
    tx::ImuSampleV3 s{};
    s.boot_session_id = 7;
    s.valid_flag = 3;
    s.timestamp_valid = s.timestamp_is_64bit = true;
    s.accel_mps2[2] = 9.80665f;
    tx::ImuReadback m{};
    m.session = 7;
    m.generation = 42;
    for (int i = 0; i < 116; ++i) {
        s.mcu_timestamp_us = m.mag_us = m.sample_us = 10000 * (i + 1);
        s.seq = i;
        double h = i >= 10 && i < 110 ? 0.18 : 0.0;
        m.mag_uT = {float(40 * std::cos(h)), float(40 * std::sin(h)), 30};
        auto p = pose.feed(s, &m);
        EXPECT_EQ(p.magnetic, (i >= 4 && i < 10) || i >= 114) << i;
        EXPECT_NEAR(p.wxyz[3], 0, 1e-8) << i;
    }
}

TEST(ImuAttitude, RejectsCumulativeFieldRampAndRequiresStableRecovery) {
    tx::ImuAttitude pose(7, 42, 50);
    tx::ImuSampleV3 s{};
    s.boot_session_id = 7;
    s.valid_flag = 3;
    s.timestamp_valid = s.timestamp_is_64bit = true;
    s.accel_mps2[2] = 9.80665f;
    tx::ImuReadback m{};
    m.session = 7;
    m.generation = 42;
    for (int i = 0; i < 216; ++i) {
        s.mcu_timestamp_us = m.mag_us = m.sample_us = 10000 * (i + 1);
        s.seq = i;
        double angle = i < 210 ? std::clamp((i - 10) * 1.25, 0., 10.) : 0.;
        double h = angle * 3.141592653589793 / 180;
        m.mag_uT = {float(40 * std::cos(h)), float(-40 * std::sin(h)), 30};
        auto p = pose.feed(s, &m);
        if (i >= 16)
            EXPECT_EQ(p.magnetic, i >= 214) << i;
        EXPECT_LT(std::abs(p.wxyz[3]), 0.001) << i;
    }
}

TEST(ImuAttitude, RequiresStableStrengthBeforeFirstLock) {
    tx::ImuAttitude pose(7, 42, 50);
    tx::ImuSampleV3 s{};
    s.boot_session_id = 7;
    s.valid_flag = 3;
    s.timestamp_valid = s.timestamp_is_64bit = true;
    s.accel_mps2[2] = 9.80665f;
    tx::ImuReadback m{};
    m.session = 7;
    m.generation = 42;
    for (int i = 0; i < 26; ++i) {
        s.mcu_timestamp_us = m.mag_us = m.sample_us = 10000 * (i + 1);
        s.seq = i;
        float scale = (i < 20 && i % 2) ? 1.1f : 1.f;
        m.mag_uT = {40 * scale, 0, 30 * scale};
        EXPECT_EQ(pose.feed(s, &m).magnetic, i >= 24) << i;
    }
}

TEST(ImuAttitude, RejectsSlowMagneticRotationAndFaultyCachedStatus) {
    tx::ImuAttitude pose(7, 42, 50);
    tx::ImuSampleV3 s{};
    s.boot_session_id = 7;
    s.valid_flag = 3;
    s.timestamp_valid = s.timestamp_is_64bit = true;
    s.accel_mps2[2] = 9.80665f;
    tx::ImuReadback m{};
    m.session = 7;
    m.generation = 42;
    for (int i = 0; i < 620; ++i) {
        s.mcu_timestamp_us = m.sample_us = 10000 * (i + 1);
        m.mag_us = i == 10 ? m.sample_us - 10000 : m.sample_us;
        m.mag_status = i == 10 ? 3 : 1;
        s.seq = i;
        double angle = i < 610 ? std::clamp((i - 50) * 0.05, 0., 12.) : 0.;
        double h = angle * 3.141592653589793 / 180;
        m.mag_uT = {float(40 * std::cos(h)), float(-40 * std::sin(h)), 30};
        auto p = pose.feed(s, &m);
        if (i >= 10 && i <= 15)
            EXPECT_EQ(p.magnetic, i == 15);
        if (i >= 120)
            EXPECT_EQ(p.magnetic, i >= 614) << i;
    }
}

TEST(ImuAttitude, AdaptiveGravityRejectsTranslationButKeepsGyroTilt) {
    using Filter = tx::ImuAttitude;
    Filter guarded(7, 42, 50, Filter::GravityPolicy{}), fixed(7, 42);
    tx::ImuSampleV3 s{};
    s.boot_session_id = 7;
    s.valid_flag = 3;
    s.timestamp_valid = s.timestamp_is_64bit = true;
    s.accel_mps2[2] = 9.80665f;
    tx::ImuReadback m{};
    m.session = 7;
    m.generation = 42;
    m.mag_uT = {50, 0, 0};
    for (int i = 0; i < 112; ++i) {
        s.mcu_timestamp_us = m.sample_us = m.mag_us = 100000 + i * 10000;
        s.seq = i;
        s.accel_mps2[0] = i >= 10 && i < 110 ? .980665f : 0;
        auto a = guarded.feed(s, &m);
        auto b = fixed.feed(s);
        if (i >= 10 && i < 110) {
            EXPECT_FALSE(a.gravity);
            EXPECT_FALSE(a.magnetic);
            EXPECT_NEAR(a.wxyz[2], 0, 1e-8);
            EXPECT_NEAR(*guarded.gravity_status().residual_deg, 5.710593, 1e-5);
            if (i == 109)
                EXPECT_GT(std::abs(b.wxyz[2]), .04);
        }
        if (i == 110)
            EXPECT_NEAR(guarded.gravity_status().weight, .04, 1e-8);
    }
    EXPECT_THROW(guarded.feed(s), std::invalid_argument);
    EXPECT_FALSE(guarded.gravity_status().residual_deg);
    for (int i = 0; i <= 50; ++i) {
        const double angle = .02 * i;
        s.mcu_timestamp_us = 3000000 + i * 10000;
        s.seq = i;
        s.accel_mps2 = {0, float(9.80665 * std::sin(angle)), float(9.80665 * std::cos(angle))};
        s.gyro_radps[0] = 2;
        auto a = guarded.feed(s);
        EXPECT_NEAR(guarded.gravity_status().weight, 1, 1e-6);
        EXPECT_NEAR(a.wxyz[1], std::sin(.5 * angle), 1e-6);
    }
    s.mcu_timestamp_us += 10000;
    ++s.seq;
    s.gyro_radps[0] = 0;
    for (auto &v : s.accel_mps2)
        v *= 1.04f;
    guarded.feed(s);
    EXPECT_NEAR(guarded.gravity_status().weight, .5, 1e-5);
    EXPECT_STREQ(guarded.gravity_status().reason, "magnitude");
    auto policy = Filter::GravityPolicy{};
    policy.reject_deg = policy.full_deg;
    EXPECT_THROW(Filter(7, 42, 0, policy), std::invalid_argument);
}
