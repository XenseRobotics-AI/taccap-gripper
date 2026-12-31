#include "fake_follower.hpp"
#include "fake_leader.hpp"
#include "stream_rate.hpp"
#include "leader_exchange.hpp"
#include "exchange_timing.hpp"

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <taccap/error.hpp>
#include <taccap/leader_gripper.hpp>
#include <taccap/components/nine_axis.hpp>
#include <taccap/components/imu_rate.hpp>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <sstream>
#include <utility>
#include <vector>

namespace tx = xense::taccap;
namespace tp = tx::protocol;
using namespace taccap_test;

namespace {
std::unique_ptr<tx::LeaderGripper> leader(const Pty& pty) {
    tx::LeaderGripper::Config c;
    c.mcu_device = pty.slave_path();
    c.ack_timeout_ms = 300;
    c.max_retries = 0;
    return std::make_unique<tx::LeaderGripper>(c);
}

// Only attach before starting any worker; remove after closing the gripper.
struct Warnings {
    std::ostringstream text;
    std::shared_ptr<spdlog::sinks::ostream_sink_mt> sink =
        std::make_shared<spdlog::sinks::ostream_sink_mt>(text);
    Warnings() { sink->set_level(spdlog::level::warn); tx::logger()->sinks().push_back(sink); }
    ~Warnings() {
        auto& sinks = tx::logger()->sinks();
        sinks.erase(std::remove(sinks.begin(), sinks.end(), sink), sinks.end());
    }
};
}

TEST(ImuHighRate, FollowerStartStreamPreservesWireRatesAndMotorCap) {
    for (unsigned hz : {101u, 500u, 1000u, 1125u}) {
        Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
        auto g = open_follower(pty);
        g->start_streaming(100, hz);
        const auto c = fw.stream_config();
        EXPECT_EQ(c.imu_rate, hz);
        EXPECT_EQ(c.motor_rate, 100u);
        EXPECT_EQ(c.source_mask, tp::StreamSrc::ImuV2 | tp::StreamSrc::MotorStatus);
        EXPECT_EQ(c.mode, static_cast<uint8_t>(tp::StreamMode::Separate));
        EXPECT_EQ(tp::encode(c).size(), 12u);
        g->close();
    }
}

TEST(ImuHighRate, FollowerDefaultExchangeDrainsThreeSampleV2BatchesInOrder) {
    Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
    fw.set_exchange_imu_count(3);
    auto g = open_follower(pty);
    std::mutex mu;
    std::vector<tx::ImuSample> samples;
    g->imu().on_data([&](const tx::ImuSample& s) { std::lock_guard<std::mutex> lock(mu); samples.push_back(s); });
    g->start_exchange(100, 1125);
    EXPECT_TRUE(wait_for([&] { return g->exchange_stats().imu_samples >= 30; }, std::chrono::milliseconds(1000)));
    EXPECT_EQ(fw.stream_config().imu_rate, 1125u);
    EXPECT_EQ(fw.stream_config().motor_rate, 100u);
    g->close();
    std::lock_guard<std::mutex> lock(mu);
    ASSERT_GE(samples.size(), 3u);
    for (std::size_t i = 1; i < samples.size(); ++i) {
        EXPECT_EQ(static_cast<uint16_t>(samples[i].seq - samples[i - 1].seq), 1u);
        EXPECT_EQ(samples[i].mcu_timestamp_us - samples[i - 1].mcu_timestamp_us, 10000u);
        EXPECT_TRUE(samples[i].timestamp_is_64bit);
        EXPECT_NEAR(samples[i].accel_mps2[2], 9.80665f, .001f);
    }
}

TEST(ImuHighRate, ExactGridStepsAreNeitherDiscontinuitiesNorDrops) {
    // From 1.3.0-rc3 the firmware publishes exactly the requested rate on the
    // MCU clock and skips the chip's surplus samples, so 1125 Hz steps are
    // mostly 875 us with an occasional 1750 us. Those are real capture times:
    // the SDK must pass every sample through with its timestamp untouched.
    Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
    fw.set_exchange_imu_count(3);
    fw.set_imu_exact_grid_steps(true);
    auto g = open_follower(pty);
    std::mutex mu;
    std::vector<tx::ImuSample> samples;
    g->imu().on_data([&](const tx::ImuSample& s) { std::lock_guard<std::mutex> lock(mu); samples.push_back(s); });
    g->start_exchange(100, 1125);
    EXPECT_TRUE(wait_for([&] { return g->exchange_stats().imu_samples >= 200; }, std::chrono::milliseconds(2000)));
    g->close();
    std::lock_guard<std::mutex> lock(mu);
    ASSERT_GE(samples.size(), 200u);
    unsigned long_steps = 0;
    for (std::size_t i = 1; i < samples.size(); ++i) {
        EXPECT_EQ(static_cast<uint16_t>(samples[i].seq - samples[i - 1].seq), 1u) << "sample " << i;
        const auto step = samples[i].mcu_timestamp_us - samples[i - 1].mcu_timestamp_us;
        EXPECT_TRUE(step == 875u || step == 1750u) << "step " << step << " at " << i;
        long_steps += step == 1750u;
        EXPECT_TRUE(samples[i].timestamp_valid) << i;
        EXPECT_FALSE(samples[i].timestamp_discontinuity) << i;
    }
    EXPECT_GE(long_steps, 2u) << "fixture did not exercise the skipped-sample step";
}

TEST(ImuHighRate, FollowerHighRateExchangeCapsMotorStatusAtMotorHz) {
    // Every 500/s reply carries a motor record, but subscribers and the
    // control lane must see motor_hz of them, as in streaming mode.
    Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
    fw.set_exchange_imu_count(3);
    auto g = open_follower(pty);
    std::atomic<unsigned> status{0};
    g->motor().on_status([&](const tx::MotorStatusSample&) { ++status; });
    g->start_exchange(100, 1125);
    ASSERT_TRUE(wait_for([&] { return g->exchange_stats().telemetry_exchanges >= 50; },
                         std::chrono::milliseconds(1000)));
    const auto s0 = g->exchange_stats();
    const unsigned c0 = status.load();
    const auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    const auto s1 = g->exchange_stats();
    const unsigned c1 = status.load();
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    g->close();

    const double exchanges_hz = double(s1.telemetry_exchanges - s0.telemetry_exchanges) / dt;
    const double delivered_hz = double(s1.motor_samples - s0.motor_samples) / dt;
    ASSERT_GT(exchanges_hz, 250.0) << "fake did not reach the high-rate exchange grid";
    EXPECT_NEAR(delivered_hz, 100.0, 15.0);
    EXPECT_NEAR(double(c1 - c0) / dt, 100.0, 15.0) << "subscribers saw the surplus";
    EXPECT_EQ(s1.motor_samples + s1.motor_skipped, s1.telemetry_exchanges);
}

TEST(ImuHighRate, LeaderHistogramIncludesFullLegacyAndV2Batches) {
    using namespace std::chrono_literals;
    tx::detail::ExchangeTiming timing;
    std::mutex mu;
    const auto start = tx::detail::ExchangeClock::now();
    for (bool v2 : {true, false}) {
        const auto size = v2 ? 44u : sizeof(tp::ImuData);
        const auto limit = (512u - sizeof(tp::LeaderExchangeResponseHeader)) / (2 + size);
        ASSERT_EQ(limit, v2 ? 10u : 16u);
        std::vector<uint8_t> wire{1, tp::LeaderExchangeRespFlag::Polled,
                                  static_cast<uint8_t>(limit), 0, 0, 0, 0, 0};
        for (unsigned i = 0; i < limit; ++i) {
            wire.push_back(static_cast<uint8_t>(v2 ? tp::Cmd::GetImuV2 : tp::Cmd::GetImu));
            wire.push_back(static_cast<uint8_t>(size));
            wire.resize(wire.size() + size);
        }
        tp::LeaderExchangeResponseHeader header{};
        std::vector<tx::bus::Frame> frames;
        ASSERT_TRUE(tx::detail::LeaderExchange::decode(wire, header, frames));
        ASSERT_EQ(frames.size(), limit);
        const auto tick = v2 ? start : start + 5ms;
        {
            std::lock_guard<std::mutex> guard(mu);
            timing.record(tick, tick, tick + 1ms, 5ms, false, true, 1000,
                          static_cast<unsigned>(frames.size()), 0);
        }
        auto d = timing.snapshot(mu);
        ASSERT_GT(d.imu_per_reply.size(), limit);
        EXPECT_EQ(d.imu_per_reply[limit], 1u);
    }
    const auto d = timing.snapshot(mu);
    EXPECT_EQ(d.imu_per_reply[10] + d.imu_per_reply[16], d.completed);
}

TEST(ImuHighRate, LeaderBatchPreservesLegacyAndV2PayloadsAndCaptureTimes) {
    // Existing 0x5E records: three 44-byte IMUs with distinct capture times,
    // followed by one original 28-byte IMU. No record format extensions.
    std::vector<uint8_t> wire{1, tp::LeaderExchangeRespFlag::Polled, 4, 0, 0, 0, 0, 0};
    for (unsigned i = 0; i < 4; ++i) {
        const bool v2 = i < 3;
        tp::ImuData raw{};
        raw.accel_z = 1000; raw.gyro_x = 100; raw.seq = 40 + i;
        raw.timestamp_us = 2000 + 889 * i;
        wire.push_back(static_cast<uint8_t>(v2 ? tp::Cmd::GetImuV2 : tp::Cmd::GetImu));
        wire.push_back(v2 ? 44 : 28);
        const auto* bytes = reinterpret_cast<const uint8_t*>(&raw);
        wire.insert(wire.end(), bytes, bytes + sizeof(raw));
        if (v2) for (uint64_t value : {UINT64_C(0x200000000) + raw.timestamp_us, UINT64_C(123)})
            for (unsigned b = 0; b < 8; ++b) wire.push_back(static_cast<uint8_t>(value >> (8 * b)));
    }
    tp::LeaderExchangeResponseHeader header{};
    std::vector<tx::bus::Frame> frames;
    ASSERT_TRUE(tx::detail::LeaderExchange::decode(wire, header, frames));
    ASSERT_EQ(frames.size(), 4u);
    for (unsigned i = 0; i < frames.size(); ++i) {
        auto s = tx::IMU::decode(frames[i].payload.data(), frames[i].payload.size());
        EXPECT_EQ(s.seq, 40 + i);
        EXPECT_EQ(s.mcu_timestamp_us, (i < 3 ? UINT64_C(0x200000000) : 0) + 2000 + 889 * i);
        EXPECT_EQ(s.timestamp_is_64bit, i < 3);
        EXPECT_NEAR(s.accel_mps2[2], 9.80665f, .001f);
        EXPECT_NEAR(s.gyro_radps[0], 0.0174532925f, .000001f);
    }
}

TEST(ImuHighRate, FollowerExplicitExchangeHonorsThreeSampleCapacity) {
    for (const auto pair : {std::pair<unsigned,unsigned>{500, 167}, {1000, 334}, {1125, 375}}) {
        Pty pty; FakeFollower fw(pty); fw.set_imu_supported(true);
        auto g = open_follower(pty);
        EXPECT_THROW(g->start_exchange(100, pair.first, pair.second - 1), tx::IoError);
        EXPECT_EQ(fw.imu_queries(), 0u);
        EXPECT_EQ(fw.stream_start_attempts(), 0u);
        g->start_exchange(100, pair.first, pair.second);
        EXPECT_TRUE(g->is_exchanging());
        g->close();
    }
}

TEST(ImuHighRate, FollowerHighRateNackIsVisibleWithoutFallback) {
    for (bool exchange : {false, true}) {
        Pty pty; FakeFollower fw(pty); fw.set_imu_supported(true); fw.set_max_imu_rate(100);
        auto g = open_follower(pty);
        if (exchange) EXPECT_THROW(g->start_exchange(100, 1125), tx::NackError);
        else EXPECT_THROW(g->start_streaming(100, 1125), tx::NackError);
        EXPECT_EQ(fw.stream_start_attempts(), 1u);
        EXPECT_FALSE(g->is_streaming());
        EXPECT_FALSE(g->is_exchanging());
        EXPECT_FALSE(g->transport().half_duplex());
    }
}

TEST(ImuHighRate, FollowerRejectsMoreThanThreeImuSamplesPerReply) {
    Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true); fw.set_exchange_imu_count(4);
    auto g = open_follower(pty);
    std::atomic<unsigned> callbacks{0};
    g->imu().on_data([&](const auto&) { ++callbacks; });
    g->start_exchange(100, 100);
    EXPECT_TRUE(wait_for([&] { return g->exchange_stats().malformed >= 2; }, std::chrono::milliseconds(300)));
    g->close();
    EXPECT_EQ(callbacks.load(), 0u);
}

TEST(ImuHighRate, LeaderRejectsOutOfRangeBeforeChangingStream) {
    Pty pty; FakeLeader fw(pty); auto g = leader(pty);
    EXPECT_THROW(g->start_streaming(1126, 100), tx::IoError);
    EXPECT_THROW(g->start_exchange(65537, 100), tx::IoError);
    EXPECT_EQ(fw.stream_start_attempts(), 0u);
    g->close();
}

TEST(ImuHighRate, LeaderHighRateNackDoesNotRetryAsPushedStream) {
    Pty pty; FakeLeader fw(pty); fw.set_max_imu_rate(100); auto g = leader(pty);
    EXPECT_THROW(g->start_exchange(1125, 100), tx::NackError);
    EXPECT_EQ(fw.stream_start_attempts(), 1u);
    EXPECT_FALSE(g->is_streaming());
    EXPECT_FALSE(g->is_exchanging());
    EXPECT_FALSE(g->transport().half_duplex());
    g->close();
}

TEST(ImuHighRate, LeaderAcceptsHighRateWithoutLegacyDividerWarning) {
    for (unsigned hz : {150u, 300u, 500u, 1000u, 1001u, 1125u}) {
        Warnings warnings;
        Pty pty; FakeLeader fw(pty); auto g = leader(pty);
        EXPECT_TRUE(g->start_exchange(hz, 100));
        EXPECT_EQ(fw.imu_rate(), hz);
        g->close();
        EXPECT_EQ(warnings.text.str().find("IMU stream requested"), std::string::npos);
    }
}

// Shipped grippers mostly keep the CH342 pull-down on the control UART: a host
// write overlapping a pushed frame corrupts it. The SDK cannot detect the board
// revision, so pushed high-rate streaming warns and points to start_exchange().
TEST(ImuHighRate, PushedHighRateWarnsAboutLinkOverlapOnlyWhenPushed) {
    const std::string marker = "pushed IMU stream above 100 Hz";
    {
        Warnings w;
        Pty pty; FakeLeader fw(pty); auto g = leader(pty);
        g->start_streaming(1125, 100);
        g->close();
        EXPECT_NE(w.text.str().find(marker), std::string::npos);
        EXPECT_NE(w.text.str().find("start_exchange"), std::string::npos);
    }
    {
        Warnings w;
        Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
        auto g = open_follower(pty);
        g->start_streaming(100, 1125);
        g->close();
        EXPECT_NE(w.text.str().find(marker), std::string::npos);
    }
    {
        Warnings w;
        Pty pty; FakeLeader fw(pty); auto g = leader(pty);
        g->start_streaming(100, 100);
        g->close();
        Pty pty2; FakeLeader fw2(pty2); auto g2 = leader(pty2);
        EXPECT_TRUE(g2->start_exchange(1125, 100));
        g2->close();
        Pty pty3; FakeFollower fw3(pty3); fw3.set_imu_v2_supported(true);
        auto g3 = open_follower(pty3);
        g3->start_exchange(100, 1125);
        g3->close();
        EXPECT_EQ(w.text.str().find(marker), std::string::npos);
    }
}

TEST(NativeImu, BothRolesRejectOldFirmwareBeforeStartAndInvalidDivisors) {
    {
        Pty pty; FakeLeader fw(pty); auto g = leader(pty);
        EXPECT_THROW(g->start_native_imu(0), tx::IoError);
        EXPECT_THROW(g->start_native_imu(12), tx::IoError);
        EXPECT_THROW(g->start_native_imu(), tx::ProtocolError);
        EXPECT_EQ(fw.stream_start_attempts(), 0u);
        EXPECT_FALSE(g->is_exchanging());
    }
    {
        Pty pty; FakeFollower fw(pty); auto g = open_follower(pty);
        EXPECT_THROW(g->start_native_imu(), tx::ProtocolError);
        EXPECT_EQ(fw.stream_start_attempts(), 0u);
        EXPECT_FALSE(g->is_exchanging());
    }
}

TEST(NativeImu, LeaderDrainsTailRejectsReconfigurationAndRestoresFixedMode) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = true;
    std::atomic<uint64_t> rows{0};
    auto g = leader(pty);
    g->imu().on_data([&](const tx::ImuSample&) { ++rows; });
    auto first = g->start_native_imu(5);
    EXPECT_EQ(first.divisor, 5u);
    EXPECT_EQ(fw.imu_rate(), 0x8005u);
    EXPECT_EQ(fw.stream_source_mask(), tp::StreamSrc::ImuV2 | tp::StreamSrc::Encoder);
    EXPECT_THROW(g->start_native_imu(1), tx::IoError);
    EXPECT_THROW(g->start_streaming(), tx::IoError);
    EXPECT_THROW(g->start_exchange(), tx::IoError);
    ASSERT_TRUE(wait_for([&] { return rows >= 4; }, std::chrono::milliseconds(500)));
    auto done = g->finish_native_imu();
    EXPECT_EQ(done.flags, tp::NativeImuFlag::Ready | tp::NativeImuFlag::Sealed);
    EXPECT_EQ(done.generation, first.generation);
    EXPECT_EQ(done.published, rows.load());
    // Divisor 5 is the 1125/5 = 225 Hz MCU grid, not the old 10 ms fixture.
    EXPECT_NEAR(done.measured_hz(), 225., 0.01);
    EXPECT_FALSE(g->is_exchanging());
    EXPECT_TRUE(g->start_exchange(200, 100));
    EXPECT_EQ(fw.imu_rate(), 200u);
    g->stop_streaming();
}

TEST(NativeImu, FollowerCountsEveryV2RecordAndRepeatedSessions) {
    Pty pty; FakeFollower fw(pty); fw.native.enabled = true;
    fw.set_imu_v2_supported(true);
    fw.set_exchange_imu_count(3);
    std::atomic<uint64_t> rows{0};
    auto g = open_follower(pty);
    g->imu().on_data([&](const tx::ImuSample&) { ++rows; });
    for (unsigned d : {1u, 11u}) {
        rows = 0;
        const auto started = g->start_native_imu(d, 0);
        EXPECT_EQ(fw.stream_config().imu_rate, 0x8000u | d);
        EXPECT_EQ(fw.stream_config().source_mask, tp::StreamSrc::ImuV2);
        EXPECT_EQ(started.divisor, d);
        EXPECT_THROW(g->start_streaming(0, 200), tx::IoError);
        EXPECT_THROW(g->start_exchange(), tx::IoError);
        ASSERT_TRUE(wait_for([&] { return rows >= 30; }, std::chrono::milliseconds(500)));
        EXPECT_EQ(g->native_imu_status().generation, started.generation);
        const auto done = g->finish_native_imu();
        EXPECT_EQ(done.published, rows.load());
        EXPECT_EQ(done.valid_records, done.published);
        EXPECT_FALSE(g->is_exchanging());
    }
}

TEST(NativeImu, FollowerGridTimestampsHaveExactStepsAndNoRepeatedRawSamples) {
    Pty pty; FakeFollower fw(pty); fw.native.enabled = fw.native.v3 = true;
    fw.set_imu_v2_supported(true); fw.exchange_v2 = true;
    fw.set_exchange_imu_count(3);
    std::mutex mu;
    std::vector<tx::ImuSampleV3> samples;
    auto g = open_follower(pty);
    g->imu().on_data_v3([&](const tx::ImuSampleV3& s) {
        std::lock_guard<std::mutex> lk(mu);
        samples.push_back(s);
    });
    const auto start = g->start_native_imu_v3(1);
    ASSERT_TRUE(wait_for([&] {
        std::lock_guard<std::mutex> lk(mu);
        return samples.size() >= 80;
    }, std::chrono::milliseconds(1000)));
    fw.native.skip_grid_tick = true;
    ASSERT_TRUE(wait_for([&] {
        std::lock_guard<std::mutex> lk(mu);
        for (std::size_t i = 1; i < samples.size(); ++i)
            if (samples[i].mcu_timestamp_us - samples[i - 1].mcu_timestamp_us > 1000) return true;
        return false;
    }, std::chrono::milliseconds(1000)));
    const auto done = g->finish_native_imu();
    std::lock_guard<std::mutex> lk(mu);
    ASSERT_GE(samples.size(), 80u);
    unsigned skipped_ticks = 0;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        EXPECT_EQ(samples[i].seq, uint16_t(start.first_seq + i));
        if (i == 0) {
            EXPECT_EQ(samples[i].mcu_timestamp_us, start.first_us);
        } else {
            EXPECT_EQ(uint16_t(samples[i].seq - samples[i - 1].seq), 1u);
            const uint64_t step = samples[i].mcu_timestamp_us - samples[i - 1].mcu_timestamp_us;
            const bool normal = step == 888u || step == 889u;
            const bool skip = step >= 1777u && step <= 1778u;
            EXPECT_TRUE(normal || skip) << "step " << step << " at " << i;
            skipped_ticks += skip;
        }
    }
    EXPECT_GE(skipped_ticks, 1u);
    EXPECT_EQ(done.valid_records, done.published);
    EXPECT_EQ(done.valid_records, samples.size());
    EXPECT_EQ(done.last_us, samples.back().mcu_timestamp_us);
}

TEST(NativeImuV3, RawPairingCountsSkippedRawRecordsSeparatelyFromPublishedGridFrames) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = fw.native.v3 = true;
    fw.native.trace_enabled = true;
    auto g = leader(pty);
    auto start = g->start_native_imu_v3();
    fw.native.skipped_raw = 2;
    ASSERT_TRUE(wait_for([&] { return fw.native.raw_count() >= 30; },
                         std::chrono::milliseconds(500)));
    fw.native.skipped_raw = 0;
    auto done = g->finish_native_imu();
    EXPECT_EQ(done.valid_records, done.published);
    EXPECT_LT(done.valid_records, fw.native.raw_count() - done.warmup);
    auto capture = g->imu().capture_trace(start.generation);
    auto diag = g->imu().native_trace(start.generation);
    EXPECT_EQ(capture.paired, diag.drdy_events);
    EXPECT_EQ(capture.paired, fw.native.raw_count());
    EXPECT_GE(capture.paired, done.valid_records + done.warmup);
    EXPECT_EQ(diag.drdy_missed, 0u);
}

TEST(NativeImu, FollowerFailsClosedOnFaultGapWrongGenerationOrMissingTail) {
    for (unsigned scenario = 0; scenario < 6; ++scenario) {
        Pty pty; FakeFollower fw(pty); fw.native.enabled = true;
        fw.set_imu_v2_supported(true);
        auto g = open_follower(pty);
        if (scenario == 0) {
            fw.native.wrong_mode = true;
            EXPECT_THROW(g->start_native_imu(), tx::ProtocolError);
        } else {
            g->start_native_imu();
            if (scenario == 1) fw.native.fault = true;
            if (scenario == 2) fw.native.wrong_generation = true;
            if (scenario == 3) fw.native.lose_tail = true;
            if (scenario == 4) {
                fw.native.skip_seq = true;
                ASSERT_TRUE(wait_for([&] { return !fw.native.skip_seq.load(); },
                                     std::chrono::milliseconds(500)));
            }
            if (scenario == 5) {
                fw.native.change_session = true;
                ASSERT_TRUE(wait_for([&] { return !fw.native.change_session.load(); },
                                     std::chrono::milliseconds(500)));
            }
            EXPECT_THROW(g->finish_native_imu(60), tx::ProtocolError);
        }
        EXPECT_FALSE(g->is_exchanging());
    }
}

TEST(ImuHighRate, LateReplyDoesNotCostAnotherWholePeriod) {
    // FakeFollower waits 1 ms and watches for overlapping writes for 1 ms.
    Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
    fw.set_exchange_reply_delay_ms(1);
    auto g = open_follower(pty);
    g->start_exchange(100, 1125);
    const auto t = std::chrono::steady_clock::now();
    const auto first = g->exchange_stats();
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    const auto last = g->exchange_stats();
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now()-t).count();
    g->close();
    EXPECT_GT((last.telemetry_exchanges-first.telemetry_exchanges)/dt, 300.0);
    EXPECT_EQ(fw.overlaps(), 0u);
}

TEST(ExchangeV2, GridDoesNotReplayExpiredTicksAndErrorsBackOff) {
    using namespace std::chrono_literals;
    using tx::detail::next_exchange_tick;
    const auto t = std::chrono::steady_clock::time_point{};
    EXPECT_EQ(next_exchange_tick(t, 2ms, t+1500us, true), t+2ms);
    EXPECT_EQ(next_exchange_tick(t, 2ms, t+2100us, true), t+2100us);
    EXPECT_EQ(next_exchange_tick(t, 2ms, t+100ms, true), t+100ms);
    EXPECT_EQ(next_exchange_tick(t, 2ms, t+100ms, false), t+102ms);
}

TEST(ExchangeV2, NegotiatedCapacityAndStrictProbe) {
    Pty pty; FakeFollower fw(pty); fw.set_imu_v2_supported(true);
    fw.exchange_v2 = true;
    auto g = open_follower(pty);
    fw.corrupt_probe = true;
    EXPECT_THROW(g->start_exchange(100,1125), tx::ProtocolError);
    EXPECT_EQ(fw.stream_start_attempts(), 0u);
    fw.corrupt_probe = false;
    fw.stale_probe = true;
    EXPECT_THROW(g->start_exchange(100,1125), tx::ProtocolError);
    EXPECT_EQ(fw.stream_start_attempts(), 0u);
    fw.stale_probe = false;
    EXPECT_THROW(g->start_exchange(100,1125,187), tx::IoError);
    EXPECT_EQ(fw.stream_start_attempts(), 0u);
    g->start_exchange(100,1125,200);
    EXPECT_EQ(g->exchange_diagnostics().protocol_version, 2);
    g->stop_streaming();
    fw.exchange_v2 = false;
    g->start_exchange(100,1125);
    EXPECT_EQ(g->exchange_diagnostics().protocol_version, 1);
    g->stop_streaming();
}

TEST(ExchangeV2, SixSamplesBacklogRecoverySealAndSameSeqReplay) {
    using namespace std::chrono_literals;
    Pty pty; FakeFollower fw(pty);
    fw.native.enabled = true; fw.exchange_v2 = true;
    fw.set_imu_v2_supported(true); fw.set_exchange_imu_count(6);
    fw.exchange_pending = 30;
    std::atomic<uint64_t> rows{0};
    auto g = open_follower(pty);
    g->imu().on_data([&](const tx::ImuSample&){ ++rows; });
    g->start_native_imu(1, 100);
    ASSERT_TRUE(wait_for([&]{ return g->exchange_diagnostics().continuation_exchanges >= 4; }, 1s));
    g->motor().submit_impedance(0.2f, 1.0f, 0.1f, 0, 0);
    ASSERT_TRUE(wait_for([&]{ return fw.exchange_targets() == 1; }, 1s));
    fw.lose_exchange_replies(1);
    ASSERT_TRUE(wait_for([&]{ return fw.exchange_replays() == 1; }, 1s));
    const auto d = g->exchange_diagnostics();
    EXPECT_EQ(d.pending, 30);
    EXPECT_EQ(d.max_pending, 30);
    EXPECT_EQ(d.queue_high_water, 36);
    EXPECT_EQ(d.max_prepare_us, 17);
    EXPECT_EQ(d.imu_per_reply[6], d.completed);
    EXPECT_LE(d.continuation_exchanges, 2*(d.completed-d.continuation_exchanges));
    EXPECT_LE(d.rtt_p50_us, d.rtt_p95_us);
    EXPECT_LE(d.rtt_p95_us, d.rtt_p99_us);
    EXPECT_LE(d.rtt_p99_us, d.max_rtt_us);
    fw.exchange_pending = 0;
    ASSERT_TRUE(wait_for([&]{ return g->exchange_diagnostics().pending == 0; }, 1s));
    const auto done = g->finish_native_imu();
    EXPECT_EQ(done.valid_records, done.published);
    EXPECT_EQ(done.valid_records, rows.load());
    EXPECT_EQ(fw.overlaps(), 0u);
}

TEST(ExchangeV2, OmitsSurplusMotorPayloadButReportsANewAlertImmediately) {
    using namespace std::chrono_literals;
    Pty pty; FakeFollower fw(pty); fw.exchange_v2 = true;
    fw.set_imu_v2_supported(true);
    auto g = open_follower(pty);
    g->start_exchange(1,1125);
    ASSERT_TRUE(wait_for([&]{ return fw.omitted_motor >= 20; }, 500ms));
    EXPECT_EQ(g->exchange_stats().motor_samples, 1u);
    EXPECT_GE(g->exchange_diagnostics().motor_omitted, 19u);
    fw.exchange_alert = true;
    ASSERT_TRUE(wait_for([&]{ return g->exchange_diagnostics().motor_alerts != 0; }, 500ms));
    const auto after = fw.omitted_motor.load();
    ASSERT_TRUE(wait_for([&]{ return fw.omitted_motor >= after + 10; }, 500ms));
    EXPECT_EQ(g->exchange_stats().motor_samples, 2u);
    EXPECT_EQ(g->exchange_diagnostics().motor_alerts, 1u);
    fw.exchange_alert = false;
    ASSERT_TRUE(wait_for([&]{ return g->exchange_stats().motor_samples == 3; }, 500ms));
    g->close();
}

TEST(ExchangeV2, InvalidBatchesAreRejectedWithoutPartialDispatchOrContinuation) {
    using namespace std::chrono_literals;
    for (unsigned count : {3u, 6u, 7u}) {
        Pty pty; FakeFollower fw(pty); fw.exchange_v2 = true;
        fw.set_imu_v2_supported(true); fw.set_exchange_imu_count(count);
        fw.exchange_pending = count == 7 ? 0 : count == 3 ? 5 : 512;
        auto g = open_follower(pty);
        g->start_exchange(100,1125);
        ASSERT_TRUE(wait_for([&]{ return g->exchange_stats().malformed >= 2; }, 500ms));
        EXPECT_EQ(g->exchange_diagnostics().continuation_exchanges, 0u);
        EXPECT_EQ(g->exchange_stats().imu_samples, 0u);
        EXPECT_EQ(g->exchange_stats().motor_samples, 0u);
        g->close();
    }
}

TEST(ExchangeV2, ContinuousLateRepliesCannotStarveStatusOrSeal) {
    for (bool v2 : {false, true}) {
        Pty pty; FakeFollower fw(pty);
        fw.native.enabled = true; fw.exchange_v2 = v2;
        fw.set_imu_v2_supported(true); fw.set_exchange_imu_count(v2 ? 6 : 3);
        fw.set_exchange_reply_delay_ms(2);
        auto g = open_follower(pty);
        auto start = g->start_native_imu(1,100);
        for (int i=0; i<12; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            EXPECT_EQ(g->native_imu_status().generation, start.generation);
        }
        auto d = g->exchange_diagnostics();
        EXPECT_GT(d.overruns, 0u);
        EXPECT_GT(d.max_interval_us, 0u);
        auto done = g->finish_native_imu();
        EXPECT_EQ(done.valid_records, done.published);
        EXPECT_EQ(fw.overlaps(), 0u);
    }
}

TEST(NativeImuV3, RateSelectionNeverSilentlyDecimates) {
    for (unsigned d=1; d<=11; ++d) EXPECT_EQ(tx::resolve_imu_rate(1125.0/d).divisor, d);
    EXPECT_THROW(tx::resolve_imu_rate(200), std::invalid_argument);
    EXPECT_EQ(tx::resolve_imu_rate(200,"at_least").divisor, 5u);
    EXPECT_FALSE(tx::resolve_imu_rate(200,"fixed").native());
}

TEST(NativeImuV3, FollowerGuardAndTim1AreOptInAndGenerationBound) {
    Pty pty; FakeFollower fw(pty);
    fw.native.enabled = true; fw.native.v3 = true; fw.exchange_v2 = true;
    fw.set_imu_v2_supported(true);
    auto g = open_follower(pty);
    auto start = g->start_native_imu_v3(1, 100);
    auto& imu = g->imu();
    const auto id = start.generation;
    EXPECT_THROW(imu.repeat_trace(id), tx::ProtocolError);
    EXPECT_THROW(imu.mag_io(id), tx::ProtocolError);
    EXPECT_THROW(imu.mag_startup(id), tx::ProtocolError);
    EXPECT_THROW(imu.ag_startup(id), tx::ProtocolError);
    EXPECT_THROW(imu.mag_trace(id), tx::ProtocolError);
    EXPECT_THROW(imu.guard_trace(id), tx::ProtocolError);
    fw.native.trace_enabled = true;
    EXPECT_EQ(imu.guard_trace(id).sweeps, 2u);
    EXPECT_THROW(imu.repeat_trace(0), tx::ProtocolError);
    EXPECT_THROW(imu.repeat_trace(id+1), tx::ProtocolError);
    const auto repeat = imu.repeat_trace(id);
    EXPECT_EQ(repeat.session, start.session);
    EXPECT_EQ(repeat.duplicates, 207u);
    EXPECT_EQ(repeat.reason, 0u);
    fw.native.repeat_start_fault = true;
    const auto early = imu.repeat_trace(id);
    EXPECT_EQ(early.reason, 1u);
    EXPECT_EQ(early.session, 0u);  // before first admitted sample
    fw.native.repeat_start_fault = false;
    EXPECT_THROW(imu.mag_io(0), tx::ProtocolError);
    EXPECT_THROW(imu.mag_io(id + 1), tx::ProtocolError);
    EXPECT_EQ(imu.mag_io(id).session, start.session);
    EXPECT_EQ(imu.mag_io(id).mode, 8);
    EXPECT_THROW(imu.mag_startup(0), tx::ProtocolError);
    EXPECT_THROW(imu.mag_startup(id + 1), tx::ProtocolError);
    EXPECT_THROW(imu.ag_startup(0), tx::ProtocolError);
    EXPECT_THROW(imu.ag_startup(id+1), tx::ProtocolError);
    const auto ag = imu.ag_startup(id);
    EXPECT_EQ(ag.attempts, 2u);
    EXPECT_EQ(ag.session, start.session);
    EXPECT_EQ(ag.recovery_us, 417883u);
    fw.native.ag_first = 6;
    EXPECT_THROW(imu.ag_startup(id), tx::ProtocolError);
    fw.native.ag_last = 6;
    EXPECT_EQ(imu.ag_startup(id).first_reason, 6u);
    fw.native.ag_first = fw.native.ag_last = 9;
    EXPECT_EQ(imu.ag_startup(id).last_reason, 9u);
    fw.native.ag_first = fw.native.ag_last = 8;
    EXPECT_THROW(imu.ag_startup(id), tx::ProtocolError);
    fw.native.ag_first = fw.native.ag_last = 2;  // SPI cannot be retried
    EXPECT_THROW(imu.ag_startup(id), tx::ProtocolError);
    fw.native.ag_first = fw.native.ag_last = 16;
    const auto boot = imu.mag_startup(id);
    EXPECT_EQ(boot.dor_polls, 5u);
    EXPECT_EQ(boot.dor_events, 1u);
    EXPECT_EQ(boot.session, start.session);
    EXPECT_EQ(imu.mag_trace(id).max_poll_gap_us, 5396u);
    EXPECT_EQ(imu.mag_trace(id).session, start.session);
    EXPECT_THROW(imu.mag_trace(0), tx::ProtocolError);
    EXPECT_THROW(imu.mag_trace(id + 1), tx::ProtocolError);
    EXPECT_EQ(imu.capture_trace(id).session, start.session);
    EXPECT_EQ(imu.pair_trace(id).session, start.session);
    EXPECT_THROW(imu.guard_trace(0), tx::ProtocolError);
    EXPECT_THROW(imu.guard_trace(id + 1), tx::ProtocolError);
    g->finish_native_imu();
    EXPECT_TRUE(imu.guard_trace(id).flags & tp::NativeImuFlag::Sealed);
    EXPECT_TRUE(imu.mag_trace(id).flags & tp::NativeImuFlag::Sealed);
    EXPECT_TRUE(imu.repeat_trace(id).flags & tp::NativeImuFlag::Sealed);
    EXPECT_TRUE(imu.mag_io(id).flags & tp::NativeImuFlag::Sealed);
    EXPECT_TRUE(imu.mag_startup(id).flags & tp::NativeImuFlag::Sealed);
    fw.native.bad_trace = true;
    EXPECT_THROW(imu.repeat_trace(id), tx::ProtocolError);
    EXPECT_THROW(imu.ag_startup(id), tx::ProtocolError);
    EXPECT_THROW(imu.guard_trace(id), tx::ProtocolError);
    EXPECT_THROW(imu.mag_io(id), tx::ProtocolError);
    EXPECT_THROW(imu.mag_startup(id), tx::ProtocolError);
    EXPECT_THROW(imu.mag_trace(id), tx::ProtocolError);
}

TEST(NativeImuV3, FaultSealPreservesRejectionAndScopedTrace) {
    for (int scenario = 0; scenario < 3; ++scenario) {
        Pty pty; FakeLeader fw(pty);
        fw.native.enabled = true;
        fw.native.v3 = true;
        auto g = leader(pty);
        auto start = g->start_native_imu_v3();
        fw.native.trace_enabled = scenario != 0;
        fw.native.bad_trace = scenario == 2;
        fw.native.fault = true;
        try {
            g->finish_native_imu();
            FAIL() << "Sealed a faulty capture";
        } catch (const tx::ProtocolError& e) {
            const std::string msg(e.what());
            EXPECT_NE(msg.find("seal rejected: generation=" + std::to_string(start.generation)), std::string::npos);
            EXPECT_NE(msg.find("device_drops=0"), std::string::npos);
            const std::string trace_detail = "drdy_events=" + std::to_string(fw.native.raw_count()) +
                                             " drdy_missed=0";
            EXPECT_NE(msg.find(scenario == 1 ? trace_detail : "trace=unavailable"),
                      std::string::npos) << msg;
        }
        EXPECT_FALSE(g->is_exchanging());
    }
}

TEST(NativeImuV3, PairTraceIsOptInAndBoundToCapture) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = true; fw.native.v3 = true;
    auto g = leader(pty);
    auto start = g->start_native_imu_v3();
    EXPECT_THROW(g->imu().pair_trace(start.generation), tx::ProtocolError);
    fw.native.trace_enabled = true;
    EXPECT_EQ(g->imu().pair_trace(start.generation).recovered, 2u);
    EXPECT_THROW(g->imu().pair_trace(0), tx::ProtocolError);
    EXPECT_THROW(g->imu().pair_trace(start.generation + 1), tx::ProtocolError);
    auto done = g->finish_native_imu();
    auto frozen = g->imu().pair_trace(start.generation);
    EXPECT_EQ(frozen.session, done.session);
    EXPECT_TRUE(frozen.flags & tp::NativeImuFlag::Sealed);
    fw.native.bad_trace = true;
    EXPECT_THROW(g->imu().pair_trace(start.generation), tx::ProtocolError);
}

TEST(NativeImuV3, HardwareCaptureIsOptInAndCannotSealOrReuseAnOldGeneration) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = true; fw.native.v3 = true;
    auto g = leader(pty);
    auto start = g->start_native_imu_v3();
    EXPECT_THROW(g->imu().capture_trace(start.generation), tx::ProtocolError);
    fw.native.trace_enabled = true;
    auto live = g->imu().capture_trace(start.generation);
    EXPECT_EQ(live.flags & tp::NativeImuFlag::Sealed, 0);
    auto done = g->finish_native_imu();
    auto frozen = g->imu().capture_trace(start.generation);
    EXPECT_EQ(frozen.session, done.session);
    EXPECT_EQ(frozen.paired, done.valid_records);
    EXPECT_TRUE(frozen.flags & tp::NativeImuFlag::Sealed);
    EXPECT_THROW(g->imu().capture_trace(0), tx::ProtocolError);
    EXPECT_THROW(g->imu().capture_trace(start.generation + 1), tx::ProtocolError);
    fw.native.bad_trace = true;
    EXPECT_THROW(g->imu().capture_trace(start.generation), tx::ProtocolError);
}

TEST(NativeImuV3, TraceIsOptionalAndGenerationBound) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = true; fw.native.v3 = true;
    auto g = leader(pty);
    EXPECT_THROW(g->imu().native_trace(0), tx::ProtocolError);
    fw.native.trace_enabled = true;
    EXPECT_EQ(g->imu().native_trace(0).role, 1);
    auto start = g->start_native_imu_v3();
    auto done = g->finish_native_imu();
    auto diag = g->imu().native_trace(start.generation);
    EXPECT_EQ(diag.session, done.session);
    // DRDY events count raw FIFO records plus warmup, not emitted grid frames.
    EXPECT_EQ(diag.drdy_events, done.valid_records + done.warmup);
    EXPECT_EQ(diag.drdy_events, fw.native.raw_count());
    EXPECT_THROW(g->imu().native_trace(start.generation + 1), tx::ProtocolError);
    fw.native.bad_trace = true;
    EXPECT_THROW(g->imu().native_trace(start.generation), tx::ProtocolError);
}

TEST(NativeImuV3, LeaderPrefersCountsAndPreservesGenericCallbacks) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = true; fw.native.v3 = true;
    std::atomic<unsigned> rows{0}, full{0};
    auto g = leader(pty);
    EXPECT_EQ(g->imu().read_once_v3().gyro_raw[0], -8192);
    auto a = g->imu().on_data([&](const tx::ImuSample& s) {
        if (s.gyro_radps[2] > 17.f && s.raw.gyro_z == 32767) ++rows;
    });
    auto b = g->imu().on_data_v3([&](const tx::ImuSampleV3& s) {
        if (s.gyro_fs == 3 && s.gyro_raw[2] == 16384 && !s.saturation_mask) ++full;
    });
    g->start_native_imu();
    EXPECT_EQ(fw.stream_source_mask(), tp::StreamSrc::ImuV3 | tp::StreamSrc::Encoder);
    auto done = g->finish_native_imu();
    EXPECT_GT(done.published, 0u);
    EXPECT_EQ(done.published, full.load());
    EXPECT_EQ(done.published, rows.load());
    g->imu().off(a); g->imu().off(b);
    g->start_native_imu_v3();
    EXPECT_GT(g->finish_native_imu().published, 0u);
    EXPECT_EQ(done.published, full.load());
    EXPECT_EQ(done.published, rows.load());
}

TEST(NativeImuV3, FollowerRequiresExchangeV2AndDrainsSixFullRecords) {
    Pty pty; FakeFollower fw(pty); fw.native.enabled = true; fw.native.v3 = true;
    fw.set_imu_v2_supported(true); fw.set_exchange_imu_count(6);
    std::atomic<unsigned> rows{0};
    auto g = open_follower(pty);
    EXPECT_THROW(g->start_native_imu_v3(), tx::ProtocolError);
    fw.exchange_v2 = true;
    g->imu().on_data_v3([&](const tx::ImuSampleV3& s) {
        if (s.accel_raw[2] == 4096 && s.gyro_raw[0] == -8192 && s.timestamp_valid) ++rows;
    });
    g->start_native_imu_v3();
    EXPECT_TRUE(fw.stream_config().source_mask & tp::StreamSrc::ImuV3);
    auto done = g->finish_native_imu();
    EXPECT_GE(rows.load(), 6u);
    EXPECT_EQ(done.published, rows.load());
}

TEST(NativeImuV3, StrictRefusesOldNativeAndAutoFailsClosedOnCorruption) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = true;
    auto g = leader(pty);
    EXPECT_THROW(g->start_native_imu_v3(), tx::ProtocolError);
    fw.native.v3 = true; fw.native.bad_caps = true;
    EXPECT_THROW(g->start_native_imu(), tx::ProtocolError);
    fw.native.bad_caps = false; fw.native.bad_fs = true;
    EXPECT_THROW(g->start_native_imu(), tx::ProtocolError);
    EXPECT_FALSE(g->is_exchanging());
}

TEST(NativeImuV3, ScaleChangeWithinIntervalRejectsSeal) {
    Pty pty; FakeFollower fw(pty); fw.native.enabled = true; fw.native.v3 = true;
    fw.set_imu_v2_supported(true); fw.exchange_v2 = true;
    std::atomic<bool> changed{false};
    auto g = open_follower(pty);
    g->imu().on_data_v3([&](const tx::ImuSampleV3& s) { changed = s.gyro_fs == 2; });
    g->start_native_imu();
    fw.native.change_fs = true;
    ASSERT_TRUE(wait_for([&] { return changed.load(); }, std::chrono::milliseconds(500)));
    EXPECT_THROW(g->finish_native_imu(), tx::ProtocolError);
    EXPECT_FALSE(g->is_exchanging());
}

TEST(NativeImuV3, MagneticHistoryChecksCursorSessionTimeAndSeal) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = fw.native.v3 = true;
    auto g = leader(pty);
    EXPECT_FALSE(g->imu().supports_mag_history());
    fw.native.mag_enabled = true;
    ASSERT_TRUE(g->imu().supports_mag_history());
    auto start = g->start_native_imu_v3();
    auto read = [&](uint32_t cursor) {
        return g->imu().read_mag_batch(start.generation, start.session, cursor);
    };
    auto page = read(0);
    ASSERT_EQ(page.samples.size(), 24u);
    EXPECT_FALSE(page.sealed);
    EXPECT_EQ(page.dropped, 44u);
    EXPECT_EQ(page.samples.front().index, 44u);
    EXPECT_EQ(page.samples.back().time_us, 680000u);
    EXPECT_EQ(page.next_cursor(), 68u);
    EXPECT_TRUE(page.fresh());
    EXPECT_FALSE(page.fresh(99));
    EXPECT_FLOAT_EQ(page.samples[0].uT[1], -4800.0f);
    EXPECT_EQ(read(44).samples.front().time_us, page.samples[0].time_us);
    EXPECT_EQ(read(page.next_cursor()).dropped, 0u);
    for (int i = 1; i <= 6; ++i) {
        fw.native.corrupt_mag = i;
        EXPECT_THROW(read(44), tx::ProtocolError) << i;
    }
    for (int scenario : {12, 13, 14}) {
        fw.native.corrupt_mag = scenario;
        auto fault = read(44);
        EXPECT_TRUE(fault.fault);
        EXPECT_EQ(fault.fault_flags, 4 * (scenario - 11));
    }
    fw.native.corrupt_mag = 0;
    g->finish_native_imu();
    EXPECT_TRUE(read(299).sealed);
    EXPECT_TRUE(read(300).samples.empty());
    EXPECT_THROW(g->imu().read_mag_batch(0, start.session), tx::ProtocolError);
    EXPECT_THROW(g->imu().read_mag_batch(start.generation, 0), tx::ProtocolError);
}

TEST(NativeImuV3, FollowerMagneticHistoryWithExchange) {
    Pty pty; FakeFollower fw(pty);
    fw.native.enabled = fw.native.v3 = fw.native.mag_enabled = true;
    fw.set_imu_v2_supported(true); fw.exchange_v2 = true;
    auto g = open_follower(pty);
    auto start = g->start_native_imu_v3();
    const auto page = g->imu().read_mag_batch(start.generation, start.session, 299);
    ASSERT_EQ(page.samples.size(), 1u);
    EXPECT_EQ(page.samples[0].raw[0], 32000);
    EXPECT_EQ(page.next_cursor(), page.published);
    EXPECT_GT(g->finish_native_imu().published, 0u);
}

TEST(NativeImuV3, OnlyPreCaptureFramesAreExcludedFromContinuityChecks) {
    for (bool stale : {true, false}) {
        Pty pty;
        FakeLeader fw(pty);
        fw.native.enabled = fw.native.v3 = true;
        auto g = leader(pty);
        tx::bus::Frame frame{};
        frame.cmd = tp::Cmd::GetImuV3;
        // A previous generation can still have frames waiting for dispatch.
        // The same malformed frame received during this generation must fail.
        frame.receive_time = std::chrono::steady_clock::now() - std::chrono::seconds(1);
        g->start_native_imu_v3();
        if (!stale) frame.receive_time = std::chrono::steady_clock::now();
        auto dispatched = std::make_shared<std::atomic<bool>>(false);
        auto id = g->transport().subscribe(frame.cmd, [dispatched](const tx::bus::Frame& f) {
            if (f.payload.empty()) dispatched->store(true);
        });
        g->transport().inject_data(frame);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while (!dispatched->load() && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        g->transport().unsubscribe(id);
        ASSERT_TRUE(dispatched->load());
        if (stale) {
            EXPECT_GT(g->finish_native_imu().published, 0u);
        } else {
            EXPECT_THROW(g->finish_native_imu(), tx::ProtocolError);
        }
    }
}

TEST(NativeImuV3, LostFirstBatchIsRejectedOrRecoveredWithSameSequence) {
    for (bool replay : {false, true}) {
        Pty pty;
        FakeLeader fw(pty);
        fw.native.enabled = fw.native.v3 = fw.native.profiles = true;
        fw.lose_first_batch = true;
        tx::LeaderGripper::Config cfg;
        cfg.mcu_device = pty.slave_path();
        cfg.max_retries = 0;
        cfg.retry_leader_exchange = replay;
        tx::LeaderGripper g(cfg);
        const tx::ImuProfile p{2,250,6,6};
        if (!replay) {
            EXPECT_THROW(g.start_fast_poll_imu_v3(p), tx::ProtocolError);
            EXPECT_FALSE(g.is_exchanging());
            EXPECT_EQ(fw.replays(), 0u);
        } else {
            const auto start = g.start_fast_poll_imu_v3(p);
            EXPECT_EQ(start.first_seq, 0u);
            const auto end = g.finish_native_imu();
            EXPECT_GT(end.valid_records, 0u);
            EXPECT_EQ(end.valid_records, end.published);
            EXPECT_GE(fw.replays(), 1u);
        }
        EXPECT_GE(g.transport().stats().ack_timeouts, 1u);
    }
}

TEST(NativeImuV3, FastPollIsLeaderImuOnlyStrictAndDoesNotChangeNormalStart) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = fw.native.v3 = true;
    auto g = leader(pty);
    const tx::ImuProfile p{2,250,6,6};
    EXPECT_THROW(g->start_fast_poll_imu_v3(p), tx::ProtocolError);
    fw.native.profiles = true;
    const auto s = g->start_fast_poll_imu_v3(p);
    EXPECT_EQ(s.divisor, 1);
    EXPECT_EQ(fw.stream_source_mask(), tp::StreamSrc::ImuV3);
    EXPECT_EQ(g->imu().read_config(s.generation).profile.gyro_dps, 250u);
    fw.native.fault = true;
    EXPECT_THROW(g->finish_native_imu(), tx::ProtocolError);
    EXPECT_FALSE(g->is_exchanging());
    fw.native.fault = false;
    g->start_configured_imu_v3(p, 5);
    EXPECT_EQ(fw.stream_source_mask(), tp::StreamSrc::ImuV3 | tp::StreamSrc::Encoder);
    EXPECT_GT(g->finish_native_imu().published, 0u);
}

TEST(NativeImuV3, ConfiguredLeaderFullMagAndRestore) {
    Pty pty; FakeLeader fw(pty); fw.native.enabled = fw.native.v3 = true;
    auto g = leader(pty);
    const tx::ImuProfile p{16, 500, 2, 3};
    EXPECT_FALSE(g->imu().supports_profile());
    EXPECT_THROW(g->start_configured_imu_v3(p), tx::ProtocolError);
    EXPECT_EQ(fw.stream_start_attempts(), 0u);
    fw.native.profiles = true;
    std::atomic<bool> scaled{false};
    auto sub = g->imu().on_data_v3([&](const tx::ImuSampleV3& row) {
        if (row.accel_fs == 3 && row.gyro_fs == 1 && row.accel_mps2[2] > 19.6f &&
            row.gyro_radps[2] > 4.36f && row.gyro_radps[2] < 4.37f) scaled = true;
    });
    auto s = g->start_configured_imu_v3(p);
    auto r = g->imu().read_config(s.generation);
    EXPECT_TRUE(scaled.load());
    EXPECT_EQ(r.profile.accel_g,16u);
    EXPECT_EQ(r.profile.gyro_dps,500u);
    EXPECT_EQ(r.saturation_mask, 0);
    fw.native.saturation = 0x21;
    EXPECT_EQ(g->imu().read_config(s.generation).saturation_mask, 0x21);
    fw.native.saturation = 0x40;
    EXPECT_THROW(g->imu().read_config(s.generation), tx::ProtocolError);
    fw.native.saturation = 0;
    EXPECT_EQ(r.mag_raw[1],-32000);
    EXPECT_FLOAT_EQ(r.mag_uT[0],4800.f);
    EXPECT_FLOAT_EQ(r.mag_uT[1],-4800.f);
    EXPECT_TRUE(r.mag_valid());
    EXPECT_TRUE(r.mag_fresh());
    r.sample_us += 30001;
    EXPECT_TRUE(r.mag_valid());
    EXPECT_FALSE(r.mag_fresh());
    fw.native.overflow = true;
    EXPECT_FALSE(g->imu().read_config(s.generation).mag_valid());
    fw.native.overflow = false;
    g->finish_native_imu();
    EXPECT_THROW(g->imu().read_config(s.generation+1), tx::ProtocolError);
    fw.native.bad_mag_time = true;
    EXPECT_THROW(g->imu().read_config(s.generation), tx::ProtocolError);
    fw.native.bad_mag_time = false;
    auto original = g->start_native_imu_v3();
    auto defaults = g->imu().read_config(original.generation);
    EXPECT_EQ(defaults.profile.accel_g, 8u);
    EXPECT_EQ(defaults.profile.gyro_dps, 2000u);
    g->finish_native_imu();
    g->imu().off(sub);
}

TEST(NativeImuV3, ConfiguredFollowerRejectsInvalidOrWrongFilter) {
    Pty pty; FakeFollower fw(pty); fw.native.enabled = fw.native.v3 = true;
    fw.native.profiles = true; fw.exchange_v2 = true;
    fw.set_imu_v2_supported(true); fw.set_exchange_imu_count(3);
    auto g = open_follower(pty);
    EXPECT_THROW(g->start_configured_imu_v3({3,500}), tx::IoError);
    EXPECT_THROW(g->start_configured_imu_v3({2,500,7,0},5), tx::IoError);
    const tx::ImuProfile p{4,250,-1,4};
    fw.native.bad_filter = true;
    EXPECT_THROW(g->start_configured_imu_v3(p,5), tx::ProtocolError);
    EXPECT_FALSE(g->is_exchanging());
    fw.native.bad_filter = false;
    auto s = g->start_configured_imu_v3(p,5);
    auto r = g->imu().read_config(s.generation);
    EXPECT_EQ(r.profile.accel_dlpf,3);
    EXPECT_EQ(r.profile.gyro_dlpf,4);
    EXPECT_EQ(r.profile.gyro_dps,250u);
    EXPECT_THROW(g->start_configured_imu_v3(p), tx::IoError);
    EXPECT_TRUE(g->finish_native_imu().published);
}

namespace {
template<class Gripper>
void check_v3_masks(Gripper& g, FakeNativeImu& fw, bool chip_mask) {
    // Same endpoints on both X axes. Only the chip knows if -32767 was
    // negated (no saturation) or a real rail was hit.
    const unsigned expected = chip_mask ? 0 : 9;
    fw.x_at_max = true;
    EXPECT_EQ(g.imu().read_once_v3().saturation_mask, expected);
    fw.v3_mask = 8;
    EXPECT_EQ(g.imu().read_once_v3().saturation_mask, 8);
    fw.v3_mask = 0;
    std::atomic<unsigned> matching{0};
    auto id = g.imu().on_data_v3([&](const tx::ImuSampleV3& row) {
        if (row.accel_raw[0] == INT16_MAX && row.gyro_raw[0] == INT16_MAX &&
            row.saturation_mask == expected) ++matching;
    });
    g.start_native_imu_v3();
    const auto done = g.finish_native_imu();
    g.imu().off(id);
    EXPECT_GT(done.published, 0u);
    EXPECT_EQ(done.published, matching.load());
    EXPECT_EQ(fw.capability_reads.load(), 1u);
}
}  // namespace

TEST(NativeImuV3, LeaderNegotiatesChipMaskBeforeFirstReadAndStream) {
    for (const auto& [build, mask] : {std::pair<uint8_t, bool>{0, false}, {1, false},
                                      {2, true}, {2, false}, {99, true}}) {
        SCOPED_TRACE(int(build));
        Pty pty;
        FakeLeader fw(pty, {1, 3, 5, build});
        fw.native.enabled = fw.native.v3 = true;
        fw.imu_features = mask ? 0xf7f : 0x37f;
        auto g = leader(pty);
        check_v3_masks(*g, fw.native, mask);
    }
}

TEST(NativeImuV3, FollowerSharesChipMaskProbeWithStopDiagnostics) {
    for (const auto& [build, mask] : {std::pair<uint8_t, bool>{0, false}, {2, true}, {2, false}}) {
        SCOPED_TRACE(int(build));
        Pty pty;
        FakeFollower fw(pty, 1, 3, 5, build);
        fw.native.enabled = fw.native.v3 = fw.exchange_v2 = true;
        fw.set_imu_v2_supported(true);
        fw.set_exchange_imu_count(6);
        if (build) fw.imu_features = mask ? 0xf7f : 0x1b7f;
        auto g = open_follower(pty);
        check_v3_masks(*g, fw.native, mask);
        g->motor().disable();
        EXPECT_EQ(fw.diag_reads.load() > 0, build && !mask);
    }
}

TEST(NativeImuV3, LegacyOrUnsupportedDescriptorKeepsEndpointDetection) {
    // InvalidCmd for the whole command on this leader.
    {
        Pty pty;
        FakeLeader fw(pty, {1, 3, 4, 13});
        fw.native.enabled = fw.native.v3 = fw.native.x_at_max = true;
        auto g = leader(pty);
        EXPECT_EQ(g->imu().read_once_v3().saturation_mask, 9);
    }
    // 1.3.3 skips the probe. This 1.3.4.13 follower NACKs with InvalidParam.
    for (auto v : {tp::FirmwareVersion{1, 3, 3, 0}, tp::FirmwareVersion{1, 3, 4, 13}}) {
        Pty pty;
        FakeFollower fw(pty, v.major, v.minor, v.patch, v.build);
        fw.set_imu_v2_supported(true);
        fw.native.v3 = fw.native.x_at_max = true;
        auto g = open_follower(pty);
        EXPECT_EQ(g->imu().read_once_v3().saturation_mask, 9);
    }
}

TEST(NativeImuV3, LeaderRejectsMalformedMaskCapabilities) {
    Pty pty;
    FakeLeader fw(pty, {1, 3, 5, 2});
    fw.imu_features = 1u << 10; // required base features missing
    EXPECT_THROW(leader(pty), tx::ProtocolError);
}

TEST(NativeImuV3, ChipMaskDisambiguatesNegatedX) {
    uint8_t bytes[58]{};
    bytes[36] = 1;
    bytes[44] = bytes[50] = 0xff;
    bytes[45] = bytes[51] = 0x7f;
    EXPECT_EQ(tx::IMU::decode_v3(bytes, 58).saturation_mask, 9);
    EXPECT_EQ(tx::IMU::decode_v3(bytes, 58, true).saturation_mask, 0);
    bytes[5] = 8;
    EXPECT_EQ(tx::IMU::decode_v3(bytes, 58, true).saturation_mask, 8);
    tx::ImuPaired pair{};
    pair.version = pair.value.session = pair.value.timestamp = 1;
    pair.value.valid = 3;
    pair.reason = tx::ImuReason::NoModel;
    pair.raw[0] = pair.raw[3] = INT16_MAX;
    auto decode = [&] {
        const auto* p = reinterpret_cast<const uint8_t*>(&pair);
        return tx::IMU::decode_paired(std::vector<uint8_t>(p, p + sizeof(pair)));
    };
    EXPECT_EQ(decode().value.saturation, 0);
    pair.value.saturation = 8;
    EXPECT_EQ(decode().value.saturation, 8);
    pair.raw[1] = INT16_MAX;
    EXPECT_THROW(decode(), tx::ProtocolError);
    pair.raw[1] = pair.raw[3] = 0;
    EXPECT_THROW(decode(), tx::ProtocolError);
}

TEST(NativeImuV3, ChipMaskPreservesAllSixFlagsAndExcludesReservedBits) {
    uint8_t bytes[58]{};
    bytes[36] = 1;
    for (unsigned axis = 0; axis < 6; ++axis) {
        bytes[44 + 2*axis] = 0;
        bytes[45 + 2*axis] = 0x80;
    }
    EXPECT_EQ(tx::IMU::decode_v3(bytes, 58).saturation_mask, 0x3f);
    for (unsigned mask = 0; mask < 64; ++mask) {
        bytes[5] = uint8_t(0xc0 | mask);
        EXPECT_EQ(tx::IMU::decode_v3(bytes, 58, true).saturation_mask, mask);
    }
}

TEST(NativeImuV3, FullScaleCodesRailsAndInvalidLengths) {
    FakeNativeImu fw;
    uint8_t prefix[44]{}; prefix[36] = 1;
    auto bytes = fw.extended(prefix);
    auto full = tx::IMU::decode_v3(bytes.data(), bytes.size());
    EXPECT_NEAR(full.accel_mps2[2], 9.80665, 0.00001);
    EXPECT_NEAR(full.gyro_radps[2], 17.45329252, 0.00001);
    EXPECT_NEAR(full.gyro_radps[0], -8.72664626, 0.00001);
    EXPECT_EQ(full.saturation_mask, 0u);
    bytes[45] = 0x80; bytes[54] = 255; bytes[55] = 127;
    for (unsigned fs = 0; fs < 4; ++fs) {
        bytes[56] = bytes[57] = uint8_t(fs);
        full = tx::IMU::decode_v3(bytes.data(), 58);
        EXPECT_EQ(full.saturation_mask, 0x21);
        EXPECT_NEAR(full.accel_mps2[0], -9.80665 * (2 << fs), 0.00002);
        EXPECT_NEAR(full.gyro_radps[0], -1.09083078 * (1 << fs), 0.00001);
    }
    EXPECT_THROW(tx::IMU::decode_v3(bytes.data(), 44), tx::ProtocolError);
    bytes[56] = 4;
    EXPECT_THROW(tx::IMU::decode(bytes.data(), 58), tx::ProtocolError);
}

TEST(NineAxis, IndependentPagesNoCacheDuplicatesAndSealedTail) {
    Pty pty; FakeLeader fw(pty);
    fw.native.enabled = fw.native.v3 = fw.native.mag_enabled = true;
    fw.native.mag_follow_imu = true;
    fw.set_sample_period_ms(4);
    auto g = leader(pty);
    tx::NineAxisReader stream(*g);
    unsigned ag = 0, mag = 0;
    auto on_imu = [&](const tx::ImuSampleV3& s) {
        EXPECT_EQ(s.boot_session_id, stream.start().session);
        EXPECT_EQ(s.gyro_raw[0], -8192);
        ++ag;
    };
    auto on_mag = [&](const tx::MagSample& m) {
        EXPECT_EQ(m.index, mag++);
        EXPECT_EQ(m.time_us, stream.start().first_us + m.index * 10000ULL);
        EXPECT_FLOAT_EQ(m.uT[1], -4800.0f);
    };
    auto wait_for = [&](unsigned count) {
        for (int i = 0; i < 1000 && fw.imu_seq_produced() < count; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        ASSERT_GE(fw.imu_seq_produced(), count);
    };
    wait_for(51);
    stream.poll().dispatch(on_imu, on_mag);
    EXPECT_GE(ag, 50u);
    EXPECT_GE(mag, 4u);
    EXPECT_LT(mag, ag);
    stream.poll().dispatch(on_imu, on_mag);
    const auto before = mag;
    const auto imu_before = fw.imu_seq_produced();
    wait_for(imu_before + 64);
    stream.finish().dispatch(on_imu, on_mag);
    EXPECT_GT(mag, before);
    EXPECT_LT(mag, ag);
    EXPECT_EQ(ag, stream.status().published);
    EXPECT_FALSE(g->is_exchanging());
    EXPECT_THROW(stream.poll(), tx::ProtocolError);
}

TEST(NineAxis, RejectsMissingHistoryReaderOverrunAndDirtyPages) {
    Pty pty; FakeLeader fw(pty);
    fw.native.enabled = fw.native.v3 = true;
    auto g = leader(pty);
    EXPECT_THROW(tx::NineAxisReader{*g}, tx::ProtocolError);
    EXPECT_FALSE(g->is_exchanging());
    fw.native.mag_enabled = true;
    for (int fault : {0, 1, 4, 5, 7, 8, 9}) {
        fw.native.magnetic_count = fault ? 20 : 300;
        fw.native.corrupt_mag = fault;
        tx::NineAxisReader stream(*g);
        EXPECT_THROW(stream.poll(), tx::ProtocolError);
        EXPECT_FALSE(g->is_exchanging());
    }
    fw.native.corrupt_mag = 0;
    g->start_native_imu_v3();
    EXPECT_THROW(tx::NineAxisReader{*g}, tx::ProtocolError);
    EXPECT_GT(g->finish_native_imu().published, 0u);
}

TEST(NineAxis, FrozenMagneticClockAndBadTailFailForBothRoles) {
    auto verify = [](auto& g, auto& fw) {
        fw.native.mag_follow_imu = true;
        fw.native.corrupt_mag = 10;
        {
            tx::NineAxisReader stream(g);
            std::this_thread::sleep_for(std::chrono::milliseconds(120));
            EXPECT_THROW(stream.finish(), tx::ProtocolError);
        }
        EXPECT_FALSE(g.is_exchanging());
        fw.native.corrupt_mag = 11;
        tx::NineAxisReader stream(g);
        EXPECT_THROW(stream.finish(), tx::ProtocolError);
        EXPECT_FALSE(g.is_exchanging());
    };
    {
        Pty pty; FakeLeader fw(pty);
        fw.native.enabled = fw.native.v3 = fw.native.mag_enabled = true;
        auto g = leader(pty);
        verify(*g, fw);
    }
    {
        Pty pty; FakeFollower fw(pty);
        fw.native.enabled = fw.native.v3 = fw.native.mag_enabled = true;
        fw.set_imu_v2_supported(true); fw.exchange_v2 = true;
        auto g = open_follower(pty);
        verify(*g, fw);
    }
}

TEST(NineAxis, FollowerAndAbandonedReaderReleaseOwnership) {
    Pty pty; FakeFollower fw(pty);
    fw.native.enabled = fw.native.v3 = fw.native.mag_enabled = true;
    fw.set_imu_v2_supported(true); fw.exchange_v2 = true;
    fw.native.mag_follow_imu = true;
    auto g = open_follower(pty);
    { tx::NineAxisReader abandoned(*g); }
    EXPECT_FALSE(g->is_exchanging());
    tx::NineAxisReader stream(*g);
    auto rows = stream.finish();
    EXPECT_GT(rows.magnetic.size(), 0u);
    EXPECT_LE(rows.magnetic.size(), rows.imu.size());
    EXPECT_GT(rows.imu.size(), 0u);
    EXPECT_EQ(rows.imu.size(), stream.status().published);
}

TEST(ImuEvidence, OldLeaderLacksCapabilitiesButStaysUsable) {
    Pty pty;
    FakeLeader fw(pty);
    auto g = leader(pty);
    EXPECT_FALSE(g->imu().capabilities());
    EXPECT_FALSE(g->imu().read_mount());
    EXPECT_THROW(g->imu().read_paired(), tx::NackError);
    EXPECT_FALSE(g->imu().capabilities());
}

TEST(ImuEvidence, DecodeMountChecksSchemaAndQuaternion) {
    tx::ImuMount m{};
    m.schema = 2; m.role = 1; m.side = 1; m.axes = 1; m.source = 1;
    m.model_version[0] = 0; m.model_version[1] = 4; m.model_version[2] = 2;
    m.t_imu_optical_m[0] = -0.02145f;
    m.t_imu_optical_m[1] = -0.02990f;
    m.t_imu_optical_m[2] = 0.04420f;
    m.q_imu_from_optical[0] = 0.0f;
    m.q_imu_from_optical[1] = 0.0f;
    m.q_imu_from_optical[2] = -0.70710678f;
    m.q_imu_from_optical[3] = 0.70710678f;
    auto message = [&]() {
        auto raw = reinterpret_cast<const uint8_t*>(&m);
        return std::vector<uint8_t>(raw, raw + sizeof(m));
    };
    auto got = tx::IMU::decode_mount(message());
    EXPECT_EQ(got.schema, 2u);
    EXPECT_EQ(got.side, 1u);
    EXPECT_FLOAT_EQ(got.t_imu_optical_m[1], -0.02990f);
    EXPECT_FLOAT_EQ(got.q_imu_from_optical[2], -0.70710678f);

    m.schema = 1;
    EXPECT_THROW(tx::IMU::decode_mount(message()), tx::ProtocolError);
    m.schema = 2; m.role = 0;
    EXPECT_THROW(tx::IMU::decode_mount(message()), tx::ProtocolError);
    m.role = 1; m.axes = 0;
    EXPECT_THROW(tx::IMU::decode_mount(message()), tx::ProtocolError);
    m.axes = 1; m.q_imu_from_optical[3] = 2.0f;
    EXPECT_THROW(tx::IMU::decode_mount(message()), tx::ProtocolError);
}

TEST(ImuEvidence, RejectMalformedRuntimeDescriptors) {
    tx::ImuCapabilities c{};
    c.version = c.role = c.capture = 1;
    c.features = 127;
    c.frame_bytes = 58;
    c.divisors = 11;
    c.max_batch = 8;
    c.base_hz = 1125;
    c.mag_hz = 100;
    c.accel_mask = c.gyro_mask = 15;
    for (unsigned d = 0; d < 11; ++d) c.accel_dlpf[d] = c.gyro_dlpf[d] = 64;
    auto message = [&]() {
        auto raw = reinterpret_cast<const uint8_t*>(&c);
        return std::vector<uint8_t>(raw, raw + sizeof(c));
    };
    EXPECT_EQ(tx::IMU::decode_capabilities(message()).divisors, 11);
    c.gyro_dlpf[10] = 128;
    EXPECT_THROW(tx::IMU::decode_capabilities(message()), tx::ProtocolError);
    EXPECT_THROW(tx::IMU::decode_paired(message()), tx::ProtocolError);
}
