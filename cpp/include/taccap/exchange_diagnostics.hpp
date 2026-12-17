// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once

#include <array>
#include <cstdint>

namespace xense::taccap {

// Separate from ExchangeStats so the existing by-value ABI stays intact.
// All counters reset on start. Query before stopping or sealing a stream.
struct ExchangeDiagnostics {
    uint8_t protocol_version = 0;
    uint64_t completed = 0, continuation_exchanges = 0, overruns = 0;
    uint64_t max_start_late_us = 0, max_interval_us = 0;
    double telemetry_hz = 0;  // successful telemetry replies since start
    uint64_t rtt_p50_us = 0, rtt_p95_us = 0, rtt_p99_us = 0, max_rtt_us = 0;
    // 0x5E has 504 bytes for records, each with a 2-byte prefix.
    // Up to 16 legacy (28-byte) or 10 timestamped (44-byte) IMUs fit.
    std::array<uint64_t, 17> imu_per_reply{};  // successful telemetry, 0..16
    uint16_t pending = 0, max_pending = 0;     // post-reply backlog
    // Follower V2 only. Zero on V1 and leader (not reported).
    uint16_t queue_high_water = 0, max_prepare_us = 0;
    uint64_t motor_omitted = 0, motor_alerts = 0;
};
}  // namespace xense::taccap
