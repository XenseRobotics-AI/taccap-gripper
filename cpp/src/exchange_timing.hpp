// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once

#include <taccap/exchange_diagnostics.hpp>
#include <algorithm>
#include <chrono>
#include <mutex>

namespace xense::taccap::detail {

using ExchangeClock = std::chrono::steady_clock;

// Keep the original grid when on time. If a transaction already consumed
// the period, run ONE fresh turn immediately, never replay missed ticks.
// Errors back off, so a disconnected device cannot create a tight loop.
inline auto next_exchange_tick(ExchangeClock::time_point tick, std::chrono::microseconds period,
                               ExchangeClock::time_point now, bool ok) {
    return ok ? std::max(tick + period, now) : now + period;
}

class ExchangeTiming {
    using Time = ExchangeClock::time_point;
    using Us = std::chrono::microseconds;
    std::array<uint64_t, 1024> rtt_{};
    Time first_{}, last_{};
    static uint64_t us(Time a, Time b) {
        return a > b ? std::chrono::duration_cast<Us>(a - b).count() : 0;
    }
public:
    ExchangeDiagnostics data{};

    // Caller holds the exchange mutex. Only count valid telemetry, not
    // target-only traffic or NACKs, towards the effective throughput.
    void record(Time tick, Time start, Time end, Us period, bool extra, bool ok,
                uint64_t rtt, unsigned count, uint16_t pending) {
        if (extra) ++data.continuation_exchanges;
        else {
            data.max_start_late_us = std::max(data.max_start_late_us, us(start, tick));
            if (end >= tick + period) ++data.overruns;
        }
        if (!ok) return;
        if (!data.completed) first_ = end;
        else data.max_interval_us = std::max(data.max_interval_us, us(end, last_));
        last_ = end;
        rtt_[data.completed++ % rtt_.size()] = rtt;
        data.max_rtt_us = std::max(data.max_rtt_us, rtt);
        data.pending = pending;
        data.max_pending = std::max(data.max_pending, pending);
        if (count < data.imu_per_reply.size()) ++data.imu_per_reply[count];
    }

    ExchangeDiagnostics snapshot(std::mutex& mutex) const {
        // Copy the bounded window under the mutex and sort off the worker.
        std::unique_lock<std::mutex> lock(mutex);
        auto result = data;
        auto values = rtt_;
        const auto elapsed = us(last_, first_);
        lock.unlock();
        if (elapsed) result.telemetry_hz = (result.completed - 1) * 1e6 / elapsed;
        const auto n = std::min<uint64_t>(result.completed, values.size());
        if (n) {
            std::sort(values.begin(), values.begin() + n);
            auto quantile = [&](unsigned p) { return values[(p * n - 1) / 100]; };
            result.rtt_p50_us = quantile(50);
            result.rtt_p95_us = quantile(95);
            result.rtt_p99_us = quantile(99);
        }
        return result;
    }
};
}  // namespace xense::taccap::detail
