// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once

#include <taccap/components/imu.hpp>
#include <taccap/error.hpp>
#include <chrono>
#include <optional>
#include <utility>

namespace xense::taccap {

// Independent timelines, ordered within each sensor. Dispatch on the calling
// thread only. The V3 compatibility magnetic field can repeat and is never
// used to construct a magnetic event.
struct NineAxisBatch {
    std::vector<ImuSampleV3> imu;
    std::vector<MagSample> magnetic;

    template<class ImuCallback, class MagCallback>
    void dispatch(ImuCallback&& on_imu, MagCallback&& on_mag) const {
        for (const auto& row : imu) on_imu(row);
        for (const auto& row : magnetic) on_mag(row);
    }
};

// One owner on an application thread. Keep the gripper open until finish().
// Poll frequently for low A/G latency. Magnetic IPC has a separate budget.
// Call finish() explicitly to receive and validate both tails.
class NineAxisReader {
    using Status = protocol::NativeImuStatus;
    using Clock = std::chrono::steady_clock;
    struct Inbox {
        std::mutex mutex;
        std::vector<ImuSampleV3> rows;
        bool lost = false;
    };

public:
    template<class Gripper>
    explicit NineAxisReader(Gripper& g, unsigned divisor = 1,
                            std::optional<ImuProfile> profile = std::nullopt,
                            unsigned companion_hz = 100, unsigned mag_period_ms = 100)
        : imu_(g.imu()), period_(mag_period_ms),
          seal_([&g] { return g.finish_native_imu(3000); }) {
        if (mag_period_ms < 10 || mag_period_ms > 200)
            throw ProtocolError("Magnetic page period must be 10..200 ms");
        if (g.is_streaming() || g.is_exchanging())
            throw ProtocolError("Stop the existing stream before nine-axis acquisition");
        if (!imu_.supports_mag_history())
            throw ProtocolError("Independent 0x6A magnetic history required");
        sub_ = imu_.on_data_v3([box = inbox_](const ImuSampleV3& s) {
            std::lock_guard<std::mutex> lock(box->mutex);
            if (box->rows.size() >= 4096) box->lost = true;
            else box->rows.push_back(s);
        });
        try {
            start_ = profile ? g.start_configured_imu_v3(*profile, divisor, companion_hz)
                             : g.start_native_imu_v3(divisor, companion_hz);
            status_ = start_;
            active_ = true;
        } catch (...) {
            imu_.off(sub_);
            throw;
        }
    }

    NineAxisReader(const NineAxisReader&) = delete;
    NineAxisReader& operator=(const NineAxisReader&) = delete;
    ~NineAxisReader() { close(); }

    Status start() const { return start_; }
    Status status() const { return status_; }
    NineAxisBatch poll() { return collect(false); }
    NineAxisBatch finish() { return collect(true); }

    // Abort discards buffered data. Destruction cannot certify a recording.
    void close() noexcept {
        if (!active_) return;
        active_ = false;
        try { seal_(); } catch (...) {}
        try { imu_.off(sub_); } catch (...) {}
    }

private:
    NineAxisBatch collect(bool final) {
        if (!active_) throw ProtocolError("Closed nine-axis stream");
        try {
            if (final) {
                // finish_native_imu also tears down the exchange on failure.
                active_ = false;
                try { status_ = seal_(); }
                catch (...) { imu_.off(sub_); throw; }
                imu_.off(sub_);
                if (status_.session != start_.session || status_.generation != start_.generation ||
                    status_.divisor != start_.divisor)
                    throw ProtocolError("Nine-axis stream identity changed");
            }
            NineAxisBatch out;
            const auto now = Clock::now();
            if (final || now >= next_) {
                read_pages(out, final);
                next_ = now + period_;
            }
            {
                std::lock_guard<std::mutex> lock(inbox_->mutex);
                if (inbox_->lost) throw ProtocolError("Nine-axis callback queue overflow");
                out.imu.swap(inbox_->rows);
            }
            for (const auto& s : out.imu) {
                if (s.boot_session_id != start_.session || !s.timestamp_is_64bit ||
                    !s.timestamp_valid || s.timestamp_discontinuity || (s.valid_flag & 3) != 3 ||
                    s.mcu_timestamp_us <= last_imu_ ||
                    (!received_ && s.mcu_timestamp_us != start_.first_us) ||
                    s.seq != static_cast<uint16_t>(start_.first_seq + received_))
                    throw ProtocolError("Discontinuous V3 callback");
                ++received_;
                last_imu_ = s.mcu_timestamp_us;
            }
            if (final && (received_ != status_.published || last_imu_ != status_.last_us || !cursor_))
                throw ProtocolError("Incomplete nine-axis tail");
            return out;
        } catch (...) {
            close();
            throw;
        }
    }

    void read_pages(NineAxisBatch& out, bool final) {
        // Bound catch-up to the first observed high-water mark, even if the
        // producer is still active. A sealed producer must not change.
        std::optional<uint32_t> target;
        do {
            auto page = imu_.read_mag_batch(start_.generation, start_.session, cursor_);
            const auto& prev = previous_;
            const bool changed = page.published != prev.published;
            if (page.fault_flags & 4)
                throw ProtocolError(page.fault_flags & 8 ? "Native stream and magnetic history fault"
                                                         : "Native stream fault reported on magnetic page");
            if (page.fault_flags & 8) throw ProtocolError("Magnetic history fault");
            if (page.sealed != final || page.divisor != start_.divisor || page.mode != 8 ||
                page.fault || page.dropped || page.first != cursor_ || page.dor || page.hofl ||
                page.bus_errors || page.incomplete || (page.status & ~1u))
                throw ProtocolError("Magnetic history lost or invalid");
            if (page.published < prev.published || page.poll_us < prev.poll_us ||
                page.latest_us < prev.latest_us || page.observations < prev.observations ||
                page.polls < prev.polls || page.age_count < prev.age_count ||
                page.age_over_20ms < prev.age_over_20ms || page.max_age_us < prev.max_age_us ||
                changed != (page.latest_us != prev.latest_us))
                throw ProtocolError("Magnetic history counters regressed or inconsistent");
            if (final && (page.observations != page.published ||
                          (target && (changed || page.poll_us != prev.poll_us ||
                                      page.polls != prev.polls || page.age_count != prev.age_count ||
                                      page.age_over_20ms != prev.age_over_20ms ||
                                      page.max_age_us != prev.max_age_us))))
                throw ProtocolError("Magnetic seal changed or incomplete");
            if (!target) target = page.published;
            // The magnetic poll timestamp can freeze along with the values.
            // Cross-check it against A/G in the same MCU boot epoch.
            if (page.max_age_us > 30000 || (page.latest_us && !page.fresh()) ||
                (!page.latest_us && page.poll_us > start_.first_us + 30000) ||
                (last_imu_ > page.poll_us && last_imu_ - page.poll_us > 30000) ||
                (final && (page.poll_us < status_.last_us || page.poll_us - status_.last_us > 30000)))
                throw ProtocolError("Stale magnetic observations");
            for (const auto& m : page.samples) {
                if (m.index != cursor_ || m.status != 1 || m.time_us <= last_mag_ ||
                    (!cursor_ && (m.time_us < start_.first_us || m.time_us - start_.first_us > 30000)) ||
                    (cursor_ && m.time_us - last_mag_ > 30000))
                    throw ProtocolError("Discontinuous magnetic observation");
                out.magnetic.push_back(m);
                last_mag_ = m.time_us;
                ++cursor_;
            }
            page.samples.clear();
            previous_ = std::move(page);
        } while (cursor_ < *target);
    }

    IMU& imu_;
    std::chrono::milliseconds period_;
    std::function<Status()> seal_;
    std::shared_ptr<Inbox> inbox_ = std::make_shared<Inbox>();
    IMU::SubId sub_{};
    Clock::time_point next_{};
    Status start_{}, status_{};
    uint64_t received_{}, last_imu_{}, last_mag_{};
    uint32_t cursor_{};
    MagBatch previous_{};
    bool active_ = false;
};

}  // namespace xense::taccap
