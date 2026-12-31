// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0

#include "follower_exchange.hpp"

#include <taccap/error.hpp>

#include <cstring>

namespace xense::taccap::detail {

namespace {

using clock = std::chrono::steady_clock;

// A target submitted when the next telemetry exchange is at most this far away
// waits for it and rides on it, instead of costing a target-only exchange.
// At the high-rate period (2 ms) that is every target: a controller answering
// each status sample used to double the line to 1000 exchanges/s (9s,
// 2026-11-13), for at most ~2 ms of latency saved. At the 100 Hz period a target
// submitted right after a status reply is ~10 ms from the tick and still goes
// out at once, so low-rate latency is unchanged.
constexpr auto kMergeWindow = std::chrono::microseconds(3000);

std::optional<protocol::ExchangeTarget> target_kind(protocol::Cmd cmd) {
    switch (cmd) {
        case protocol::Cmd::MotorPosCtrl:       return protocol::ExchangeTarget::Position;
        case protocol::Cmd::MotorVelCtrl:       return protocol::ExchangeTarget::Velocity;
        case protocol::Cmd::MotorTorqueCtrl:    return protocol::ExchangeTarget::Torque;
        case protocol::Cmd::MotorImpedanceCtrl: return protocol::ExchangeTarget::Impedance;
        default:                                return std::nullopt;
    }
}

std::size_t imu_size(uint8_t cmd) {
    if (cmd == static_cast<uint8_t>(protocol::Cmd::GetImu))   return sizeof(protocol::ImuData);
    if (cmd == static_cast<uint8_t>(protocol::Cmd::GetImuV3)) return sizeof(protocol::ImuDataV3);
    if (cmd == static_cast<uint8_t>(protocol::Cmd::GetImuV2)) return sizeof(protocol::ImuData) + 16;
    return 0;
}

}  // namespace

FollowerExchange::FollowerExchange(bus::Transport& transport,
                                   std::chrono::microseconds period,
                                   std::chrono::milliseconds timeout,
                                   std::chrono::microseconds motor_period, uint8_t version, unsigned low_imu_hz)
    : t_(transport), period_(period), timeout_(timeout), motor_period_(motor_period), version_(version),
      low_imu_hz_(low_imu_hz) {
    timing_.data.protocol_version = version_;
    worker_ = std::thread([this] { run_(); });
}

FollowerExchange::~FollowerExchange() { stop(); }

void FollowerExchange::stop() noexcept {
    {
        std::lock_guard<std::mutex> lk(mu_);
        stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable() && worker_.get_id() != std::this_thread::get_id()) worker_.join();
}

void FollowerExchange::cancel_targets() {
    // The caller owns the motor router. Discard the pending target, fence
    // retries and wait only for an already selected target's wire turn.
    std::lock_guard<std::mutex> lk(mu_);
    ++target_epoch_;
    if (pending_) ++stats_.targets_superseded;
    pending_.reset();
    std::lock_guard<std::mutex> drain(target_tx_);
}

void FollowerExchange::submit(protocol::Cmd cmd, std::vector<uint8_t> payload) {
    const auto kind = target_kind(cmd);
    if (!kind) throw IoError("FollowerExchange: not a motor target command", EINVAL);
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (stop_) return;
        if (pending_) ++stats_.targets_superseded;
        pending_ = Target{*kind, std::move(payload)};
        ++stats_.targets_submitted;
    }
    cv_.notify_all();
}

ExchangeStats FollowerExchange::stats() const {
    std::lock_guard<std::mutex> lk(mu_);
    return stats_;
}

void FollowerExchange::run_() {
    constexpr unsigned max_extra = 2;
    constexpr auto budget = std::chrono::milliseconds(4);
    auto next_tick = clock::now();
    auto burst_start = next_tick;
    unsigned extra = 0;
    std::unique_lock<std::mutex> lk(mu_);
    while (!stop_) {
        // Wake for a target only when the tick is not close; otherwise sleep to
        // the tick and carry it there.
        if (!extra) {
            cv_.wait_until(lk, next_tick, [&] {
                return stop_ || (pending_.has_value() && next_tick - clock::now() > kMergeWindow);
            });
        }
        if (stop_) break;
        const auto now = clock::now();
        if (now >= next_tick) extra = 0;  // a due regular turn always wins
        if (extra && now - burst_start >= budget) { extra = 0; continue; }
        const bool telemetry = extra || now >= next_tick;
        if (telemetry && !extra) burst_start = now;
        const bool omit_motor = telemetry && version_ == protocol::EXCHANGE_VERSION_V2 &&
            (!motor_period_.count() || (next_motor_due_ && now + period_ / 2 < *next_motor_due_));
        std::optional<Target> target = std::move(pending_);
        pending_.reset();
        const auto epoch = target_epoch_;
        std::unique_lock<std::mutex> wire(target_tx_, std::defer_lock);
        if (target) wire.lock();
        lk.unlock();

        protocol::ExchangeRequestHeader head{};
        head.version     = version_;
        head.flags       = telemetry ? protocol::ExchangeFlag::Telemetry : 0;
        if (omit_motor) {
            head.flags |= protocol::ExchangeFlag::OmitMotor;
            head.reserved = alert_token_;
        }
        head.target_kind = static_cast<uint8_t>(target ? target->kind : protocol::ExchangeTarget::None);
        std::vector<uint8_t> req(sizeof(head));
        std::memcpy(req.data(), &head, sizeof(head));
        if (target) req.insert(req.end(), target->payload.begin(), target->payload.end());

        const auto started = clock::now();
        std::optional<bus::AckResponse> ack;
        bool link_down = false, nack = false;
        try {
            // SameSeq: when a reply is lost the retry is byte-identical, so the
            // firmware's command layer replays its cached reply (same telemetry,
            // the target not applied twice) instead of running a new exchange --
            // otherwise the IMU samples that reply carried would be lost.
            ack = t_.send_cmd(protocol::Cmd::SlaveExchange, req, timeout_, bus::RetryMode::SameSeq);
        } catch (const NackError&) {
            nack = true;
        } catch (const TimeoutError&) {
        } catch (const std::exception&) {
            link_down = !t_.is_running();
        }
        if (wire.owns_lock()) wire.unlock();
        const auto rtt_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(clock::now() - started).count());

        Reply reply{};
        if (ack) reply = handle_reply_(*ack, target.has_value(), telemetry, omit_motor, started);

        lk.lock();
        ++stats_.exchanges;
        if (telemetry) ++stats_.telemetry_exchanges;
        if (target) ++stats_.target_exchanges;
        if (ack) {
            stats_.last_rtt_us = rtt_us;
            if (rtt_us > stats_.max_rtt_us) stats_.max_rtt_us = rtt_us;
        } else {
            if (nack) {
                ++stats_.nacks;
                target.reset();  // a rejected request must not be submitted again
            } else {
                ++stats_.timeouts;
            }
            // Not acknowledged: resend unless a newer target replaced it.
            if (target && !pending_ && epoch == target_epoch_) {
                pending_ = std::move(target);
                ++stats_.targets_resent;
            }
        }
        if (link_down) break;
        if (telemetry) {
            const auto done = clock::now();
            timing_.record(next_tick, started, done, period_, extra != 0, reply.ok,
                           rtt_us, reply.count, reply.diag.pending);
            if (!extra || !reply.ok)
                next_tick = next_exchange_tick(next_tick, period_, done, reply.ok);
            // Every continuation reacquires the half-duplex turn and sees
            // the newest target. No change to the nominal motor schedule.
            if (reply.ok && reply.diag.pending && extra < max_extra &&
                done < next_tick && done - burst_start < budget) ++extra;
            else extra = 0;
        }
    }
}

FollowerExchange::Reply FollowerExchange::handle_reply_(const bus::AckResponse& ack,
        bool carried_target, bool telemetry, bool omit_motor, clock::time_point started) {
    const bool v2 = version_ == protocol::EXCHANGE_VERSION_V2;
    const auto cap = v2 ? protocol::EXCHANGE_IMU_MAX_V2 : protocol::EXCHANGE_IMU_MAX;
    Reply result{};
    const auto& d = ack.data;
    protocol::ExchangeResponseHeader h{};
    bool ok = !ack.is_nack && d.size() >= sizeof(h);
    if (ok) {
        std::memcpy(&h, d.data(), sizeof(h));
        ok = h.version == version_ && h.imu_count <= cap && !h.reserved[1];
    }
    std::size_t pos = sizeof(h);
    const bool alert = h.flags & protocol::ExchangeRespFlag::Alert;
    if (ok && v2) {
        ok = d.size() >= pos + sizeof(result.diag);
        if (ok) {
            std::memcpy(&result.diag, d.data() + pos, sizeof(result.diag));
            pos += sizeof(result.diag);
            ok = !(h.flags & ~(protocol::ExchangeRespFlag::Motor | protocol::ExchangeRespFlag::Alert))
                && (alert == (h.reserved[0] != 0))
                && (!alert || (h.flags & protocol::ExchangeRespFlag::Motor))
                && result.diag.high_water <= 512 &&
                result.diag.pending + h.imu_count <= result.diag.high_water &&
                (!result.diag.pending || h.imu_count == cap);
        }
    } else if (h.reserved[0] || (h.flags & ~protocol::ExchangeRespFlag::Motor)) ok = false;
    if (!telemetry && (h.flags || h.imu_count || h.imu_cmd || h.imu_dropped || result.diag.pending))
        ok = false;
    const std::size_t motor = (ok && (h.flags & protocol::ExchangeRespFlag::Motor))
                                  ? protocol::MOTOR_STATUS_V2_SIZE : 0;
    const std::size_t imu = ok ? imu_size(h.imu_cmd) : 0;
    if (ok && !v2 && h.imu_cmd == static_cast<uint8_t>(protocol::Cmd::GetImuV3)) ok = false;
    if (ok && h.imu_count && !imu) ok = false;
    if (ok && d.size() != pos + motor + std::size_t(h.imu_count) * imu) ok = false;

    if (!ok) {
        std::lock_guard<std::mutex> lk(mu_);
        if (ack.is_nack) ++stats_.nacks;
        else ++stats_.malformed;
        return {};
    }
    // V2 schedules by request time, V1 by reply time. A new fault bypasses
    // the normal cadence once; a persistent fault must not clock a controller
    // at the IMU polling rate. Do not postpone the next scheduled status.
    bool deliver_motor = motor != 0;
    const bool new_alert = motor && h.reserved[0] != alert_token_;
    if (motor) alert_token_ = h.reserved[0];
    if (deliver_motor && omit_motor) deliver_motor = new_alert;
    else if (deliver_motor && motor_period_.count() > 0) {
        const auto now = v2 ? started : ack.receive_time;
        if (next_motor_due_ && now + period_ / 2 < *next_motor_due_) {
            deliver_motor = new_alert;
        } else {
            next_motor_due_ = next_motor_due_ ? *next_motor_due_ + motor_period_
                                              : now + motor_period_;
            if (*next_motor_due_ <= now) *next_motor_due_ = now + motor_period_;
        }
    }

    std::vector<bus::Frame> frames;
    {
        auto frame = [&](protocol::Cmd cmd, std::size_t n) {
            bus::Frame f{};
            f.addr = protocol::Address::MCU;
            f.seq = ack.seq;
            f.type = protocol::FrameType::DATA;
            f.cmd = cmd;
            f.payload.assign(d.begin() + static_cast<std::ptrdiff_t>(pos),
                             d.begin() + static_cast<std::ptrdiff_t>(pos + n));
            f.receive_time = ack.receive_time;
            pos += n;
            frames.push_back(std::move(f));
        };
        if (deliver_motor) frame(protocol::Cmd::GetMotorStatus, motor);
        else pos += motor;
        // The 1.3.4.5 follower's polled queue contains every 100 Hz
        // legacy acquisition, even for slower subscriptions. Dispatch
        // by sample phase, never by host arrival time. Preserve raw sequence,
        // wire counters and all native samples.
        for (unsigned i = 0; i < h.imu_count; ++i) {
            if (low_imu_hz_) {
                low_imu_phase_ += low_imu_hz_;
                if (low_imu_phase_ < 100) {
                    pos += imu;
                    continue;
                }
                low_imu_phase_ -= 100;
            }
            frame(static_cast<protocol::Cmd>(h.imu_cmd), imu);
        }
    }
    for (auto& f : frames) t_.inject_data(std::move(f));

    std::lock_guard<std::mutex> lk(mu_);
    if (omit_motor && !motor) ++timing_.data.motor_omitted;
    if (alert) ++timing_.data.motor_alerts;
    timing_.data.queue_high_water = std::max(timing_.data.queue_high_water, result.diag.high_water);
    timing_.data.max_prepare_us = std::max(timing_.data.max_prepare_us, result.diag.prepare_us);
    if (deliver_motor) ++stats_.motor_samples;
    else if (motor) ++stats_.motor_skipped;
    stats_.imu_samples += h.imu_count;
    stats_.imu_dropped += h.imu_dropped;
    if (carried_target) {
        stats_.last_target_result = h.target_result;
        if (h.target_result != 0) ++stats_.targets_rejected;
    }
    result.ok = true;
    result.count = h.imu_count;
    return result;
}

}  // namespace xense::taccap::detail
