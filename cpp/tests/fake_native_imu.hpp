// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once

#include "pty_helper.hpp"
#include <taccap/protocol/payloads.hpp>
#include <atomic>

namespace taccap_test {

// Fake firmware owns state on its PTY thread. Fault injection from the
// client only changes atomic controls. Keep older fixtures opt-in.
struct FakeNativeImu {
    std::atomic<bool> enabled{false}, fault{false}, wrong_generation{false};
    std::atomic<bool> lose_tail{false}, skip_seq{false}, wrong_mode{false};
    std::atomic<bool> change_session{false};
    tp::NativeImuStatus s{};

    void start(uint16_t rate) {
        auto generation = s.generation + 1;
        s = {};
        s.version = 1;
        s.generation = generation;
        s.divisor = rate & tp::NATIVE_IMU_FLAG ? uint8_t(rate) : 0;
    }

    bool sealed() const { return s.flags & tp::NativeImuFlag::Sealed; }

    void observe(uint16_t seq, uint64_t us, uint64_t session) {
        if (!s.divisor || sealed()) return;
        if (!s.valid_records) {
            s.flags = tp::NativeImuFlag::Ready;
            s.first_seq = seq;
            s.first_us = us;
            s.session = session;
        }
        ++s.valid_records;
        ++s.published;
        s.last_seq = seq;
        s.last_us = us;
    }

    void status(Pty& pty, const tb::Frame& f) {
        if (!enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidCmd); return; }
        if (f.payload.size() != 5) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
        uint32_t generation;
        std::memcpy(&generation, f.payload.data()+1, 4);
        if (f.payload[0] == 1) {
            if (!generation || generation != s.generation) {
                pty.send_nack(f.seq, tp::ErrorCode::InvalidParam);
                return;
            }
            s.flags |= tp::NativeImuFlag::Sealed;
        }
        auto reply = s;
        reply.version = 1;
        if (fault) reply.flags |= tp::NativeImuFlag::Fault;
        if (wrong_generation) ++reply.generation;
        if (wrong_mode && reply.divisor) reply.divisor = 0;
        if (lose_tail && sealed()) { ++reply.valid_records; ++reply.published; }
        std::vector<uint8_t> bytes(sizeof(reply));
        std::memcpy(bytes.data(), &reply, sizeof(reply));
        pty.send_response(f.seq, f.cmd, bytes);
    }
};

}  // namespace taccap_test
