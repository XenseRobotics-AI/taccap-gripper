// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once

#include "pty_helper.hpp"
#include <taccap/components/imu.hpp>
#include <taccap/protocol/payloads.hpp>
#include <atomic>
#include <algorithm>

namespace taccap_test {

// Fake firmware owns state on its PTY thread. Fault injection from the
// client only changes atomic controls. Keep older fixtures opt-in.
struct FakeNativeImu {
    std::atomic<unsigned> capability_reads{0};
    std::atomic<bool> x_at_max{false};
    std::atomic<uint8_t> v3_mask{0};
    void capabilities(Pty& pty, const tb::Frame& f, uint8_t role, uint32_t features) {
        ++capability_reads;
        xense::taccap::ImuCapabilities c{};
        c.version = c.capture = 1;
        c.role = role;
        c.features = features;
        c.frame_bytes = 58;
        c.divisors = 11;
        c.max_batch = c.role == 1 ? 8 : 6;
        c.base_hz = 1125;
        c.mag_hz = 100;
        c.accel_mask = c.gyro_mask = 15;
        for (unsigned d = 0; d < 11; ++d) c.accel_dlpf[d] = c.gyro_dlpf[d] = 64;
        const auto* bytes = reinterpret_cast<const uint8_t*>(&c);
        pty.send_response(f.seq, f.cmd, std::vector<uint8_t>(bytes, bytes + sizeof(c)));
    }

    std::atomic<uint8_t> saturation{0};
    std::atomic<uint8_t> ag_first{16}, ag_last{16};
    std::atomic<bool> trace_enabled{false}, bad_trace{false};
    std::atomic<bool> enabled{false}, fault{false}, wrong_generation{false};
    std::atomic<bool> lose_tail{false}, skip_seq{false}, wrong_mode{false};
    std::atomic<bool> change_session{false};
    // Firmware 1.3.4.13 native grid output. skip_grid_tick makes the next
    // emitted frame jump two grid points (~2 nominal periods); skipped_raw
    // models a fast chip whose extra raw FIFO records are not emitted.
    std::atomic<bool> skip_grid_tick{false};
    std::atomic<unsigned> skipped_raw{0};
    std::atomic<bool> v3{false}, bad_caps{false}, bad_fs{false}, change_fs{false};
    tp::NativeImuStatus s{};
    std::atomic<bool> profiles{false}, bad_filter{false}, bad_mag_time{false}, overflow{false};
    uint8_t af = 2, gf = 3, ad = 0, gd = 0;
    std::atomic<uint64_t> raw_records{0};
    uint64_t grid_t0 = 0, grid_k = 0;
    bool grid_started = false;

    bool profile_start(Pty& pty, const tb::Frame& f) {
        if (f.cmd == tp::Cmd::StartStream) {
            af = 2; gf = 3; ad = gd = 0;
            return true;
        }
        if (!profiles || f.payload.size()!=17 || f.payload[12]!=1 ||
            !(f.payload[0] & tp::StreamSrc::ImuV3)) {
            pty.send_nack(f.seq, tp::ErrorCode::InvalidParam);
            return false;
        }
        af = f.payload[13]; gf = f.payload[14];
        const auto d = f.payload[3];
        const uint8_t automatic = d==1 ? 0 : d<=3 ? 2 : d<=8 ? 3 : 4;
        ad = f.payload[15]==255 ? automatic : f.payload[15];
        gd = f.payload[16]==255 ? automatic : f.payload[16];
        return true;
    }

    std::atomic<bool> mag_enabled{false};
    std::atomic<int> corrupt_mag{0};
    std::atomic<bool> repeat_start_fault{false};
    std::atomic<uint32_t> magnetic_count{300};
    // The PTY produces one magnetic row per emitted A/G grid frame when set.
    std::atomic<bool> mag_follow_imu{false};

    void magnetic(Pty& pty, const tb::Frame& f) {
        if (!mag_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidCmd); return; }
        tp::MagRequest q{};
        if (f.payload.size() != sizeof(q)) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
        std::memcpy(&q, f.payload.data(), sizeof(q));
        if (!q.session && !q.generation && !q.cursor) {
            pty.send_response(f.seq, f.cmd, {1,80,16,24});
            return;
        }
        const bool aligned = mag_follow_imu.load();
        // The magnetometer runs at 100 Hz independently of the IMU grid
        // (1125/divisor Hz): one observation per 10 ms of MCU time, aligned to
        // the first IMU timestamp.
        const uint32_t aligned_count = s.published && s.last_us >= s.first_us
            ? uint32_t(1U + (s.last_us - s.first_us) / 10000ULL) : 0U;
        const uint32_t count = aligned ? aligned_count : magnetic_count.load();
        const uint64_t origin = aligned ? s.first_us : 10000;
        const auto stamp = [origin](uint32_t index) { return origin + index * 10000ULL; };
        if (!q.session || s.session != q.session || s.generation != q.generation || q.cursor > count) {
            pty.send_nack(f.seq, tp::ErrorCode::InvalidParam);
            return;
        }
        tp::MagHeader h{};
        h.version = 1; h.flags = s.flags; h.divisor = s.divisor;
        h.generation = s.generation; h.session = s.session;
        h.published = h.observations = count;
        h.latest_us = count ? stamp(count - 1) : 0;
        // poll_us is the current MCU service time, distinct from the older
        // magnetic conversion time (100 Hz vs the 1125/divisor IMU grid).
        h.poll_us = aligned && s.published ? s.last_us + 100 : h.latest_us + 100;
        h.first = std::max(q.cursor, count > tp::MAG_CAPACITY ? count - tp::MAG_CAPACITY : 0u);
        h.count = std::min(24u, count - h.first);
        h.mode = 8; h.delay_ctrl = 0x80; h.slv0_ctrl = 0x81; h.polls = 3400; h.age_count = 3300; h.max_age_us = 9876;
        if (corrupt_mag == 7) ++h.dor;
        if (corrupt_mag == 12) h.flags |= 4;
        if (corrupt_mag == 13) h.flags |= 8;
        if (corrupt_mag == 14) h.flags |= 12;
        if (corrupt_mag == 9) h.max_age_us = 40000;
        if (corrupt_mag == 10) {
            // Stopped producer. Header freshness is still just 100 us.
            h.published = h.observations = 1;
            h.latest_us = origin; h.poll_us = origin + 100;
            h.count = q.cursor ? 0 : 1;
        }
        if (corrupt_mag == 11) ++h.observations;
        if (corrupt_mag == 8) h.mode = 4;
        if (corrupt_mag == 1) ++h.session;
        if (corrupt_mag == 2) ++h.first;
        if (corrupt_mag == 3) h.poll_us = h.latest_us - 1;
        std::vector<uint8_t> bytes(sizeof(h) + h.count * sizeof(tp::MagRecord));
        std::memcpy(bytes.data(), &h, sizeof(h));
        for (unsigned i=0; i<h.count; ++i) {
            tp::MagRecord r{stamp(h.first + i), {32000,-32000,7}, 1, 0};
            if (corrupt_mag == 4) r.status = 2;
            if (corrupt_mag == 5 && i) r.time_us -= 10000;
            std::memcpy(bytes.data()+sizeof(h)+i*sizeof(r), &r, sizeof(r));
        }
        if (corrupt_mag == 6) bytes.pop_back();
        pty.send_response(f.seq, f.cmd, bytes);
    }

    void config(Pty& pty, const tb::Frame& f) {
        if (!profiles) { pty.send_nack(f.seq, tp::ErrorCode::InvalidCmd); return; }
        if (f.payload.size()!=4) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
        uint32_t generation;
        std::memcpy(&generation, f.payload.data(), 4);
        if (!generation) { pty.send_response(f.seq, f.cmd, {1,52}); return; }
        tp::ImuProfileSnapshot w{};
        w.version=1; w.generation=s.generation; w.session=s.session;
        w.divisor=s.divisor; w.sample_us=s.last_us;
        // The first simulated leader sample is at 1 us. Zero means no field.
        w.saturation=saturation;
        w.mag_us=bad_mag_time ? s.last_us+1 : s.last_us;
        w.accel_cfg=1 | (af<<1) | (ad<<3);
        w.gyro_cfg=1 | (gf<<1) | ((bad_filter ? 5 : gd)<<3);
        w.mag_raw[0]=32000; w.mag_raw[1]=-32000; w.mag_status=overflow ? 9 : 1;
        w.mag_ut[0]=4800; w.mag_ut[1]=-4800;
        std::vector<uint8_t> bytes(sizeof(w));
        std::memcpy(bytes.data(), &w, sizeof(w));
        pty.send_response(f.seq, f.cmd, bytes);
    }

    std::vector<uint8_t> extended(const uint8_t* prefix) const {
        std::vector<uint8_t> data(prefix, prefix + 44);
        // Legacy gyro Z saturates at 327.67 dps. V3 is +1000 dps.
        data[16] = 255; data[17] = 127;
        data.insert(data.end(), {0,0, 0,0, 0,16, 0,224, 0,0, 0,64, af,gf});
        if (x_at_max) {
            data[44] = data[50] = 0xff;
            data[45] = data[51] = 0x7f;
            data[5] = v3_mask;
        }
        if (change_fs) data.back() = 2;
        if (bad_fs) data.back() = 4;
        return data;
    }

    void read_v3(Pty& pty, const tb::Frame& f) {
        if (!v3) { pty.send_nack(f.seq, tp::ErrorCode::InvalidCmd); return; }
        uint8_t prefix[44]{};
        prefix[4] = 3; prefix[36] = 42;
        pty.send_response(f.seq, f.cmd, extended(prefix));
    }

    void start(uint16_t rate) {
        auto generation = s.generation + 1;
        s = {};
        s.version = 1;
        s.generation = generation;
        s.divisor = rate & tp::NATIVE_IMU_FLAG ? uint8_t(rate) : 0;
        raw_records.store(0);
        grid_started = false;
        grid_t0 = grid_k = 0;
    }

    // Native grid timestamps: t0 + floor(k * 1e6 * divisor / 1125), k >= 0.
    uint64_t next_grid_us() {
        if (!grid_started) {
            grid_started = true;
            grid_t0 = UINT64_C(0x200000000);
            grid_k = 0;
        } else {
            grid_k += skip_grid_tick.exchange(false) ? 2 : 1;
        }
        return grid_t0 + (grid_k * 1000000ULL * s.divisor) / 1125ULL;
    }

    uint64_t raw_count() const { return raw_records.load() + s.warmup; }

    bool sealed() const { return s.flags & tp::NativeImuFlag::Sealed; }

    void observe(uint16_t seq, uint64_t us, uint64_t session) {
        if (!s.divisor || sealed()) return;
        if (!s.valid_records) {
            s.flags = tp::NativeImuFlag::Ready;
            s.first_seq = seq;
            s.first_us = us;
            s.session = session;
        }
        // valid_records/published count emitted grid frames; raw pairing and
        // DRDY evidence count raw FIFO records plus warmup. A fast chip can
        // consume raw records that were never emitted.
        raw_records.fetch_add(1 + skipped_raw.load());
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
        if (f.payload[0] == 12) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuRepeatTrace t{};
            t.version=1; t.flags=s.flags; t.session=s.session; t.generation=s.generation;
            t.divisor=1; t.records=1024; t.duplicates=207; t.max_run=5;
            t.window_records=t.warning_records=1024;
            t.window_duplicates=t.warning_duplicates=bad_trace ? 0 : 207;
            t.warnings=1; t.warning_us=123456;
            if (repeat_start_fault) {
                t = {};
                t.version=1; t.divisor=1; t.flags=4; t.generation=s.generation;
                t.fifo_records=6; t.pending_edges=3; t.reason=1; t.fault_us=790;
            }
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 11) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuMagIo t{};
            t.version=1; t.flags=s.flags; t.path=1; t.session=s.session; t.generation=s.generation;
            t.divisor=1; t.begin_us=1; t.mode_us=3; t.flush_us=4;
            t.valid=16; t.mode=bad_trace ? 0 : 8;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 10) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuAgStartup t{};
            t.version=1; t.flags=s.flags; t.state=2; t.attempts=2;
            t.first_reason=ag_first.load(); t.last_reason=ag_last.load(); t.fifo_errors=1;
            t.generation=s.generation; t.session=s.session; t.start_us=12;
            t.first_fault_us=3000; t.ready_us=bad_trace ? 0 : 534000;
            t.warmup=128; t.recovery_us=417883;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 9) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuMagStartup t{};
            t.version = 1; t.path = 1; t.state = 3; t.flags = s.flags;
            t.generation = s.generation; t.session = s.session;
            t.start_us = 2; t.clear_us = 10530; t.ready_us = 17615;
            t.startup_polls = 12; t.dor_polls = 5; t.dor_events = 1;
            t.startup_status = 3;
            t.dor_recoveries = bad_trace ? 0 : 1;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 8) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuMagTrace t{};
            t.version = 1;
            t.path = 1;
            t.flags = s.flags;
            t.generation = s.generation;
            t.session = s.session;
            t.start_us = 2;
            t.flush_reads = 2;
            t.first_sample_us = 17615;
            t.max_poll_gap_us = 5396;
            t.window_us = bad_trace ? 1234 : 0;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 7) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuGuardTrace t{};
            t.version = 1;
            t.flags = s.flags;
            t.generation = s.generation;
            t.session = s.session;
            t.source = 1;
            t.checks = 40;
            t.sweeps = 2;
            t.reserved = bad_trace ? 1 : 0;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 5) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuPairTrace t{};
            t.version = 1;
            t.flags = s.flags;
            t.generation = s.generation;
            t.session = s.session;
            t.waits = 2;
            t.recovered = bad_trace ? 3 : 2;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 4) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::ImuCaptureTrace t{};
            t.version = 1;
            t.source = 1;
            t.flags = s.flags;
            t.generation = s.generation;
            t.session = s.session;
            t.arms = 1;
            t.paired = static_cast<uint32_t>(raw_count());
            t.edges = bad_trace ? 0 : t.paired;
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 3) {
            if (!trace_enabled) { pty.send_nack(f.seq, tp::ErrorCode::InvalidParam); return; }
            tp::NativeImuTrace t{};
            t.version = bad_trace ? 2 : 1;
            t.role = 1;
            t.generation = s.generation;
            t.session = s.session;
            t.drdy_events = static_cast<uint32_t>(raw_count());
            std::vector<uint8_t> bytes(sizeof(t));
            std::memcpy(bytes.data(), &t, sizeof(t));
            pty.send_response(f.seq, f.cmd, bytes);
            return;
        }
        if (f.payload[0] == 2) {
            if (!v3) pty.send_nack(f.seq, tp::ErrorCode::InvalidParam);
            else if (bad_caps) pty.send_response(f.seq, f.cmd, {0x60});
            else pty.send_response(f.seq, f.cmd, {0x60, 0});
            return;
        }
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
