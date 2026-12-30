// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once
#include <taccap/components/imu.hpp>
#include <taccap/error.hpp>
#include <cmath>
#include <cstring>

namespace xense::taccap {

// One instance per native generation. Call from a single consumer, never the UART thread.
class ImuEvidence {
public:
    struct Row {
        ImuSampleV3 raw;
        uint32_t generation, revision;
        uint64_t index;
        std::array<double, 6> corrected;
        uint8_t applied;
    };

    ImuEvidence(const ImuCalibrationState& state, const protocol::NativeImuTrace& trace)
        : initial_(state), trace_(trace) {
        const auto& key = state.key;
        check(key.version == 1 && !key.transaction && !key.groups && !key.action &&
              key.session && key.session == trace.session && key.role == trace.role &&
              (key.role == 1 || key.role == 2) && (state.flags & 3) == 1 &&
              state.active.valid == 1 && !std::memcmp(&state.active, &state.saved, sizeof(state.saved)),
              "Missing or uncommitted calibration");
        bool nonzero = false, programmed = false;
        for (auto v : key.uid) { nonzero |= v != 0; programmed |= v != 255; }
        check(nonzero && programmed && trace.version == 1 && trace.generation && trace.config_valid &&
              trace.calibration_valid && trace.odr_align && trace.build_id[0] &&
              trace.accel_div == trace.gyro_div && trace.accel_div < 11, "Invalid V3 identity");
        for (int i = 0; i < 3; ++i)
            check((trace.offset_words[i] & 0xfffe) == uint16_t(2 * state.active.accel[i]) &&
                  trace.offset_words[i+3] == uint16_t(state.active.gyro[i]), "Hardware trim mismatch");
        const auto& m = state.active.model;
        const unsigned d = trace.accel_div + 1;
        const unsigned automatic = d == 1 ? 0 : d <= 3 ? 2 : d <= 8 ? 3 : 4;
        auto cfg = [&](unsigned fs, unsigned f) { return ((f == 255 ? automatic : f) << 3) | (fs << 1) | 1; };
        check((m.flags & 6) && m.flags <= 15 && !m.reserved[0] && !m.reserved[1] &&
              m.divisor == d && m.accel_fs < 4 && m.gyro_fs < 4 &&
              cfg(m.accel_fs, m.accel_filter) == trace.accel_cfg &&
              cfg(m.gyro_fs, m.gyro_filter) == trace.gyro_cfg, "Residual profile mismatch");
        ImuProfile{2u << m.accel_fs, 250u << m.gyro_fs, trace.accel_cfg >> 3,
                   trace.gyro_cfg >> 3}.validate(d);
        check(std::isfinite(m.low) && std::isfinite(m.high) &&
              (!(m.flags & 8) || (m.low >= -40 && m.high <= 85 && m.high-m.low >= 8)),
              "Invalid thermal model");
        for (int i = 0; i < 6; ++i) {
            float limit = i < 3 ? 2.f : .1f;
            float span = (m.flags & 8) ? (m.high - m.low) * .5f : 0.f;
            check(std::abs(m.slope[i]) <= limit * .025f &&
                  std::abs(m.bias[i]) + std::abs(m.slope[i]) * span <= limit, "Invalid residual bias");
            for (int j = 0; j < 3; ++j) {
                bool diag = i % 3 == j;
                check(std::abs(m.matrix[i/3][3*(i%3)+j] - (diag ? 1.f : 0.f)) <=
                      (diag ? .3f : .15f), "Invalid residual matrix");
            }
        }
    }

    Row feed(const ImuSampleV3& sample, uint32_t generation) {
        check(!closed_ && !failure_, "Closed V3 evidence");
        const auto& m = initial_.active.model;
        auto now = sample.mcu_timestamp_us;
        check(generation == trace_.generation && sample.boot_session_id == trace_.session &&
              sample.timestamp_valid && sample.timestamp_is_64bit && !sample.timestamp_discontinuity &&
              now && (sample.valid_flag & 3) == 3 && !sample.saturation_mask &&
              sample.accel_fs == m.accel_fs && sample.gyro_fs == m.gyro_fs, "Invalid V3 sample");
        if (count_) {
            // Firmware 1.3.4.13 emits native V3 frames on the MCU grid
            // (1125/divisor Hz). A slow chip skips the grid points without a
            // fresh raw sample: one skipped tick is about two nominal periods.
            // Match the firmware's own 2.1-period fault threshold so a
            // legitimate skipped tick is not rejected as a discontinuity.
            const uint64_t dt = now - last_;
            const uint64_t min_dt = 500000ULL * m.divisor / 1125ULL;
            const uint64_t max_dt = 2100000ULL * m.divisor / 1125ULL;
            check(now > last_ && uint16_t(seq_+1) == sample.seq &&
                  dt >= min_dt && dt <= max_dt, "Discontinuous V3 sample");
        }
        if (m.flags & 8)
            check((sample.valid_flag & 8) && sample.temperature_c >= m.low &&
                  sample.temperature_c <= m.high, "Temperature unavailable or out of range");
        const double dt = (m.flags & 8) ? sample.temperature_c - (m.low+m.high)*.5 : 0;
        Row row{sample, generation, initial_.key.revision, count_, {}, uint8_t(m.flags & 14)};
        for (int k = 0; k < 2; ++k) {
            const auto& raw = k ? sample.gyro_raw : sample.accel_raw;
            const auto& si = k ? sample.gyro_radps : sample.accel_mps2;
            const double scale = (k ? (250u << m.gyro_fs) * .017453292519943295 :
                                      (2u << m.accel_fs) * 9.80665) / 32768;
            for (int r = 0; r < 3; ++r) {
                check(raw[r] != INT16_MAX && raw[r] != INT16_MIN &&
                      std::abs(raw[r]*scale - si[r]) <= 1e-6 + std::abs(si[r])*2e-7 &&
                      std::isfinite(si[r]), "Inconsistent raw and SI values");
                double value = 0;
                for (int c = 0; c < 3; ++c) {
                    int j = k*3+c;
                    value += m.matrix[k][r*3+c] * (si[c] - m.bias[j] - m.slope[j]*dt);
                }
                row.corrected[k*3+r] = m.flags & (2 << k) ? value : si[r];
            }
        }
        if (!count_) { first_=now; first_seq_=sample.seq; }
        ++count_;
        seq_=sample.seq;
        last_=now;
        return row;
    }

    double finish(const protocol::NativeImuStatus& end, const ImuCalibrationState& after) {
        check(!closed_ && !failure_, "Closed V3 evidence");
        closed_=true;
        check(count_ > 1 && end.version == 1 && end.flags == 3 && !end.fifo_overflows && !end.queue_drops &&
              !end.read_errors && end.divisor == trace_.accel_div + 1 && end.session == trace_.session &&
              end.generation == trace_.generation && end.valid_records == count_ && end.published == count_ &&
              end.first_us == first_ && end.last_us == last_ && end.first_seq == first_seq_ &&
              end.last_seq == seq_, "Inconsistent sealed segment");
        check(!std::memcmp(&initial_, &after, sizeof(initial_)), "Calibration changed during capture");
        return end.measured_hz();
    }
    const char* failure() const { return failure_; }
    uint64_t count() const { return count_; }

private:
    void check(bool valid, const char* why) {
        if (!valid) {
            if (!failure_) failure_ = why;
            throw ProtocolError(failure_);
        }
    }
    ImuCalibrationState initial_;
    protocol::NativeImuTrace trace_;
    const char* failure_ = nullptr;
    uint64_t count_=0, first_=0, last_=0;
    uint16_t first_seq_=0, seq_=0;
    bool closed_=false;
};
} // namespace xense::taccap
