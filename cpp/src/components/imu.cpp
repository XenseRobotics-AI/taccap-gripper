// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0

#include <taccap/components/imu.hpp>
#include <taccap/error.hpp>
#include <taccap/protocol/codec.hpp>

#include <thread>
#include <algorithm>
#include <bitset>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <memory>
#include <random>
#include <optional>

namespace xense::taccap {

namespace {

// Unit-conversion constants matching the firmware's fixed-point layout
// (see `protocol_data.h`):
//   accel:  raw int16 in mg                 →  m/s²
//   gyro:   raw int16 in 0.01 dps           →  rad/s
//   mag:    raw int16 in 0.01 µT            →  µT
//   temp:   raw int16 in 0.01 °C            →  °C
constexpr float kMgToMps2  = 0.001f * 9.80665f;
constexpr float kCdpsToRps = 0.01f * static_cast<float>(M_PI) / 180.0f;
constexpr float kCuTtoUT   = 0.01f;
constexpr float kCdegToDeg = 0.01f;

uint64_t read64(const uint8_t* p) {
    uint64_t v = 0;
    for (unsigned i = 0; i < 8; ++i) v |= uint64_t(p[i]) << (8 * i);
    return v;
}

}  // namespace

IMU::IMU(bus::Transport& transport) : t_(transport) {}

// Subscribed after the application callbacks and before START. Keep the
// state alive if an in-flight dispatch races an abort. No user code here.
struct IMU::Capture {
    // Dispatch may still be draining the previous exchange after an abort.
    // RX timestamps are host monotonic times, independent of MCU clocks.
    const std::chrono::steady_clock::time_point since = std::chrono::steady_clock::now();
    std::mutex mu;
    std::array<SubId, 3> subs{};
    bool v3{};
    std::optional<ImuProfile> profile;
    uint8_t accel_fs{}, gyro_fs{};
    unsigned divisor{};
    uint32_t generation{};
    uint64_t dropped_at_start{}, count{}, session{}, first_us{}, last_us{};
    uint16_t first_seq{}, last_seq{};
    bool bad{};

    void observe(const bus::Frame& f) {
        if (f.receive_time != std::chrono::steady_clock::time_point{} && f.receive_time < since)
            return;
        std::lock_guard<std::mutex> lock(mu);
        try {
            const auto expected = v3 ? protocol::Cmd::GetImuV3 : protocol::Cmd::GetImuV2;
            if (f.cmd != expected || f.payload.size() != (v3 ? sizeof(protocol::ImuDataV3) : 44u)) {
                bad = true;
                return;
            }
            const auto s = IMU::decode(f.payload.data(), f.payload.size());
            if (v3) {
                if (profile && (f.payload[56] > 3 || f.payload[57] > 3 ||
                    (2u << f.payload[56]) != profile->accel_g ||
                    (250u << f.payload[57]) != profile->gyro_dps)) bad = true;
                if (count && (accel_fs != f.payload[56] || gyro_fs != f.payload[57])) bad = true;
                accel_fs = f.payload[56];
                gyro_fs = f.payload[57];
            }
            constexpr auto axes = protocol::ImuValid::Accel | protocol::ImuValid::Gyro;
            if (!s.timestamp_is_64bit || (s.valid_flag & axes) != axes) bad = true;
            if (count == 0) {
                session = s.boot_session_id;
                first_us = s.mcu_timestamp_us;
                first_seq = s.seq;
            } else if (s.seq != uint16_t(last_seq + 1) ||
                       s.mcu_timestamp_us <= last_us || s.boot_session_id != session) {
                bad = true;
            }
            last_us = s.mcu_timestamp_us;
            last_seq = s.seq;
            ++count;
        } catch (...) { bad = true; }
    }
};

protocol::ImuRepeatTrace IMU::repeat_trace(uint32_t generation) {
    if (!generation) throw ProtocolError("Repeat trace requires a generation");
    std::vector<uint8_t> req(5);
    req[0] = 12;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuRepeatTrace s{};
    if (ack.is_nack || ack.data.size() != sizeof(s))
        throw ProtocolError("Repeat trace unavailable or malformed");
    std::memcpy(&s, ack.data.data(), sizeof(s));
    const bool paired = s.records >= 33 &&
        (s.equal_mask == 0xaaaaaaaaU || s.equal_mask == 0x55555555U ||
         (s.records >= 64 && (s.equal_mask & 0x55555555U) == 0x55555555U &&
          std::bitset<32>(~s.equal_mask).count() >= 8));
    if (s.version != 1 || s.generation != generation || (s.flags & ~7u) ||
        ((s.flags & 1u) && !s.session) || s.reason > 3 || !s.divisor || s.divisor > 11 || s.duplicates > s.records ||
        s.window_records > 1024 || s.window_duplicates > s.window_records ||
        s.window_records > s.records || s.window_duplicates > s.duplicates ||
        s.max_run > s.records || s.warning_records > 1024 || s.warning_duplicates > s.warning_records ||
        (s.warnings ? (!s.warning_us || s.warning_records < 8 ||
                       s.warning_duplicates * 5u <= s.warning_records)
                    : (s.warning_us || s.warning_records || s.warning_duplicates)) ||
        (s.reason ? !s.fault_us : (s.fault_us || s.pending_edges || s.fifo_records)) ||
        (s.reason == 1 && (s.pending_edges < 3 || s.fifo_records < 2u * s.pending_edges)) ||
        (s.reason == 2 && !paired) ||
        (s.reason == 3 && (s.max_run < 8 || s.max_run * s.divisor < 64)))
        throw ProtocolError("Inconsistent IMU repeat trace");
    return s;
}

protocol::ImuAgStartup IMU::ag_startup(uint32_t generation) {
    if (!generation) throw ProtocolError("Six-axis startup requires a generation");
    std::vector<uint8_t> req(5);
    req[0] = 10;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuAgStartup s{};
    if (ack.is_nack || ack.data.size() != sizeof(s))
        throw ProtocolError("Six-axis startup unavailable or malformed");
    std::memcpy(&s, ack.data.data(), sizeof(s));
    // Only a pre-publication FIFO alignment (6), arm (9) or rate (16) fault
    // can be recovered. A single incident has only one possible cause.
    const auto recoverable = [](uint8_t reason) { return reason == 6 || reason == 9 || reason == 16; };
    if (s.version != 1 || s.reserved || s.generation != generation || (s.flags & ~7u) ||
        s.state < 1 || s.state > 3 || !s.attempts || s.attempts > 4 ||
        !s.warmup || s.warmup > 128 || !s.start_us ||
        (s.state == 2 && (!(s.flags & 1u) || !s.session || s.ready_us <= s.start_us ||
            s.ready_us - s.start_us >= 2100000 || s.recovery_us > s.ready_us - s.start_us ||
            s.fifo_errors != unsigned(s.attempts - 1) ||
            (s.fifo_errors ? (!recoverable(s.first_reason) || !recoverable(s.last_reason) ||
                (s.fifo_errors == 1 && s.first_reason != s.last_reason) ||
                !s.recovery_us || s.recovery_us >= s.ready_us - s.start_us ||
                s.first_fault_us < s.start_us || s.first_fault_us >= s.ready_us)
             : (s.first_reason || s.last_reason || s.first_fault_us || s.recovery_us || s.discarded)))) ||
        (s.state != 2 && s.ready_us))
        throw ProtocolError("Inconsistent six-axis startup history");
    return s;
}

protocol::ImuMagIo IMU::mag_io(uint32_t generation) {
    if (!generation) throw ProtocolError("Magnetic I/O requires a generation");
    std::vector<uint8_t> req(5);
    req[0] = 11;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuMagIo s{};
    if (ack.is_nack || ack.data.size() != sizeof(s))
        throw ProtocolError("Magnetic I/O unsupported or malformed");
    std::memcpy(&s, ack.data.data(), sizeof(s));
    if (s.version != 1 || s.path < 1 || s.path > 3 || s.generation != generation ||
        !(s.flags & protocol::NativeImuFlag::Ready) || (s.flags & ~7u) || !s.session ||
        !s.divisor || s.divisor > 11 || s.reserved || s.detail > 13 || s.step > 5 ||
        (s.valid & ~31u) || s.writes > 2 || s.empty_reads > s.full_reads ||
        (s.path != 3 && s.accepted > s.full_reads) || (s.valid & 16u && s.mode != 8) ||
        !s.begin_us || s.mode_us < s.begin_us || s.flush_us < s.mode_us ||
        bool(s.detail) != bool(s.event_us) || (s.event_us && s.event_us < s.begin_us))
        throw ProtocolError("Invalid magnetic I/O evidence");
    return s;
}

protocol::ImuMagStartup IMU::mag_startup(uint32_t generation) {
    if (!generation) throw ProtocolError("Magnetic startup requires a generation");
    std::vector<uint8_t> req(5);
    req[0] = 9;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuMagStartup s{};
    if (ack.is_nack || ack.data.size() != sizeof(s))
        throw ProtocolError("Magnetic startup unsupported or malformed");
    std::memcpy(&s, ack.data.data(), sizeof(s));
    if (s.version != 1 || s.path < 1 || s.path > 3 || s.generation != generation ||
        !(s.flags & protocol::NativeImuFlag::Ready) || (s.flags & ~7u) || !s.session ||
        s.state < 1 || s.state > 4 || !s.start_us || !s.startup_polls ||
        s.dor_recoveries > s.dor_events || s.dor_events > s.dor_polls ||
        s.dor_polls > s.startup_polls || s.live_recoveries > s.live_events ||
        bool(s.startup_status & 2u) != bool(s.dor_polls) || bool(s.dor_polls) != bool(s.dor_events) ||
        s.retries > s.dor_events || s.dor_events - s.dor_recoveries > 1 ||
        s.live_events - s.live_recoveries > 1 || (s.state != 3 && s.live_events) ||
        (s.startup_status & ~11u) || s.retries > 3 || s.reason > 7 ||
        (s.clear_us && s.clear_us < s.start_us) ||
        (s.state == 1 && s.clear_us) || (s.state == 2 && !s.clear_us) ||
        (s.state == 3) != bool(s.ready_us) || (s.state == 4) != bool(s.failed_us) ||
        (s.state == 4) != bool(s.reason) || (s.failed_us && s.failed_us < s.start_us) ||
        (s.ready_us && (!s.clear_us || s.ready_us <= s.clear_us ||
                        s.ready_us - s.start_us >= 50000 || s.dor_events != s.dor_recoveries)))
        throw ProtocolError("Invalid magnetic startup");
    return s;
}

protocol::ImuMagTrace IMU::mag_trace(uint32_t generation) {
    if (!generation) throw ProtocolError("Magnetic trace requires a generation");
    std::vector<uint8_t> req(5);
    req[0] = 8;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuMagTrace t{};
    if (ack.is_nack || ack.data.size() != sizeof(t))
        throw ProtocolError("Magnetic trace unsupported or malformed");
    std::memcpy(&t, ack.data.data(), sizeof(t));
    if (t.version != 1 || t.path < 1 || t.path > 3 || t.generation != generation ||
        !(t.flags & protocol::NativeImuFlag::Ready) || (t.flags & ~7u) || !t.session ||
        !t.flush_reads || !t.start_us || t.first_reason > 7 || t.window_reason > 7 ||
        bool(t.first_reason) != bool(t.first_fault_us) ||
        bool(t.window_reason) != bool(t.window_us) ||
        (t.first_sample_us && t.first_sample_us < t.start_us) ||
        (t.window_us && (!t.first_reason || t.previous_us > t.window_us ||
                         t.request_us > t.window_us || t.records > t.max_records)))
        throw ProtocolError("Invalid magnetic trace");
    return t;
}

protocol::ImuGuardTrace IMU::guard_trace(uint32_t generation) {
    if (!generation) throw ProtocolError("Guard evidence requires a generation");
    std::vector<uint8_t> req(5);
    req[0] = 7;
    std::memcpy(req.data()+1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuGuardTrace t{};
    if (ack.is_nack || ack.data.size() != sizeof(t))
        throw ProtocolError("IMU guard unsupported or malformed");
    std::memcpy(&t, ack.data.data(), sizeof(t));
    if (t.version != 1 || t.source > 1 || (t.flags & ~7u) || t.generation != generation ||
        t.reserved || t.bank > 3 || t.config_fault > 1 || t.mag_fifo > 1 ||
        t.mag_pending > 1 || (t.mag_pending && t.mag_fifo) || t.sweeps != t.checks / 17u ||
        ((t.flags & protocol::NativeImuFlag::Ready) && !t.session))
        throw ProtocolError("Invalid IMU guard diagnostics");
    return t;
}

protocol::ImuPairTrace IMU::pair_trace(uint32_t generation) {
    if (!generation) throw ProtocolError("Pair diagnostics require a generation");
    std::vector<uint8_t> req(5);
    req[0] = 5;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuPairTrace t{};
    if (ack.is_nack || ack.data.size() != sizeof(t))
        throw ProtocolError("IMU pair trace unavailable or malformed");
    std::memcpy(&t, ack.data.data(), sizeof(t));
    if (t.version != 1 || t.generation != generation || (t.flags & ~7u) ||
        t.first_error > 6 || t.recovered > t.waits || t.cursor >= 128 ||
        ((t.flags & protocol::NativeImuFlag::Ready) && !t.session))
        throw ProtocolError("Invalid IMU pairing diagnostics");
    return t;
}

protocol::ImuCaptureTrace IMU::capture_trace(uint32_t generation) {
    if (!generation) throw ProtocolError("Capture diagnostics require an active or sealed generation");
    std::vector<uint8_t> req(5);
    req[0] = 4;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::ImuCaptureTrace t{};
    if (ack.is_nack || ack.data.size() != sizeof(t))
        throw ProtocolError("Hardware IMU capture unavailable or malformed");
    std::memcpy(&t, ack.data.data(), sizeof(t));
    if (t.version != 1 || t.source != 1 || t.generation != generation ||
        (t.flags & ~7u) || t.paired > t.edges || t.peak_pending > 128 ||
        ((t.flags & protocol::NativeImuFlag::Ready) && (!t.session || !t.arms)))
        throw ProtocolError("Invalid hardware capture generation, source or counters");
    return t;
}

protocol::NativeImuTrace IMU::native_trace(uint32_t generation) {
    std::vector<uint8_t> req(5);
    req[0] = 3;
    std::memcpy(req.data() + 1, &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::NativeImuTrace t{};
    if (ack.is_nack || ack.data.size() != sizeof(t))
        throw ProtocolError("Native IMU trace unsupported or malformed");
    std::memcpy(&t, ack.data.data(), sizeof(t));
    if (t.version != 1 || (generation && t.generation != generation) ||
        (t.role != 1 && t.role != 2) || t.config_valid > 1 || t.calibration_valid > 1 ||
        t.clock_locked > 1 || t.reserved || t.queue_pending > t.queue_high_water ||
        t.queue_high_water > t.queue_capacity ||
        (t.config_valid && (t.odr_align != 1 || t.accel_div != t.gyro_div ||
         t.accel_div >= protocol::NATIVE_IMU_MAX_DIVISOR || !t.period_q8)))
        throw ProtocolError("Native IMU trace version, generation or configuration mismatch");
    return t;
}

protocol::NativeImuStatus IMU::query_native_(bool seal, uint32_t generation) {
    std::vector<uint8_t> req(5);
    req[0] = uint8_t(seal);
    for (unsigned i = 0; i < 4; ++i) req[i+1] = uint8_t(generation >> (8*i));
    const auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, req, std::chrono::milliseconds(250));
    protocol::NativeImuStatus s{};
    if (ack.is_nack || ack.data.size() != sizeof(s))
        throw ProtocolError("Native IMU status unavailable or malformed");
    std::memcpy(&s, ack.data.data(), sizeof(s));
    if (s.version != 1 || s.divisor > protocol::NATIVE_IMU_MAX_DIVISOR ||
        (generation && s.generation != generation) || (s.flags & ~7U))
        throw ProtocolError("Native IMU status version, generation or flags mismatch");
    return s;
}

bool IMU::native_v3_() const { return capture_ && capture_->v3; }

namespace {
uint8_t range_code(unsigned value, unsigned base) {
    for (uint8_t i = 0; i < 4; ++i)
        if (value == (base << i)) return i;
    throw IoError("Expected accel 2/4/8/16 g and gyro 250/500/1000/2000 dps", EINVAL);
}
}

void ImuProfile::validate(unsigned divisor) const {
    (void)range_code(accel_g, 2);
    (void)range_code(gyro_dps, 250);
    // Same tenths of Hz and divider constraints as the firmware.
    constexpr unsigned a[] = {2460,2460,1114,504,239,115,57,4730};
    constexpr unsigned g[] = {1966,1518,1195,512,239,116,57,3614};
    if (!divisor || divisor > protocol::NATIVE_IMU_MAX_DIVISOR ||
        accel_dlpf < -1 || accel_dlpf > 7 || gyro_dlpf < -1 || gyro_dlpf > 7 ||
        (accel_dlpf >= 0 && a[accel_dlpf] * divisor >= 5625) ||
        (gyro_dlpf >= 0 && g[gyro_dlpf] * divisor >= 5625) ||
        (divisor > 1 && (gyro_dlpf == 0 || gyro_dlpf == 7)))
        throw IoError("Invalid IMU divisor / DLPF combination", EINVAL);
}

bool IMU::supports_profile() {
    try {
        auto ack = t_.send_cmd(protocol::Cmd::GetImuConfig, {0,0,0,0});
        const auto err = bus::ack_error_code(ack);
        if (err == protocol::ErrorCode::InvalidCmd) return false;
        if (err != protocol::ErrorCode::Ok || ack.data.size() != 2 || ack.data[0] != 1 ||
            ack.data[1] != sizeof(protocol::ImuProfileSnapshot))
            throw ProtocolError("Malformed IMU profile capability");
        return true;
    } catch (const NackError& e) {
        if (e.code() == uint8_t(protocol::ErrorCode::InvalidCmd)) return false;
        throw;
    }
}

bool IMU::supports_mag_history() {
    using namespace protocol;
    try {
        auto ack = t_.send_cmd(Cmd::GetImuMagBatch, std::vector<uint8_t>(sizeof(MagRequest)));
        auto code = bus::ack_error_code(ack);
        if (code == ErrorCode::InvalidCmd) return false;
        if (code != ErrorCode::Ok ||
            ack.data != std::vector<uint8_t>{1, sizeof(MagHeader), sizeof(MagRecord), MAG_PAGE_SIZE})
            throw ProtocolError("Malformed magnetic history capability");
        return true;
    } catch (const NackError& e) {
        if (e.code() == uint8_t(ErrorCode::InvalidCmd)) return false;
        throw;
    }
}

MagBatch IMU::read_mag_batch(uint32_t generation, uint64_t session, uint32_t cursor) {
    using namespace protocol;
    if (!generation || !session) throw ProtocolError("Magnetic history needs a native session");
    MagRequest request{generation, cursor, session};
    auto ack = t_.send_cmd(Cmd::GetImuMagBatch, encode_pod(request), std::chrono::milliseconds(250));
    MagHeader h{};
    if (ack.is_nack || ack.data.size() < sizeof(h))
        throw ProtocolError("Magnetic history unavailable or truncated");
    std::memcpy(&h, ack.data.data(), sizeof(h));
    if (h.version != 1 || h.generation != generation || h.session != session ||
        !h.divisor || h.divisor > NATIVE_IMU_MAX_DIVISOR || !(h.flags & 1) || (h.flags & ~15) ||
        !h.poll_us || !h.polls || h.latest_us > h.poll_us || bool(h.latest_us) != bool(h.published) ||
        h.age_count > h.polls || h.age_over_20ms > h.age_count ||
        h.published > h.observations || h.published < cursor || h.first < cursor ||
        h.first > h.published || h.published - h.first > MAG_CAPACITY ||
        (h.first != cursor && h.published - h.first != MAG_CAPACITY) ||
        h.count != std::min<unsigned>(MAG_PAGE_SIZE, h.published - h.first) ||
        ack.data.size() != sizeof(h) + h.count * sizeof(MagRecord) || (h.status & ~11) ||
        (h.slv0_ctrl != 0x81 && h.slv0_ctrl != 0x89) || (h.delay_ctrl & 0x81) != 0x80)
        throw ProtocolError("Inconsistent magnetic history header");
    MagBatch out{};
    out.generation = generation;
    out.session = session;
    out.divisor = h.divisor;
    out.first = h.first;
    out.dropped = h.first - cursor;
    out.published = h.published;
    out.observations = h.observations;
    out.sealed = h.flags & 2;
    out.fault_flags = h.flags & 12;
    out.fault = out.fault_flags != 0;
    out.poll_us = h.poll_us;
    out.latest_us = h.latest_us;
    out.dor = h.dor;
    out.hofl = h.hofl;
    out.bus_errors = h.bus_errors;
    out.incomplete = h.incomplete;
    out.polls = h.polls;
    out.age_count = h.age_count;
    out.age_over_20ms = h.age_over_20ms;
    out.max_age_us = h.max_age_us;
    out.mode = h.mode;
    out.slv0_ctrl = h.slv0_ctrl;
    out.delay_ctrl = h.delay_ctrl;
    out.status = h.status;
    out.samples.reserve(h.count);
    for (unsigned i = 0; i < h.count; ++i) {
        MagRecord r{};
        std::memcpy(&r, ack.data.data() + sizeof(h) + i * sizeof(r), sizeof(r));
        if (r.reserved || !(r.status & 1) || (r.status & ~3) || !r.time_us ||
            (i && r.time_us <= out.samples.back().time_us) || r.time_us > h.latest_us ||
            ((h.first + i + 1 == h.published) != (r.time_us == h.latest_us)))
            throw ProtocolError("Invalid magnetic observation");
        MagSample s{};
        s.index = h.first + i;
        s.time_us = r.time_us;
        s.status = r.status;
        for (unsigned axis = 0; axis < 3; ++axis) {
            s.raw[axis] = r.raw[axis];
            s.uT[axis] = 0.15f * s.raw[axis];
        }
        out.samples.push_back(s);
    }
    return out;
}

ImuReadback IMU::read_config(uint32_t generation) {
    if (!generation) throw ProtocolError("IMU configuration needs a generation");
    std::vector<uint8_t> req(4);
    std::memcpy(req.data(), &generation, sizeof(generation));
    auto ack = t_.send_cmd(protocol::Cmd::GetImuConfig, req, std::chrono::milliseconds(250));
    protocol::ImuProfileSnapshot w{};
    if (ack.is_nack || ack.data.size() != sizeof(w))
        throw ProtocolError("IMU configuration unavailable or malformed");
    std::memcpy(&w, ack.data.data(), sizeof(w));
    if (w.version != 1 || (w.saturation & ~0x3f) || w.generation != generation || !w.session ||
        !w.sample_us || w.mag_us > w.sample_us || (w.mag_status & ~0x0B) ||
        (w.accel_cfg & 0xc1) != 1 || (w.gyro_cfg & 0xc1) != 1)
        throw ProtocolError("IMU configuration snapshot mismatch");
    ImuReadback out{};
    out.profile = {2u << ((w.accel_cfg >> 1) & 3), 250u << ((w.gyro_cfg >> 1) & 3),
                   w.accel_cfg >> 3, w.gyro_cfg >> 3};
    try { out.profile.validate(w.divisor); }
    catch (const IoError&) { throw ProtocolError("Invalid IMU register readback"); }
    out.generation = generation;
    out.divisor = w.divisor;
    out.session = w.session;
    out.sample_us = w.sample_us;
    out.mag_us = w.mag_us;
    out.mag_status = w.mag_status;
    out.saturation_mask = w.saturation;
    for (unsigned i=0; i<3; ++i) {
        out.mag_raw[i] = w.mag_raw[i];
        out.mag_uT[i] = w.mag_ut[i];
        if (!std::isfinite(out.mag_uT[i])) throw ProtocolError("Invalid magnetic field");
    }
    return out;
}

bus::AckResponse IMU::start_polled_(const protocol::StreamConfig& sc) {
    auto wire = protocol::encode(sc);
    if (!capture_ || !capture_->profile)
        return t_.send_cmd(protocol::Cmd::StartStream, wire);
    const auto& p = *capture_->profile;
    wire.insert(wire.end(), {1, range_code(p.accel_g, 2), range_code(p.gyro_dps, 250),
                             uint8_t(p.accel_dlpf), uint8_t(p.gyro_dlpf)});
    auto ack = t_.send_cmd(protocol::Cmd::SetImuConfig, wire);
    if (ack.is_nack || ack.data.size() != 1 || ack.data[0] != 0)
        throw ProtocolError("Configured native IMU start failed");
    return ack;
}

void IMU::prepare_native_(unsigned divisor, bool require_v3, const ImuProfile* profile) {
    if (profile) {
        profile->validate(divisor);
        if (!require_v3 || !supports_profile())
            throw ProtocolError("Firmware does not support configured IMU V3");
    }
    if (divisor < 1 || divisor > protocol::NATIVE_IMU_MAX_DIVISOR)
        throw IoError("Native IMU divisor must be 1..11", EINVAL);
    (void)query_native_(false, 0);  // Reject older devices before changing streams.
    if (negotiate_time() != protocol::StreamSrc::ImuV2)
        throw ProtocolError("Native IMU requires a boot session and 64-bit sampling times");
    auto c = std::make_shared<Capture>();
    // Older native firmware rejects op=2 with InvalidParam. Do not infer
    // native support from GetImuV3 (available earlier on leaders only).
    try {
        const auto ack = t_.send_cmd(protocol::Cmd::NativeImuStatus, {2,0,0,0,0},
                                     std::chrono::milliseconds(250));
        const auto err = bus::ack_error_code(ack);
        if (err == protocol::ErrorCode::Ok) {
            if (ack.data.size() != 2) throw ProtocolError("Malformed native IMU capabilities");
            const uint16_t formats = ack.data[0] | (uint16_t(ack.data[1]) << 8);
            c->v3 = formats & protocol::StreamSrc::ImuV3;
            if (!c->v3 && !(formats & protocol::StreamSrc::ImuV2))
                throw ProtocolError("No supported native IMU format");
        } else if (err != protocol::ErrorCode::InvalidParam) {
            throw ProtocolError("Native IMU capability query failed");
        }
    } catch (const NackError& e) {
        if (e.code() != uint8_t(protocol::ErrorCode::InvalidParam)) throw;
    }
    if (require_v3 && !c->v3) throw ProtocolError("Native IMU V3 is not supported by firmware");
    if (profile) c->profile = *profile;
    c->divisor = divisor;
    c->dropped_at_start = t_.stats().queue_dropped;
    unsigned n = 0;
    try {
        for (auto cmd : {protocol::Cmd::GetImu, protocol::Cmd::GetImuV2, protocol::Cmd::GetImuV3})
            c->subs[n++] = t_.subscribe(cmd, [c](const bus::Frame& f) { c->observe(f); });
    } catch (...) {
        while (n) t_.unsubscribe(c->subs[--n]);
        throw;
    }
    capture_ = std::move(c);
}

void IMU::cancel_native_() {
    if (auto c = std::move(capture_))
        for (auto id : c->subs) t_.unsubscribe(id);
}

protocol::NativeImuStatus IMU::await_native_(bool seal, unsigned timeout_ms) {
    using namespace std::chrono;
    namespace flag = protocol::NativeImuFlag;
    const auto c = capture_;
    if (!c) throw ProtocolError("Native IMU capture not running");
    const auto deadline = steady_clock::now() + milliseconds(timeout_ms);
    // SEAL is generation-bound and idempotent. Keep exchanging while the
    // already admitted tail passes through the MCU and dispatcher queues.
    auto s = query_native_(seal, c->generation);
    for (;;) {
        if (!s.generation || s.divisor != c->divisor || (s.flags & flag::Fault) ||
            bool(s.flags & flag::Sealed) != seal || s.queue_drops ||
            t_.stats().queue_dropped != c->dropped_at_start || s.read_errors || s.fifo_overflows)
        {
            // Zero transport losses do not rule out a lost data-ready edge.
            // Capture evidence only for the failed sealed generation. Never
            // replace the original rejection if an older device lacks trace.
            std::string detail;
            if (seal && c->v3 && s.generation && (s.flags & flag::Fault)) {
                try {
                    const auto diag = native_trace(s.generation);
                    if (!s.session || diag.session != s.session)
                        throw ProtocolError("Unrelated trace session");
                    detail = " drdy_events=" + std::to_string(diag.drdy_events) +
                        " drdy_missed=" + std::to_string(diag.drdy_missed) +
                        " drdy_late=" + std::to_string(diag.drdy_late) +
                        " model_records=" + std::to_string(diag.model_records) +
                        " valid_records=" + std::to_string(s.valid_records) +
                        " warmup=" + std::to_string(s.warmup) +
                        " last_reason=" + std::to_string(diag.last_reason);
                } catch (const std::exception&) {
                    detail = " trace=unavailable";
                }
            }
            throw ProtocolError(std::string("Native IMU ") + (seal ? "seal" : "start") +
                " rejected: generation=" + std::to_string(s.generation) +
                " flags=" + std::to_string(s.flags) + " divisor=" + std::to_string(s.divisor) +
                " read_errors=" + std::to_string(s.read_errors) +
                " fifo_overflows=" + std::to_string(s.fifo_overflows) +
                " device_drops=" + std::to_string(s.queue_drops) +
                " host_drops=" + std::to_string(t_.stats().queue_dropped - c->dropped_at_start) + detail);
        }
        c->generation = s.generation;
        // Never hold the dispatch mutex across a synchronous device request.
        if (c->profile && (s.flags & flag::Ready)) {
            const auto actual = read_config(s.generation);
            const auto& p = *c->profile;
            const auto& a = actual.profile;
            const int auto_filter = c->divisor == 1 ? 0 : c->divisor <= 3 ? 2 : c->divisor <= 8 ? 3 : 4;
            if (actual.session != s.session || actual.divisor != c->divisor ||
                a.accel_g != p.accel_g || a.gyro_dps != p.gyro_dps ||
                a.accel_dlpf != (p.accel_dlpf < 0 ? auto_filter : p.accel_dlpf) ||
                a.gyro_dlpf != (p.gyro_dlpf < 0 ? auto_filter : p.gyro_dlpf))
                throw ProtocolError("Requested IMU settings differ from readback");
        }
        {
            std::lock_guard<std::mutex> lock(c->mu);
            if (c->bad || (seal && c->count > s.valid_records))
                throw ProtocolError("Native IMU format, scale, sequence, session or timestamp discontinuity: generation=" +
                    std::to_string(s.generation) + " device_first=" + std::to_string(s.first_seq) +
                    " host_first=" + std::to_string(c->first_seq) + " host_last=" +
                    std::to_string(c->last_seq) + " received=" + std::to_string(c->count) +
                    " ack_timeouts=" + std::to_string(t_.stats().ack_timeouts));
            if ((s.flags & flag::Ready) && c->count) {
                if (c->session != s.session || c->first_seq != s.first_seq || c->first_us != s.first_us)
                    throw ProtocolError("Native IMU first record mismatch: generation=" +
                        std::to_string(s.generation) + " device_seq=" + std::to_string(s.first_seq) +
                        " host_seq=" + std::to_string(c->first_seq) + " device_us=" +
                        std::to_string(s.first_us) + " host_us=" + std::to_string(c->first_us) +
                        " device_session=" + std::to_string(s.session) +
                        " host_session=" + std::to_string(c->session) + " ack_timeouts=" +
                        std::to_string(t_.stats().ack_timeouts));
                if (!seal) return s;
                if (c->count == s.valid_records && s.published == s.valid_records) {
                    if (s.last_us != c->last_us || s.last_seq != c->last_seq)
                        throw ProtocolError("Native IMU tail mismatch");
                    return s;
                }
            }
        }
        if (steady_clock::now() >= deadline)
            throw ProtocolError("Native IMU readiness or tail drain timed out");
        std::this_thread::sleep_for(milliseconds(5));
        s = query_native_(false, c->generation);
    }
}

ImuSample IMU::decode(const std::uint8_t* payload, std::size_t len) {
    if (len == sizeof(protocol::ImuDataV3)) return decode_v3(payload, len);
    ImuSample s{};
    s.host_time = std::chrono::steady_clock::now();
    s.raw       = protocol::decode_imu(payload, len == 44 ? 28 : len);

    s.mcu_timestamp_us = s.raw.timestamp_us;
    if (len == 44) {
        s.mcu_timestamp_us = read64(payload + 28);
        s.boot_session_id = read64(payload + 36);
        s.timestamp_is_64bit = true;
        if (!s.boot_session_id || uint32_t(s.mcu_timestamp_us) != s.raw.timestamp_us)
            throw ProtocolError("IMU V2: invalid session or inconsistent timestamp");
    }
    s.valid_flag       = s.raw.valid_flag;
    s.seq              = s.raw.seq;

    s.accel_mps2 = {
        s.raw.accel_x * kMgToMps2,
        s.raw.accel_y * kMgToMps2,
        s.raw.accel_z * kMgToMps2,
    };
    s.gyro_radps = {
        s.raw.gyro_x * kCdpsToRps,
        s.raw.gyro_y * kCdpsToRps,
        s.raw.gyro_z * kCdpsToRps,
    };
    s.mag_uT = {
        s.raw.mag_x * kCuTtoUT,
        s.raw.mag_y * kCuTtoUT,
        s.raw.mag_z * kCuTtoUT,
    };
    s.temperature_c = s.raw.temperature * kCdegToDeg;
    return s;
}

ImuSampleV3 IMU::decode_v3(const uint8_t* p, std::size_t n) {
    return decode_v3(p, n, false);
}

ImuSampleV3 IMU::decode_v3(const uint8_t* p, std::size_t n, bool chip_mask) {
    if (!p || n != sizeof(protocol::ImuDataV3) || p[56] > 3 || p[57] > 3)
        throw ProtocolError("Invalid IMU V3 size or full-scale code");
    ImuSampleV3 s{};
    static_cast<ImuSample&>(s) = decode(p, 44);
    s.accel_fs = p[56];
    s.gyro_fs = p[57];
    const float a = float(2u << s.accel_fs) * 9.80665f / 32768.f;
    const float g = float(250u << s.gyro_fs) * float(M_PI) / (32768.f * 180.f);
    // Counts already have the firmware's axis transform. Read unaligned LE.
    const auto axis = [](const uint8_t* b) {
        const int v = b[0] | (int(b[1]) << 8);
        return int16_t(v >= 32768 ? v - 65536 : v);
    };
    const auto endpoint = [](int16_t v) { return v == INT16_MIN || v == INT16_MAX; };
    for (unsigned i = 0; i < 3; ++i) {
        s.accel_raw[i] = axis(p + 44 + 2*i);
        s.gyro_raw[i] = axis(p + 50 + 2*i);
        s.accel_mps2[i] = s.accel_raw[i] * a;
        s.gyro_radps[i] = s.gyro_raw[i] * g;
        if (endpoint(s.accel_raw[i])) s.saturation_mask |= uint8_t(1u << i);
        if (endpoint(s.gyro_raw[i])) s.saturation_mask |= uint8_t(8u << i);
    }
    const auto reported = uint8_t((s.valid_flag >> 8) & 0x3f);
    if (chip_mask || reported) s.saturation_mask = reported;
    return s;
}

ImuSample IMU::Timeline::decode(const uint8_t* p, std::size_t n,
                              std::chrono::steady_clock::time_point arrival) {
    auto s = IMU::decode(p, n);
    stamp(s, arrival);
    return s;
}

void IMU::Timeline::stamp(ImuSample& s, std::chrono::steady_clock::time_point arrival) {
    s.host_time = arrival;
    if (seen_) {
        const auto gap = std::chrono::duration_cast<std::chrono::microseconds>(s.host_time - host_).count();
        if (s.timestamp_is_64bit) {
            s.timestamp_discontinuity = session_ != s.boot_session_id;
            if (!s.timestamp_discontinuity && s.mcu_timestamp_us < last_time_) {
                s.timestamp_valid = false;
                s.timestamp_discontinuity = true;
                return; // stale frame: do not move the high-water mark
            }
            legacy_faulted_ = false;
        } else {
            const uint32_t delta = s.raw.timestamp_us - raw_;
            const uint16_t seq_delta = uint16_t(s.seq - seq_);
            // Legacy cannot prove boot identity or reconstruct arbitrary gaps.
            // Never turn a historical 17-second DWT reset into a 71-minute wrap.
            bool ambiguous = legacy_faulted_ || session_ != 0 || gap < 0 || gap >= INT32_MAX ||
                             delta >= INT32_MAX || seq_delta >= 0x8000U;
            if (s.raw.timestamp_us < raw_)
                ambiguous |= raw_ < 0xf0000000U || s.raw.timestamp_us > 0x0fffffffU ||
                             seq_delta == 0 || uint64_t(delta) > uint64_t(gap) + 2000000ULL;
            s.timestamp_valid = !ambiguous;
            s.timestamp_discontinuity = ambiguous;
            legacy_faulted_ = ambiguous;
            if (!ambiguous) s.mcu_timestamp_us = last_time_ + delta;
        }
    }
    seen_ = true;
    last_time_ = s.mcu_timestamp_us;
    raw_ = s.raw.timestamp_us;
    seq_ = s.seq;
    session_ = s.boot_session_id;
    host_ = s.host_time;
}

uint16_t IMU::negotiate_time(std::chrono::milliseconds timeout) {
    std::random_device random;
    uint64_t nonce = (uint64_t(random()) << 32) ^ uint64_t(random());
    if (!nonce) nonce = 1;
    std::vector<uint8_t> request(8);
    for (unsigned i = 0; i < 8; ++i) request[i] = uint8_t(nonce >> (8 * i));
    bus::AckResponse ack;
    try {
        ack = t_.send_cmd(protocol::Cmd::TimeSession, request, timeout);
    } catch (const NackError& e) {
        if (e.code() == uint8_t(protocol::ErrorCode::InvalidCmd)) return protocol::StreamSrc::Imu;
        throw;
    }
    const auto error = bus::ack_error_code(ack);
    if (error == protocol::ErrorCode::InvalidCmd) return protocol::StreamSrc::Imu;
    if (error != protocol::ErrorCode::Ok || ack.data.size() != 16 || !read64(ack.data.data() + 8))
        throw ProtocolError("Invalid IMU time-session response");
    return protocol::StreamSrc::ImuV2;
}

ImuSample IMU::read_once(std::chrono::milliseconds timeout) {
    std::lock_guard<std::mutex> lock(read_mutex_);
    const auto cmd = negotiate_time(timeout) == protocol::StreamSrc::ImuV2
                   ? protocol::Cmd::GetImuV2 : protocol::Cmd::GetImu;
    auto ack = t_.send_cmd(cmd, {}, timeout);
    if (ack.is_nack) {
        throw ProtocolError(std::string("IMU::read_once NACK: ") +
                            protocol::to_string(ack.error_code));
    }
    if (ack.data.size() != (cmd == protocol::Cmd::GetImuV2 ? 44U : 28U))
        throw ProtocolError("IMU response does not match negotiated format");
    return polling_time_.decode(ack.data.data(), ack.data.size(), ack.receive_time);
}

ImuSampleV3 IMU::read_once_v3(std::chrono::milliseconds timeout) {
    std::lock_guard<std::mutex> lock(read_mutex_);
    if (negotiate_time(timeout) != protocol::StreamSrc::ImuV2)
        throw ProtocolError("IMU V3 requires a boot session");
    auto ack = t_.send_cmd(protocol::Cmd::GetImuV3, {}, timeout);
    if (ack.is_nack) throw ProtocolError("IMU V3 read refused");
    auto sample = decode_v3(ack.data.data(), ack.data.size(), chip_mask_->load());
    polling_time_.stamp(sample, ack.receive_time);
    return sample;
}

IMU::SubId IMU::on_data_v3(std::function<void(const ImuSampleV3&)> cb) {
    auto timeline = std::make_shared<Timeline>();
    return t_.subscribe(protocol::Cmd::GetImuV3, [cb = std::move(cb), timeline, mask = chip_mask_](const bus::Frame& f) {
        try {
            auto sample = IMU::decode_v3(f.payload.data(), f.payload.size(), mask->load());
            timeline->stamp(sample, f.receive_time);
            cb(sample);
        } catch (...) {} // Same dispatcher isolation as on_data().
    });
}

IMU::SubId IMU::on_data(Callback cb) {
    struct SubscriptionState {
        Timeline timeline;
        std::vector<uint8_t> last_payload;
    };
    auto state = std::make_shared<SubscriptionState>();
    auto callback = [cb = std::move(cb), state](const bus::Frame& f) {
            // Dispatcher thread context, not the reader -- Transport keeps
            // user code off the read path on purpose. decode() may throw on a
            // malformed frame; preserve the component's existing policy of
            // dropping malformed frames and containing callback exceptions.
            try {
                if (f.payload.size() != (f.cmd == protocol::Cmd::GetImuV3 ? 58U :
                                         f.cmd == protocol::Cmd::GetImuV2 ? 44U : 28U))
                    throw ProtocolError("IMU stream format mismatch");
                // Legacy devices may send the identical cache at 1000 Hz
                // although acquisition is 100 Hz. Do not integrate it twice.
                // The payload includes seq, timestamp and session, so equal
                // at-rest sensor values with new metadata still pass. Native
                // V3 on_data_v3 performs no payload deduplication at all.
                if (f.payload == state->last_payload) return;
                auto sample = state->timeline.decode(f.payload.data(), f.payload.size(), f.receive_time);
                state->last_payload = f.payload;
                cb(sample);
            } catch (...) {}
        };
    std::lock_guard<std::mutex> lock(subscriptions_mutex_);
    auto legacy = t_.subscribe(protocol::Cmd::GetImu, callback);
    try {
        auto v2 = t_.subscribe(protocol::Cmd::GetImuV2, callback);
        try {
            auto v3 = t_.subscribe(protocol::Cmd::GetImuV3, callback);
            try { subscriptions_.emplace(legacy, std::array<SubId, 2>{v2, v3}); }
            catch (...) { t_.unsubscribe(v3); throw; }
        }
        catch (...) { t_.unsubscribe(v2); throw; }
    } catch (...) { t_.unsubscribe(legacy); throw; }
    return legacy;
}

void IMU::off(SubId id) {
    std::lock_guard<std::mutex> lock(subscriptions_mutex_);
    auto it = subscriptions_.find(id);
    if (it != subscriptions_.end()) {
        for (auto sub : it->second) t_.unsubscribe(sub);
        subscriptions_.erase(it);
    }
    t_.unsubscribe(id);
}

static void validate_corrected(const ImuCorrected& result) {
    if(!result.session || !result.timestamp || (result.applied&~14) || (result.valid&3)!=3 ||
       (result.saturation&~63) || ((result.applied&8) && (!(result.applied&6) || !(result.valid&8) ||
          !std::isfinite(result.temperature) || result.temperature < -40 || result.temperature > 85)))
        throw ProtocolError("Invalid compensated IMU sample");
    for(float v:result.si) if(!std::isfinite(v)) throw ProtocolError("Nonfinite compensated sample");
}

ImuCorrected IMU::read_corrected() {
    auto ack=t_.send_cmd(protocol::Cmd::ImuCorrected,{},std::chrono::milliseconds(250));
    if(ack.is_nack || ack.data.size()!=sizeof(ImuCorrected)) throw ProtocolError("Corrected sample unavailable");
    ImuCorrected result{};
    std::memcpy(&result,ack.data.data(),sizeof(result));
    validate_corrected(result);
    return result;
}

ImuCapabilities IMU::decode_capabilities(const std::vector<uint8_t>& payload) {
    ImuCapabilities c{};
    if (payload.size() != sizeof(c)) throw ProtocolError("IMU capabilities size");
    std::memcpy(&c, payload.data(), sizeof(c));
    if (c.version != 1 || (c.role != 1 && c.role != 2) || c.frame_bytes != 58 || c.capture > 1 ||
        c.divisors != 11 || c.max_batch != (c.role == 1 ? 8 : 6) || c.base_hz != 1125 ||
        c.mag_hz != 100 || c.accel_mask != 15 || c.gyro_mask != 15 ||
        (c.features & 127) != 127 || c.reserved[0] || c.reserved[1])
        throw ProtocolError("Invalid IMU capabilities");
    for (unsigned i = 0; i < c.divisors; ++i) {
        if (!c.accel_dlpf[i] || !c.gyro_dlpf[i]) throw ProtocolError("Empty IMU filter selection");
        for (int f = 0; f < 8; ++f) {
            try {
                if (c.accel_dlpf[i] & (1 << f)) ImuProfile{8, 2000, f, -1}.validate(i + 1);
                if (c.gyro_dlpf[i] & (1 << f)) ImuProfile{8, 2000, -1, f}.validate(i + 1);
            } catch (const IoError&) {
                throw ProtocolError("Unsafe IMU filter selection");
            }
        }
    }
    return c;
}

std::optional<ImuCapabilities> IMU::probe_capabilities_(
    const std::optional<protocol::FirmwareVersion>& version) {
    // Avoid sending an unknown calibration subcommand to pre-native firmware.
    // Only the descriptor can tell us whether a zero V3 mask is authoritative.
    if (version && version->major == 1 &&
        (version->minor < 3 || (version->minor == 3 && version->patch < 4)))
        return std::nullopt;
    return capabilities();
}

std::optional<ImuCapabilities> IMU::capabilities() {
    using protocol::ErrorCode;
    try {
        auto ack = t_.send_cmd(protocol::Cmd::ImuCalibration, {1,10}, std::chrono::milliseconds(250),
                               bus::RetryMode::Once);
        auto code = bus::ack_error_code(ack);
        if (code == ErrorCode::InvalidCmd || code == ErrorCode::InvalidParam) return std::nullopt;
        if (code != ErrorCode::Ok) throw NackError("IMU capabilities refused", uint8_t(code));
        auto caps = decode_capabilities(ack.data);
        *chip_mask_ = (caps.features & (1u << 10)) != 0;
        return caps;
    } catch (const NackError& e) {
        if (e.code() == uint8_t(ErrorCode::InvalidCmd) || e.code() == uint8_t(ErrorCode::InvalidParam))
            return std::nullopt;
        throw;
    }
}

template<class Mount>
static Mount decode_extrinsic(const std::vector<uint8_t>& payload, uint8_t schema,
                               float (Mount::*position)[3], float (Mount::*rotation)[4]) {
    Mount m{};
    if (payload.size() != sizeof(m)) throw ProtocolError("IMU mount size");
    std::memcpy(&m, payload.data(), sizeof(m));
    if (m.schema != schema) throw ProtocolError("IMU mount schema unsupported");
    if ((m.role != 1 && m.role != 2) || (m.side != 1 && m.side != 2) ||
        m.axes != 1 || m.source != 1)
        throw ProtocolError("Invalid IMU mount header");
    for (float v : m.*position)
        if (!std::isfinite(v)) throw ProtocolError("Nonfinite IMU mount translation");
    double norm2 = 0.0;
    for (float v : m.*rotation) {
        if (!std::isfinite(v)) throw ProtocolError("Nonfinite IMU mount rotation");
        norm2 += static_cast<double>(v) * static_cast<double>(v);
    }
    if (std::abs(norm2 - 1.0) > 1e-3)
        throw ProtocolError("Invalid IMU mount rotation");
    return m;
}

ImuMount IMU::decode_mount(const std::vector<uint8_t>& payload) {
    return decode_extrinsic(payload, 2, &ImuMount::t_imu_optical_m, &ImuMount::q_imu_from_optical);
}

ImuBaseMount IMU::decode_base_mount(const std::vector<uint8_t>& payload) {
    return decode_extrinsic(payload, 1, &ImuBaseMount::t_base_imu_m, &ImuBaseMount::q_base_from_imu);
}

std::optional<std::vector<uint8_t>> IMU::query_mount_(uint8_t op) {
    using protocol::ErrorCode;
    try {
        auto ack = t_.send_cmd(protocol::Cmd::ImuCalibration, {1,op}, std::chrono::milliseconds(250),
                               bus::RetryMode::Once);
        auto code = bus::ack_error_code(ack);
        if (code == ErrorCode::InvalidCmd || code == ErrorCode::InvalidParam) return std::nullopt;
        if (code != ErrorCode::Ok) throw NackError("IMU mount refused", uint8_t(code));
        return ack.data;
    } catch (const NackError& e) {
        if (e.code() == uint8_t(ErrorCode::InvalidCmd) || e.code() == uint8_t(ErrorCode::InvalidParam))
            return std::nullopt;
        throw;
    }
}

std::optional<ImuMount> IMU::read_mount() {
    auto data = query_mount_(11);
    if (!data) return std::nullopt;
    if (!data->empty() && data->front() == 1) {
        (void)decode_base_mount(*data);
        return std::nullopt;
    }
    return decode_mount(*data);
}

std::optional<ImuBaseMount> IMU::read_base_mount() {
    if (auto data = query_mount_(14)) return decode_base_mount(*data);
    // Earlier RCs used the same opcode as the released optical query.
    auto data = query_mount_(11);
    if (!data) return std::nullopt;
    if (!data->empty() && data->front() == 2) {
        (void)decode_mount(*data);
        return std::nullopt;
    }
    return decode_base_mount(*data);
}

ImuPaired IMU::decode_paired(const std::vector<uint8_t>& payload) {
    ImuPaired p{};
    if (payload.size() != sizeof(p)) throw ProtocolError("IMU paired size");
    std::memcpy(&p, payload.data(), sizeof(p));
    validate_corrected(p.value);
    if (p.version != 1 || p.reason > ImuReason::TemperatureRange ||
        (p.reason == ImuReason::Applied) != bool(p.value.applied) ||
        p.accel_fs > 3 || p.gyro_fs > 3 || p.divisor > 11 ||
        p.reserved[0] || p.reserved[1] || p.reserved[2] ||
        (p.value.valid & ~15u) ||
        ((p.reason == ImuReason::Pending || p.reason == ImuReason::StorageError) && p.revision) ||
        (p.reason == ImuReason::TemperatureInvalid && (p.value.valid & 8)) ||
        (p.reason == ImuReason::TemperatureRange && !(p.value.valid & 8)) ||
        ((p.value.valid & 8) && (!std::isfinite(p.value.temperature) ||
            p.value.temperature < -40 || p.value.temperature > 85)))
        throw ProtocolError("Invalid paired IMU evidence");
    for (auto b : p.value.reserved)
        if (b) throw ProtocolError("Unknown paired IMU layout");
    for (int i = 0; i < 6; ++i) {
        // Only X is negated. Both -32768 and -32767 can produce +32767.
        if (i % 3 == 0 && p.raw[i] == INT16_MAX) continue;
        const bool rail = p.raw[i] == INT16_MIN || p.raw[i] == INT16_MAX;
        if (rail != bool(p.value.saturation & (1u << i)))
            throw ProtocolError("Paired IMU saturation mismatch");
    }
    return p;
}

ImuPaired IMU::read_paired() {
    auto ack = t_.send_cmd(protocol::Cmd::ImuCorrected, {1}, std::chrono::milliseconds(250),
                           bus::RetryMode::Once);
    if (ack.is_nack) throw NackError("IMU pair unavailable", uint8_t(ack.error_code));
    return decode_paired(ack.data);
}

ImuCalibrationState IMU::get_calibration() {
    if (negotiate_time() != protocol::StreamSrc::ImuV2)
        throw ProtocolError("IMU transaction needs boot session");
    return calibration_transaction(ImuAction::Read, {});
}

ImuCalibrationState IMU::calibration_transaction(ImuAction action, ImuCalibrationKey key,
                                                  const ImuCalibrationRecord* record) {
    std::vector<uint8_t> payload{1};
    if (action != ImuAction::Read) {
        const bool gyro = key.groups == kImuGyroOnly;
        if ((gyro && action != ImuAction::StaticGyro && action != ImuAction::Verify &&
             action != ImuAction::Commit && action != ImuAction::Abort) ||
            (!gyro && action == ImuAction::StaticGyro) ||
            action > ImuAction::StaticGyro || key.version != 1 || !key.transaction || !key.session ||
            !key.groups || key.groups > kImuGyroOnly || ((action == ImuAction::Stage) != (record != nullptr)))
            throw ProtocolError("Invalid IMU calibration transaction");
        key.action = static_cast<uint8_t>(action);
        payload.resize(sizeof(key) + (record ? sizeof(*record) : 0));
        std::memcpy(payload.data(), &key, sizeof(key));
        if (record) std::memcpy(payload.data()+sizeof(key), record, sizeof(*record));
    }
    auto ack = t_.send_cmd(protocol::Cmd::ImuCalibration, payload,
                           std::chrono::milliseconds(action==ImuAction::Read ? 1000 : 16000),
                           bus::RetryMode::Once);
    if (ack.is_nack)
        throw NackError(std::string("IMU calibration refused: ")+protocol::to_string(ack.error_code),
                        static_cast<uint8_t>(ack.error_code));
    if (ack.data.size()!=sizeof(ImuCalibrationState))
        throw ProtocolError("IMU calibration result unknown: invalid length");
    ImuCalibrationState state{};
    std::memcpy(&state,ack.data.data(),sizeof(state));
    const auto& k=state.key;
    if (k.version!=1 || k.action>2 || !k.role || k.role>2 || !k.session || k.groups>kImuGyroOnly ||
        (action!=ImuAction::Read && (k.role!=key.role || k.session!=key.session ||
                                      std::memcmp(k.uid,key.uid,sizeof(k.uid)))))
        throw ProtocolError("IMU calibration identity or version mismatch");
    if ((state.flags & ~15u) || bool(k.transaction)!=bool(k.groups) || bool(k.action)!=bool(k.groups) ||
        std::all_of(k.uid,k.uid+12,[](auto b){return !b;}) ||
        std::all_of(k.uid,k.uid+12,[](auto b){return b==255;}))
        throw ProtocolError("Invalid IMU calibration state or UID");
    if (action==ImuAction::Commit || action==ImuAction::Provision) {
        if (k.revision != key.revision+1 || state.last_commit!=key.transaction || !(state.flags&1) ||
            (action==ImuAction::Provision && !(state.flags&8)))
            throw ProtocolError("IMU save unconfirmed");
    } else if (action!=ImuAction::Read) {
        const auto phase=action==ImuAction::Abort ? 0 : action==ImuAction::Verify ? 2 : 1;
        if(k.revision!=key.revision || k.action!=phase ||
           (phase && (k.transaction!=key.transaction || k.groups!=key.groups)))
            throw ProtocolError("IMU candidate mismatch");
    }
    return state;
}

void IMU::calibration_step(uint8_t action, std::chrono::milliseconds timeout) {
    auto ack = t_.send_cmd(protocol::Cmd::SetImuCal, {action}, timeout,
                           bus::RetryMode::Once);
    if (ack.is_nack) {
        const char* step = action == 1 ? "start" : action == 2 ? "cancel" : "save";
        throw NackError(std::string("IMU::calibrate_accel_gyro ") + step + " NACK: " +
                            protocol::to_string(ack.error_code), static_cast<uint8_t>(ack.error_code));
    }
}

void IMU::calibrate_accel_gyro(std::chrono::milliseconds timeout) {
    begin_accel_gyro(timeout);
    try {
        save_accel_gyro(timeout);
    } catch (const NackError&) {
        // A definite refusal leaves the preview active. Preserve the original
        // error even if the device also refuses rollback. Timeout is ambiguous.
        try { cancel_accel_gyro(timeout); } catch (...) {}
        throw;
    }
}

void IMU::start_mag_calibration(std::chrono::milliseconds timeout) {
    auto ack = t_.send_cmd(protocol::Cmd::SetImuMagCal, {0x01}, timeout, bus::RetryMode::Once);
    if (ack.is_nack) {
        throw ProtocolError(std::string("IMU::start_mag_calibration NACK: ") +
                            protocol::to_string(ack.error_code));
    }
}

void IMU::stop_mag_calibration(std::chrono::milliseconds timeout) {
    auto ack = t_.send_cmd(protocol::Cmd::SetImuMagCal, {0x02}, timeout, bus::RetryMode::Once);
    if (ack.is_nack) {
        throw ProtocolError(std::string("IMU::stop_mag_calibration NACK: ") +
                            protocol::to_string(ack.error_code));
    }
}

void IMU::set_mag_calibration(const std::array<float, 3>& hard_iron,
                              const std::array<float, 9>& soft_iron_row_major,
                              std::chrono::milliseconds timeout) {
    for (float value : hard_iron)
        if (!std::isfinite(value) || std::abs(value) > 4800.f)
            throw ProtocolError("Invalid magnetometer hard iron");
    const auto& m = soft_iron_row_major;
    for (float value : m)
        if (!std::isfinite(value) || std::abs(value) > 10.f)
            throw ProtocolError("Invalid magnetometer soft iron");
    const float det = m[0]*(m[4]*m[8]-m[5]*m[7]) - m[1]*(m[3]*m[8]-m[5]*m[6])
                    + m[2]*(m[3]*m[7]-m[4]*m[6]);
    if (!(det > 1e-6f)) throw ProtocolError("Degenerate or reflected magnetometer matrix");
    protocol::ImuMagCal cal{};
    cal.hard_iron[0] = hard_iron[0];
    cal.hard_iron[1] = hard_iron[1];
    cal.hard_iron[2] = hard_iron[2];
    // soft_iron_row_major[r*3 + c] -> cal.soft_iron[r][c]
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            cal.soft_iron[r][c] = soft_iron_row_major[r * 3 + c];
        }
    }
    auto ack = t_.send_cmd(protocol::Cmd::SetImuMagCal,
                           protocol::encode(cal), timeout, bus::RetryMode::Once);
    if (ack.is_nack) {
        throw ProtocolError(std::string("IMU::set_mag_calibration NACK: ") +
                            protocol::to_string(ack.error_code));
    }
}

}  // namespace xense::taccap
