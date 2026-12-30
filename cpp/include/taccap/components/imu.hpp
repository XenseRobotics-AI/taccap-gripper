// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
//
// IMU component: typed wrapper around Cmd::GetImu (one-shot read) and
// FrameType::DATA frames carrying ImuData (continuous stream after
// LeaderGripper::start_streaming()).
//
// Unit conversions applied here so callers see SI-friendly values (m/s²,
// rad/s, µT, °C). Raw fixed-point fields stay accessible via raw().

#pragma once

#include <taccap/bus/transport.hpp>
#include <taccap/protocol/payloads.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

namespace xense::taccap {

struct ImuSample {
    // Wall-clock(-ish) host receive time. Useful for cross-stream alignment
    // since the MCU's `timestamp_us` is relative to its own boot.
    std::chrono::steady_clock::time_point host_time;

    uint64_t mcu_timestamp_us;   // V2/V3: exact capture time in the boot epoch.
    uint64_t boot_session_id{};  // V2/V3: nonzero, constant per boot. Legacy: 0.
    bool timestamp_is_64bit{};   // True for V2/V3 device timestamps.
    bool timestamp_valid{true};  // False on ambiguous legacy discontinuities.
    bool timestamp_discontinuity{}; // New boot / ambiguous jump; reset estimators.
    uint16_t valid_flag;         // protocol::ImuValid::* bits
    uint16_t seq;                // MCU-side packet sequence

    // V3 SI values use full counts. Parentheses below describe V1/V2.
    std::array<float, 3> accel_mps2;   // m/s²    (raw mg → mg * 0.001 * 9.80665)
    std::array<float, 3> gyro_radps;   // rad/s   (raw 0.01 dps → * 0.01 * π/180)
    std::array<float, 3> mag_uT;       // µT      (raw 0.01 µT → * 0.01)
    float                temperature_c;// °C      (raw 0.01 °C → * 0.01)

    // Legacy prefix only. Use the SI fields for full-scale V3 data.
    protocol::ImuData raw;
};

// Counts already use the device axes. Inherited raw is the legacy prefix
// (including its clipped gyro). The SI fields use the full counts below.
struct ImuSampleV3 : ImuSample {
    std::array<int16_t, 3> accel_raw{}, gyro_raw{};
    uint8_t accel_fs{}, gyro_fs{};
    uint8_t saturation_mask{}; // Endpoints: bits 0..2 accel XYZ, 3..5 gyro XYZ
};

// Public ranges are physical units, not register codes. -1 selects the
// firmware's divider-dependent low pass filter for that sensor.
struct ImuProfile {
    unsigned accel_g = 8, gyro_dps = 2000;
    int accel_dlpf = -1, gyro_dlpf = -1;
    void validate(unsigned divisor) const;
};

struct ImuReadback {
    ImuProfile profile;  // resolved settings, never auto
    unsigned divisor{};
    uint32_t generation{};
    uint64_t session{}, sample_us{}, mag_us{};
    std::array<int16_t,3> mag_raw{}; // device axes before compensation
    std::array<float,3> mag_uT{};    // full field, compensated
    uint8_t mag_status{};
    uint8_t saturation_mask{}; // 0x61 sample, not the cached magnetic reading
    // Cached validity for 0x61 compatibility. Not a new-conversion indicator.
    bool mag_valid() const { return mag_us != 0 && !(mag_status & 8); }
    bool mag_fresh(uint64_t max_age_us = 30000) const {
        return mag_valid() && sample_us >= mag_us && sample_us - mag_us <= max_age_us;
    }
};

struct MagSample {
    uint32_t index{};    // zero-based in this generation, independent of V3 seq
    uint64_t time_us{};  // MCU observation, not UTC or ADC conversion time
    std::array<int16_t, 3> raw{};
    std::array<float, 3> uT{};  // device axes, before hard/soft iron
    uint8_t status{};
};

struct MagBatch {
    uint32_t generation{}, first{}, published{}, observations{}, dropped{};
    uint32_t dor{}, hofl{}, bus_errors{}, incomplete{}, polls{};
    uint32_t age_count{}, age_over_20ms{}, max_age_us{};
    uint64_t session{}, poll_us{}, latest_us{};
    uint8_t divisor{}, mode{}, slv0_ctrl{}, delay_ctrl{}, status{};
    bool sealed{}, fault{};  // aggregate retained for existing consumers
    uint8_t fault_flags{};   // 0x04 native stream, 0x08 magnetic history
    std::vector<MagSample> samples;
    uint32_t next_cursor() const { return first + static_cast<uint32_t>(samples.size()); }
    bool fresh(uint64_t max_age_us = 30000) const {
        return latest_us && poll_us >= latest_us && poll_us - latest_us <= max_age_us &&
               !(status & 8) && !fault;
    }
};

// Little-endian MCU protocol. Raw offsets are chip-axis trims, not SI biases.
#pragma pack(push, 1)
struct ImuCompensation {
    uint8_t flags, divisor, accel_fs, gyro_fs, accel_filter, gyro_filter, reserved[2];
    float low, high, bias[6], slope[6], matrix[2][9];
};
struct ImuCorrected {
    uint64_t timestamp, session;
    float si[6], temperature;
    uint16_t seq, valid;
    uint8_t applied, saturation, reserved[6];
};
static_assert(sizeof(ImuCorrected)==56);
enum class ImuReason : uint8_t {
    Applied, NoModel, Pending, StorageError, ProfileMismatch, TemperatureInvalid, TemperatureRange
};
struct ImuCapabilities {
    uint8_t version, role, frame_bytes, capture;
    uint32_t features;
    uint8_t accel_mask, gyro_mask, divisors, max_batch;
    uint16_t base_hz, mag_hz;
    uint8_t accel_dlpf[11], gyro_dlpf[11], reserved[2];
};
struct ImuPaired {
    ImuCorrected value;
    int16_t raw[6];
    uint32_t revision;
    uint8_t version;
    ImuReason reason;
    uint8_t accel_fs, gyro_fs, divisor, reserved[3];
};
// 0x6B {01 0B}: read-only model nominal IMU -> camera optical frame.
// Schema 2 stores the optical origin in the IMU/body frame and the optical
// orientation in the IMU frame (x y z w). Schema 1 was the older B->S reply
// and is rejected rather than mislabeled as optical.
struct ImuMount {
    uint8_t schema, role, side, axes;   // role 1 master/2 follower, side 1 L/2 R
    uint8_t model_version[3], source;   // source 1 nominal, not measured
    float t_imu_optical_m[3];
    float q_imu_from_optical[4];
};
// 0x6B {01 0E}, schema 1. Pre-release firmware used {01 0B} for this layout.
struct ImuBaseMount {
    uint8_t schema, role, side, axes;   // role 1 master/2 follower, side 1 L/2 R
    uint8_t model_version[3], source;   // source 1 nominal, not measured
    float t_base_imu_m[3];
    float q_base_from_imu[4];
};
static_assert(sizeof(ImuCapabilities)==40 && sizeof(ImuPaired)==80 &&
              sizeof(ImuMount)==36 && sizeof(ImuBaseMount)==36);
struct ImuCalibrationRecord {
    int16_t gyro[3], accel[3];
    uint8_t valid;
    float hard[3], soft[9];  // device axes, uT and row-major
    ImuCompensation model;
};
struct ImuCalibrationKey {
    uint8_t version, action, role, groups;
    uint8_t uid[12];
    uint64_t session, transaction;
    uint32_t revision;
};
struct ImuCalibrationState {
    ImuCalibrationKey key;
    uint64_t last_commit;
    uint32_t flags;
    ImuCalibrationRecord saved, active;
    int16_t factory_gyro[3], factory_accel[3];
    uint8_t factory_valid;
};
#pragma pack(pop)
static_assert(sizeof(ImuCalibrationState) == 455);
static_assert(sizeof(ImuCalibrationKey) == 36);
// Standalone group, never combined with AG, magnetics or a model.
inline constexpr uint8_t kImuGyroOnly = 8;
enum class ImuAction : uint8_t { Read=0, Stage=1, Static=2, Verify=3, Commit=4, Abort=5, Reset=6, Provision=7, Restore=8, StaticGyro=9 };

class IMU {
public:
    using SubId    = bus::Transport::SubscriptionId;
    using Callback = std::function<void(const ImuSample&)>;

    explicit IMU(bus::Transport& transport);

    // Generation zero identifies the build even before streaming. Older firmware
    // rejects this optional request and remains usable through the existing APIs.
    // Only request snapshots from the application thread, outside callbacks.
    // 0x6c is a separate latest-value view. V3 always keeps its raw counts.
    ImuCorrected read_corrected();
    // Missing descriptor on older firmware is explicit. Transport errors propagate.
    std::optional<ImuCapabilities> capabilities();
    // Read-only 0x6B {01 0B} nominal IMU -> camera optical extrinsic.
    // Older firmware without the query returns nullopt. No Flash write and
    // no transform is applied to samples.
    std::optional<ImuMount> read_mount();
    static ImuMount decode_mount(const std::vector<uint8_t>& payload);
    std::optional<ImuBaseMount> read_base_mount();
    static ImuBaseMount decode_base_mount(const std::vector<uint8_t>& payload);
    ImuPaired read_paired(); // atomic latest snapshot, not a stream
    static ImuPaired decode_paired(const std::vector<uint8_t>& payload);
    static ImuCapabilities decode_capabilities(const std::vector<uint8_t>& payload);
    // Exclusive stopped stream. Use the returned key with a fresh nonzero
    // transaction and group bits (1 trims, 2 field, 4 model). Stage/Static/
    // Reset/Restore -> Verify -> Commit. Abort before Commit only. On lost
    // ACK query last_commit and revision instead of replaying a Flash write.
    // Provision permanently designates the current record as factory baseline.
    ImuCalibrationState get_calibration();
    ImuCalibrationState calibration_transaction(ImuAction action, ImuCalibrationKey key,
                                                const ImuCalibrationRecord* record = nullptr);
    bool supports_profile();
    bool supports_mag_history();
    // Application thread only. Reads are idempotent within the retention
    // window. Check dropped and fault before accepting a continuous run.
    MagBatch read_mag_batch(uint32_t generation, uint64_t session, uint32_t cursor = 0);
    ImuReadback read_config(uint32_t generation);
    protocol::NativeImuTrace native_trace(uint32_t generation);

    // Explicit opt-in. A missing hardware backend never implies zero errors.
    protocol::ImuGuardTrace guard_trace(uint32_t generation);
    // Optional first-fault evidence. Older firmware can continue using guard_trace.
    protocol::ImuMagTrace mag_trace(uint32_t generation);
    protocol::ImuRepeatTrace repeat_trace(uint32_t generation);
    protocol::ImuAgStartup ag_startup(uint32_t generation);
    protocol::ImuMagIo mag_io(uint32_t generation);
    protocol::ImuMagStartup mag_startup(uint32_t generation);
    protocol::ImuPairTrace pair_trace(uint32_t generation);
    protocol::ImuCaptureTrace capture_trace(uint32_t generation);

    // Negotiate time format, then GetImu/GetImuV2. Timeout is per command
    // (plus transport retries). Throws on timeout / NACK / size mismatch.
    ImuSampleV3 read_once_v3(std::chrono::milliseconds timeout = std::chrono::milliseconds{100});
    ImuSample read_once(std::chrono::milliseconds timeout = std::chrono::milliseconds{100});
    // Read-only capability negotiation except for assigning a first-boot RAM
    // nonce. Repeated calls preserve the existing nonce. No flash writes.
    uint16_t negotiate_time(std::chrono::milliseconds timeout = std::chrono::milliseconds{500});

    // One tracker per subscription (and one for polling), so fan-out does not
    // consume another subscriber's reset notification. Legacy epochs are
    // relative to first observation, not guaranteed absolute boot uptime.
    class Timeline {
    public:
        ImuSample decode(const std::uint8_t*, std::size_t,
                         std::chrono::steady_clock::time_point arrival = std::chrono::steady_clock::now());
    private:
        friend class IMU;
        void stamp(ImuSample&, std::chrono::steady_clock::time_point);
        bool seen_{};
        // Legacy cannot establish a new boot epoch after an ambiguous jump.
        // Keep it invalid until a new tracker (subscription/instance) or V2/V3.
        bool legacy_faulted_{};
        uint64_t last_time_{}, session_{};
        uint32_t raw_{};
        uint16_t seq_{};
        std::chrono::steady_clock::time_point host_{};
    };

    // Subscribe to streaming DATA frames. The Transport keeps streaming
    // running independently — see LeaderGripper::start_streaming().
    SubId on_data(Callback cb);
    SubId on_data_v3(std::function<void(const ImuSampleV3&)> cb);
    void  off(SubId id);

    // Keep the IMU stationary, sensor Z up. Caller must stop the controller
    // and disable the motor first on followers. Cmd 0x25 actions 1 then 4:
    // firmware performs its static verification before we request persistence.
    // timeout applies to each command; timeout does NOT cancel device work.
    void calibrate_accel_gyro(std::chrono::milliseconds timeout = std::chrono::milliseconds{16000});

    // Separate phases allow independent host verification before Flash save.
    // Exclusive device ownership is required throughout the transaction.
    void begin_accel_gyro(std::chrono::milliseconds timeout = std::chrono::milliseconds{16000}) {
        calibration_step(1, timeout);
    }
    void cancel_accel_gyro(std::chrono::milliseconds timeout = std::chrono::milliseconds{16000}) {
        calibration_step(2, timeout);
    }
    void save_accel_gyro(std::chrono::milliseconds timeout = std::chrono::milliseconds{16000}) {
        calibration_step(4, timeout);
    }

    // V1.4 — write magnetometer hard-iron offsets + soft-iron correction
    // matrix to firmware (Cmd::SetImuMagCal, 0x26). `hard_iron` is the
    // 3-axis bias in µT; `soft_iron` is the 3×3 correction matrix in
    // ROW-major order (same layout the firmware stores after MotionCal).
    // Throws on NACK / timeout. Wire layout pinned by tests.
    void set_mag_calibration(const std::array<float, 3>& hard_iron,
                             const std::array<float, 9>& soft_iron_row_major,
                             std::chrono::milliseconds timeout = std::chrono::milliseconds{500});

    // Magnetometer calibration session (Cmd 0x26 with a 1-byte payload).
    // Historical followers NACK; capable followers require stopped/disabled
    // motors, restore the previous stream on finish, and expire after 180s.
    // The following stream-replacement semantics apply to leader firmware:
    //
    // start: the firmware flags calibration and STARTS AN IMU STREAM ON ITS OWN
    //   (separate mode, IMU only, rate code 5) so the host can collect raw
    //   magnetometer samples through on_data() while the gripper is rotated.
    //   It does not go through start_streaming(), so the gripper's own
    //   streaming state does not know about it.
    // stop:  stops that stream and clears the flag, discarding the session.
    //
    // Finish a session by fitting hard/soft iron on the host and calling
    // set_mag_calibration(): the firmware applies it, persists it, stops the
    // stream and clears the flag itself -- no stop needed after that.
    void start_mag_calibration(std::chrono::milliseconds timeout = std::chrono::milliseconds{500});
    void stop_mag_calibration(std::chrono::milliseconds timeout = std::chrono::milliseconds{500});

    // Decode a wire-format ImuData payload into an ImuSample. Public so
    // tests (and curious users) can exercise the unit conversion.
    static ImuSampleV3 decode_v3(const std::uint8_t* payload, std::size_t len);
    // Pass true when feature bit 10 is set. An all-zero mask is then authoritative.
    static ImuSampleV3 decode_v3(const std::uint8_t* payload, std::size_t len, bool chip_mask);
    static ImuSample decode(const std::uint8_t* payload, std::size_t len);

private:
    void calibration_step(uint8_t action, std::chrono::milliseconds timeout);
    friend class LeaderGripper;
    friend class FollowerGripper;
    // The dispatcher may finish a callback after IMU destruction.
    std::shared_ptr<std::atomic<bool>> chip_mask_ = std::make_shared<std::atomic<bool>>(false);
    void set_version_hint_(const protocol::FirmwareVersion& v) {
        // Known builds only. Explicit capability readback supersedes this hint.
        *chip_mask_ = v.major == 1 && v.minor == 3 &&
                      ((v.patch == 4 && v.build >= 9 && v.build <= 12) ||
                       ((v.patch == 5 || v.patch == 6) && v.build == 1));
    }
    std::optional<std::vector<uint8_t>> query_mount_(uint8_t op);
    struct Capture;
    std::shared_ptr<Capture> capture_;
    protocol::NativeImuStatus query_native_(bool seal, uint32_t generation);
    void prepare_native_(unsigned divisor, bool require_v3, const ImuProfile* profile);
    bus::AckResponse start_polled_(const protocol::StreamConfig& sc);
    bool native_v3_() const;
    void cancel_native_();
    protocol::NativeImuStatus await_native_(bool seal, unsigned timeout_ms);
    bus::Transport& t_;
    std::mutex read_mutex_, subscriptions_mutex_;
    Timeline polling_time_;
    std::unordered_map<SubId, std::array<SubId, 2>> subscriptions_;
};

}  // namespace xense::taccap
