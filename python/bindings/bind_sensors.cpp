// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
//
// pybind11 bindings: IMU / Encoder samples, Key, Led, SensorErrors
//
// Split out of the former single-file components.cpp. Pure move — see
// bindings_common.hpp for why the call order in bind_components() matters.

#include "bindings_common.hpp"
#include <algorithm>
#include <cstring>
#include <taccap/components/imu_evidence.hpp>
#include <taccap/components/imu_rate.hpp>


namespace xense::taccap::python {

template<class T> static T imu_packet(const py::bytes& raw) {
    const std::string bytes = raw;
    if (bytes.size() != sizeof(T)) throw py::value_error("Unexpected IMU payload length");
    T packet{};
    std::memcpy(&packet, bytes.data(), sizeof(packet));
    return packet;
}

void bind_sensors(py::module_& m) {
    using namespace xense::taccap;

    // ---- ImuSample / EncoderSample -------------------------------------
    py::class_<ImuSample>(m, "ImuSample",
        "One IMU reading, with the fixed-point wire values already converted to\n"
        "m/s^2, rad/s, uT and C.\n\n"
        "Handed out by IMU.read_once() and to IMU.on_data() subscribers.\n"
        "valid_flag says which groups this frame actually carries; check it before\n"
        "trusting one.")
        .def_property_readonly("host_time", [](const ImuSample& s) {
            return tp_to_seconds(s.host_time);
        }, "Host arrival time in seconds, on the host's monotonic clock -- directly\n"
           "comparable with time.monotonic(). The MCU timestamp counts from the\n"
           "MCU's own boot instead.")
        .def_readonly("mcu_timestamp_us", &ImuSample::mcu_timestamp_us,
                      "64-bit capture time in microseconds. Native V2/V3 boot epoch, or legacy observed epoch.")
        .def_readonly("boot_session_id", &ImuSample::boot_session_id,
                      "Nonzero V2/V3 boot identity; zero on legacy firmware. Changes after a reboot.")
        .def_readonly("timestamp_is_64bit", &ImuSample::timestamp_is_64bit,
                      "True for native V2/V3 timestamps, false for unfolded legacy timestamps.")
        .def_readonly("timestamp_valid", &ImuSample::timestamp_valid,
                      "False for ambiguous legacy jumps or reordered V2/V3 timestamps.")
        .def_readonly("timestamp_discontinuity", &ImuSample::timestamp_discontinuity,
                      "Reset time-dependent estimators when true; this is not a clock synchronization result.")
        .def_readonly("valid_flag",       &ImuSample::valid_flag,
                      "Bitmask of the groups this frame carries: 0x01 accel, 0x02 gyro,\n"
                      "0x04 mag, 0x08 temperature.")
        .def_readonly("seq",              &ImuSample::seq,
                      "MCU packet counter, 16-bit and wrapping. A gap means frames were lost.")
        .def_readonly("temperature_c",    &ImuSample::temperature_c)
        .def_property_readonly("accel_mps2", [](const ImuSample& s) { return make_vec3(s.accel_mps2); },
                               "Acceleration as a fresh (3,) float32 array, [x, y, z] in m/s^2.")
        .def_property_readonly("gyro_radps", [](const ImuSample& s) { return make_vec3(s.gyro_radps); },
                               "Angular rate as a fresh (3,) float32 array, [x, y, z] in rad/s.")
        .def_property_readonly("mag_uT",     [](const ImuSample& s) { return make_vec3(s.mag_uT); },
                               "Magnetic field as a fresh (3,) float32 array, [x, y, z] in uT.")
        .def("__repr__", [](const ImuSample& s) {
            char buf[160];
            std::snprintf(buf, sizeof(buf),
                "ImuSample(seq=%u, accel=[%.2f,%.2f,%.2f], gyro=[%.3f,%.3f,%.3f], temp=%.2fC)",
                s.seq, s.accel_mps2[0], s.accel_mps2[1], s.accel_mps2[2],
                s.gyro_radps[0], s.gyro_radps[1], s.gyro_radps[2], s.temperature_c);
            return std::string(buf);
        });

    py::class_<ImuSampleV3, ImuSample>(m, "ImuSampleV3",
        "Full-scale counts in device axes. SI values use counts, not the clipped legacy prefix.")
        .def_readonly("accel_raw", &ImuSampleV3::accel_raw)
        .def_readonly("gyro_raw", &ImuSampleV3::gyro_raw)
        .def_readonly("accel_fs", &ImuSampleV3::accel_fs, "Code 0..3 for +/-2/4/8/16 g.")
        .def_readonly("gyro_fs", &ImuSampleV3::gyro_fs, "Code 0..3 for +/-250/500/1000/2000 dps.")
        .def_readonly("saturation_mask", &ImuSampleV3::saturation_mask,
                      "Raw endpoint warning bits 0..2 accel XYZ, 3..5 gyro XYZ.");

    py::class_<EncoderSample>(m, "EncoderSample",
        "One encoder reading, from Encoder.read_once() or the encoder stream. On\n"
        "the leader this is the dedicated encoder hardware; on the follower the\n"
        "same telemetry also reaches you through the Motor component.\n\n"
        "position_rad is the user-facing angle and is clamped to >= 0 so a little\n"
        "post-zero drift does not read as motion past the stop; raw_position_rad\n"
        "keeps the unclamped firmware value for calibration and diagnostics.")
        .def_property_readonly("host_time", [](const EncoderSample& s) {
            return tp_to_seconds(s.host_time);
        }, "Host arrival time in seconds, on the host's monotonic clock -- directly\n"
           "comparable with time.monotonic(). The MCU timestamp counts from the\n"
           "MCU's own boot instead.")
        .def_readonly("mcu_timestamp_us", &EncoderSample::mcu_timestamp_us,
                      "MCU-side capture time, microseconds since the MCU booted.")
        // position_rad is the user-facing reading after SDK-side
        // normalisation: clamped to >= 0 to absorb small post-zero
        // drift. raw_position_rad exposes the unclamped firmware value
        // so calibration / diagnostic tooling can still see the drift.
        .def_readonly("position_rad",     &EncoderSample::position_rad,
                      "Jaw angle in radians, clamped to >= 0. raw_position_rad has the value\n"
                      "before the clamp.")
        .def_readonly("velocity_rad_s",   &EncoderSample::velocity_rad_s)
        // Normalized opening in [0, 1] (0 = fully closed, 1 = fully open).
        // float('nan') unless the Encoder has a position map installed —
        // LeaderGripper(normalize_position=True) does that automatically.
        // position_rad stays in radians either way.
        .def_readonly("position",         &EncoderSample::position,
                      "Normalized opening, 0 = closed, 1 = open. NaN unless a position map is\n"
                      "installed; LeaderGripper(normalize_position=True) installs one.")
        .def_property_readonly("raw_position_rad",
                               [](const EncoderSample& s) { return s.raw.position_rad; },
                               "Firmware's angle in radians, before the >= 0 clamp. A negative value\n"
                               "here is the drift that position_rad absorbs.")
        .def_property_readonly("raw_velocity_rad_s",
                               [](const EncoderSample& s) { return s.raw.velocity_rad_s; },
                               "Firmware's velocity in rad/s, exactly as received.")
        .def_readonly("status",           &EncoderSample::status,
                      "Encoder status bits: 0 = ok, 0x0001 error, 0x0002 overflow.")
        .def_readonly("seq",              &EncoderSample::seq,
                      "MCU packet counter, 16-bit and wrapping.")
        .def("__repr__", [](const EncoderSample& s) {
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                "EncoderSample(seq=%u, pos=%.4frad (raw=%.4f), vel=%.4frad/s, "
                "position=%.4f)",
                s.seq, s.position_rad, s.raw.position_rad, s.velocity_rad_s,
                s.position);
            return std::string(buf);
        });

    // ---- CameraFrame ----------------------------------------------------
    py::class_<CameraFrame>(m, "CameraFrame",
        "One captured frame and the host time it arrived.")
        .def_property_readonly("host_time", [](const CameraFrame& f) {
            return tp_to_seconds(f.host_time);
        }, "Time the frame came back from V4L2, in seconds on the host's monotonic\n"
           "clock -- comparable with time.monotonic().")
        .def_readonly("frame_index", &CameraFrame::frame_index,
                      "1-based counter of the frames this Camera has handed out. It never\n"
                      "skips, so it cannot be used to spot losses -- read\n"
                      "Camera.dropped_frames for those.")
        .def_property_readonly("image", [](const CameraFrame& f) { return mat_to_numpy(f.image); },
                               "The frame as a fresh (H, W, 3) uint8 array. It is a copy, so it stays\n"
                               "valid once the next frame arrives. Channel order follows the Camera's\n"
                               "color_mode, BGR by default. Shape (0, 0, 3) when the frame was empty\n"
                               "or not 8-bit 3-channel.");

    // ---- IMU ------------------------------------------------------------
    py::class_<ImuRatePlan>(m, "ImuRatePlan")
        .def_readonly("requested_hz", &ImuRatePlan::requested_hz)
        .def_readonly("nominal_hz", &ImuRatePlan::nominal_hz)
        .def_readonly("divisor", &ImuRatePlan::divisor)
        .def_property_readonly("native", &ImuRatePlan::native);
    m.def("resolve_imu_rate", [](py::object hz, const std::string& mode) {
        if (py::isinstance<py::bool_>(hz) || (!py::isinstance<py::int_>(hz) &&
            !py::isinstance<py::float_>(hz)))
            throw py::type_error("Expected a numeric rate in Hz");
        return resolve_imu_rate(hz.cast<double>(), mode);
    }, py::arg("hz"), py::arg("mode") = "native",
       "Choose an exact native ODR, minimum nominal ODR (at_least), or fixed output.");
    using Repeat = protocol::ImuRepeatTrace;
    py::class_<Repeat>(m, "ImuRepeatTrace")
        .def_readonly("version", &Repeat::version)
        .def_readonly("reason", &Repeat::reason)
        .def_readonly("flags", &Repeat::flags)
        .def_readonly("generation", &Repeat::generation)
        .def_readonly("session", &Repeat::session)
        .def_readonly("fault_us", &Repeat::fault_us)
        .def_readonly("warning_us", &Repeat::warning_us)
        .def_readonly("records", &Repeat::records)
        .def_readonly("duplicates", &Repeat::duplicates)
        .def_readonly("warnings", &Repeat::warnings)
        .def_readonly("equal_mask", &Repeat::equal_mask)
        .def_readonly("window_records", &Repeat::window_records)
        .def_readonly("window_duplicates", &Repeat::window_duplicates)
        .def_readonly("max_run", &Repeat::max_run)
        .def_readonly("fifo_records", &Repeat::fifo_records)
        .def_readonly("pending_edges", &Repeat::pending_edges)
        .def_readonly("divisor", &Repeat::divisor)
        .def_readonly("warning_records", &Repeat::warning_records)
        .def_readonly("warning_duplicates", &Repeat::warning_duplicates);
    using AgStartup = protocol::ImuAgStartup;
    py::class_<AgStartup>(m, "ImuAgStartup")
        .def_readonly("version", &AgStartup::version)
        .def_readonly("state", &AgStartup::state)
        .def_readonly("flags", &AgStartup::flags)
        .def_readonly("generation", &AgStartup::generation)
        .def_readonly("session", &AgStartup::session)
        .def_readonly("start_us", &AgStartup::start_us)
        .def_readonly("ready_us", &AgStartup::ready_us)
        .def_readonly("first_fault_us", &AgStartup::first_fault_us)
        .def_readonly("recovery_us", &AgStartup::recovery_us)
        .def_readonly("discarded", &AgStartup::discarded)
        .def_readonly("fifo_errors", &AgStartup::fifo_errors)
        .def_readonly("warmup", &AgStartup::warmup)
        .def_readonly("records", &AgStartup::records)
        .def_readonly("edges", &AgStartup::edges)
        .def_readonly("duplicates", &AgStartup::duplicates)
        .def_readonly("attempts", &AgStartup::attempts)
        .def_readonly("first_reason", &AgStartup::first_reason)
        .def_readonly("last_reason", &AgStartup::last_reason)
        .def_readonly("reserved", &AgStartup::reserved);
    using MagIo = protocol::ImuMagIo;
    py::class_<MagIo>(m, "ImuMagIo")
        .def_readonly("version", &MagIo::version)
        .def_readonly("path", &MagIo::path)
        .def_readonly("flags", &MagIo::flags)
        .def_readonly("generation", &MagIo::generation)
        .def_readonly("session", &MagIo::session)
        .def_readonly("begin_us", &MagIo::begin_us)
        .def_readonly("mode_us", &MagIo::mode_us)
        .def_readonly("flush_us", &MagIo::flush_us)
        .def_readonly("event_us", &MagIo::event_us)
        .def_readonly("full_reads", &MagIo::full_reads)
        .def_readonly("empty_reads", &MagIo::empty_reads)
        .def_readonly("accepted", &MagIo::accepted)
        .def_readonly("detail", &MagIo::detail)
        .def_readonly("step", &MagIo::step)
        .def_readonly("checks", &MagIo::checks)
        .def_readonly("writes", &MagIo::writes)
        .def_readonly("mst_status", &MagIo::mst_status)
        .def_readonly("slv4_ctrl", &MagIo::slv4_ctrl)
        .def_readonly("slv4_di", &MagIo::slv4_di)
        .def_readonly("slv4_reg", &MagIo::slv4_reg)
        .def_readonly("st1", &MagIo::st1)
        .def_readonly("st2", &MagIo::st2)
        .def_readonly("slv0_ctrl", &MagIo::slv0_ctrl)
        .def_readonly("mode", &MagIo::mode)
        .def_readonly("first_mode", &MagIo::first_mode)
        .def_readonly("second_mode", &MagIo::second_mode)
        .def_readonly("cross_mode", &MagIo::cross_mode)
        .def_readonly("who", &MagIo::who)
        .def_readonly("poll_status", &MagIo::poll_status)
        .def_readonly("valid", &MagIo::valid)
        .def_readonly("divisor", &MagIo::divisor)
        .def_readonly("reserved", &MagIo::reserved);
    using MagStartup = protocol::ImuMagStartup;
    py::class_<MagStartup>(m, "ImuMagStartup")
        .def_readonly("version", &MagStartup::version)
        .def_readonly("path", &MagStartup::path)
        .def_readonly("flags", &MagStartup::flags)
        .def_readonly("generation", &MagStartup::generation)
        .def_readonly("session", &MagStartup::session)
        .def_readonly("start_us", &MagStartup::start_us)
        .def_readonly("clear_us", &MagStartup::clear_us)
        .def_readonly("ready_us", &MagStartup::ready_us)
        .def_readonly("failed_us", &MagStartup::failed_us)
        .def_readonly("startup_polls", &MagStartup::startup_polls)
        .def_readonly("dor_polls", &MagStartup::dor_polls)
        .def_readonly("dor_events", &MagStartup::dor_events)
        .def_readonly("dor_recoveries", &MagStartup::dor_recoveries)
        .def_readonly("live_events", &MagStartup::live_events)
        .def_readonly("live_recoveries", &MagStartup::live_recoveries)
        .def_readonly("state", &MagStartup::state)
        .def_readonly("reason", &MagStartup::reason)
        .def_readonly("startup_status", &MagStartup::startup_status)
        .def_readonly("retries", &MagStartup::retries);
    using MagTrace = protocol::ImuMagTrace;
    py::class_<MagTrace>(m, "ImuMagTrace")
        .def_readonly("version", &MagTrace::version)
        .def_readonly("path", &MagTrace::path)
        .def_readonly("flags", &MagTrace::flags)
        .def_readonly("generation", &MagTrace::generation)
        .def_readonly("session", &MagTrace::session)
        .def_readonly("start_us", &MagTrace::start_us)
        .def_readonly("first_fault_us", &MagTrace::first_fault_us)
        .def_readonly("window_us", &MagTrace::window_us)
        .def_readonly("previous_us", &MagTrace::previous_us)
        .def_readonly("request_us", &MagTrace::request_us)
        .def_readonly("first_sample_us", &MagTrace::first_sample_us)
        .def_readonly("max_poll_gap_us", &MagTrace::max_poll_gap_us)
        .def_readonly("max_request_us", &MagTrace::max_request_us)
        .def_readonly("records", &MagTrace::records)
        .def_readonly("flush_reads", &MagTrace::flush_reads)
        .def_readonly("flush_status", &MagTrace::flush_status)
        .def_readonly("first_reason", &MagTrace::first_reason)
        .def_readonly("first_status", &MagTrace::first_status)
        .def_readonly("window_reason", &MagTrace::window_reason)
        .def_readonly("flush_elapsed_us", &MagTrace::flush_elapsed_us)
        .def_readonly("max_records", &MagTrace::max_records)
        .def_readonly("window_status", &MagTrace::window_status)
        .def_readonly("pending_status", &MagTrace::pending_status);
    using Guard = protocol::ImuGuardTrace;
    py::class_<Guard>(m, "ImuGuardTrace")
        .def_readonly("version", &Guard::version)
        .def_readonly("source", &Guard::source)
        .def_readonly("flags", &Guard::flags)
        .def_readonly("generation", &Guard::generation)
        .def_readonly("session", &Guard::session)
        .def_readonly("checks", &Guard::checks)
        .def_readonly("sweeps", &Guard::sweeps)
        .def_readonly("edge_faults", &Guard::edge_faults)
        .def_readonly("bank", &Guard::bank)
        .def_readonly("reg", &Guard::reg)
        .def_readonly("expected", &Guard::expected)
        .def_readonly("actual", &Guard::actual)
        .def_readonly("fault_us", &Guard::fault_us)
        .def_readonly("mag_ambiguous", &Guard::mag_ambiguous)
        .def_readonly("mag_fifo", &Guard::mag_fifo)
        .def_readonly("mag_pending", &Guard::mag_pending)
        .def_readonly("config_fault", &Guard::config_fault)
        .def_readonly("reserved", &Guard::reserved);
    using Pair = protocol::ImuPairTrace;
    py::class_<Pair>(m, "ImuPairTrace")
        .def_readonly("version", &Pair::version)
        .def_readonly("first_error", &Pair::first_error)
        .def_readonly("flags", &Pair::flags)
        .def_readonly("generation", &Pair::generation)
        .def_readonly("session", &Pair::session)
        .def_readonly("waits", &Pair::waits)
        .def_readonly("recovered", &Pair::recovered)
        .def_readonly("early", &Pair::early)
        .def_readonly("late", &Pair::late)
        .def_readonly("after_count", &Pair::after_count)
        .def_readonly("extra", &Pair::extra)
        .def_readonly("missing", &Pair::missing)
        .def_readonly("stalled", &Pair::stalled)
        .def_readonly("gap_slots", &Pair::gap_slots)
        .def_readonly("max_dt_us", &Pair::max_dt_us)
        .def_readonly("prior_us", &Pair::prior_us)
        .def_readonly("edge_us", &Pair::edge_us)
        .def_readonly("next_us", &Pair::next_us)
        .def_readonly("count_us", &Pair::count_us)
        .def_readonly("records", &Pair::records)
        .def_readonly("before", &Pair::before)
        .def_readonly("after", &Pair::after)
        .def_readonly("cursor", &Pair::cursor)
        .def_readonly("ccr", &Pair::ccr)
        .def_readonly("raw_edge", &Pair::raw_edge)
        .def_readonly("count_span_us", &Pair::count_span_us)
        .def_readonly("index", &Pair::index);

    using Capture = protocol::ImuCaptureTrace;
    py::class_<Capture>(m, "ImuCaptureTrace")
        .def_readonly("version", &Capture::version)
        .def_readonly("source", &Capture::source)
        .def_readonly("flags", &Capture::flags)
        .def_readonly("generation", &Capture::generation)
        .def_readonly("session", &Capture::session)
        .def_readonly("edges", &Capture::edges)
        .def_readonly("paired", &Capture::paired)
        .def_readonly("overcaptures", &Capture::overcaptures)
        .def_readonly("dma_errors", &Capture::dma_errors)
        .def_readonly("overruns", &Capture::overruns)
        .def_readonly("time_errors", &Capture::time_errors)
        .def_readonly("pair_errors", &Capture::pair_errors)
        .def_readonly("peak_pending", &Capture::peak_pending)
        .def_readonly("max_age_us", &Capture::max_age_us)
        .def_readonly("arms", &Capture::arms);

    using Trace = protocol::NativeImuTrace;
    py::class_<Trace>(m, "NativeImuTrace")
        .def_readonly("version", &Trace::version)
        .def_readonly("role", &Trace::role)
        .def_readonly("config_valid", &Trace::config_valid)
        .def_readonly("calibration_valid", &Trace::calibration_valid)
        .def_readonly("generation", &Trace::generation)
        .def_readonly("session", &Trace::session)
        .def_readonly("accel_cfg", &Trace::accel_cfg)
        .def_readonly("gyro_cfg", &Trace::gyro_cfg)
        .def_readonly("accel_div", &Trace::accel_div)
        .def_readonly("gyro_div", &Trace::gyro_div)
        .def_readonly("odr_align", &Trace::odr_align)
        .def_readonly("clock_locked", &Trace::clock_locked)
        .def_readonly("last_reason", &Trace::last_reason)
        .def_readonly("period_q8", &Trace::period_q8)
        .def_readonly("drdy_events", &Trace::drdy_events)
        .def_readonly("drdy_late", &Trace::drdy_late)
        .def_readonly("drdy_missed", &Trace::drdy_missed)
        .def_readonly("clock_bounds", &Trace::clock_bounds)
        .def_readonly("spi_errors", &Trace::spi_errors)
        .def_readonly("fifo_restarts", &Trace::fifo_restarts)
        .def_readonly("event_overflows", &Trace::event_overflows)
        .def_readonly("reinit_count", &Trace::reinit_count)
        .def_readonly("model_records", &Trace::model_records)
        .def_readonly("temperature_age_us", &Trace::temperature_age_us)
        .def_readonly("queue_high_water", &Trace::queue_high_water)
        .def_readonly("queue_capacity", &Trace::queue_capacity)
        .def_readonly("queue_pending", &Trace::queue_pending)
        .def_property_readonly("build_id", [](const Trace& s) {
            return std::string(s.build_id, std::find(s.build_id, s.build_id + sizeof(s.build_id), char(0)));
        })
        .def_property_readonly("offset_words", [](const Trace& s) {
            std::array<uint16_t, 6> words;
            std::memcpy(words.data(), s.offset_words, sizeof(words));
            return words;
        });
    py::class_<ImuProfile>(m, "ImuProfile",
        "Physical full scales and DLPF codes 0..7, -1 selects automatic filtering.")
        .def(py::init<unsigned, unsigned, int, int>(), py::arg("accel_g") = 8,
             py::arg("gyro_dps") = 2000, py::arg("accel_dlpf") = -1, py::arg("gyro_dlpf") = -1)
        .def_readonly("accel_g", &ImuProfile::accel_g)
        .def_readonly("gyro_dps", &ImuProfile::gyro_dps)
        .def_readonly("accel_dlpf", &ImuProfile::accel_dlpf)
        .def_readonly("gyro_dlpf", &ImuProfile::gyro_dlpf)
        .def("validate", &ImuProfile::validate, py::arg("divisor") = 1);
    py::class_<MagSample>(m, "MagSample")
        .def_readonly("index", &MagSample::index)
        .def_readonly("time_us", &MagSample::time_us)
        .def_readonly("raw", &MagSample::raw)
        .def_readonly("uT", &MagSample::uT)
        .def_readonly("status", &MagSample::status);
    py::class_<MagBatch>(m, "MagBatch")
        .def_readonly("generation", &MagBatch::generation)
        .def_readonly("session", &MagBatch::session)
        .def_readonly("divisor", &MagBatch::divisor)
        .def_readonly("first", &MagBatch::first)
        .def_readonly("published", &MagBatch::published)
        .def_readonly("observations", &MagBatch::observations)
        .def_readonly("dropped", &MagBatch::dropped)
        .def_readonly("dor", &MagBatch::dor)
        .def_readonly("hofl", &MagBatch::hofl)
        .def_readonly("bus_errors", &MagBatch::bus_errors)
        .def_readonly("incomplete", &MagBatch::incomplete)
        .def_readonly("polls", &MagBatch::polls)
        .def_readonly("age_count", &MagBatch::age_count)
        .def_readonly("age_over_20ms", &MagBatch::age_over_20ms)
        .def_readonly("max_age_us", &MagBatch::max_age_us)
        .def_readonly("poll_us", &MagBatch::poll_us)
        .def_readonly("latest_us", &MagBatch::latest_us)
        .def_readonly("mode", &MagBatch::mode)
        .def_readonly("slv0_ctrl", &MagBatch::slv0_ctrl)
        .def_readonly("delay_ctrl", &MagBatch::delay_ctrl)
        .def_readonly("status", &MagBatch::status)
        .def_readonly("sealed", &MagBatch::sealed)
        .def_readonly("fault", &MagBatch::fault)
        .def_readonly("fault_flags", &MagBatch::fault_flags)
        .def_readonly("samples", &MagBatch::samples)
        .def_property_readonly("next_cursor", &MagBatch::next_cursor)
        .def("fresh", &MagBatch::fresh, py::arg("max_age_us") = 30000);
    py::class_<ImuReadback>(m, "ImuReadback")
        .def_readonly("profile", &ImuReadback::profile)
        .def_readonly("divisor", &ImuReadback::divisor)
        .def_readonly("generation", &ImuReadback::generation)
        .def_readonly("session", &ImuReadback::session)
        .def_readonly("sample_us", &ImuReadback::sample_us)
        .def_readonly("mag_us", &ImuReadback::mag_us)
        .def_readonly("mag_status", &ImuReadback::mag_status)
        .def_readonly("saturation_mask", &ImuReadback::saturation_mask)
        .def_readonly("mag_raw", &ImuReadback::mag_raw)
        .def_readonly("mag_uT", &ImuReadback::mag_uT)
        .def("mag_fresh", &ImuReadback::mag_fresh, py::arg("max_age_us") = 30000)
        .def_property_readonly("mag_valid", &ImuReadback::mag_valid);
    using Evidence = ImuEvidence;
    py::class_<Evidence::Row>(m, "ImuEvidenceRow")
        .def_readonly("raw", &Evidence::Row::raw)
        .def_readonly("generation", &Evidence::Row::generation)
        .def_readonly("revision", &Evidence::Row::revision)
        .def_readonly("index", &Evidence::Row::index)
        .def_readonly("corrected_si", &Evidence::Row::corrected)
        .def_readonly("applied_mask", &Evidence::Row::applied);
    py::class_<Evidence>(m, "ImuEvidence")
        .def(py::init([](py::bytes state, const Trace& trace) {
            return Evidence(imu_packet<ImuCalibrationState>(state), trace);
        }))
        .def("feed", &Evidence::feed)
        .def("finish", [](Evidence& audit, const protocol::NativeImuStatus& end, py::bytes state) {
            return audit.finish(end, imu_packet<ImuCalibrationState>(state));
        })
        .def_property_readonly("failure", &Evidence::failure)
        .def_property_readonly("count", &Evidence::count)
        .def_static("decode_trace", &imu_packet<Trace>)
        .def_static("decode_status", &imu_packet<protocol::NativeImuStatus>)
        .def_static("decode_v3", [](py::bytes data) {
            const std::string s = data;
            auto sample = IMU::decode_v3(reinterpret_cast<const uint8_t*>(s.data()), s.size());
            sample.host_time = {}; // Replay has no host arrival observation.
            return sample;
        });

    py::class_<ImuCapabilities>(m, "ImuCapabilities")
        .def_readonly("version", &ImuCapabilities::version)
        .def_readonly("role", &ImuCapabilities::role)
        .def_readonly("frame_bytes", &ImuCapabilities::frame_bytes)
        .def_readonly("capture", &ImuCapabilities::capture)
        .def_readonly("features", &ImuCapabilities::features)
        .def_readonly("accel_mask", &ImuCapabilities::accel_mask)
        .def_readonly("gyro_mask", &ImuCapabilities::gyro_mask)
        .def_readonly("divisors", &ImuCapabilities::divisors)
        .def_readonly("max_batch", &ImuCapabilities::max_batch)
        .def_readonly("base_hz", &ImuCapabilities::base_hz)
        .def_readonly("mag_hz", &ImuCapabilities::mag_hz)
        .def_property_readonly("accel_dlpf", [](const ImuCapabilities& c) {
            return std::vector<uint8_t>(c.accel_dlpf, c.accel_dlpf + 11);
        })
        .def_property_readonly("gyro_dlpf", [](const ImuCapabilities& c) {
            return std::vector<uint8_t>(c.gyro_dlpf, c.gyro_dlpf + 11);
        });
    py::class_<ImuMount>(m, "ImuMount",
        "Read-only nominal IMU -> camera optical extrinsic from 0x6B {01 0B}.\n"
        "schema 2: t_imu_optical_m is the optical origin in the IMU/body frame,\n"
        "q_imu_from_optical is xyzw. source 1 means model nominal, not measured.")
        .def_readonly("schema", &ImuMount::schema)
        .def_readonly("role", &ImuMount::role)
        .def_readonly("side", &ImuMount::side)
        .def_readonly("axes", &ImuMount::axes)
        .def_readonly("source", &ImuMount::source)
        .def_property_readonly("model_version", [](const ImuMount& m) {
            return std::vector<uint8_t>(m.model_version, m.model_version + 3);
        })
        .def_property_readonly("t_imu_optical_m", [](const ImuMount& m) {
            return std::vector<float>(m.t_imu_optical_m, m.t_imu_optical_m + 3);
        })
        .def_property_readonly("q_imu_from_optical", [](const ImuMount& m) {
            return std::vector<float>(m.q_imu_from_optical, m.q_imu_from_optical + 4);
        });
    py::class_<ImuBaseMount>(m, "ImuBaseMount",
        "Read-only nominal Base -> IMU extrinsic from 0x6B {01 0E}.\n"
        "schema 1: t_base_imu_m is the IMU origin in the Base frame,\n"
        "q_base_from_imu is xyzw. source 1 means model nominal, not measured.")
        .def_readonly("schema", &ImuBaseMount::schema)
        .def_readonly("role", &ImuBaseMount::role)
        .def_readonly("side", &ImuBaseMount::side)
        .def_readonly("axes", &ImuBaseMount::axes)
        .def_readonly("source", &ImuBaseMount::source)
        .def_property_readonly("model_version", [](const ImuBaseMount& m) {
            return std::vector<uint8_t>(m.model_version, m.model_version + 3);
        })
        .def_property_readonly("t_base_imu_m", [](const ImuBaseMount& m) {
            return std::vector<float>(m.t_base_imu_m, m.t_base_imu_m + 3);
        })
        .def_property_readonly("q_base_from_imu", [](const ImuBaseMount& m) {
            return std::vector<float>(m.q_base_from_imu, m.q_base_from_imu + 4);
        });
    py::class_<ImuPaired>(m, "ImuPaired")
        .def_readonly("version", &ImuPaired::version)
        .def_readonly("revision", &ImuPaired::revision)
        .def_readonly("accel_fs", &ImuPaired::accel_fs)
        .def_readonly("gyro_fs", &ImuPaired::gyro_fs)
        .def_readonly("divisor", &ImuPaired::divisor)
        .def_property_readonly("reason", [](const ImuPaired& p) { return uint8_t(p.reason); })
        .def_property_readonly("raw", [](const ImuPaired& p) {
            return std::vector<int16_t>(p.raw, p.raw + 6);
        })
        .def_property_readonly("corrected_si", [](const ImuPaired& p) {
            return std::vector<float>(p.value.si, p.value.si + 6);
        })
        .def_property_readonly("timestamp_us", [](const ImuPaired& p) { return p.value.timestamp; })
        .def_property_readonly("session", [](const ImuPaired& p) { return p.value.session; })
        .def_property_readonly("temperature_c", [](const ImuPaired& p) { return p.value.temperature; })
        .def_property_readonly("seq", [](const ImuPaired& p) { return p.value.seq; })
        .def_property_readonly("valid_flag", [](const ImuPaired& p) { return p.value.valid; })
        .def_property_readonly("applied_mask", [](const ImuPaired& p) { return p.value.applied; })
        .def_property_readonly("saturation_mask", [](const ImuPaired& p) { return p.value.saturation; });
    py::class_<IMU>(m, "IMU",
        "Inertial unit: accelerometer, gyroscope, magnetometer and temperature.\n\n"
        "read_once() polls a single sample over the command channel; on_data()\n"
        "subscribes to the stream that start_streaming() drives.")
        .def_static("_gyro_calibration_group", [](){ return kImuGyroOnly; })
        .def("capabilities", [](IMU& self) {
            py::gil_scoped_release release;
            return self.capabilities();
        })
        .def("read_mount", [](IMU& self) {
            py::gil_scoped_release release;
            return self.read_mount();
        }, "Read the model nominal IMU -> camera optical extrinsic (0x6B 01 0B).\n"
           "Returns ImuMount, or None on older firmware without the query.")
        .def_static("decode_mount", [](py::bytes raw) {
            std::string s = raw;
            return IMU::decode_mount({s.begin(), s.end()});
        })
        .def("read_base_mount", [](IMU& self) {
            py::gil_scoped_release release;
            return self.read_base_mount();
        }, "Read the model nominal Base -> IMU extrinsic (0x6B 01 0E).\n"
           "Returns ImuBaseMount, or None on older firmware without the query.")
        .def_static("decode_base_mount", [](py::bytes raw) {
            std::string s = raw;
            return IMU::decode_base_mount({s.begin(), s.end()});
        })
        .def("read_paired", [](IMU& self) {
            py::gil_scoped_release release;
            return self.read_paired();
        })
        .def_static("decode_paired", [](py::bytes raw) {
            std::string s = raw;
            return IMU::decode_paired({s.begin(), s.end()});
        })
        .def_static("decode_capabilities", [](py::bytes raw) {
            std::string s = raw;
            return IMU::decode_capabilities({s.begin(), s.end()});
        })
        .def("read_corrected", [](IMU& self){
            ImuCorrected v{};
            { py::gil_scoped_release release; v=self.read_corrected(); }
            py::dict d;
            d["timestamp_us"]=uint64_t(v.timestamp); d["session"]=uint64_t(v.session);
            d["seq"]=uint16_t(v.seq); d["valid_flag"]=uint16_t(v.valid);
            d["applied_mask"]=v.applied; d["saturation_mask"]=v.saturation;
            d["temperature_c"]=float(v.temperature);
            d["accel_mps2"]=py::make_tuple(float(v.si[0]),float(v.si[1]),float(v.si[2]));
            d["gyro_radps"]=py::make_tuple(float(v.si[3]),float(v.si[4]),float(v.si[5]));
            return d;
        })
        .def("_calibration_rpc", [](IMU& self, py::bytes wire) {
            const std::string bytes = wire;
            ImuCalibrationState state{};
            if (bytes == std::string(1,1)) {
                py::gil_scoped_release release;
                state = self.get_calibration();
            } else {
                ImuCalibrationKey key{};
                ImuCalibrationRecord record{};
                if (bytes.size()!=sizeof(key) && bytes.size()!=sizeof(key)+sizeof(record))
                    throw py::value_error("Invalid IMU calibration length");
                std::memcpy(&key,bytes.data(),sizeof(key));
                if (bytes.size()>sizeof(key))
                    std::memcpy(&record,bytes.data()+sizeof(key),sizeof(record));
                if (!key.action) throw py::value_error("Invalid action");
                py::gil_scoped_release release;
                state = self.calibration_transaction(static_cast<ImuAction>(key.action),key,
                            bytes.size()>sizeof(key) ? &record : nullptr);
            }
            return py::bytes(reinterpret_cast<const char*>(&state),sizeof(state));
        })
        .def_static("decode_v3", [](py::bytes payload) {
            const std::string bytes = payload;
            return IMU::decode_v3(reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size());
        }, py::arg("payload"), "Decode one recorded 58-byte V3 payload offline. Host time is decode time.")
        .def("repeat_trace", &IMU::repeat_trace, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read optional FIFO equality diagnostics. Warning counts do not imply data loss.")
        .def("ag_startup", &IMU::ag_startup, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read optional six-axis qualification and pre-publication recovery diagnostics.")
        .def("mag_io", &IMU::mag_io, py::arg("generation"),
             "Read the optional per-generation magnetic bus and window diagnostics.")
        .def("mag_startup", &IMU::mag_startup, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read optional startup state, quarantine and DOR episodes outside callbacks.")
        .def("mag_trace", &IMU::mag_trace, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read optional magnetic startup and first-fault timing for this capture.")
        .def("guard_trace", &IMU::guard_trace, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read generation-bound IMU register, timing and magnetic checks. Raises if unsupported.")
        .def("pair_trace", &IMU::pair_trace, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read optional TIM1 pairing evidence for this generation. Raises if unsupported.")
        .def("capture_trace", &IMU::capture_trace, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read optional TIM1/DMA counters for this generation. Raises on unsupported firmware.")
        .def("supports_mag_history", &IMU::supports_mag_history, py::call_guard<py::gil_scoped_release>())
        .def("read_mag_batch", &IMU::read_mag_batch, py::arg("generation"), py::arg("session"),
             py::arg("cursor") = 0, py::call_guard<py::gil_scoped_release>(),
             "Read independent magnetic observations outside callbacks. Check dropped before advancing.")
        .def("supports_profile", &IMU::supports_profile, py::call_guard<py::gil_scoped_release>())
        .def("read_config", &IMU::read_config, py::arg("generation"),
             py::call_guard<py::gil_scoped_release>(),
             "Read effective configuration and the last magnetic observation outside callbacks.")
        .def("native_trace", &IMU::native_trace, py::arg("generation") = 0,
             py::call_guard<py::gil_scoped_release>())
        .def("read_once_v3", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release release;
            return self.read_once_v3(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 100, "Read a V3 sample. Never synthesize counts from legacy data.")
        .def("on_data_v3", [](IMU& self, py::function pycb) {
            auto cb = make_gil_safe_callback(std::move(pycb));
            return self.on_data_v3([cb](const ImuSampleV3& s) {
                call_into_python("xense.taccap.IMU V3 callback", [&] { (*cb)(s); });
            });
        }, py::arg("callback"), "Subscribe to V3 samples only. Use off(id) to unsubscribe.")
        .def("read_once", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            return self.read_once(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 100,
           "Poll one sample and wait for the answer. Works without start_streaming().\n\n"
           "Negotiates native 64-bit time, then reads the sample; timeout_ms applies\n"
           "to each command (plus transport retries), with the GIL released. Raises ProtocolError when\n"
           "the firmware NACKs or answers with the wrong payload size, TimeoutError\n"
           "when it does not answer at all.")
        .def("on_data", [](IMU& self, py::function pycb) {
            auto cb = make_gil_safe_callback(std::move(pycb));
            return self.on_data([cb](const ImuSample& s) {
                call_into_python("xense.taccap.IMU callback",
                                 [&] { (*cb)(s); });
            });
        }, py::arg("callback"),
           "Subscribe to streamed IMU frames; returns a subscription id for off().\n\n"
           "The callback runs on the transport's dispatcher thread, not the caller's,\n"
           "and every subscriber's callback is serialised there -- keep it short, or\n"
           "the reader-to-dispatcher queue fills and the oldest frames are dropped.\n"
           "An exception raised inside it is reported as unraisable and swallowed,\n"
           "never propagated. Frames arrive only while the gripper is streaming.")
        .def("off", &IMU::off, py::arg("subscription_id"),
             "Cancel a subscription taken out by on_data(). Takes effect even for\n"
             "frames already queued for dispatch.")
        .def("begin_accel_gyro", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.begin_accel_gyro(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 16000u, "Keep sensor +Z up, disable follower motor. Verify temporary offsets without saving.")
        .def("cancel_accel_gyro", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.cancel_accel_gyro(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 16000u, "Request rollback of pending offsets on supporting firmware.")
        .def("save_accel_gyro", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.save_accel_gyro(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 16000u, "Persist pending offsets only after independent verification.")
        .def("calibrate_accel_gyro", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.calibrate_accel_gyro(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 16000u,
           "Calibrate, statically verify and save accel/gyro offsets (Cmd 0x25).\n"
           "Keep sensor Z up and stationary; stop control and disable follower motor first.\n"
           "Timeout does not cancel device work. Requires supporting firmware.")
        .def("set_mag_calibration", [](IMU& self,
                                       std::array<float, 3> hard,
                                       std::array<float, 9> soft,
                                       unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.set_mag_calibration(hard, soft,
                                     std::chrono::milliseconds(timeout_ms));
        },
            py::arg("hard_iron"),
            py::arg("soft_iron_row_major"),
            py::arg("timeout_ms") = 500u,
            "Write the magnetometer hard-iron bias and soft-iron correction to the\n"
            "firmware (V1.4 command set).\n\n"
            "hard_iron is 3 floats of bias in uT; soft_iron_row_major is the 3x3\n"
            "correction matrix flattened ROW-major into 9 floats, the layout the\n"
            "firmware stores after MotionCal. Blocks for the ACK with the GIL\n"
            "released; raises ProtocolError on NACK. Also ends a session begun with\n"
            "start_mag_calibration(): the firmware stops its stream and clears the\n"
            "flag itself. Capable followers restore the previous stream instead.")
        .def("start_mag_calibration", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.start_mag_calibration(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 500u,
            "Begin a magnetometer calibration session (Cmd 0x26, payload 1).\n"
            "Requires supporting firmware; old followers NACK. On followers stop\n"
            "control and disable the motor first. Session expires after 180 seconds.\n\n"
            "The firmware STARTS AN IMU STREAM BY ITSELF so raw samples reach\n"
            "on_data() while the gripper is rotated; the gripper's own\n"
            "start_streaming() state does not know about it. Finish with\n"
            "set_mag_calibration(), or abandon with stop_mag_calibration().")
        .def("stop_mag_calibration", [](IMU& self, unsigned timeout_ms) {
            py::gil_scoped_release gil;
            self.stop_mag_calibration(std::chrono::milliseconds(timeout_ms));
        }, py::arg("timeout_ms") = 500u,
            "Abandon a magnetometer calibration session (Cmd 0x26, payload 2): stops\n"
            "the stream the firmware started and clears the flag. Not needed after\n"
            "set_mag_calibration(), which does both. Capable followers restore the\n"
            "previous stream instead of stopping it.");

    // ---- KeySample + Key (V1.4) ----------------------------------------
    py::class_<KeySample>(m, "KeySample",
        "One button event: which key, and what happened to it.")
        .def_property_readonly("host_time", [](const KeySample& s) {
            return tp_to_seconds(s.host_time);
        }, "Host arrival time in seconds on the monotonic clock -- comparable with\n"
           "time.monotonic().")
        .def_readonly("key_id",    &KeySample::key_id,
                      "0 = K1, the only button on the TC-GU-01 board today.")
        .def_readonly("key_state", &KeySample::key_state,
                      "What happened; compare against the KeyState submodule constants\n"
                      "(SingleClickDown/Up, DoubleClick, LongPressDown/Up).")
        .def("__repr__", [](const KeySample& s) {
            char buf[64];
            std::snprintf(buf, sizeof(buf),
                "KeySample(key_id=%u, key_state=%u)", s.key_id, s.key_state);
            return std::string(buf);
        });
    py::class_<Key>(m, "Key",
        "The board's physical button (K1).\n\n"
        "Event-driven: the firmware emits one frame per state change whatever the\n"
        "stream configuration, so on_event() works without start_streaming().")
        .def("on_event", [](Key& self, py::function pycb) {
            auto cb = make_gil_safe_callback(std::move(pycb));
            return self.on_event([cb](const KeySample& s) {
                call_into_python("xense.taccap.Key callback",
                                 [&] { (*cb)(s); });
            });
        }, py::arg("callback"),
           "Subscribe to button events; returns a subscription id for off().\n\n"
           "The callback runs on the transport's dispatcher thread, not the caller's,\n"
           "serialised with every other subscriber. An exception raised inside it is\n"
           "reported as unraisable and swallowed, never propagated.")
        .def("off", &Key::off, py::arg("subscription_id"),
             "Cancel a subscription taken out by on_event().");
    // KeyState constants for ergonomic comparison from Python.
    py::module_ key_state_mod = m.def_submodule("KeyState",
        "TC-GU-01 button state constants (V1.4).");
    key_state_mod.attr("SingleClickDown") = py::int_(xense::taccap::protocol::KeyState::SingleClickDown);
    key_state_mod.attr("SingleClickUp")   = py::int_(xense::taccap::protocol::KeyState::SingleClickUp);
    key_state_mod.attr("DoubleClick")     = py::int_(xense::taccap::protocol::KeyState::DoubleClick);
    key_state_mod.attr("LongPressDown")   = py::int_(xense::taccap::protocol::KeyState::LongPressDown);
    key_state_mod.attr("LongPressUp")     = py::int_(xense::taccap::protocol::KeyState::LongPressUp);

    // ---- Led (WS2812, V1.9) --------------------------------------------
    py::enum_<protocol::Ws2812Mode>(m, "Ws2812Mode",
        "Which layer Led.set() writes: Off darkens the LED, EffectSet sets the base\n"
        "colour the effect layer composites over, Override drives the LED directly.")
        .value("Off",       protocol::Ws2812Mode::Off)
        .value("EffectSet", protocol::Ws2812Mode::EffectSet)
        .value("Override",  protocol::Ws2812Mode::Override);
    py::enum_<protocol::Ws2812EffectType>(m, "Ws2812EffectType",
        "Effects Led.effect() can start. None_ stops the effect layer.\n\n"
        "NormalSolid / NormalBlink / OtaBlink / FaultBlink are firmware presets:\n"
        "their colours and rates live on the MCU and have changed between releases\n"
        "(leader 1.2.1 recoloured NormalSolid and halved the FaultBlink period), so\n"
        "only the wire values are pinned here. ColorBlink, ColorBreathe, HsvCycle\n"
        "and ColorLerp take their colours and period from effect()'s arguments.")
        .value("None_",       protocol::Ws2812EffectType::None)
        .value("NormalSolid", protocol::Ws2812EffectType::NormalSolid)
        .value("NormalBlink", protocol::Ws2812EffectType::NormalBlink)
        .value("OtaBlink",    protocol::Ws2812EffectType::OtaBlink)
        .value("FaultBlink",  protocol::Ws2812EffectType::FaultBlink)
        .value("Demo",        protocol::Ws2812EffectType::Demo)
        .value("ColorBlink",  protocol::Ws2812EffectType::ColorBlink)
        .value("ColorBreathe",protocol::Ws2812EffectType::ColorBreathe)
        .value("HsvCycle",    protocol::Ws2812EffectType::HsvCycle)
        .value("ColorLerp",   protocol::Ws2812EffectType::ColorLerp);
    py::class_<Led>(m, "Led",
        "The board's WS2812 addressable LED, in two layers: a base colour written\n"
        "by set(), and an effect written by effect() that composites additively\n"
        "over it. Both commands are ACKed, so every call here blocks.")
        .def("set", [](Led& self, protocol::Ws2812Mode mode, uint8_t r, uint8_t g,
                       uint8_t b, uint8_t brightness, uint16_t blink_ms) {
            py::gil_scoped_release gil;
            self.set(mode, r, g, b, brightness, blink_ms);
        }, py::arg("mode"), py::arg("r"), py::arg("g"), py::arg("b"),
           py::arg("brightness") = 0, py::arg("blink_ms") = 0,
           "Write the base colour layer. r/g/b are 0-255.\n\n"
           "brightness is the global level, 0-255, where 0 means leave it unchanged\n"
           "rather than go dark. blink_ms is the blink half-period in milliseconds;\n"
           "0 is steady. Blocks for the ACK with the GIL released; raises\n"
           "ProtocolError on NACK.")
        .def("off", [](Led& self) { py::gil_scoped_release gil; self.off(); },
             "Darken the LED: set(Ws2812Mode.Off, 0, 0, 0). The effect layer has its\n"
             "own stop, effect_off().")
        .def("effect", [](Led& self, protocol::Ws2812EffectType eff, uint8_t r1,
                          uint8_t g1, uint8_t b1, uint16_t period_ms, uint8_t r2,
                          uint8_t g2, uint8_t b2, uint8_t param1, uint8_t param2) {
            py::gil_scoped_release gil;
            self.effect(eff, r1, g1, b1, period_ms, r2, g2, b2, param1, param2);
        }, py::arg("effect"), py::arg("r1"), py::arg("g1"), py::arg("b1"),
           py::arg("period_ms") = 1000, py::arg("r2") = 0, py::arg("g2") = 0,
           py::arg("b2") = 0, py::arg("param1") = 0, py::arg("param2") = 0,
           "Start an effect on the layer that composites over the base colour.\n\n"
           "r1/g1/b1 is the effect's colour (its start colour for ColorLerp);\n"
           "r2/g2/b2 is used only by ColorLerp. period_ms is the effect period.\n"
           "param1/param2 are effect-specific -- breathe reads them as its minimum\n"
           "and maximum brightness. Blocks for the ACK with the GIL released; raises\n"
           "ProtocolError on NACK.")
        .def("effect_off", [](Led& self) { py::gil_scoped_release gil; self.effect_off(); },
             "Stop the effect layer: effect(Ws2812EffectType.None_, 0, 0, 0). It sends\n"
             "no base-colour command, so whatever set() last wrote is left alone.");

    // ---- SensorErrorSample + SensorErrors (V1.6) -----------------------
    py::class_<SensorErrorSample>(m, "SensorErrorSample",
        "One sensor-error report, pushed when a sensor's error state changes --\n"
        "including the change back to healthy, which arrives as error_code 0.")
        .def_property_readonly("host_time", [](const SensorErrorSample& s) {
            return tp_to_seconds(s.host_time);
        }, "Host arrival time in seconds on the monotonic clock -- comparable with\n"
           "time.monotonic().")
        .def_readonly("sensor_id",        &SensorErrorSample::sensor_id,
                      "Which sensor: 0 imu, 1 imu magnetometer, 2 encoder, 3 eskin1,\n"
                      "4 eskin2, 5 motor.")
        .def_readonly("error_code",       &SensorErrorSample::error_code,
                      "0x00 none (the sensor recovered), 0x01 init failed, 0x02 comm timeout,\n"
                      "0x03 data invalid, 0x04 offline, 0x05 overflow, 0x06 out of range.")
        .def_readonly("error_count",      &SensorErrorSample::error_count,
                      "Cumulative for this sensor since the MCU booted, not a count for this\n"
                      "report.")
        .def_readonly("mcu_timestamp_ms", &SensorErrorSample::mcu_timestamp_ms,
                      "MCU tick in MILLISECONDS since boot -- the IMU and encoder samples\n"
                      "timestamp in microseconds instead.")
        .def("__repr__", [](const SensorErrorSample& s) {
            char buf[96];
            std::snprintf(buf, sizeof(buf),
                "SensorErrorSample(sensor=%u, code=0x%02x, count=%u, ts_ms=%u)",
                s.sensor_id, s.error_code, s.error_count, s.mcu_timestamp_ms);
            return std::string(buf);
        });
    py::class_<SensorErrors>(m, "SensorErrors",
        "Asynchronous sensor health reports (V1.6 command set).\n\n"
        "The firmware pushes a frame the moment it detects a sensor fault and again\n"
        "when the sensor recovers, instead of the older pattern of learning about\n"
        "it from a NACK on the next command. Event-driven like Key: it needs no\n"
        "start_streaming().")
        .def("on_report", [](SensorErrors& self, py::function pycb) {
            auto cb = make_gil_safe_callback(std::move(pycb));
            return self.on_report([cb](const SensorErrorSample& s) {
                call_into_python("xense.taccap.SensorErrors callback",
                                 [&] { (*cb)(s); });
            });
        }, py::arg("callback"),
           "Subscribe to sensor-error reports; returns a subscription id for off().\n\n"
           "The callback runs on the transport's dispatcher thread, not the caller's.\n"
           "An exception raised inside it is reported as unraisable and swallowed.")
        .def("off", &SensorErrors::off, py::arg("subscription_id"),
             "Cancel a subscription taken out by on_report().");
}

}  // namespace xense::taccap::python
