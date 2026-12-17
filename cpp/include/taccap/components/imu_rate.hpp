// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once

#include <cmath>
#include <stdexcept>
#include <string_view>

namespace xense::taccap {

// Zero divisor means the existing, rate-selected exchange, never native V3.
struct ImuRatePlan {
    double requested_hz, nominal_hz;
    unsigned divisor;
    bool native() const { return divisor != 0; }
};

// Nominal ODR only. Runtime clock tolerance and continuity require a sealed recording.
inline ImuRatePlan resolve_imu_rate(double hz, std::string_view mode = "native") {
    if (!std::isfinite(hz) || hz < 1 || hz > 1125)
        throw std::invalid_argument("Expected a finite IMU rate in [1,1125] Hz");
    if (mode == "fixed") {
        if (std::floor(hz) != hz) throw std::invalid_argument("Fixed Hz must be integral");
        return {hz, hz, 0};
    }
    if (mode != "native" && mode != "at_least")
        throw std::invalid_argument("Expected native, at_least or fixed");
    for (unsigned d = 11; d > 0; --d) {
        const double nominal = 1125.0 / d;
        if (mode == "native" ? std::abs(nominal - hz) < 1e-9 : nominal >= hz)
            return {hz, nominal, d};
    }
    throw std::invalid_argument("Not an exact native ODR (1125 / divisor, divisor 1..11)");
}

}  // namespace xense::taccap
