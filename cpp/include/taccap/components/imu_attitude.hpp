// Copyright (c) 2026 XenseRobotics Co., Ltd. — Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>
#include <taccap/components/imu.hpp>

namespace xense::taccap {
// Device -> local Z-up, relative to the first stable horizontal magnetic field.
// One instance per native interval. Inputs must be in device axes, SI.
// An absent or rejected magnetic observation never modifies yaw.
class ImuAttitude {
  public:
    using Vec = std::array<double, 3>;
    using Quat = std::array<double, 4>;
    struct Pose {
        Quat wxyz;
        bool gravity, magnetic;
    };
    // Opt in with GravityPolicy{}. Defaults match the Python estimator.
    struct GravityPolicy {
        double gain = 2.0, full_deg = 1.0, reject_deg = 2.5, recovery_s = 0.25;
    };
    struct GravityStatus {
        double weight = 0;
        std::optional<double> residual_deg;
        const char *reason = "initializing";
    };
    GravityStatus gravity_status() const { return status_; }
    ImuAttitude(uint64_t session, uint32_t generation, double field_ut = 0,
                std::optional<GravityPolicy> policy = std::nullopt)
        : session_(session), generation_(generation), field_(field_ut), policy_(policy) {
        if (policy) {
            const auto &p = *policy;
            if (!(p.gain > 0 && p.gain <= 30 && p.full_deg >= 0 &&
                  p.full_deg < p.reject_deg && p.reject_deg <= 90 &&
                  p.recovery_s > 0 && std::isfinite(p.recovery_s)))
                throw std::invalid_argument("Invalid gravity policy");
        }
        if (!session || !generation || (field_ut != 0 && !(field_ut >= 20 && field_ut <= 75)))
            throw std::invalid_argument("Invalid IMU identity or local field");
    }
    Pose feed(const ImuSampleV3 &s, const ImuReadback *mag = nullptr) {
        Vec a{}, w{};
        for (unsigned i = 0; i < 3; i++) {
            a[i] = s.accel_mps2[i];
            w[i] = s.gyro_radps[i];
        }
        const auto now = s.mcu_timestamp_us;
        if (!now || s.boot_session_id != session_ || !s.timestamp_valid || !s.timestamp_is_64bit ||
            s.timestamp_discontinuity || (s.valid_flag & 3) != 3 || s.saturation_mask ||
            !std::isfinite(norm(a) + norm(w)) || s.accel_fs > 3 || s.gyro_fs > 3 ||
            (last_ && (now <= last_ || now - last_ > 30000 || uint16_t(seq_ + 1) != s.seq ||
                       accel_ != s.accel_fs || gyro_ != s.gyro_fs))) {
            *this = ImuAttitude(session_, generation_, field_, policy_);
            throw std::invalid_argument("IMU interval discontinuity");
        }
        double n = norm(a);
        bool gravity = std::abs(n / 9.80665 - 1) <= .05;
        if (!last_) {
            if (!gravity)
                throw std::invalid_argument("Static initialization required");
            status_ = {1, std::nullopt, "initial"};
            q_ = n + a[2] < 1e-10 ? Quat{0, 1, 0, 0} : unit({n + a[2], a[1], -a[0], 0});
            accel_ = s.accel_fs;
            gyro_ = s.gyro_fs;
        } else {
            const double dt = (now - last_) * 1e-6;
            if (gravity) {
                const auto predicted = policy_ ? mul(q_, step(w, dt)) : q_;
                const auto g = rotate({predicted[0], -predicted[1], -predicted[2], -predicted[3]},
                                      {0, 0, 1});
                Vec cross{};
                for (unsigned i = 0; i < 3; i++) {
                    auto j = (i + 1) % 3, k = (i + 2) % 3;
                    cross[i] = a[j] * g[k] - a[k] * g[j];
                }
                if (policy_) {
                    const double dot = a[0] * g[0] + a[1] * g[1] + a[2] * g[2];
                    weight_gravity(std::atan2(norm(cross), dot) * (180.0 / 3.141592653589793),
                                   std::abs(n / 9.80665 - 1), dt);
                } else {
                    status_ = {1, std::nullopt, "fixed"};
                }
                const double k = policy_ ? policy_->gain * status_.weight : 2.0;
                for (unsigned i = 0; i < 3; i++)
                    w[i] += k * cross[i] / n;
            } else {
                status_ = {0, std::nullopt, "magnitude"};
            }
            history_.push_back({last_, now, q_, w, yaw_applied_});
            while (history_.size() > 64)
                history_.pop_front();
            q_ = unit(mul(q_, step(w, (now - last_) * 1e-6)));
        }
        last_ = now;
        seq_ = s.seq;
        bool accepted = update_field(mag, status_.weight == 1.0);
        return {q_, status_.weight > 0, accepted};
    }

  private:
    struct Segment {
        uint64_t start, end;
        Quat q;
        Vec rate;
        double applied;
    };
    std::deque<Segment> history_;
    uint64_t session_, last_ = 0, mag_time_ = 0;
    uint32_t generation_;
    uint16_t seq_ = 0;
    uint8_t accel_ = 0, gyro_ = 0;
    double field_, heading_ = 0, dip_ = 0;
    unsigned streak_ = 0;
    bool locked_ = false;
    std::optional<GravityPolicy> policy_;
    GravityStatus status_;
    void weight_gravity(double angle, double deviation, double dt) {
        const auto &p = *policy_;
        const double direction = (p.reject_deg - angle) / (p.reject_deg - p.full_deg);
        const double magnitude = (0.05 - deviation) / 0.02;
        const double target = std::clamp(std::min(direction, magnitude), 0.0, 1.0);
        status_.residual_deg = angle;
        status_.weight = std::min(target, status_.weight + dt / p.recovery_s);
        if (status_.weight < target)
            status_.reason = "recovering";
        else if (target < 1)
            status_.reason = direction <= magnitude ? "direction" : "magnitude";
        else
            status_.reason = "trusted";
    }
    struct Field {
        uint64_t time;
        double heading, dip, strength;
    };
    std::deque<Field> field_history_;
    double initial_strength_ = 0, yaw_applied_ = 0;
    struct Heading {
        uint64_t time;
        double angle;
    };
    std::deque<Heading> independent_;
    Quat q_{1, 0, 0, 0};
    static double norm(Vec v) { return std::hypot(v[0], v[1], v[2]); }
    static Quat unit(Quat q) {
        auto n = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
        for (auto &x : q)
            x /= n;
        return q;
    }
    static Quat mul(Quat q, Quat r) {
        auto [a, b, c, d] = q;
        auto [e, f, g, h] = r;
        return {a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f,
                a * h + b * g - c * f + d * e};
    }
    static Quat step(Vec w, double dt) {
        double n = norm(w), angle = n * dt * .5, k = n ? std::sin(angle) / n : 0;
        return {std::cos(angle), w[0] * k, w[1] * k, w[2] * k};
    }
    static Vec rotate(Quat q, Vec v) {
        auto r = mul(mul(q, {0, v[0], v[1], v[2]}), {q[0], -q[1], -q[2], -q[3]});
        return {r[1], r[2], r[3]};
    }
    bool reject() {
        streak_ = 0;
        return false;
    }
    bool update_field(const ImuReadback *m, bool gravity) {
        if (!field_ || !m) {
            if (!gravity || last_ - mag_time_ > 30000)
                reject();
            return false;
        }
        if (m->session != session_ || m->generation != generation_ || !m->mag_us || m->mag_us < mag_time_ ||
            m->sample_us > last_ || m->mag_us > m->sample_us || last_ - m->mag_us > 30000)
            return reject();
        if (!gravity || m->mag_status > 1) {
            mag_time_ = m->mag_us;
            return reject();
        }
        if (m->mag_us == mag_time_)
            return false;
        auto elapsed = m->mag_us - mag_time_;
        mag_time_ = m->mag_us;
        if (elapsed > 30000)
            reject();
        double applied = yaw_applied_;
        Quat at = q_;
        if (mag_time_ != last_) {
            auto it = std::find_if(history_.rbegin(), history_.rend(),
                                   [&](const auto &e) { return e.start <= mag_time_ && mag_time_ <= e.end; });
            if (it == history_.rend())
                return reject();
            applied = it->applied;
            at = mul(it->q, step(it->rate, (mag_time_ - it->start) * 1e-6));
        }
        Vec v = rotate(at, {m->mag_uT[0], m->mag_uT[1], m->mag_uT[2]});
        double n = norm(v);
        if (!std::isfinite(n) || std::abs(n - field_) > .15 * field_ || std::hypot(v[0], v[1]) < .2 * n)
            return reject();
        double h = std::atan2(v[1], v[0]), d = v[2] / n;
        if (!locked_ && !streak_) {
            heading_ = h;
            dip_ = d;
            initial_strength_ = n;
        }
        constexpr double degree = 3.14159265358979323846 / 180;
        double err = std::remainder(heading_ - h, 360 * degree);
        if (std::abs(err) > (locked_ ? 20 : 3) * degree || std::abs(d - dip_) > .1)
            return reject();
        // Freeze the trailing window until the original field requalifies.
        // Sub-threshold increments can otherwise walk the reference away.
        if (std::abs(d - dip_) > .06 || std::abs(n - initial_strength_) > .08 * field_)
            return reject();
        // Remove yaw feedback at the observation time to expose slow field rotation.
        double independent = h - applied;
        if (!independent_.empty() &&
            std::abs(std::remainder(independent - independent_.front().angle, 360 * degree)) > 3 * degree)
            return reject();
        for (const auto ref : field_history_) {
            if (std::abs(std::remainder(h - ref.heading, 360 * degree)) > 5 * degree ||
                std::abs(d - ref.dip) > .06 || std::abs(n - ref.strength) > .08 * field_) {
                // Later accepted points may already contain the ramp.
                field_history_.assign(1, ref);
                return reject();
            }
        }
        if (++streak_ < 5)
            return false;
        locked_ = true;
        field_history_.push_back({mag_time_, h, d, n});
        while (field_history_.size() > 32 || mag_time_ - field_history_.front().time > 100000)
            field_history_.pop_front();
        independent_.push_back({mag_time_, independent});
        while (independent_.size() > 512 || mag_time_ - independent_.front().time > 2000000)
            independent_.pop_front();
        double rate = std::clamp(err * .8, -2 * degree, 2 * degree);
        yaw_applied_ += rate * elapsed * 1e-6;
        q_ = unit(mul(step({0, 0, rate}, elapsed * 1e-6), q_));
        return true;
    }
};
} // namespace xense::taccap
