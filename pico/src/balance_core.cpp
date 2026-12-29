#include "balance_core.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace balance {

BalanceCore::BalanceCore(const PidConfig& cfg) : cfg_(cfg) {}

void BalanceCore::reset() {
    integral_term_ = 0.0f;
    latched_crash_ = false;
}

void BalanceCore::set_config(const PidConfig& cfg) {
    cfg_ = cfg;
    integral_term_ = clamp(integral_term_, -cfg_.integral_limit, cfg_.integral_limit);
}

void BalanceCore::apply_command(const HostCommand& cmd) {
    // Clear crash latch only after host explicitly disarms first.
    if (!cmd.armed) {
        latched_crash_ = false;
        integral_term_ = 0.0f;
    }
    last_cmd_ = cmd;
    last_cmd_.velocity = clamp(cmd.velocity, -1.0f, 1.0f);
    last_cmd_.turn_rate = clamp(cmd.turn_rate, -1.0f, 1.0f);
}

void BalanceCore::emergency_stop() {
    last_cmd_.armed = false;
    last_cmd_.velocity = 0.0f;
    last_cmd_.turn_rate = 0.0f;
    integral_term_ = 0.0f;
}

ReflexOutput BalanceCore::step(const ImuSample& imu, float dt_sec, uint64_t now_ms) {
    ReflexOutput out{};
    if (dt_sec <= 0.0f || dt_sec > 0.25f) {
        dt_sec = 0.01f;
    }

    // Fault-tolerant IMU handling per AGENTS.md: survive transient motor EMI glitches,
    // disarm only if blind for > kMaxConsecutiveImuErrors ticks.
    ImuSample sample = imu;
    if (imu.valid) {
        consecutive_imu_errors_ = 0;
        cached_imu_ = imu;
    } else {
        ++consecutive_imu_errors_;
        sample = cached_imu_;
    }
    out.consecutive_imu_errors = consecutive_imu_errors_;

    if (!filter_initialized_) {
        pitch_deg_ = sample.accel_pitch_deg;
        filter_initialized_ = true;
    } else {
        const float gyro_pred = pitch_deg_ + sample.gyro_pitch_rate_dps * dt_sec;
        pitch_deg_ = cfg_.complementary_alpha * gyro_pred +
                     (1.0f - cfg_.complementary_alpha) * sample.accel_pitch_deg;
    }

    out.pitch_deg = pitch_deg_;
    out.pitch_rate_dps = sample.gyro_pitch_rate_dps;
    out.yaw_rate_dps = sample.gyro_yaw_rate_dps;

    // 1. Deadman switch check (250 ms heartbeat budget from Pixel 4 over USB)
    const bool deadman_expired =
        !last_cmd_.armed ||
        (now_ms < last_cmd_.timestamp_ms) ||
        ((now_ms - last_cmd_.timestamp_ms) > kDeadmanTimeoutMs);
    out.deadman_expired = deadman_expired;

    // 2. Crash angle & prolonged IMU blindness safety cutoffs
    if (std::fabs(pitch_deg_) > cfg_.crash_angle_deg) {
        latched_crash_ = true;
    }
    out.crashed = latched_crash_;

    if (deadman_expired || latched_crash_ ||
        consecutive_imu_errors_ > kMaxConsecutiveImuErrors) {
        integral_term_ = 0.0f;
        out.drivers_enabled = false;
        out.left_pwm = 0.0f;
        out.right_pwm = 0.0f;
        return out;
    }

    // 3. PID + Gyro-rate derivative (avoids setpoint derivative kick)
    const float target_deg =
        cfg_.target_angle_deg + (last_cmd_.velocity * cfg_.max_tilt_deg);
    // Positive pitch = leaning forward -> drive motors forward (+) to catch
    const float error = pitch_deg_ - target_deg;

    integral_term_ += cfg_.ki * error * dt_sec;
    integral_term_ = clamp(integral_term_, -cfg_.integral_limit, cfg_.integral_limit);

    const float pid_out =
        (cfg_.kp * error) + integral_term_ + (cfg_.kd * sample.gyro_pitch_rate_dps);

    // 4. Differential steering + yaw damping
    const float turn_offset =
        (last_cmd_.turn_rate * cfg_.turn_gain) -
        (sample.gyro_yaw_rate_dps * cfg_.yaw_damping);

    float left = apply_deadband(pid_out + turn_offset, cfg_.min_power_visible);
    float right = apply_deadband(pid_out - turn_offset, cfg_.min_power_visible);

    out.left_pwm = clamp(left, -100.0f, 100.0f);
    out.right_pwm = clamp(right, -100.0f, 100.0f);
    out.drivers_enabled = true;
    return out;
}

float BalanceCore::clamp(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float BalanceCore::apply_deadband(float pwm, float min_visible) {
    if (min_visible <= 0.0f || std::fabs(pwm) < 0.05f) {
        return pwm;
    }
    const float mag = min_visible + std::fabs(pwm) * (1.0f - (min_visible / 100.0f));
    return std::copysign(mag, pwm);
}

bool parse_usb_line(
    const char* line,
    uint64_t now_ms,
    BalanceCore& core,
    bool& out_is_ping
) {
    out_is_ping = false;
    if (line == nullptr) return false;

    if (std::strncmp(line, "STOP", 4) == 0) {
        core.emergency_stop();
        return true;
    }
    if (std::strncmp(line, "PING", 4) == 0) {
        out_is_ping = true;
        return true;
    }
    if (std::strncmp(line, "CMD,", 4) == 0) {
        float vel = 0.0f;
        float turn = 0.0f;
        int armed = 0;
        float phone_pitch = 0.0f;
        const int n = std::sscanf(line + 4, "%f,%f,%d,%f", &vel, &turn, &armed, &phone_pitch);
        if (n >= 3) {
            HostCommand cmd{};
            cmd.velocity = vel;
            cmd.turn_rate = turn;
            cmd.armed = (armed != 0);
            cmd.phone_pitch_deg = (n >= 4) ? phone_pitch : 0.0f;
            cmd.has_phone_imu = (n >= 4);
            cmd.timestamp_ms = now_ms;
            core.apply_command(cmd);
            return true;
        }
        return false;
    }
    if (std::strncmp(line, "TUNE,", 5) == 0) {
        PidConfig cfg = core.config();
        float kp = cfg.kp;
        float ki = cfg.ki;
        float kd = cfg.kd;
        float target = cfg.target_angle_deg;
        float min_pwm = cfg.min_power_visible;
        const int n = std::sscanf(line + 5, "%f,%f,%f,%f,%f", &kp, &ki, &kd, &target, &min_pwm);
        if (n >= 3) {
            cfg.kp = kp;
            cfg.ki = ki;
            cfg.kd = kd;
            if (n >= 4) cfg.target_angle_deg = target;
            if (n >= 5) cfg.min_power_visible = min_pwm;
            core.set_config(cfg);
            return true;
        }
        return false;
    }
    return false;
}

}  // namespace balance
