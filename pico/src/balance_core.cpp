#include "balance_core.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace balance {

namespace {

bool is_finite_sample(const ImuSample& s) {
    return s.valid && std::isfinite(s.accel_pitch_deg) && std::isfinite(s.gyro_pitch_rate_dps) &&
           std::isfinite(s.gyro_yaw_rate_dps) && std::isfinite(s.accel_mag_g);
}

bool parse_next_float(const char*& cursor, float& out_val, bool allow_end) {
    if (cursor == nullptr || *cursor == '\0') {
        return false;
    }
    char* end = nullptr;
    const float val = std::strtof(cursor, &end);
    if (end == cursor || !std::isfinite(val)) {
        return false;
    }
    if (*end == ',') {
        cursor = end + 1;
        out_val = val;
        return true;
    }
    if (*end == '\0' && allow_end) {
        cursor = end;
        out_val = val;
        return true;
    }
    return false;
}

bool parse_next_bit(const char*& cursor, bool& out_bit, bool allow_end) {
    if (cursor == nullptr || (*cursor != '0' && *cursor != '1')) {
        return false;
    }
    const bool bit = (*cursor == '1');
    ++cursor;
    if (*cursor == ',') {
        ++cursor;
        out_bit = bit;
        return true;
    }
    if (*cursor == '\0' && allow_end) {
        out_bit = bit;
        return true;
    }
    return false;
}

} // namespace

BalanceCore::BalanceCore(const PidConfig& cfg) : cfg_(is_valid_config(cfg) ? cfg : PidConfig{}) {}

void BalanceCore::reset() {
    integral_term_ = 0.0F;
    latched_crash_ = false;
    filter_initialized_ = false;
    local_imu_ever_seen_ = false;
    pitch_deg_ = 0.0F;
    consecutive_imu_errors_ = 0;
    dual_anchor_valid_ = false;
    has_prev_phone_pitch_ = false;
    last_phone_packet_ms_ = 0;
    derived_phone_rate_dps_ = 0.0F;
    diag_.drv_fault_latched = false;
    diag_.self_test_state = SelfTestState::kIdle;
    self_test_tick_ = 0;
    last_left_cmd_ = 0.0F;
    last_right_cmd_ = 0.0F;
}

bool BalanceCore::is_valid_config(const PidConfig& cfg) {
    return std::isfinite(cfg.kp) && std::isfinite(cfg.ki) && std::isfinite(cfg.kd) &&
           std::isfinite(cfg.target_angle_deg) && std::isfinite(cfg.integral_limit) &&
           std::isfinite(cfg.min_power_visible) && std::isfinite(cfg.max_tilt_deg) &&
           std::isfinite(cfg.turn_gain) && std::isfinite(cfg.yaw_damping) &&
           std::isfinite(cfg.crash_angle_deg) && std::isfinite(cfg.complementary_alpha) &&
           cfg.kp >= 0.0F && cfg.ki >= 0.0F && cfg.kd >= 0.0F && cfg.integral_limit >= 0.0F &&
           cfg.min_power_visible >= 0.0F && cfg.min_power_visible <= 95.0F &&
           cfg.max_tilt_deg >= 0.0F && cfg.max_tilt_deg <= 30.0F && cfg.crash_angle_deg > 10.0F &&
           cfg.crash_angle_deg <= 80.0F && cfg.complementary_alpha >= 0.0F &&
           cfg.complementary_alpha <= 1.0F;
}

bool BalanceCore::set_config(const PidConfig& cfg) {
    if (!is_valid_config(cfg)) {
        return false;
    }
    cfg_ = cfg;
    integral_term_ = clamp(integral_term_, -cfg_.integral_limit, cfg_.integral_limit);
    return true;
}

void BalanceCore::set_sim_mode(bool enabled) {
    sim_mode_ = enabled;
    diag_.sim_mode = enabled;
    sim_theta_deg_ = 4.0F;
    sim_omega_dps_ = 0.0F;
    sim_yaw_dps_ = 0.0F;
    reset();
}

bool BalanceCore::start_self_test() {
    if (!last_cmd_.armed || latched_crash_) {
        return false;
    }
    diag_.self_test_state = SelfTestState::kRunning;
    diag_.left_motor_moved = false;
    diag_.right_motor_moved = false;
    diag_.left_test_yaw_dps = 0.0F;
    diag_.right_test_yaw_dps = 0.0F;
    diag_.left_test_pitch_dps = 0.0F;
    diag_.right_test_pitch_dps = 0.0F;
    diag_.drv_fault_latched = false;
    self_test_tick_ = 0;
    st_left_yaw_sum_ = 0.0F;
    st_right_yaw_sum_ = 0.0F;
    st_left_pitch_sum_ = 0.0F;
    st_right_pitch_sum_ = 0.0F;
    integral_term_ = 0.0F;
    return true;
}

bool BalanceCore::apply_command(const HostCommand& cmd) {
    if (!std::isfinite(cmd.velocity) || !std::isfinite(cmd.turn_rate) ||
        (cmd.has_phone_imu && !std::isfinite(cmd.phone_pitch_deg)) ||
        (cmd.has_phone_rates &&
         (!std::isfinite(cmd.phone_pitch_rate_dps) || !std::isfinite(cmd.phone_yaw_rate_dps)))) {
        return false;
    }
    if (!cmd.armed) {
        latched_crash_ = false;
        diag_.drv_fault_latched = false;
        integral_term_ = 0.0F;
        if (diag_.self_test_state == SelfTestState::kRunning) {
            diag_.self_test_state = SelfTestState::kFailed;
        }
    }

    if (cmd.has_phone_imu) {
        if (!cmd.has_phone_rates && has_prev_phone_pitch_ &&
            cmd.timestamp_ms > last_phone_packet_ms_) {
            const float dt_pkt =
                static_cast<float>(cmd.timestamp_ms - last_phone_packet_ms_) * 1e-3F;
            if (dt_pkt >= 0.002F && dt_pkt <= 0.25F) {
                derived_phone_rate_dps_ = (cmd.phone_pitch_deg - prev_phone_pitch_deg_) / dt_pkt;
            }
        }
        prev_phone_pitch_deg_ = cmd.phone_pitch_deg;
        phone_propagated_pitch_deg_ = cmd.phone_pitch_deg;
        last_phone_packet_ms_ = cmd.timestamp_ms;
        has_prev_phone_pitch_ = true;
    }

    last_cmd_ = cmd;
    last_cmd_.velocity = clamp(cmd.velocity, -1.0F, 1.0F);
    last_cmd_.turn_rate = clamp(cmd.turn_rate, -1.0F, 1.0F);
    return true;
}

void BalanceCore::emergency_stop() {
    last_cmd_.armed = false;
    last_cmd_.velocity = 0.0F;
    last_cmd_.turn_rate = 0.0F;
    integral_term_ = 0.0F;
    last_left_cmd_ = 0.0F;
    last_right_cmd_ = 0.0F;
    if (diag_.self_test_state == SelfTestState::kRunning) {
        diag_.self_test_state = SelfTestState::kFailed;
    }
}

ImuSample BalanceCore::step_sim_pendulum(float dt_sec) {
    constexpr float kGravityAccel = 120.0F;
    constexpr float kMotorAuthority = 8.0F;
    constexpr float kFrictionDamp = 0.6F;

    const float avg_pwm = 0.5F * (last_left_cmd_ + last_right_cmd_);
    const float diff_pwm = 0.5F * (last_left_cmd_ - last_right_cmd_);
    const float theta_rad = sim_theta_deg_ * (3.14159265F / 180.0F);
    const float alpha = (kGravityAccel * std::sin(theta_rad)) - (kMotorAuthority * avg_pwm) -
                        (kFrictionDamp * sim_omega_dps_);

    sim_omega_dps_ += alpha * dt_sec;
    sim_theta_deg_ = clamp(sim_theta_deg_ + (sim_omega_dps_ * dt_sec), -65.0F, 65.0F);
    sim_yaw_dps_ = (0.7F * sim_yaw_dps_) + (0.9F * diff_pwm);

    ImuSample s{};
    s.accel_pitch_deg = sim_theta_deg_;
    s.gyro_pitch_rate_dps = sim_omega_dps_;
    s.gyro_yaw_rate_dps = sim_yaw_dps_;
    s.valid = true;
    s.accel_mag_g = 1.0F;
    return s;
}

bool BalanceCore::build_phone_imu_sample(float dt_sec, uint64_t now_ms, ImuSample& out_sample) {
    if (!last_cmd_.has_phone_imu || !has_prev_phone_pitch_ || now_ms < last_phone_packet_ms_ ||
        (now_ms - last_phone_packet_ms_) > kMaxPhoneImuAgeMs) {
        return false;
    }
    const float pitch_rate =
        last_cmd_.has_phone_rates ? last_cmd_.phone_pitch_rate_dps : derived_phone_rate_dps_;
    // Smoothly propagate gyro rate across intermediate 10 ms ticks between USB packets
    if (now_ms > last_phone_packet_ms_) {
        phone_propagated_pitch_deg_ += pitch_rate * dt_sec;
    }

    out_sample.accel_pitch_deg = phone_propagated_pitch_deg_;
    out_sample.gyro_pitch_rate_dps = pitch_rate;
    out_sample.gyro_yaw_rate_dps = last_cmd_.has_phone_rates ? last_cmd_.phone_yaw_rate_dps : 0.0F;
    out_sample.accel_mag_g = 1.0F;
    out_sample.valid = true;
    return true;
}

void BalanceCore::update_dual_imu_check() {
    if (diag_.imu_source != ImuSource::kLocalMpu6050 || !last_cmd_.has_phone_imu ||
        !filter_initialized_) {
        return;
    }
    if (!dual_anchor_valid_) {
        anchor_pico_pitch_ = pitch_deg_;
        anchor_phone_pitch_ = last_cmd_.phone_pitch_deg;
        dual_anchor_valid_ = true;
        return;
    }
    const float d_pico = pitch_deg_ - anchor_pico_pitch_;
    const float d_phone = last_cmd_.phone_pitch_deg - anchor_phone_pitch_;

    if (std::fabs(d_phone) >= 7.0F) {
        if (std::fabs(d_pico) < 1.5F) {
            diag_.imu_axis_mismatch = true;
        } else {
            diag_.imu_axis_mismatch = false;
            diag_.imu_sign_mismatch = ((d_pico * d_phone) < 0.0F);
        }
        anchor_pico_pitch_ = pitch_deg_;
        anchor_phone_pitch_ = last_cmd_.phone_pitch_deg;
    }
}

void BalanceCore::apply_motor_mapping(float& left_pwm, float& right_pwm) const {
    if (map_.swap_left_right_motors) {
        const float tmp = left_pwm;
        left_pwm = right_pwm;
        right_pwm = tmp;
    }
    if (map_.invert_left_motor) {
        left_pwm = -left_pwm;
    }
    if (map_.invert_right_motor) {
        right_pwm = -right_pwm;
    }
}

ReflexOutput BalanceCore::run_self_test_tick(const ImuSample& sample, bool drv_fault_active) {
    ReflexOutput out{};
    out.pitch_deg = pitch_deg_;
    out.pitch_rate_dps = sample.gyro_pitch_rate_dps;
    out.yaw_rate_dps = sample.gyro_yaw_rate_dps;
    out.consecutive_imu_errors = consecutive_imu_errors_;

    if (drv_fault_active) {
        diag_.drv_fault_latched = true;
        diag_.self_test_state = SelfTestState::kFailed;
        return out;
    }

    float left = 0.0F;
    float right = 0.0F;
    const uint32_t p = kSelfTestTicksPerPhase;

    if (self_test_tick_ < p) {
        left = kSelfTestPwm;
        st_left_yaw_sum_ += sample.gyro_yaw_rate_dps;
        st_left_pitch_sum_ += sample.gyro_pitch_rate_dps;
    } else if (self_test_tick_ < (2U * p)) {
        // Settle pause between Left and Right pulses
    } else if (self_test_tick_ < (3U * p)) {
        right = kSelfTestPwm;
        st_right_yaw_sum_ += sample.gyro_yaw_rate_dps;
        st_right_pitch_sum_ += sample.gyro_pitch_rate_dps;
    } else {
        const auto denom = static_cast<float>(p);
        diag_.left_test_yaw_dps = st_left_yaw_sum_ / denom;
        diag_.right_test_yaw_dps = st_right_yaw_sum_ / denom;
        diag_.left_test_pitch_dps = st_left_pitch_sum_ / denom;
        diag_.right_test_pitch_dps = st_right_pitch_sum_ / denom;

        constexpr float kMinMotionDps = 3.0F;
        diag_.left_motor_moved = (std::fabs(diag_.left_test_yaw_dps) >= kMinMotionDps) ||
                                 (std::fabs(diag_.left_test_pitch_dps) >= kMinMotionDps);
        diag_.right_motor_moved = (std::fabs(diag_.right_test_yaw_dps) >= kMinMotionDps) ||
                                  (std::fabs(diag_.right_test_pitch_dps) >= kMinMotionDps);
        diag_.self_test_state = (diag_.left_motor_moved && diag_.right_motor_moved)
                                    ? SelfTestState::kPassed
                                    : SelfTestState::kFailed;
    }

    ++self_test_tick_;
    apply_motor_mapping(left, right);
    out.left_pwm = left;
    out.right_pwm = right;
    last_left_cmd_ = left;
    last_right_cmd_ = right;
    out.drivers_enabled = !sim_mode_;
    return out;
}

ReflexOutput BalanceCore::step(const ImuSample& imu, float dt_sec, uint64_t now_ms,
                               bool drv_fault_active) {
    ReflexOutput out{};
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0F || dt_sec > 0.25F) {
        dt_sec = 0.01F;
    }

    // Select active IMU source: SIM > Local MPU-6050 > Fresh Pixel 4 USB IMU (only when no local
    // MPU-6050 is present, preventing mid-flight jumps if phone camera is mounted at a tilt!)
    ImuSample sample{};
    bool have_valid_source = false;
    if (sim_mode_) {
        sample = step_sim_pendulum(dt_sec);
        diag_.imu_source = ImuSource::kSim;
        have_valid_source = true;
    } else if (is_finite_sample(imu)) {
        sample = imu;
        local_imu_ever_seen_ = true;
        diag_.imu_source = ImuSource::kLocalMpu6050;
        have_valid_source = true;
    } else if (!local_imu_ever_seen_ && build_phone_imu_sample(dt_sec, now_ms, sample)) {
        diag_.imu_source = ImuSource::kPhoneUsb;
        diag_.imu_sign_mismatch = false;
        diag_.imu_axis_mismatch = false;
        have_valid_source = true;
    }

    if (have_valid_source) {
        consecutive_imu_errors_ = 0;
        if (map_.invert_pitch) {
            sample.accel_pitch_deg = -sample.accel_pitch_deg;
            sample.gyro_pitch_rate_dps = -sample.gyro_pitch_rate_dps;
        }
        cached_imu_ = sample;
        diag_.gravity_ok = (sample.accel_mag_g >= 0.65F && sample.accel_mag_g <= 1.35F);
    } else {
        ++consecutive_imu_errors_;
        sample = cached_imu_;
        diag_.gravity_ok = false;
        if (consecutive_imu_errors_ > kMaxConsecutiveImuErrors) {
            diag_.imu_source = ImuSource::kNone;
        }
    }
    out.consecutive_imu_errors = consecutive_imu_errors_;

    if (!filter_initialized_ || diag_.imu_source == ImuSource::kPhoneUsb) {
        // Seed on first sample, or use Pixel 4's hardware-fused GAME_ROTATION_VECTOR pitch directly
        pitch_deg_ = sample.accel_pitch_deg;
        filter_initialized_ = true;
    } else {
        const float gyro_pred = pitch_deg_ + (sample.gyro_pitch_rate_dps * dt_sec);
        pitch_deg_ = (cfg_.complementary_alpha * gyro_pred) +
                     ((1.0F - cfg_.complementary_alpha) * sample.accel_pitch_deg);
    }

    if (!std::isfinite(pitch_deg_)) {
        pitch_deg_ = 0.0F;
        integral_term_ = 0.0F;
        out.non_finite_fault = true;
        out.drivers_enabled = false;
        last_left_cmd_ = 0.0F;
        last_right_cmd_ = 0.0F;
        return out;
    }

    update_dual_imu_check();

    out.pitch_deg = pitch_deg_;
    out.pitch_rate_dps = sample.gyro_pitch_rate_dps;
    out.yaw_rate_dps = sample.gyro_yaw_rate_dps;

    if (drv_fault_active && !sim_mode_) {
        diag_.drv_fault_latched = true;
    }

    // 1. Deadman switch check (250 ms heartbeat budget from Pixel 4 over USB)
    const bool deadman_expired = !last_cmd_.armed || (now_ms < last_cmd_.timestamp_ms) ||
                                 ((now_ms - last_cmd_.timestamp_ms) > kDeadmanTimeoutMs);
    out.deadman_expired = deadman_expired;

    // 2. Crash angle & prolonged IMU blindness safety cutoffs
    if (std::fabs(pitch_deg_) > cfg_.crash_angle_deg) {
        latched_crash_ = true;
    }
    out.crashed = latched_crash_;

    if (deadman_expired || latched_crash_ || diag_.drv_fault_latched ||
        consecutive_imu_errors_ > kMaxConsecutiveImuErrors) {
        if (diag_.self_test_state == SelfTestState::kRunning) {
            diag_.self_test_state = SelfTestState::kFailed;
        }
        integral_term_ = 0.0F;
        out.drivers_enabled = false;
        out.left_pwm = 0.0F;
        out.right_pwm = 0.0F;
        last_left_cmd_ = 0.0F;
        last_right_cmd_ = 0.0F;
        return out;
    }

    if (diag_.self_test_state == SelfTestState::kRunning) {
        return run_self_test_tick(sample, drv_fault_active);
    }

    // 3. PID + Gyro-rate derivative (avoids setpoint derivative kick)
    const float target_deg = cfg_.target_angle_deg + (last_cmd_.velocity * cfg_.max_tilt_deg);
    const float error = pitch_deg_ - target_deg;

    integral_term_ += cfg_.ki * error * dt_sec;
    integral_term_ = clamp(integral_term_, -cfg_.integral_limit, cfg_.integral_limit);

    const float pid_out =
        (cfg_.kp * error) + integral_term_ + (cfg_.kd * sample.gyro_pitch_rate_dps);

    // 4. Differential steering + yaw damping
    const float turn_offset =
        (last_cmd_.turn_rate * cfg_.turn_gain) - (sample.gyro_yaw_rate_dps * cfg_.yaw_damping);

    float left = apply_deadband(pid_out + turn_offset, cfg_.min_power_visible);
    float right = apply_deadband(pid_out - turn_offset, cfg_.min_power_visible);
    apply_motor_mapping(left, right);

    if (!std::isfinite(left) || !std::isfinite(right)) {
        integral_term_ = 0.0F;
        out.non_finite_fault = true;
        out.drivers_enabled = false;
        last_left_cmd_ = 0.0F;
        last_right_cmd_ = 0.0F;
        return out;
    }

    out.left_pwm = clamp(left, -100.0F, 100.0F);
    out.right_pwm = clamp(right, -100.0F, 100.0F);
    last_left_cmd_ = out.left_pwm;
    last_right_cmd_ = out.right_pwm;
    out.drivers_enabled = !sim_mode_;
    return out;
}

float BalanceCore::clamp(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

float BalanceCore::apply_deadband(float pwm, float min_visible) {
    if (min_visible <= 0.0F || std::fabs(pwm) < 0.05F) {
        return pwm;
    }
    const float mag = min_visible + (std::fabs(pwm) * (1.0F - (min_visible / 100.0F)));
    return std::copysign(mag, pwm);
}

bool parse_usb_line(const char* line, uint64_t now_ms, BalanceCore& core, bool& out_is_ping,
                    bool* out_is_diag) {
    out_is_ping = false;
    if (out_is_diag != nullptr) {
        *out_is_diag = false;
    }
    if (line == nullptr) {
        return false;
    }
    const size_t len = strnlen(line, BalanceCore::kMaxUsbLineBytes);
    if (len == 0 || len == BalanceCore::kMaxUsbLineBytes) {
        return false;
    }

    if (std::strcmp(line, "STOP") == 0) {
        core.emergency_stop();
        return true;
    }
    if (std::strcmp(line, "PING") == 0) {
        out_is_ping = true;
        return true;
    }
    if (std::strcmp(line, "DIAG") == 0) {
        if (out_is_diag != nullptr) {
            *out_is_diag = true;
        }
        return true;
    }
    if (std::strcmp(line, "SELFTEST") == 0) {
        return core.start_self_test();
    }
    if (std::strncmp(line, "SIM,", 4) == 0) {
        const char* cursor = line + 4;
        bool enable = false;
        if (!parse_next_bit(cursor, enable, true) || *cursor != '\0') {
            return false;
        }
        core.set_sim_mode(enable);
        return true;
    }
    if (std::strncmp(line, "MAP,", 4) == 0) {
        const char* cursor = line + 4;
        HardwareMapping m{};
        if (!parse_next_bit(cursor, m.invert_pitch, false) ||
            !parse_next_bit(cursor, m.swap_xy_axes, false) ||
            !parse_next_bit(cursor, m.invert_left_motor, false) ||
            !parse_next_bit(cursor, m.invert_right_motor, false) ||
            !parse_next_bit(cursor, m.swap_left_right_motors, true) || *cursor != '\0') {
            return false;
        }
        core.set_mapping(m);
        return true;
    }
    if (std::strncmp(line, "CMD,", 4) == 0) {
        const char* cursor = line + 4;
        float vel = 0.0F;
        float turn = 0.0F;
        bool armed = false;
        float phone_pitch = 0.0F;
        float phone_pitch_rate = 0.0F;
        float phone_yaw_rate = 0.0F;
        bool has_phone_imu = false;
        bool has_phone_rates = false;

        if (!parse_next_float(cursor, vel, false) || !parse_next_float(cursor, turn, false) ||
            !parse_next_bit(cursor, armed, true)) {
            return false;
        }
        if (*cursor != '\0') {
            if (!parse_next_float(cursor, phone_pitch, true)) {
                return false;
            }
            has_phone_imu = true;
        }
        if (*cursor != '\0') {
            if (!parse_next_float(cursor, phone_pitch_rate, false) ||
                !parse_next_float(cursor, phone_yaw_rate, true)) {
                return false;
            }
            has_phone_rates = true;
        }
        if (*cursor != '\0') {
            return false;
        }

        HostCommand cmd{};
        cmd.velocity = vel;
        cmd.turn_rate = turn;
        cmd.armed = armed;
        cmd.phone_pitch_deg = phone_pitch;
        cmd.phone_pitch_rate_dps = phone_pitch_rate;
        cmd.phone_yaw_rate_dps = phone_yaw_rate;
        cmd.has_phone_imu = has_phone_imu;
        cmd.has_phone_rates = has_phone_rates;
        cmd.timestamp_ms = now_ms;
        return core.apply_command(cmd);
    }
    if (std::strncmp(line, "TUNE,", 5) == 0) {
        const char* cursor = line + 5;
        PidConfig cfg = core.config();
        if (!parse_next_float(cursor, cfg.kp, false) || !parse_next_float(cursor, cfg.ki, false) ||
            !parse_next_float(cursor, cfg.kd, true)) {
            return false;
        }
        if (*cursor != '\0' && !parse_next_float(cursor, cfg.target_angle_deg, true)) {
            return false;
        }
        if (*cursor != '\0' && !parse_next_float(cursor, cfg.min_power_visible, true)) {
            return false;
        }
        if (*cursor != '\0') {
            return false;
        }
        return core.set_config(cfg);
    }
    return false;
}

} // namespace balance
