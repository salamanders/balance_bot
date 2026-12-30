#include "balance_core.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <system_error>

namespace balance {

namespace {

[[nodiscard]] std::optional<std::string_view> consume_token(std::string_view& sv) noexcept {
    if (sv.empty()) {
        return std::nullopt;
    }
    const size_t comma = sv.find(',');
    if (comma == std::string_view::npos) {
        const auto tok = sv;
        sv = {};
        return tok;
    }
    const auto tok = sv.substr(0, comma);
    sv.remove_prefix(comma + 1);
    return tok;
}

[[nodiscard]] std::optional<float> consume_float(std::string_view& sv) noexcept {
    const auto tok = consume_token(sv);
    if (!tok || tok->empty()) {
        return std::nullopt;
    }
    const char* begin = tok->data();
    const char* const end = begin + tok->size();
    if (*begin == '+') {
        ++begin;
        if (begin == end || *begin == '+' || *begin == '-') {
            return std::nullopt;
        }
    }
    if (begin == end) {
        return std::nullopt;
    }
    float val = 0.0F;
    const auto [ptr, ec] = std::from_chars(begin, end, val);
    if (ec != std::errc{} || ptr != end || !std::isfinite(val)) {
        return std::nullopt;
    }
    return val;
}

[[nodiscard]] bool consume_optional_float(std::string_view& sv, float& out) noexcept {
    if (sv.empty()) {
        return true;
    }
    const auto val = consume_float(sv);
    if (!val) {
        return false;
    }
    out = *val;
    return true;
}

[[nodiscard]] std::optional<bool> consume_bit(std::string_view& sv) noexcept {
    const auto tok = consume_token(sv);
    if (!tok || tok->size() != 1) {
        return std::nullopt;
    }
    if ((*tok)[0] == '0') {
        return false;
    }
    if ((*tok)[0] == '1') {
        return true;
    }
    return std::nullopt;
}

} // namespace

BalanceCore::BalanceCore(const PidConfig& cfg) noexcept
    : cfg_(is_valid_config(cfg) ? cfg : PidConfig{}) {}

void BalanceCore::reset() noexcept {
    integral_term_ = 0.0F;
    latched_crash_ = false;
    pitch_deg_ = 0.0F;
    pitch_rate_dps_ = 0.0F;
    yaw_rate_dps_ = 0.0F;
    consecutive_imu_errors_ = 0;
    has_prev_phone_pitch_ = false;
    last_phone_packet_ = std::chrono::milliseconds{0};
    derived_phone_rate_dps_ = 0.0F;
}

bool BalanceCore::is_valid_config(const PidConfig& cfg) noexcept {
    return std::isfinite(cfg.kp) && std::isfinite(cfg.ki) && std::isfinite(cfg.kd) &&
           std::isfinite(cfg.target_angle_deg) && std::isfinite(cfg.integral_limit) &&
           std::isfinite(cfg.min_power_visible) && std::isfinite(cfg.crash_angle_deg) &&
           cfg.kp >= 0.0F && cfg.ki >= 0.0F && cfg.kd >= 0.0F &&
           std::fabs(cfg.target_angle_deg) <= 20.0F && cfg.integral_limit >= 0.0F &&
           cfg.min_power_visible >= 0.0F && cfg.min_power_visible <= 95.0F &&
           cfg.crash_angle_deg > 10.0F && cfg.crash_angle_deg <= 80.0F;
}

bool BalanceCore::set_config(const PidConfig& cfg) noexcept {
    if (!is_valid_config(cfg)) {
        return false;
    }
    cfg_ = cfg;
    integral_term_ = std::clamp(integral_term_, -cfg_.integral_limit, cfg_.integral_limit);
    return true;
}

void BalanceCore::disarm(ReflexOutput& out, bool non_finite) noexcept {
    integral_term_ = 0.0F;
    out.drivers_enabled = false;
    out.left_pwm = 0.0F;
    out.right_pwm = 0.0F;
    if (non_finite) {
        out.non_finite_fault = true;
    }
}

bool BalanceCore::apply_command(const HostCommand& cmd) noexcept {
    const bool valid_imu = !cmd.phone_pitch_deg || std::isfinite(*cmd.phone_pitch_deg);
    const bool valid_rates = !cmd.phone_rates || (std::isfinite(cmd.phone_rates->pitch_dps) &&
                                                  std::isfinite(cmd.phone_rates->yaw_dps));
    if (!std::isfinite(cmd.velocity) || !std::isfinite(cmd.turn_rate) || !valid_imu ||
        !valid_rates) {
        return false;
    }

    if (cmd.phone_pitch_deg) {
        if (!cmd.phone_rates && has_prev_phone_pitch_ && cmd.timestamp > last_phone_packet_) {
            const float dt_pkt =
                std::chrono::duration<float>(cmd.timestamp - last_phone_packet_).count();
            derived_phone_rate_dps_ =
                (dt_pkt >= 0.002F && dt_pkt <= 0.25F)
                    ? ((*cmd.phone_pitch_deg - prev_phone_pitch_deg_) / dt_pkt)
                    : 0.0F;
        }
        prev_phone_pitch_deg_ = *cmd.phone_pitch_deg;
        phone_propagated_pitch_deg_ = *cmd.phone_pitch_deg;
        last_phone_packet_ = cmd.timestamp;
        has_prev_phone_pitch_ = true;
    }

    if (!cmd.armed) {
        integral_term_ = 0.0F;
        // Only clear crash latch once upright or resting on ~20 deg bumpers (keeps /status
        // truthful)
        if (!has_prev_phone_pitch_ || std::fabs(phone_propagated_pitch_deg_) <= 25.0F) {
            latched_crash_ = false;
        }
    }

    last_cmd_ = cmd;
    last_cmd_.velocity = std::clamp(cmd.velocity, -1.0F, 1.0F);
    last_cmd_.turn_rate = std::clamp(cmd.turn_rate, -1.0F, 1.0F);
    return true;
}

void BalanceCore::emergency_stop() noexcept {
    last_cmd_.armed = false;
    last_cmd_.velocity = 0.0F;
    last_cmd_.turn_rate = 0.0F;
    integral_term_ = 0.0F;
}

std::optional<BalanceCore::PhoneImuReading>
BalanceCore::read_fresh_phone_imu(std::chrono::duration<float> dt,
                                  std::chrono::milliseconds now) noexcept {
    if (!last_cmd_.phone_pitch_deg || !has_prev_phone_pitch_ || now < last_phone_packet_ ||
        (now - last_phone_packet_) > kMaxPhoneImuAge) {
        return std::nullopt;
    }
    const float pitch_rate =
        last_cmd_.phone_rates ? last_cmd_.phone_rates->pitch_dps : derived_phone_rate_dps_;
    if (now > last_phone_packet_) {
        phone_propagated_pitch_deg_ += pitch_rate * dt.count();
    }
    return PhoneImuReading{
        .pitch_deg = phone_propagated_pitch_deg_,
        .pitch_rate_dps = pitch_rate,
        .yaw_rate_dps = last_cmd_.phone_rates ? last_cmd_.phone_rates->yaw_dps : 0.0F,
    };
}

ReflexOutput BalanceCore::step(std::chrono::duration<float> dt,
                               std::chrono::milliseconds now) noexcept {
    ReflexOutput out{};
    float dt_sec = dt.count();
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0F || dt_sec > 0.25F) {
        dt_sec = 0.01F;
    }

    // 1. Phone-IMU over USB (100 Hz gyro propagation + 60 ms staleness guard)
    if (const auto sample = read_fresh_phone_imu(std::chrono::duration<float>{dt_sec}, now)) {
        consecutive_imu_errors_ = 0;
        pitch_deg_ = sample->pitch_deg;
        pitch_rate_dps_ = sample->pitch_rate_dps;
        yaw_rate_dps_ = sample->yaw_rate_dps;
    } else {
        ++consecutive_imu_errors_;
    }
    out.consecutive_imu_errors = consecutive_imu_errors_;

    if (!std::isfinite(pitch_deg_) || !std::isfinite(pitch_rate_dps_)) {
        pitch_deg_ = 0.0F;
        pitch_rate_dps_ = 0.0F;
        disarm(out, /*non_finite=*/true);
        return out;
    }

    out.pitch_deg = pitch_deg_;
    out.pitch_rate_dps = pitch_rate_dps_;
    out.yaw_rate_dps = yaw_rate_dps_;

    // 2. Safety cutoffs: 250 ms USB heartbeat deadman, +/-50 deg crash latch, & IMU blindness
    const bool deadman_expired = !last_cmd_.armed || (now < last_cmd_.timestamp) ||
                                 ((now - last_cmd_.timestamp) > kDeadmanTimeout);
    out.deadman_expired = deadman_expired;

    if (std::fabs(pitch_deg_) > cfg_.crash_angle_deg) {
        latched_crash_ = true;
    }
    out.crashed = latched_crash_;

    if (deadman_expired || latched_crash_ || !has_prev_phone_pitch_ ||
        consecutive_imu_errors_ > kMaxConsecutiveImuErrors) {
        disarm(out);
        return out;
    }

    // 3. Round-1 MVP stationary 100 Hz PID + gyro-rate derivative + stiction deadband
    const float error = pitch_deg_ - cfg_.target_angle_deg;

    integral_term_ = std::clamp(integral_term_ + (cfg_.ki * error * dt_sec), -cfg_.integral_limit,
                                cfg_.integral_limit);

    const float pid_out = (cfg_.kp * error) + integral_term_ + (cfg_.kd * pitch_rate_dps_);

    /* NEXT ROUND (1.g & 1.j): Intentional velocity lean, differential steering, yaw damping & MAP
    const float target_deg = cfg_.target_angle_deg + (last_cmd_.velocity * cfg_.max_tilt_deg);
    const float turn_offset =
        (last_cmd_.turn_rate * cfg_.turn_gain) - (yaw_rate_dps_ * cfg_.yaw_damping);
    float left = apply_deadband(pid_out + turn_offset, cfg_.min_power_visible);
    float right = apply_deadband(pid_out - turn_offset, cfg_.min_power_visible);
    apply_motor_mapping(left, right);
    */

    const float sym_pwm = apply_deadband(pid_out, cfg_.min_power_visible);
    if (!std::isfinite(sym_pwm)) {
        disarm(out, /*non_finite=*/true);
        return out;
    }

    const float clamped_pwm = std::clamp(sym_pwm, -100.0F, 100.0F);
    out.left_pwm = clamped_pwm;
    out.right_pwm = clamped_pwm;
    out.drivers_enabled = true;
    return out;
}

/* NEXT ROUND (1.i, 1.j, 1.k, 1.l): Full implementations preserved verbatim for Round 2:

ImuSample BalanceCore::step_sim_pendulum(float dt_sec) {
    constexpr float kGravityAccel = 120.0F;
    constexpr float kMotorAuthority = 8.0F;
    constexpr float kFrictionDamp = 0.6F;

    const float avg_pwm = 0.5F * (last_left_cmd_ + last_right_cmd_);
    const float diff_pwm = 0.5F * (last_left_cmd_ - last_right_cmd_);
    const float theta_rad = sim_theta_deg_ * kDegToRad;
    const float alpha = (kGravityAccel * std::sin(theta_rad)) - (kMotorAuthority * avg_pwm) -
                        (kFrictionDamp * sim_omega_dps_);

    sim_omega_dps_ += alpha * dt_sec;
    sim_theta_deg_ = std::clamp(sim_theta_deg_ + (sim_omega_dps_ * dt_sec), -65.0F, 65.0F);
    sim_yaw_dps_ = (0.7F * sim_yaw_dps_) + (0.9F * diff_pwm);

    ImuSample s{};
    s.accel_pitch_deg = sim_theta_deg_;
    s.gyro_pitch_rate_dps = sim_omega_dps_;
    s.gyro_yaw_rate_dps = sim_yaw_dps_;
    s.valid = true;
    s.accel_mag_g = 1.0F;
    return s;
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
        std::swap(left_pwm, right_pwm);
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
*/

float BalanceCore::apply_deadband(float pwm, float min_visible) noexcept {
    if (min_visible <= 0.0F) {
        return pwm;
    }
    const float abs_pwm = std::fabs(pwm);
    if (abs_pwm < 0.5F) {
        return 0.0F;
    }
    const float mag = min_visible + (abs_pwm * (1.0F - (min_visible / 100.0F)));
    return std::copysign(mag, pwm);
}

ParseResult parse_usb_line(std::string_view line, std::chrono::milliseconds now,
                           BalanceCore& core) noexcept {
    if (line.empty() || line.size() >= BalanceCore::kMaxUsbLineBytes) {
        return ParseResult::kEmptyOrTooLong;
    }
    if (line.ends_with(',')) {
        return ParseResult::kBadFormat;
    }

    if (line == "STOP") {
        core.emergency_stop();
        return ParseResult::kOk;
    }

    /* NEXT ROUND (1.j, 1.k, 1.l, 1.m): PING, DIAG, SELFTEST, SIM, and MAP USB commands
    if (line == "PING") { out_is_ping = true; return true; }
    if (line == "DIAG") { if (out_is_diag != nullptr) *out_is_diag = true; return true; }
    if (line == "SELFTEST") { return core.start_self_test(); }
    if (line.starts_with("SIM,")) {
        line.remove_prefix(4);
        const auto en = consume_bit(line);
        if (!en || !line.empty()) return false;
        core.set_sim_mode(*en);
        return true;
    }
    if (line.starts_with("MAP,")) {
        line.remove_prefix(4);
        const auto ip = consume_bit(line), xy = consume_bit(line);
        const auto il = consume_bit(line), ir = consume_bit(line), slr = consume_bit(line);
        if (!ip || !xy || !il || !ir || !slr || !line.empty()) return false;
        core.set_mapping(HardwareMapping{*ip, *xy, *il, *ir, *slr});
        return true;
    }
    */

    if (line.starts_with("CMD,")) {
        line.remove_prefix(4);
        const auto vel = consume_float(line);
        const auto turn = consume_float(line);
        const auto armed = consume_bit(line);
        if (!vel || !turn || !armed) {
            return ParseResult::kBadFormat;
        }

        HostCommand cmd{
            .velocity = *vel,
            .turn_rate = *turn,
            .armed = *armed,
            .timestamp = now,
        };
        if (!line.empty()) {
            const auto pitch = consume_float(line);
            if (!pitch) {
                return ParseResult::kBadFormat;
            }
            cmd.phone_pitch_deg = pitch;
        }
        if (!line.empty()) {
            const auto pitch_rate = consume_float(line);
            const auto yaw_rate = consume_float(line);
            if (!pitch_rate || !yaw_rate) {
                return ParseResult::kBadFormat;
            }
            cmd.phone_rates = PhoneRates{.pitch_dps = *pitch_rate, .yaw_dps = *yaw_rate};
        }
        if (!line.empty()) {
            return ParseResult::kBadFormat;
        }
        return core.apply_command(cmd) ? ParseResult::kOk : ParseResult::kInvalidValue;
    }

    if (line.starts_with("TUNE,")) {
        line.remove_prefix(5);
        PidConfig cfg = core.config();
        const auto kp = consume_float(line);
        const auto ki = consume_float(line);
        const auto kd = consume_float(line);
        if (!kp || !ki || !kd) {
            return ParseResult::kBadFormat;
        }
        cfg.kp = *kp;
        cfg.ki = *ki;
        cfg.kd = *kd;
        if (!consume_optional_float(line, cfg.target_angle_deg) ||
            !consume_optional_float(line, cfg.min_power_visible) || !line.empty()) {
            return ParseResult::kBadFormat;
        }
        return core.set_config(cfg) ? ParseResult::kOk : ParseResult::kInvalidValue;
    }
    return ParseResult::kUnknownCommand;
}

int format_telemetry(const ReflexOutput& out, std::span<char> buf) noexcept {
    if (buf.empty()) {
        return -1;
    }
    const int n =
        std::snprintf(buf.data(), buf.size(), "TEL,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d,%lu\n",
                      static_cast<double>(out.pitch_deg), static_cast<double>(out.pitch_rate_dps),
                      static_cast<double>(out.yaw_rate_dps), static_cast<double>(out.left_pwm),
                      static_cast<double>(out.right_pwm), out.drivers_enabled ? 1 : 0,
                      out.crashed ? 1 : 0, static_cast<unsigned long>(out.consecutive_imu_errors));
    if (n < 0 || static_cast<size_t>(n) >= buf.size()) {
        return -1;
    }
    return n;
}

} // namespace balance
