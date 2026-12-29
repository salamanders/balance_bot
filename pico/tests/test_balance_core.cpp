#include "balance_core.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

using balance::BalanceCore;
using balance::HostCommand;
using balance::ImuSample;
using balance::PidConfig;

namespace {

// Deterministic xorshift32 PRNG for reproducible fuzz testing (zero heap allocation).
uint32_t next_rng(uint32_t& state) {
    uint32_t x = state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    state = x;
    return x;
}

void test_basic_safety_and_deadman() {
    // 1. Disarmed on boot
    BalanceCore core{};
    auto out = core.step(ImuSample{5.0F, 0.0F, 0.0F, true}, 0.01F, 100);
    assert(!out.drivers_enabled);
    assert(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 2. Arm via USB command -> drives forward when leaning forward (+5 deg)
    bool is_ping = false;
    assert(balance::parse_usb_line("CMD,0.0,0.0,1", 100, core, is_ping));
    assert(!is_ping);
    out = core.step(ImuSample{5.0F, 10.0F, 0.0F, true}, 0.01F, 110);
    assert(out.drivers_enabled);
    assert(out.left_pwm > 18.0F && out.right_pwm > 18.0F);

    // 3. Deadman switch disarms automatically if Pixel 4 stops heartbeating (> 250 ms)
    out = core.step(ImuSample{5.0F, 0.0F, 0.0F, true}, 0.01F, 400);
    assert(out.deadman_expired);
    assert(!out.drivers_enabled);
    assert(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 4. Crash cutoff latches > 50 deg until explicitly disarmed
    for (uint64_t i = 0; i < 40; ++i) {
        const uint64_t t = 500 + (i * 10);
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        out = core.step(ImuSample{60.0F, 150.0F, 0.0F, true}, 0.01F, t);
    }
    assert(out.crashed);
    assert(!out.drivers_enabled);

    // Still latched even when stood back upright while still armed
    for (uint64_t i = 0; i < 40; ++i) {
        const uint64_t t = 920 + (i * 10);
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        out = core.step(ImuSample{0.0F, -150.0F, 0.0F, true}, 0.01F, t);
    }
    assert(out.crashed);
    assert(!out.drivers_enabled);

    // Disarm clears latch once upright
    assert(balance::parse_usb_line("CMD,0.0,0.0,0", 1350, core, is_ping));
    assert(balance::parse_usb_line("CMD,0.0,0.0,1", 1360, core, is_ping));
    out = core.step(ImuSample{2.0F, 0.0F, 0.0F, true}, 0.01F, 1365);
    assert(!out.crashed);
    assert(out.drivers_enabled);

    // 5. Transient I2C glitch tolerance vs prolonged blindness disarm
    out = core.step(ImuSample{0.0F, 0.0F, 0.0F, false}, 0.01F, 1370);
    assert(out.drivers_enabled);
    assert(out.consecutive_imu_errors == 1);

    for (uint64_t i = 0; i < 11; ++i) {
        const uint64_t t = 1380 + (i * 10);
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        out = core.step(ImuSample{0.0F, 0.0F, 0.0F, false}, 0.01F, t);
    }
    assert(!out.drivers_enabled);
}

void test_nan_inf_and_validation_guards() {
    BalanceCore core{};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    bool is_ping = false;
    // Reject non-finite/garbage/trailing commands and out-of-bounds tunes
    assert(!balance::parse_usb_line(nullptr, 100, core, is_ping));
    assert(!balance::parse_usb_line("", 100, core, is_ping));
    assert(!balance::parse_usb_line("CMD,nan,0.0,1", 100, core, is_ping));
    assert(!balance::parse_usb_line("CMD,0.0,inf,1", 100, core, is_ping));
    assert(!balance::parse_usb_line("CMD,0.0,0.0,2", 100, core, is_ping));
    assert(!balance::parse_usb_line("CMD,0.0,0.0,1,extra,junk", 100, core, is_ping));
    assert(!balance::parse_usb_line("TUNE,-5.0,0.0,0.5", 100, core, is_ping));
    assert(!balance::parse_usb_line("TUNE,10.0,nan,0.5", 100, core, is_ping));
    assert(!balance::parse_usb_line("TUNE,10.0,0.0,0.5,0.0,120.0", 100, core, is_ping));
    assert(!balance::parse_usb_line("STOPX", 100, core, is_ping));
    assert(!balance::parse_usb_line("PING!", 100, core, is_ping));

    // Direct API guards
    const bool rejected_nan_vel =
        core.apply_command(HostCommand{nan, 0.0F, true, 0.0F, false, 100});
    assert(!rejected_nan_vel);
    const bool rejected_inf_turn =
        core.apply_command(HostCommand{0.0F, inf, true, 0.0F, false, 100});
    assert(!rejected_inf_turn);

    PidConfig bad_cfg{};
    bad_cfg.kp = inf;
    const bool rejected_inf_kp = core.set_config(bad_cfg);
    assert(!rejected_inf_kp);

    // Valid command + valid initial IMU sample
    assert(balance::parse_usb_line("CMD,0.0,0.0,1,1.25", 100, core, is_ping));
    auto out = core.step(ImuSample{1.0F, 0.0F, 0.0F, true}, 0.01F, 110);
    assert(out.drivers_enabled);
    assert(!out.non_finite_fault);

    // Corrupted NaN/Inf IMU samples count as invalid glitches without poisoning filter
    out = core.step(ImuSample{nan, 0.0F, 0.0F, true}, 0.01F, 120);
    assert(out.consecutive_imu_errors == 1);
    assert(std::isfinite(out.pitch_deg) && std::isfinite(out.left_pwm));

    out = core.step(ImuSample{0.0F, inf, 0.0F, true}, 0.01F, 130);
    assert(out.consecutive_imu_errors == 2);
    assert(std::isfinite(out.pitch_deg) && std::isfinite(out.right_pwm));
}

void test_usb_parser_fuzz() {
    BalanceCore core{};
    uint32_t rng = 0xC0FFEE42U;
    std::array<char, BalanceCore::kMaxUsbLineBytes + 16> buf{};
    static constexpr const char kAlphabet[] = "CMD,TUNESTOPING0123456789.-+eEnNaAiIfF!@# \t\r\x7f";
    constexpr uint32_t kAlphaLen = static_cast<uint32_t>(sizeof(kAlphabet) - 1);

    for (uint64_t iter = 0; iter < 10000; ++iter) {
        const size_t len = static_cast<size_t>(next_rng(rng) % (buf.size() - 1));
        for (size_t i = 0; i < len; ++i) {
            buf[i] = kAlphabet[next_rng(rng) % kAlphaLen];
        }
        buf[len] = '\0';

        const uint64_t now_ms = iter * 10;
        bool is_ping = false;
        (void)balance::parse_usb_line(buf.data(), now_ms, core, is_ping);

        const auto out = core.step(ImuSample{2.0F, 1.0F, 0.0F, true}, 0.01F, now_ms);
        assert(std::isfinite(out.pitch_deg));
        assert(std::isfinite(out.left_pwm));
        assert(std::isfinite(out.right_pwm));
        assert(out.left_pwm >= -100.0F && out.left_pwm <= 100.0F);
        assert(out.right_pwm >= -100.0F && out.right_pwm <= 100.0F);
    }
}

// 1,000-tick (10 s) inverted-pendulum physics check: proves BalanceCore sign convention
// and derivative damping pull a +6 deg tilt back upright instead of diverging.
void test_inverted_pendulum_sim_stabilizes() {
    PidConfig cfg{};
    cfg.kp = 18.0F;
    cfg.ki = 0.0F;
    cfg.kd = 1.6F;
    cfg.min_power_visible = 0.0F;
    cfg.yaw_damping = 0.0F;

    BalanceCore core(cfg);
    float theta_deg = 6.0F; // Start leaning forward 6 deg
    float omega_dps = 0.0F;
    constexpr float kDt = 0.01F;
    constexpr float kGravityAccel = 120.0F; // deg/s^2 per sin(theta) (~0.25 m CoM height)
    constexpr float kMotorAuthority = 8.0F; // deg/s^2 per 1% PWM
    constexpr float kFrictionDamp = 0.6F;

    bool is_ping = false;
    for (uint64_t tick = 0; tick < 1000; ++tick) {
        const uint64_t now_ms = (tick + 1) * 10;
        if ((tick % 5) == 0) {
            assert(balance::parse_usb_line("CMD,0.0,0.0,1", now_ms, core, is_ping));
        }

        const auto out = core.step(ImuSample{theta_deg, omega_dps, 0.0F, true}, kDt, now_ms);
        assert(out.drivers_enabled);
        assert(!out.crashed);

        // Positive motor PWM accelerates wheels forward -> negative restoring pitch acceleration
        const float wheel_cmd = 0.5F * (out.left_pwm + out.right_pwm);
        const float theta_rad = theta_deg * (3.14159265F / 180.0F);
        const float alpha_dps2 = (kGravityAccel * std::sin(theta_rad)) -
                                 (kMotorAuthority * wheel_cmd) - (kFrictionDamp * omega_dps);

        omega_dps += alpha_dps2 * kDt;
        theta_deg += omega_dps * kDt;
    }

    assert(std::fabs(theta_deg) < 1.0F);
    assert(std::fabs(omega_dps) < 5.0F);
}

void test_wiring_diagnostics_selftest_and_sim() {
    BalanceCore core{};
    bool is_ping = false;
    bool is_diag = false;

    // 1. DIAG request flag
    assert(balance::parse_usb_line("DIAG", 100, core, is_ping, &is_diag));
    assert(is_diag && !is_ping);

    // 2. Dual-IMU cross-check catches backwards MPU-6050 mounting (Pico +10 deg vs Pixel -10 deg)
    assert(balance::parse_usb_line("CMD,0.0,0.0,0,0.0", 100, core, is_ping));
    (void)core.step(ImuSample{0.0F, 0.0F, 0.0F, true, 1.0F}, 0.01F, 100);
    assert(balance::parse_usb_line("CMD,0.0,0.0,0,-10.0", 110, core, is_ping));
    (void)core.step(ImuSample{10.0F, 1000.0F, 0.0F, true, 1.0F}, 0.01F, 110);
    assert(core.diagnostics().imu_sign_mismatch);

    // Remapping invert_pitch via MAP fixes sign
    assert(balance::parse_usb_line("MAP,1,0,0,0,0", 120, core, is_ping));
    assert(core.mapping().invert_pitch);
    assert(balance::parse_usb_line("MAP,0,0,0,0,0", 130, core, is_ping));

    // 3. Built-in SIM mode balances internal pendulum while keeping physical drivers_enabled FALSE
    assert(balance::parse_usb_line("TUNE,18.0,0.0,1.6,0.0,0.0", 200, core, is_ping));
    assert(balance::parse_usb_line("SIM,1", 200, core, is_ping));
    assert(core.sim_mode());

    for (uint64_t tick = 0; tick < 400; ++tick) {
        const uint64_t t = 210 + (tick * 10);
        if ((tick % 5) == 0) {
            assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        }
        const auto out = core.step(ImuSample{0.0F, 0.0F, 0.0F, false, 0.0F}, 0.01F, t);
        assert(!out.drivers_enabled); // Hardware H-bridge must stay off in SIM mode!
        assert(!out.crashed);
    }
    assert(std::fabs(core.diagnostics().sim_mode ? 0.0F : 1.0F) < 1e-5F);

    // 4. 600 ms SELFTEST runs only when armed and verifies both L and R wheels move IMU in SIM mode
    assert(balance::parse_usb_line("CMD,0.0,0.0,1", 5000, core, is_ping));
    assert(balance::parse_usb_line("SELFTEST", 5000, core, is_ping));
    assert(core.diagnostics().self_test_state == balance::SelfTestState::kRunning);

    for (uint64_t tick = 0; tick < 55; ++tick) {
        const uint64_t t = 5010 + (tick * 10);
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        (void)core.step(ImuSample{}, 0.01F, t);
    }
    assert(core.diagnostics().self_test_state == balance::SelfTestState::kPassed);
    assert(core.diagnostics().left_motor_moved);
    assert(core.diagnostics().right_motor_moved);

    // 5. DRV8833 nFAULT (missing 7.2V battery or shorted motor) immediately disarms & latches
    assert(balance::parse_usb_line("SIM,0", 6000, core, is_ping));
    assert(balance::parse_usb_line("CMD,0.0,0.0,1", 6010, core, is_ping));
    const auto fault_out =
        core.step(ImuSample{3.0F, 0.0F, 0.0F, true, 1.0F}, 0.01F, 6010, /*drv_fault_active=*/true);
    assert(!fault_out.drivers_enabled);
    assert(core.diagnostics().drv_fault_latched);
}

void test_phone_usb_imu_fallback_and_auto_upgrade() {
    PidConfig cfg{};
    cfg.kp = 18.0F;
    cfg.ki = 0.0F;
    cfg.kd = 1.6F;
    cfg.min_power_visible = 0.0F;
    cfg.yaw_damping = 0.0F;

    BalanceCore core(cfg);
    float theta_deg = 5.5F;
    float omega_dps = 0.0F;
    constexpr float kDt = 0.01F;
    constexpr float kGravityAccel = 120.0F;
    constexpr float kMotorAuthority = 8.0F;
    constexpr float kFrictionDamp = 0.6F;

    bool is_ping = false;
    std::array<char, 96> line{};
    const ImuSample missing_mpu{0.0F, 0.0F, 0.0F, false, 0.0F};

    // Stream Pixel 4 IMU over USB every 20 ms (simulating 10-20 ms Android jitter) with NO MPU-6050
    for (uint64_t tick = 0; tick < 800; ++tick) {
        const uint64_t now_ms = (tick + 1) * 10;
        if ((tick % 2) == 0) {
            (void)std::snprintf(line.data(), line.size(), "CMD,0.0,0.0,1,%.3f,%.3f,0.0",
                                static_cast<double>(theta_deg), static_cast<double>(omega_dps));
            assert(balance::parse_usb_line(line.data(), now_ms, core, is_ping));
        }

        const auto out = core.step(missing_mpu, kDt, now_ms);
        assert(core.diagnostics().imu_source == balance::ImuSource::kPhoneUsb);
        assert(out.drivers_enabled);
        assert(!out.crashed);

        const float wheel_cmd = 0.5F * (out.left_pwm + out.right_pwm);
        const float theta_rad = theta_deg * (3.14159265F / 180.0F);
        const float alpha_dps2 = (kGravityAccel * std::sin(theta_rad)) -
                                 (kMotorAuthority * wheel_cmd) - (kFrictionDamp * omega_dps);
        omega_dps += alpha_dps2 * kDt;
        theta_deg += omega_dps * kDt;
    }
    assert(std::fabs(theta_deg) < 1.0F);
    assert(std::fabs(omega_dps) < 5.0F);

    // Hot-plugging a valid local MPU-6050 automatically upgrades & locks source to kLocalMpu6050
    const auto upgraded = core.step(ImuSample{0.5F, 0.0F, 0.0F, true, 1.0F}, kDt, 8010);
    assert(upgraded.drivers_enabled);
    assert(core.diagnostics().imu_source == balance::ImuSource::kLocalMpu6050);

    // Booting without MPU-6050 (reset) and losing fresh phone IMU (> 60 ms + 11 ticks) disarms!
    core.reset();
    assert(balance::parse_usb_line("CMD,0.0,0.0,1,1.0,0.0,0.0", 9000, core, is_ping));
    const auto rearmed = core.step(missing_mpu, kDt, 9000);
    assert(rearmed.drivers_enabled);
    for (uint64_t i = 0; i < 18; ++i) {
        const uint64_t t = 9010 + (i * 10);
        // Send bare CMD without phone IMU fields while MPU-6050 is missing
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        (void)core.step(missing_mpu, kDt, t);
    }
    const auto blind_out = core.step(missing_mpu, kDt, 9200);
    assert(!blind_out.drivers_enabled);
    assert(core.diagnostics().imu_source == balance::ImuSource::kNone);
}

} // namespace

int main() {
    test_basic_safety_and_deadman();
    test_nan_inf_and_validation_guards();
    test_usb_parser_fuzz();
    test_inverted_pendulum_sim_stabilizes();
    test_wiring_diagnostics_selftest_and_sim();
    test_phone_usb_imu_fallback_and_auto_upgrade();
    std::printf(
        "All BalanceCore tests (safety, NaN, fuzz, sim, diag & Phone-IMU fallback) passed.\n");
    return 0;
}
