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

} // namespace

int main() {
    test_basic_safety_and_deadman();
    test_nan_inf_and_validation_guards();
    test_usb_parser_fuzz();
    test_inverted_pendulum_sim_stabilizes();
    std::printf("All BalanceCore tests (safety, NaN guards, 10k fuzz, 1k physics sim) passed.\n");
    return 0;
}
