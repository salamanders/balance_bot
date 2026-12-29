#include "balance_core.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

using balance::BalanceCore;
using balance::HostCommand;
using balance::PidConfig;

namespace {

void test_mvp_safety_deadman_and_phone_imu() {
    // 1. Disarmed on boot
    BalanceCore core{};
    auto out = core.step(0.01F, 100);
    assert(!out.drivers_enabled);
    assert(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 2. Arm via USB CMD with Pixel 4 tilt (+5 deg) + gyro (+10 dps) -> drives forward
    assert(balance::parse_usb_line("CMD,0.0,0.0,1,5.0,10.0,0.0", 100, core));
    out = core.step(0.01F, 110);
    assert(out.drivers_enabled);
    assert(out.left_pwm > 18.0F && out.right_pwm > 18.0F);

    // 3. Deadman switch disarms automatically if Pixel 4 stops heartbeating (> 250 ms)
    out = core.step(0.01F, 400);
    assert(out.deadman_expired);
    assert(!out.drivers_enabled);
    assert(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 4. Crash cutoff latches > 50 deg until explicitly disarmed
    assert(balance::parse_usb_line("CMD,0.0,0.0,1,60.0,150.0,0.0", 500, core));
    out = core.step(0.01F, 500);
    assert(out.crashed);
    assert(!out.drivers_enabled);

    // Still latched even when stood back upright while still armed
    assert(balance::parse_usb_line("CMD,0.0,0.0,1,0.0,0.0,0.0", 520, core));
    out = core.step(0.01F, 520);
    assert(out.crashed);
    assert(!out.drivers_enabled);

    // Disarm clears latch once upright
    assert(balance::parse_usb_line("CMD,0.0,0.0,0,0.0,0.0,0.0", 530, core));
    assert(balance::parse_usb_line("CMD,0.0,0.0,1,2.0,0.0,0.0", 540, core));
    out = core.step(0.01F, 545);
    assert(!out.crashed);
    assert(out.drivers_enabled);

    // 5. Stale Phone-IMU stream (> 60 ms + 11 ticks without phone IMU fields) disarms safely
    for (uint64_t i = 0; i < 18; ++i) {
        const uint64_t t = 560 + (i * 10);
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core));
        out = core.step(0.01F, t);
    }
    assert(!out.drivers_enabled);
}

void test_mvp_nan_inf_and_tune_validation() {
    BalanceCore core{};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    assert(!balance::parse_usb_line(nullptr, 100, core));
    assert(!balance::parse_usb_line("", 100, core));
    assert(!balance::parse_usb_line("CMD,nan,0.0,1,0.0", 100, core));
    assert(!balance::parse_usb_line("CMD,0.0,inf,1,0.0", 100, core));
    assert(!balance::parse_usb_line("CMD,0.0,0.0,2,0.0", 100, core));
    assert(!balance::parse_usb_line("CMD,0.0,0.0,1,nan", 100, core));
    assert(!balance::parse_usb_line("TUNE,-5.0,0.0,0.5", 100, core));
    assert(!balance::parse_usb_line("TUNE,10.0,nan,0.5", 100, core));
    assert(!balance::parse_usb_line("TUNE,10.0,0.0,0.5,0.0,120.0", 100, core));
    assert(!balance::parse_usb_line("STOPX", 100, core));

    HostCommand bad_cmd{};
    bad_cmd.velocity = nan;
    bad_cmd.armed = true;
    const bool accepted_nan = core.apply_command(bad_cmd);
    assert(!accepted_nan);

    PidConfig bad_cfg{};
    bad_cfg.kp = inf;
    const bool accepted_inf = core.set_config(bad_cfg);
    assert(!accepted_inf);

    // Live TUNE updates gains cleanly
    assert(balance::parse_usb_line("TUNE,14.5,0.2,1.1,-1.5,20.0", 120, core));
    assert(std::fabs(core.config().kp - 14.5F) < 1e-4F);
    assert(std::fabs(core.config().target_angle_deg - (-1.5F)) < 1e-4F);
}

/* NEXT ROUND (5.c & 1.h-1.m): 10k USB parser fuzz test, 1,000-tick inverted-pendulum physics sim,
   dual-IMU sign mismatch, 600 ms SELFTEST, and DRV8833 nFAULT unit tests preserved for Round 2:

uint32_t next_rng(uint32_t& state) {
    uint32_t x = state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    state = x;
    return x;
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
        (void)balance::parse_usb_line(buf.data(), now_ms, core);
        const auto out = core.step(0.01F, now_ms);
        assert(std::isfinite(out.pitch_deg));
        assert(std::isfinite(out.left_pwm));
        assert(std::isfinite(out.right_pwm));
    }
}

void test_phone_usb_pendulum_sim_stabilizes() {
    PidConfig cfg{};
    cfg.kp = 18.0F;
    cfg.ki = 0.0F;
    cfg.kd = 1.6F;
    cfg.min_power_visible = 0.0F;
    BalanceCore core(cfg);
    float theta_deg = 5.5F;
    float omega_dps = 0.0F;
    constexpr float kDt = 0.01F;
    std::array<char, 96> line{};
    for (uint64_t tick = 0; tick < 800; ++tick) {
        const uint64_t now_ms = (tick + 1) * 10;
        if ((tick % 2) == 0) {
            (void)std::snprintf(line.data(), line.size(), "CMD,0.0,0.0,1,%.3f,%.3f,0.0",
                                static_cast<double>(theta_deg), static_cast<double>(omega_dps));
            assert(balance::parse_usb_line(line.data(), now_ms, core));
        }
        const auto out = core.step(kDt, now_ms);
        const float wheel_cmd = 0.5F * (out.left_pwm + out.right_pwm);
        const float theta_rad = theta_deg * (3.14159265F / 180.0F);
        const float alpha_dps2 =
            (120.0F * std::sin(theta_rad)) - (8.0F * wheel_cmd) - (0.6F * omega_dps);
        omega_dps += alpha_dps2 * kDt;
        theta_deg += omega_dps * kDt;
    }
    assert(std::fabs(theta_deg) < 1.0F);
}
*/

} // namespace

int main() {
    test_mvp_safety_deadman_and_phone_imu();
    test_mvp_nan_inf_and_tune_validation();
    std::printf("Round-1 MVP BalanceCore unit tests passed.\n");
    return 0;
}
