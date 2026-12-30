#include "balance_core.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>

using balance::BalanceCore;
using balance::HostCommand;
using balance::ParseResult;
using balance::PidConfig;
using namespace std::chrono_literals;

namespace {

void check_failed(const char* expr, int line) {
    std::fprintf(stderr, "CHECK failed at line %d: %s\n", line, expr);
    std::exit(1);
}

#define CHECK(expr)                                                                                \
    do {                                                                                           \
        if (!(expr)) {                                                                             \
            check_failed(#expr, __LINE__);                                                         \
        }                                                                                          \
    } while (false)

constexpr auto kTick = std::chrono::duration<float>{0.01F};

void test_mvp_safety_deadman_and_phone_imu() {
    // 1. Disarmed on boot — and 3-field CMD without prior IMU never blind-actuates on tick 1
    BalanceCore core{};
    auto out = core.step(kTick, 100ms);
    CHECK(!out.drivers_enabled);
    CHECK(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1", 105ms, core) == ParseResult::kOk);
    out = core.step(kTick, 105ms);
    CHECK(!out.drivers_enabled);
    CHECK(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 2. Arm via USB CMD with Pixel 4 tilt (+5 deg) + gyro (+10 dps) -> drives forward
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,5.0,10.0,0.0", 110ms, core) == ParseResult::kOk);
    out = core.step(kTick, 110ms);
    CHECK(out.drivers_enabled);
    CHECK(out.left_pwm > 18.0F && out.right_pwm > 18.0F);

    // 2b. Resting wire-quantization dither (+/-0.02 deg at Kp=10 -> |pid|=0.2 < 0.5) stays at 0%
    // PWM
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,0.02,0.0,0.0", 120ms, core) == ParseResult::kOk);
    out = core.step(kTick, 120ms);
    CHECK(out.drivers_enabled);
    CHECK(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,-0.02,0.0,0.0", 130ms, core) == ParseResult::kOk);
    out = core.step(kTick, 130ms);
    CHECK(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 3. Deadman switch disarms automatically if Pixel 4 stops heartbeating (> 250 ms)
    out = core.step(kTick, 400ms);
    CHECK(out.deadman_expired);
    CHECK(!out.drivers_enabled);
    CHECK(std::fabs(out.left_pwm) < 1e-5F && std::fabs(out.right_pwm) < 1e-5F);

    // 4. Crash cutoff latches > 50 deg and stays latched even if disarmed while still lying at 45
    // deg
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,60.0,150.0,0.0", 500ms, core) == ParseResult::kOk);
    out = core.step(kTick, 500ms);
    CHECK(out.crashed);
    CHECK(!out.drivers_enabled);

    // Disarming while still fallen (45 deg > 25 deg bumper limit) keeps crashed == true
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,0,45.0,0.0,0.0", 510ms, core) == ParseResult::kOk);
    out = core.step(kTick, 510ms);
    CHECK(out.crashed);
    CHECK(!out.drivers_enabled);

    // Re-arming at 45 deg remains blocked by crash latch
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,45.0,0.0,0.0", 520ms, core) == ParseResult::kOk);
    out = core.step(kTick, 520ms);
    CHECK(out.crashed);
    CHECK(!out.drivers_enabled);

    // Disarm clears latch once stood onto ~20 deg bumpers or upright (<= 25 deg)
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,0,18.0,0.0,0.0", 530ms, core) == ParseResult::kOk);
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,2.0,0.0,0.0", 540ms, core) == ParseResult::kOk);
    out = core.step(kTick, 540ms);
    CHECK(!out.crashed);
    CHECK(out.drivers_enabled);

    // 5. Stale Phone-IMU stream (> 60 ms + 11 ticks without phone IMU fields) disarms safely
    for (int64_t i = 0; i < 18; ++i) {
        const auto t = std::chrono::milliseconds{560 + (i * 10)};
        CHECK(balance::parse_usb_line("CMD,0.0,0.0,1", t, core) == ParseResult::kOk);
        out = core.step(kTick, t);
    }
    CHECK(!out.drivers_enabled);
}

void test_mvp_nan_inf_and_tune_validation() {
    BalanceCore core{};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    CHECK(balance::parse_usb_line("", 100ms, core) == ParseResult::kEmptyOrTooLong);
    CHECK(balance::parse_usb_line("CMD,nan,0.0,1,0.0", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("CMD,+-1.0,0.0,0", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("CMD,++1.0,0.0,0", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("CMD,0.0,inf,1,0.0", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,2,0.0", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("CMD,0.0,0.0,1,nan", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("TUNE,-5.0,0.0,0.5", 100ms, core) == ParseResult::kInvalidValue);
    CHECK(balance::parse_usb_line("TUNE,10.0,nan,0.5", 100ms, core) == ParseResult::kBadFormat);
    CHECK(balance::parse_usb_line("TUNE,10.0,0.0,0.5,0.0,120.0", 100ms, core) ==
          ParseResult::kInvalidValue);
    CHECK(balance::parse_usb_line("TUNE,10.0,0.0,0.5,25.0,18.0", 100ms, core) ==
          ParseResult::kInvalidValue);
    CHECK(balance::parse_usb_line("TUNE,10.0,0.0,0.5,-25.0,18.0", 100ms, core) ==
          ParseResult::kInvalidValue);
    CHECK(balance::parse_usb_line("STOPX", 100ms, core) == ParseResult::kUnknownCommand);

    HostCommand bad_cmd{};
    bad_cmd.velocity = nan;
    bad_cmd.armed = true;
    const bool accepted_nan = core.apply_command(bad_cmd);
    CHECK(!accepted_nan);

    PidConfig bad_cfg{};
    bad_cfg.kp = inf;
    const bool accepted_inf = core.set_config(bad_cfg);
    CHECK(!accepted_inf);

    // Live TUNE updates gains cleanly (including explicit leading '+' sign)
    CHECK(balance::parse_usb_line("TUNE,+14.5,0.2,1.1,-1.5,20.0", 120ms, core) == ParseResult::kOk);
    CHECK(std::fabs(core.config().kp - 14.5F) < 1e-4F);
    CHECK(std::fabs(core.config().target_angle_deg - (-1.5F)) < 1e-4F);
}

void test_shared_wire_vectors() {
    std::ifstream file(WIRE_VECTORS_PATH);
    CHECK(file.is_open());
    std::string line;
    size_t checked = 0;

    while (std::getline(file, line)) {
        if (line.empty() || line.starts_with('#')) {
            continue;
        }
        const size_t sep1 = line.find('|');
        CHECK(sep1 != std::string::npos);
        const std::string_view kind = std::string_view{line}.substr(0, sep1);
        const std::string_view rest = std::string_view{line}.substr(sep1 + 1);

        BalanceCore core{};
        if (kind == "CMD_OK") {
            CHECK(balance::parse_usb_line(rest, 100ms, core) == ParseResult::kOk);
            ++checked;
        } else if (kind == "CMD_BAD") {
            CHECK(balance::parse_usb_line(rest, 100ms, core) != ParseResult::kOk);
            ++checked;
        } else if (kind == "TEL_FMT") {
            const size_t sep2 = rest.find('|');
            CHECK(sep2 != std::string::npos);
            const std::string_view expected = rest.substr(sep2 + 1);
            const balance::ReflexOutput sample{
                .pitch_deg = 2.35F,
                .pitch_rate_dps = -12.40F,
                .yaw_rate_dps = 0.50F,
                .left_pwm = 24.5F,
                .right_pwm = 24.5F,
                .drivers_enabled = true,
                .crashed = false,
                .consecutive_imu_errors = 0,
            };
            std::array<char, 128> buf{};
            const int n = balance::format_telemetry(sample, buf);
            CHECK(n > 0);
            std::string_view actual{buf.data(), static_cast<size_t>(n)};
            if (actual.ends_with('\n')) {
                actual.remove_suffix(1);
            }
            CHECK(actual == expected);
            std::array<char, 8> tiny{};
            CHECK(balance::format_telemetry(sample, tiny) == -1);
            ++checked;
        }
    }
    CHECK(checked >= 10);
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
        const float theta_rad = theta_deg * balance::kDegToRad;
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
    test_shared_wire_vectors();
    std::printf("Round-1 MVP BalanceCore unit tests passed.\n");
    return 0;
}
