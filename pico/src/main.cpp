#include "balance_core.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string_view>

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "pico/time.h"

// NEXT ROUND (1.i): Uncomment hardware/i2c.h when adding external MPU-6050 on GP4/GP5
// #include "hardware/i2c.h"

namespace {

// Round-1 MVP Wiring Pinout (Pico W -> DRV8833 only; tilt/gyro streamed from Pixel 4 over USB)
constexpr uint kDrvAin1Pin = 6;   // GP6  -> DRV8833 AIN1 (Left)
constexpr uint kDrvAin2Pin = 7;   // GP7  -> DRV8833 AIN2 (Left)
constexpr uint kDrvBin1Pin = 8;   // GP8  -> DRV8833 BIN1 (Right)
constexpr uint kDrvBin2Pin = 9;   // GP9  -> DRV8833 BIN2 (Right)
constexpr uint kDrvSleepPin = 10; // GP10 -> DRV8833 EEP/nSLEEP (HIGH = enabled)

constexpr uint16_t kPwmWrap = 6249;          // 125 MHz / (6249 + 1) = 20 kHz ultrasonic PWM
constexpr uint32_t kWatchdogTimeoutMs = 500; // Hardware reset if loop stalls > 0.5 s

void init_pwm_pin(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    const uint slice = pwm_gpio_to_slice_num(pin);
    pwm_set_wrap(slice, kPwmWrap);
    pwm_set_clkdiv(slice, 1.0F);
    pwm_set_gpio_level(pin, 0);
    pwm_set_enabled(slice, true);
}

void set_hbridge_channel(uint pin_in1, uint pin_in2, float percent) {
    uint16_t in1_duty = 0;
    uint16_t in2_duty = 0;
    if (std::isfinite(percent)) {
        const float clamped = std::clamp(percent, -100.0F, 100.0F);
        const auto duty =
            static_cast<uint16_t>((std::fabs(clamped) / 100.0F) * static_cast<float>(kPwmWrap));
        if (clamped > 0.05F) {
            in1_duty = duty;
        } else if (clamped < -0.05F) {
            in2_duty = duty;
        }
    }
    pwm_set_gpio_level(pin_in1, in1_duty);
    pwm_set_gpio_level(pin_in2, in2_duty);
}

/* NEXT ROUND (1.h, 1.i, 1.m): DRV8833 nFAULT (GP11), MPU-6050 I2C (GP4/GP5) + 9-clock SCL
   wiggle recovery, and 2 Hz DIAG telemetry stream. Preserved verbatim for Round 2:

constexpr uint kI2cSdaPin = 4;    // GP4  -> MPU-6050 SDA
constexpr uint kI2cSclPin = 5;    // GP5  -> MPU-6050 SCL
constexpr uint8_t kMpu6050Addr = 0x68;
constexpr uint kDrvFaultPin = 11; // GP11 -> DRV8833 FLT/nFAULT (LOW = UVLO/short/overtemp)
constexpr uint32_t kI2cRecoverIntervalTicks = 50;

void setup_i2c_bus() {
    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(kI2cSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(kI2cSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(kI2cSdaPin);
    gpio_pull_up(kI2cSclPin);
}

void unblock_i2c_bus_lines() {
    i2c_deinit(i2c0);
    gpio_init(kI2cSdaPin);
    gpio_init(kI2cSclPin);
    gpio_set_dir(kI2cSdaPin, GPIO_IN);
    gpio_pull_up(kI2cSdaPin);
    gpio_set_dir(kI2cSclPin, GPIO_OUT);
    for (int i = 0; i < 9; ++i) {
        gpio_put(kI2cSclPin, 0);
        sleep_us(5);
        gpio_put(kI2cSclPin, 1);
        sleep_us(5);
    }
    setup_i2c_bus();
}

bool init_mpu6050(uint8_t& out_who_am_i) {
    out_who_am_i = 0x00;
    const uint8_t who_reg = 0x75;
    uint8_t who_val = 0x00;
    if (i2c_write_timeout_us(i2c0, kMpu6050Addr, &who_reg, 1, true, 3000) != 1 ||
        i2c_read_timeout_us(i2c0, kMpu6050Addr, &who_val, 1, false, 3000) != 1 ||
        who_val == 0x00 || who_val == 0xFF) {
        return false;
    }
    out_who_am_i = who_val;
    const std::array<uint8_t, 2> wake_cmd = {0x6B, 0x00};
    if (i2c_write_timeout_us(i2c0, kMpu6050Addr, wake_cmd.data(), wake_cmd.size(), false, 5000) !=
        2) {
        return false;
    }
    const std::array<uint8_t, 2> dlpf_cmd = {0x1A, 0x03};
    i2c_write_timeout_us(i2c0, kMpu6050Addr, dlpf_cmd.data(), dlpf_cmd.size(), false, 5000);
    return true;
}

balance::ImuSample read_mpu6050(bool swap_xy_axes) {
    balance::ImuSample sample{};
    const uint8_t reg = 0x3B;
    std::array<uint8_t, 14> buf{};
    if (i2c_write_timeout_us(i2c0, kMpu6050Addr, &reg, 1, true, 2500) != 1 ||
        i2c_read_timeout_us(i2c0, kMpu6050Addr, buf.data(), buf.size(), false, 3500) != 14) {
        sample.valid = false;
        return sample;
    }
    const auto decode_i16 = [](uint8_t hi, uint8_t lo) -> int16_t {
        const auto raw = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8U) | lo);
        return static_cast<int16_t>(raw);
    };
    const int16_t ax = decode_i16(buf[0], buf[1]);
    const int16_t ay = decode_i16(buf[2], buf[3]);
    const int16_t az = decode_i16(buf[4], buf[5]);
    const int16_t gx = decode_i16(buf[8], buf[9]);
    const int16_t gy = decode_i16(buf[10], buf[11]);
    const int16_t gz = decode_i16(buf[12], buf[13]);

    const float ax_g = static_cast<float>(ax) / 16384.0F;
    const float ay_g = static_cast<float>(ay) / 16384.0F;
    const float az_g = static_cast<float>(az) / 16384.0F;
    sample.accel_mag_g = std::sqrt((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));

    const float fwd_g = swap_xy_axes ? ay_g : ax_g;
    const float lat_g = swap_xy_axes ? ax_g : ay_g;
    const float pitch_gyro_raw = swap_xy_axes ? static_cast<float>(gx) : static_cast<float>(gy);
    const float denom = std::sqrt((lat_g * lat_g) + (az_g * az_g));

    sample.accel_pitch_deg =
        std::atan2(fwd_g, (denom > 1e-4F) ? denom : 1e-4F) * balance::kRadToDeg;
    sample.gyro_pitch_rate_dps = pitch_gyro_raw / 131.0F;
    sample.gyro_yaw_rate_dps = static_cast<float>(gz) / 131.0F;
    sample.valid = true;
    return sample;
}

void print_diagnostics(const balance::BalanceCore& core, bool imu_ready, uint8_t who_am_i,
                       float last_accel_g, uint32_t i2c_recoveries) {
    const auto& d = core.diagnostics();
    std::printf("DIAG,%d,0x%02X,%.2f,%d,%lu,%d,%d,%d,%u,%d,%d,%.1f,%.1f,%u\n", imu_ready ? 1 : 0,
                static_cast<unsigned>(who_am_i), static_cast<double>(last_accel_g),
                d.drv_fault_latched ? 1 : 0, static_cast<unsigned long>(i2c_recoveries),
                d.sim_mode ? 1 : 0, d.imu_sign_mismatch ? 1 : 0, d.imu_axis_mismatch ? 1 : 0,
                static_cast<unsigned>(d.self_test_state), d.left_motor_moved ? 1 : 0,
                d.right_motor_moved ? 1 : 0, static_cast<double>(d.left_test_yaw_dps),
                static_cast<double>(d.right_test_yaw_dps), static_cast<unsigned>(d.imu_source));
}
*/

} // namespace

int main() {
    stdio_init_all();

    // Hardware safety first: hold DRV8833 in sleep while booting
    gpio_init(kDrvSleepPin);
    gpio_set_dir(kDrvSleepPin, GPIO_OUT);
    gpio_put(kDrvSleepPin, 0);

    init_pwm_pin(kDrvAin1Pin);
    init_pwm_pin(kDrvAin2Pin);
    init_pwm_pin(kDrvBin1Pin);
    init_pwm_pin(kDrvBin2Pin);

    // Arm RP2040 hardware watchdog so any firmware hang resets the chip & drops nSLEEP LOW
    watchdog_enable(kWatchdogTimeoutMs, true);

    balance::BalanceCore core{};
    std::array<char, balance::BalanceCore::kMaxUsbLineBytes> line_buf{};
    size_t line_len = 0;
    bool discard_line = false;

    constexpr size_t kMaxUsbRxBytesPerTick = 512;
    absolute_time_t next_tick = make_timeout_time_ms(10);
    uint64_t last_us = to_us_since_boot(get_absolute_time());
    uint32_t tick_count = 0;

    while (true) {
        for (size_t rx_budget = 0; rx_budget < kMaxUsbRxBytesPerTick; ++rx_budget) {
            const int ch = getchar_timeout_us(0);
            if (ch == PICO_ERROR_TIMEOUT) {
                break;
            }
            if (ch == '\n' || ch == '\r') {
                if (!discard_line && line_len > 0) {
                    const std::chrono::milliseconds now{to_ms_since_boot(get_absolute_time())};
                    // Malformed USB noise lines are intentionally dropped without side effects
                    (void)balance::parse_usb_line(std::string_view{line_buf.data(), line_len}, now,
                                                  core);
                }
                line_len = 0;
                discard_line = false;
            } else if (!discard_line) {
                if (line_len + 1 < line_buf.size()) {
                    line_buf[line_len++] = static_cast<char>(ch);
                } else {
                    discard_line = true;
                }
            }
        }

        sleep_until(next_tick);
        next_tick = delayed_by_ms(next_tick, 10);
        if (absolute_time_diff_us(get_absolute_time(), next_tick) < 0) {
            next_tick = make_timeout_time_ms(10);
        }
        watchdog_update();
        ++tick_count;

        const uint64_t now_us = to_us_since_boot(get_absolute_time());
        const std::chrono::duration<float> dt = std::chrono::microseconds{now_us - last_us};
        last_us = now_us;
        const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::microseconds{now_us});

        const balance::ReflexOutput out = core.step(dt, now);

        gpio_put(kDrvSleepPin, out.drivers_enabled ? 1 : 0);
        set_hbridge_channel(kDrvAin1Pin, kDrvAin2Pin, out.left_pwm);
        set_hbridge_channel(kDrvBin1Pin, kDrvBin2Pin, out.right_pwm);

        // 25 Hz flight telemetry over USB to Pixel 4 (capped at 2 ms stdout stall in CMake)
        if ((tick_count % 4) == 0 && stdio_usb_connected()) {
            std::array<char, 128> tel_buf{};
            const int n = balance::format_telemetry(out, tel_buf);
            if (n > 0) {
                (void)std::fwrite(tel_buf.data(), 1, static_cast<size_t>(n), stdout);
                (void)std::fflush(stdout);
            }
        }
    }
}
