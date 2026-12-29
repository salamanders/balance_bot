#include "balance_core.hpp"

#include <cmath>
#include <cstdio>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "pico/time.h"

namespace {

// Wiring Pinout (Pico W -> MPU-6050 + DRV8833)
constexpr uint kI2cSdaPin = 4; // GP4 -> MPU-6050 SDA
constexpr uint kI2cSclPin = 5; // GP5 -> MPU-6050 SCL
constexpr uint8_t kMpu6050Addr = 0x68;

constexpr uint kDrvAin1Pin = 6;   // GP6 -> DRV8833 AIN1 (Left)
constexpr uint kDrvAin2Pin = 7;   // GP7 -> DRV8833 AIN2 (Left)
constexpr uint kDrvBin1Pin = 8;   // GP8 -> DRV8833 BIN1 (Right)
constexpr uint kDrvBin2Pin = 9;   // GP9 -> DRV8833 BIN2 (Right)
constexpr uint kDrvSleepPin = 10; // GP10 -> DRV8833 EEP/nSLEEP (HIGH = enabled)

constexpr uint16_t kPwmWrap = 6249;          // 125 MHz / (6249 + 1) = 20 kHz ultrasonic PWM
constexpr uint32_t kWatchdogTimeoutMs = 500; // Hardware reset if loop stalls > 0.5 s
constexpr float kRadToDeg = 57.2957795F;

void init_pwm_pin(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    const uint slice = pwm_gpio_to_slice_num(pin);
    pwm_set_wrap(slice, kPwmWrap);
    pwm_set_clkdiv(slice, 1.0F);
    pwm_set_gpio_level(pin, 0);
    pwm_set_enabled(slice, true);
}

void set_hbridge_channel(uint pin_in1, uint pin_in2, float percent) {
    if (!std::isfinite(percent)) {
        pwm_set_gpio_level(pin_in1, 0);
        pwm_set_gpio_level(pin_in2, 0);
        return;
    }
    const float clamped = (percent < -100.0F) ? -100.0F : ((percent > 100.0F) ? 100.0F : percent);
    const float scaled = (std::fabs(clamped) / 100.0F) * static_cast<float>(kPwmWrap);
    const auto duty = static_cast<uint16_t>(scaled);
    if (clamped > 0.05F) {
        pwm_set_gpio_level(pin_in1, duty);
        pwm_set_gpio_level(pin_in2, 0);
    } else if (clamped < -0.05F) {
        pwm_set_gpio_level(pin_in1, 0);
        pwm_set_gpio_level(pin_in2, duty);
    } else {
        // Coast decay when idle
        pwm_set_gpio_level(pin_in1, 0);
        pwm_set_gpio_level(pin_in2, 0);
    }
}

bool init_mpu6050() {
    // Wake MPU-6050 (PWR_MGMT_1 = 0x6B -> 0x00)
    const uint8_t wake_cmd[2] = {0x6B, 0x00};
    if (i2c_write_timeout_us(i2c0, kMpu6050Addr, wake_cmd, 2, false, 5000) != 2) {
        return false;
    }
    // DLPF ~44 Hz (CONFIG = 0x1A -> 0x03) to reject LEGO frame vibration
    const uint8_t dlpf_cmd[2] = {0x1A, 0x03};
    i2c_write_timeout_us(i2c0, kMpu6050Addr, dlpf_cmd, 2, false, 5000);
    return true;
}

balance::ImuSample read_mpu6050() {
    balance::ImuSample sample{};
    const uint8_t reg = 0x3B; // ACCEL_XOUT_H
    uint8_t buf[14] = {0};

    if (i2c_write_timeout_us(i2c0, kMpu6050Addr, &reg, 1, true, 2500) != 1 ||
        i2c_read_timeout_us(i2c0, kMpu6050Addr, buf, 14, false, 3500) != 14) {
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
    const int16_t gy = decode_i16(buf[10], buf[11]);
    const int16_t gz = decode_i16(buf[12], buf[13]);

    // Default mounting: X forward, Z vertical, Y pitch axis (+/-2g = 16384 LSB/g, +/-250 dps = 131
    // LSB/dps)
    const float ax_g = static_cast<float>(ax) / 16384.0F;
    const float ay_g = static_cast<float>(ay) / 16384.0F;
    const float az_g = static_cast<float>(az) / 16384.0F;
    const float denom = std::sqrt((ay_g * ay_g) + (az_g * az_g));

    sample.accel_pitch_deg = std::atan2(ax_g, (denom > 1e-4F) ? denom : 1e-4F) * kRadToDeg;
    sample.gyro_pitch_rate_dps = static_cast<float>(gy) / 131.0F;
    sample.gyro_yaw_rate_dps = static_cast<float>(gz) / 131.0F;
    sample.valid = true;
    return sample;
}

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

    // 100 kHz I2C0 per AGENTS.md hardware rule
    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(kI2cSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(kI2cSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(kI2cSdaPin);
    gpio_pull_up(kI2cSclPin);

    sleep_ms(100);
    const bool imu_ready = init_mpu6050();

    // Arm RP2040 hardware watchdog so any firmware hang resets the chip & drops nSLEEP LOW
    watchdog_enable(kWatchdogTimeoutMs, true);

    balance::BalanceCore core{};
    char line_buf[balance::BalanceCore::kMaxUsbLineBytes]{};
    size_t line_len = 0;

    absolute_time_t next_tick = make_timeout_time_ms(10);
    uint64_t last_us = to_us_since_boot(get_absolute_time());
    uint32_t tick_count = 0;

    while (true) {
        // Drain non-blocking USB CDC serial input from Pixel 4
        int ch = getchar_timeout_us(0);
        while (ch != PICO_ERROR_TIMEOUT) {
            if (ch == '\n' || ch == '\r') {
                if (line_len > 0) {
                    line_buf[line_len] = '\0';
                    bool is_ping = false;
                    const uint64_t now_ms = to_ms_since_boot(get_absolute_time());
                    balance::parse_usb_line(line_buf, now_ms, core, is_ping);
                    if (is_ping) {
                        std::printf("PONG,%d\n", imu_ready ? 1 : 0);
                    }
                    line_len = 0;
                }
            } else if (line_len + 1 < sizeof(line_buf)) {
                line_buf[line_len++] = static_cast<char>(ch);
            } else {
                // Overflow guard: discard line until newline instead of parsing a truncated command
                line_len = 0;
            }
            ch = getchar_timeout_us(0);
        }

        // Strict 100 Hz reflex tick
        sleep_until(next_tick);
        next_tick = delayed_by_ms(next_tick, 10);
        watchdog_update();

        const uint64_t now_us = to_us_since_boot(get_absolute_time());
        const float dt_sec = static_cast<float>(now_us - last_us) * 1e-6F;
        last_us = now_us;
        const uint64_t now_ms = now_us / 1000;

        const balance::ImuSample imu =
            imu_ready ? read_mpu6050() : balance::ImuSample{0.0F, 0.0F, 0.0F, false};
        const balance::ReflexOutput out = core.step(imu, dt_sec, now_ms);

        gpio_put(kDrvSleepPin, out.drivers_enabled ? 1 : 0);
        set_hbridge_channel(kDrvAin1Pin, kDrvAin2Pin, out.left_pwm);
        set_hbridge_channel(kDrvBin1Pin, kDrvBin2Pin, out.right_pwm);

        // Throttled 25 Hz telemetry to avoid flooding Android USB/GC
        if ((++tick_count % 4) == 0) {
            std::printf("TEL,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d,%lu\n",
                        static_cast<double>(out.pitch_deg), static_cast<double>(out.pitch_rate_dps),
                        static_cast<double>(out.yaw_rate_dps), static_cast<double>(out.left_pwm),
                        static_cast<double>(out.right_pwm), out.drivers_enabled ? 1 : 0,
                        out.crashed ? 1 : 0,
                        static_cast<unsigned long>(out.consecutive_imu_errors));
        }
    }
}
