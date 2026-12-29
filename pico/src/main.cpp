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

constexpr uint kDrvAin1Pin = 6;   // GP6  -> DRV8833 AIN1 (Left)
constexpr uint kDrvAin2Pin = 7;   // GP7  -> DRV8833 AIN2 (Left)
constexpr uint kDrvBin1Pin = 8;   // GP8  -> DRV8833 BIN1 (Right)
constexpr uint kDrvBin2Pin = 9;   // GP9  -> DRV8833 BIN2 (Right)
constexpr uint kDrvSleepPin = 10; // GP10 -> DRV8833 EEP/nSLEEP (HIGH = enabled)
constexpr uint kDrvFaultPin = 11; // GP11 -> DRV8833 FLT/nFAULT (LOW = UVLO/short/overtemp)

constexpr uint16_t kPwmWrap = 6249;               // 125 MHz / (6249 + 1) = 20 kHz ultrasonic PWM
constexpr uint32_t kWatchdogTimeoutMs = 500;      // Hardware reset if loop stalls > 0.5 s
constexpr uint32_t kI2cRecoverIntervalTicks = 50; // Retry loose breadboard I2C every 500 ms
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
        pwm_set_gpio_level(pin_in1, 0);
        pwm_set_gpio_level(pin_in2, 0);
    }
}

void setup_i2c_bus() {
    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(kI2cSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(kI2cSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(kI2cSdaPin);
    gpio_pull_up(kI2cSclPin);
}

// Clock 9 manual SCL pulses to release a stuck SDA line after a breadboard jumper glitch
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
    const uint8_t who_reg = 0x75; // WHO_AM_I (0x68 on MPU-6050, 0x70/0x72 on MPU-6500 clones)
    uint8_t who_val = 0x00;
    if (i2c_write_timeout_us(i2c0, kMpu6050Addr, &who_reg, 1, true, 3000) != 1 ||
        i2c_read_timeout_us(i2c0, kMpu6050Addr, &who_val, 1, false, 3000) != 1 || who_val == 0x00 ||
        who_val == 0xFF) {
        return false;
    }
    out_who_am_i = who_val;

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

balance::ImuSample read_mpu6050(bool swap_xy_axes) {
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

    sample.accel_pitch_deg = std::atan2(fwd_g, (denom > 1e-4F) ? denom : 1e-4F) * kRadToDeg;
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

} // namespace

int main() {
    stdio_init_all();

    // Hardware safety first: hold DRV8833 in sleep while booting
    gpio_init(kDrvSleepPin);
    gpio_set_dir(kDrvSleepPin, GPIO_OUT);
    gpio_put(kDrvSleepPin, 0);

    // DRV8833 open-drain nFAULT input (pulled HIGH when healthy; LOW on UVLO/overcurrent)
    gpio_init(kDrvFaultPin);
    gpio_set_dir(kDrvFaultPin, GPIO_IN);
    gpio_pull_up(kDrvFaultPin);

    init_pwm_pin(kDrvAin1Pin);
    init_pwm_pin(kDrvAin2Pin);
    init_pwm_pin(kDrvBin1Pin);
    init_pwm_pin(kDrvBin2Pin);

    setup_i2c_bus();
    sleep_ms(100);

    uint8_t who_am_i = 0x00;
    bool imu_ready = init_mpu6050(who_am_i);
    uint32_t i2c_recoveries = 0;
    float last_accel_g = 0.0F;
    bool prev_drivers_enabled = false;

    // Arm RP2040 hardware watchdog so any firmware hang resets the chip & drops nSLEEP LOW
    watchdog_enable(kWatchdogTimeoutMs, true);

    balance::BalanceCore core{};
    char line_buf[balance::BalanceCore::kMaxUsbLineBytes]{};
    size_t line_len = 0;

    absolute_time_t next_tick = make_timeout_time_ms(10);
    uint64_t last_us = to_us_since_boot(get_absolute_time());
    uint32_t tick_count = 0;

    while (true) {
        int ch = getchar_timeout_us(0);
        while (ch != PICO_ERROR_TIMEOUT) {
            if (ch == '\n' || ch == '\r') {
                if (line_len > 0) {
                    line_buf[line_len] = '\0';
                    bool is_ping = false;
                    bool is_diag = false;
                    const uint64_t now_ms = to_ms_since_boot(get_absolute_time());
                    balance::parse_usb_line(line_buf, now_ms, core, is_ping, &is_diag);
                    if (is_ping) {
                        std::printf("PONG,%d,0x%02X\n", imu_ready ? 1 : 0,
                                    static_cast<unsigned>(who_am_i));
                    }
                    if (is_diag) {
                        print_diagnostics(core, imu_ready, who_am_i, last_accel_g, i2c_recoveries);
                    }
                    line_len = 0;
                }
            } else if (line_len + 1 < sizeof(line_buf)) {
                line_buf[line_len++] = static_cast<char>(ch);
            } else {
                line_len = 0;
            }
            ch = getchar_timeout_us(0);
        }

        sleep_until(next_tick);
        next_tick = delayed_by_ms(next_tick, 10);
        watchdog_update();
        ++tick_count;

        const uint64_t now_us = to_us_since_boot(get_absolute_time());
        const float dt_sec = static_cast<float>(now_us - last_us) * 1e-6F;
        last_us = now_us;
        const uint64_t now_ms = now_us / 1000;

        // Only probe an absent I2C IMU while disarmed so Phone-IMU balancing stays 100% jitter-free
        if (!core.sim_mode() && !imu_ready && !prev_drivers_enabled &&
            (tick_count % kI2cRecoverIntervalTicks) == 0) {
            unblock_i2c_bus_lines();
            imu_ready = init_mpu6050(who_am_i);
            if (imu_ready) {
                ++i2c_recoveries;
            }
        }

        balance::ImuSample imu{0.0F, 0.0F, 0.0F, false, 0.0F};
        if (!core.sim_mode() && imu_ready) {
            imu = read_mpu6050(core.mapping().swap_xy_axes);
            if (imu.valid) {
                last_accel_g = imu.accel_mag_g;
            } else if ((tick_count % kI2cRecoverIntervalTicks) == 0) {
                unblock_i2c_bus_lines();
                imu_ready = init_mpu6050(who_am_i);
                ++i2c_recoveries;
            }
        } else if (core.sim_mode()) {
            last_accel_g = 1.0F;
        }

        // Only evaluate DRV8833 nFAULT once nSLEEP has been awake for >= 1 tick
        const bool drv_fault = prev_drivers_enabled && (gpio_get(kDrvFaultPin) == 0);
        const balance::ReflexOutput out = core.step(imu, dt_sec, now_ms, drv_fault);

        gpio_put(kDrvSleepPin, out.drivers_enabled ? 1 : 0);
        set_hbridge_channel(kDrvAin1Pin, kDrvAin2Pin, out.left_pwm);
        set_hbridge_channel(kDrvBin1Pin, kDrvBin2Pin, out.right_pwm);
        prev_drivers_enabled = out.drivers_enabled;

        // 25 Hz flight telemetry + 2 Hz hardware diagnostics stream
        if ((tick_count % 4) == 0) {
            std::printf("TEL,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d,%lu\n",
                        static_cast<double>(out.pitch_deg), static_cast<double>(out.pitch_rate_dps),
                        static_cast<double>(out.yaw_rate_dps), static_cast<double>(out.left_pwm),
                        static_cast<double>(out.right_pwm), out.drivers_enabled ? 1 : 0,
                        out.crashed ? 1 : 0,
                        static_cast<unsigned long>(out.consecutive_imu_errors));
        }
        if ((tick_count % 50) == 0) {
            print_diagnostics(core, imu_ready, who_am_i, last_accel_g, i2c_recoveries);
        }
    }
}
