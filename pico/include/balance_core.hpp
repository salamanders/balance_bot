#pragma once

#include <cstdint>

namespace balance {

struct PidConfig {
    float kp = 10.0f;              // Conservative baseline per AGENTS.md
    float ki = 0.0f;
    float kd = 0.5f;
    float target_angle_deg = 0.0f; // Mechanical balance equilibrium
    float integral_limit = 20.0f;
    float min_power_visible = 18.0f;
    float max_tilt_deg = 8.0f;     // Max forward/back lean for velocity
    float turn_gain = 25.0f;
    float yaw_damping = 0.4f;
    float crash_angle_deg = 50.0f; // Face-plant cutoff per AGENTS.md
    float complementary_alpha = 0.98f;
};

struct ImuSample {
    float accel_pitch_deg = 0.0f;
    float gyro_pitch_rate_dps = 0.0f;
    float gyro_yaw_rate_dps = 0.0f;
    bool valid = true;
};

struct HostCommand {
    float velocity = 0.0f;         // [-1.0, 1.0]
    float turn_rate = 0.0f;        // [-1.0, 1.0]
    bool armed = false;
    float phone_pitch_deg = 0.0f;  // Optional Pixel 4 IMU stream
    bool has_phone_imu = false;
    uint64_t timestamp_ms = 0;
};

struct ReflexOutput {
    float pitch_deg = 0.0f;
    float pitch_rate_dps = 0.0f;
    float yaw_rate_dps = 0.0f;
    float left_pwm = 0.0f;         // [-100.0, 100.0]
    float right_pwm = 0.0f;        // [-100.0, 100.0]
    bool drivers_enabled = false;  // Drives DRV8833 nSLEEP pin
    bool crashed = false;
    bool deadman_expired = false;
    uint32_t consecutive_imu_errors = 0;
};

class BalanceCore {
public:
    static constexpr uint64_t kDeadmanTimeoutMs = 250;
    static constexpr uint32_t kMaxConsecutiveImuErrors = 10;

    explicit BalanceCore(const PidConfig& cfg = PidConfig{});

    void reset();
    void set_config(const PidConfig& cfg);
    const PidConfig& config() const { return cfg_; }

    void apply_command(const HostCommand& cmd);
    void emergency_stop();

    // Deterministic 100 Hz step (no dynamic allocation, no exceptions)
    ReflexOutput step(const ImuSample& imu, float dt_sec, uint64_t now_ms);

private:
    static float clamp(float v, float lo, float hi);
    static float apply_deadband(float pwm, float min_visible);

    PidConfig cfg_;
    HostCommand last_cmd_{};
    bool filter_initialized_ = false;
    float pitch_deg_ = 0.0f;
    float integral_term_ = 0.0f;
    bool latched_crash_ = false;
    uint32_t consecutive_imu_errors_ = 0;
    ImuSample cached_imu_{};
};

// Zero-allocation ASCII line parser for USB CDC commands from Pixel 4.
// Supported lines:
//   CMD,<vel>,<turn>,<armed>[,<phone_pitch>]
//   TUNE,<kp>,<ki>,<kd>,<target_deg>,<min_pwm>
//   STOP
bool parse_usb_line(
    const char* line,
    uint64_t now_ms,
    BalanceCore& core,
    bool& out_is_ping
);

}  // namespace balance
