#pragma once

#include <cstddef>
#include <cstdint>

namespace balance {

struct PidConfig {
    float kp = 10.0F; // Conservative baseline per AGENTS.md
    float ki = 0.0F;
    float kd = 0.5F;
    float target_angle_deg = 0.0F; // Mechanical balance equilibrium
    float integral_limit = 20.0F;
    float min_power_visible = 18.0F;
    float max_tilt_deg = 8.0F; // Max forward/back lean for velocity
    float turn_gain = 25.0F;
    float yaw_damping = 0.4F;
    float crash_angle_deg = 50.0F; // Face-plant cutoff per AGENTS.md
    float complementary_alpha = 0.98F;
};

struct ImuSample {
    float accel_pitch_deg = 0.0F;
    float gyro_pitch_rate_dps = 0.0F;
    float gyro_yaw_rate_dps = 0.0F;
    bool valid = true;
};

struct HostCommand {
    float velocity = 0.0F;  // [-1.0, 1.0]
    float turn_rate = 0.0F; // [-1.0, 1.0]
    bool armed = false;
    float phone_pitch_deg = 0.0F; // Optional Pixel 4 IMU stream
    bool has_phone_imu = false;
    uint64_t timestamp_ms = 0;
};

struct ReflexOutput {
    float pitch_deg = 0.0F;
    float pitch_rate_dps = 0.0F;
    float yaw_rate_dps = 0.0F;
    float left_pwm = 0.0F;        // [-100.0, 100.0]
    float right_pwm = 0.0F;       // [-100.0, 100.0]
    bool drivers_enabled = false; // Drives DRV8833 nSLEEP pin
    bool crashed = false;
    bool deadman_expired = false;
    bool non_finite_fault = false;
    uint32_t consecutive_imu_errors = 0;
};

class BalanceCore {
  public:
    static constexpr uint64_t kDeadmanTimeoutMs = 250;
    static constexpr uint32_t kMaxConsecutiveImuErrors = 10;
    static constexpr size_t kMaxUsbLineBytes = 128;

    static_assert(kDeadmanTimeoutMs >= 50 && kDeadmanTimeoutMs <= 1000,
                  "Deadman timeout must stay within safe reflex bounds");
    static_assert(kMaxConsecutiveImuErrors > 0 && kMaxConsecutiveImuErrors <= 25,
                  "IMU blindness threshold must bound open-loop drift");
    static_assert(kMaxUsbLineBytes >= 32 && kMaxUsbLineBytes <= 512,
                  "USB line buffer must fit commands without unbounded memory");

    explicit BalanceCore(const PidConfig& cfg = PidConfig{});

    void reset();
    // Returns false and leaves config unchanged if any field is non-finite or out of range.
    bool set_config(const PidConfig& cfg);
    const PidConfig& config() const { return cfg_; }

    // Returns false and ignores command if velocity/turn/phone_pitch are non-finite.
    bool apply_command(const HostCommand& cmd);
    void emergency_stop();

    // Deterministic 100 Hz step (no dynamic allocation, no exceptions, NaN-safe)
    ReflexOutput step(const ImuSample& imu, float dt_sec, uint64_t now_ms);

  private:
    static float clamp(float v, float lo, float hi);
    static float apply_deadband(float pwm, float min_visible);
    static bool is_valid_config(const PidConfig& cfg);

    PidConfig cfg_;
    HostCommand last_cmd_{};
    bool filter_initialized_ = false;
    float pitch_deg_ = 0.0F;
    float integral_term_ = 0.0F;
    bool latched_crash_ = false;
    uint32_t consecutive_imu_errors_ = 0;
    ImuSample cached_imu_{};
};

// Zero-allocation ASCII line parser for USB CDC commands from Pixel 4.
// Rejects oversized lines, non-finite floats (NaN/Inf), and trailing garbage.
// Supported lines:
//   CMD,<vel>,<turn>,<armed>[,<phone_pitch>]
//   TUNE,<kp>,<ki>,<kd>[,<target_deg>[,<min_pwm>]]
//   STOP
//   PING
bool parse_usb_line(const char* line, uint64_t now_ms, BalanceCore& core, bool& out_is_ping);

} // namespace balance
