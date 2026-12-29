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

struct HardwareMapping {
    bool invert_pitch = false;
    bool swap_xy_axes = false;
    bool invert_left_motor = false;
    bool invert_right_motor = false;
    bool swap_left_right_motors = false;
};

struct ImuSample {
    float accel_pitch_deg = 0.0F;
    float gyro_pitch_rate_dps = 0.0F;
    float gyro_yaw_rate_dps = 0.0F;
    bool valid = true;
    float accel_mag_g = 1.0F;
};

struct HostCommand {
    float velocity = 0.0F;  // [-1.0, 1.0]
    float turn_rate = 0.0F; // [-1.0, 1.0]
    bool armed = false;
    float phone_pitch_deg = 0.0F; // Optional Pixel 4 IMU stream
    bool has_phone_imu = false;
    uint64_t timestamp_ms = 0;
};

enum class SelfTestState : uint8_t {
    kIdle = 0,
    kRunning = 1,
    kPassed = 2,
    kFailed = 3,
};

struct DiagnosticsReport {
    bool gravity_ok = false;
    bool drv_fault_latched = false;
    bool sim_mode = false;
    bool imu_sign_mismatch = false; // Pico pitch opposes Pixel 4 pitch
    bool imu_axis_mismatch = false; // Pixel 4 tilted strongly while Pico saw ~0 pitch
    SelfTestState self_test_state = SelfTestState::kIdle;
    bool left_motor_moved = false;
    bool right_motor_moved = false;
    float left_test_yaw_dps = 0.0F;
    float right_test_yaw_dps = 0.0F;
    float left_test_pitch_dps = 0.0F;
    float right_test_pitch_dps = 0.0F;
};

struct ReflexOutput {
    float pitch_deg = 0.0F;
    float pitch_rate_dps = 0.0F;
    float yaw_rate_dps = 0.0F;
    float left_pwm = 0.0F;        // [-100.0, 100.0]
    float right_pwm = 0.0F;       // [-100.0, 100.0]
    bool drivers_enabled = false; // Drives DRV8833 nSLEEP pin (stays false in sim_mode!)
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
    static constexpr uint32_t kSelfTestTicksPerPhase = 15; // 150 ms @ 100 Hz
    static constexpr float kSelfTestPwm = 28.0F;

    static_assert(kDeadmanTimeoutMs >= 50 && kDeadmanTimeoutMs <= 1000,
                  "Deadman timeout must stay within safe reflex bounds");
    static_assert(kMaxConsecutiveImuErrors > 0 && kMaxConsecutiveImuErrors <= 25,
                  "IMU blindness threshold must bound open-loop drift");
    static_assert(kMaxUsbLineBytes >= 32 && kMaxUsbLineBytes <= 512,
                  "USB line buffer must fit commands without unbounded memory");

    explicit BalanceCore(const PidConfig& cfg = PidConfig{});

    void reset();
    bool set_config(const PidConfig& cfg);
    const PidConfig& config() const { return cfg_; }

    void set_mapping(const HardwareMapping& map) { map_ = map; }
    const HardwareMapping& mapping() const { return map_; }

    void set_sim_mode(bool enabled);
    bool sim_mode() const { return sim_mode_; }

    bool start_self_test();
    const DiagnosticsReport& diagnostics() const { return diag_; }

    bool apply_command(const HostCommand& cmd);
    void emergency_stop();

    // Deterministic 100 Hz step (no dynamic allocation, no exceptions, NaN-safe).
    // drv_fault_active: true when DRV8833 nFAULT is pulled LOW while driver is awake.
    ReflexOutput step(const ImuSample& imu, float dt_sec, uint64_t now_ms,
                      bool drv_fault_active = false);

  private:
    static float clamp(float v, float lo, float hi);
    static float apply_deadband(float pwm, float min_visible);
    static bool is_valid_config(const PidConfig& cfg);

    ImuSample step_sim_pendulum(float dt_sec);
    void update_dual_imu_check();
    ReflexOutput run_self_test_tick(const ImuSample& sample, bool drv_fault_active);
    void apply_motor_mapping(float& left_pwm, float& right_pwm) const;

    PidConfig cfg_;
    HardwareMapping map_{};
    DiagnosticsReport diag_{};
    HostCommand last_cmd_{};

    bool filter_initialized_ = false;
    float pitch_deg_ = 0.0F;
    float integral_term_ = 0.0F;
    bool latched_crash_ = false;
    uint32_t consecutive_imu_errors_ = 0;
    ImuSample cached_imu_{};

    // Dual-IMU correlation anchor
    bool dual_anchor_valid_ = false;
    float anchor_pico_pitch_ = 0.0F;
    float anchor_phone_pitch_ = 0.0F;

    // 600 ms (60-tick) motor & polarity self-test state
    uint32_t self_test_tick_ = 0;
    float st_left_yaw_sum_ = 0.0F;
    float st_right_yaw_sum_ = 0.0F;
    float st_left_pitch_sum_ = 0.0F;
    float st_right_pitch_sum_ = 0.0F;

    // Built-in fake inverted-pendulum state for hardware-free testing
    bool sim_mode_ = false;
    float sim_theta_deg_ = 4.0F;
    float sim_omega_dps_ = 0.0F;
    float sim_yaw_dps_ = 0.0F;
    float last_left_cmd_ = 0.0F;
    float last_right_cmd_ = 0.0F;
};

// Zero-allocation ASCII line parser for USB CDC commands from Pixel 4.
// Supported lines:
//   CMD,<vel>,<turn>,<armed>[,<phone_pitch>]
//   TUNE,<kp>,<ki>,<kd>[,<target_deg>[,<min_pwm>]]
//   MAP,<inv_pitch>,<swap_xy>,<inv_l>,<inv_r>,<swap_lr>
//   SIM,<0|1>
//   SELFTEST
//   DIAG
//   STOP
//   PING
bool parse_usb_line(const char* line, uint64_t now_ms, BalanceCore& core, bool& out_is_ping,
                    bool* out_is_diag = nullptr);

} // namespace balance
