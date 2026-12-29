#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>

namespace balance {

inline constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0F;
inline constexpr float kRadToDeg = 180.0F / std::numbers::pi_v<float>;

struct PidConfig {
    float kp = 10.0F; // Conservative baseline per AGENTS.md
    float ki = 0.0F;
    float kd = 0.5F;
    float target_angle_deg = 0.0F; // Mechanical balance equilibrium
    float integral_limit = 20.0F;
    float min_power_visible = 18.0F;
    float crash_angle_deg = 50.0F; // Face-plant cutoff per AGENTS.md

    /* NEXT ROUND (1.g & 1.i): Intentional tilt/steering & local MPU-6050 complementary filter
    float max_tilt_deg = 8.0F; // Max forward/back lean for velocity
    float turn_gain = 25.0F;
    float yaw_damping = 0.4F;
    float complementary_alpha = 0.98F;
    */
};

struct PhoneRates {
    float pitch_dps = 0.0F; // Pixel 4 pitch gyro (deg/s)
    float yaw_dps = 0.0F;   // Pixel 4 yaw gyro (deg/s)
};

struct HostCommand {
    float velocity = 0.0F;  // [-1.0, 1.0] (parsed in CMD; driving enabled in Next Round)
    float turn_rate = 0.0F; // [-1.0, 1.0] (parsed in CMD; steering enabled in Next Round)
    bool armed = false;
    std::optional<float> phone_pitch_deg{}; // Pixel 4 upright pitch (deg)
    std::optional<PhoneRates> phone_rates{};
    std::chrono::milliseconds timestamp{0};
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

enum class ParseResult : uint8_t {
    kOk = 0,
    kEmptyOrTooLong,
    kUnknownCommand,
    kBadFormat,
    kInvalidValue,
};

/* NEXT ROUND (1.h - 1.m): External MPU-6050, MAP polarity flip, SELFTEST, SIM, and DIAG structs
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

enum class SelfTestState : uint8_t {
    kIdle = 0,
    kRunning = 1,
    kPassed = 2,
    kFailed = 3,
};

enum class ImuSource : uint8_t {
    kNone = 0,
    kLocalMpu6050 = 1,
    kPhoneUsb = 2,
    kSim = 3,
};

struct DiagnosticsReport {
    bool gravity_ok = false;
    bool drv_fault_latched = false;
    bool sim_mode = false;
    bool imu_sign_mismatch = false;
    bool imu_axis_mismatch = false;
    ImuSource imu_source = ImuSource::kNone;
    SelfTestState self_test_state = SelfTestState::kIdle;
    bool left_motor_moved = false;
    bool right_motor_moved = false;
    float left_test_yaw_dps = 0.0F;
    float right_test_yaw_dps = 0.0F;
    float left_test_pitch_dps = 0.0F;
    float right_test_pitch_dps = 0.0F;
};
*/

class BalanceCore {
  public:
    static constexpr std::chrono::milliseconds kDeadmanTimeout{250};
    static constexpr std::chrono::milliseconds kMaxPhoneImuAge{60};
    static constexpr uint32_t kMaxConsecutiveImuErrors = 10;
    static constexpr size_t kMaxUsbLineBytes = 128;

    static_assert(kDeadmanTimeout >= std::chrono::milliseconds{50} &&
                      kDeadmanTimeout <= std::chrono::milliseconds{1000},
                  "Deadman timeout must stay within safe reflex bounds");
    static_assert(kMaxConsecutiveImuErrors > 0 && kMaxConsecutiveImuErrors <= 25,
                  "IMU blindness threshold must bound open-loop drift");
    static_assert(kMaxUsbLineBytes >= 32 && kMaxUsbLineBytes <= 512,
                  "USB line buffer must fit commands without unbounded memory");

    explicit BalanceCore(const PidConfig& cfg = PidConfig{}) noexcept;

    void reset() noexcept;
    [[nodiscard]] bool set_config(const PidConfig& cfg) noexcept;
    [[nodiscard]] const PidConfig& config() const noexcept { return cfg_; }

    [[nodiscard]] bool apply_command(const HostCommand& cmd) noexcept;
    void emergency_stop() noexcept;

    // Round-1 MVP deterministic 100 Hz step driven by Pixel 4 USB IMU stream (no heap, NaN-safe).
    [[nodiscard]] ReflexOutput step(std::chrono::duration<float> dt,
                                    std::chrono::milliseconds now) noexcept;

    /* NEXT ROUND (1.h - 1.m): HardwareMapping, SIM mode, SELFTEST, and local MPU-6050 step APIs
    void set_mapping(const HardwareMapping& map) noexcept { map_ = map; }
    [[nodiscard]] const HardwareMapping& mapping() const noexcept { return map_; }
    void set_sim_mode(bool enabled) noexcept;
    [[nodiscard]] bool sim_mode() const noexcept { return sim_mode_; }
    [[nodiscard]] bool start_self_test() noexcept;
    [[nodiscard]] const DiagnosticsReport& diagnostics() const noexcept { return diag_; }
    [[nodiscard]] ReflexOutput step(const ImuSample& imu, float dt_sec, uint64_t now_ms,
                                    bool drv_fault_active = false) noexcept;
    */

  private:
    struct PhoneImuReading {
        float pitch_deg = 0.0F;
        float pitch_rate_dps = 0.0F;
        float yaw_rate_dps = 0.0F;
    };

    [[nodiscard]] static float apply_deadband(float pwm, float min_visible) noexcept;
    [[nodiscard]] static bool is_valid_config(const PidConfig& cfg) noexcept;
    void disarm(ReflexOutput& out, bool non_finite = false) noexcept;

    [[nodiscard]] std::optional<PhoneImuReading>
    read_fresh_phone_imu(std::chrono::duration<float> dt, std::chrono::milliseconds now) noexcept;

    PidConfig cfg_;
    HostCommand last_cmd_{};

    float pitch_deg_ = 0.0F;
    float pitch_rate_dps_ = 0.0F;
    float yaw_rate_dps_ = 0.0F;
    float integral_term_ = 0.0F;
    bool latched_crash_ = false;
    uint32_t consecutive_imu_errors_ = 0;

    // Phone-IMU over USB state (100 Hz gyro prediction between USB packets + 60 ms staleness guard)
    std::chrono::milliseconds last_phone_packet_{0};
    bool has_prev_phone_pitch_ = false;
    float prev_phone_pitch_deg_ = 0.0F;
    float phone_propagated_pitch_deg_ = 0.0F;
    float derived_phone_rate_dps_ = 0.0F;
};

// Zero-allocation C++20 string_view parser for Round-1 MVP USB CDC commands from Pixel 4:
//   CMD,<vel>,<turn>,<armed>[,<phone_pitch>[,<phone_pitch_rate>,<phone_yaw_rate>]]
//   TUNE,<kp>,<ki>,<kd>[,<target_deg>[,<min_pwm>]]
//   STOP
[[nodiscard]] ParseResult parse_usb_line(std::string_view line, std::chrono::milliseconds now,
                                         BalanceCore& core) noexcept;
ParseResult parse_usb_line(std::nullptr_t, std::chrono::milliseconds, BalanceCore&) = delete;

// Formats the 25 Hz TEL line into a caller-supplied buffer (zero heap allocation).
[[nodiscard]] int format_telemetry(const ReflexOutput& out, std::span<char> buf) noexcept;

} // namespace balance
