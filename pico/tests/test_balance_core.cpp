#include "balance_core.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

using balance::BalanceCore;
using balance::ImuSample;

int main() {
    // 1. Disarmed on boot
    BalanceCore core{};
    auto out = core.step(ImuSample{5.0f, 0.0f, 0.0f, true}, 0.01f, 100);
    assert(!out.drivers_enabled);
    assert(out.left_pwm == 0.0f && out.right_pwm == 0.0f);

    // 2. Arm via USB command -> drives forward when leaning forward (+5 deg)
    bool is_ping = false;
    assert(balance::parse_usb_line("CMD,0.0,0.0,1", 100, core, is_ping));
    out = core.step(ImuSample{5.0f, 10.0f, 0.0f, true}, 0.01f, 110);
    assert(out.drivers_enabled);
    assert(out.left_pwm > 18.0f && out.right_pwm > 18.0f);

    // 3. Deadman switch disarms automatically if Pixel 4 stops heartbeating (> 250 ms)
    out = core.step(ImuSample{5.0f, 0.0f, 0.0f, true}, 0.01f, 400);
    assert(out.deadman_expired);
    assert(!out.drivers_enabled);
    assert(out.left_pwm == 0.0f && out.right_pwm == 0.0f);

    // 4. Crash cutoff latches > 50 deg until disarmed (40 ticks @ 150 dps -> > 50 deg)
    for (int i = 0; i < 40; ++i) {
        const uint64_t t = 500 + i * 10;
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        out = core.step(ImuSample{60.0f, 150.0f, 0.0f, true}, 0.01f, t);
    }
    assert(out.crashed);
    assert(!out.drivers_enabled);

    // Still latched even when stood back upright while still armed
    for (int i = 0; i < 40; ++i) {
        const uint64_t t = 920 + i * 10;
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        out = core.step(ImuSample{0.0f, -150.0f, 0.0f, true}, 0.01f, t);
    }
    assert(out.crashed);
    assert(!out.drivers_enabled);

    // Disarm clears latch once upright
    assert(balance::parse_usb_line("CMD,0.0,0.0,0", 1350, core, is_ping));
    assert(balance::parse_usb_line("CMD,0.0,0.0,1", 1360, core, is_ping));
    out = core.step(ImuSample{2.0f, 0.0f, 0.0f, true}, 0.01f, 1365);
    assert(!out.crashed);
    assert(out.drivers_enabled);

    // 5. Transient I2C glitch tolerance vs prolonged blindness disarm
    out = core.step(ImuSample{0.0f, 0.0f, 0.0f, false}, 0.01f, 1370);
    assert(out.drivers_enabled);
    assert(out.consecutive_imu_errors == 1);

    for (int i = 0; i < 11; ++i) {
        const uint64_t t = 1380 + i * 10;
        assert(balance::parse_usb_line("CMD,0.0,0.0,1", t, core, is_ping));
        out = core.step(ImuSample{0.0f, 0.0f, 0.0f, false}, 0.01f, t);
    }
    assert(!out.drivers_enabled);

    std::printf("All BalanceCore unit tests passed.\n");
    return 0;
}
