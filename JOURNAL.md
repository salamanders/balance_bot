# JOURNAL.md - Chronological Engineering & Experiment Log

> **Core Directive:** This journal is the single source of truth for all historical experiments, empirical hardware audits, bug investigations, and architectural lessons learned while developing the self-balancing robot.
> 
> **Mandatory Journaling Protocol:** Every time an agent attempts a physical calibration, modifies control loop dynamics, tests hardware drivers, or investigates a bug, you **MUST** append a new entry to this file documenting what was tried, what empirical evidence was observed, and what was learned. See [AGENTS.md Section 3](file:///Users/benhill/Desktop/hobbies/balance_bot/AGENTS.md#3-mandatory-journaling-protocol-journalmd).

## Table of Contents
1. [Purpose & Journaling Protocol](#purpose--journaling-protocol)
2. [Entry Template](#entry-template)
3. [Chronological Experiment & Audit Log](#chronological-experiment--audit-log)
   * [2025-02-18 - Refactoring Hardware Drivers with Global State](#2025-02-18---refactoring-hardware-drivers-with-global-state)
   * [2025-02-18 - Hardware Retry Logic Simplification & DRY](#2025-02-18---hardware-retry-logic-simplification--dry)
   * [2025-02-18 - Pruning Dead Vendor Code in src/](#2025-02-18---pruning-dead-vendor-code-in-src)
   * [2026-08-01 - Root Cause of Missing Attribute Error in icontract Decorators](#2026-08-01---root-cause-of-missing-attribute-error-in-icontract-decorators)
   * [2026-08-02 - The PiconZero I2C Register Retention Trap & Motor Runaway](#2026-08-02---the-piconzero-i2c-register-retention-trap--motor-runaway)
   * [2026-08-02 - LEGO Mechanical Backlash vs High Proportional Gain (Kp)](#2026-08-02---lego-mechanical-backlash-vs-high-proportional-gain-kp)
   * [2026-08-02 - The Tilt-Chasing Resonance Loop in Soft Recovery](#2026-08-02---the-tilt-chasing-resonance-loop-in-soft-recovery)
   * [2026-08-02 - Global vs. Local Safety Cutoffs (The 4-Second Chaos Rule)](#2026-08-02---global-vs-local-safety-cutoffs-the-4-second-chaos-rule)
   * [2026-08-02 - RateLimiter Busy-Wait vs time.sleep() Flakiness in CI](#2026-08-02---ratelimiter-busy-wait-vs-timesleep-flakiness-in-ci)
   * [2026-08-02 - Operational Guardrails & Next Horizon Hypotheses](#2026-08-02---operational-guardrails--next-horizon-hypotheses)

---

## Purpose & Journaling Protocol

In cyber-physical systems, code elegance is secondary to physical friction resolution. AI agents operating across distinct conversations lack memory of physical failures unless those outcomes are explicitly logged. By maintaining a structured, chronological journal of every experiment, we prevent repeating mistakes and build an empirical knowledge base for getting the robot balancing stably.

---

## Entry Template

When appending new entries to this file, use the following Markdown template:

```markdown
### YYYY-MM-DD - [Short Descriptive Title]
* **Hypothesis / Goal:** What we were trying to achieve or test.
* **Experiment / What We Tried:** The command, code change, or physical test executed.
* **Observations / Empirical Evidence:** What actually happened in hardware or logs.
* **Learning / Root Cause:** Why it happened and what principle was revealed.
* **Action / Rules Updated:** What changes were made to code, defaults, or AGENTS.md.
```

---

## Chronological Experiment & Audit Log

### 2025-02-18 - Refactoring Hardware Drivers with Global State
* **Hypothesis / Goal:** Refactor hardware driver modules (`piconzero.py`) while preserving testability in unit tests.
* **Experiment / What We Tried:** Unit testing modules that rely on module-level global state (`bus`, `DEBUG`, `RETRIES`) imported across multiple files.
* **Observations / Empirical Evidence:** Standard `unittest.mock.patch` failed when global state was initialized at import time; mocks did not cleanly isolate tests across test suites.
* **Learning / Root Cause:** When refactoring a module that relies heavily on global state and is imported by other modules, testing becomes tricky because the module is not fully reloaded between tests.
* **Action / Rules Updated:** When testing hardware drivers with global initialization, explicitly reload the module in `setUp` using `importlib.reload(module)` to ensure a clean state when the module initializes resources (`smbus.SMBus`) at the top level.

---

### 2025-02-18 - Hardware Retry Logic Simplification & DRY
* **Hypothesis / Goal:** Reduce repetitive error handling across hardware interface calls.
* **Experiment / What We Tried:** Audited error handling across `PiconZero` and `RobotHardware` methods.
* **Observations / Empirical Evidence:** Hardware drivers repeated try-except-retry error handling logic across dozens of methods, accounting for ~50% of boilerplate code.
* **Learning / Root Cause:** Repeating exception blocks around low-level I2C writes clutters the driver and leads to inconsistent error reporting.
* **Action / Rules Updated:** Refactored repeated `try...except` blocks in hardware interface code into a shared helper function `_retry(func, name)` early, halving code size while ensuring consistent retry behavior.

---

### 2025-02-18 - Pruning Dead Vendor Code in src/
* **Hypothesis / Goal:** Keep vendor-supplied driver files (`src/balance_bot/hardware/piconzero.py`) lean and maintainable.
* **Experiment / What We Tried:** Reviewed vendor files for unused methods and helper functions.
* **Observations / Empirical Evidence:** Vendor files contained extensive helper functions for lights, sensors, and peripherals not used by the balancing robot.
* **Learning / Root Cause:** Unused vendor code in `src/` increases maintenance burden, pollutes test coverage metrics, and confuses static analysis tools.
* **Action / Rules Updated:** Always check vendor files in `src/` for unused code and aggressively prune them if they are not maintained as an external dependency. Only keep motor control logic.

---

### 2026-08-01 - Root Cause of Missing Attribute Error in icontract Decorators
* **Hypothesis / Goal:** Investigate runtime error `AttributeError: 'MeasureResult' object has no attribute 'status'` during `repl.py` gyro testing.
* **Experiment / What We Tried:** Analyzed `@icontract.ensure(lambda result: result.status != 'unknown', ...)` on `drive_and_measure` in `robot_hardware.py` and `sim_hardware.py`.
* **Observations / Empirical Evidence:**
  1. `icontract` decorators accept lambda functions without generic type parameter bindings (`Callable[[T], bool]`). `mypy` treated the lambda argument `result` as `Any` and silently permitted `.status` access.
  2. Zero unit tests in `tests/` executed `drive_and_measure` or `test_gyro`, leaving the runtime contract unverified until manual REPL usage.
  3. `mypy` flagged `icontract`-decorated functions as untyped unless `--disallow-untyped-decorators` was enforced.
* **Learning / Root Cause:** Pure runtime contract decorators like `icontract` can hide static type errors inside lambdas. Without test coverage executing decorated functions, contract bugs slip through CI.
* **Action / Rules Updated:**
  * Every function decorated with `icontract` MUST have unit test coverage executing its happy path.
  * Prefer explicit helper validator functions (`def check_status(result: MeasureResult) -> bool: ...`) or Pydantic `@validate_call` where static type safety is preserved.

---

### 2026-08-02 - The PiconZero I2C Register Retention Trap & Motor Runaway
* **Hypothesis / Goal:** Ensure safe motor shutdown when the Python controller process is terminated or crashes.
* **Experiment / What We Tried:** Terminated the control process via `SIGTERM`, `SIGINT`, or `kill -9` while motors were actively driving.
* **Observations / Empirical Evidence:** The 4tronix PiconZero HAT uses an onboard ATmega328P microcontroller that holds its PWM output registers independently of the host Raspberry Pi CPU. When the host process terminated, the HAT continued driving motors indefinitely at the last commanded speed. Writing `0` to registers 0 and 1 over I2C was sometimes insufficient to override an active runaway state.
* **Learning / Root Cause:** Motor HAT microcontrollers decouple host CPU state from physical actuator state. Without an explicit hardware microcontroller reset, output pins remain energized.
* **Action / Rules Updated:** All hardware abstraction layers (`RobotHardware`) must register synchronous OS signal handlers (`SIGTERM` / `SIGINT`) and object destructors (`__del__`) that write both zero-power commands and the full board reset command (`CMD_RESET = 20` written to address `0x22`) before process termination.

---

### 2026-08-02 - LEGO Mechanical Backlash vs High Proportional Gain (Kp)
* **Hypothesis / Goal:** Test balancing responsiveness using standard aggressive proportional control (`Kp = 25.0`).
* **Experiment / What We Tried:** Ran inverted pendulum balance loop with default initial gain `Kp = 25.0`.
* **Observations / Empirical Evidence:** In a 3D-printed/LEGO Segway topology, mechanical gear backlash creates a physical deadband where the motor shaft rotates before teeth engage the wheel. At `Kp = 25.0`, a tiny 4° tilt error clamped PWM to 100%. The motor accelerated across the backlash gap, slammed into gear teeth, overshot the balance point, and caused violent oscillation.
* **Learning / Root Cause:** Stiff proportional control loops are incompatible with mechanical drivetrain backlash; high gains amplify deadband slam rather than correcting tilt.
* **Action / Rules Updated:** Never start balancing experiments at `Kp = 25.0`. Always begin at a conservative baseline (`Kp = 10.0`, `Ki = 0.0`, `Kd = 0.5`) that nudges wheels without slamming across backlash gaps.

---

### 2026-08-02 - The Tilt-Chasing Resonance Loop in Soft Recovery
* **Hypothesis / Goal:** Implement soft recovery by dynamically setting `target_angle_offset` to equal `current_pitch` when recovering from tilt error (`abs(pitch) > 5.0°`).
* **Experiment / What We Tried:** Dynamically updated `target_angle_offset` during active balancing in `BalancingState`.
* **Observations / Empirical Evidence:** Overriding the PID setpoint to match current pitch converted an inverted pendulum controller into an open-loop horizontal accelerator. Because maintaining non-zero tilt requires continuous horizontal acceleration, setting the target angle to match current wobble mathematically ordered the robot to accelerate across the floor at full speed ("jetting across the room"). As it bounced off walls, the target angle alternated signs, causing violent flailing.
* **Learning / Root Cause:** Setpoint tracking during active balance feedback loops creates positive acceleration resonance.
* **Action / Rules Updated:** Never override `target_angle_offset` during active balancing (`BalancingState`). Soft recovery ramps may only be applied once during wake-up from stationary rest; once in active balance, target angle must remain fixed at calibrated vertical equilibrium (`0.0°` plus trim).

---

### 2026-08-02 - Global vs. Local Safety Cutoffs (The 4-Second Chaos Rule)
* **Hypothesis / Goal:** Prevent robot from running open-loop or retrying indefinitely when calibration or kick-up fails.
* **Experiment / What We Tried:** Placed safety timeout logic inside individual state classes (`BalancingState`).
* **Observations / Empirical Evidence:** When the robot got trapped in earlier phases (e.g., `ProprioceptiveToddlerStep` discovery or `KickupState`), local state timeouts never fired, allowing the robot to crash into walls.
* **Learning / Root Cause:** Local state machine timeouts are bypassed when state transitions hang or loop in earlier calibration phases.
* **Action / Rules Updated:** Hard-cutoff timers (such as a 4.0-second maximum experiment limit) must be enforced at the root application/watchdog level (`main.py` / `SurvivalWatchdog`), independent of state-machine transitions, ensuring unconditional termination and hardware reset.

---

### 2026-08-02 - RateLimiter Busy-Wait vs time.sleep() Flakiness in CI
* **Hypothesis / Goal:** Validate 100Hz (`10ms` loop time) timing precision in unit tests and runtime.
* **Experiment / What We Tried:** Tested timing using standard Python `time.sleep()`.
* **Observations / Empirical Evidence:** `time.sleep()` only guarantees minimum sleep duration, not maximum. In CI environments or under CPU load (`pytest -n auto`), OS scheduler jitter caused `time.sleep()` to overshoot significantly, breaking 100Hz reflex determinism and flaking unit tests.
* **Learning / Root Cause:** Standard OS sleep functions are non-deterministic under load and cannot guarantee sub-millisecond precision required for inverted pendulum reflex loops.
* **Action / Rules Updated:** Use deterministic busy-waiting (`RateLimiter.sleep`) for real-time 100Hz execution. In unit tests, use mocked time (`patch("time.perf_counter")`) to deterministically verify rate limiter logic without flaky real-time dependencies.

---

### 2026-08-02 - Operational Guardrails & Next Horizon Hypotheses
* **Hypothesis / Goal:** Establish future safety guardrails and testable hypotheses as we advance toward robust balancing.
* **Experiment / What We Tried:** Formulated operational guardrails from empirical failure modes.
* **Observations / Empirical Evidence:**
  1. **Process Priority / Telemetry Server:** High-frequency Tier 1 loops can be starved by background tasks. Auxiliary servers must run with nice/ionice so they never preempt control:
     ```bash
     nohup nice -n 19 ionice -c 3 python3 -q -O -m http.server 8000
     ```
  2. **Gyro Failure Watchdog:** $N$ successive I2C gyro read failures indicates sensor bus lockup or disconnect $\rightarrow$ immediately halt all motors and stop.
  3. **Fall/Stall Detection:** $N$ successive motor move commands without any corresponding change in gyro rates indicates the robot has fallen over or stalled against an obstacle $\rightarrow$ immediately halt all motors and stop.
* **Learning / Root Cause:** Sensor disconnects and mechanical stalls require explicit watchdog detection independently of PID math.
* **Action / Rules Updated:** Prioritize implementing consecutive failure counters for gyro I2C reads and gyro-motor correlation checks in future `SurvivalWatchdog` enhancements.

---

### 2026-08-08 - Linting, Formatting, and Mac/Hardware-Agnostic Static Analysis
* **Hypothesis / Goal:** Establish robust, comprehensive linting (Ruff), code formatting, and strict type checking (MyPy) capable of running reliably in local macOS development environments without physical robot hardware or specialized device libraries attached.
* **Experiment / What We Tried:**
  1. Configured PyPI as the default `uv` package index (`[[tool.uv.index]] url = "https://pypi.org/simple"`) to ensure reproducible dependency syncing on macOS without failing on unauthenticated internal registries.
  2. Integrated `mypy>=1.14.0` alongside `ruff>=0.9.0` in `[dependency-groups] dev` within [`pyproject.toml`](file:///Users/benhill/Desktop/hobbies/balance_bot/pyproject.toml). Configured MyPy to ignore missing third-party hardware modules (`smbus2`, `mpu6050`, `pybullet`, `gymnasium`).
  3. Fixed missing `from typing import Any` and undefined names across `states.py`, `pipeline.py`, `balance_core.py`, and `watchdog.py`.
  4. Resolved real structural and protocol issues discovered by MyPy: added missing `is_verified()` method to `ProprioceptiveToddlerStep` (`CalibrationStep` protocol compliance), removed obsolete attribute access in `sim_hardware.py`, and ensured explicit type narrowing in `pid.py` and `robot_hardware.py`.
  5. Modernized deprecated `import glm` statements to `from pyglm import glm` across `src/` and `tests/`.
  6. Updated [`Makefile`](file:///Users/benhill/Desktop/hobbies/balance_bot/Makefile) with `lint`, `format`, `test`, `typecheck`, and `check` targets.
* **Observations / Empirical Evidence:** `make check` executes formatting verification (`ruff format --check`), linting (`ruff check`), static typing (`mypy src`), and the full unit test suite (`pytest tests/`), completing in ~4.5s with all 162 unit tests passing and 0 static analysis errors.
* **Action / Rules Updated:** Maintained `make lint`, `make format`, and `make check` workflows for local continuous verification.

---

### 2026-08-09: Cyber-Physical Bug Fixes & Control Loop Remediation
* **Hypothesis / Goal:** Resolve verified defects from [`POSSIBLE_ISSUES.md`](file:///Users/benhill/Desktop/hobbies/balance_bot/POSSIBLE_ISSUES.md): standardize deadman switch port, fix dead no-op catch checks and gain saturation during kick-up, correct inverted gyro pitch rate D-term sign in Tier 1 PID, apply stiction deadband compensation, and remove hardcoded balancing timeouts.
* **Experiment / What We Tried:**
  1. Standardized HTTP Deadman Switch port to 8090 across [`main.py`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/main.py), [`deadman.py`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/deadman.py), [`POSSIBLE_ISSUES.md`](file:///Users/benhill/Desktop/hobbies/balance_bot/POSSIBLE_ISSUES.md), and [`README.md`](file:///Users/benhill/Desktop/hobbies/balance_bot/README.md).
  2. Fixed dead `pass` statements in [`KickupState._attempt_catch`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/behavior/states.py) to enable early success return upon vertical stability (`error < 5.0°` and low rate) and early abort on crash/overshoot (`error > 40.0°`).
  3. Clamped catch PID gains (`catch_kp = min(kp, 15.0)`, `ki = 0.0`, `catch_kd >= 0.5`) to eliminate LEGO gear backlash slamming and integral windup during kick-up transitions.
  4. Updated default `PIDParams.kp` from aggressive `25.0` to conservative baseline `10.0` in [`configuration.py`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/configuration.py).
  5. Corrected gyro pitch rate D-term sign in [`PIDController.update`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/reflex/pid.py) to `output += real_kd * measurement_rate` (preventing positive feedback damping inversion).
  6. Implemented actuator deadband feedforward compensation using `min_power_visible` in [`BalanceCore.update`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/reflex/balance_core.py) to overcome static gear friction.
  7. Replaced hardcoded 4.0s cutoff in [`BalancingState`](file:///Users/benhill/Desktop/hobbies/balance_bot/src/balance_bot/behavior/states.py) with dynamic checks on `experiment_duration`.
* **Observations / Empirical Evidence:** Catch state now exits immediately when equilibrium is achieved or aborted on overshoot instead of spinning motors for 2.5s; gyro derivative acts in tandem with proportional drive rather than opposing it.
* **Learning / Root Cause:** Derivative on measurement in an inverted pendulum differs from standard setpoint regulation: positive angular velocity away from setpoint requires additive motor command in the direction of tilt to catch the center of gravity.
---

### 2026-08-22 - Full-Stack Stabilization Review; F0 Kick-Up Pulse Collapse Defect Found
* **Hypothesis / Goal:** Review entire control stack to explain operator-reported dominant failure mode ("kick-up rarely succeeds - never gets to vertical") and produce an actionable stabilization strategy (`OX.md`).
* **Experiment / What We Tried:** Read all MD files plus Tier 1 reflex loop (`balance_core.py`, `pid.py`, `utils.py`), HAL (`robot_hardware.py`), state machine (`states.py`, `agent.py`), adaptation modules, configuration defaults, simulation environment, and telemetry writer. Traced the kick-up execution path tick-by-tick.
* **Observations / Empirical Evidence:** Static trace found `_incremental_kickup` writes `set_motors(drive_val)` then calls `_sleep_with_update`, which loops `core.update(enable_control=False)` - and the idle branch of `BalanceCore.update` calls `hw.stop()` unconditionally every tick. The intended 250 ms kick-up pulse therefore collapses to ~one 10 ms loop period. Additional findings: no closed-loop flip timing (blind pulse + delayed catch); complementary filter blends accelerometer during high-rate dynamics and initializes at 0 deg instead of rest angle; D-term scale (Kd=0.5) far below stabilizing ratios; auto-tuner oscillation detector cannot see 1-2 Hz oscillation in a 1 s window.
* **Learning / Root Cause:** The idle branch's unconditional `stop()` is correct for safety but fatal when callers expect it to preserve manual motor writes. Any future open-loop actuation must use a dedicated primitive that performs estimation + raw drive without PID or idle-stop semantics.
* **Action / Rules Updated:** Wrote `OX.md` containing full diagnosis (F0-F5), phased plan (P0 blackbox forensics -> P1 estimation fixes -> P2 Rock-and-Flip kick-up -> P3 gains/damping/tuner), decision/tradeoff log (T1-T8), and validation checklist. No runtime code changed in this session. F0 falsification test defined: blackbox pulse widths should be <= 20 ms if F0 holds.
---

### 2026-08-28 - Implementation of Phase 0, 1, and 2: Closed-Loop Rock-and-Flip & State Estimation Remediation
* **Hypothesis / Goal:** Fix the F0 pulse collapse bug, implement Phase 1 state estimation enhancements (resting pitch seeding and rate-gated gyro-dominant filtering), build Phase 0 telemetry analysis tool (`tools/analyze_blackbox.py`), and implement Phase 2 closed-loop Rock-and-Flip kickup state with real-time crossover detection in `KickupState`.
* **Experiment / What We Tried:**
  1. **Phase 0:** Created `tools/analyze_blackbox.py` (stdlib only) to parse telemetry logs, isolate kickup sessions, measure pulse durations and peak PWM, and classify failure modes (`NO_MOVEMENT`, `INSUFFICIENT_ENERGY`, `WRONG_TIMING`, `CAUGHT_THEN_LOST`).
  2. **Phase 1a:** Added `BalanceCore.seed_pitch_filter(samples=100)` to measure the physical resting angle on the bumpers before sensor warmup in `Agent.run()`, preventing initial angle estimate slew transients.
  3. **Phase 1b:** Updated `ComplementaryFilter` in `utils.py` and `HardwareConfig` in `configuration.py` with `gyro_rate_distrust_limit = 60.0 deg/s` and `gyro_only_alpha = 0.999` to suppress corrupted accelerometer readings during high-angular-rate rotation. Added unit tests in `tests/test_utils.py`.
  4. **Phase 2a:** Implemented `BalanceCore.pulse(left_pwm, right_pwm, dt)` to execute open-loop motor actuation with real-time state estimation while eliminating the F0 `hw.stop()` cancellation bug. Added unit tests in `tests/test_balance_core_params.py`.
  5. **Phase 2b:** Added rock-and-flip parameters (`rock_amplitude_step`, `rock_pulse_max_duration`, `rock_max_pulses`, `crossover_zone_deg`, `min_carryover_rate`, `rest_settle_rate`) to `ControlConfig` in `configuration.py`. Updated `tests/test_kickup_config.py`.
  6. **Phase 2c:** Rewrote `KickupState` in `states.py` with closed-loop `_settle`, `_rock_and_flip`, and synchronous crossover detection that triggers `_attempt_catch` immediately when crossing into the $\pm 15^\circ$ zone with forward carryover angular rate.
  7. **Phase 2d:** Created `tests/test_rock_flip_kickup.py` with unit tests verifying continuous pulse execution across ticks (preventing F0 regression), synchronous catch transitions, amplitude progression, and watchdog heartbeats. Updated `tests/test_agent_state_machine.py` mocks.
  8. **HTTP Remote Data API:** Added REST endpoints to `DeadmanHandler` in `deadman.py` (`/flight_data.csv`, `/discovery_data.csv`, `/learning_state.json`, `/hardware_config.json`, and `/data/analysis`) to enable direct telemetry and forensics fetching over HTTP by remote agents/laptops. Added unit tests in `tests/test_deadman.py`.
* **Observations / Empirical Evidence:**
  - `BalanceCore.pulse()` ensures actuation persists for the full duration of pulses without being cancelled by the idle branch.
  - Settle routine ensures the robot is stationary on its bumper before applying pulse torque.
  - Closed-loop crossover trigger synchronizes catch activation with the pendulum crossing vertical.
  - Remote agents can fetch raw CSVs, configurations, and automated blackbox analysis JSON via HTTP without SSH/SCP.
* **Learning / Root Cause:** Decoupling open-loop actuation primitives from closed-loop PID updates prevents idle branch invariants (`hw.stop()`) from polluting transient state transitions, while real-time sensory gating eliminates blind time delays in cyber-physical actuation.
---

### 2026-12-28 - Architectural Pivot: Pico W C++ 100 Hz Reflex + Pixel 4 USB / ARCore / YOLOE Brain
* **Hypothesis / Goal:** Replace the Raspberry Pi + PiconZero Python control stack with a split real-time topology using on-hand inventory: a bare-metal **Raspberry Pi Pico W (C++)** dedicated exclusively to the deterministic 100 Hz balance reflex loop, paired over low-latency **USB CDC serial** with a **Google Pixel 4 (Kotlin)** providing living-room Deadman safety, IMU telemetry, ARCore 6-DoF VIO/Depth SLAM, and throttled YOLOE-11s floor-hazard avoidance.
* **Experiment / What We Tried:**
  1. Audited on-hand parts inventory spreadsheet (`19rEtde4pp06Y0vU_WHRO7xqqtgw1G_OAE0p9BN_HThE`) and archived the legacy Raspberry Pi Python codebase into `archive/python/` via `git mv` to preserve history.
  2. Built `pico/` (`PICO_BOARD=pico_w`, C++20, `pico-sdk 2.1.1`): zero-allocation 100 Hz `BalanceCore` (`Kp=10.0, Ki=0.0, Kd=0.5`, gyro-rate derivative, stiction deadband feedforward, 100 kHz I2C0 MPU-6050 with transient EMI fault tolerance, 20 kHz DRV8833 PWM + `nSLEEP` hardware gate, 50° crash latch, and 250 ms USB heartbeat deadman cutoff). Verified with native host `ctest` and cross-compiled `balance_pico.uf2`.
  3. Built `android/` (`minSdk 31`, `compileSdk 35` for Pixel 4): `PicoUsbBridge` (50 Hz `CMD` heartbeats + Pixel 4 pitch streaming), `DeadmanHttpServer` on port `8090` enforcing both continuous hold-to-arm heartbeats (1.5 s cutoff) and a 10 s trial budget, `ArCoreSessionHelper` (`DepthMode.AUTOMATIC`), `YoloeHazardDetector` (4 Hz `STRATEGY_KEEP_ONLY_LATEST`), and 2D `HazardGrid` reactive obstacle halting/steering.
  4. Added `scripts/bootstrap_env.sh` and `.agents/environment.json` for repeatable headless builds (`make check`).
* **Observations / Empirical Evidence:**
  - Separating Tier 1 onto bare-metal RP2040 C++ eliminates GC/OS scheduling jitter even when Android ARCore and TFLite vision spike CPU/thermal load.
  - 6x NiMH rechargeable AAs (7.2 V nominal, 8.4 V full) keep motor supply safely below DRV8833's 10.8 V limit while resisting sag under catch pulses better than alkalines.
* **Learning / Root Cause:** High-level vision/SLAM (ARCore + YOLOE) and hard-real-time inverted-pendulum stabilization have incompatible latency distributions on a mobile OS; isolating the 100 Hz loop on a microcontroller linked over 1 ms USB CDC serial gives both deterministic stability and smartphone perception.
* **Action / Rules Updated:** Preserved all `AGENTS.md` safety invariants (port-8090 Deadman switch, time-bounded trials, conservative PID defaults, and hardware `nSLEEP` motor disarm on disconnect/crash).
---

### 2026-12-28 - Pico W C++ Hardening: Sanitizers, Static Analysis, Watchdog, Fuzz & Physics Sim
* **Hypothesis / Goal:** Catch memory, bounds, conversion, NaN/Inf, parser, and control-sign defects on the host before flashing the Pico W to cut hardware iteration cycles.
* **Experiment / What We Tried:**
  1. Enabled strict compiler flags (`-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wfloat-equal -Wdouble-promotion -Wcast-align -Wnon-virtual-dtor -Werror -fno-exceptions -fno-rtti`) scoped to project sources in `pico/CMakeLists.txt`.
  2. Enabled `ASan + UBSan` on host tests, plus `clang-format --dry-run --Werror`, `clang-tidy` (`WarningsAsErrors: '*'`), and `cppcheck --error-exitcode=1` under `make pico-lint` (wired into `make check` and `scripts/bootstrap_env.sh`).
  3. Replaced `sscanf` in `parse_usb_line()` with a bounded, zero-alloc `strtof` parser rejecting NaN/Inf, oversized lines, and trailing garbage; added `std::isfinite()` guards across IMU reads, `dt_sec`, `PidConfig`, `HostCommand`, and PWM outputs; added `static_assert` invariants and RP2040 hardware watchdog (`watchdog_enable(500, true)`).
  4. Extended `pico/tests/test_balance_core.cpp` with NaN/Inf tests, a 10,000-case deterministic USB parser fuzz test, and a 1,000-tick inverted-pendulum physics simulation test.
* **Observations / Empirical Evidence:**
  - `clang-tidy` immediately caught 6 `bugprone-misplaced-widening-cast` issues in test timestamps; `cppcheck` caught 3 `assertWithSideEffect` bugs where mutating calls lived inside `assert()`.
  - `-fno-exceptions -fno-rtti` shrunk `balance_pico.uf2` from `132 KB` to `106 KB`.
  - All checks (`pico-lint`, `ASan+UBSan` ctest, and `pico-uf2`) passed with zero warnings.
* **Learning / Root Cause:** Replacing `sscanf` and running host sanitizers + a minimal inverted-pendulum sim verifies parser bounds, NaN resilience, and PID/gyro sign conventions instantaneously without risking physical crashes.
* **Action / Rules Updated:** `make check` now runs `pico-lint` (which executes `ASan+UBSan` host tests, `clang-format`, `clang-tidy`, and `cppcheck`) before cross-compiling `balance_pico.uf2` and building the Android APK.
---

### 2026-12-28 - Code Audit Fixes, Wiring/Polarity Self-Test, I2C Recovery, Sim Mode & AI CLI API
* **Hypothesis / Goal:** Eliminate hardware try-fail reflash loops by fixing 3 integration gaps found during code review and adding automated wiring diagnostics ("is it plugged in right?"), breadboard I2C recovery, hardware-free pendulum sim mode, and a port-8090 remote AI CLI debug/tuning API.
* **Experiment / What We Tried:**
  1. **Fixed 3 Android bugs:** Registered a `BroadcastReceiver` in `PicoUsbBridge.kt` so approving Android's USB dialog auto-connects and moved USB writes onto a synchronized `Dispatchers.IO` channel (off the UI thread); wired `ArCoreSessionHelper` + runtime camera permission toggle into `MainActivity.kt`; connected live `TUNE` and `MAP` commands end-to-end.
  2. **Wiring & Polarity Self-Checks (`pico/`):** Added MPU-6050 `WHO_AM_I` (`0x75`) + `1g` gravity magnitude checks, DRV8833 `nFAULT` (`GP11`) sensing for dead 7.2 V battery / motor shorts, dual-IMU pitch delta comparison (Pico MPU-6050 vs Pixel 4 IMU) to detect inverted or 90°-rotated IMU mounting, live `MAP` axis/motor polarity remapping, and a Deadman-gated 600 ms `SELFTEST` (150 ms Left / 150 ms Right motor twitch verifying gyro motion).
  3. **I2C Auto-Recovery & Sim Mode (`pico/`):** Added 9-clock `SCL` bus unblocking + `i2c0` re-init every 500 ms when an I2C jumper glitches, plus `SIM,1` internal inverted-pendulum mode (with hardware `nSLEEP` locked `LOW`) for pre-solder end-to-end testing.
  4. **AI CLI Debug API & Blackbox (`android/` + `tools/scooter_cli.py`):** Added 2,000-row `FlightBlackbox` (`/flight.csv`), `/diag` JSON with plain-English wiring warnings, `/tune`, `/map`, `/sim`, and `/selftest` endpoints on `:8090`, plus stdlib-only `tools/scooter_cli.py`.
* **Observations / Empirical Evidence:**
  - All C++ checks (`ASan+UBSan` ctest including new dual-IMU, self-test, fault-latch, and sim tests, `clang-format`, `clang-tidy`, `cppcheck`), `balance_pico.uf2` (`113 KB`), Android JUnit tests (`ScooterCoreTest`), and `app-debug.apk` pass cleanly.
* **Learning / Root Cause:** Having two IMUs (phone + MCU) provides an automatic physical reference to catch axis/sign mounting mistakes before motor arming, while exposing `TUNE` and `MAP` over HTTP removes C++ recompilation from the physical tuning loop.
* **Action / Rules Updated:** Documented `FLT -> GP11`, Wireless ADB, and `tools/scooter_cli.py` workflows in `README.md` and `RESEARCH.md`.
---

### 2026-12-28 - Optional MPU-6050: 100 Hz Pixel 4 Phone-IMU USB Fallback & Portrait Gimbal-Lock Fix
* **Hypothesis / Goal:** Make the external MPU-6050 chip optional on Day 1 (saving 4 breadboard wires) by streaming the Pixel 4's onboard tilt + gyro rates at 100 Hz over USB, while auto-upgrading to a local MPU-6050 if one is plugged in later.
* **Experiment / What We Tried:**
  1. Extended `CMD` USB protocol to `CMD,<vel>,<turn>,<armed>,<phone_pitch>,<phone_pitch_rate>,<phone_yaw_rate>` and added `ImuSource::kPhoneUsb` fallback in `BalanceCore` (`kMaxPhoneImuAgeMs = 60 ms`, 100 Hz gyro propagation across intermediate ticks, and empty-bus I2C probe suppression while armed).
  2. Replaced `SensorManager.getOrientation()` in `MainActivity.kt` with `PhoneImuMath.uprightPitchDegFromRotationMatrix()` (`atan2(R[8], R[7])`) + `TYPE_GYROSCOPE` sampled at 100 Hz on a dedicated `THREAD_PRIORITY_URGENT_DISPLAY` `HandlerThread` (`HIGH_SAMPLING_RATE_SENSORS`).
  3. Added an 800-tick C++ pendulum simulation test with `imu.valid = false` (20 ms simulated Android packet jitter) and JUnit tests for `PhoneImuMath`.
* **Observations / Empirical Evidence:**
  - `SensorManager.getOrientation()` hits a `±90°` gimbal-lock singularity when the Pixel 4 stands upright in portrait (folding `+15°` and `-15°` leans onto the same `-75°` pitch); `atan2(R[8], R[7])` stays linear and signed across `-180°..+180°`.
  - Unit tests caught a second physical hazard: if a local MPU-6050 is present (`0°` mount) and drops 1 I2C packet while the phone camera is mounted tilted (`+17°`), falling back mid-flight would inject a `+17°` PID jump. Locking `local_imu_ever_seen_ = true` once an MPU-6050 is detected prevents mid-flight jumps.
* **Learning / Root Cause:** Standard Android Euler helpers assume a flat-on-table phone (`pitch = 0°` horizontal); upright portrait robots must extract pitch directly from the world-up row of the rotation matrix.
* **Action / Rules Updated:** Marked MPU-6050 optional in `README.md` and `RESEARCH.md`; suppressed missing-MPU warnings when `imu.source == "phone_usb"`.
---

### 2026-12-29 - Scope Down to Round-1 MVP (Preserve Non-MVP Features under `NEXT ROUND` Comments)
* **Hypothesis / Goal:** Reduce cognitive and runtime surface area for Round-1 hardware bring-up (getting the Pixel 4 + Pico W + DRV8833 scooter to safely balance in place and tune PID gains) without losing Round-2+ code.
* **Experiment / What We Tried:**
  1. Audited every feature across `pico/`, `android/`, `tools/scooter_cli.py`, and `Makefile` into `mvp` vs Round-2+ (`NEXT ROUND`).
  2. Commented out all non-`mvp` blocks in-place with explicit `NEXT ROUND (...)` markers while preserving full verbatim implementations:
     - **Pico (`pico/`):** Parked differential steering/yaw damping (`1.g`), DRV8833 `nFAULT` (`1.h`), external MPU-6050 I2C & recovery (`1.i`), `MAP` (`1.j`), `SELFTEST` (`1.k`), `SIM` (`1.l`), and `DIAG` (`1.m`). Active Round-1 firmware runs pure Phone-IMU USB → 100 Hz PID → DRV8833 PWM + safety cutoffs (`102 KB` `.uf2`).
     - **Android (`android/`):** Parked ARCore (`3.a`), YOLOE-11s TFLite (`3.b`), `HazardGrid` (`3.c`), `Sim`/`ARCore` UI toggles (`2.g/2.h`), web `Self-Test`/`Sim` buttons (`4.a.2/4.a.3`), and `/drive`, `/diag`, `/map`, `/sim`, `/selftest` endpoints (`4.b.4-6`). Active phone UI has only **Connect USB**, **Clear E-Stop**, and **EMERGENCY STOP**; port-8090 web UI has only **HOLD TO ARM** and **E-STOP**.
     - **CLI (`tools/scooter_cli.py`):** Kept `status`, `tune`, `trial`, `flight-csv`, `estop`, `reset-estop`; parked `diag`, `map`, `selftest`, `sim`.
* **Observations / Empirical Evidence:**
  - Commenting out ARCore & TFLite native libraries for Round 1 drastically shrinks APK size and removes camera permission prompts during initial balance tuning, while keeping `grep "NEXT ROUND"` one step away for Round 2.
* **Learning / Root Cause:** Isolating Round-1 physical bring-up to the minimum viable control + safety + telemetry loop eliminates UI clutter and non-essential state transitions before first wheel spin.
* **Action / Rules Updated:** Updated `README.md` to document Round-1 MVP wiring and `NEXT ROUND` markers.
---

### 2026-12-29 - C++20 & Kotlin 2.5 Modernization (`NanoHTTPD`, `@Serializable`, `ArrayDeque`, `SerialInputOutputManager`)
* **Hypothesis / Goal:** Replace hand-rolled boilerplate across the Pico W C++20 firmware and Pixel 4 Kotlin app (C pointer-walking/`strtof`, manual modulo ring-buffer math, raw `ServerSocket` HTTP/query parsing, 15-arg `String.format` JSON, and manual `UsbSerialPort.read` polling) with standard C++20 and Kotlin 2.5 primitives that shrink the code and eliminate off-by-one, buffer-growth, and escaping bugs.
* **Experiment / What We Tried:**
  1. **Pico W C++20 (`pico/`):** Replaced C token/float parsing and custom `clamp` with `std::string_view`, `std::from_chars`, `std::optional`, designated initializers, `std::clamp`, `std::array` + `discard_line` overflow guard, `<numbers>` (`std::numbers::pi_v<float>`), `[[nodiscard]]`, and `noexcept`.
  2. **Toolchain & Mirror (`android/`):** Upgraded Android build to **Gradle `8.14` + AGP `8.10.1` + Kotlin `2.5.0`** (`kotlinx-serialization-json 1.13.0`, `nanohttpd 2.3.1`), adding Google's Maven Central GCS mirror (`maven-central.storage-download.googleapis.com/maven2`) ahead of `mavenCentral()` to eliminate `repo.maven.apache.org` HTTP `429` rate limits in headless cloud VMs.
  3. **`FlightBlackbox.kt`:** Replaced `arrayOfNulls` + `head`/`size` index math with `ArrayDeque<FlightSample>`, `buildString`, collection aggregations (`maxOf`, `count`, `sumOf`), and `@Serializable` `BlackboxSummary`.
  4. **`PicoUsbBridge.kt`:** Switched to Kotlin 2.5 explicit backing fields (`val connected: StateFlow<Boolean> field = MutableStateFlow(false)`) and `SerialInputOutputManager` for event-driven USB IN reads with a `512`-char bounded line buffer, while keeping 100 Hz outbound `CMD` writes on a dedicated `DROP_OLDEST` IO channel.
  5. **`DeadmanHttpServer.kt` & `PicoProtocol.kt`:** Replaced raw `ServerSocket` + 15-arg `String.format` JSON with `NanoHTTPD`, Kotlin 2.5 `when` guard conditions (`Method.GET if path == ...`), `@Serializable` `StatusResponse`/`TuneSettings` (`Json { encodeDefaults = true }`), and `kotlin.time.Duration` (`1.5.seconds`, `10.seconds`).
* **Observations / Empirical Evidence:**
  - Bytecode inspection (`javap -c`) of `SerialInputOutputManager.step()` revealed it executes `mSerialPort.read(buf, mReadTimeout)` and `mSerialPort.write(...)` sequentially on one thread; routing 100 Hz `CMD` frames through `ioManager.writeAsync()` would block TX behind 25 Hz RX reads. Using `SerialInputOutputManager` strictly for event-driven RX (`UsbRequest`) while keeping `txChannel` for 100 Hz TX avoids TX jitter.
  - Upgrading to Kotlin `2.5.0` immediately surfaced 5 silent exception-swallowing bugs via Kotlin 2.5's Unused Return Value Checker (`Unused return value of 'runCatching'`), fixed by explicit `IOException` handling/logging.
  - `Json { encodeDefaults = true }` proved essential so default PID fields (`"ki": 0.0`, `"target_deg": 0.0`) are never omitted from `/status` JSON.
* **Learning / Root Cause:** Compiler-level return-value enforcement (`[[nodiscard]]` in C++20 and Kotlin 2.5's unused-return-value checker) plus schema-driven serialization (`@Serializable`) catch silent error drops and JSON drift at compile/unit-test time rather than during live robot trials.
* **Action / Rules Updated:** Added `statusResponseSerializationPreservesDefaultsAndSnakeCase` and FIFO `ArrayDeque` wraparound assertions to `ScooterCoreTest.kt`.

### 2026-12-29 - Safety Hardening, AGP 9.5 / Gradle 9.9 / SDK 37.1, Shared Wire Fixture & CI
* **Hypothesis / Goal:** Close remaining bug-prevention, tooling, and readability gaps (NaN `/tune` divergence, torn IMU reads, mixed lock/volatile `SafetyGate`, HTTP 200 on unknown routes, wire protocol drift, missing CI/lint, and outdated Gradle/AGP/Android/Pico deps) without disturbing Round-1 MVP scope or `NEXT ROUND` comments.
* **Experiment / What We Tried:**
  1. **Versions audited & upgraded (Dec 2026 latest stable):**
     - **Android toolchain:** Gradle `8.14` → `9.9.4`, AGP `8.10.1` → `9.5.3` (built-in Kotlin enabled; removed deprecated `kotlin-android` plugin & explicit `jvmTarget`), `compileSdk` `35` → `37.1` (`platforms;android-37.1` + `build-tools;36.0.0`), `targetSdk` `35` → `36` (`minSdk` stays `31` for stock Pixel 4 API 33 + custom ROMs), `allWarningsAsErrors = true`, `ktlint-cli 1.8.0` via mirror-safe Gradle `JavaExec` task (`android/.editorconfig` preserves `NEXT ROUND` comments & excludes `vision/*.kt` stubs), and `exclusiveContent` routing `com.github.mik3y` directly to JitPack.
     - **Android deps:** `core-ktx 1.20.0`, `lifecycle-* 2.11.1` (added `lifecycle-runtime-compose`), `activity-compose 1.13.1`, `compose-bom 2026.12.00`, `coroutines 1.11.0`, `usb-serial-for-android 3.12.0`, `arcore 1.58.0`, `tflite 2.17.0`. (`kotlin 2.5.0`, `kotlinx-serialization-json 1.13.0`, `nanohttpd 2.3.1`, and `junit 4.13.2` were already latest.)
     - **Pico SDK:** `2.1.1` → `2.3.1` (local VM + `scripts/bootstrap_env.sh` + CI).
  2. **Safety & correctness fixes:**
     - **Validated `/tune` (`DeadmanHttpServer.kt` + `PicoProtocol.kt`):** Added `toFiniteFloatOrNull()` and `TuneSettings` bounds matching Pico (`isValid`: finite, gains `>= 0`, `minPwm in 0..95`); invalid `/tune` returns HTTP `400` without mutating state.
     - **HTTP routing:** Explicit `GET /status`; unknown routes return `404` instead of `200 OK`.
     - **Atomic snapshots:** Replaced 3 `@Volatile` IMU floats with `MutableStateFlow<ImuSample>` (`update {}`) and replaced `SafetyGate`'s mixed `@Synchronized`/`@Volatile` fields with one immutable `GateState` in `AtomicReference`.
     - **Fixed-rate 100 Hz loop & Compose lifecycle:** Switched `MainActivity.kt` to deadline scheduling (`nextTickMs += 10L` with stall resync), removed the redundant 25 Hz UI polling coroutine (`safetyUi` updated every 4th tick + `collectAsStateWithLifecycle()`), and replaced deprecated `WifiManager.connectionInfo` IP bit-shifting with `ConnectivityManager.getLinkProperties` (`ACCESS_NETWORK_STATE`).
     - **C++20 (`pico/`):** `std::optional` in `HostCommand`, `std::chrono` durations (`kDeadmanTimeout`, `kMaxPhoneImuAge`, `step(dt, now)`), `enum class ParseResult`, `= delete` `nullptr` overload, `disarm()` helper, `consume_optional_float()` helper, single-exit `set_hbridge_channel()`, shared `format_telemetry()`, and always-on `CHECK` macro replacing `assert` in `test_balance_core.cpp`.
     - **Readability & protocol:** Added `Degrees`/`PwmPercent` inline value classes, `GyroRates`, `buildList`/`joinToString` in `formatCommand`, non-`runCatching` `parseTelemetry` (rejecting `nan`/`inf`), `set_defaults(func=...)` dispatch in `tools/scooter_cli.py`, and shared `protocol/wire_vectors.txt` verified by both `ctest` and JUnit.
  3. **CI & linting:** Re-enabled `pico-lint` (`clang-format`, `clang-tidy`, `cppcheck`), added `android-lint` (`ktlintCheck`) and `ruff`/`mypy` to `cli-check`, wired all into `make check`, and added `.github/workflows/ci.yml`.
* **Observations / Empirical Evidence:**
  - `pico-lint` immediately caught `bugprone-optional-value-conversion` (`cmd.phone_pitch_deg = *pitch`) and `misc-unused-using-decls` on `operator""ms`; `ruff` caught 1 import sort in `tools/scooter_cli.py`; Gradle caught 2 deprecation warnings (`configurations.creating`, `resources.srcDir`). All fixed.
  - `usb-serial-for-android:3.12.0` initially hit Maven Central HTTP `429` before reaching JitPack; `exclusiveContent` for `com.github.mik3y` eliminated the 429 cleanly.
  - Passing checks: `make pico-test pico-lint pico-uf2` (`pico-sdk 2.3.1`), `make cli-check` (`py_compile`, `--help`, `ruff`, `mypy`), and `./gradlew ktlintCheck testDebugUnitTest assembleDebug --no-daemon` (`BUILD SUCCESSFUL`).
* **Learning / Root Cause:** Pairing strict compiler flags (`allWarningsAsErrors`, `-Werror`), shared golden protocol vectors, and automated CI catches silent drift (API deprecations, NaN acceptance, `assert` removal, style/type issues) long before hardware trials.
* **Action / Rules Updated:** Added `.github/workflows/ci.yml`, `protocol/wire_vectors.txt`, and `android/.editorconfig`; bumped `scripts/bootstrap_env.sh` to `pico-sdk 2.3.1`.
---

### 2026-12-29 - Power-Wash Safety & CI Pass (STOP Race, Web Pointer Events, snprintf Guard, CLI HTTPError)
* **Hypothesis / Goal:** Eliminate remaining high-impact runtime safety races, silent failures, and the failing Android GitHub Actions job without adding complexity.
* **Experiment / What We Tried:**
  1. **CI Android job (`.github/workflows/ci.yml`):** Removed `android-actions/setup-android@v3` (which failed requesting removed SDK package `tools`) and used preinstalled `$ANDROID_HOME/cmdline-tools/latest/bin/sdkmanager` directly.
  2. **Web Deadman UI (`DeadmanHttpServer.kt`):** Replaced mouse/touch listeners with Pointer Events (`pointerdown`/`pointerup`/`pointercancel`/`pointerleave` + `setPointerCapture`), added `window` `blur`, `visibilitychange`, and `contextmenu` disarm/guard, and surfaced `fetch` failures (`DISCONNECTED`) while stopping the heartbeat timer.
  3. **USB E-stop race & stale reconnect frames (`PicoUsbBridge.kt`):** Added atomic `stopPending` barrier and `drainTxChannel()` on both `sendEmergencyStop()` and `disconnect()` so queued `CMD,...,1` frames cannot overtake `STOP\n` or fire on reconnect.
  4. **Telemetry buffer safety (`pico/src/balance_core.cpp`, `pico/tests/test_balance_core.cpp`):** Made `format_telemetry()` return `-1` when `std::snprintf` truncates (`static_cast<size_t>(n) >= buf.size()`), preventing stack over-read in `main.cpp`'s `std::fwrite`, and added a truncation unit test.
  5. **CLI HTTP errors (`tools/scooter_cli.py`):** Caught `urllib.error.HTTPError` in `_request()` to print the server JSON error body and exit cleanly instead of dumping a traceback.
* **Observations / Empirical Evidence:**
  - Prior GitHub Actions run (`52570966836`) had `pico` and `cli` green; only `android` failed inside `setup-android@v3`.
  - Earlier Dependabot PR history (`52570757603`) confirmed the alert was `pytest` `8.4.2` in `/archive/python` (removed with `uv.lock` in `74a5256`).
  - All local checks passed: `make pico-test pico-lint pico-uf2`, `make cli-check`, and `./gradlew ktlintCheck testDebugUnitTest assembleDebug --no-daemon`.
* **Learning / Root Cause:** Browser Deadman buttons built on `mouseup`/`touchend` silently stay armed across tab switches/screen locks, and `std::snprintf` returns the *untruncated* length—both are classic cyber-physical safety traps that compact guards eliminate.
* **Action / Rules Updated:** Added truncation test in `test_balance_core.cpp` and switched CI to runner-native `sdkmanager`.
---

### 2026-12-29 - Second Power-Wash Pass (USB Open Leak, Resume Wi-Fi URL, CLI Trial Early-Stop)
* **Hypothesis / Goal:** Fix the remaining high-impact lifecycle/error-handling gaps without adding complexity.
* **Experiment / What We Tried:**
  1. **`PicoUsbBridge.kt` (`tryConnect`):** Assigned `port = serialPort` immediately after `serialPort.open(connection)` and closed `connection` if `open()` itself throws `IOException`, preventing leaked USB handles/FDs when `setParameters()` fails.
  2. **`MainActivity.kt` (`onResume`):** Stored the Deadman URL in `deadmanUrlFlow` and refreshed it on `onResume()` so Wi-Fi IP changes after app launch show up on screen.
  3. **`tools/scooter_cli.py` (`_request`, `cmd_trial`):** Caught `urllib.error.URLError` for clean offline error messages and stopped `cmd_trial` immediately when `/heartbeat` reports `estop` or `crashed`.
* **Observations / Empirical Evidence:**
  - `make cli-check` and `./gradlew ktlintCheck testDebugUnitTest assembleDebug --no-daemon` passed (`BUILD SUCCESSFUL` in 23s).
* **Learning / Root Cause:** Assigning resource handles only *after* post-open configuration leaves `close()`/`disconnect()` blind when configuration throws.
* **Action / Rules Updated:** None.
---

### 2026-12-29 - Full `/lean-modern-mvp` 4-Phase Audit & Two-Pass Convergence
* **Hypothesis / Goal:** Execute the newly saved global `lean-modern-mvp` skill end-to-end across `pico/`, `android/`, `tools/`, `README.md`, and CI to uncover any remaining real-world cyber-physical or lifecycle bugs without adding complexity.
* **Experiment / What We Tried:**
  1. **Phase 1 & 2 (Scope + Live Versions):** Confirmed active Round-1 MVP surface is minimal (`NEXT ROUND` comments intact), verified live Maven/GitHub releases are all current, and updated stale `Pico SDK 2.1.1` text in `README.md` to `2.3.1`.
  2. **Phase 3 & 4 (Two-Pass Adversarial Power-Wash):**
     - **Pico 500 ms USB stdout stall (`pico/CMakeLists.txt`, `pico/src/main.cpp`, `pico/src/balance_core.cpp`):** `pico_stdio_usb` defaults `PICO_STDIO_USB_STDOUT_TIMEOUT_US` to `500,000 µs` (`500 ms`), which could freeze the 100 Hz PID motor loop for 500 ms if the USB host stalled reading `TEL`. Capped `PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000` (`2 ms`), gated 25 Hz `TEL` writes on `stdio_usb_connected()` + `std::fflush(stdout)`, bounded per-tick USB RX to `512` bytes, resynced `next_tick` after any >10 ms stall (preventing catch-up bursts), and zeroed stale `derived_phone_rate_dps_` when packet gaps exceed `250 ms`.
     - **Android duplicate `MainActivity` & `:8090` `BindException` on OTG plug-in (`AndroidManifest.xml`, `MainActivity.kt`):** Added `android:launchMode="singleTop"`, OTG `android:configChanges`, and `onNewIntent()` so `USB_DEVICE_ATTACHED` never spawns a second `MainActivity` competing for port `8090` while leaving `:8090` bound to a paused Activity with frozen IMU sensors.
     - **PID `tuneSettings` sync across pre-connect `/tune` & Pico reboots (`PicoUsbBridge.kt`, `MainActivity.kt`):** Added `onConnected` callback so `MainActivity` re-sends `tuneSettings` on every USB `(re)connect`, filtered `ACTION_USB_DEVICE_DETACHED` to the active Pico device, cleared stale `PicoTelemetry` on `disconnect()`, deduplicated concurrent USB permission popups (`permissionRequestPending`), and dropped the obsolete `SDK_INT >= S` check (`minSdk = 31`).
     - **CLI `finally:` Deadman `/release` guarantee + unit tests (`tools/scooter_cli.py`, `tools/test_scooter_cli.py`, `Makefile`):** Changed `_request()` to raise `CliError(OSError)` (converted to `SystemExit` only in `main()`) so `cmd_trial`'s `finally: except OSError:` never misses `/release` cleanup, and added stdlib `unittest` coverage to `make cli-check`.
* **Observations / Empirical Evidence:**
  - `make pico-test pico-lint pico-uf2`, `make cli-check` (3 new `unittest` cases + `ruff` + `mypy`), and `./gradlew ktlintCheck testDebugUnitTest assembleDebug --no-daemon` all passed with zero warnings.
* **Learning / Root Cause:** Inspecting vendor SDK defaults (`pico/stdio_usb.h` 500 ms stdout block timeout) and Android Activity launch modes (`USB_DEVICE_ATTACHED` without `singleTop`) during a structured two-pass convergence loop catches real hardware failure modes that unit tests on pure math miss.
* **Action / Rules Updated:** Added `tools/test_scooter_cli.py` to `make cli-check` (and CI).
---

### 2026-12-30 - Counterfactual Cyber-Physical Audit & 7 Bug Fixes
* **Hypothesis / Goal:** Use an independent counterfactual auditor subagent (`counterfactual-auditor`) assuming real hardware failures (paused phone screen, thread preemption skew, Wi-Fi packet reordering, USB disconnects, `NaN` CLI arguments, wire quantization noise) to uncover and fix cross-layer cyber-physical bugs before living-room testing.
* **Experiment / What We Tried:**
  1. **Paused-app frozen-IMU runaway (`MainActivity.kt`, `PicoProtocol.kt`, `DeadmanHttpServer.kt`):** Added per-sensor monotonic timestamps + `ImuSample.isFresh(nowMs, 50L)` and `SafetyGate.setHostActive(active)` so pausing `MainActivity` (or missing either `TYPE_GAME_ROTATION_VECTOR` or `TYPE_GYROSCOPE` on startup) blocks `:8090/heartbeat` arming, forces `armed = false`, and omits stale IMU fields (`phonePitchDeg = null`) instead of streaming frozen tilt as fresh 100 Hz packets.
  2. **Pico 10 ms USB-RX-to-actuation sleep lag & 32/64-bit clock mismatch (`pico/src/main.cpp`):** Moved `sleep_until(next_tick)` and 64-bit `to_us_since_boot` timestamp calculation to the top of `while (true)` immediately *before* draining USB RX and running `core.step(dt, now)`, eliminating the 10 ms command lag, false `0.01 s` gyro extrapolation on fresh packets, and 49.7-day 32-bit `to_ms_since_boot` wrap mismatch.
  3. **`SafetyGate` 1 ms thread clock skew & browser `/heartbeat` overtaking `/release` (`PicoProtocol.kt`, `DeadmanHttpServer.kt`):** Made `SafetyGate` monotonic (`maxOf(nowMs, cur.lastHeartbeatMs)`) and clamped elapsed differences with `.coerceAtLeast(0L)` so 1 ms cross-thread read skew never drops `nSLEEP` mid-balance; added `AbortController` + `beatFlight` serialization in the Deadman web UI so an in-flight `/heartbeat` cannot arrive after `/release` (and auto-stops the browser timer when `/heartbeat` returns `armed: false`).
  4. **USB `CMD` overtaking `"STOP\n"` + conflated TX + stale `onRunError` + RX `\r` (`PicoUsbBridge.kt`):** Switched `txChannel` from a 16-slot FIFO (`160 ms` stale-tilt backlog) to `Channel.CONFLATED` (always 1 freshest IMU sample), tagged queued TX items with `stopEpoch: AtomicLong` verified *inside* `synchronized(writeLock)` alongside `!stopPending.get()`, guarded `onRunError` with `port === activePort`, synchronized `tryConnect`/`disconnect` under `lifecycleLock`, and trimmed RX lines before `startsWith("TEL,")`.
  5. **100 ms blind boot actuation, premature crash-latch clear & unbounded `target_angle_deg` (`pico/src/balance_core.cpp`, `PicoProtocol.kt`, `FlightBlackbox.kt`):** Blocked motor enable in `BalanceCore::step` when `!has_prev_phone_pitch_`, required upright/bumper angle (`|pitch| <= 25°`) before a disarmed `CMD` clears `latched_crash_` (preserving `"crashed": true` in `/status` and blocking re-arm at `45°`), auto-released `SafetyGate` on `tel.crashed`, excluded crashed frames from armed RMS pitch in `FlightBlackbox.summarize()`, bounded `|target_angle_deg| <= 20°` in both C++ and Kotlin, and rejected `+-`/`++` in `consume_float`.
  6. **CLI `--duration nan` 10 s arming bug & transport/port bounds (`tools/scooter_cli.py`):** Validated `math.isfinite(duration_s) and duration_s > 0` before any HTTP request (`max(0.2, min(10.0, nan))` previously evaluated to `10.0`), validated `1 <= port <= 65535`, wrapped `HTTPException`/`OSError`/`JSONDecodeError` in `CliError`, and clamped CSV row counts `>= 0`.
  7. **100 Hz H-bridge deadband chatter around `0°` (`pico/src/balance_core.cpp`):** Returned `0.0F` in `apply_deadband` when `|pwm| < 0.5F` (`0.05°` at `Kp = 10`), preventing `±0.01°` wire-quantization dither from snapping motors between `-18.1%` and `+18.1%` at 100 Hz.
* **Observations / Empirical Evidence:**
  - Verified Pixel 4 portrait IMU coordinate frame (`atan2(R[8], R[7])` and `-toDegrees(wx)`) matches `BalanceCore::step` PID sign conventions without inversion.
  - Second-pass diff check also guarded the web Deadman `stop()` `.finally()` callback on `!holding` (so a 20 ms thumb slip + re-press isn't disarmed by the aborted heartbeat's cleanup) and deleted a redundant `begin == end` branch in `consume_float`.
  - Added regression coverage across `pico/tests/test_balance_core.cpp`, `protocol/wire_vectors.txt`, `ScooterCoreTest.kt`, and `tools/test_scooter_cli.py`.
* **Learning / Root Cause:** Cross-boundary timing assumptions (sleeping between RX drain and PID actuation, cross-thread `elapsedRealtime()` ordering, or Python `min(10.0, float('nan')) == 10.0`) pass happy-path unit tests unless explicitly challenged with adversarial failure scenarios.
* **Action / Rules Updated:** Added shared wire vectors and regression tests across C++20, Kotlin, and Python test suites.
---

### 2026-12-30 - Interface-Contract Seam Audit & 3 Cross-Device Fixes
* **Hypothesis / Goal:** Writing down the formal multi-device spec (`protocol/INTERFACE_CONTRACT.md`) should expose cross-boundary mismatches that single-component code reviews miss.
* **Experiment / What We Tried:**
  1. **Blocked phantom `0.00° RMS` trials when USB is unplugged (`MainActivity.kt`, `DeadmanHttpServer.kt`):** Added `usbConnected` to the effective `armed` invariant (`usbBridge.connected.value && imuFresh && !tel.crashed && safetyGate.isArmed(now)`). Previously, running a trial with Pico unplugged reported `"armed": true, "usb": false` and logged `150` `"armed": 1` blackbox samples at `0.00°` pitch. Now `/heartbeat` returns `"armed": false` immediately so both the web Deadman and `scooter_cli.py trial` abort on beat 1 with `armed_samples: 0`.
  2. **Closed silent `200 OK` no-op on `/tune?target_deg=` & misspelled keys (`DeadmanHttpServer.kt`):** `parseTuneParams` now accepts both `target` and `target_deg` (matching `StatusResponse.tune.target_deg` JSON) and rejects unknown, duplicate, or conflicting query keys with `HTTP 400` instead of silently ignoring them with `HTTP 200`.
  3. **Eliminated out-of-order `TUNE` race (`PicoUsbBridge.kt`, `MainActivity.kt`):** Replaced unconstrained `Dispatchers.IO` launches in `sendTune()` with an atomic conflated `pendingTuneLine` drained on `Dispatchers.IO.limitedParallelism(1)` (and synchronized `tuneLock` around `tuneSettings` + `sendTune`), guaranteeing Pico W always receives the latest PID config in order.
* **Observations / Empirical Evidence:**
  - Verified via `javap` against `nanohttpd-2.3.1` that `session.parameters` exposes only actual query keys (no synthetic `QUERY_STRING` entry), and against `kotlinx-coroutines-core` that `limitedParallelism(1)` is stable public API.
  - Added JUnit coverage in `ScooterCoreTest.kt` for `target_deg` alias, unknown/duplicate `/tune` key rejection, and unplugged-USB disarming.
* **Learning / Root Cause:** Writing an explicit interface specification forces every field name (`target` vs `target_deg`), precondition (`usbConnected` vs `armed`), and ordering guarantee (`TUNE` over multi-threaded IO) into the open.
* **Action / Rules Updated:** Updated `protocol/INTERFACE_CONTRACT.md` (§3.1, §4.2, §4.3) and `ScooterCoreTest.kt`.
---
