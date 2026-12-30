# RESEARCH.md — Pixel 4 + Pico W Self-Balancing Scooter Context & Decision Log

> **Purpose for Autonomous Agents:** This document captures the hardware inventory audit, architectural tradeoffs, rejected alternatives, Pixel 4 vision/ARCore constraints, and power/wiring gotchas established on **2026-12-28** when pivoting `balance_bot` from the legacy Raspberry Pi + PiconZero Python stack ([`archive/python/`](archive/python/)) to the **Pico W (C++20) + Pixel 4 (Kotlin)** split-brain architecture. Read this alongside [`AGENTS.md`](AGENTS.md) and [`JOURNAL.md`](JOURNAL.md) before modifying hardware mappings, power, or vision code. **For the exact Round-1 MVP inter-device wire/HTTP grammar, timeouts, error behavior, and config persistence rules, see [`protocol/INTERFACE_CONTRACT.md`](protocol/INTERFACE_CONTRACT.md).**

---

## 1. Architecture Summary (The Chosen Stack)

```
+-------------------------------------------------------------------+
|  Living-Room Operator (Laptop / Secondary Phone Browser)          |
|  Hold-to-Arm HTTP Deadman Switch -> http://<pixel4-ip>:8090       |
+-------------------------------------------------------------------+
                                 | Wi-Fi (300 ms heartbeats, 1.5 s cutoff)
                                 v
+-------------------------------------------------------------------+
|  Tier 2/3 Brain: Google Pixel 4 (`android/`, Kotlin, minSdk 31)   |
|  - ARCore 6-DoF VIO pose + DepthMode.AUTOMATIC (depth-from-motion)|
|  - YOLOE-11s FP16 TFLite (~27 MB) @ 4 Hz on acquireCameraImage()  |
|  - 2D floor HazardGrid (10 cm cells) reactive stop / steering     |
|  - SafetyGate: 1.5 s Deadman timeout + 10 s max trial budget      |
|  - Streams 50 Hz `CMD,<vel>,<turn>,<armed>,<phone_pitch>`         |
+-------------------------------------------------------------------+
                                 | USB-OTG CDC Serial (~1-2 ms latency)
                                 v
+-------------------------------------------------------------------+
|  Tier 1 Reflex: Raspberry Pi Pico W (`pico/`, C++20, bare-metal)  |
|  - Deterministic 100 Hz PID + complementary filter (zero GC/OS)   |
|  - MPU-6050 IMU (`0x68`) on I2C0 @ 100 kHz (`GP4` SDA, `GP5` SCL) |
|  - DRV8833 @ 20 kHz PWM (`GP6-GP9`) + hardware `nSLEEP` (`GP10`)  |
|  - 250 ms USB heartbeat deadman + 50 deg crash latch              |
+-------------------------------------------------------------------+
                                 |
                                 v
+-------------------------------------------------------------------+
|  Chassis & Power (Cannibalized from legacy `balance_bot`)         |
|  - LEGO Technic frame + ~20 deg training-wheel bumpers            |
|  - 2x N20 metal gearmotors (ceramic EMI caps soldered on leads)   |
|  - 3D-printed TPU/PLA wheels (`printed_parts/`)                   |
|  - 6x NiMH rechargeable AAs (~7.2 V nominal, 8.4 V full) -> VM    |
+-------------------------------------------------------------------+
```

---

## 2. On-Hand Parts Inventory Audit

Source: User's Google Sheet (`19rEtde4pp06Y0vU_WHRO7xqqtgw1G_OAE0p9BN_HThE`, attached to project resources as *LEGO Robot Parts Inventory*).

### Selected from On-Hand Inventory
| Role | Part Selected | Notes & Constraints |
| :--- | :--- | :--- |
| **High-Level Brain** | **Google Pixel 4** | Snapdragon 855, 6 GB RAM, Android 13 (API 33 stock). Supports ARCore + Depth API + USB Host (OTG). |
| **100 Hz Reflex MCU** | **Raspberry Pi Pico W (2022)** (2 owned) | Bare pads (unpopulated headers); needs 40-pin male headers soldered (or direct wire solder). |
| **Motor Driver** | **DRV8833 Dual H-Bridge Breakout** | Blue PCB, **screw terminals** + soldered pin headers. **Operating VM: 2.7 V – 10.8 V** (1.2 A continuous/ch). |
| **Backup Motor Driver** | **SparkFun TB6612FNG Breakout** | Red PCB, soldered headers (no screw terminals). **VM up to 13.5 V** (1.2 A cont / 3.2 A peak). Swap in if ever running > 9 V. |
| **Motors & Wheels** | **2× N20 Metal Gearmotors + 3D Wheels** | Stripped from `balance_bot` LEGO Technic chassis; ceramic EMI capacitors already soldered across terminals. |
| **IMU** | **MPU-6050 (`0x68`)** | Stripped from `balance_bot` (6-axis accel + gyro). Needed because Pico W has no onboard IMU. |
| **Motor Battery Holder** | **6×AA Holder w/ 9V Snap Terminal** | Load with **6× NiMH rechargeable AAs (7.2 V nominal / 8.4 V full)**, NOT fresh alkalines (~9.6 V + back-EMF gets close to DRV8833's 10.8 V ceiling). |
| **Fasteners** | **M3 Brass Standoff Assortment (300 pc)** | Available in bin for mounting PCBs/phone clamp. |

### Other Notable Items in Bin (Not Used Initially, Available Later)
* **IOIO-OTG Board (PIC24F, 5–15 V VIN):** Can act as USB host and trickle-charge Android (~500 mA), *but* `IOIOLib` is unmaintained on modern Android/Gradle and running a 100 Hz balance PID loop on Android across USB under ARCore + TFLite load introduces fatal scheduling jitter.
* **Arduino Uno R3 + L293D Motor Shield:** Ready without soldering, but bulky/heavy and L293D drops ~2 V across Darlington transistors.
* **3× 28BYJ-48 Steppers + 2× ULN2003 Drivers:** Exact open-loop odometry, but too slow/low-torque to catch a heavy top-mounted Pixel 4 (~162 g) during self-balancing recovery.
* **Parallax L3G4200D 3-Axis Gyro Module:** **Gyro-only** (no accelerometer), so it cannot measure the gravity vector ("down") on its own.
* **2× 4tronix Picon Zero HATs, 1× Adafruit DC/Stepper Bonnet, 1× Dexter BrickPi:** Raspberry Pi form-factor boards (retired with `archive/python/`).
* **2× 5 V USB Power Banks (incl. POWERADD Slim 2, 5000 mAh / 2.1 A):** Keep as bench/phone chargers only—do **not** use for motor `VM` (see Section 3.4).

### Small Items Needed (Shopping / Drawer List)
1. **USB-C to Micro-USB Data/OTG Cable (~6–12 in):** Must wire `D+/D-` data lines and trigger USB Host mode on the Pixel 4 (see Section 3.3).
2. **40-pin 2.54 mm Male Pin Headers + Mini Breadboard:** To mount the Pico W, DRV8833, and MPU-6050 cleanly.
3. **6× NiMH Rechargeable AA Batteries:** For the 7.2 V motor rail.
4. *(Recommended before operating near stairs)* **Downward Cliff Sensor (~\$5, e.g., `VL53L0X` ToF or Sharp GP2Y0A41SK0F IR):** Wired to Pico I2C/ADC as a hard reflex veto if floor drops away.

---

## 3. Key Architectural Decisions & Hardware Gotchas

### 3.1 Literal 2-Wheel Self-Balancing vs. Caster Rover
* **User Goal:** Literal 2-wheel self-balancing (not a 3-point caster rover).
* **Implication for Vision:** Self-balancing introduces continuous pitch micro-oscillations. Keep ~20° LEGO training-wheel bumpers on the chassis so failed trials rest at ~20° rather than slamming the Pixel 4 screen/camera into the floor (`> 50°` crash cutoff).
* **Camera Mounting:** Mount the Pixel 4 ~25–40 cm above the floor, pitched slightly downward (~15–20°). Too low/steep sees only featureless floor (causing ARCore tracking loss); completely level misses nearby floor hazards (< 0.5 m).

### 3.2 Why Split-Brain (Pico W C++ + Pixel 4) Beat Phone-Only PID
* Android has non-deterministic garbage collection, thermal throttling on Snapdragon 855, and frame-time spikes when ARCore VIO + TFLite run concurrently.
* Putting the 100 Hz PID + complementary filter on bare-metal RP2040 C++ (`pico/`) guarantees microsecond-accurate 10 ms ticks regardless of Android load.
* Zero-firmware serial motor boards (e.g., **Pololu Motoron M2U550**) were evaluated and **rejected** for self-balancing because they leave the 100 Hz balance PID loop inside Android user space.

### 3.3 Why Wired USB-OTG Beat Wi-Fi and BLE (Plus the Cable Trap)
* **Wi-Fi Rejected:** Requires either home Wi-Fi coverage or a local Pico AP (which Android penalizes when it lacks internet routing), plus variable packet jitter prevents fusing the Pixel 4's own gyros later.
* **BLE Rejected:** 7.5–15+ ms connection intervals add unnecessary phase lag.
* **USB-OTG Selected (`usb-serial-for-android`):** ~1–2 ms round-trip latency at full-speed USB CDC. Fast enough that [`PicoUsbBridge.kt`](android/app/src/main/java/info/benjaminhill/balancescooter/usb/PicoUsbBridge.kt) streams `phonePitchDeg` (`Sensor.TYPE_GAME_ROTATION_VECTOR`) alongside `velocity` and `turnRate` at 50 Hz, enabling future dual-IMU fusion on the Pico W.
* **Cable Trap Verified (2026-12-28):** Multi-head promotional "3-in-1 charging squid" cables (USB-A to split USB-C / Micro-USB / Lightning) **do not work**—they omit `D+/D-` data wires and wire USB-C as a charge sink rather than an OTG host (missing the 5.1 kΩ `CC` pull-down).
  * *Valid cables:* A dedicated **USB-C male → Micro-USB male OTG/DAC cable**, OR the official **Pixel USB-C → USB-A Quick Switch Adapter** + a verified data Micro-USB cable (test by holding `BOOTSEL` on Pico W into a laptop and confirming `RPI-RP2` mounts).
  * *Phone battery note:* In USB Host mode, the Pixel 4 supplies ~40 mA @ 5 V to power the Pico W logic (tiny compared to ARCore's ~800 mA draw), so the phone cannot charge simultaneously without a USB-C PD + OTG hub/splitter.

### 3.4 Power Rail Isolation (Never Power Motors from USB!)
* **Never** feed motor `VM` from the Pixel 4's USB-C port (500 mA OTG limit -> instant brownout / port shutdown on motor stall spikes).
* **Avoid 5 V USB Power Banks on Motor `VM`:** Smart power banks often auto-sleep at low idle current or trip short-circuit protection on sudden H-bridge sign reversals, and 5 V lacks catch speed for a top-heavy Pixel 4.
* **Chosen Rail:** **6× NiMH AAs (7.2 V)** -> DRV8833 `VM`/`GND`, with **common `GND`** tied to Pico W `GND`. Pico W logic runs from Pixel 4 USB `VBUS` (`3V3(OUT)` powers only the MPU-6050).

### 3.5 Optional No-Solder Drop-In Upgrade: Cytron Maker Pi RP2040
* Surfaced via Gemini App research: the **Cytron Maker Pi RP2040 (~\$10.50)** integrates an RP2040, dual H-bridge (1 A/ch), screw terminals, Grove/Qwiic I2C ports, and **4.8 mm LEGO Technic pin holes** on one board.
* If breadboard wiring vibrates loose on the LEGO frame, our exact [`pico/`](pico/) C++ firmware runs on Maker Pi RP2040 by updating `kDrvAin1Pin..kDrvBin2Pin` and `kI2cSdaPin/kI2cSclPin` in [`pico/src/main.cpp`](pico/src/main.cpp)—with the caveat that Maker Pi RP2040 caps `VM` at **6.0 V** (4×AA or 5×NiMH = 6.0 V).

---

## 4. Pixel 4 Vision Stack: ARCore + YOLOE-11s + Lessons from `pixel4vison`

### 4.1 Hard-Won Pixel 4 Rules from `salamanders/pixel4vison`
Inspection of the user's prior Pixel 4 Kotlin vision repo (`salamanders/pixel4vison/AGENTS.md`) established four rules carried directly into [`YoloeHazardDetector.kt`](android/app/src/main/java/info/benjaminhill/balancescooter/vision/YoloeHazardDetector.kt):
1. **Never flood `logcat`:** Log inference summaries at most once every **5 seconds**.
2. **Resolution discipline:** Never process 12.2 MP (`4032×3024`) frames for a `320×320` detector; pull low-res CPU buffers (`640×480` VGA) from ARCore.
3. **`STRATEGY_KEEP_ONLY_LATEST`:** Use a non-blocking atomic busy gate—drop intermediate frames whenever inference is still running.
4. **Hardware compatibility:** Stock Pixel 4 maxes out at **Android 13 (API 33)**; keep `minSdk = 31` in [`android/app/build.gradle.kts`](android/app/build.gradle.kts) (unlike `pixel4vison`'s `minSdk = 35` which only installs on custom ROMs).

### 4.2 ARCore "Hacky SLAM" Realities on Pixel 4
* **Depth-from-Motion (No Rear ToF):** Pixel 4 supports `Config.DepthMode.AUTOMATIC`, but computes depth from camera translation across frames (its Soli radar / IR face projector are front-facing only). Pure yaw spinning in place yields poor depth maps; short forward/back arcs populate depth best.
* **Single-Camera Ownership:** ARCore owns the camera pipeline. Do **not** open CameraX `ImageAnalysis` concurrently—call `frame.acquireCameraImage()` inside [`ArCoreSessionHelper.kt`](android/app/src/main/java/info/benjaminhill/balancescooter/vision/ArCoreSessionHelper.kt) and **always `.close()`** the `Image` every frame (`use { ... }`) or ARCore stalls after ~4 frames.
* **Session Scope:** Pose `(tx, tz, yaw)` is valid within one session and drifts over long runs or resets on tracking loss; if `!trackingActive`, autonomous velocity commands must drop to `0`.

### 4.3 YOLOE-11s Hazard Prompts (~27 MB FP16 TFLite)
* Ultralytics **YOLOE-11s** uses *Re-parameterizable Region-Text Alignment (RepRTA)*: when you call `model.set_classes([...])` before exporting to TFLite FP16, the CLIP text embeddings fold directly into the detection head weights—so **zero text encoder runs on the Pixel 4**.
* Recommended hazard prompt set (`YoloeHazardDetector.DEFAULT_HAZARD_PROMPTS`):
  `["cardboard box", "cable or cord", "shoe or sock", "toy on floor", "rug edge", "stair drop-off", "pet mess"]`
* Drop the exported file at `android/app/src/main/assets/yoloe_11s_hazard_fp16.tflite` (or `/data/data/info.benjaminhill.balancescooter/files/yoloe_11s_hazard_fp16.tflite`). Note: `fillRgbInputFromYuv420` currently uses a fast luma-replicated 3-channel path for minimal CPU memory traffic; upgrade to full YUV420→RGB conversion when testing color-dependent prompts.
* Detected boxes raycast from their bottom-center `(normCenterX, normBottomY)` onto the floor plane into [`HazardGrid.kt`](android/app/src/main/java/info/benjaminhill/balancescooter/vision/HazardGrid.kt) (`0.10 m` cells, `8 s` decay): obstacles `< 0.45 m` ahead veto forward velocity; obstacles `< 1.10 m` bias differential turn away.

---

## 5. Living-Room Safety Layers (Defense in Depth)

Per [`AGENTS.md`](AGENTS.md), every physical run is protected by **four independent cutoffs**:
1. **Browser Hold-to-Arm Deadman (`http://<pixel4-ip>:8090`):** Hosted by [`DeadmanHttpServer.kt`](android/app/src/main/java/info/benjaminhill/balancescooter/safety/DeadmanHttpServer.kt). Releasing the button or losing Wi-Fi for `> 1.5 s` disarms immediately.
2. **Hard Trial Time Cap (`10.0 s`):** [`SafetyGate`](android/app/src/main/java/info/benjaminhill/balancescooter/protocol/PicoProtocol.kt) forces disarm after 10 seconds even if the Deadman button remains held; operator must release and re-arm for the next trial.
3. **Android Lifecycle Cutoff:** `MainActivity.onPause()` immediately disarms `SafetyGate` and writes `"STOP\n"` over USB if the app backgrounds or screen locks.
4. **Hardware MCU Cutoffs on Pico W:** [`BalanceCore::step`](pico/src/balance_core.cpp) pulls DRV8833 `EEP/nSLEEP` (`GP10`) LOW and zeros PWM if:
   * No armed USB `CMD` arrives within **250 ms** (e.g., USB cable unplugged or Android app crash),
   * Filtered pitch exceeds **`±50.0°`** (latched until explicitly disarmed & re-armed), or
   * MPU-6050 fails **> 10 consecutive** I2C reads (`100 ms` blind; single transient EMI glitches reuse cached IMU data without crashing the loop).

---

## 6. Suggested Incremental Bring-Up Roadmap

Follow strict incrementalism ([`AGENTS.md` Section 2](AGENTS.md)): verify one physical layer at a time and log every trial in [`JOURNAL.md`](JOURNAL.md):
1. **Bench Sign & Axis Check (Wheels Off Ground):** Flash `balance_pico.uf2`, connect USB to laptop/Pixel 4, confirm `TEL,...` pitch reads `+` when leaning forward and both wheels spin forward when armed at `+5°` tilt (swap motor leads in DRV8833 screw terminals or flip axis signs in `read_mpu6050()` if inverted).
2. **Tethered Stationary Balance (No ARCore/YOLOE Yet):** Tune `target_angle_deg`, `min_power_visible`, `kp`, and `kd` via `TUNE,...` using short 4–10 s Deadman-guarded trials on the living-room floor.
3. **Rock-and-Flip Kick-Up from ~20° Bumpers:** Port the closed-loop crossover kick-up state from [`archive/python/src/balance_bot/behavior/states.py`](archive/python/src/balance_bot/behavior/states.py) once upright catch gains are empirically verified.
4. **ARCore + YOLOE-11s Floor Hazard Avoidance:** Export `yoloe_11s_hazard_fp16.tflite`, verify `HazardGrid` projections against a cardboard box at 1.0 m and 0.4 m while rolling slowly (`velocity <= 0.25`).

---

## 7. Anti-Try-Fail Hardware Self-Checks & AI CLI Debugging

To eliminate blind reflash cycles, the Pico W + Pixel 4 stack includes live hardware verification and a zero-dependency CLI ([`tools/scooter_cli.py`](tools/scooter_cli.py)):

1. **Dual-IMU Wiring & Mounting Cross-Check:** Because both the Pixel 4 and the Pico W have IMUs, [`BalanceCore`](pico/src/balance_core.cpp) compares `phone_pitch_deg` deltas against MPU-6050 `pitch_deg` deltas whenever the robot is rocked by `>= 7°`:
   * Opposite signs set `imu_sign_mismatch = true` → fix live without rewiring via `scooter_cli.py map --inv-pitch 1`.
   * Zero Pico pitch change while Pixel 4 tilts sets `imu_axis_mismatch = true` (MPU-6050 rotated 90° on breadboard) → fix live via `scooter_cli.py map --swap-xy 1`.
2. **MPU-6050 `WHO_AM_I` + `1g` Check + Breadboard Wiggle Recovery:** [`pico/src/main.cpp`](pico/src/main.cpp) verifies `0x75` (`WHO_AM_I`, accepting `0x68` and `0x70/0x72` clones while rejecting `0x00`/`0xFF`), checks `0.65g..1.35g` gravity magnitude, and clocks 9 manual `SCL` pulses + re-inits `i2c0` every 500 ms if a breadboard jumper glitches.
3. **DRV8833 `nFAULT` (`GP11`) + 600 ms Motor Self-Test (`SELFTEST`):** Wiring DRV8833 `FLT -> GP11` catches an unpowered/switched-off 7.2 V NiMH battery (`UVLO`) or shorted motor terminal immediately. Running `scooter_cli.py selftest` holds Deadman for 0.9 s while pulsing Left (+28% for 150 ms) then Right (+28% for 150 ms) and verifying gyro response on each wheel.
4. **Hardware-Free Pendulum Simulation (`SIM,1`):** `scooter_cli.py sim --enable 1` runs a 100 Hz inverted-pendulum physics model on the Pico W while keeping hardware `nSLEEP` (`GP10`) forced `LOW`, letting agents test the entire USB + Android + HTTP + CSV loop before soldering motor power.
5. **Wireless AI CLI Loop (`:8090` + Wireless ADB):** Because the Pixel 4's USB-C port is plugged into the Pico W, use Android **Wireless Debugging** (`adb connect <pixel4-ip>:<port>`) for APK installs/`logcat`, and use `tools/scooter_cli.py` against `http://<pixel4-ip>:8090` (`/diag`, `/flight.csv`, `/tune`, `/map`, `/selftest`, `/sim`) for zero-reflash tuning and 2,000-row blackbox forensics. *(Note: cloud VMs outside the home LAN require Tailscale on the Pixel 4 or uploading `flight.csv` into chat.)*
6. **Optional MPU-6050 via 100 Hz Phone-IMU USB Fallback (`imu.source = "phone_usb"`):**
   * On Day 1, you can skip wiring the MPU-6050 entirely (4 fewer wires): [`MainActivity.kt`](android/app/src/main/java/info/benjaminhill/balancescooter/MainActivity.kt) samples `TYPE_GAME_ROTATION_VECTOR` + `TYPE_GYROSCOPE` at `100 Hz` on a dedicated `THREAD_PRIORITY_URGENT_DISPLAY` `HandlerThread`, using [`PhoneImuMath`](android/app/src/main/java/info/benjaminhill/balancescooter/protocol/PicoProtocol.kt) (`atan2(R[8], R[7])` instead of `SensorManager.getOrientation()`, avoiding the `±90°` portrait gimbal-lock singularity!) and streams 6-field `CMD` frames over USB.
   * When no local MPU-6050 is present, [`BalanceCore`](pico/src/balance_core.cpp) balances on `kPhoneUsb` (propagating gyro rate across any 10–20 ms Android jitter and disarming if packets stall `> 60 ms` + 11 ticks). Once a local MPU-6050 is detected (`local_imu_ever_seen_`), `BalanceCore` locks onto `kLocalMpu6050` so a single motor-EMI I2C glitch never jumps mid-balance to a differently-tilted phone camera mount.


