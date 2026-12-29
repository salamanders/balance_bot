# balance_bot — Pixel 4 + Pico W Self-Balancing Scooter

Two-wheel self-balancing robot pairing a **Raspberry Pi Pico W (C++ 100 Hz reflex loop)** with a **Google Pixel 4 (USB brain, port-8090 Deadman web switch, ARCore 6-DoF SLAM, and YOLOE-11s floor-hazard grid)**.

* **Architecture & hardware decision log (read first for agents resuming work):** [`RESEARCH.md`](RESEARCH.md)
* Legacy Raspberry Pi + PiconZero Python stack is preserved in [`archive/python/`](archive/python/).
* Engineering rules & safety invariants: [`AGENTS.md`](AGENTS.md) | Experiment log: [`JOURNAL.md`](JOURNAL.md) | 3D wheels/mounts: [`printed_parts/`](printed_parts/).

---

## Hardware Stack & Wiring

* **Phone (Tier 3 Brain):** Google Pixel 4 connected to Pico W via short **USB-C → Micro-USB OTG/data cable**.
* **Reflex MCU (Tier 1 @ 100 Hz):** Raspberry Pi Pico W (`pico/`).
* **IMU:** MPU-6050 (`0x68`, 100 kHz I2C0) — `VCC -> 3V3`, `GND -> GND`, `SDA -> GP4`, `SCL -> GP5`.
* **Motor Driver:** DRV8833 + **6× NiMH rechargeable AAs (~7.2 V)** + 2× N20 metal gearmotors:
  * `AIN1 -> GP6`, `AIN2 -> GP7` (Left motor)
  * `BIN1 -> GP8`, `BIN2 -> GP9` (Right motor)
  * `EEP / nSLEEP -> GP10` (Hardware enable; pulled LOW on Deadman timeout or >50° crash)
  * `VCC/VM -> 7.2V NiMH pack (+)` and common `GND` between battery, DRV8833, and Pico W.

---

## Build & Test

```bash
make setup        # Install ARM GCC, Pico SDK 2.1.1, and verify Android SDK
make check        # Run C++ unit tests, build Pico .uf2, run Android JUnit tests, build .apk
```

* **Flash Pico W:** Hold `BOOTSEL` while plugging Pico W into USB, then copy `pico/build-uf2/balance_pico.uf2` onto `RPI-RP2`.
* **Install Pixel 4 App:** `adb install -r android/app/build/outputs/apk/debug/app-debug.apk`
* **Optional YOLOE-11s Model:** Drop `yoloe_11s_hazard_fp16.tflite` into `android/app/src/main/assets/` (runs throttled at 4 Hz on ARCore CPU frames).
* **Living-Room Deadman Switch:** Open `http://<pixel4-wifi-ip>:8090` from a laptop/phone and **hold** the green button to arm (auto-disarms on release, after 1.5 s without heartbeat, or after the 10 s trial cap).
