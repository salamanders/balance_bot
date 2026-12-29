# balance_bot — Pixel 4 + Pico W Self-Balancing Scooter

Two-wheel self-balancing robot pairing a **Raspberry Pi Pico W (C++ 100 Hz reflex loop)** with a **Google Pixel 4 (USB brain, port-8090 Deadman web switch, ARCore 6-DoF SLAM, and YOLOE-11s floor-hazard grid)**.

* **Architecture & hardware decision log (read first for agents resuming work):** [`RESEARCH.md`](RESEARCH.md)
* Legacy Raspberry Pi + PiconZero Python stack is preserved in [`archive/python/`](archive/python/).
* Engineering rules & safety invariants: [`AGENTS.md`](AGENTS.md) | Experiment log: [`JOURNAL.md`](JOURNAL.md) | 3D wheels/mounts: [`printed_parts/`](printed_parts/).

---

## Hardware Stack & Wiring

* **Phone (Tier 3 Brain):** Google Pixel 4 connected to Pico W via short **USB-C → Micro-USB OTG/data cable**.
* **Reflex MCU (Tier 1 @ 100 Hz):** Raspberry Pi Pico W (`pico/`).
* **IMU (Optional on Day 1!):** Pico automatically balances off the **Pixel 4's 100 Hz IMU over USB** when no chip is wired; plug in an **MPU-6050** (`0x68` on `GP4` SDA / `GP5` SCL, `3V3`, `GND`) later only if heavy ARCore/YOLOE vision causes Android jitter, and the Pico auto-upgrades to it.
* **Motor Driver:** DRV8833 + **6× NiMH rechargeable AAs (~7.2 V)** + 2× N20 metal gearmotors:
  * `AIN1 -> GP6`, `AIN2 -> GP7` (Left motor)
  * `BIN1 -> GP8`, `BIN2 -> GP9` (Right motor)
  * `EEP / nSLEEP -> GP10` (Hardware enable; pulled LOW on Deadman timeout or >50° crash)
  * `FLT / nFAULT -> GP11` (Optional fault sense: catches dead 7.2V battery switch or motor short)
  * `VCC/VM -> 7.2V NiMH pack (+)` and common `GND` between battery, DRV8833, and Pico W.

---

## Build, Flash & AI CLI Debugging

```bash
make setup        # Install ARM GCC, Pico SDK 2.1.1, C++ linters, and verify Android SDK
make check        # Run C++ ASan/UBSan/linters, build .uf2, run Android JUnit, build .apk
```

* **Flash Pico W:** Hold `BOOTSEL` while plugging Pico W into USB, then copy `pico/build-uf2/balance_pico.uf2` onto `RPI-RP2`.
* **Wireless ADB (so USB-C stays plugged into Pico W):** Pair once in Android *Developer Options → Wireless debugging*, or run `adb tcpip 5555 && adb connect <pixel4-ip>:5555`, then `adb install -r android/app/build/outputs/apk/debug/app-debug.apk`.
* **Remote AI CLI (`tools/scooter_cli.py` on port `8090`):**
  ```bash
  python3 tools/scooter_cli.py --host <pixel4-ip> diag                 # Check wiring, dual-IMU sign & battery fault
  python3 tools/scooter_cli.py --host <pixel4-ip> sim --enable 1       # Test without motors/IMU wired
  python3 tools/scooter_cli.py --host <pixel4-ip> selftest             # 600ms L/R wheel twitch check
  python3 tools/scooter_cli.py --host <pixel4-ip> tune --kp 14 --kd 1  # Live PID tune (zero reflash)
  python3 tools/scooter_cli.py --host <pixel4-ip> map --inv-pitch 1    # Fix backwards IMU/motors in software
  python3 tools/scooter_cli.py --host <pixel4-ip> trial --duration 3.0 --out flight.csv
  ```
* **Living-Room Deadman Switch:** Open `http://<pixel4-ip>:8090` from a laptop/phone and **hold** the green button to arm (auto-disarms on release, after 1.5 s without heartbeat, or after the 10 s trial cap).
