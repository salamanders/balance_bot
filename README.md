# balance_bot — Pixel 4 + Pico W Self-Balancing Scooter (Round-1 MVP)

Two-wheel self-balancing robot pairing a **Raspberry Pi Pico W (C++ 100 Hz PID reflex loop)** with a **Google Pixel 4 (100 Hz USB IMU stream + port-8090 Deadman web switch + flight blackbox CSV)**.

* **Inter-device API, timing, error & config contract:** [`protocol/INTERFACE_CONTRACT.md`](protocol/INTERFACE_CONTRACT.md) (golden vectors: [`protocol/wire_vectors.txt`](protocol/wire_vectors.txt))
* **Architecture & hardware decision log (read first for agents resuming work):** [`RESEARCH.md`](RESEARCH.md)
* **Round-2+ code** (ARCore SLAM, YOLOE-11s TFLite, `HazardGrid`, external MPU-6050 I2C, `MAP`/`SELFTEST`/`SIM` modes) is preserved in-place inside `NEXT ROUND` comments across `pico/`, `android/`, and `tools/scooter_cli.py` — grep `NEXT ROUND` to re-enable.
* Legacy Raspberry Pi + PiconZero Python stack: [`archive/python/`](archive/python/) | Rules: [`AGENTS.md`](AGENTS.md) | Log: [`JOURNAL.md`](JOURNAL.md) | 3D parts: [`printed_parts/`](printed_parts/).

---

## Round-1 MVP Hardware Wiring

* **Phone (IMU + Brain):** Google Pixel 4 mounted upright in portrait, plugged into Pico W via **USB-C → Micro-USB OTG/data cable**.
* **Reflex MCU (100 Hz):** Raspberry Pi Pico W (`pico/`) — **zero external IMU wires needed in Round 1**.
* **Motor Driver:** DRV8833 + **6× NiMH rechargeable AAs (~7.2 V)** + 2× N20 metal gearmotors:
  * `AIN1 -> GP6`, `AIN2 -> GP7` (Left motor)
  * `BIN1 -> GP8`, `BIN2 -> GP9` (Right motor)
  * `EEP / nSLEEP -> GP10` (Hardware enable; pulled LOW on Deadman timeout or >50° crash)
  * `VCC/VM -> 7.2V NiMH pack (+)` and common `GND` between battery, DRV8833, and Pico W.

---

## Build, Flash & Tune

```bash
make setup        # Install ARM GCC, Pico SDK 2.3.1, static analyzers, and verify Android SDK
make check        # Run C++/Kotlin/Python linters, ASan/UBSan + JUnit + CLI tests, build .uf2 & .apk
```

* **Flash Pico W:** Hold `BOOTSEL` while plugging Pico W into USB, then copy `pico/build-uf2/balance_pico.uf2` onto `RPI-RP2`.
* **Wireless ADB (so USB-C stays plugged into Pico W):** Pair in Android *Developer Options → Wireless debugging* (or `adb tcpip 5555 && adb connect <pixel4-ip>:5555`), then `adb install -r android/app/build/outputs/apk/debug/app-debug.apk`.
* **Living-Room Deadman Switch:** Open `http://<pixel4-ip>:8090` and **hold** the green button to arm (auto-disarms on release, after 1.5 s without heartbeat, or after the 10 s trial cap).
* **Remote AI CLI (`tools/scooter_cli.py`):**
  ```bash
  python3 tools/scooter_cli.py --host <pixel4-ip> status
  python3 tools/scooter_cli.py --host <pixel4-ip> tune --kp 14.0 --kd 0.9 --target -1.2
  python3 tools/scooter_cli.py --host <pixel4-ip> trial --duration 3.0 --out flight.csv
  ```
