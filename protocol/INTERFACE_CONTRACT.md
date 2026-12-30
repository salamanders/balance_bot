# Inter-Device API, Timing & Safety Contract (Round-1 MVP)

> **Status:** Active Round-1 MVP specification (verified against `main` @ `4816ae7`).
> **Golden Wire Vectors:** [`protocol/wire_vectors.txt`](wire_vectors.txt) (executed in CI by both Pico C++ `ctest` and Android Kotlin `JUnit`).

This document defines the exact physical, electrical, serial, and HTTP contracts across every device boundary in the `balance_bot` scooter stack:

1. **Operator Browser / Remote AI CLI (`tools/scooter_cli.py`)** $\leftrightarrow$ **Pixel 4 (`:8090` HTTP/JSON/CSV)**
2. **Pixel 4 (`PicoUsbBridge`)** $\leftrightarrow$ **Raspberry Pi Pico W (`BalanceCore` USB-OTG CDC Serial)**
3. **Raspberry Pi Pico W (`main.cpp`)** $\rightarrow$ **DRV8833 H-Bridge & N20 Motors (GPIO + 20 kHz PWM)**

---

## 1. System Topology & End-to-End Polarity Contract

```
+------------------------------------------------------------------------+
| Node A: Operator Browser (GET /)  OR  Remote AI CLI (scooter_cli.py)   |
|   - Browser: POST /heartbeat @ 300 ms (single in-flight, Abort on up)  |
|   - CLI:     POST /heartbeat @ 250 ms (3.0 s HTTP timeout, <= 10.0 s)  |
+------------------------------------------------------------------------+
                                    | Boundary 1: Wi-Fi LAN HTTP/1.1 (:8090)
                                    v
+------------------------------------------------------------------------+
| Node B: Google Pixel 4 (`android/`, Portrait Upright, USB Host)        |
|   - Sensors: GAME_ROTATION_VECTOR + GYROSCOPE @ 100 Hz (fresh <= 50 ms)|
|   - SafetyGate: 1.5 s Deadman timeout + 10.0 s max trial cap           |
|   - FlightBlackbox: 50 Hz ring buffer (2,000 rows = ~40 s)             |
|   - USB TX: 100 Hz conflated 1-slot channel -> 115200 8N1 CDC ACM      |
+------------------------------------------------------------------------+
                                    | Boundary 2: USB-OTG CDC Serial (~1-2 ms)
                                    v
+------------------------------------------------------------------------+
| Node C: Raspberry Pi Pico W (`pico/`, Bare-Metal C++20 @ 100 Hz)       |
|   - Loop: sleep_until(10 ms) -> drain USB RX (<=512 B) -> PID step     |
|   - Cutoffs: 250 ms CMD deadman, 60 ms IMU age (+10 ticks), +-50° crash|
|   - Hardware Watchdog: 500 ms -> chip reset -> GP10 (nSLEEP) LOW       |
|   - USB TX: 25 Hz TEL stream (2 ms max stdout stall timeout)           |
+------------------------------------------------------------------------+
                                    | Boundary 3: 3.3 V GPIO + 20 kHz PWM
                                    v
+------------------------------------------------------------------------+
| Node D: DRV8833 Dual H-Bridge + 2x N20 Gearmotors + 7.2 V NiMH Pack    |
|   - GP10 -> EEP/nSLEEP | GP6/GP7 -> Left A | GP8/GP9 -> Right B        |
+------------------------------------------------------------------------+
```

### 1.1 Canonical Coordinate Frame & Sign Invariant

The Pixel 4 is mounted **upright in portrait** on the chassis mast:
* **USB-C port:** facing **down** (toward axle)
* **Rear camera (`-Z` sensor axis):** facing **forward** (direction of travel)
* **Screen (`+Z` sensor axis):** facing **backward**
* **Right edge (`+X` sensor axis):** pointing toward the **right wheel**
* **Top edge (`+Y` sensor axis):** pointing **up** along the mast

All devices MUST preserve the following end-to-end sign convention:

| Quantity | Formula / Source | `0` Reference | Positive (`+`) Physical Meaning | Negative (`-`) Physical Meaning |
| :--- | :--- | :--- | :--- | :--- |
| **`phone_pitch`** (`deg`) | $\text{atan2}(R_8, R_7) \cdot \frac{180}{\pi}$ | Vertical mast | **Leaning forward** (nose down) | **Leaning backward** (nose up) |
| **`pitch_rate`** (`deg/s`) | $-\omega_x \cdot \frac{180}{\pi}$ | Stationary pitch | **Falling/tilting forward** ($\frac{d\theta}{dt} > 0$) | **Falling/tilting backward** ($\frac{d\theta}{dt} < 0$) |
| **`yaw_rate`** (`deg/s`) | $-\omega_y \cdot \frac{180}{\pi}$ | Straight ahead | **Turning right** (CW from above) | **Turning left** (CCW from above) |
| **`error`** (`deg`) | `pitch_deg - target_angle_deg` | At balance target | Nose forward of equilibrium | Nose behind equilibrium |
| **`left_pwm` / `right_pwm`** (`%`) | `(Kp*err + I + Kd*rate)` + deadband | Motors coast (`0%`) | **Drive wheels forward** (`IN1` pulsed, `IN2=0`) | **Drive wheels backward** (`IN2` pulsed, `IN1=0`) |

> **Physical Thresholds:** Training-wheel bumpers rest at **`~±20°`**. Crash latch trips at **`|pitch| > 50.0°`** and cannot clear until **`!armed` AND `|pitch| <= 25.0°`**.

---

## 2. Master Timing, Latency & Watchdog Cascade

Every timeout is nested from fastest (hardware/reflex) to slowest (Wi-Fi human deadman) so lower layers fail safe before upper layers can drift:

| Layer / Mechanism | Cadence / Timeout | Clock Source | Exact Behavior on Expiry, Stall, or Skew |
| :--- | :--- | :--- | :--- |
| **DRV8833 PWM Carrier** | `20 kHz` (`50 µs`) | RP2040 `125 MHz` (`wrap = 6249`) | Ultrasonic H-bridge switching; `|pwm| <= 0.05%` writes `0` duty to both `IN1` and `IN2` (coast). |
| **Pico Control Loop** | `100 Hz` (`10.0 ms`) | `to_us_since_boot` (64-bit) | Wakes via `sleep_until(next_tick)` *before* draining USB RX so fresh packets actuate with **0-tick sleep lag**. If loop stalls past `next_tick`, resyncs to `now + 10 ms` (no catch-up burst). `dt` outside `(0.0, 0.25] s` falls back to `0.01 s`. |
| **Pico USB stdout (`TEL`)** | `25 Hz` (`40 ms`), **`2 ms` max wait** | `PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000` | Overrides Pico SDK's dangerous `500 ms` default stall. Skips TX if `!stdio_usb_connected()`; drops bytes after `2 ms` if host stalls so 100 Hz PID never freezes. |
| **Pixel 4 IMU Freshness** | `100 Hz` (`10 ms`), **`<= 50 ms` max age** | `SystemClock.elapsedRealtime()` | **Both** `GAME_ROTATION_VECTOR` and `GYROSCOPE` must have fired within `50 ms`. Otherwise `imuFresh = false` $\rightarrow$ forces `armed = false` and sends 3-field `CMD,0.000,0.000,0` (no frozen angles). |
| **Pico Phone-IMU Age** | **`60 ms`** + **`10` error ticks** | Pico 64-bit `ms` since boot | For `0 < age <= 60 ms`, gyro-extrapolates `pitch += pitch_rate * dt`. Past `60 ms` (or if 3-field `CMD` omits IMU), increments `consecutive_imu_errors`; at `> 10` ticks (`~170 ms` total) — or **`0` prior IMU packets on boot** — disarms motors immediately. |
| **Pico USB Deadman** | **`250 ms`** (`kDeadmanTimeout`) | Pico 64-bit `ms` since boot | Disarms (`GP10` `nSLEEP = LOW`, `PWM = 0`, `integral = 0`) if `> 250 ms` elapse without a valid `CMD` having `armed = 1`. |
| **RP2040 HW Watchdog** | **`500 ms`** (`kWatchdogTimeoutMs`) | RP2040 hardware timer | Resets the RP2040 if firmware hangs; `main()` pulls `GP10` (`nSLEEP`) LOW before configuring PWM. |
| **Web / CLI Heartbeats** | Web: `300 ms` / CLI: `250 ms` | Browser event loop / Python `monotonic()` | Renews Pixel 4 `SafetyGate` (5×–6× safety margin under the `1.5 s` timeout). |
| **Pixel 4 `SafetyGate` Deadman** | **`1,500 ms`** (`1.5 s`) | `SystemClock.elapsedRealtime()` | Disarms if no `POST /heartbeat` arrives within `1,500 ms`. Monotonic clamping (`maxOf(now, lastHeartbeat)` and `.coerceAtLeast(0L)`) prevents 1 ms cross-thread preemption skew from dropping `armed`. |
| **Pixel 4 Max Trial Cap** | **`10,000 ms`** (`10.0 s`) | `SystemClock.elapsedRealtime()` | Hard living-room safety cap per continuous hold. Requires releasing (`POST /release` or `> 1.5 s` pause) before re-arming. |
| **HTTP Client Socket** | Server read: `5.0 s` / CLI: `3.0 s` | TCP socket timeout | CLI aborts after `3.0 s` and still attempts `POST /release` inside `finally:`; Pico and Pixel 4 have already disarmed locally at `250 ms` / `1.5 s`. |

---

## 3. Boundary 2 Contract: Pixel 4 $\leftrightarrow$ Pico W (USB-OTG CDC Serial)

### 3.1 Physical & Framing Rules
* **Transport:** USB 2.0 Full-Speed CDC ACM over USB-C (Pixel 4 Host) $\rightarrow$ Micro-USB (Pico W Device).
* **USB Enumeration:** Vendor ID `0x2E8A` (`11914`, Raspberry Pi). Android matches `res/xml/usb_device_filter.xml` with `singleTop` Activity launch mode.
* **Serial Line Parameters:** `115200` baud, `8` data bits, `1` stop bit, `NONE` parity (`8N1`), **`DTR = true`, `RTS = true`** (required so Pico `stdio_usb_connected()` evaluates `true`).
* **Encoding & Line Termination:** 7-bit `US-ASCII`, locale-invariant `.` decimal separator, comma-delimited, no whitespace inside fields, terminated by `\n` (Pico accepts `\n` or `\r\n`; Android trims `\r`).
* **Buffer Limits:**
  * **Pico RX (`BalanceCore::kMaxUsbLineBytes`):** Max **`127` payload bytes** (`line.size() < 128`). Lines `>= 128` bytes set `discard_line = true` until the next `\r` or `\n` and are dropped without corrupting the subsequent line. Max **`512` bytes** drained from USB FIFO per 10 ms tick.
  * **Android RX (`MAX_RX_LINE_CHARS`):** Max **`512` chars** buffered; cleared if `> 512` chars accumulate without `\n`.
  * **Android TX Buffering:** `CMD` uses a 1-slot **`Channel.CONFLATED`** (`40 ms` USB write timeout) so slow writes overwrite un-sent frames rather than building a FIFO lag queue. `TUNE` uses an atomic conflated slot (`pendingTuneLine`) drained on a single-lane dispatcher (`Dispatchers.IO.limitedParallelism(1)`) so back-to-back updates never write out of order.

### 3.2 Numeric Grammar (Pico `parse_usb_line`)
* **Floats (`consume_float`):** Parsed via `std::from_chars`. Must be finite (`nan`, `inf`, `-inf` rejected). Optional single leading `+` or `-` (`+-1.0` and `++1.0` rejected). Empty tokens and trailing commas (`CMD,0,0,1,`) rejected (`kBadFormat`).
* **Bits (`consume_bit`):** Must be exact 1-character `'0'` or `'1'` (`2`, `true`, `00` rejected).

### 3.3 Host $\rightarrow$ Pico Messages

#### 1. `CMD` — 100 Hz Setpoint, Arming & Phone-IMU Stream
```text
CMD,<vel>,<turn>,<armed>[,<phone_pitch>[,<phone_pitch_rate>,<phone_yaw_rate>]]\n
```
* **Valid field counts (after `CMD`):** **3**, **4**, or **6** fields only. *(5-field or $\ge 7$-field lines return `kBadFormat` and are ignored.)*
  * **6-field (Normal Android active stream @ 100 Hz):**
    `CMD,0.000,0.000,1,3.25,12.40,-1.50\n`
  * **4-field (Pitch-only fallback):**
    `CMD,0.000,0.000,1,3.25\n` — Pico derives `pitch_rate` via `(pitch - prev_pitch) / dt_pkt` when `2 ms <= dt_pkt <= 250 ms` (else `0.0 deg/s`), `yaw_rate = 0.0`.
  * **3-field (Android disarmed / paused / stale-IMU stream):**
    `CMD,0.000,0.000,0\n` — Refreshes disarmed state without feeding stale IMU angles into Pico's freshness timer.
* **Field Rules & Side Effects:**

| Field | Wire Format (Android) | Accepted Range | Out-of-Range / Special Behavior |
| :--- | :--- | :--- | :--- |
| `vel` | `%.3f` | Finite `float`, clamped to `[-1.0, 1.0]` | Parsed & clamped; reserved as `0.000` in Round-1 stationary MVP. |
| `turn` | `%.3f` | Finite `float`, clamped to `[-1.0, 1.0]` | Parsed & clamped; reserved as `0.000` in Round-1 stationary MVP. |
| `armed` | `0` or `1` | `'0'` or `'1'` | When `'0'`, immediately zeros `integral_term_` and clears `latched_crash_` **iff** `!has_prev_phone_pitch_ \|\| \|pitch\| <= 25.0°`. |
| `phone_pitch` | `%.2f` | Any finite `float` (`deg`) | Updates `last_phone_packet_ = now`. Trips `latched_crash_ = true` on next `step()` if `\|pitch\| > 50.0°`. |
| `phone_pitch_rate` | `%.2f` | Any finite `float` (`deg/s`) | Used for PID `Kd` damping and inter-packet gyro prediction (`<= 60 ms`). |
| `phone_yaw_rate` | `%.2f` | Any finite `float` (`deg/s`) | Echoed in `TEL` telemetry (used for yaw damping in Round 2). |

#### 2. `TUNE` — Live PID & Stiction Configuration Update
```text
TUNE,<kp>,<ki>,<kd>[,<target_deg>[,<min_pwm>]]\n
```
* **Valid field counts (after `TUNE`):** **3**, **4**, or **5** fields. Android always emits all 5 fields:
  `TUNE,14.500,0.2000,1.100,-1.50,20.0\n` (`%.3f,%.4f,%.3f,%.2f,%.1f`).
* **Validation Contract (`BalanceCore::is_valid_config` & `TuneSettings.isValid`):**
  * All fields finite; **`kp >= 0.0`**, **`ki >= 0.0`**, **`kd >= 0.0`**, **`|target_deg| <= 20.0`**, **`0.0 <= min_pwm <= 95.0`**.
  * *(Compile-time internal constants not exposed on wire: `integral_limit = 20.0`, `crash_angle_deg = 50.0`.)*
* **Atomicity:** Validation is **all-or-nothing**. If any field fails bounds or syntax, Pico returns `kInvalidValue` / `kBadFormat` and keeps the previous `PidConfig` unchanged. On success, `integral_term_` is clamped to `[-integral_limit, +integral_limit]`.

#### 3. `STOP` — Asynchronous Emergency Disarm
```text
STOP\n
```
* **Ordering Guarantee on Android (`PicoUsbBridge.sendEmergencyStop`):** Increments `stopEpoch`, sets `stopPending = true`, drains `txChannel`, and writes `"STOP\n"` under `writeLock`. Any in-flight `writerJob` coroutine holding an older `epoch` drops its `CMD` *inside* `synchronized(writeLock)`, guaranteeing a queued `CMD,...,1` can **never** overtake `"STOP\n"`.
* **Pico Behavior:** Sets `last_cmd_.armed = false`, `velocity = 0`, `turn_rate = 0`, `integral_term_ = 0`. Does **not** clear `latched_crash_` (preserving crash reporting for `/status`).

### 3.4 Pico $\rightarrow$ Host Messages

#### `TEL` — 25 Hz Reflex Telemetry Frame
```text
TEL,<pitch_deg>,<pitch_rate_dps>,<yaw_rate_dps>,<left_pwm>,<right_pwm>,<drivers_enabled>,<crashed>,<imu_errors>\n
```
* **Example:** `TEL,2.35,-12.40,0.50,24.5,24.5,1,0,0\n`
* **Format & Types:**

| Index | Name | `snprintf` Spec | Kotlin Type | Meaning |
| :--- | :--- | :--- | :--- | :--- |
| `0` | Tag | `"TEL"` | — | Literal frame prefix |
| `1` | `pitch_deg` | `%.2f` | `Float` | Active pitch angle used by PID (`deg`) |
| `2` | `pitch_rate_dps` | `%.2f` | `Float` | Active pitch angular velocity (`deg/s`) |
| `3` | `yaw_rate_dps` | `%.2f` | `Float` | Active yaw angular velocity (`deg/s`) |
| `4` | `left_pwm` | `%.1f` | `Float` | Commanded Left motor duty (`[-100.0, 100.0]%`) |
| `5` | `right_pwm` | `%.1f` | `Float` | Commanded Right motor duty (`[-100.0, 100.0]%`) |
| `6` | `drivers_enabled` | `%d` (`0`\|`1`) | `Boolean` (`!= 0`) | Physical state of `GP10` (`DRV8833 nSLEEP`) |
| `7` | `crashed` | `%d` (`0`\|`1`) | `Boolean` (`!= 0`) | `1` if `> 50°` crash latch is active *(triggers `safetyGate.release()` on Android)* |
| `8` | `imu_errors` | `%lu` | `Long` | `consecutive_imu_errors` counter (`0` when fresh) |

* **Forward Compatibility & Truncation Guard:** Pico drops the frame if `snprintf` returns `< 0` or `>= buf.size()` (never writes truncated lines). Android requires `parts.size >= 9` and finite floats in fields `1..5`, silently ignoring malformed lines while allowing future trailing fields (`parts[9+]`).

### 3.5 USB Fault & Reconnection Matrix

| Fault Event | Pico W Reaction | Pixel 4 Reaction | Recovery Contract |
| :--- | :--- | :--- | :--- |
| **Corrupt USB ASCII line** | `parse_usb_line` returns non-`kOk`; state unchanged | `parseTelemetry` returns `null`; keeps prior `telemetry` | Next newline-delimited frame parses normally. |
| **OTG cable unplugged** | `kDeadmanTimeout` (`250 ms`) drops `GP10` `nSLEEP` LOW & zeros PWM | `IOException` / `USB_DEVICE_DETACHED` calls `disconnect()`, resets `connected=false` & `telemetry=PicoTelemetry()` | Plugging cable back in triggers `USB_DEVICE_ATTACHED` $\rightarrow$ `tryConnect()` $\rightarrow$ `onConnected` re-pushes active `tuneSettings`. |
| **Pico W brownout / watchdog reset** | Reboots with `GP10` LOW and baseline `PidConfig` (`Kp=10, Ki=0, Kd=0.5, min_pwm=18`) | Detects USB disconnect + re-attach; clears stale telemetry | On re-connect, `onConnected` automatically sends `TUNE,...` so live PID gains are restored before next trial. |
| **Pixel 4 screen lock / app backgrounded (`onPause`)** | Receives `"STOP\n"` (or disarms via `250 ms` deadman) | Calls `safetyGate.setHostActive(false)`, unregisters IMU, clears `latestImu`, sends `"STOP\n"` | Port `:8090` stays reachable for `/status`, but **`/heartbeat` cannot arm** until `MainActivity.onResume()` restores fresh IMU sensors. |

---

## 4. Boundary 1 Contract: Operator / CLI $\leftrightarrow$ Pixel 4 (`http://<pixel4-ip>:8090`)

### 4.1 Transport & Security Scope
* **Server:** Embedded `NanoHTTPD` bound to `0.0.0.0:8090` inside `MainActivity` (`SOCKET_READ_TIMEOUT = 5000 ms`).
* **Content Types:** `application/json`, `text/csv; charset=utf-8`, or `text/html; charset=utf-8`.
* **Authentication:** None — designed strictly for a trusted residential Wi-Fi LAN.

### 4.2 HTTP Endpoints

| Method & Path | Query Params | Success (`200 OK`) | Error Codes | State Transition & Side Effects |
| :--- | :--- | :--- | :--- | :--- |
| `GET /` | — | `text/html` Deadman UI | — | Serves pointer-captured Hold-to-Arm + E-Stop web UI. |
| `GET /status` | — | `StatusResponse` JSON | — | Read-only snapshot of arming, IMU, Pico telemetry, tune & blackbox stats. |
| `GET /flight.csv` | — | `text/csv` (header + $\le 2000$ rows) | — | Read-only dump of the 50 Hz `FlightBlackbox` ring buffer (`~40 s`). |
| `POST /flight/clear` | — | `StatusResponse` JSON | — | Clears `FlightBlackbox` ring buffer (used by `scooter_cli.py trial` at trial start). |
| `POST /heartbeat` | — | `StatusResponse` JSON | — | Renews `1.5 s` Deadman window (up to `10.0 s` trial cap) **iff** `hostActive && !estopLatched`. *(Note: inspect `armed` in response—will be `false` if USB unplugged, IMU stale, crashed, paused, or 10 s budget spent!)* |
| `POST /release` | — | `StatusResponse` JSON | — | Clears `SafetyGate` heartbeat/trial timers and calls `usbBridge.sendEmergencyStop()` (`"STOP\n"`). |
| `POST /estop` | — | `StatusResponse` JSON | — | Latches `estopLatched = true` and sends `"STOP\n"`. Blocks all `/heartbeat` arming until `/reset_estop`. |
| `POST /reset_estop` | — | `StatusResponse` JSON | — | Clears `estopLatched = false` (remains disarmed until a subsequent `/heartbeat`). |
| `POST /tune` | `kp`, `ki`, `kd`, `target`\|`target_deg`, `min_pwm` *(all optional)* | `StatusResponse` JSON | `400 Bad Request` | Rejects unknown/duplicate keys (`400`), merges supplied params over `tuneSettings`, validates bounds, and conflates onto single-lane USB `TUNE` TX. |
| *Any other method/path* | — | — | `404 Not Found` | Returns `{"error":"Unknown endpoint: <METHOD> <PATH>"}`. |

### 4.3 JSON Schemas

All JSON responses serialize default values explicitly (`Json { encodeDefaults = true }`), so keys are **never omitted** when `0.0` or `false`.

#### `StatusResponse` (`200 OK` on `/status`, `/heartbeat`, `/release`, `/estop`, `/reset_estop`, `/tune`, `/flight/clear`)
```json
{
  "armed": false,
  "estop": false,
  "remaining_s": 0.0,
  "usb": true,
  "pitch": 0.12,
  "phone_pitch": 0.15,
  "left_pwm": 0.0,
  "right_pwm": 0.0,
  "crashed": false,
  "tune": {
    "kp": 10.0,
    "ki": 0.0,
    "kd": 0.5,
    "target_deg": 0.0,
    "min_pwm": 18.0
  },
  "blackbox": {
    "samples": 240,
    "armed_samples": 150,
    "max_abs_pitch": 6.4,
    "rms_pitch": 2.15,
    "motor_sat_pct": 0.0,
    "crashes": 0,
    "max_imu_errors": 0
  }
}
```
* **Effective `armed` Invariant:** `StatusResponse.armed` (and `remaining_s > 0`) is `true` **iff all 6 conditions hold simultaneously**:
  1. `usbConnected == true` (Pico W CDC link is open; prevents phantom `0.00° RMS` trials when unplugged)
  2. `SafetyGate.hostActive == true` (`MainActivity` is in foreground / resumed)
  3. `SafetyGate.estopLatched == false`
  4. Last `POST /heartbeat` was $\le 1,500\text{ ms}$ ago
  5. Current continuous hold duration is $\le 10,000\text{ ms}$
  6. `ImuSample.isFresh(now, 50 ms) == true` **AND** `telemetry.crashed == false`
* **`POST /tune` Query Validation:** Accepts either **`target`** or **`target_deg`** (matching the JSON schema key `"target_deg"`; passing both with conflicting values returns `400`). Unknown query keys (e.g., `?min-pwm=20`), duplicate keys, non-finite numbers, or out-of-bounds values (`kp, ki, kd >= 0`, `|target| <= 20`, `min_pwm in 0..95`) return HTTP `400` instead of silently succeeding.

#### `GET /flight.csv` Schema (`50 Hz`, max `2,000` data rows)
```csv
t_ms,armed,pico_pitch,phone_pitch,pitch_rate,yaw_rate,left_pwm,right_pwm,crashed,imu_errors
184520,1,2.35,2.40,-12.40,0.50,24.5,24.5,0,0
```
* `t_ms`: Android `SystemClock.elapsedRealtime()` (`ms`).
* `BlackboxSummary` rules: `armed_samples`, `rms_pitch`, and `motor_sat_pct` (`|left_pwm| >= 98.0 || |right_pwm| >= 98.0`) are computed over rows where **`armed == 1 && crashed == 0`** so post-crash tumble frames do not skew balance quality metrics. `max_abs_pitch`, `crashes`, and `max_imu_errors` span all buffered rows.

### 4.4 Client Safety Rules (Browser UI & `tools/scooter_cli.py`)
* **Browser UI (`DeadmanHttpServer.HTML_UI`):**
  * Uses Pointer Events + `setPointerCapture` + `AbortController` so at most **one** `/heartbeat` request is in flight at a time (`300 ms` interval).
  * On release (`pointerup`, `pointercancel`, `pointerleave`, `window.blur`, `document.hidden`, E-Stop click, or `/heartbeat` returning `armed: false`), aborts any in-flight `/heartbeat` and chains `POST /release` inside `Promise.finally` (guarded by `if (!holding)`) so a late `/heartbeat` can **never** overtake `/release` and re-arm the scooter.
* **Python CLI (`tools/scooter_cli.py`):**
  * Validates `1 <= port <= 65535`, non-empty `host`, and **`isfinite(duration) and duration > 0.0`** *before* making any network call, then clamps `duration` to `[0.2, 10.0] s`.
  * `cmd_trial` clears `/flight/clear`, sends `POST /heartbeat` every `250 ms` (`3.0 s` socket timeout), breaks immediately if `estop`, `crashed`, or `not armed`, and **always** sends `POST /release` inside `finally:` even on `CliError` or `KeyboardInterrupt`.

---

## 5. Boundary 3 Contract: Pico W $\rightarrow$ DRV8833 H-Bridge & Power Stage

### 5.1 Pin & Signal Mapping

| Pico W Pin | DRV8833 Pin | Signal Type | Active / Safe State |
| :--- | :--- | :--- | :--- |
| `GP10` | `EEP` / `nSLEEP` | Digital GPIO Output | `HIGH (3.3 V)` = H-bridges enabled; **`LOW (0 V)` = High-Z sleep (boot & fault default)** |
| `GP6` | `AIN1` | `20 kHz` PWM (Slice 3A) | Left motor **Forward** duty when `left_pwm > +0.05%` (else `0`) |
| `GP7` | `AIN2` | `20 kHz` PWM (Slice 3B) | Left motor **Reverse** duty when `left_pwm < -0.05%` (else `0`) |
| `GP8` | `BIN1` | `20 kHz` PWM (Slice 4A) | Right motor **Forward** duty when `right_pwm > +0.05%` (else `0`) |
| `GP9` | `BIN2` | `20 kHz` PWM (Slice 4B) | Right motor **Reverse** duty when `right_pwm < -0.05%` (else `0`) |
| `GND` | `GND` | Common Ground | Shared reference across Pico W, DRV8833, and 6× NiMH battery pack (`7.2 V` nominal / `8.4 V` full; **max `10.8 V` DRV8833 ceiling**) |

### 5.2 Stiction Deadband Transfer Function (`BalanceCore::apply_deadband`)
Given raw PID output $u \in \mathbb{R}$ and `min_power_visible` $m \in [0, 95]$:

$$\text{pwm}(u, m) = \begin{cases} u & \text{if } m \le 0 \\ 0 & \text{if } m > 0 \text{ and } |u| < 0.5 \\ \operatorname{sgn}(u) \cdot \min\!\Big(100,\; m + |u|\cdot\big(1 - \frac{m}{100}\big)\Big) & \text{if } m > 0 \text{ and } |u| \ge 0.5 \end{cases}$$

The `|u| < 0.5` (`±0.05°` at `Kp = 10.0`) zero-output deadzone prevents `±0.01°` USB wire quantization noise (`%.2f`) from chattering the H-bridges between `-18.1%` and `+18.1%` at 100 Hz.

---

## 6. Configuration Lifecycle & Persistence Truth Table

Round-1 MVP intentionally stores **no PID config on non-volatile flash/disk** so an unstable experimental tune can never persist across full restarts and cause an immediate boot thrash:

| Parameter / State | Authoritative Owner | Survives Trial `/release`? | Survives Android `onPause`? | Survives USB Unplug / Pico Reboot? | Survives Android App Restart? |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`TuneSettings`** (`kp, ki, kd, target_deg, min_pwm`) | Pixel 4 `MainActivity.tuneSettings` (mirrored to Pico via `TUNE`) | **Yes** | **Yes** | **Yes** (`onConnected` re-sends `TUNE` to Pico) | **No** $\rightarrow$ reverts to baseline (`10.0, 0.0, 0.5, 0.0°, 18.0%`) |
| **`SafetyGate.estopLatched`** | Pixel 4 `SafetyGate` | **Yes** (until `/reset_estop`) | **Yes** | **Yes** | **No** $\rightarrow$ resets to `false` (disarmed) |
| **`BalanceCore.latched_crash_`** | Pico W `BalanceCore` | **Only cleared when `!armed` & `\|pitch\| <= 25°`** | Cleared if upright on resume | **No** (Pico reboot clears) | Preserved on Pico if USB stayed powered |
| **`FlightBlackbox` (`2,000` rows)** | Pixel 4 RAM ring buffer | **Yes** (until `/flight/clear` or next `cli trial`) | **Yes** | **Yes** | **No** $\rightarrow$ cleared |

---

## 7. Appendix: Reserved Round-2 Protocol Extensions (`NEXT ROUND`)

The following tokens and endpoints exist inside `NEXT ROUND` comments across `pico/`, `android/`, and `tools/scooter_cli.py`. In Round-1 MVP they are **disabled** and return `ParseResult::kUnknownCommand` (USB) or `HTTP 404` (Wi-Fi); do not reuse their names for incompatible purposes:

* **USB Host $\rightarrow$ Pico:** `PING`, `DIAG`, `SELFTEST`, `SIM,<0|1>`, `MAP,<inv_pitch>,<swap_xy>,<inv_l>,<inv_r>,<swap_lr>`
* **USB Pico $\rightarrow$ Host:** `DIAG,<imu_ready>,<who_am_i_hex>,<accel_g>,<drv_fault>,...` (2 Hz hardware diagnostics)
* **HTTP `:8090`:** `GET /diag`, `POST /drive?v=&t=`, `POST /map`, `POST /sim?enable=`, `POST /selftest?confirm=1`
* **Pico GPIO:** `GP4` (I2C0 SDA $\rightarrow$ MPU-6050 `0x68`), `GP5` (I2C0 SCL), `GP11` (DRV8833 `FLT`/`nFAULT` active-LOW input)
