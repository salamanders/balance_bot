package info.benjaminhill.balancescooter.safety

import android.os.SystemClock
import info.benjaminhill.balancescooter.protocol.MapSettings
import info.benjaminhill.balancescooter.protocol.PicoDiagnostics
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import java.io.BufferedReader
import java.io.InputStreamReader
import java.net.ServerSocket
import java.net.Socket
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean

data class ScooterSnapshot(
    val usbConnected: Boolean,
    val phonePitchDeg: Float,
    val arTracking: Boolean,
    val arX: Float,
    val arZ: Float,
    val hazardCells: Int,
    val tune: TuneSettings,
    val map: MapSettings,
    val telemetry: PicoTelemetry,
    val diagnostics: PicoDiagnostics,
)

/**
 * Embedded port-8090 Deadman, Live-Tune, Self-Test & Flight-Blackbox HTTP API on the Pixel 4.
 *
 * Human & AI CLI Endpoints:
 * - `GET  /`             -> Hold-to-arm browser UI + 1-tap Wiring Check & Sim Mode
 * - `GET  /status`       -> Fast real-time JSON status
 * - `GET  /diag`         -> Full wiring check, dual-IMU comparison, warnings, and blackbox stats
 * - `GET  /flight.csv`   -> Last 2,000 telemetry frames (~40s CSV blackbox)
 * - `POST /flight/clear` -> Clear blackbox ring buffer before a trial
 * - `POST /heartbeat`    -> Arm / renew 1.5s Deadman budget (10s max trial duration)
 * - `POST /release`      -> Disarm immediately
 * - `POST /estop`        -> Latch emergency stop
 * - `POST /reset_estop`  -> Clear emergency stop latch
 * - `POST /drive?v=&t=`  -> Command velocity [-1..1] and turn rate [-1..1]
 * - `POST /tune?kp=&ki=&kd=&target=&min_pwm=` -> Live-update Pico PID without reflashing
 * - `POST /map?inv_pitch=&swap_xy=&inv_l=&inv_r=&swap_lr=` -> Live-remap axes & motor polarity
 * - `POST /sim?enable=1` -> Toggle Pico onboard pendulum simulation mode (hardware motors stay off)
 * - `POST /selftest?confirm=1` -> Pulse Left then Right wheel 150 ms to verify wiring & polarity
 */
class DeadmanHttpServer(
    private val port: Int = 8090,
    private val safetyGate: SafetyGate,
    private val blackbox: FlightBlackbox,
    private val snapshotProvider: () -> ScooterSnapshot,
    private val onDriveRequest: (Float, Float) -> Unit,
    private val onTuneRequest: (TuneSettings) -> Unit,
    private val onMapRequest: (MapSettings) -> Unit,
    private val onSimRequest: (Boolean) -> Unit,
    private val onSelfTestRequest: () -> Unit,
    private val onImmediateStop: () -> Unit,
) : AutoCloseable {
    private val running = AtomicBoolean(false)
    private var serverSocket: ServerSocket? = null
    private val pool = Executors.newCachedThreadPool()

    val boundPort: Int get() = serverSocket?.localPort ?: port

    fun start() {
        if (!running.compareAndSet(false, true)) return
        val socket = ServerSocket(port)
        serverSocket = socket
        pool.execute {
            while (running.get()) {
                val client = runCatching { socket.accept() }.getOrNull() ?: break
                pool.execute { handleClient(client) }
            }
        }
    }

    private fun handleClient(client: Socket) {
        client.use { sock ->
            sock.soTimeout = 2000
            val reader = BufferedReader(InputStreamReader(sock.getInputStream(), Charsets.UTF_8))
            val requestLine = reader.readLine() ?: return
            val parts = requestLine.split(' ')
            if (parts.size < 2) return
            val method = parts[0]
            val fullPath = parts[1]
            val path = fullPath.substringBefore('?')
            val params = parseQuery(fullPath.substringAfter('?', ""))

            val now = SystemClock.elapsedRealtime()
            val (contentType, body) = when {
                method == "GET" && path == "/" -> "text/html; charset=utf-8" to HTML_UI
                method == "GET" && path == "/flight.csv" -> "text/csv; charset=utf-8" to blackbox.toCsv()
                method == "GET" && path == "/diag" -> "application/json" to diagJson(now)
                method == "POST" && path == "/flight/clear" -> {
                    blackbox.clear()
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/heartbeat" -> {
                    safetyGate.receiveHeartbeat(now)
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/release" -> {
                    safetyGate.release()
                    onDriveRequest(0f, 0f)
                    onImmediateStop()
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/estop" -> {
                    safetyGate.triggerEstop()
                    onDriveRequest(0f, 0f)
                    onImmediateStop()
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/reset_estop" -> {
                    safetyGate.resetEstop()
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/drive" -> {
                    val v = params["v"]?.toFloatOrNull() ?: 0f
                    val t = params["t"]?.toFloatOrNull() ?: 0f
                    onDriveRequest(v, t)
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/tune" -> {
                    val cur = snapshotProvider().tune
                    val updated = TuneSettings(
                        kp = params["kp"]?.toFloatOrNull() ?: cur.kp,
                        ki = params["ki"]?.toFloatOrNull() ?: cur.ki,
                        kd = params["kd"]?.toFloatOrNull() ?: cur.kd,
                        targetDeg = params["target"]?.toFloatOrNull() ?: cur.targetDeg,
                        minPwm = params["min_pwm"]?.toFloatOrNull() ?: cur.minPwm,
                    )
                    onTuneRequest(updated)
                    "application/json" to diagJson(now)
                }
                method == "POST" && path == "/map" -> {
                    val cur = snapshotProvider().map
                    val updated = MapSettings(
                        invertPitch = parseBit(params["inv_pitch"], cur.invertPitch),
                        swapXy = parseBit(params["swap_xy"], cur.swapXy),
                        invertLeft = parseBit(params["inv_l"], cur.invertLeft),
                        invertRight = parseBit(params["inv_r"], cur.invertRight),
                        swapLeftRight = parseBit(params["swap_lr"], cur.swapLeftRight),
                    )
                    onMapRequest(updated)
                    "application/json" to diagJson(now)
                }
                method == "POST" && path == "/sim" -> {
                    val enable = parseBit(params["enable"], false)
                    onSimRequest(enable)
                    "application/json" to diagJson(now)
                }
                method == "POST" && path == "/selftest" -> {
                    if (params["confirm"] == "1") {
                        safetyGate.receiveHeartbeat(now)
                        onSelfTestRequest()
                    }
                    "application/json" to diagJson(now)
                }
                else -> "application/json" to statusJson(now)
            }

            val bytes = body.toByteArray(Charsets.UTF_8)
            val header = "HTTP/1.1 200 OK\r\n" +
                "Content-Type: $contentType\r\n" +
                "Content-Length: ${bytes.size}\r\n" +
                "Connection: close\r\n\r\n"
            val out = sock.getOutputStream()
            out.write(header.toByteArray(Charsets.US_ASCII))
            out.write(bytes)
            out.flush()
        }
    }

    private fun statusJson(nowMs: Long): String {
        val snap = snapshotProvider()
        val tel = snap.telemetry
        return String.format(
            Locale.US,
            """{"armed":%b,"estop":%b,"remaining_s":%.1f,"usb":%b,"imu_source":"%s","pitch":%.2f,"phone_pitch":%.2f,"left_pwm":%.1f,"right_pwm":%.1f,"crashed":%b}""",
            safetyGate.isArmed(nowMs),
            safetyGate.estopLatched,
            safetyGate.remainingBudgetSec(nowMs),
            snap.usbConnected,
            snap.diagnostics.imuSourceLabel,
            tel.pitchDeg,
            snap.phonePitchDeg,
            tel.leftPwm,
            tel.rightPwm,
            tel.crashed,
        )
    }

    private fun diagJson(nowMs: Long): String {
        val s = snapshotProvider()
        val d = s.diagnostics
        val bb = blackbox.summarize()
        val warningsJson = d.humanWarnings(s.usbConnected)
            .joinToString(",") { "\"${it.replace("\"", "\\\"")}\"" }

        return String.format(
            Locale.US,
            """{
              "armed":%b,"estop":%b,"remaining_s":%.1f,"usb_connected":%b,
              "imu":{"source":"%s","mpu_online":%b,"who_am_i":"%s","accel_g":%.2f,"i2c_recoveries":%d,"sign_mismatch":%b,"axis_mismatch":%b,"pico_pitch":%.2f,"phone_pitch":%.2f},
              "motors":{"drv_fault":%b,"self_test_state":%d,"left_moved":%b,"right_moved":%b,"left_yaw_dps":%.1f,"right_yaw_dps":%.1f},
              "sim_mode":%b,
              "arcore":{"tracking":%b,"x":%.3f,"z":%.3f,"hazard_cells":%d},
              "tune":{"kp":%.3f,"ki":%.4f,"kd":%.3f,"target_deg":%.2f,"min_pwm":%.1f},
              "map":{"inv_pitch":%b,"swap_xy":%b,"inv_l":%b,"inv_r":%b,"swap_lr":%b},
              "blackbox":{"samples":%d,"armed_samples":%d,"max_abs_pitch":%.2f,"rms_pitch":%.2f,"motor_sat_pct":%.1f,"crashes":%d,"max_imu_errors":%d},
              "warnings":[%s]
            }""".trimIndent().replace("\n", ""),
            safetyGate.isArmed(nowMs),
            safetyGate.estopLatched,
            safetyGate.remainingBudgetSec(nowMs),
            s.usbConnected,
            d.imuSourceLabel,
            d.imuOnline,
            d.whoAmIHex,
            d.accelMagG,
            d.i2cRecoveries,
            d.imuSignMismatch,
            d.imuAxisMismatch,
            s.telemetry.pitchDeg,
            s.phonePitchDeg,
            d.drvFaultLatched,
            d.selfTestState,
            d.leftMotorMoved,
            d.rightMotorMoved,
            d.leftTestYawDps,
            d.rightTestYawDps,
            d.simMode,
            s.arTracking,
            s.arX,
            s.arZ,
            s.hazardCells,
            s.tune.kp,
            s.tune.ki,
            s.tune.kd,
            s.tune.targetDeg,
            s.tune.minPwm,
            s.map.invertPitch,
            s.map.swapXy,
            s.map.invertLeft,
            s.map.invertRight,
            s.map.swapLeftRight,
            bb.totalSamples,
            bb.armedSamples,
            bb.maxAbsPitchDeg,
            bb.rmsArmedPitchDeg,
            bb.motorSaturationPct,
            bb.crashFrames,
            bb.maxImuErrors,
            warningsJson,
        )
    }

    private fun parseBit(raw: String?, fallback: Boolean): Boolean = when (raw) {
        "1", "true" -> true
        "0", "false" -> false
        else -> fallback
    }

    private fun parseQuery(q: String): Map<String, String> =
        q.split('&').mapNotNull {
            val idx = it.indexOf('=')
            if (idx <= 0) null else it.substring(0, idx) to it.substring(idx + 1)
        }.toMap()

    override fun close() {
        running.set(false)
        runCatching { serverSocket?.close() }
        pool.shutdownNow()
    }

    companion object {
        private val HTML_UI = """
            <!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
            <title>Pixel Scooter Deadman & Diagnostics</title>
            <style>
              body{font-family:system-ui,sans-serif;background:#111;color:#eee;text-align:center;padding:14px;user-select:none}
              button{font-size:1.15rem;padding:16px 20px;border:none;border-radius:12px;margin:6px;width:92%;max-width:380px}
              #hold{background:#1e7e34;color:#fff;font-size:1.3rem;padding:24px} #hold:active{background:#28a745}
              #estop{background:#c82333;color:#fff;font-weight:700}
              .sec{background:#2c3e50;color:#fff}
              pre{background:#1c1c1c;padding:12px;border-radius:8px;max-width:380px;margin:10px auto;text-align:left;overflow-x:auto;font-size:0.82rem}
            </style></head><body>
            <h2>Pixel 4 Scooter Control</h2>
            <button id="hold">HOLD TO ARM (10s max trial)</button><br>
            <button id="estop" onclick="fetch('/estop',{method:'POST'})">E-STOP</button><br>
            <button class="sec" onclick="runSelfTest()">150ms Wiring Self-Test</button><br>
            <button class="sec" onclick="toggleSim()">Toggle Pendulum Sim Mode</button>
            <pre id="st">Loading /diag...</pre>
            <script>
              let timer=null, simOn=false;
              const hold=document.getElementById('hold'), st=document.getElementById('st');
              async function refreshDiag(){const r=await fetch('/diag');const j=await r.json();simOn=j.sim_mode;st.textContent=JSON.stringify(j,null,2);}
              async function beat(){await fetch('/heartbeat',{method:'POST'});}
              function start(e){e.preventDefault();if(!timer){beat();timer=setInterval(beat,300);}}
              function stop(e){if(timer){clearInterval(timer);timer=null;fetch('/release',{method:'POST'});}}
              async function runSelfTest(){beat();const b=setInterval(beat,250);await fetch('/selftest?confirm=1',{method:'POST'});setTimeout(()=>{clearInterval(b);fetch('/release',{method:'POST'});refreshDiag();},900);}
              async function toggleSim(){await fetch('/sim?enable='+(simOn?0:1),{method:'POST'});refreshDiag();}
              ['mousedown','touchstart'].forEach(ev=>hold.addEventListener(ev,start));
              ['mouseup','mouseleave','touchend','touchcancel'].forEach(ev=>hold.addEventListener(ev,stop));
              setInterval(refreshDiag,700); refreshDiag();
            </script></body></html>
        """.trimIndent()
    }
}
