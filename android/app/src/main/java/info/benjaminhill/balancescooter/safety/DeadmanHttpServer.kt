package info.benjaminhill.balancescooter.safety

import android.os.SystemClock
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
    val tune: TuneSettings,
    val telemetry: PicoTelemetry,
    /* NEXT ROUND (2.f, 3.a-c, 4.b.5-6):
    val arTracking: Boolean,
    val arX: Float,
    val arZ: Float,
    val hazardCells: Int,
    val map: MapSettings,
    val diagnostics: PicoDiagnostics,
    */
)

/**
 * Embedded port-8090 Round-1 MVP Deadman, Live-Tune & Flight-Blackbox HTTP Server on the Pixel 4.
 *
 * Round-1 MVP Endpoints:
 * - `GET  /`             -> Minimal Hold-to-Arm Deadman + E-Stop web UI
 * - `GET  /status`       -> Real-time JSON status (pitch, PWM, armed, PID tune)
 * - `GET  /flight.csv`   -> Last 2,000 telemetry frames (~40s CSV blackbox)
 * - `POST /flight/clear` -> Clear blackbox ring buffer before a trial
 * - `POST /heartbeat`    -> Arm / renew 1.5s Deadman budget (10s max trial duration)
 * - `POST /release`      -> Disarm immediately
 * - `POST /estop`        -> Latch emergency stop
 * - `POST /reset_estop`  -> Clear emergency stop latch
 * - `POST /tune?kp=&ki=&kd=&target=&min_pwm=` -> Live-update Pico PID without reflashing
 */
class DeadmanHttpServer(
    private val port: Int = 8090,
    private val safetyGate: SafetyGate,
    private val blackbox: FlightBlackbox,
    private val snapshotProvider: () -> ScooterSnapshot,
    private val onTuneRequest: (TuneSettings) -> Unit,
    private val onImmediateStop: () -> Unit,
) : AutoCloseable {
    private val running = AtomicBoolean(false)
    private var serverSocket: ServerSocket? = null
    private val pool = Executors.newCachedThreadPool()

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
                    onImmediateStop()
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/estop" -> {
                    safetyGate.triggerEstop()
                    onImmediateStop()
                    "application/json" to statusJson(now)
                }
                method == "POST" && path == "/reset_estop" -> {
                    safetyGate.resetEstop()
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
                    "application/json" to statusJson(now)
                }
                /* NEXT ROUND (4.b.4, 4.b.5, 4.b.6): /drive, /diag, /map, /sim, and /selftest endpoints
                method == "GET" && path == "/diag" -> "application/json" to diagJson(now)
                method == "POST" && path == "/drive" -> {
                    val v = params["v"]?.toFloatOrNull() ?: 0f
                    val t = params["t"]?.toFloatOrNull() ?: 0f
                    onDriveRequest(v, t)
                    "application/json" to statusJson(now)
                method == "POST" && path == "/map" -> {
                    val cur = snapshotProvider().map
                    val updated = MapSettings(
                        invertPitch = params["inv_pitch"] == "1",
                        swapXy = params["swap_xy"] == "1",
                        invertLeft = params["inv_l"] == "1",
                        invertRight = params["inv_r"] == "1",
                        swapLeftRight = params["swap_lr"] == "1",
                    )
                    onMapRequest(updated)
                    "application/json" to diagJson(now)
                }
                method == "POST" && path == "/sim" -> {
                    onSimRequest(params["enable"] == "1")
                    "application/json" to diagJson(now)
                }
                method == "POST" && path == "/selftest" -> {
                    if (params["confirm"] == "1") {
                        safetyGate.receiveHeartbeat(now)
                        onSelfTestRequest()
                    }
                    "application/json" to diagJson(now)
                }
                */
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
        val tune = snap.tune
        val bb = blackbox.summarize()
        return String.format(
            Locale.US,
            """{"armed":%b,"estop":%b,"remaining_s":%.1f,"usb":%b,"pitch":%.2f,"phone_pitch":%.2f,"left_pwm":%.1f,"right_pwm":%.1f,"crashed":%b,"tune":{"kp":%.2f,"ki":%.3f,"kd":%.2f,"target_deg":%.2f,"min_pwm":%.1f},"blackbox":{"samples":%d,"rms_pitch":%.2f,"max_abs_pitch":%.2f}}""",
            safetyGate.isArmed(nowMs),
            safetyGate.estopLatched,
            safetyGate.remainingBudgetSec(nowMs),
            snap.usbConnected,
            tel.pitchDeg,
            snap.phonePitchDeg,
            tel.leftPwm,
            tel.rightPwm,
            tel.crashed,
            tune.kp,
            tune.ki,
            tune.kd,
            tune.targetDeg,
            tune.minPwm,
            bb.totalSamples,
            bb.rmsArmedPitchDeg,
            bb.maxAbsPitchDeg,
        )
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
            <title>Pixel Scooter Deadman</title>
            <style>
              body{font-family:system-ui,sans-serif;background:#111;color:#eee;text-align:center;padding:16px;user-select:none}
              button{font-size:1.3rem;padding:24px 28px;border:none;border-radius:14px;margin:8px;width:92%;max-width:380px}
              #hold{background:#1e7e34;color:#fff} #hold:active{background:#28a745}
              #estop{background:#c82333;color:#fff;font-weight:700}
              pre{background:#1c1c1c;padding:12px;border-radius:8px;max-width:380px;margin:12px auto;text-align:left;overflow-x:auto;font-size:0.85rem}
            </style></head><body>
            <h2>Pixel 4 Scooter Deadman</h2>
            <button id="hold">HOLD TO ARM (10s max trial)</button><br>
            <button id="estop" onclick="fetch('/estop',{method:'POST'})">E-STOP</button>
            <!-- NEXT ROUND (4.a.2 & 4.a.3): Self-Test & Sim Mode buttons
            <button onclick="runSelfTest()">150ms Wiring Self-Test</button>
            <button onclick="toggleSim()">Toggle Pendulum Sim Mode</button>
            -->
            <pre id="st">Loading /status...</pre>
            <script>
              let timer=null;
              const hold=document.getElementById('hold'), st=document.getElementById('st');
              async function refreshStatus(){const r=await fetch('/status');st.textContent=JSON.stringify(await r.json(),null,2);}
              async function beat(){const r=await fetch('/heartbeat',{method:'POST'});st.textContent=JSON.stringify(await r.json(),null,2);}
              function start(e){e.preventDefault();if(!timer){beat();timer=setInterval(beat,300);}}
              function stop(e){if(timer){clearInterval(timer);timer=null;fetch('/release',{method:'POST'});}}
              ['mousedown','touchstart'].forEach(ev=>hold.addEventListener(ev,start));
              ['mouseup','mouseleave','touchend','touchcancel'].forEach(ev=>hold.addEventListener(ev,stop));
              setInterval(()=>{if(!timer)refreshStatus();},600); refreshStatus();
            </script></body></html>
        """.trimIndent()
    }
}
