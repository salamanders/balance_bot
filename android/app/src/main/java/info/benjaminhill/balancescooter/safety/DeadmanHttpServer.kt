package info.benjaminhill.balancescooter.safety

import android.os.SystemClock
import fi.iki.elonen.NanoHTTPD
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import kotlinx.serialization.encodeToString
import kotlinx.serialization.json.Json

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

@Serializable
data class StatusResponse(
    val armed: Boolean,
    val estop: Boolean,
    @SerialName("remaining_s") val remainingSec: Float,
    val usb: Boolean,
    val pitch: Float,
    @SerialName("phone_pitch") val phonePitch: Float,
    @SerialName("left_pwm") val leftPwm: Float,
    @SerialName("right_pwm") val rightPwm: Float,
    val crashed: Boolean,
    val tune: TuneSettings,
    val blackbox: BlackboxSummary,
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
    port: Int = 8090,
    private val safetyGate: SafetyGate,
    private val blackbox: FlightBlackbox,
    private val snapshotProvider: () -> ScooterSnapshot,
    private val onTuneRequest: (TuneSettings) -> Unit,
    private val onImmediateStop: () -> Unit,
) : NanoHTTPD(port), AutoCloseable {

    override fun serve(session: IHTTPSession): Response {
        val path = session.uri
        val now = SystemClock.elapsedRealtime()

        // Kotlin 2.2/2.5 guard conditions in `when` keep HTTP routing flat and readable
        return when (session.method) {
            Method.GET if path == "/" ->
                newFixedLengthResponse(Response.Status.OK, "text/html; charset=utf-8", HTML_UI)
            Method.GET if path == "/flight.csv" ->
                newFixedLengthResponse(Response.Status.OK, "text/csv; charset=utf-8", blackbox.toCsv())
            Method.POST if path == "/flight/clear" -> {
                blackbox.clear()
                jsonOk(statusJson(now))
            }
            Method.POST if path == "/heartbeat" -> {
                safetyGate.receiveHeartbeat(now)
                jsonOk(statusJson(now))
            }
            Method.POST if path == "/release" -> {
                safetyGate.release()
                onImmediateStop()
                jsonOk(statusJson(now))
            }
            Method.POST if path == "/estop" -> {
                safetyGate.triggerEstop()
                onImmediateStop()
                jsonOk(statusJson(now))
            }
            Method.POST if path == "/reset_estop" -> {
                safetyGate.resetEstop()
                jsonOk(statusJson(now))
            }
            Method.POST if path == "/tune" -> {
                val cur = snapshotProvider().tune
                val updated = TuneSettings(
                    kp = session.floatParam("kp") ?: cur.kp,
                    ki = session.floatParam("ki") ?: cur.ki,
                    kd = session.floatParam("kd") ?: cur.kd,
                    targetDeg = session.floatParam("target") ?: cur.targetDeg,
                    minPwm = session.floatParam("min_pwm") ?: cur.minPwm,
                )
                onTuneRequest(updated)
                jsonOk(statusJson(now))
            }
            /* NEXT ROUND (4.b.4, 4.b.5, 4.b.6): /drive, /diag, /map, /sim, and /selftest endpoints
            Method.GET if path == "/diag" -> jsonOk(diagJson(now))
            Method.POST if path == "/drive" -> {
                val v = session.floatParam("v") ?: 0f
                val t = session.floatParam("t") ?: 0f
                onDriveRequest(v, t)
                jsonOk(statusJson(now))
            }
            Method.POST if path == "/map" -> {
                val updated = MapSettings(
                    invertPitch = session.param("inv_pitch") == "1",
                    swapXy = session.param("swap_xy") == "1",
                    invertLeft = session.param("inv_l") == "1",
                    invertRight = session.param("inv_r") == "1",
                    swapLeftRight = session.param("swap_lr") == "1",
                )
                onMapRequest(updated)
                jsonOk(diagJson(now))
            }
            Method.POST if path == "/sim" -> {
                onSimRequest(session.param("enable") == "1")
                jsonOk(diagJson(now))
            }
            Method.POST if path == "/selftest" -> {
                if (session.param("confirm") == "1") {
                    safetyGate.receiveHeartbeat(now)
                    onSelfTestRequest()
                }
                jsonOk(diagJson(now))
            }
            */
            else -> jsonOk(statusJson(now))
        }
    }

    internal fun buildStatusResponse(nowMs: Long): StatusResponse {
        val snap = snapshotProvider()
        val tel = snap.telemetry
        return StatusResponse(
            armed = safetyGate.isArmed(nowMs),
            estop = safetyGate.estopLatched,
            remainingSec = safetyGate.remainingBudgetSec(nowMs),
            usb = snap.usbConnected,
            pitch = tel.pitchDeg,
            phonePitch = snap.phonePitchDeg,
            leftPwm = tel.leftPwm,
            rightPwm = tel.rightPwm,
            crashed = tel.crashed,
            tune = snap.tune,
            blackbox = blackbox.summarize(),
        )
    }

    private fun statusJson(nowMs: Long): String = encodeStatusJson(buildStatusResponse(nowMs))

    private fun jsonOk(body: String): Response =
        newFixedLengthResponse(Response.Status.OK, "application/json", body)

    private fun IHTTPSession.param(key: String): String? = parameters[key]?.firstOrNull()

    private fun IHTTPSession.floatParam(key: String): Float? = param(key)?.toFloatOrNull()

    override fun close() {
        stop()
    }

    companion object {
        internal val json = Json { encodeDefaults = true }

        internal fun encodeStatusJson(status: StatusResponse): String = json.encodeToString(status)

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
