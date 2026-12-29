package info.benjaminhill.balancescooter.safety

import android.os.SystemClock
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import java.io.BufferedReader
import java.io.InputStreamReader
import java.net.ServerSocket
import java.net.Socket
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Embedded port-8090 Deadman & Remote Drive web server hosted directly on the Pixel 4.
 * Open `http://<pixel4-wifi-ip>:8090` from any laptop/phone in the living room:
 * holding the Deadman button posts `/heartbeat` every 300 ms; letting go or closing the tab
 * disarms the Pico W within 1.5 s (and trials auto-cut off after 10 s).
 */
class DeadmanHttpServer(
    private val port: Int = 8090,
    private val safetyGate: SafetyGate,
    private val telemetryProvider: () -> PicoTelemetry,
    private val onDriveRequest: (Float, Float) -> Unit,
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
            val query = fullPath.substringAfter('?', "")

            val now = SystemClock.elapsedRealtime()
            val (contentType, body) = when {
                method == "GET" && path == "/" -> "text/html; charset=utf-8" to HTML_UI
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
                    val params = parseQuery(query)
                    val v = params["v"]?.toFloatOrNull() ?: 0f
                    val t = params["t"]?.toFloatOrNull() ?: 0f
                    onDriveRequest(v, t)
                    "application/json" to statusJson(now)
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
        val tel = telemetryProvider()
        return String.format(
            Locale.US,
            """{"armed":%b,"estop":%b,"remaining_s":%.1f,"pitch":%.2f,"left_pwm":%.1f,"right_pwm":%.1f,"crashed":%b}""",
            safetyGate.isArmed(nowMs),
            safetyGate.estopLatched,
            safetyGate.remainingBudgetSec(nowMs),
            tel.pitchDeg,
            tel.leftPwm,
            tel.rightPwm,
            tel.crashed,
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
              button{font-size:1.3rem;padding:22px 28px;border:none;border-radius:14px;margin:8px;width:90%;max-width:360px}
              #hold{background:#1e7e34;color:#fff} #hold:active{background:#28a745}
              #estop{background:#c82333;color:#fff;font-weight:700}
              pre{background:#222;padding:12px;border-radius:8px;max-width:360px;margin:12px auto;text-align:left}
            </style></head><body>
            <h2>Pixel 4 Scooter Deadman</h2>
            <button id="hold">HOLD TO ARM (10s max trial)</button><br>
            <button id="estop" onclick="fetch('/estop',{method:'POST'})">E-STOP</button>
            <pre id="st">Disarmed</pre>
            <script>
              let timer=null;
              const hold=document.getElementById('hold'), st=document.getElementById('st');
              async function beat(){const r=await fetch('/heartbeat',{method:'POST'});st.textContent=JSON.stringify(await r.json(),null,2);}
              function start(e){e.preventDefault();if(!timer){beat();timer=setInterval(beat,300);}}
              function stop(e){if(timer){clearInterval(timer);timer=null;fetch('/release',{method:'POST'});}}
              ['mousedown','touchstart'].forEach(ev=>hold.addEventListener(ev,start));
              ['mouseup','mouseleave','touchend','touchcancel'].forEach(ev=>hold.addEventListener(ev,stop));
              setInterval(async()=>{if(!timer){const r=await fetch('/status');st.textContent=JSON.stringify(await r.json(),null,2);}},600);
            </script></body></html>
        """.trimIndent()
    }
}
