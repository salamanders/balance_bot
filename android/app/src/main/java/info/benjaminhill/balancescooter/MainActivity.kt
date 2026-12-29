package info.benjaminhill.balancescooter

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.net.wifi.WifiManager
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.os.Process
import android.os.SystemClock
import android.util.Log
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.lifecycle.lifecycleScope
import fi.iki.elonen.NanoHTTPD
import info.benjaminhill.balancescooter.protocol.PhoneImuMath
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import info.benjaminhill.balancescooter.safety.DeadmanHttpServer
import info.benjaminhill.balancescooter.safety.FlightBlackbox
import info.benjaminhill.balancescooter.safety.ScooterSnapshot
import info.benjaminhill.balancescooter.usb.PicoUsbBridge
import java.io.IOException
import java.util.Locale
import kotlin.time.Duration.Companion.milliseconds
import kotlin.time.Duration.Companion.seconds
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

class MainActivity : ComponentActivity(), SensorEventListener {
    private val safetyGate = SafetyGate(deadmanTimeout = 1.5.seconds, maxTrialDuration = 10.seconds)
    private val blackbox = FlightBlackbox(capacity = 2000)

    private lateinit var usbBridge: PicoUsbBridge
    private var deadmanServer: DeadmanHttpServer? = null
    private lateinit var sensorManager: SensorManager
    private var imuThread: HandlerThread? = null
    private var imuHandler: Handler? = null

    @Volatile private var tuneSettings = TuneSettings()

    /* NEXT ROUND (2.g, 2.h, 3.a-3.c): Vision / ARCore / YOLOE / HazardGrid & remote drive fields
    private val hazardGrid = HazardGrid()
    private lateinit var hazardDetector: YoloeHazardDetector
    private lateinit var arCoreHelper: ArCoreSessionHelper
    @Volatile private var requestedVel = 0f
    @Volatile private var requestedTurn = 0f
    @Volatile private var mapSettings = MapSettings()
    private var arEnabledUi by mutableStateOf(false)
    */

    // 100 Hz volatile Pixel 4 IMU state updated on dedicated PixelImuThread (off UI thread!)
    @Volatile private var latestPhonePitchDeg = 0f
    @Volatile private var latestPhonePitchRateDps = 0f
    @Volatile private var latestPhoneYawRateDps = 0f
    private val rotMatrixBuf = FloatArray(9)

    private var phonePitchUi by mutableFloatStateOf(0f)
    private var armedUi by mutableStateOf(false)
    private var remainingSecUi by mutableFloatStateOf(0f)

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        usbBridge = PicoUsbBridge(this, lifecycleScope)
        sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager
        imuThread = HandlerThread("PixelImuThread", Process.THREAD_PRIORITY_URGENT_DISPLAY).also {
            it.start()
            imuHandler = Handler(it.looper)
        }

        deadmanServer = DeadmanHttpServer(
            port = 8090,
            safetyGate = safetyGate,
            blackbox = blackbox,
            snapshotProvider = {
                ScooterSnapshot(
                    usbConnected = usbBridge.connected.value,
                    phonePitchDeg = latestPhonePitchDeg,
                    tune = tuneSettings,
                    telemetry = usbBridge.telemetry.value,
                )
            },
            onTuneRequest = { updated ->
                tuneSettings = updated
                usbBridge.sendTune(updated)
            },
            onImmediateStop = { usbBridge.sendEmergencyStop() },
        ).also { server ->
            try {
                server.start(NanoHTTPD.SOCKET_READ_TIMEOUT, false)
            } catch (e: IOException) {
                Log.e("MainActivity", "Failed to bind Deadman HTTP server on :8090", e)
            }
        }

        // 100 Hz low-jitter background command + Phone-IMU stream to Pico W
        lifecycleScope.launch(Dispatchers.Default) {
            var tick = 0
            while (isActive) {
                val now = SystemClock.elapsedRealtime()
                val armed = safetyGate.isArmed(now)
                val pitch = latestPhonePitchDeg
                val pitchRate = latestPhonePitchRateDps
                val yawRate = latestPhoneYawRateDps

                /* NEXT ROUND (3.c & 4.b.4): Filter requestedVel/requestedTurn through HazardGrid
                val advice = hazardGrid.filterDrive(...)
                */
                usbBridge.sendCommand(
                    velocity = 0f,
                    turnRate = 0f,
                    armed = armed,
                    phonePitchDeg = pitch,
                    phonePitchRateDps = pitchRate,
                    phoneYawRateDps = yawRate,
                )
                if ((++tick % 2) == 0) {
                    blackbox.record(
                        timestampMs = now,
                        armed = armed,
                        telemetry = usbBridge.telemetry.value,
                        phonePitchDeg = pitch,
                    )
                }
                delay(10.milliseconds)
            }
        }

        // Throttled 25 Hz UI refresh on Main thread
        lifecycleScope.launch {
            while (isActive) {
                val now = SystemClock.elapsedRealtime()
                armedUi = safetyGate.isArmed(now)
                remainingSecUi = safetyGate.remainingBudgetSec(now)
                phonePitchUi = latestPhonePitchDeg
                delay(40.milliseconds)
            }
        }

        val deadmanUrl = "http://${resolveWifiIp()}:8090"
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                val connected by usbBridge.connected.collectAsState()
                val usbStatus by usbBridge.statusText.collectAsState()
                val telemetry by usbBridge.telemetry.collectAsState()
                Surface(modifier = Modifier.fillMaxSize()) {
                    ScooterDashboard(
                        deadmanUrl = deadmanUrl,
                        usbConnected = connected,
                        usbStatus = usbStatus,
                        armed = armedUi,
                        remainingSec = remainingSecUi,
                        phonePitchDeg = phonePitchUi,
                        telemetry = telemetry,
                        onConnectUsb = { usbBridge.tryConnect() },
                        onEstop = {
                            safetyGate.triggerEstop()
                            usbBridge.sendEmergencyStop()
                        },
                        onResetEstop = { safetyGate.resetEstop() },
                    )
                }
            }
        }
    }

    override fun onResume() {
        super.onResume()
        val handler = imuHandler
        sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)?.let {
            sensorManager.registerListener(this, it, 10_000, handler)
        }
        sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)?.let {
            sensorManager.registerListener(this, it, 10_000, handler)
        }
        usbBridge.tryConnect()
    }

    override fun onPause() {
        safetyGate.release()
        usbBridge.sendEmergencyStop()
        sensorManager.unregisterListener(this)
        super.onPause()
    }

    override fun onDestroy() {
        deadmanServer?.close()
        usbBridge.close()
        imuThread?.quitSafely()
        imuThread = null
        imuHandler = null
        super.onDestroy()
    }

    override fun onSensorChanged(event: SensorEvent) {
        when (event.sensor.type) {
            Sensor.TYPE_GAME_ROTATION_VECTOR -> {
                SensorManager.getRotationMatrixFromVector(rotMatrixBuf, event.values)
                latestPhonePitchDeg = PhoneImuMath.uprightPitchDegFromRotationMatrix(rotMatrixBuf)
            }
            Sensor.TYPE_GYROSCOPE -> {
                val (pRate, yRate) = PhoneImuMath.uprightRatesDpsFromGyro(event.values[0], event.values[1])
                latestPhonePitchRateDps = pRate
                latestPhoneYawRateDps = yRate
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    @Suppress("DEPRECATION")
    private fun resolveWifiIp(): String {
        val wm = applicationContext.getSystemService(Context.WIFI_SERVICE) as? WifiManager
        val ip = wm?.connectionInfo?.ipAddress ?: 0
        return if (ip == 0) "pixel4.local" else String.format(
            Locale.US,
            "%d.%d.%d.%d",
            ip and 0xff,
            ip shr 8 and 0xff,
            ip shr 16 and 0xff,
            ip shr 24 and 0xff,
        )
    }
}

@Composable
private fun ScooterDashboard(
    deadmanUrl: String,
    usbConnected: Boolean,
    usbStatus: String,
    armed: Boolean,
    remainingSec: Float,
    phonePitchDeg: Float,
    telemetry: PicoTelemetry,
    onConnectUsb: () -> Unit,
    onEstop: () -> Unit,
    onResetEstop: () -> Unit,
) {
    Column(
        modifier = Modifier.fillMaxSize().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Text("Pixel 4 Balance Scooter", style = MaterialTheme.typography.headlineSmall, fontWeight = FontWeight.Bold)
        Text("Deadman & Tune URL: $deadmanUrl")

        Card(modifier = Modifier.fillMaxWidth()) {
            Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("State: ${if (armed) "ARMED (${String.format(Locale.US, "%.1fs", remainingSec)} left)" else "DISARMED"}")
                Text("USB Pico W: ${if (usbConnected) "CONNECTED" else "DISCONNECTED"} ($usbStatus)")
                Text(String.format(Locale.US, "Pitch (Pixel -> Pico): %.2f° -> %.2f°", phonePitchDeg, telemetry.pitchDeg))
                Text(String.format(Locale.US, "Motors L/R: %.1f%% / %.1f%%  |  Crashed: %b", telemetry.leftPwm, telemetry.rightPwm, telemetry.crashed))
                /* NEXT ROUND (2.f): On-screen wiring warning list */
            }
        }

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            Button(onClick = onConnectUsb, modifier = Modifier.weight(1f)) { Text("Connect USB") }
            Button(onClick = onResetEstop, modifier = Modifier.weight(1f)) { Text("Clear E-Stop") }
        }

        /* NEXT ROUND (2.g & 2.h): Sim: ON/OFF and ARCore: ON/OFF toggle buttons */

        Button(
            onClick = onEstop,
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC82333)),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Text("EMERGENCY STOP", color = Color.White, fontWeight = FontWeight.Bold)
        }
    }
}
