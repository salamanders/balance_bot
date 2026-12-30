package info.benjaminhill.balancescooter

import android.content.Context
import android.content.Intent
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.net.ConnectivityManager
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
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.lifecycleScope
import fi.iki.elonen.NanoHTTPD
import info.benjaminhill.balancescooter.protocol.GyroRates
import info.benjaminhill.balancescooter.protocol.ImuSample
import info.benjaminhill.balancescooter.protocol.PhoneImuMath
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import info.benjaminhill.balancescooter.safety.DeadmanHttpServer
import info.benjaminhill.balancescooter.safety.FlightBlackbox
import info.benjaminhill.balancescooter.safety.ScooterSnapshot
import info.benjaminhill.balancescooter.usb.PicoUsbBridge
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.IOException
import java.net.Inet4Address
import java.util.Locale
import kotlin.time.Duration.Companion.milliseconds
import kotlin.time.Duration.Companion.seconds

private data class SafetyUiState(
    val armed: Boolean = false,
    val remainingSec: Float = 0f,
)

class MainActivity :
    ComponentActivity(),
    SensorEventListener {
    private val safetyGate = SafetyGate(deadmanTimeout = 1.5.seconds, maxTrialDuration = 10.seconds)
    private val blackbox = FlightBlackbox(capacity = 2000)

    private lateinit var usbBridge: PicoUsbBridge
    private var deadmanServer: DeadmanHttpServer? = null
    private lateinit var sensorManager: SensorManager
    private var imuThread: HandlerThread? = null
    private var imuHandler: Handler? = null

    private val tuneLock = Any()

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

    // Atomic immutable Pixel 4 IMU snapshot updated on PixelImuThread (prevents torn reads)
    private val latestImu = MutableStateFlow(ImuSample())
    private val safetyUi = MutableStateFlow(SafetyUiState())
    private val deadmanUrlFlow = MutableStateFlow("http://pixel4.local:8090")
    private val rotMatrixBuf = FloatArray(9)

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        usbBridge =
            PicoUsbBridge(this, lifecycleScope) { bridge ->
                synchronized(tuneLock) {
                    bridge.sendTune(tuneSettings)
                }
            }
        sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager
        imuThread =
            HandlerThread("PixelImuThread", Process.THREAD_PRIORITY_URGENT_DISPLAY).also {
                it.start()
                imuHandler = Handler(it.looper)
            }

        deadmanServer =
            DeadmanHttpServer(
                port = 8090,
                safetyGate = safetyGate,
                blackbox = blackbox,
                snapshotProvider = {
                    val imu = latestImu.value
                    ScooterSnapshot(
                        usbConnected = usbBridge.connected.value,
                        phonePitchDeg = imu.pitchDeg.value,
                        tune = tuneSettings,
                        telemetry = usbBridge.telemetry.value,
                        imuFresh = imu.isFresh(SystemClock.elapsedRealtime()),
                    )
                },
                onTuneRequest = { updated ->
                    synchronized(tuneLock) {
                        tuneSettings = updated
                        usbBridge.sendTune(updated)
                    }
                },
                onImmediateStop = { usbBridge.sendEmergencyStop() },
            ).also { server ->
                try {
                    server.start(NanoHTTPD.SOCKET_READ_TIMEOUT, false)
                } catch (e: IOException) {
                    Log.e("MainActivity", "Failed to bind Deadman HTTP server on :8090", e)
                }
            }

        // Fixed-rate 100 Hz deadline loop for USB command + Phone-IMU streaming and 25 Hz UI/50 Hz log updates
        lifecycleScope.launch(Dispatchers.Default) {
            var tick = 0
            var nextTickMs = SystemClock.elapsedRealtime()
            while (isActive) {
                val now = SystemClock.elapsedRealtime()
                val tel = usbBridge.telemetry.value
                if (tel.crashed) {
                    safetyGate.release()
                }
                val imu = latestImu.value
                val imuFresh = imu.isFresh(now)
                val armed = usbBridge.connected.value && imuFresh && !tel.crashed && safetyGate.isArmed(now)

                /* NEXT ROUND (3.c & 4.b.4): Filter requestedVel/requestedTurn through HazardGrid
                val advice = hazardGrid.filterDrive(...)
                */
                usbBridge.sendCommand(
                    velocity = 0f,
                    turnRate = 0f,
                    armed = armed,
                    phonePitchDeg = if (imuFresh) imu.pitchDeg else null,
                    phoneRates = if (imuFresh) GyroRates(imu.pitchRateDps, imu.yawRateDps) else null,
                )
                tick++
                if (tick % 2 == 0) {
                    blackbox.record(
                        timestampMs = now,
                        armed = armed,
                        telemetry = tel,
                        phonePitchDeg = imu.pitchDeg.value,
                    )
                }
                if (tick % 4 == 0) {
                    val remaining = if (armed) safetyGate.remainingBudgetSec(now) else 0f
                    safetyUi.value = SafetyUiState(armed = armed, remainingSec = remaining)
                }
                nextTickMs += 10L
                val waitMs = nextTickMs - SystemClock.elapsedRealtime()
                if (waitMs > 0L) {
                    delay(waitMs.milliseconds)
                } else if (waitMs < -50L) {
                    // Resync after process stall so we never burst queued commands
                    nextTickMs = SystemClock.elapsedRealtime()
                }
            }
        }

        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                val connected by usbBridge.connected.collectAsStateWithLifecycle()
                val usbStatus by usbBridge.statusText.collectAsStateWithLifecycle()
                val telemetry by usbBridge.telemetry.collectAsStateWithLifecycle()
                val imu by latestImu.collectAsStateWithLifecycle()
                val safety by safetyUi.collectAsStateWithLifecycle()
                val deadmanUrl by deadmanUrlFlow.collectAsStateWithLifecycle()
                Surface(modifier = Modifier.fillMaxSize()) {
                    ScooterDashboard(
                        deadmanUrl = deadmanUrl,
                        usbConnected = connected,
                        usbStatus = usbStatus,
                        armed = safety.armed,
                        remainingSec = safety.remainingSec,
                        phonePitchDeg = imu.pitchDeg.value,
                        telemetry = telemetry,
                        onConnectUsb = { usbBridge.tryConnect() },
                        onEstop = {
                            safetyGate.triggerEstop()
                            usbBridge.sendEmergencyStop()
                            safetyUi.value = SafetyUiState()
                        },
                        onResetEstop = {
                            safetyGate.resetEstop()
                            safetyUi.value = SafetyUiState()
                        },
                    )
                }
            }
        }
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        usbBridge.tryConnect()
    }

    override fun onResume() {
        super.onResume()
        safetyGate.setHostActive(true)
        deadmanUrlFlow.value = "http://${resolveWifiIp()}:8090"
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
        safetyGate.setHostActive(false)
        sensorManager.unregisterListener(this)
        latestImu.value = ImuSample()
        usbBridge.sendEmergencyStop()
        safetyUi.value = SafetyUiState()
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
        val now = SystemClock.elapsedRealtime()
        when (event.sensor.type) {
            Sensor.TYPE_GAME_ROTATION_VECTOR -> {
                SensorManager.getRotationMatrixFromVector(rotMatrixBuf, event.values)
                val pitch = PhoneImuMath.uprightPitchDegFromRotationMatrix(rotMatrixBuf)
                latestImu.update { it.copy(pitchDeg = pitch, pitchUpdatedAtMs = now) }
            }

            Sensor.TYPE_GYROSCOPE -> {
                val rates = PhoneImuMath.uprightRatesDpsFromGyro(event.values[0], event.values[1])
                latestImu.update {
                    it.copy(
                        pitchRateDps = rates.pitchRateDps,
                        yawRateDps = rates.yawRateDps,
                        gyroUpdatedAtMs = now,
                    )
                }
            }
        }
    }

    override fun onAccuracyChanged(
        sensor: Sensor?,
        accuracy: Int,
    ) = Unit

    private fun resolveWifiIp(): String {
        val cm = getSystemService(ConnectivityManager::class.java)
        val props = cm?.getLinkProperties(cm.activeNetwork)
        val ipv4 =
            props
                ?.linkAddresses
                ?.map { it.address }
                ?.firstOrNull { it is Inet4Address && !it.isLoopbackAddress }
        return ipv4?.hostAddress ?: "pixel4.local"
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
                Text(
                    String.format(
                        Locale.US,
                        "Motors L/R: %.1f%% / %.1f%%  |  Crashed: %b",
                        telemetry.leftPwm,
                        telemetry.rightPwm,
                        telemetry.crashed,
                    ),
                )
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
