package info.benjaminhill.balancescooter

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.net.wifi.WifiManager
import android.os.Bundle
import android.os.SystemClock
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
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.safety.DeadmanHttpServer
import info.benjaminhill.balancescooter.usb.PicoUsbBridge
import info.benjaminhill.balancescooter.vision.HazardGrid
import info.benjaminhill.balancescooter.vision.YoloeHazardDetector
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.util.Locale

class MainActivity : ComponentActivity(), SensorEventListener {
    private val safetyGate = SafetyGate(deadmanTimeoutMs = 1500L, maxTrialDurationMs = 10_000L)
    private val hazardGrid = HazardGrid()

    private lateinit var usbBridge: PicoUsbBridge
    private lateinit var hazardDetector: YoloeHazardDetector
    private var deadmanServer: DeadmanHttpServer? = null
    private lateinit var sensorManager: SensorManager

    @Volatile private var requestedVel = 0f
    @Volatile private var requestedTurn = 0f

    private var phonePitchDeg by mutableFloatStateOf(0f)
    private var usbStatus by mutableStateOf("Tap Connect Pico USB")
    private var armedUi by mutableStateOf(false)
    private var remainingSecUi by mutableFloatStateOf(0f)

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        usbBridge = PicoUsbBridge(this, lifecycleScope)
        hazardDetector = YoloeHazardDetector(this)
        sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager

        deadmanServer = DeadmanHttpServer(
            port = 8090,
            safetyGate = safetyGate,
            telemetryProvider = { usbBridge.telemetry.value },
            onDriveRequest = { v, t ->
                requestedVel = v
                requestedTurn = t
            },
            onImmediateStop = { usbBridge.sendEmergencyStop() },
        ).also { runCatching { it.start() } }

        // 50 Hz USB heartbeat + hazard-filtered command loop to Pico W
        lifecycleScope.launch {
            while (isActive) {
                val now = SystemClock.elapsedRealtime()
                val armed = safetyGate.isArmed(now)
                armedUi = armed
                remainingSecUi = safetyGate.remainingBudgetSec(now)

                val advice = hazardGrid.filterDrive(
                    requestedVelocity = if (armed) requestedVel else 0f,
                    requestedTurn = if (armed) requestedTurn else 0f,
                    robotX = 0f,
                    robotZ = 0f,
                    robotYawRad = 0f,
                    nowMs = now,
                )
                usbBridge.sendCommand(
                    velocity = advice.velocity,
                    turnRate = advice.turnRate,
                    armed = armed,
                    phonePitchDeg = phonePitchDeg,
                )
                delay(20L)
            }
        }

        val deadmanUrl = "http://${resolveWifiIp()}:8090"
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                val connected by usbBridge.connected.collectAsState()
                val telemetry by usbBridge.telemetry.collectAsState()
                Surface(modifier = Modifier.fillMaxSize()) {
                    ScooterDashboard(
                        deadmanUrl = deadmanUrl,
                        usbConnected = connected,
                        usbStatus = usbStatus,
                        yoloeLoaded = hazardDetector.isModelLoaded,
                        armed = armedUi,
                        remainingSec = remainingSecUi,
                        phonePitchDeg = phonePitchDeg,
                        telemetry = telemetry,
                        onConnectUsb = { usbStatus = usbBridge.tryConnect() },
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
        sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }
        usbStatus = usbBridge.tryConnect()
    }

    override fun onPause() {
        // Immediate living-room disarm if app backgrounds or screen locks
        safetyGate.release()
        usbBridge.sendEmergencyStop()
        sensorManager.unregisterListener(this)
        super.onPause()
    }

    override fun onDestroy() {
        deadmanServer?.close()
        hazardDetector.close()
        usbBridge.close()
        super.onDestroy()
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (event.sensor.type == Sensor.TYPE_GAME_ROTATION_VECTOR) {
            val rotMatrix = FloatArray(9)
            val orientation = FloatArray(3)
            SensorManager.getRotationMatrixFromVector(rotMatrix, event.values)
            SensorManager.getOrientation(rotMatrix, orientation)
            // Portrait phone mounted upright: pitch around X axis
            phonePitchDeg = Math.toDegrees(orientation[1].toDouble()).toFloat()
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
    yoloeLoaded: Boolean,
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
        Text("Remote Deadman: $deadmanUrl")

        Card(modifier = Modifier.fillMaxWidth()) {
            Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("State: ${if (armed) "ARMED (${String.format(Locale.US, "%.1fs", remainingSec)} left)" else "DISARMED"}")
                Text("USB Pico W: ${if (usbConnected) "CONNECTED" else "DISCONNECTED"} ($usbStatus)")
                Text(String.format(Locale.US, "Pico Pitch: %.2f°  |  Pixel Pitch: %.2f°", telemetry.pitchDeg, phonePitchDeg))
                Text(String.format(Locale.US, "Motors L/R: %.1f%% / %.1f%%  |  Crashed: %b", telemetry.leftPwm, telemetry.rightPwm, telemetry.crashed))
                Text("YOLOE-11s TFLite: ${if (yoloeLoaded) "Loaded" else "Drop yoloe_11s_hazard_fp16.tflite in assets/"}")
            }
        }

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            Button(onClick = onConnectUsb, modifier = Modifier.weight(1f)) { Text("Connect USB") }
            Button(onClick = onResetEstop, modifier = Modifier.weight(1f)) { Text("Clear E-Stop") }
        }

        Button(
            onClick = onEstop,
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC82333)),
            modifier = Modifier.fillMaxWidth(),
        ) {
            Text("EMERGENCY STOP", color = Color.White, fontWeight = FontWeight.Bold)
        }
    }
}
