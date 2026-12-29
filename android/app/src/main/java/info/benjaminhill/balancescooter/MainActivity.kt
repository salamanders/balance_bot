package info.benjaminhill.balancescooter

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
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
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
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
import androidx.core.content.ContextCompat
import androidx.lifecycle.lifecycleScope
import info.benjaminhill.balancescooter.protocol.MapSettings
import info.benjaminhill.balancescooter.protocol.PhoneImuMath
import info.benjaminhill.balancescooter.protocol.PicoDiagnostics
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import info.benjaminhill.balancescooter.safety.DeadmanHttpServer
import info.benjaminhill.balancescooter.safety.FlightBlackbox
import info.benjaminhill.balancescooter.safety.ScooterSnapshot
import info.benjaminhill.balancescooter.usb.PicoUsbBridge
import info.benjaminhill.balancescooter.vision.ArCoreSessionHelper
import info.benjaminhill.balancescooter.vision.HazardGrid
import info.benjaminhill.balancescooter.vision.YoloeHazardDetector
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.util.Locale

class MainActivity : ComponentActivity(), SensorEventListener {
    private val safetyGate = SafetyGate(deadmanTimeoutMs = 1500L, maxTrialDurationMs = 10_000L)
    private val hazardGrid = HazardGrid()
    private val blackbox = FlightBlackbox(capacity = 2000)

    private lateinit var usbBridge: PicoUsbBridge
    private lateinit var hazardDetector: YoloeHazardDetector
    private lateinit var arCoreHelper: ArCoreSessionHelper
    private var deadmanServer: DeadmanHttpServer? = null
    private lateinit var sensorManager: SensorManager
    private var imuThread: HandlerThread? = null
    private var imuHandler: Handler? = null

    @Volatile private var requestedVel = 0f
    @Volatile private var requestedTurn = 0f
    @Volatile private var tuneSettings = TuneSettings()
    @Volatile private var mapSettings = MapSettings()

    // High-rate volatile IMU state updated on dedicated PixelImuThread (100 Hz, off UI thread!)
    @Volatile private var latestPhonePitchDeg = 0f
    @Volatile private var latestPhonePitchRateDps = 0f
    @Volatile private var latestPhoneYawRateDps = 0f
    private val rotMatrixBuf = FloatArray(9)

    private var phonePitchUi by mutableFloatStateOf(0f)
    private var armedUi by mutableStateOf(false)
    private var remainingSecUi by mutableFloatStateOf(0f)
    private var arEnabledUi by mutableStateOf(false)

    private val cameraPermissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            if (granted) {
                arEnabledUi = arCoreHelper.tryOpenSession()
            }
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        usbBridge = PicoUsbBridge(this, lifecycleScope)
        hazardDetector = YoloeHazardDetector(this)
        arCoreHelper = ArCoreSessionHelper(this, hazardDetector, hazardGrid)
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
                val now = SystemClock.elapsedRealtime()
                ScooterSnapshot(
                    usbConnected = usbBridge.connected.value,
                    phonePitchDeg = latestPhonePitchDeg,
                    arTracking = arCoreHelper.trackingActive,
                    arX = arCoreHelper.robotX,
                    arZ = arCoreHelper.robotZ,
                    hazardCells = hazardGrid.activeCellCount(now),
                    tune = tuneSettings,
                    map = mapSettings,
                    telemetry = usbBridge.telemetry.value,
                    diagnostics = usbBridge.diagnostics.value,
                )
            },
            onDriveRequest = { v, t ->
                requestedVel = v
                requestedTurn = t
            },
            onTuneRequest = { updated ->
                tuneSettings = updated
                usbBridge.sendTune(updated)
            },
            onMapRequest = { updated ->
                mapSettings = updated
                usbBridge.sendMapping(updated)
            },
            onSimRequest = { enabled -> usbBridge.sendSimMode(enabled) },
            onSelfTestRequest = { usbBridge.sendSelfTest() },
            onImmediateStop = { usbBridge.sendEmergencyStop() },
        ).also { runCatching { it.start() } }

        // 100 Hz low-jitter background command + Phone-IMU stream to Pico W (off Dispatchers.Main!)
        lifecycleScope.launch(Dispatchers.Default) {
            var tick = 0
            while (isActive) {
                val now = SystemClock.elapsedRealtime()
                val armed = safetyGate.isArmed(now)
                val pitch = latestPhonePitchDeg
                val pitchRate = latestPhonePitchRateDps
                val yawRate = latestPhoneYawRateDps

                val advice = hazardGrid.filterDrive(
                    requestedVelocity = if (armed) requestedVel else 0f,
                    requestedTurn = if (armed) requestedTurn else 0f,
                    robotX = arCoreHelper.robotX,
                    robotZ = arCoreHelper.robotZ,
                    robotYawRad = arCoreHelper.robotYawRad,
                    nowMs = now,
                )
                usbBridge.sendCommand(
                    velocity = advice.velocity,
                    turnRate = advice.turnRate,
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
                        arX = arCoreHelper.robotX,
                        arZ = arCoreHelper.robotZ,
                        hazardCells = hazardGrid.activeCellCount(now),
                    )
                }
                delay(10L)
            }
        }

        // Throttled 25 Hz UI & optional ARCore loop on Main thread
        lifecycleScope.launch {
            while (isActive) {
                val now = SystemClock.elapsedRealtime()
                if (arEnabledUi) {
                    arCoreHelper.updateFrame()
                }
                armedUi = safetyGate.isArmed(now)
                remainingSecUi = safetyGate.remainingBudgetSec(now)
                phonePitchUi = latestPhonePitchDeg
                delay(40L)
            }
        }

        val deadmanUrl = "http://${resolveWifiIp()}:8090"
        setContent {
            MaterialTheme(colorScheme = darkColorScheme()) {
                val connected by usbBridge.connected.collectAsState()
                val usbStatus by usbBridge.statusText.collectAsState()
                val telemetry by usbBridge.telemetry.collectAsState()
                val diagnostics by usbBridge.diagnostics.collectAsState()
                Surface(modifier = Modifier.fillMaxSize()) {
                    ScooterDashboard(
                        deadmanUrl = deadmanUrl,
                        usbConnected = connected,
                        usbStatus = usbStatus,
                        yoloeLoaded = hazardDetector.isModelLoaded,
                        arEnabled = arEnabledUi,
                        armed = armedUi,
                        remainingSec = remainingSecUi,
                        phonePitchDeg = phonePitchUi,
                        telemetry = telemetry,
                        diagnostics = diagnostics,
                        onConnectUsb = { usbBridge.tryConnect() },
                        onToggleAr = { toggleArCore() },
                        onToggleSim = { usbBridge.sendSimMode(!diagnostics.simMode) },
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

    private fun toggleArCore() {
        if (arEnabledUi) {
            arCoreHelper.pause()
            arEnabledUi = false
            return
        }
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) ==
            PackageManager.PERMISSION_GRANTED
        ) {
            arEnabledUi = arCoreHelper.tryOpenSession()
        } else {
            cameraPermissionLauncher.launch(Manifest.permission.CAMERA)
        }
    }

    override fun onResume() {
        super.onResume()
        val handler = imuHandler
        // Request 100 Hz (10,000 us) IMU callbacks on dedicated background PixelImuThread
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
        arCoreHelper.pause()
        arEnabledUi = false
        sensorManager.unregisterListener(this)
        super.onPause()
    }

    override fun onDestroy() {
        deadmanServer?.close()
        arCoreHelper.close()
        hazardDetector.close()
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
    yoloeLoaded: Boolean,
    arEnabled: Boolean,
    armed: Boolean,
    remainingSec: Float,
    phonePitchDeg: Float,
    telemetry: PicoTelemetry,
    diagnostics: PicoDiagnostics,
    onConnectUsb: () -> Unit,
    onToggleAr: () -> Unit,
    onToggleSim: () -> Unit,
    onEstop: () -> Unit,
    onResetEstop: () -> Unit,
) {
    val warnings = diagnostics.humanWarnings(usbConnected)
    Column(
        modifier = Modifier.fillMaxSize().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Text("Pixel 4 Balance Scooter", style = MaterialTheme.typography.headlineSmall, fontWeight = FontWeight.Bold)
        Text("Deadman & AI CLI API: $deadmanUrl")

        Card(modifier = Modifier.fillMaxWidth()) {
            Column(modifier = Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("State: ${if (armed) "ARMED (${String.format(Locale.US, "%.1fs", remainingSec)} left)" else "DISARMED"}  |  IMU: ${diagnostics.imuSourceLabel.uppercase(Locale.US)}")
                Text("USB Pico W: ${if (usbConnected) "CONNECTED" else "DISCONNECTED"} ($usbStatus)")
                Text(String.format(Locale.US, "Active Pitch: %.2f°  |  Pixel Pitch: %.2f°", telemetry.pitchDeg, phonePitchDeg))
                Text(String.format(Locale.US, "Motors L/R: %.1f%% / %.1f%%  |  DRV Fault: %b", telemetry.leftPwm, telemetry.rightPwm, diagnostics.drvFaultLatched))
                Text("ARCore SLAM: ${if (arEnabled) "ACTIVE" else "OFF"}  |  YOLOE: ${if (yoloeLoaded) "Loaded" else "No asset yet"}")
                if (warnings.isNotEmpty()) {
                    Text("Check Wiring:", fontWeight = FontWeight.Bold, color = Color(0xFFFFB74D))
                    warnings.forEach { w -> Text("• $w", color = Color(0xFFFFCC80)) }
                }
            }
        }

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            Button(onClick = onConnectUsb, modifier = Modifier.weight(1f)) { Text("Connect USB") }
            Button(onClick = onToggleSim, modifier = Modifier.weight(1f)) {
                Text(if (diagnostics.simMode) "Sim: ON" else "Sim: OFF")
            }
        }

        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            Button(onClick = onToggleAr, modifier = Modifier.weight(1f)) {
                Text(if (arEnabled) "ARCore: ON" else "ARCore: OFF")
            }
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
