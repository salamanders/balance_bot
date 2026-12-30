package info.benjaminhill.balancescooter.usb

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.util.Log
import androidx.core.content.ContextCompat
import androidx.core.content.IntentCompat
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import info.benjaminhill.balancescooter.protocol.Degrees
import info.benjaminhill.balancescooter.protocol.GyroRates
import info.benjaminhill.balancescooter.protocol.PicoProtocol
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.PwmPercent
import info.benjaminhill.balancescooter.protocol.TuneSettings
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.IOException
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference

/**
 * Low-latency (~1-2 ms) USB CDC serial link from Pixel 4 to Raspberry Pi Pico W.
 */
class PicoUsbBridge(
    private val context: Context,
    private val scope: CoroutineScope,
    private val onConnected: (PicoUsbBridge) -> Unit = {},
) : AutoCloseable {
    private data class QueuedTx(
        val epoch: Long,
        val line: String,
    )

    private val usbManager = context.getSystemService(Context.USB_SERVICE) as UsbManager
    private val lifecycleLock = Any()
    private val writeLock = Any()
    private val controlDispatcher = Dispatchers.IO.limitedParallelism(1)

    @Volatile private var port: UsbSerialPort? = null
    private var ioManager: SerialInputOutputManager? = null
    private var writerJob: Job? = null
    private var receiverRegistered = false

    @Volatile private var permissionRequestPending = false

    // Conflated 1-slot buffer: always sends the freshest 100 Hz IMU sample instead of queueing stale tilt
    private val txChannel = Channel<QueuedTx>(Channel.CONFLATED)
    private val pendingTuneLine = AtomicReference<String?>(null)
    private val stopPending = AtomicBoolean(false)
    private val stopEpoch = AtomicLong(0L)

    val connected: StateFlow<Boolean>
        field = MutableStateFlow(false)

    val statusText: StateFlow<String>
        field = MutableStateFlow("Tap Connect USB")

    val telemetry: StateFlow<PicoTelemetry>
        field = MutableStateFlow(PicoTelemetry())

    /* NEXT ROUND (1.m / 2.f): Live hardware diagnostics stream from Pico W
    val diagnostics: StateFlow<PicoDiagnostics>
        field = MutableStateFlow(PicoDiagnostics())
    */

    private val usbReceiver =
        object : BroadcastReceiver() {
            override fun onReceive(
                ctx: Context,
                intent: Intent,
            ) {
                when (intent.action) {
                    ACTION_USB_PERMISSION -> {
                        permissionRequestPending = false
                        val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                        statusText.value = if (granted) tryConnect() else "USB permission denied"
                    }

                    UsbManager.ACTION_USB_DEVICE_ATTACHED -> {
                        tryConnect()
                    }

                    UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                        val detached =
                            IntentCompat.getParcelableExtra(intent, UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                        val activeDevice = port?.driver?.device
                        if (activeDevice == null || detached == null || detached.deviceId == activeDevice.deviceId) {
                            disconnect()
                            statusText.value = "Pico USB unplugged"
                        }
                    }
                }
            }
        }

    init {
        registerUsbReceiver()
    }

    private fun registerUsbReceiver() {
        if (receiverRegistered) return
        val filter =
            IntentFilter().apply {
                addAction(ACTION_USB_PERMISSION)
                addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
                addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
            }
        ContextCompat.registerReceiver(
            context,
            usbReceiver,
            filter,
            ContextCompat.RECEIVER_NOT_EXPORTED,
        )
        receiverRegistered = true
    }

    fun tryConnect(): String =
        synchronized(lifecycleLock) {
            if (port != null) return@synchronized "Connected to Pico W"
            val drivers = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
            if (drivers.isEmpty()) {
                permissionRequestPending = false
                statusText.value = "No USB serial device found"
                return@synchronized statusText.value
            }

            val driver = drivers.firstOrNull { it.device.vendorId == PICO_VENDOR_ID } ?: drivers.first()
            val device = driver.device
            if (!usbManager.hasPermission(device)) {
                if (!permissionRequestPending) {
                    permissionRequestPending = true
                    val pi =
                        PendingIntent.getBroadcast(
                            context,
                            0,
                            Intent(ACTION_USB_PERMISSION).setPackage(context.packageName),
                            PendingIntent.FLAG_MUTABLE,
                        )
                    usbManager.requestPermission(device, pi)
                }
                statusText.value = "Approve USB popup..."
                return@synchronized statusText.value
            }
            permissionRequestPending = false

            val connection =
                usbManager.openDevice(device) ?: run {
                    statusText.value = "Failed to open USB device"
                    return@synchronized statusText.value
                }
            val serialPort =
                driver.ports.firstOrNull() ?: run {
                    connection.close()
                    statusText.value = "No CDC serial port exposed"
                    return@synchronized statusText.value
                }
            try {
                serialPort.open(connection)
                port = serialPort
                serialPort.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                serialPort.dtr = true
                serialPort.rts = true
                connected.value = true
                startIoLoops(serialPort)
                onConnected(this)
                statusText.value = "Connected to Pico W"
                statusText.value
            } catch (e: IOException) {
                Log.w(TAG, "USB open failed", e)
                if (port == null) {
                    connection.close()
                }
                disconnect()
                statusText.value = "USB open error: ${e.message}"
                statusText.value
            }
        }

    fun sendCommand(
        velocity: Float,
        turnRate: Float,
        armed: Boolean,
        phonePitchDeg: Degrees?,
        phoneRates: GyroRates? = null,
    ) {
        if (stopPending.get()) return
        val epoch = stopEpoch.get()
        txChannel.trySend(
            QueuedTx(
                epoch = epoch,
                line =
                    PicoProtocol.formatCommand(
                        velocity = velocity,
                        turnRate = turnRate,
                        armed = armed,
                        phonePitchDeg = phonePitchDeg,
                        phoneRates = phoneRates,
                    ),
            ),
        )
    }

    fun sendTune(tune: TuneSettings) {
        pendingTuneLine.set(
            PicoProtocol.formatTune(
                tune.kp,
                tune.ki,
                tune.kd,
                Degrees(tune.targetDeg),
                PwmPercent(tune.minPwm),
            ),
        )
        scope.launch(controlDispatcher) {
            val latest = pendingTuneLine.getAndSet(null) ?: return@launch
            writeSync(latest)
        }
    }

    /* NEXT ROUND (1.j, 1.k, 1.l, 1.m): MAP, SIM, SELFTEST, and DIAG USB commands (dispatch via controlDispatcher)
    fun sendMapping(map: MapSettings) { scope.launch(controlDispatcher) { writeSync(PicoProtocol.formatMap(map)) } }
    fun sendSimMode(enabled: Boolean) { scope.launch(controlDispatcher) { writeSync(PicoProtocol.formatSim(enabled)) } }
    fun sendSelfTest() { scope.launch(controlDispatcher) { writeSync("SELFTEST\n") } }
    fun requestDiagnostics() { scope.launch(controlDispatcher) { writeSync("DIAG\n") } }
    */

    fun sendEmergencyStop() {
        val myEpoch = stopEpoch.incrementAndGet()
        stopPending.set(true)
        drainTxChannel()
        scope.launch(Dispatchers.IO) {
            try {
                writeSync("STOP\n")
            } finally {
                if (stopEpoch.get() == myEpoch) {
                    stopPending.set(false)
                }
            }
        }
    }

    private fun drainTxChannel() {
        txChannel.tryReceive()
    }

    private fun writeSync(
        text: String,
        requiredEpoch: Long? = null,
    ) {
        val activePort = port ?: return
        var failedPort: UsbSerialPort? = null
        synchronized(writeLock) {
            if (port !== activePort) return
            if (requiredEpoch != null && (stopPending.get() || requiredEpoch != stopEpoch.get())) {
                return
            }
            try {
                activePort.write(text.toByteArray(Charsets.US_ASCII), 40)
            } catch (e: IOException) {
                Log.w(TAG, "USB write dropped; closing link", e)
                failedPort = activePort
            }
        }
        if (failedPort != null) {
            disconnect(expectedPort = failedPort)
        }
    }

    private fun startIoLoops(activePort: UsbSerialPort) {
        // Keep 100 Hz TX on a dedicated DROP_OLDEST channel so blocking USB IN reads never add jitter
        writerJob?.cancel()
        writerJob =
            scope.launch(Dispatchers.IO) {
                for (item in txChannel) {
                    if (!isActive || port !== activePort) break
                    writeSync(item.line, requiredEpoch = item.epoch)
                }
            }

        // Event-driven USB IN reads via library SerialInputOutputManager + bounded RX line buffer
        ioManager?.stop()
        val rxBuffer = StringBuilder()
        val listener =
            object : SerialInputOutputManager.Listener {
                override fun onNewData(data: ByteArray) {
                    if (data.isEmpty() || port !== activePort) return
                    rxBuffer.append(String(data, Charsets.US_ASCII))
                    if (rxBuffer.length > MAX_RX_LINE_CHARS && rxBuffer.indexOf('\n') < 0) {
                        rxBuffer.clear()
                        return
                    }
                    var nl = rxBuffer.indexOf('\n')
                    while (nl >= 0) {
                        val line = rxBuffer.substring(0, nl).trim()
                        rxBuffer.delete(0, nl + 1)
                        if (line.startsWith("TEL,")) {
                            PicoProtocol.parseTelemetry(line)?.let { telemetry.value = it }
                        }
                    /* NEXT ROUND (1.m):
                    else if (line.startsWith("DIAG,")) {
                        PicoProtocol.parseDiagnostics(line)?.let { diagnostics.value = it }
                    }
                    */
                        nl = rxBuffer.indexOf('\n')
                    }
                    if (rxBuffer.length > MAX_RX_LINE_CHARS) {
                        rxBuffer.clear()
                    }
                }

                override fun onRunError(e: Exception) {
                    if (port !== activePort) return
                    Log.w(TAG, "USB serial RX stopped", e)
                    disconnect(expectedPort = activePort)
                }
            }
        ioManager = SerialInputOutputManager(activePort, listener).also { it.start() }
    }

    fun disconnect(expectedPort: UsbSerialPort? = null) {
        synchronized(lifecycleLock) {
            if (expectedPort != null && port !== expectedPort) return
            stopEpoch.incrementAndGet()
            writerJob?.cancel()
            writerJob = null
            drainTxChannel()
            pendingTuneLine.set(null)
            stopPending.set(false)
            if (expectedPort == null) {
                permissionRequestPending = false
            }
            ioManager?.let { mgr ->
                mgr.listener = null
                mgr.stop()
            }
            ioManager = null
            synchronized(writeLock) {
                val closingPort = port
                port = null
                if (closingPort != null) {
                    try {
                        closingPort.write("STOP\n".toByteArray(Charsets.US_ASCII), 25)
                    } catch (_: IOException) {
                    }
                    try {
                        closingPort.close()
                    } catch (_: IOException) {
                    }
                }
            }
            connected.value = false
            telemetry.value = PicoTelemetry()
        }
    }

    override fun close() {
        disconnect()
        synchronized(lifecycleLock) {
            if (receiverRegistered) {
                try {
                    context.unregisterReceiver(usbReceiver)
                } catch (_: IllegalArgumentException) {
                }
                receiverRegistered = false
            }
        }
    }

    companion object {
        private const val TAG = "PicoUsbBridge"
        private const val PICO_VENDOR_ID = 0x2E8A // Raspberry Pi
        private const val MAX_RX_LINE_CHARS = 512
        const val ACTION_USB_PERMISSION = "info.benjaminhill.balancescooter.USB_PERMISSION"
    }
}
