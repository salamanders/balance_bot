package info.benjaminhill.balancescooter.usb

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbManager
import android.os.Build
import android.util.Log
import androidx.core.content.ContextCompat
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import info.benjaminhill.balancescooter.protocol.MapSettings
import info.benjaminhill.balancescooter.protocol.PicoDiagnostics
import info.benjaminhill.balancescooter.protocol.PicoProtocol
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.TuneSettings
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.IOException

/**
 * Low-latency (~1-2 ms) USB CDC serial link from Pixel 4 to Raspberry Pi Pico W.
 * - Registers a BroadcastReceiver so tapping "OK" on Android's USB dialog auto-connects.
 * - Performs all USB writes on Dispatchers.IO under [writeLock] so UI & HTTP threads never block or race.
 */
class PicoUsbBridge(
    private val context: Context,
    private val scope: CoroutineScope,
) : AutoCloseable {
    private val usbManager = context.getSystemService(Context.USB_SERVICE) as UsbManager
    private val writeLock = Any()

    @Volatile private var port: UsbSerialPort? = null
    private var readerJob: Job? = null
    private var writerJob: Job? = null
    private var receiverRegistered = false

    private val txChannel = Channel<String>(capacity = 16, onBufferOverflow = BufferOverflow.DROP_OLDEST)

    private val _connected = MutableStateFlow(false)
    val connected: StateFlow<Boolean> = _connected

    private val _statusText = MutableStateFlow("Tap Connect USB")
    val statusText: StateFlow<String> = _statusText

    private val _telemetry = MutableStateFlow(PicoTelemetry())
    val telemetry: StateFlow<PicoTelemetry> = _telemetry

    private val _diagnostics = MutableStateFlow(PicoDiagnostics())
    val diagnostics: StateFlow<PicoDiagnostics> = _diagnostics

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(ctx: Context, intent: Intent) {
            when (intent.action) {
                ACTION_USB_PERMISSION -> {
                    val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                    _statusText.value = if (granted) tryConnect() else "USB permission denied"
                }
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    disconnect()
                    _statusText.value = "Pico USB unplugged"
                }
            }
        }
    }

    init {
        registerUsbReceiver()
    }

    private fun registerUsbReceiver() {
        if (receiverRegistered) return
        val filter = IntentFilter().apply {
            addAction(ACTION_USB_PERMISSION)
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

    fun tryConnect(): String {
        if (port != null) return "Connected to Pico W"
        val drivers = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
        if (drivers.isEmpty()) {
            _statusText.value = "No USB serial device found"
            return _statusText.value
        }

        val driver = drivers.firstOrNull { it.device.vendorId == PICO_VENDOR_ID } ?: drivers.first()
        val device = driver.device
        if (!usbManager.hasPermission(device)) {
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
            val pi = PendingIntent.getBroadcast(
                context,
                0,
                Intent(ACTION_USB_PERMISSION).setPackage(context.packageName),
                flags,
            )
            usbManager.requestPermission(device, pi)
            _statusText.value = "Approve USB popup..."
            return _statusText.value
        }

        val connection = usbManager.openDevice(device) ?: run {
            _statusText.value = "Failed to open USB device"
            return _statusText.value
        }
        val serialPort = driver.ports.firstOrNull() ?: run {
            _statusText.value = "No CDC serial port exposed"
            return _statusText.value
        }
        return try {
            serialPort.open(connection)
            serialPort.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
            serialPort.dtr = true
            serialPort.rts = true
            port = serialPort
            _connected.value = true
            startIoLoops(serialPort)
            requestDiagnostics()
            _statusText.value = "Connected to Pico W"
            _statusText.value
        } catch (e: IOException) {
            Log.w(TAG, "USB open failed", e)
            disconnect()
            _statusText.value = "USB open error: ${e.message}"
            _statusText.value
        }
    }

    fun sendCommand(
        velocity: Float,
        turnRate: Float,
        armed: Boolean,
        phonePitchDeg: Float?,
        phonePitchRateDps: Float? = null,
        phoneYawRateDps: Float? = null,
    ) {
        txChannel.trySend(
            PicoProtocol.formatCommand(
                velocity = velocity,
                turnRate = turnRate,
                armed = armed,
                phonePitchDeg = phonePitchDeg,
                phonePitchRateDps = phonePitchRateDps,
                phoneYawRateDps = phoneYawRateDps,
            ),
        )
    }

    fun sendTune(tune: TuneSettings) {
        enqueueControlLine(PicoProtocol.formatTune(tune.kp, tune.ki, tune.kd, tune.targetDeg, tune.minPwm))
    }

    fun sendMapping(map: MapSettings) {
        enqueueControlLine(PicoProtocol.formatMap(map))
    }

    fun sendSimMode(enabled: Boolean) {
        enqueueControlLine(PicoProtocol.formatSim(enabled))
    }

    fun sendSelfTest() {
        enqueueControlLine("SELFTEST\n")
    }

    fun requestDiagnostics() {
        enqueueControlLine("DIAG\n")
    }

    fun sendEmergencyStop() {
        scope.launch(Dispatchers.IO) {
            writeSync("STOP\n")
        }
    }

    private fun enqueueControlLine(line: String) {
        scope.launch(Dispatchers.IO) {
            writeSync(line)
        }
    }

    private fun writeSync(text: String) {
        val activePort = port ?: return
        synchronized(writeLock) {
            if (port !== activePort) return
            try {
                activePort.write(text.toByteArray(Charsets.US_ASCII), 40)
            } catch (e: IOException) {
                Log.w(TAG, "USB write dropped; closing link", e)
                disconnect()
            }
        }
    }

    private fun startIoLoops(activePort: UsbSerialPort) {
        writerJob?.cancel()
        writerJob = scope.launch(Dispatchers.IO) {
            for (line in txChannel) {
                if (!isActive || port !== activePort) break
                writeSync(line)
            }
        }

        readerJob?.cancel()
        readerJob = scope.launch(Dispatchers.IO) {
            val buf = ByteArray(256)
            val sb = StringBuilder()
            while (isActive && port === activePort) {
                try {
                    val n = activePort.read(buf, 100)
                    if (n > 0) {
                        sb.append(String(buf, 0, n, Charsets.US_ASCII))
                        var nl = sb.indexOf('\n')
                        while (nl >= 0) {
                            val line = sb.substring(0, nl)
                            sb.delete(0, nl + 1)
                            if (line.startsWith("TEL,")) {
                                PicoProtocol.parseTelemetry(line)?.let { _telemetry.value = it }
                            } else if (line.startsWith("DIAG,")) {
                                PicoProtocol.parseDiagnostics(line)?.let { _diagnostics.value = it }
                            }
                            nl = sb.indexOf('\n')
                        }
                    } else {
                        delay(5)
                    }
                } catch (_: IOException) {
                    disconnect()
                    break
                }
            }
        }
    }

    fun disconnect() {
        writerJob?.cancel()
        writerJob = null
        readerJob?.cancel()
        readerJob = null
        synchronized(writeLock) {
            runCatching { port?.write("STOP\n".toByteArray(Charsets.US_ASCII), 25) }
            runCatching { port?.close() }
            port = null
        }
        _connected.value = false
    }

    override fun close() {
        disconnect()
        if (receiverRegistered) {
            runCatching { context.unregisterReceiver(usbReceiver) }
            receiverRegistered = false
        }
    }

    companion object {
        private const val TAG = "PicoUsbBridge"
        private const val PICO_VENDOR_ID = 0x2E8A // Raspberry Pi
        const val ACTION_USB_PERMISSION = "info.benjaminhill.balancescooter.USB_PERMISSION"
    }
}
