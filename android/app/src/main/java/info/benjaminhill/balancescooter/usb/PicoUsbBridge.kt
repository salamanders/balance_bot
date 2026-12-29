package info.benjaminhill.balancescooter.usb

import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.hardware.usb.UsbManager
import android.os.Build
import android.util.Log
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import info.benjaminhill.balancescooter.protocol.PicoProtocol
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.IOException

/**
 * Low-latency (~1-2 ms) USB CDC serial link from Pixel 4 to Raspberry Pi Pico W.
 * Sends 50 Hz `CMD,...` heartbeats and reads 25 Hz `TEL,...` frames.
 */
class PicoUsbBridge(
    private val context: Context,
    private val scope: CoroutineScope,
) : AutoCloseable {
    private val usbManager = context.getSystemService(Context.USB_SERVICE) as UsbManager
    private var port: UsbSerialPort? = null
    private var ioJob: Job? = null

    private val _connected = MutableStateFlow(false)
    val connected: StateFlow<Boolean> = _connected

    private val _telemetry = MutableStateFlow(PicoTelemetry())
    val telemetry: StateFlow<PicoTelemetry> = _telemetry

    fun tryConnect(): String {
        if (port != null) return "Already connected"
        val drivers = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
        if (drivers.isEmpty()) return "No USB serial device found"

        val driver = drivers.firstOrNull { it.device.vendorId == PICO_VENDOR_ID } ?: drivers.first()
        val device = driver.device
        if (!usbManager.hasPermission(device)) {
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) PendingIntent.FLAG_MUTABLE else 0
            val pi = PendingIntent.getBroadcast(context, 0, Intent(ACTION_USB_PERMISSION), flags)
            usbManager.requestPermission(device, pi)
            return "Requested USB permission for VID=${device.vendorId}"
        }

        val connection = usbManager.openDevice(device) ?: return "Failed to open USB device"
        val serialPort = driver.ports.firstOrNull() ?: return "No CDC serial port exposed"
        return try {
            serialPort.open(connection)
            serialPort.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
            serialPort.dtr = true
            serialPort.rts = true
            port = serialPort
            _connected.value = true
            startReaderLoop(serialPort)
            "Connected to Pico W"
        } catch (e: IOException) {
            Log.w(TAG, "USB open failed", e)
            disconnect()
            "USB open error: ${e.message}"
        }
    }

    fun sendCommand(velocity: Float, turnRate: Float, armed: Boolean, phonePitchDeg: Float?) {
        val line = PicoProtocol.formatCommand(velocity, turnRate, armed, phonePitchDeg)
        writeRaw(line)
    }

    fun sendEmergencyStop() {
        writeRaw("STOP\n")
    }

    private fun writeRaw(text: String) {
        val activePort = port ?: return
        try {
            activePort.write(text.toByteArray(Charsets.US_ASCII), 40)
        } catch (e: IOException) {
            Log.w(TAG, "USB write dropped; closing link", e)
            disconnect()
        }
    }

    private fun startReaderLoop(activePort: UsbSerialPort) {
        ioJob?.cancel()
        ioJob = scope.launch(Dispatchers.IO) {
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
                            PicoProtocol.parseTelemetry(line)?.let { _telemetry.value = it }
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
        ioJob?.cancel()
        ioJob = null
        runCatching { port?.write("STOP\n".toByteArray(Charsets.US_ASCII), 25) }
        runCatching { port?.close() }
        port = null
        _connected.value = false
    }

    override fun close() = disconnect()

    companion object {
        private const val TAG = "PicoUsbBridge"
        private const val PICO_VENDOR_ID = 0x2E8A // Raspberry Pi
        const val ACTION_USB_PERMISSION = "info.benjaminhill.balancescooter.USB_PERMISSION"
    }
}
