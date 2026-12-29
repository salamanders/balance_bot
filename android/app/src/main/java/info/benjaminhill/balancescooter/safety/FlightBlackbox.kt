package info.benjaminhill.balancescooter.safety

import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import java.util.Locale
import kotlin.math.abs
import kotlin.math.sqrt

data class FlightSample(
    val timestampMs: Long,
    val armed: Boolean,
    val picoPitchDeg: Float,
    val phonePitchDeg: Float,
    val pitchRateDps: Float,
    val yawRateDps: Float,
    val leftPwm: Float,
    val rightPwm: Float,
    val crashed: Boolean,
    val imuErrors: Long,
    val arX: Float,
    val arZ: Float,
    val hazardCells: Int,
)

data class BlackboxSummary(
    val totalSamples: Int,
    val armedSamples: Int,
    val maxAbsPitchDeg: Float,
    val rmsArmedPitchDeg: Float,
    val motorSaturationPct: Float,
    val crashFrames: Int,
    val maxImuErrors: Long,
)

/**
 * Thread-safe fixed-capacity flight recorder (~40s at 50 Hz) served over `GET /flight.csv`
 * and summarized in `GET /diag` so remote AI CLIs can inspect balance trials without ADB/SCP.
 */
class FlightBlackbox(private val capacity: Int = 2000) {
    private val ring = arrayOfNulls<FlightSample>(capacity)
    private var head = 0
    private var size = 0

    @Synchronized
    fun record(
        timestampMs: Long,
        armed: Boolean,
        telemetry: PicoTelemetry,
        phonePitchDeg: Float,
        arX: Float = 0f,
        arZ: Float = 0f,
        hazardCells: Int = 0,
    ) {
        ring[head] = FlightSample(
            timestampMs = timestampMs,
            armed = armed,
            picoPitchDeg = telemetry.pitchDeg,
            phonePitchDeg = phonePitchDeg,
            pitchRateDps = telemetry.pitchRateDps,
            yawRateDps = telemetry.yawRateDps,
            leftPwm = telemetry.leftPwm,
            rightPwm = telemetry.rightPwm,
            crashed = telemetry.crashed,
            imuErrors = telemetry.imuErrors,
            arX = arX,
            arZ = arZ,
            hazardCells = hazardCells,
        )
        head = (head + 1) % capacity
        if (size < capacity) size++
    }

    @Synchronized
    fun clear() {
        head = 0
        size = 0
        ring.fill(null)
    }

    @Synchronized
    fun snapshot(): List<FlightSample> {
        val out = ArrayList<FlightSample>(size)
        val start = if (size == capacity) head else 0
        for (i in 0 until size) {
            ring[(start + i) % capacity]?.let { out.add(it) }
        }
        return out
    }

    fun toCsv(): String {
        val rows = snapshot()
        val sb = StringBuilder(rows.size * 72 + 96)
        sb.append("t_ms,armed,pico_pitch,phone_pitch,pitch_rate,yaw_rate,left_pwm,right_pwm,crashed,imu_errors,ar_x,ar_z,hazards\n")
        for (r in rows) {
            sb.append(
                String.format(
                    Locale.US,
                    "%d,%d,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d,%.3f,%.3f,%d\n",
                    r.timestampMs,
                    if (r.armed) 1 else 0,
                    r.picoPitchDeg,
                    r.phonePitchDeg,
                    r.pitchRateDps,
                    r.yawRateDps,
                    r.leftPwm,
                    r.rightPwm,
                    if (r.crashed) 1 else 0,
                    r.imuErrors,
                    r.arX,
                    r.arZ,
                    r.hazardCells,
                ),
            )
        }
        return sb.toString()
    }

    fun summarize(): BlackboxSummary {
        val rows = snapshot()
        if (rows.isEmpty()) {
            return BlackboxSummary(0, 0, 0f, 0f, 0f, 0, 0L)
        }
        var armedCount = 0
        var sumSqPitch = 0.0
        var maxAbsPitch = 0f
        var saturated = 0
        var crashes = 0
        var maxImuErr = 0L

        for (r in rows) {
            val ap = abs(r.picoPitchDeg)
            if (ap > maxAbsPitch) maxAbsPitch = ap
            if (r.crashed) crashes++
            if (r.imuErrors > maxImuErr) maxImuErr = r.imuErrors
            if (r.armed) {
                armedCount++
                sumSqPitch += (r.picoPitchDeg * r.picoPitchDeg).toDouble()
                if (abs(r.leftPwm) >= 98f || abs(r.rightPwm) >= 98f) saturated++
            }
        }
        val rms = if (armedCount > 0) sqrt(sumSqPitch / armedCount).toFloat() else 0f
        val satPct = if (armedCount > 0) (100f * saturated) / armedCount else 0f
        return BlackboxSummary(
            totalSamples = rows.size,
            armedSamples = armedCount,
            maxAbsPitchDeg = maxAbsPitch,
            rmsArmedPitchDeg = rms,
            motorSaturationPct = satPct,
            crashFrames = crashes,
            maxImuErrors = maxImuErr,
        )
    }
}
