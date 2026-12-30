package info.benjaminhill.balancescooter.safety

import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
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
    // NEXT ROUND (3.a & 3.c): val arX: Float, val arZ: Float, val hazardCells: Int,
)

@Serializable
data class BlackboxSummary(
    @SerialName("samples") val totalSamples: Int = 0,
    @SerialName("armed_samples") val armedSamples: Int = 0,
    @SerialName("max_abs_pitch") val maxAbsPitchDeg: Float = 0f,
    @SerialName("rms_pitch") val rmsArmedPitchDeg: Float = 0f,
    @SerialName("motor_sat_pct") val motorSaturationPct: Float = 0f,
    @SerialName("crashes") val crashFrames: Int = 0,
    @SerialName("max_imu_errors") val maxImuErrors: Long = 0L,
)

/**
 * Thread-safe fixed-capacity flight recorder (~40s at 50 Hz) served over `GET /flight.csv`
 * and summarized in `GET /status` so remote AI CLIs can inspect balance trials without ADB/SCP.
 */
class FlightBlackbox(
    private val capacity: Int = 2000,
) {
    private val ring = ArrayDeque<FlightSample>(capacity)

    @Synchronized
    fun record(
        timestampMs: Long,
        armed: Boolean,
        telemetry: PicoTelemetry,
        phonePitchDeg: Float,
        // NEXT ROUND (3.a & 3.c): arX: Float = 0f, arZ: Float = 0f, hazardCells: Int = 0,
    ) {
        if (ring.size == capacity) {
            ring.removeFirst()
        }
        ring.addLast(
            FlightSample(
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
            ),
        )
    }

    @Synchronized
    fun clear() {
        ring.clear()
    }

    @Synchronized
    fun snapshot(): List<FlightSample> = ring.toList()

    fun toCsv(): String {
        val rows = snapshot()
        return buildString(rows.size * 64 + 80) {
            appendLine("t_ms,armed,pico_pitch,phone_pitch,pitch_rate,yaw_rate,left_pwm,right_pwm,crashed,imu_errors")
            for (r in rows) {
                append(
                    String.format(
                        Locale.US,
                        "%d,%d,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d\n",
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
                    ),
                )
            }
        }
    }

    fun summarize(): BlackboxSummary {
        val rows = snapshot()
        if (rows.isEmpty()) return BlackboxSummary()

        val armedRows = rows.filter { it.armed && !it.crashed }
        val armedCount = armedRows.size
        val sumSqPitch = armedRows.sumOf { (it.picoPitchDeg * it.picoPitchDeg).toDouble() }
        val saturated = armedRows.count { abs(it.leftPwm) >= 98f || abs(it.rightPwm) >= 98f }

        return BlackboxSummary(
            totalSamples = rows.size,
            armedSamples = armedCount,
            maxAbsPitchDeg = rows.maxOf { abs(it.picoPitchDeg) },
            rmsArmedPitchDeg = if (armedCount > 0) sqrt(sumSqPitch / armedCount).toFloat() else 0f,
            motorSaturationPct = if (armedCount > 0) (100f * saturated) / armedCount else 0f,
            crashFrames = rows.count { it.crashed },
            maxImuErrors = rows.maxOf { it.imuErrors },
        )
    }
}
