package info.benjaminhill.balancescooter.protocol

import java.util.Locale

data class PicoTelemetry(
    val pitchDeg: Float = 0f,
    val pitchRateDps: Float = 0f,
    val yawRateDps: Float = 0f,
    val leftPwm: Float = 0f,
    val rightPwm: Float = 0f,
    val driversEnabled: Boolean = false,
    val crashed: Boolean = false,
    val imuErrors: Long = 0L,
)

object PicoProtocol {
    fun formatCommand(
        velocity: Float,
        turnRate: Float,
        armed: Boolean,
        phonePitchDeg: Float? = null,
    ): String {
        val v = velocity.coerceIn(-1f, 1f)
        val t = turnRate.coerceIn(-1f, 1f)
        val armBit = if (armed) 1 else 0
        return if (phonePitchDeg != null) {
            String.format(Locale.US, "CMD,%.3f,%.3f,%d,%.2f\n", v, t, armBit, phonePitchDeg)
        } else {
            String.format(Locale.US, "CMD,%.3f,%.3f,%d\n", v, t, armBit)
        }
    }

    fun formatTune(
        kp: Float,
        ki: Float,
        kd: Float,
        targetDeg: Float = 0f,
        minPwm: Float = 18f,
    ): String = String.format(Locale.US, "TUNE,%.3f,%.4f,%.3f,%.2f,%.1f\n", kp, ki, kd, targetDeg, minPwm)

    fun parseTelemetry(line: String): PicoTelemetry? {
        val trimmed = line.trim()
        if (!trimmed.startsWith("TEL,")) return null
        val parts = trimmed.split(',')
        if (parts.size < 9) return null
        return runCatching {
            PicoTelemetry(
                pitchDeg = parts[1].toFloat(),
                pitchRateDps = parts[2].toFloat(),
                yawRateDps = parts[3].toFloat(),
                leftPwm = parts[4].toFloat(),
                rightPwm = parts[5].toFloat(),
                driversEnabled = parts[6].toInt() != 0,
                crashed = parts[7].toInt() != 0,
                imuErrors = parts[8].toLong(),
            )
        }.getOrNull()
    }
}

/**
 * Enforces both living-room safety rules from AGENTS.md:
 * 1. Continuous Deadman heartbeat (expires after [deadmanTimeoutMs]).
 * 2. Hard experiment time bound ([maxTrialDurationMs]) per armed trial.
 */
class SafetyGate(
    private val deadmanTimeoutMs: Long = 1500L,
    private val maxTrialDurationMs: Long = 10_000L,
) {
    @Volatile var estopLatched: Boolean = false
        private set

    @Volatile private var lastHeartbeatMs: Long = -1L
    @Volatile private var armedSinceMs: Long = -1L

    @Synchronized
    fun receiveHeartbeat(nowMs: Long) {
        if (estopLatched) return
        val wasAlive = isDeadmanAlive(nowMs)
        lastHeartbeatMs = nowMs
        if (!wasAlive || armedSinceMs < 0L) {
            armedSinceMs = nowMs
        }
    }

    @Synchronized
    fun release() {
        lastHeartbeatMs = -1L
        armedSinceMs = -1L
    }

    @Synchronized
    fun triggerEstop() {
        estopLatched = true
        release()
    }

    @Synchronized
    fun resetEstop() {
        estopLatched = false
        release()
    }

    fun isDeadmanAlive(nowMs: Long): Boolean =
        !estopLatched && lastHeartbeatMs >= 0L && (nowMs - lastHeartbeatMs) in 0..deadmanTimeoutMs

    fun isWithinTrialBudget(nowMs: Long): Boolean =
        armedSinceMs >= 0L && (nowMs - armedSinceMs) in 0..maxTrialDurationMs

    fun isArmed(nowMs: Long): Boolean = isDeadmanAlive(nowMs) && isWithinTrialBudget(nowMs)

    fun remainingBudgetSec(nowMs: Long): Float {
        if (!isArmed(nowMs)) return 0f
        return ((maxTrialDurationMs - (nowMs - armedSinceMs)).coerceAtLeast(0L)) / 1000f
    }
}
