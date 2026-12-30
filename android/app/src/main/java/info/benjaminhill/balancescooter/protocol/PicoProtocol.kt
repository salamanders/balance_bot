package info.benjaminhill.balancescooter.protocol

import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable
import java.util.Locale
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.time.Duration
import kotlin.time.Duration.Companion.seconds

@Serializable
@JvmInline
value class Degrees(
    val value: Float,
)

@Serializable
@JvmInline
value class PwmPercent(
    val value: Float,
)

data class GyroRates(
    val pitchRateDps: Float,
    val yawRateDps: Float,
)

data class ImuSample(
    val pitchDeg: Degrees = Degrees(0f),
    val pitchRateDps: Float = 0f,
    val yawRateDps: Float = 0f,
    val pitchUpdatedAtMs: Long = -1L,
    val gyroUpdatedAtMs: Long = -1L,
) {
    fun isFresh(
        nowMs: Long,
        maxAgeMs: Long = 50L,
    ): Boolean =
        pitchUpdatedAtMs >= 0L &&
            gyroUpdatedAtMs >= 0L &&
            (nowMs - pitchUpdatedAtMs).coerceAtLeast(0L) <= maxAgeMs &&
            (nowMs - gyroUpdatedAtMs).coerceAtLeast(0L) <= maxAgeMs
}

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

@Serializable
data class TuneSettings(
    val kp: Float = 10.0f,
    val ki: Float = 0.0f,
    val kd: Float = 0.5f,
    @SerialName("target_deg") val targetDeg: Float = 0.0f,
    @SerialName("min_pwm") val minPwm: Float = 18.0f,
) {
    init {
        require(isValid(kp, ki, kd, targetDeg, minPwm)) {
            "Invalid PID tune: kp=$kp ki=$ki kd=$kd targetDeg=$targetDeg minPwm=$minPwm"
        }
    }

    companion object {
        fun isValid(
            kp: Float,
            ki: Float,
            kd: Float,
            targetDeg: Float,
            minPwm: Float,
        ): Boolean =
            kp.isFinite() &&
                ki.isFinite() &&
                kd.isFinite() &&
                targetDeg.isFinite() &&
                minPwm.isFinite() &&
                kp >= 0f &&
                ki >= 0f &&
                kd >= 0f &&
                abs(targetDeg) <= 20f &&
                minPwm in 0f..95f

        fun validatedOrNull(
            kp: Float,
            ki: Float,
            kd: Float,
            targetDeg: Float,
            minPwm: Float,
        ): TuneSettings? =
            if (isValid(kp, ki, kd, targetDeg, minPwm)) {
                TuneSettings(kp, ki, kd, targetDeg, minPwm)
            } else {
                null
            }
    }
}

/* NEXT ROUND (1.h-1.m, 2.f, 4.b.5-6): PicoDiagnostics & MapSettings preserved for Round 2
data class PicoDiagnostics(
    val imuOnline: Boolean = false,
    val whoAmIHex: String = "0x00",
    val accelMagG: Float = 0f,
    val drvFaultLatched: Boolean = false,
    val i2cRecoveries: Long = 0L,
    val simMode: Boolean = false,
    val imuSignMismatch: Boolean = false,
    val imuAxisMismatch: Boolean = false,
    val selfTestState: Int = 0, // 0=Idle, 1=Running, 2=Passed, 3=Failed
    val leftMotorMoved: Boolean = false,
    val rightMotorMoved: Boolean = false,
    val leftTestYawDps: Float = 0f,
    val rightTestYawDps: Float = 0f,
    val imuSource: Int = 0, // 0=none, 1=mpu6050, 2=phone_usb, 3=sim
) {
    val imuSourceLabel: String
        get() = when (imuSource) {
            1 -> "mpu6050"
            2 -> "phone_usb"
            3 -> "sim"
            else -> if (simMode) "sim" else if (imuOnline) "mpu6050" else "none"
        }

    fun humanWarnings(usbConnected: Boolean): List<String> {
        if (!usbConnected) {
            return listOf("Pico W USB serial disconnected (check OTG data cable & USB permission).")
        }
        val warnings = mutableListOf<String>()
        val src = imuSourceLabel
        if (src == "none") {
            warnings += "No active IMU (MPU-6050 unwired and Pixel 4 IMU stream not yet received)."
        } else if (src == "mpu6050" && accelMagG !in 0.65f..1.35f) {
            warnings += String.format(
                Locale.US,
                "MPU-6050 gravity magnitude abnormal (%.2fg); check sensor mounting/power.",
                accelMagG,
            )
        }
        if (!simMode && drvFaultLatched) {
            warnings += "DRV8833 nFAULT(GP11) tripped: 7.2V NiMH battery off/low or motor wire shorted."
        }
        if (imuSignMismatch) {
            warnings += "MPU-6050 pitch opposes Pixel 4 pitch! Fix via: scooter_cli.py map --inv-pitch 1"
        }
        if (imuAxisMismatch) {
            warnings += "MPU-6050 rotated 90 deg vs Pixel 4! Fix via: scooter_cli.py map --swap-xy 1"
        }
        if (selfTestState == 3) {
            if (!leftMotorMoved) warnings += "Self-test FAILED: Left motor (AIN1/AIN2 GP6/GP7) did not move IMU."
            if (!rightMotorMoved) warnings += "Self-test FAILED: Right motor (BIN1/BIN2 GP8/GP9) did not move IMU."
        }
        return warnings
    }
}

data class MapSettings(
    val invertPitch: Boolean = false,
    val swapXy: Boolean = false,
    val invertLeft: Boolean = false,
    val invertRight: Boolean = false,
    val swapLeftRight: Boolean = false,
)
*/

fun String.toFiniteFloatOrNull(): Float? = toFloatOrNull()?.takeIf { it.isFinite() }

/**
 * Gimbal-lock-free IMU math for an upright portrait-mounted Pixel 4
 * (USB-C port at bottom, rear camera facing forward `-Z`, screen facing backward `+Z`).
 */
object PhoneImuMath {
    fun uprightPitchDegFromRotationMatrix(rotMatrix: FloatArray): Degrees {
        if (rotMatrix.size < 9) return Degrees(0f)
        val upY = rotMatrix[7].toDouble()
        val upZ = rotMatrix[8].toDouble()
        return Degrees(Math.toDegrees(atan2(upZ, upY)).toFloat())
    }

    fun uprightRatesDpsFromGyro(
        wxRadS: Float,
        wyRadS: Float,
    ): GyroRates =
        GyroRates(
            pitchRateDps = -Math.toDegrees(wxRadS.toDouble()).toFloat(),
            yawRateDps = -Math.toDegrees(wyRadS.toDouble()).toFloat(),
        )
}

object PicoProtocol {
    fun formatCommand(
        velocity: Float,
        turnRate: Float,
        armed: Boolean,
        phonePitchDeg: Degrees? = null,
        phoneRates: GyroRates? = null,
    ): String {
        val fields =
            buildList {
                add("CMD")
                add(String.format(Locale.US, "%.3f", velocity.coerceIn(-1f, 1f)))
                add(String.format(Locale.US, "%.3f", turnRate.coerceIn(-1f, 1f)))
                add(if (armed) "1" else "0")
                if (phonePitchDeg != null) {
                    add(String.format(Locale.US, "%.2f", phonePitchDeg.value))
                    if (phoneRates != null) {
                        add(String.format(Locale.US, "%.2f", phoneRates.pitchRateDps))
                        add(String.format(Locale.US, "%.2f", phoneRates.yawRateDps))
                    }
                }
            }
        return fields.joinToString(separator = ",", postfix = "\n")
    }

    fun formatTune(
        kp: Float,
        ki: Float,
        kd: Float,
        targetDeg: Degrees = Degrees(0f),
        minPwm: PwmPercent = PwmPercent(18f),
    ): String =
        String.format(
            Locale.US,
            "TUNE,%.3f,%.4f,%.3f,%.2f,%.1f\n",
            kp,
            ki,
            kd,
            targetDeg.value,
            minPwm.value,
        )

    fun parseTelemetry(line: String): PicoTelemetry? {
        val trimmed = line.trim()
        if (!trimmed.startsWith("TEL,")) return null
        val parts = trimmed.split(',')
        if (parts.size < 9) return null
        val pitch = parts[1].toFiniteFloatOrNull() ?: return null
        val pitchRate = parts[2].toFiniteFloatOrNull() ?: return null
        val yawRate = parts[3].toFiniteFloatOrNull() ?: return null
        val leftPwm = parts[4].toFiniteFloatOrNull() ?: return null
        val rightPwm = parts[5].toFiniteFloatOrNull() ?: return null
        val enabled = parts[6].toIntOrNull() ?: return null
        val crashed = parts[7].toIntOrNull() ?: return null
        val imuErrors = parts[8].toLongOrNull() ?: return null
        return PicoTelemetry(
            pitchDeg = pitch,
            pitchRateDps = pitchRate,
            yawRateDps = yawRate,
            leftPwm = leftPwm,
            rightPwm = rightPwm,
            driversEnabled = enabled != 0,
            crashed = crashed != 0,
            imuErrors = imuErrors,
        )
    }

    /* NEXT ROUND (1.j, 1.l, 1.m): formatMap, formatSim, and parseDiagnostics
    fun formatMap(map: MapSettings): String = String.format(
        Locale.US,
        "MAP,%d,%d,%d,%d,%d\n",
        if (map.invertPitch) 1 else 0,
        if (map.swapXy) 1 else 0,
        if (map.invertLeft) 1 else 0,
        if (map.invertRight) 1 else 0,
        if (map.swapLeftRight) 1 else 0,
    )

    fun formatSim(enabled: Boolean): String = if (enabled) "SIM,1\n" else "SIM,0\n"

    fun parseDiagnostics(line: String): PicoDiagnostics? {
        val trimmed = line.trim()
        if (!trimmed.startsWith("DIAG,")) return null
        val parts = trimmed.split(',')
        if (parts.size < 14) return null
        return runCatching {
            val imuOnline = parts[1].toInt() != 0
            val sim = parts[6].toInt() != 0
            val defaultSrc = if (sim) 3 else if (imuOnline) 1 else 0
            PicoDiagnostics(
                imuOnline = imuOnline,
                whoAmIHex = parts[2],
                accelMagG = parts[3].toFloat(),
                drvFaultLatched = parts[4].toInt() != 0,
                i2cRecoveries = parts[5].toLong(),
                simMode = sim,
                imuSignMismatch = parts[7].toInt() != 0,
                imuAxisMismatch = parts[8].toInt() != 0,
                selfTestState = parts[9].toInt(),
                leftMotorMoved = parts[10].toInt() != 0,
                rightMotorMoved = parts[11].toInt() != 0,
                leftTestYawDps = parts[12].toFloat(),
                rightTestYawDps = parts[13].toFloat(),
                imuSource = parts.getOrNull(14)?.toIntOrNull() ?: defaultSrc,
            )
        }.getOrNull()
    }
    */
}

/**
 * Lock-free atomic state machine enforcing both living-room safety rules from AGENTS.md:
 * 1. Continuous Deadman heartbeat (expires after [deadmanTimeout]).
 * 2. Hard experiment time bound ([maxTrialDuration]) per armed trial.
 */
class SafetyGate(
    deadmanTimeout: Duration = 1.5.seconds,
    maxTrialDuration: Duration = 10.seconds,
) {
    private val deadmanTimeoutMs: Long = deadmanTimeout.inWholeMilliseconds
    private val maxTrialDurationMs: Long = maxTrialDuration.inWholeMilliseconds

    private data class GateState(
        val hostActive: Boolean = true,
        val estopLatched: Boolean = false,
        val lastHeartbeatMs: Long = -1L,
        val armedSinceMs: Long = -1L,
    )

    private val state = AtomicReference(GateState())

    val estopLatched: Boolean
        get() = state.get().estopLatched

    fun setHostActive(active: Boolean) {
        state.updateAndGet { cur ->
            if (active) {
                cur.copy(hostActive = true)
            } else {
                cur.copy(hostActive = false, lastHeartbeatMs = -1L, armedSinceMs = -1L)
            }
        }
    }

    fun receiveHeartbeat(nowMs: Long) {
        state.updateAndGet { cur ->
            if (!cur.hostActive || cur.estopLatched) {
                cur
            } else {
                val effectiveNow = maxOf(nowMs, cur.lastHeartbeatMs)
                val wasAlive = isDeadmanAlive(cur, effectiveNow)
                val newArmedSince = if (!wasAlive || cur.armedSinceMs < 0L) effectiveNow else cur.armedSinceMs
                cur.copy(lastHeartbeatMs = effectiveNow, armedSinceMs = newArmedSince)
            }
        }
    }

    fun release() {
        state.updateAndGet { cur -> cur.copy(lastHeartbeatMs = -1L, armedSinceMs = -1L) }
    }

    fun triggerEstop() {
        state.updateAndGet { cur -> cur.copy(estopLatched = true, lastHeartbeatMs = -1L, armedSinceMs = -1L) }
    }

    fun resetEstop() {
        state.updateAndGet { cur -> cur.copy(estopLatched = false, lastHeartbeatMs = -1L, armedSinceMs = -1L) }
    }

    fun isDeadmanAlive(nowMs: Long): Boolean = isDeadmanAlive(state.get(), nowMs)

    fun isWithinTrialBudget(nowMs: Long): Boolean = isWithinTrialBudget(state.get(), nowMs)

    fun isArmed(nowMs: Long): Boolean = isArmed(state.get(), nowMs)

    fun remainingBudgetSec(nowMs: Long): Float {
        val cur = state.get()
        if (!isArmed(cur, nowMs)) return 0f
        val elapsedMs = (nowMs - cur.armedSinceMs).coerceAtLeast(0L)
        return (maxTrialDurationMs - elapsedMs).coerceAtLeast(0L) / 1000f
    }

    private fun isDeadmanAlive(
        cur: GateState,
        nowMs: Long,
    ): Boolean =
        cur.hostActive &&
            !cur.estopLatched &&
            cur.lastHeartbeatMs >= 0L &&
            (nowMs - cur.lastHeartbeatMs).coerceAtLeast(0L) <= deadmanTimeoutMs

    private fun isWithinTrialBudget(
        cur: GateState,
        nowMs: Long,
    ): Boolean =
        cur.armedSinceMs >= 0L &&
            (nowMs - cur.armedSinceMs).coerceAtLeast(0L) <= maxTrialDurationMs

    private fun isArmed(
        cur: GateState,
        nowMs: Long,
    ): Boolean = isDeadmanAlive(cur, nowMs) && isWithinTrialBudget(cur, nowMs)
}
