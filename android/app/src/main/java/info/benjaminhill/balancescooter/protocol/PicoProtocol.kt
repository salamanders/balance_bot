package info.benjaminhill.balancescooter.protocol

import java.util.Locale
import kotlin.math.atan2
import kotlin.time.Duration
import kotlin.time.Duration.Companion.seconds
import kotlinx.serialization.SerialName
import kotlinx.serialization.Serializable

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
)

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

/**
 * Gimbal-lock-free IMU math for an upright portrait-mounted Pixel 4
 * (USB-C port at bottom, rear camera facing forward `-Z`, screen facing backward `+Z`).
 */
object PhoneImuMath {
    fun uprightPitchDegFromRotationMatrix(rotMatrix: FloatArray): Float {
        if (rotMatrix.size < 9) return 0f
        val upY = rotMatrix[7].toDouble()
        val upZ = rotMatrix[8].toDouble()
        return Math.toDegrees(atan2(upZ, upY)).toFloat()
    }

    fun uprightRatesDpsFromGyro(wxRadS: Float, wyRadS: Float): Pair<Float, Float> {
        val pitchRateDps = -Math.toDegrees(wxRadS.toDouble()).toFloat()
        val yawRateDps = -Math.toDegrees(wyRadS.toDouble()).toFloat()
        return pitchRateDps to yawRateDps
    }
}

object PicoProtocol {
    fun formatCommand(
        velocity: Float,
        turnRate: Float,
        armed: Boolean,
        phonePitchDeg: Float? = null,
        phonePitchRateDps: Float? = null,
        phoneYawRateDps: Float? = null,
    ): String {
        val v = velocity.coerceIn(-1f, 1f)
        val t = turnRate.coerceIn(-1f, 1f)
        val armBit = if (armed) 1 else 0
        return when {
            phonePitchDeg != null && phonePitchRateDps != null && phoneYawRateDps != null ->
                String.format(
                    Locale.US,
                    "CMD,%.3f,%.3f,%d,%.2f,%.2f,%.2f\n",
                    v,
                    t,
                    armBit,
                    phonePitchDeg,
                    phonePitchRateDps,
                    phoneYawRateDps,
                )
            phonePitchDeg != null ->
                String.format(Locale.US, "CMD,%.3f,%.3f,%d,%.2f\n", v, t, armBit, phonePitchDeg)
            else ->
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
 * Enforces both living-room safety rules from AGENTS.md:
 * 1. Continuous Deadman heartbeat (expires after [deadmanTimeout]).
 * 2. Hard experiment time bound ([maxTrialDuration]) per armed trial.
 */
class SafetyGate(
    deadmanTimeout: Duration = 1.5.seconds,
    maxTrialDuration: Duration = 10.seconds,
) {
    private val deadmanTimeoutMs: Long = deadmanTimeout.inWholeMilliseconds
    private val maxTrialDurationMs: Long = maxTrialDuration.inWholeMilliseconds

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
