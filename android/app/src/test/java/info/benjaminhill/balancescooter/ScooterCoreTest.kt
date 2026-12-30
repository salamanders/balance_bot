package info.benjaminhill.balancescooter

import info.benjaminhill.balancescooter.protocol.Degrees
import info.benjaminhill.balancescooter.protocol.GyroRates
import info.benjaminhill.balancescooter.protocol.ImuSample
import info.benjaminhill.balancescooter.protocol.PhoneImuMath
import info.benjaminhill.balancescooter.protocol.PicoProtocol
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.PwmPercent
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import info.benjaminhill.balancescooter.safety.BlackboxSummary
import info.benjaminhill.balancescooter.safety.DeadmanHttpServer
import info.benjaminhill.balancescooter.safety.FlightBlackbox
import info.benjaminhill.balancescooter.safety.ScooterSnapshot
import info.benjaminhill.balancescooter.safety.StatusResponse
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.time.Duration.Companion.milliseconds
import kotlin.time.Duration.Companion.seconds

class ScooterCoreTest {
    @Test
    fun protocolMatchesSharedWireVectors() {
        val stream =
            checkNotNull(javaClass.classLoader?.getResourceAsStream("wire_vectors.txt")) {
                "Missing shared wire_vectors.txt test resource"
            }
        var checked = 0
        stream.bufferedReader().useLines { lines ->
            for (line in lines) {
                if (line.isBlank() || line.startsWith("#")) continue
                val parts = line.split('|')
                when (parts[0]) {
                    "CMD_FMT" -> {
                        val f = parts[1].split(',')
                        val cmd =
                            PicoProtocol.formatCommand(
                                velocity = f[0].toFloat(),
                                turnRate = f[1].toFloat(),
                                armed = f[2] == "1",
                                phonePitchDeg = f[3].takeIf { it.isNotEmpty() }?.let { Degrees(it.toFloat()) },
                                phoneRates =
                                    if (f[4].isNotEmpty() && f[5].isNotEmpty()) {
                                        GyroRates(f[4].toFloat(), f[5].toFloat())
                                    } else {
                                        null
                                    },
                            )
                        assertEquals(parts[2] + "\n", cmd)
                        checked++
                    }

                    "TUNE_FMT" -> {
                        val f = parts[1].split(',')
                        val actual =
                            PicoProtocol.formatTune(
                                kp = f[0].toFloat(),
                                ki = f[1].toFloat(),
                                kd = f[2].toFloat(),
                                targetDeg = Degrees(f[3].toFloat()),
                                minPwm = PwmPercent(f[4].toFloat()),
                            )
                        assertEquals(parts[2] + "\n", actual)
                        checked++
                    }

                    "TEL_FMT" -> {
                        val tel = PicoProtocol.parseTelemetry(parts[2])
                        assertNotNull(tel)
                        assertEquals(2.35f, tel!!.pitchDeg, 1e-3f)
                        assertTrue(tel.driversEnabled)
                        assertFalse(tel.crashed)
                        checked++
                    }

                    "TEL_BAD" -> {
                        assertNull(PicoProtocol.parseTelemetry(parts[1]))
                        checked++
                    }
                }
            }
        }
        assertTrue(checked >= 6)
    }

    @Test
    fun tuneValidationRejectsNanInfUnknownKeysAndAcceptsTargetDegAlias() {
        val base = TuneSettings()
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("kp" to listOf("nan")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("ki" to listOf("Infinity")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("kd" to listOf("-0.5")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("min_pwm" to listOf("99")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("target" to listOf("abc")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("target" to listOf("25.0")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("target_deg" to listOf("-20.5")), base))
        // Unknown typo keys, duplicate values, and conflicting target vs target_deg must return HTTP 400 (null)
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("min-pwm" to listOf("20.0")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("kp" to listOf("10.0", "14.0")), base))
        assertNull(DeadmanHttpServer.parseTuneParams(mapOf("target" to listOf("1.0"), "target_deg" to listOf("-1.0")), base))

        val ok = DeadmanHttpServer.parseTuneParams(mapOf("kp" to listOf("14.5"), "target" to listOf("-1.2")), base)
        assertNotNull(ok)
        assertEquals(14.5f, ok!!.kp, 1e-4f)
        assertEquals(-1.2f, ok.targetDeg, 1e-4f)

        val okAlias = DeadmanHttpServer.parseTuneParams(mapOf("target_deg" to listOf("2.25")), base)
        assertNotNull(okAlias)
        assertEquals(2.25f, okAlias!!.targetDeg, 1e-4f)
    }

    @Test
    fun statusRequiresUsbConnectedToReportArmed() {
        val gate = SafetyGate()
        gate.receiveHeartbeat(1_000L)
        var usbConnected = false
        val server =
            DeadmanHttpServer(
                safetyGate = gate,
                blackbox = FlightBlackbox(),
                snapshotProvider = {
                    ScooterSnapshot(
                        usbConnected = usbConnected,
                        phonePitchDeg = 1.5f,
                        tune = TuneSettings(),
                        telemetry = PicoTelemetry(),
                        imuFresh = true,
                    )
                },
                onTuneRequest = {},
                onImmediateStop = {},
            )
        val unplugged = server.buildStatusResponse(1_100L)
        assertFalse(unplugged.armed)
        assertEquals(0f, unplugged.remainingSec, 1e-4f)

        usbConnected = true
        val plugged = server.buildStatusResponse(1_100L)
        assertTrue(plugged.armed)
        assertTrue(plugged.remainingSec > 9f)
    }

    @Test
    fun imuSampleFreshnessRequiresBothSensorsRecent() {
        assertFalse(ImuSample().isFresh(1_000L))
        assertFalse(ImuSample(pitchUpdatedAtMs = 1_000L).isFresh(1_000L))
        assertFalse(ImuSample(gyroUpdatedAtMs = 1_000L).isFresh(1_000L))

        val fresh = ImuSample(pitchUpdatedAtMs = 1_000L, gyroUpdatedAtMs = 995L)
        assertTrue(fresh.isFresh(1_020L))
        // 1 ms cross-thread read skew (sensor stamped 1000 right after reader sampled 999) stays fresh
        assertTrue(fresh.isFresh(999L))
        assertFalse(fresh.isFresh(1_060L))
    }

    @Test
    fun safetyGateEnforcesDeadmanTrialBudgetSkewAndHostLifecycle() {
        val gate = SafetyGate(deadmanTimeout = 500.milliseconds, maxTrialDuration = 4.seconds)
        assertFalse(gate.isArmed(0L))

        gate.receiveHeartbeat(1_000L)
        // Cross-thread 1 ms read skew must not drop motor nSLEEP mid-balance
        assertTrue(gate.isArmed(999L))
        assertTrue(gate.isArmed(1_200L))
        assertFalse(gate.isArmed(1_600L))

        for (t in 2_000L..5_900L step 300L) {
            gate.receiveHeartbeat(t)
        }
        // Out-of-order concurrent heartbeat thread must not reset armedSinceMs budget
        gate.receiveHeartbeat(5_895L)
        assertTrue(gate.isArmed(5_900L))
        gate.receiveHeartbeat(6_100L)
        assertFalse(gate.isArmed(6_100L))

        gate.triggerEstop()
        gate.receiveHeartbeat(7_000L)
        assertFalse(gate.isArmed(7_000L))
        gate.resetEstop()
        gate.receiveHeartbeat(8_000L)
        assertTrue(gate.isArmed(8_000L))

        // Paused Activity blocks arming even if :8090 receives /heartbeat or /reset_estop
        gate.setHostActive(false)
        assertFalse(gate.isArmed(8_050L))
        gate.resetEstop()
        gate.receiveHeartbeat(8_100L)
        assertFalse(gate.isArmed(8_100L))
        gate.setHostActive(true)
        gate.receiveHeartbeat(8_200L)
        assertTrue(gate.isArmed(8_200L))
    }

    @Test
    fun flightBlackboxRingBufferAndCsv() {
        val bb = FlightBlackbox(capacity = 4)
        for (i in 1..4) {
            bb.record(
                timestampMs = i * 20L,
                armed = true,
                telemetry =
                    PicoTelemetry(
                        pitchDeg = if (i == 4) 60f else i * 2f,
                        leftPwm = if (i == 3) 100f else 20f,
                        rightPwm = 20f,
                        crashed = i == 4,
                    ),
                phonePitchDeg = i * 2.1f,
            )
        }
        bb.record(
            timestampMs = 100L,
            armed = false,
            telemetry = PicoTelemetry(pitchDeg = 60f, crashed = true),
            phonePitchDeg = 60f,
        )
        assertEquals(listOf(40L, 60L, 80L, 100L), bb.snapshot().map { it.timestampMs })
        val summary = bb.summarize()
        assertEquals(4, summary.totalSamples)
        assertEquals(2, summary.armedSamples) // excludes crashed frame at 80L and disarmed at 100L
        assertEquals(2, summary.crashFrames)
        assertEquals(60f, summary.maxAbsPitchDeg, 1e-3f)
        assertTrue(summary.rmsArmedPitchDeg < 6f)
        assertTrue(summary.motorSaturationPct > 40f)
        assertEquals(6, bb.toCsv().lines().size)
    }

    @Test
    fun statusResponseSerializationPreservesDefaultsAndSnakeCase() {
        val original =
            StatusResponse(
                armed = true,
                estop = false,
                remainingSec = 8.5f,
                usb = true,
                pitch = -1.25f,
                phonePitch = -1.20f,
                leftPwm = 22.0f,
                rightPwm = 22.0f,
                crashed = false,
                tune = TuneSettings(), // default ki = 0.0f must still be emitted
                blackbox = BlackboxSummary(totalSamples = 12, rmsArmedPitchDeg = 1.4f, maxAbsPitchDeg = 3.1f),
            )
        val raw = DeadmanHttpServer.encodeStatusJson(original)
        assertTrue(raw.contains("\"remaining_s\":"))
        assertTrue(raw.contains("\"target_deg\":0.0"))
        assertTrue(raw.contains("\"ki\":0.0"))
        assertTrue(raw.contains("\"samples\":12"))

        val decoded = DeadmanHttpServer.json.decodeFromString<StatusResponse>(raw)
        assertEquals(original, decoded)
    }

    @Test
    fun phoneImuMathAvoidsPortraitGimbalLock() {
        val uprightR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, 1f, 0f)
        assertEquals(0f, PhoneImuMath.uprightPitchDegFromRotationMatrix(uprightR).value, 1e-3f)

        val rad15 = Math.toRadians(15.0)
        val leanFwdR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, cos(rad15).toFloat(), sin(rad15).toFloat())
        assertEquals(15f, PhoneImuMath.uprightPitchDegFromRotationMatrix(leanFwdR).value, 1e-2f)

        val leanBackR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, cos(rad15).toFloat(), -sin(rad15).toFloat())
        assertEquals(-15f, PhoneImuMath.uprightPitchDegFromRotationMatrix(leanBackR).value, 1e-2f)

        val rates = PhoneImuMath.uprightRatesDpsFromGyro(-1.0f, 0.5f)
        assertTrue(rates.pitchRateDps > 57f)
        assertTrue(rates.yawRateDps < -28f)
    }

    /* NEXT ROUND (3.c & 4.b.5): HazardGrid & PicoDiagnostics tests preserved for Round 2
    @Test
    fun hazardGridBlocksCloseObstacleAndSteersAroundMidObstacle() {
        val grid = HazardGrid()
        grid.markWorldHazard(0.30f, 0.0f, nowMs = 100L)
        val blocked = grid.filterDrive(0.5f, 0f, 0f, 0f, 0f, nowMs = 150L)
        assertTrue(blocked.blocked)
        assertEquals(0f, blocked.velocity, 1e-4f)
    }
    */
}
