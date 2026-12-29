package info.benjaminhill.balancescooter

import info.benjaminhill.balancescooter.protocol.PhoneImuMath
import info.benjaminhill.balancescooter.protocol.PicoProtocol
import info.benjaminhill.balancescooter.protocol.PicoTelemetry
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.protocol.TuneSettings
import info.benjaminhill.balancescooter.safety.BlackboxSummary
import info.benjaminhill.balancescooter.safety.DeadmanHttpServer
import info.benjaminhill.balancescooter.safety.FlightBlackbox
import info.benjaminhill.balancescooter.safety.StatusResponse
import kotlin.math.cos
import kotlin.math.sin
import kotlin.time.Duration.Companion.milliseconds
import kotlin.time.Duration.Companion.seconds
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ScooterCoreTest {
    @Test
    fun protocolRoundTrip() {
        val cmd = PicoProtocol.formatCommand(0f, 0f, armed = true, phonePitchDeg = 3.25f, phonePitchRateDps = 12.4f, phoneYawRateDps = -1.5f)
        assertEquals("CMD,0.000,0.000,1,3.25,12.40,-1.50\n", cmd)

        val tel = PicoProtocol.parseTelemetry("TEL,2.35,-12.40,0.50,24.5,24.5,1,0,0")
        assertNotNull(tel)
        assertEquals(2.35f, tel!!.pitchDeg, 1e-3f)
        assertTrue(tel.driversEnabled)
        assertFalse(tel.crashed)
    }

    @Test
    fun safetyGateEnforcesDeadmanAndTrialBudget() {
        val gate = SafetyGate(deadmanTimeout = 500.milliseconds, maxTrialDuration = 4.seconds)
        assertFalse(gate.isArmed(0L))

        gate.receiveHeartbeat(1_000L)
        assertTrue(gate.isArmed(1_200L))
        assertFalse(gate.isArmed(1_600L))

        for (t in 2_000L..5_900L step 300L) {
            gate.receiveHeartbeat(t)
        }
        assertTrue(gate.isArmed(5_900L))
        gate.receiveHeartbeat(6_100L)
        assertFalse(gate.isArmed(6_100L))

        gate.triggerEstop()
        gate.receiveHeartbeat(7_000L)
        assertFalse(gate.isArmed(7_000L))
        gate.resetEstop()
        gate.receiveHeartbeat(8_000L)
        assertTrue(gate.isArmed(8_000L))
    }

    @Test
    fun flightBlackboxRingBufferAndCsv() {
        val bb = FlightBlackbox(capacity = 3)
        for (i in 1..4) {
            bb.record(
                timestampMs = i * 20L,
                armed = true,
                telemetry = PicoTelemetry(
                    pitchDeg = i * 2f,
                    leftPwm = if (i == 4) 100f else 20f,
                    rightPwm = 20f,
                ),
                phonePitchDeg = i * 2.1f,
            )
        }
        assertEquals(listOf(40L, 60L, 80L), bb.snapshot().map { it.timestampMs })
        val summary = bb.summarize()
        assertEquals(3, summary.totalSamples)
        assertEquals(8f, summary.maxAbsPitchDeg, 1e-3f)
        assertTrue(summary.motorSaturationPct > 30f)
        assertEquals(5, bb.toCsv().lines().size)
    }

    @Test
    fun statusResponseSerializationPreservesDefaultsAndSnakeCase() {
        val original = StatusResponse(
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
        assertEquals(0f, PhoneImuMath.uprightPitchDegFromRotationMatrix(uprightR), 1e-3f)

        val rad15 = Math.toRadians(15.0)
        val leanFwdR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, cos(rad15).toFloat(), sin(rad15).toFloat())
        assertEquals(15f, PhoneImuMath.uprightPitchDegFromRotationMatrix(leanFwdR), 1e-2f)

        val leanBackR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, cos(rad15).toFloat(), -sin(rad15).toFloat())
        assertEquals(-15f, PhoneImuMath.uprightPitchDegFromRotationMatrix(leanBackR), 1e-2f)

        val (pRate, yRate) = PhoneImuMath.uprightRatesDpsFromGyro(-1.0f, 0.5f)
        assertTrue(pRate > 57f)
        assertTrue(yRate < -28f)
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
