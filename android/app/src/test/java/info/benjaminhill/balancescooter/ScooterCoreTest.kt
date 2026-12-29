package info.benjaminhill.balancescooter

import info.benjaminhill.balancescooter.protocol.PicoProtocol
import info.benjaminhill.balancescooter.protocol.SafetyGate
import info.benjaminhill.balancescooter.vision.HazardBox2D
import info.benjaminhill.balancescooter.vision.HazardGrid
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ScooterCoreTest {
    @Test
    fun protocolRoundTrip() {
        val cmd = PicoProtocol.formatCommand(0.25f, -0.5f, armed = true, phonePitchDeg = 1.5f)
        assertEquals("CMD,0.250,-0.500,1,1.50\n", cmd)

        val tel = PicoProtocol.parseTelemetry("TEL,2.35,-12.40,0.50,24.5,23.0,1,0,2")
        assertNotNull(tel)
        assertEquals(2.35f, tel!!.pitchDeg, 1e-3f)
        assertTrue(tel.driversEnabled)
        assertFalse(tel.crashed)
        assertEquals(2L, tel.imuErrors)
    }

    @Test
    fun safetyGateEnforcesDeadmanAndTrialBudget() {
        val gate = SafetyGate(deadmanTimeoutMs = 500L, maxTrialDurationMs = 4_000L)
        assertFalse(gate.isArmed(0L))

        gate.receiveHeartbeat(1_000L)
        assertTrue(gate.isArmed(1_200L))
        // Deadman expires > 500 ms without heartbeat
        assertFalse(gate.isArmed(1_600L))

        // Re-arm and keep heartbeating every 300 ms past 4s trial budget -> auto-disarms!
        for (t in 2_000L..5_900L step 300L) {
            gate.receiveHeartbeat(t)
        }
        assertTrue(gate.isArmed(5_900L))
        gate.receiveHeartbeat(6_100L)
        assertFalse(gate.isArmed(6_100L))

        // E-Stop blocks heartbeats until explicitly reset
        gate.triggerEstop()
        gate.receiveHeartbeat(7_000L)
        assertFalse(gate.isArmed(7_000L))
        gate.resetEstop()
        gate.receiveHeartbeat(8_000L)
        assertTrue(gate.isArmed(8_000L))
    }

    @Test
    fun hazardGridBlocksCloseObstacleAndSteersAroundMidObstacle() {
        val grid = HazardGrid()
        // Close obstacle directly ahead at 0.30 m -> stops forward motion
        grid.markWorldHazard(0.30f, 0.0f, nowMs = 100L)
        val blocked = grid.filterDrive(
            requestedVelocity = 0.5f,
            requestedTurn = 0f,
            robotX = 0f,
            robotZ = 0f,
            robotYawRad = 0f,
            nowMs = 150L,
        )
        assertTrue(blocked.blocked)
        assertEquals(0f, blocked.velocity, 1e-4f)

        // Projection sanity check for a floor box near bottom-right of frame
        val grid2 = HazardGrid()
        val hit = grid2.projectBoxToFloorAndMark(
            robotX = 0f,
            robotZ = 0f,
            robotYawRad = 0f,
            box = HazardBox2D("cable", 0.8f, normCenterX = 0.65f, normBottomY = 0.75f),
            nowMs = 200L,
        )
        assertNotNull(hit)
        val steered = grid2.filterDrive(0.4f, 0f, 0f, 0f, 0f, nowMs = 210L)
        // Obstacle on right -> steers left (negative turnRate)
        assertTrue(steered.turnRate < 0f)
    }

    @Test
    fun diagnosticsWarningsAndBlackboxSummary() {
        val mapCmd = info.benjaminhill.balancescooter.protocol.PicoProtocol.formatMap(
            info.benjaminhill.balancescooter.protocol.MapSettings(invertPitch = true, swapLeftRight = true),
        )
        assertEquals("MAP,1,0,0,0,1\n", mapCmd)

        val diag = PicoProtocol.parseDiagnostics("DIAG,1,0x68,0.99,1,2,0,1,0,3,1,0,14.5,0.2")
        assertNotNull(diag)
        assertTrue(diag!!.imuOnline)
        assertEquals("0x68", diag.whoAmIHex)
        assertTrue(diag.drvFaultLatched)
        assertTrue(diag.imuSignMismatch)
        val warnings = diag.humanWarnings(usbConnected = true)
        assertTrue(warnings.any { it.contains("DRV8833") })
        assertTrue(warnings.any { it.contains("--inv-pitch 1") })
        assertTrue(warnings.any { it.contains("Right motor") })

        val bb = info.benjaminhill.balancescooter.safety.FlightBlackbox(capacity = 3)
        for (i in 1..4) {
            bb.record(
                timestampMs = i * 20L,
                armed = true,
                telemetry = info.benjaminhill.balancescooter.protocol.PicoTelemetry(
                    pitchDeg = i * 2f,
                    leftPwm = if (i == 4) 100f else 20f,
                    rightPwm = 20f,
                ),
                phonePitchDeg = i * 2.1f,
            )
        }
        val summary = bb.summarize()
        assertEquals(3, summary.totalSamples) // Ring buffer wrapped cleanly at capacity 3
        assertEquals(8f, summary.maxAbsPitchDeg, 1e-3f)
        assertTrue(summary.motorSaturationPct > 30f)
        assertTrue(bb.toCsv().lines().size == 5) // Header + 3 rows + trailing empty after \n
    }

    @Test
    fun phoneImuMathAvoidsPortraitGimbalLockAndCleanFallbackDiag() {
        // Perfectly upright portrait phone: world skyward = +Y_device (R[7]=1, R[8]=0) -> 0 deg
        val uprightR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, 1f, 0f)
        assertEquals(0f, info.benjaminhill.balancescooter.protocol.PhoneImuMath.uprightPitchDegFromRotationMatrix(uprightR), 1e-3f)

        // Leaning +15 deg forward toward rear camera (-Z): R[7]=cos(15), R[8]=+sin(15)
        val rad15 = Math.toRadians(15.0)
        val leanFwdR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, kotlin.math.cos(rad15).toFloat(), kotlin.math.sin(rad15).toFloat())
        assertEquals(15f, info.benjaminhill.balancescooter.protocol.PhoneImuMath.uprightPitchDegFromRotationMatrix(leanFwdR), 1e-2f)

        // Leaning -15 deg backward toward screen (+Z): R[8]=-sin(15) (distinguishes +/- unlike getOrientation!)
        val leanBackR = floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, kotlin.math.cos(rad15).toFloat(), -kotlin.math.sin(rad15).toFloat())
        assertEquals(-15f, info.benjaminhill.balancescooter.protocol.PhoneImuMath.uprightPitchDegFromRotationMatrix(leanBackR), 1e-2f)

        // Falling forward rotates around -X_device -> negative wxRadS yields positive pitchRateDps
        val (pRate, yRate) = info.benjaminhill.balancescooter.protocol.PhoneImuMath.uprightRatesDpsFromGyro(-1.0f, 0.5f)
        assertTrue(pRate > 57f)
        assertTrue(yRate < -28f)

        // 6-field CMD format
        val fullCmd = PicoProtocol.formatCommand(0f, 0f, true, 3.25f, 12.4f, -1.5f)
        assertEquals("CMD,0.000,0.000,1,3.25,12.40,-1.50\n", fullCmd)

        // Phone-IMU fallback (imuSource=2) produces ZERO missing-MPU6050 warnings!
        val phoneDiag = PicoProtocol.parseDiagnostics("DIAG,0,0x00,0.00,0,0,0,0,0,0,0,0,0.0,0.0,2")
        assertNotNull(phoneDiag)
        assertEquals("phone_usb", phoneDiag!!.imuSourceLabel)
        assertTrue(phoneDiag.humanWarnings(usbConnected = true).isEmpty())
    }
}

