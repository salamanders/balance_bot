package info.benjaminhill.balancescooter.vision

/* NEXT ROUND (3.c): 2D floor HazardGrid (10 cm occupancy cells, pinhole raycast, auto-stop & steer)
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin

data class HazardBox2D(
    val label: String,
    val confidence: Float,
    val normCenterX: Float, // [0..1] across camera frame
    val normBottomY: Float, // [0..1] bottom of box touching floor
)

data class DriveAdvice(
    val velocity: Float,
    val turnRate: Float,
    val blocked: Boolean,
    val nearestHazardMeters: Float?,
)

/**
 * Lightweight 2D floor hazard occupancy map (10 cm cells) fed by ARCore 6-DoF pose
 * and YOLOE-11s hazard detections projected onto the floor plane.
 */
class HazardGrid(
    private val cellSizeMeters: Float = 0.10f,
    private val decayMs: Long = 8_000L,
) {
    private val cells = HashMap<Long, Long>()

    @Synchronized
    fun markWorldHazard(xMeters: Float, zMeters: Float, nowMs: Long) {
        cells[packCell(toIndex(xMeters), toIndex(zMeters))] = nowMs
    }

    /**
     * Pinhole floor-plane raycast fallback when an ARCore depth hit isn't available yet:
     * assumes camera mounted at [cameraHeightMeters] pitched downward by [cameraTiltDownRad].
     */
    @Synchronized
    fun projectBoxToFloorAndMark(
        robotX: Float,
        robotZ: Float,
        robotYawRad: Float,
        box: HazardBox2D,
        nowMs: Long,
        cameraHeightMeters: Float = 0.28f,
        cameraTiltDownRad: Float = 0.30f, // ~17 deg downward tilt
        verticalFovRad: Float = 0.95f,
        horizontalFovRad: Float = 1.20f,
    ): Pair<Float, Float>? {
        val rayPitchDown = cameraTiltDownRad + (box.normBottomY - 0.5f) * verticalFovRad
        if (rayPitchDown <= 0.05f) return null // Above horizon
        val forwardDist = (cameraHeightMeters / kotlin.math.tan(rayPitchDown.toDouble())).toFloat()
        if (forwardDist !in 0.12f..3.5f) return null

        val lateralAngle = (box.normCenterX - 0.5f) * horizontalFovRad
        val lateralOffset = forwardDist * kotlin.math.tan(lateralAngle.toDouble()).toFloat()

        // Robot local frame (+forward along yaw, +right perpendicular) -> world (x, z)
        val worldX = robotX + forwardDist * cos(robotYawRad) - lateralOffset * sin(robotYawRad)
        val worldZ = robotZ + forwardDist * sin(robotYawRad) + lateralOffset * cos(robotYawRad)
        markWorldHazard(worldX, worldZ, nowMs)
        return worldX to worldZ
    }

    @Synchronized
    fun filterDrive(
        requestedVelocity: Float,
        requestedTurn: Float,
        robotX: Float,
        robotZ: Float,
        robotYawRad: Float,
        nowMs: Long,
        stopDistMeters: Float = 0.45f,
        avoidDistMeters: Float = 1.10f,
    ): DriveAdvice {
        pruneExpired(nowMs)
        var nearest: Float? = null
        var steerBias = 0f

        val cosYaw = cos(robotYawRad)
        val sinYaw = sin(robotYawRad)

        for ((key, _) in cells) {
            val wx = (unpackX(key) + 0.5f) * cellSizeMeters
            val wz = (unpackZ(key) + 0.5f) * cellSizeMeters
            val dx = wx - robotX
            val dz = wz - robotZ

            // Transform into robot body coordinates (forward, right)
            val forward = dx * cosYaw + dz * sinYaw
            val right = -dx * sinYaw + dz * cosYaw
            if (forward <= 0f || kotlin.math.abs(right) > 0.45f) continue

            val dist = hypot(forward, right)
            if (nearest == null || dist < nearest) nearest = dist

            if (dist < avoidDistMeters) {
                // Hazard on right (+right) -> bias turn left (-); hazard on left -> bias right (+)
                val weight = (avoidDistMeters - dist) / avoidDistMeters
                steerBias += if (right >= 0f) -weight else weight
            }
        }

        if (nearest != null && nearest < stopDistMeters && requestedVelocity > 0f) {
            val escapeTurn = if (steerBias != 0f) steerBias.coerceIn(-0.6f, 0.6f) else 0.4f
            return DriveAdvice(0f, escapeTurn, blocked = true, nearestHazardMeters = nearest)
        }

        val blendedTurn = (requestedTurn + steerBias * 0.5f).coerceIn(-1f, 1f)
        return DriveAdvice(
            velocity = requestedVelocity.coerceIn(-1f, 1f),
            turnRate = blendedTurn,
            blocked = false,
            nearestHazardMeters = nearest,
        )
    }

    @Synchronized
    fun activeCellCount(nowMs: Long): Int {
        pruneExpired(nowMs)
        return cells.size
    }

    private fun pruneExpired(nowMs: Long) {
        val iter = cells.entries.iterator()
        while (iter.hasNext()) {
            val entry = iter.next()
            if (nowMs - entry.value > decayMs) iter.remove()
        }
    }

    private fun toIndex(meters: Float): Int = floor(meters / cellSizeMeters).toInt()
    private fun packCell(ix: Int, iz: Int): Long = (ix.toLong() shl 32) or (iz.toLong() and 0xFFFFFFFFL)
    private fun unpackX(key: Long): Int = (key shr 32).toInt()
    private fun unpackZ(key: Long): Int = key.toInt()
}
*/

