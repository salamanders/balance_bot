package info.benjaminhill.balancescooter.vision

/* NEXT ROUND (3.a): ARCore 6-DoF VIO SLAM + DepthMode.AUTOMATIC session helper (preserved for Round 2)
import android.content.Context
import android.os.SystemClock
import android.util.Log
import com.google.ar.core.Config
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import kotlin.math.atan2

/**
 * Lightweight headless/GL-backed ARCore 6-DoF VIO SLAM helper for Pixel 4.
 * Extracts robot `(x, z, yaw)` in the room frame and feeds CPU camera frames
 * (`acquireCameraImage()`) into [YoloeHazardDetector] -> [HazardGrid].
 */
class ArCoreSessionHelper(
    private val context: Context,
    private val detector: YoloeHazardDetector,
    private val hazardGrid: HazardGrid,
) : AutoCloseable {
    private var session: Session? = null

    var robotX: Float = 0f
        private set
    var robotZ: Float = 0f
        private set
    var robotYawRad: Float = 0f
        private set
    var trackingActive: Boolean = false
        private set

    fun tryOpenSession(): Boolean {
        if (session != null) return true
        return runCatching {
            val s = Session(context)
            val cfg = Config(s).apply {
                updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
                planeFindingMode = Config.PlaneFindingMode.HORIZONTAL
                focusMode = Config.FocusMode.AUTO
                if (s.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) {
                    depthMode = Config.DepthMode.AUTOMATIC
                }
            }
            s.configure(cfg)
            s.resume()
            session = s
            true
        }.onFailure { e ->
            Log.w(TAG, "ARCore session unavailable: ${e.message}")
        }.getOrDefault(false)
    }

    fun updateFrame() {
        val activeSession = session ?: return
        val frame = runCatching { activeSession.update() }.getOrNull() ?: return
        val camera = frame.camera
        trackingActive = (camera.trackingState == TrackingState.TRACKING)
        if (!trackingActive) return

        val pose = camera.displayOrientedPose
        robotX = pose.tx()
        robotZ = pose.tz()
        val zAxis = pose.zAxis // ARCore camera looks along -Z
        robotYawRad = atan2(-zAxis[2].toDouble(), -zAxis[0].toDouble()).toFloat()

        // Run throttled YOLOE-11s floor-hazard check on ARCore's own CPU image (always close Image!)
        runCatching {
            frame.acquireCameraImage().use { cpuImg ->
                val boxes = detector.maybeDetectOnArFrame(cpuImg)
                val now = SystemClock.elapsedRealtime()
                for (box in boxes) {
                    hazardGrid.projectBoxToFloorAndMark(
                        robotX = robotX,
                        robotZ = robotZ,
                        robotYawRad = robotYawRad,
                        box = box,
                        nowMs = now,
                    )
                }
            }
        }
    }

    fun pause() {
        runCatching { session?.pause() }
        trackingActive = false
    }

    override fun close() {
        pause()
        runCatching { session?.close() }
        session = null
    }

    companion object {
        private const val TAG = "ArCoreSessionHelper"
    }
}
*/

