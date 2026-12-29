package info.benjaminhill.balancescooter.vision

/* NEXT ROUND (3.b): YOLOE-11s FP16 TFLite 4 Hz floor-hazard detector (preserved for Round 2)
import android.content.Context
import android.media.Image
import android.os.SystemClock
import android.util.Log
import org.tensorflow.lite.Interpreter
import java.io.File
import java.io.FileInputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.channels.FileChannel
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Throttled TFLite runner for exported `yoloe-11s-hazard-fp16.tflite` (27 MB) with RepRTA
 * hazard text prompts folded at export time (boxes, cords, socks, toys, rug/stair edges).
 *
 * Respects Pixel 4 thermal & memory rules from `pixel4vison`:
 * - STRATEGY_KEEP_ONLY_LATEST via [busy] atomic gate (never queues frames).
 * - Throttled to ~4 Hz (`minIntervalMs = 250`) so ARCore 6-DoF VIO stays smooth.
 * - Logcat throttled to once every 5 seconds.
 */
class YoloeHazardDetector(
    context: Context,
    modelAssetOrFileName: String = "yoloe_11s_hazard_fp16.tflite",
    private val inputSize: Int = 320,
    private val minIntervalMs: Long = 250L,
) : AutoCloseable {
    private val busy = AtomicBoolean(false)
    private var lastRunMs = 0L
    private var lastLogMs = 0L
    private val interpreter: Interpreter? = loadInterpreterIfPresent(context, modelAssetOrFileName)
    private val inputBuffer: ByteBuffer =
        ByteBuffer.allocateDirect(4 * inputSize * inputSize * 3).order(ByteOrder.nativeOrder())

    val isModelLoaded: Boolean get() = interpreter != null

    fun maybeDetectOnArFrame(
        arCpuImage: Image,
        labels: List<String> = DEFAULT_HAZARD_PROMPTS,
        confidenceThreshold: Float = 0.35f,
    ): List<HazardBox2D> {
        val activeInterpreter = interpreter ?: return emptyList()
        val now = SystemClock.elapsedRealtime()
        if (now - lastRunMs < minIntervalMs) return emptyList()
        if (!busy.compareAndSet(false, true)) return emptyList()

        try {
            lastRunMs = now
            fillRgbInputFromYuv420(arCpuImage, inputBuffer, inputSize)

            // Standard Ultralytics YOLO11/YOLOE TFLite export shape: [1, 4 + numClasses, numAnchors]
            val outShape = activeInterpreter.getOutputTensor(0).shape() // e.g. [1, 4+C, 2100]
            if (outShape.size != 3) return emptyList()
            val channels = outShape[1]
            val anchors = outShape[2]
            val output = Array(1) { Array(channels) { FloatArray(anchors) } }

            activeInterpreter.run(inputBuffer, output)

            val detections = mutableListOf<HazardBox2D>()
            val numClasses = (channels - 4).coerceAtLeast(1)
            for (a in 0 until anchors) {
                var bestClass = 0
                var bestScore = 0f
                for (c in 0 until numClasses) {
                    val s = output[0][4 + c][a]
                    if (s > bestScore) {
                        bestScore = s
                        bestClass = c
                    }
                }
                if (bestScore >= confidenceThreshold) {
                    val cx = normalizeCoord(output[0][0][a], inputSize)
                    val cy = normalizeCoord(output[0][1][a], inputSize)
                    val h = normalizeCoord(output[0][3][a], inputSize)
                    detections += HazardBox2D(
                        label = labels.getOrElse(bestClass) { "hazard_$bestClass" },
                        confidence = bestScore,
                        normCenterX = cx.coerceIn(0f, 1f),
                        normBottomY = (cy + h * 0.5f).coerceIn(0f, 1f),
                    )
                }
            }

            if (now - lastLogMs > 5_000L) {
                lastLogMs = now
                Log.i(TAG, "YOLOE scan ok: ${detections.size} floor hazards above $confidenceThreshold")
            }
            return detections
        } finally {
            busy.set(false)
        }
    }

    override fun close() {
        interpreter?.close()
    }

    private fun normalizeCoord(v: Float, size: Int): Float = if (v > 1.5f) v / size.toFloat() else v

    private fun fillRgbInputFromYuv420(image: Image, dst: ByteBuffer, targetSize: Int) {
        dst.rewind()
        val yPlane = image.planes[0]
        val yBuf = yPlane.buffer
        val yRowStride = yPlane.rowStride
        val srcW = image.width
        val srcH = image.height

        // Fast luma-replicated grayscale feed keeps CPU memory bandwidth tiny on Snapdragon 855;
        // swap for full YUV->RGB shader/NEON path once model weights are dropped into assets/.
        for (ty in 0 until targetSize) {
            val sy = (ty * srcH) / targetSize
            val rowOffset = sy * yRowStride
            for (tx in 0 until targetSize) {
                val sx = (tx * srcW) / targetSize
                val luma = (yBuf.get(rowOffset + sx).toInt() and 0xFF) / 255.0f
                dst.putFloat(luma)
                dst.putFloat(luma)
                dst.putFloat(luma)
            }
        }
        dst.rewind()
    }

    private fun loadInterpreterIfPresent(context: Context, name: String): Interpreter? {
        val opts = Interpreter.Options().apply { setNumThreads(2) }
        return runCatching {
            context.assets.openFd(name).use { afd ->
                FileInputStream(afd.fileDescriptor).channel.use { ch ->
                    val mapped = ch.map(FileChannel.MapMode.READ_ONLY, afd.startOffset, afd.declaredLength)
                    Interpreter(mapped, opts)
                }
            }
        }.recoverCatching {
            val external = File(context.filesDir, name)
            if (!external.exists()) return null
            Interpreter(external, opts)
        }.getOrNull()
    }

    companion object {
        private const val TAG = "YoloeHazardDetector"
        val DEFAULT_HAZARD_PROMPTS = listOf(
            "cardboard box",
            "cable or cord",
            "shoe or sock",
            "toy on floor",
            "rug edge",
            "stair drop-off",
            "pet mess",
        )
    }
}
*/

