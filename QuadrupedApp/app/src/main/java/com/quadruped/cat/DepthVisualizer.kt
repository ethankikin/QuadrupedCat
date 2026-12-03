package com.quadruped.cat

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import java.nio.ShortBuffer
import kotlin.math.pow

/** Renders an ARCore DEPTH16 image as a colour map: red = near, blue = far, black = unknown. */
object DepthVisualizer {
    private const val NEAR_MM = 300f
    private const val FAR_MM = 5000f
    private const val NEAR_BIAS = 0.4f   // 1 = linear, 0.5 = sqrt, smaller = more near-range detail

    /** Share of pixels (0..1) in the last rendered frame that ARCore was confident about. */
    @Volatile var lastConfidentFraction = 0f; private set
    /** Share of pixels that had any depth value at all (confident or not). */
    @Volatile var lastValidFraction = 0f; private set

    fun render(
        depth: ShortBuffer, width: Int, height: Int, rowStrideShorts: Int,
        minConfidence: Float = DepthPlanner.DEFAULT_MIN_CONFIDENCE,
    ): Bitmap {
        val px = IntArray(width * height)
        val hsv = floatArrayOf(0f, 1f, 1f)
        var confident = 0
        var valid = 0
        for (y in 0 until height) {
            for (x in 0 until width) {
                val v = depth.get(y * rowStrideShorts + x).toInt() and 0xFFFF
                val mm = v and 0x1FFF
                val conf = DepthPlanner.confidence(v shr 13)
                if (mm == 0) { px[y * width + x] = Color.BLACK; continue }
                valid++
                // exponent < 1 stretches the near range: more colour change close up.
                val t = ((mm - NEAR_MM) / (FAR_MM - NEAR_MM)).coerceIn(0f, 1f).pow(NEAR_BIAS)
                hsv[0] = 240f * t
                if (conf < minConfidence) {
                    // ARCore is unsure about this pixel: still show its depth, but dark.
                    hsv[1] = 0.45f; hsv[2] = 0.30f
                } else {
                    confident++
                    hsv[1] = 1f; hsv[2] = 1f
                }
                px[y * width + x] = Color.HSVToColor(hsv)
            }
        }
        lastConfidentFraction = confident / (width * height).toFloat()
        lastValidFraction = valid / (width * height).toFloat()
        val bmp = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888)
        bmp.setPixels(px, 0, width, 0, 0, width, height)

        // Outline the band and thirds the planner uses.
        val paint = Paint().apply { color = Color.WHITE; style = Paint.Style.STROKE; strokeWidth = 1f }
        val c = Canvas(bmp)
        val top = height * DepthPlanner.BAND_TOP
        val bottom = height * DepthPlanner.BAND_BOTTOM
        c.drawRect(0f, top, width - 1f, bottom, paint)
        c.drawLine(width / 3f, top, width / 3f, bottom, paint)
        c.drawLine(2f * width / 3f, top, 2f * width / 3f, bottom, paint)
        return bmp
    }
}
