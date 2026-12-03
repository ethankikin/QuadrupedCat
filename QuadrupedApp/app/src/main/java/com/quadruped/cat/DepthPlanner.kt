package com.quadruped.cat

import java.nio.ShortBuffer

/** Body velocity command, each component in [-1, 1]. */
data class Command(val vx: Float, val vy: Float, val wz: Float) {
    companion object { val STOP = Command(0f, 0f, 0f) }
}

/**
 * Reactive obstacle avoidance from an ARCore DEPTH16 image.
 * Assumes the phone is mounted in landscape facing forward, so image columns map left-to-right.
 * Splits a horizontal band into left/centre/right and steers toward the freer side.
 */
class DepthPlanner(
    private val stopDistM: Float = 0.45f,
    private val slowDistM: Float = 1.2f,
    private val minConfidence: Float = DEFAULT_MIN_CONFIDENCE,
) {
    companion object {
        const val BAND_TOP = 0.35f
        const val BAND_BOTTOM = 0.75f
        const val DEFAULT_MIN_CONFIDENCE = 0.3f
        /** A pixel is floor if it is farther than this fraction of the expected floor depth. */
        const val FLOOR_TOLERANCE = 0.75f
        /** Distance (mm) assigned to floor pixels: effectively "nothing in the way". */
        const val FREE_MM = 4000
        /** How long the last real clearance reading is kept when the depth drops out. */
        const val HOLD_MS = 1500L

        /** DEPTH16 confidence from the top 3 bits: 0 = 100%, 1 = 0%, 2..7 = (n-1)/7. */
        fun confidence(raw3: Int): Float = when (raw3) {
            0 -> 1f
            1 -> 0f
            else -> (raw3 - 1) / 7f
        }
    }

    /** Last computed sector clearances in metres (0 = unknown); for display. */
    var lastLeft = 0f; private set
    var lastCentre = 0f; private set
    var lastRight = 0f; private set

    // Per-row z-depth (mm) at which the floor would appear, or 0 if that row can't see the floor.
    private var floorDepthMm = FloatArray(0)

    /**
     * @param depth the plane buffer of a DEPTH16 image (little-endian shorts).
     * @param focalYPerHeight camera vertical focal length divided by the camera image height
     *        (from ARCore's image intrinsics); 0 disables floor rejection.
     */
    fun plan(
        depth: ShortBuffer, width: Int, height: Int, rowStrideShorts: Int,
        focalYPerHeight: Float = 0f,
    ): Command {
        buildFloorTable(height, focalYPerHeight)
        val y0 = (height * BAND_TOP).toInt()
        val y1 = (height * BAND_BOTTOM).toInt()
        val third = width / 3

        val left = sectorClearance(depth, 0, third, y0, y1, rowStrideShorts)
        val centre = sectorClearance(depth, third, 2 * third, y0, y1, rowStrideShorts)
        val right = sectorClearance(depth, 2 * third, width, y0, y1, rowStrideShorts)
        // Depth from a phone camera drops out often (little parallax while standing still). Rather
        // than read "no data" as blocked, keep the last real reading of each sector for a moment.
        val now = android.os.SystemClock.elapsedRealtime()
        val raw = floatArrayOf(left, centre, right)
        for (i in 0 until 3) {
            if (raw[i] > 0f) { heldValue[i] = raw[i]; heldMs[i] = now }
            else if (now - heldMs[i] < HOLD_MS) raw[i] = heldValue[i]
        }
        val l = raw[0]; val c = raw[1]; val r = raw[2]
        lastLeft = l; lastCentre = c; lastRight = r

        // Depth that has been unknown for longer than the hold time is treated as blocked.
        if (c < stopDistM) {
            // Blocked: turn in place toward the side with more room.
            val dir = if (l >= r) 1f else -1f
            return Command(0f, 0f, 0.7f * dir)
        }
        val speed = ((c - stopDistM) / (slowDistM - stopDistM)).coerceIn(0.3f, 1f)
        val steer = ((l - r) / maxOf(l, r, 0.1f)).coerceIn(-1f, 1f)
        return Command(speed, 0f, 0.5f * steer)
    }

    private val heldValue = FloatArray(3)
    private val heldMs = LongArray(3)

    /**
     * For every image row, the z-depth at which the flat floor would be seen. A ray t = (row -
     * centre) / focal below the optical axis, with the camera pitched down by theta, drops
     * t*cos(theta) + sin(theta) per unit of z, so it meets the floor at z = height / that.
     */
    private fun buildFloorTable(height: Int, focalYPerHeight: Float) {
        if (floorDepthMm.size != height) floorDepthMm = FloatArray(height)
        val focalPx = focalYPerHeight * height
        val theta = Math.toRadians(RobotConfig.CAM_PITCH_DOWN_DEG.toDouble())
        for (row in 0 until height) {
            floorDepthMm[row] = 0f
            if (focalPx <= 0f) continue
            val t = (row + 0.5f - height / 2f) / focalPx
            val drop = t * Math.cos(theta).toFloat() + Math.sin(theta).toFloat()
            if (drop > 0.05f) floorDepthMm[row] = RobotConfig.CAM_HEIGHT_STAND / drop
        }
    }

    /**
     * 20th-percentile distance in metres of valid, confident pixels in the sector. Pixels that
     * lie on the floor (at, or beyond, the expected floor depth for their row) count as free
     * space rather than as obstacles.
     */
    private fun sectorClearance(
        d: ShortBuffer, x0: Int, x1: Int, y0: Int, y1: Int, stride: Int,
    ): Float {
        val samples = ArrayList<Int>()
        var y = y0
        while (y < y1) {
            val floorMm = floorDepthMm[y]
            var x = x0
            while (x < x1) {
                val v = d.get(y * stride + x).toInt() and 0xFFFF
                val mm = v and 0x1FFF
                val conf = confidence(v shr 13)
                if (mm > 0 && conf >= minConfidence) {
                    samples.add(if (floorMm > 0f && mm > FLOOR_TOLERANCE * floorMm) FREE_MM else mm)
                }
                x += 2
            }
            y += 2
        }
        if (samples.size < 20) return 0f
        samples.sort()
        return samples[samples.size / 5] / 1000f
    }
}
