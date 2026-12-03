package com.quadruped.cat

import android.graphics.Bitmap
import android.graphics.Color
import java.nio.ShortBuffer

/**
 * Finds a step (a raised floor edge) in front of the robot that is higher than a normal stride
 * can lift a foot over.
 *
 * Every confident depth pixel is turned into a point in front of the robot using the camera's
 * mounting height and pitch, giving its height above the floor and how far ahead it is. Pixels in
 * a corridor the width of the robot, between [NEAR_MM] and [FAR_MM] ahead, are grouped into
 * distance bins; the nearest bin whose typical height is above [STEP_MIN_MM] (and not so tall
 * that it is a wall, which [DepthPlanner] handles) is reported as a step.
 *
 * Depth from a single phone camera is noisy and has its own bias, so [requestCalibration]
 * (robot standing on flat floor, nothing ahead) measures and removes the floor's average height.
 */
class StepDetector {
    companion object {
        /** Taller than the swing lift can clear, plus a margin for depth noise. */
        const val STEP_MIN_MM = RobotConfig.STEP_HEIGHT - 5f
        /** Above this it is a wall, not a step. */
        const val STEP_MAX_MM = 160f
        const val NEAR_MM = 100f
        const val FAR_MM = 600f
        const val BIN_MM = 50f
        /** Half-width of the strip that must be clear: the feet are 85 mm off the centreline. */
        const val CORRIDOR_HALF_MM = 120f
        /**
         * Walking is blocked when a step that is too tall to climb is nearer than this. It has to
         * be farther than the camera's blind zone (~40 cm) or it could never trigger.
         */
        const val STOP_MM = 450f
        /** The feet start lifting higher when a climbable step is nearer than this (camera to edge). */
        const val CLIMB_START_MM = 300f
        /** The step counts as passed this far behind the camera, so the rear legs have crossed it too. */
        const val PASSED_MM = 250f
        /** Near, confident pixels above the horizon in the middle third mean a tall obstacle. */
        const val TALL_NEAR_MM = 700f
        const val TALL_MIN_PIXELS = 12
        const val MIN_PIXELS = 10
        const val CONFIDENCE = 0.3f
    }

    /** A step is in the path (debounced over a few frames). */
    @Volatile var ahead = false; private set
    @Volatile var heightMm = 0f; private set
    @Volatile var distMm = 0f; private set
    /** Average height of the floor pixels as measured (should be ~0 after calibration), and their spread. */
    @Volatile var floorMedMm = 0f; private set
    @Volatile var noiseMm = 0f; private set
    @Volatile var pixelCount = 0; private set
    @Volatile var floorBiasMm = 0f; private set

    /** The detected step is low enough for the legs to step onto (see RobotConfig.CLIMB_MAX_MM). */
    val climbable: Boolean get() = ahead && heightMm <= RobotConfig.CLIMB_MAX_MM

    /** Something near fills the top-middle of the picture, above the horizon: too tall to step onto. */
    @Volatile var tall = false; private set

    // The camera cannot see the floor nearer than ~40 cm (it looks 10 deg down from 27 cm up), but
    // the feet reach the step edge only ~15 cm from it. So a climbable step is remembered, and its
    // distance counted down from the robot's own movement, until the robot has walked past it.
    @Volatile private var memActive = false
    @Volatile private var memHeight = 0f
    @Volatile private var memDist = 0f             // mm ahead of the camera now; negative = passed
    private var memDist0 = 0f
    private var memX = 0f
    private var memZ = 0f
    private var memDirX = 0f
    private var memDirZ = 0f
    private var memTracked = false
    private var memStampMs = 0L
    private var memLastMs = 0L

    /** Distance (mm) to the remembered step edge, or null if none is remembered. */
    val rememberedDistMm: Float? get() = if (memActive) memDist else null

    /**
     * Call once per frame after [update].
     * @param forwardSpeedMmS how fast the robot is walking forward (from its command), used when
     *        ARCore isn't tracking.
     */
    fun track(nowMs: Long, tracking: Boolean, px: Float, pz: Float, yawDeg: Float, forwardSpeedMmS: Float) {
        val yaw = Math.toRadians(yawDeg.toDouble())
        if (climbable) {                                   // seen right now: (re)start from the measurement
            memActive = true
            memHeight = heightMm; memDist = distMm; memDist0 = distMm
            memX = px; memZ = pz
            memDirX = Math.sin(yaw).toFloat(); memDirZ = (-Math.cos(yaw)).toFloat()
            memTracked = tracking
            memStampMs = nowMs; memLastMs = nowMs
            return
        }
        if (!memActive) return
        val dt = ((nowMs - memLastMs) / 1000f).coerceIn(0f, 0.5f)
        memLastMs = nowMs
        if (tracking && memTracked) {
            // distance walked along the heading the step was seen on, from ARCore's position (m -> mm)
            val walked = ((px - memX) * memDirX + (pz - memZ) * memDirZ) * 1000f
            memDist = memDist0 - walked
        } else {
            memDist -= forwardSpeedMmS * dt                // no position: dead-reckon from the command
            memDist0 = memDist; memX = px; memZ = pz; memTracked = tracking
        }
        if (memDist < -PASSED_MM || nowMs - memStampMs > 25_000L) memActive = false
    }

    /** A reachable step is just ahead (seen now or remembered): lift the feet higher and keep walking. */
    val climbing: Boolean get() =
        (climbable && distMm < CLIMB_START_MM) || (memActive && memDist < CLIMB_START_MM)

    /** Height (mm) of the step being climbed: the live measurement if there is one, else the remembered one. */
    val climbHeightMm: Float get() = if (climbable) heightMm else if (memActive) memHeight else 0f

    /**
     * True when the robot must not walk on: a step taller than it can climb is close, or a tall
     * obstacle is in the top-middle of the picture.
     */
    val blocking: Boolean get() = tall || (ahead && !climbable && distMm < STOP_MM)

    private var calibrateNext = false
    private var hits = 0
    private var misses = 0
    private var tallHits = 0
    private var tallMisses = 0
    private var stepPx = IntArray(0)
    private var stepPxCount = 0

    fun requestCalibration() { calibrateNext = true }

    fun clear() { ahead = false; hits = 0; misses = 0; stepPxCount = 0; tall = false; tallHits = 0; tallMisses = 0 }

    fun update(depth: ShortBuffer, w: Int, h: Int, rowStride: Int, focalYPerHeight: Float) {
        val focal = focalYPerHeight * h
        if (focal <= 0f) { clear(); return }
        val theta = Math.toRadians(RobotConfig.CAM_PITCH_DOWN_DEG.toDouble())
        val cosT = Math.cos(theta).toFloat()
        val sinT = Math.sin(theta).toFloat()
        val camH = RobotConfig.CAM_HEIGHT_STAND
        val centreY = RobotConfig.CAM_OFFSET_LEFT          // robot centreline is right of the camera
        val nBins = ((FAR_MM - NEAR_MM) / BIN_MM).toInt()
        val binH = Array(nBins) { ArrayList<Float>() }
        val binX = Array(nBins) { ArrayList<Float>() }
        val floorSamples = ArrayList<Float>()
        if (stepPx.size < 2 * 600) stepPx = IntArray(2 * 600)
        stepPxCount = 0
        val bias = floorBiasMm

        var tallPixels = 0
        var y = 0
        while (y < h) {
            val t = (y + 0.5f - h / 2f) / focal
            val drop = t * cosT + sinT                      // metres below the camera per metre of z-depth
            val fwd = cosT - t * sinT                       // metres ahead per metre of z-depth
            if (drop <= 0.05f) {
                // Rows looking at or above the horizon: anything close here is higher than the
                // camera, far too tall to step onto. Only the middle third counts (the path ahead).
                var x = w / 3
                while (x < 2 * w / 3) {
                    val v = depth.get(y * rowStride + x).toInt() and 0xFFFF
                    val mm = v and 0x1FFF
                    if (mm > 0 && mm < TALL_NEAR_MM && DepthPlanner.confidence(v shr 13) >= CONFIDENCE) tallPixels++
                    x += 2
                }
            }
            if (drop > 0.05f && fwd > 0.05f) {              // rows that look at or below the horizon
                var x = 0
                while (x < w) {
                    val v = depth.get(y * rowStride + x).toInt() and 0xFFFF
                    val mm = (v and 0x1FFF).toFloat()
                    if (mm > 0f && DepthPlanner.confidence(v shr 13) >= CONFIDENCE) {
                        val ahead = mm * fwd
                        val side = (x + 0.5f - w / 2f) / focal * mm
                        if (ahead >= NEAR_MM && ahead < FAR_MM && Math.abs(side - centreY) <= CORRIDOR_HALF_MM) {
                            val hgt = camH - mm * drop - bias
                            val b = ((ahead - NEAR_MM) / BIN_MM).toInt().coerceIn(0, nBins - 1)
                            binH[b].add(hgt); binX[b].add(ahead)
                            if (Math.abs(hgt) < 60f) floorSamples.add(hgt)
                            if (hgt >= STEP_MIN_MM && hgt <= STEP_MAX_MM && stepPxCount < 600) {
                                stepPx[2 * stepPxCount] = x; stepPx[2 * stepPxCount + 1] = y; stepPxCount++
                            }
                        }
                    }
                    x += 2
                }
            }
            y += 2
        }

        if (tallPixels >= TALL_MIN_PIXELS) { tallHits++; tallMisses = 0 } else { tallMisses++; tallHits = 0 }
        if (tallHits >= 2) tall = true else if (tallMisses >= 3) tall = false

        floorSamples.sort()
        if (floorSamples.size >= 30) {
            floorMedMm = floorSamples[floorSamples.size / 2]
            noiseMm = (floorSamples[floorSamples.size * 3 / 4] - floorSamples[floorSamples.size / 4]) / 2f
            if (calibrateNext) { floorBiasMm += floorMedMm; floorMedMm = 0f }
        }
        calibrateNext = false

        // Nearest distance bin whose median height is a step, and which the next bin confirms.
        var found = -1
        var foundH = 0f
        var foundX = 0f
        var pixels = 0
        for (i in 0 until nBins) {
            if (binH[i].size < MIN_PIXELS) continue
            val med = median(binH[i])
            if (med < STEP_MIN_MM || med > STEP_MAX_MM) continue
            val confirmed = i == nBins - 1 ||
                (binH[i + 1].size >= MIN_PIXELS / 2 && median(binH[i + 1]) >= STEP_MIN_MM * 0.7f)
            if (!confirmed) continue
            found = i; foundH = med; foundX = median(binX[i]); pixels = binH[i].size
            break
        }
        if (found >= 0) { hits++; misses = 0 } else { misses++; hits = 0 }
        if (hits >= 2) {
            ahead = true; heightMm = foundH; distMm = foundX; pixelCount = pixels
        } else if (misses >= 3) {
            ahead = false; heightMm = 0f; distMm = 0f; pixelCount = 0
        }
    }

    private fun median(l: ArrayList<Float>): Float {
        val s = l.sorted()
        return s[s.size / 2]
    }

    /** Paints the pixels classed as a step magenta on the depth picture shown to the user. */
    fun annotate(bmp: Bitmap) {
        if (!ahead) return
        for (i in 0 until stepPxCount) {
            val x = stepPx[2 * i]; val y = stepPx[2 * i + 1]
            for (dx in 0..1) for (dy in 0..1) {
                if (x + dx < bmp.width && y + dy < bmp.height) bmp.setPixel(x + dx, y + dy, Color.MAGENTA)
            }
        }
    }
}
