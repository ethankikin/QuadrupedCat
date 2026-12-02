package com.quadruped.cat

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * Open-loop trot: diagonal leg pairs (FL+RR, FR+RL) are half a cycle apart. Feet move
 * back along the ground in stance and forward through the air in swing; inverse kinematics
 * turns each foot target into hip and knee servo angles.
 */
class Gait {
    /**
     * false = trot (diagonal pairs, fast). true = crawl: one leg at a time, three feet always on
     * the ground, order RR, FR, RL, FL. The body is also swayed over the three standing feet.
     */
    @Volatile var crawl = false

    private companion object {
        const val CRAWL_HZ = 0.8f
        const val CRAWL_DUTY = 0.75f        // fraction of the cycle each foot is on the ground
        const val SWAY_MM = 12f             // how far the body shifts over the support triangle
        const val SWAY_WIDTH = 0.3f         // phase half-width of each sway bump (wider = smoother)
        val CRAWL_OFFSET = floatArrayOf(0f, 0.5f, 0.25f, 0.75f)   // FL, FR, RL, RR
    }

    private var phase = 0f                  // 0..1
    private val stride = FloatArray(4)      // smoothed per-leg stride length (mm, signed)

    /** Servo angles for standing still with every leg at STAND_Z. */
    fun standAngles(): FloatArray = angles { _ -> Pair(0f, RobotConfig.STAND_Z) }

    /**
     * @param legZOffset per-leg change in leg length (mm, + = longer) used for leveling
     * @return 8 joint angles in logical degrees (see Kinematics): [hipFL, kneeFL, hipFR, kneeFR, hipRL, kneeRL, hipRR, kneeRR]
     */
    fun step(dt: Float, cmd: Command, legZOffset: FloatArray): FloatArray {
        val moving = max(abs(cmd.vx), abs(cmd.wz)) > 0.05f
        val smooth = 1f - exp(-dt / 0.15f)
        for (l in 0 until 4) {
            val side = if (l % 2 == 0) 1f else -1f              // left legs +, right legs -
            val legVx = (cmd.vx - side * cmd.wz).coerceIn(-1f, 1f)
            val target = if (moving) legVx * RobotConfig.STRIDE_MAX else 0f
            stride[l] += (target - stride[l]) * smooth
        }
        // Keep cycling until the stride has faded out so the feet settle onto the ground.
        if (moving || stride.any { abs(it) > 1f }) {
            phase = (phase + (if (crawl) CRAWL_HZ else RobotConfig.GAIT_HZ) * dt) % 1f
        }

        val duty = if (crawl) CRAWL_DUTY else 0.5f
        val maxStride = stride.maxOf { abs(it) }
        val sway = if (crawl) bodySway(min(1f, maxStride / (RobotConfig.STRIDE_MAX * 0.3f))) else 0f

        return angles { l ->
            val offset = if (crawl) CRAWL_OFFSET[l] else if (l == 0 || l == 3) 0f else 0.5f
            val p = (phase + offset) % 1f
            val s = stride[l]
            val activity = min(1f, abs(s) / (RobotConfig.STRIDE_MAX * 0.3f))
            if (p < duty) {                                      // stance: foot slides back
                Pair(s / 2f - s * (p / duty) + sway, RobotConfig.STAND_Z + legZOffset[l])
            } else {                                             // swing: foot lifts and moves forward
                val u = (p - duty) / (1f - duty)
                val x = -s / 2f + s * (1f - cos(PI.toFloat() * u)) / 2f
                val lift = RobotConfig.STEP_HEIGHT * sin(PI.toFloat() * u) * activity
                Pair(x + sway, RobotConfig.STAND_Z + legZOffset[l] - lift)
            }
        }
    }

    /**
     * Foot shift (mm, + = feet forward of the body, i.e. body moves back) that keeps the centre
     * of mass inside the triangle of the three feet on the ground: body back while a front leg
     * swings, forward while a hind leg swings. Smooth bumps around each leg's swing centre.
     */
    private fun bodySway(activity: Float): Float {
        var shift = 0f
        for (l in 0 until 4) {
            val centre = (1f - CRAWL_OFFSET[l] - (1f - CRAWL_DUTY) / 2f + 2f) % 1f
            var d = (phase - centre + 1.5f) % 1f - 0.5f           // -0.5..0.5
            d = abs(d)
            if (d < SWAY_WIDTH) {
                val w = cos(PI.toFloat() / 2f * d / SWAY_WIDTH)
                val front = l < 2                                  // FL, FR
                shift += (if (front) 1f else -1f) * w * w
            }
        }
        return shift * SWAY_MM * activity
    }

    /** Builds the 8-angle array from a per-leg (x forward, z down) foot target in mm. */
    private inline fun angles(foot: (Int) -> Pair<Float, Float>): FloatArray {
        val out = FloatArray(8)
        for (l in 0 until 4) {
            val (x, z) = foot(l)
            val servo = Kinematics.ik(x, z)
            out[l * 2] = servo[0]
            out[l * 2 + 1] = servo[1]
        }
        return out
    }
}
