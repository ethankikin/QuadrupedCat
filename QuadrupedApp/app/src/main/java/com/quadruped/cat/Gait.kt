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
    @Volatile var crawl = false     // the default walk is the fast, wide trot (the slow crawl is still here)

    /**
     * Gallop (bound): the front pair and rear pair each move almost together, half a cycle apart,
     * with a short airborne-looking moment between. 3 Hz. Ignored while crawl is on.
     */
    @Volatile var gallop = false

    /**
     * Conveyor belt: three feet are always on the ground sliding back at the same steady speed
     * (so the body is always being pushed forward), and one foot at a time jumps forward quickly
     * to start its next stroke. Never two feet in the air together. Body sway keeps the weight
     * over the three feet that are down.
     */
    @Volatile var conveyor = false
    private var gal = 0f                   // 0 = off, 1 = gallop timing (eased)

    /**
     * High step, for grass and carpet: short strides and a triangular foot path, straight up and
     * straight down, whose tip is twice as high as the base is wide (the tip is limited to
     * MAX_LIFT_MM, so the base is HIGH_BASE_MM). Trot timing.
     */
    @Volatile var highStep = false
    private var hs = 0f                     // 0 = normal path, 1 = high step (eased)

    private companion object {
        // "Silent ninja" walk: one foot at a time, long slow strides, low feet, every movement eased.
        const val CRAWL_HZ = 0.8f
        const val CRAWL_DUTY = 0.75f        // fraction of the cycle each foot is on the ground
        const val NINJA_STRIDE_MM = 120f    // foot travel per stride (the leg's reach limits it)
        const val CONV_HZ = 1.2f            // strokes per second for each foot
        const val CONV_LIFT_MM = 45f        // height of each quick forward jump
        const val NINJA_LIFT_MM = 55f      // swing height; 35 left the feet scuffing when walking forward
        // The centre of mass is ~60 mm ahead of the body centre, so while a front foot is up the
        // body must move well back over the other three feet (feet forward); a rear foot needs little.
        const val SWAY_FRONT_MM = 45f
        const val SWAY_REAR_MM = 8f
        const val SWAY_WIDTH = 0.3f         // phase half-width of each sway bump (wider = smoother)
        const val TURN_HZ = 1.5f           // step rate when turning on the spot
        val CRAWL_OFFSET = floatArrayOf(0f, 0.5f, 0.25f, 0.75f)   // FL, FR, RL, RR
        val TROT_OFFSET = floatArrayOf(0f, 0.5f, 0.5f, 0f)
        // Trot: each foot is on the ground for this share of the cycle (slow, 0.5 would be equal
        // time) and in the air for the rest, so the foot swings back to the start quickly. The
        // two diagonal pairs overlap on the ground for (2 * duty - 1) of the cycle.
        const val TROT_DUTY = 0.72f
        const val HIGH_HZ = 2.5f
        val HIGH_BASE_MM = RobotConfig.MAX_LIFT_MM / 2f      // base width; the tip is twice this high
        const val GALLOP_HZ = 3.0f
        const val GALLOP_DUTY = 0.5f           // average; fronts get +extra, rears -extra
        const val GALLOP_FRONT_DUTY_EXTRA = 0.1f
        const val GALLOP_FRONT_LIFT = 0.6f     // fronts lift only this fraction of the normal lift
        // Fronts nearly together, rears half a cycle later, each pair slightly staggered.
        val GALLOP_OFFSET = floatArrayOf(0f, 0.08f, 0.5f, 0.58f)
        // Same timing as CRAWL_OFFSET (RR is 0.75 = -0.25 mod 1), written so that blending from
        // the trot takes the short way round.
        val CRAWL_BLEND_OFFSET = floatArrayOf(0f, 0.5f, 0.25f, -0.25f)
    }

    /**
     * Height (mm) of a step the robot is about to climb, or 0 for none. Raises the foot lift
     * during swing to clear it; the change is eased in and out so the legs don't jerk.
     */
    @Volatile var climbHeightMm = 0f
    private var lift = RobotConfig.STEP_HEIGHT

    private var phase = 0f                  // 0..1
    private var slow = 0f                   // 0 = trot timing, 1 = crawl timing
    private val stride = FloatArray(4)      // smoothed per-leg stride length (mm, signed)

    /**
     * Foot x shift (mm, + = forward of the hip) that moves the support toward the centre of mass,
     * which sits ~30 mm behind the front hips. The rear feet are placed forward so they carry more
     * of the weight; a little more in the gallop, where the rears do the pushing.
     */
    private fun footBias(leg: Int, gal: Float, slowV: Float): Float =
        if (leg >= 2) (RobotConfig.REAR_FOOT_FORWARD * (1f - slowV) +
            RobotConfig.GALLOP_EXTRA_REAR_FORWARD * gal) else 0f

    /** Servo angles for standing still with every leg at STAND_Z. */
    fun standAngles(): FloatArray {
        val s = if ((crawl || conveyor) && !highStep) 1f else 0f
        return angles { l -> Pair(footBias(l, 0f, s), RobotConfig.STAND_Z) }
    }

    /**
     * @param legZOffset per-leg change in leg length (mm, + = longer) used for leveling
     * @return 8 joint angles in logical degrees (see Kinematics): [hipFL, kneeFL, hipFR, kneeFR, hipRL, kneeRL, hipRR, kneeRR]
     */
    fun step(dt: Float, cmd: Command, legZOffset: FloatArray): FloatArray {
        val moving = max(abs(cmd.vx), abs(cmd.wz)) > 0.05f
        val smooth = 1f - exp(-dt / (0.15f + 0.2f * slow))      // slower speed changes in the crawl
        hs += ((if (highStep) 1f else 0f) - hs) * (1f - exp(-dt / 0.4f))
        for (l in 0 until 4) {
            val side = if (l % 2 == 0) 1f else -1f              // left legs +, right legs -
            val legVx = (cmd.vx - side * cmd.wz).coerceIn(-1f, 1f)
            val trotScale = if (l >= 2) RobotConfig.REAR_STRIDE_SCALE else 1f
            val normalScale = trotScale + (NINJA_STRIDE_MM / RobotConfig.STRIDE_MAX - trotScale) * slow
            val highScale = HIGH_BASE_MM / RobotConfig.STRIDE_MAX
            val scale = normalScale + (highScale - normalScale) * hs
            val target = if (moving) legVx * RobotConfig.STRIDE_MAX * scale else 0f
            stride[l] += (target - stride[l]) * smooth
        }
        // Turning on the spot uses trot timing (diagonal pairs step together) unless crawl is
        // chosen. The trot makes the two front feet sweep the same way at the same time (the left
        // and right strokes are mirrored and the pairs are half a cycle apart); that is how a trot
        // turns. [slow] eases 0..1 so a change of timing doesn't jerk.
        val turningOnSpot = abs(cmd.vx) < 0.2f && abs(cmd.wz) > 0.3f
        val wantSlow = (crawl || conveyor) && !highStep && !turningOnSpot
        slow += ((if (wantSlow) 1f else 0f) - slow) * (1f - exp(-dt / 0.4f))

        val wantGal = gallop && !wantSlow && !turningOnSpot
        gal += ((if (wantGal) 1f else 0f) - gal) * (1f - exp(-dt / 0.4f))

        // Keep cycling until the stride has faded out so the feet settle onto the ground.
        if (moving || stride.any { abs(it) > 1f }) {
            val slowHz = if (turningOnSpot) TURN_HZ else if (conveyor && !crawl) CONV_HZ else CRAWL_HZ
            var hz = RobotConfig.GAIT_HZ + (slowHz - RobotConfig.GAIT_HZ) * slow
            hz += (GALLOP_HZ - hz) * gal
            hz += (HIGH_HZ - hz) * hs
            phase = (phase + hz * dt) % 1f
        }

        val slowLift = if (conveyor && !crawl) CONV_LIFT_MM else NINJA_LIFT_MM
        val baseLift = RobotConfig.STEP_HEIGHT + (slowLift - RobotConfig.STEP_HEIGHT) * slow
        val liftTarget = if (climbHeightMm > 0f)
            (climbHeightMm + RobotConfig.CLIMB_MARGIN_MM)
                .coerceIn(baseLift, RobotConfig.MAX_LIFT_MM)
        else baseLift
        lift += (liftTarget - lift) * (1f - exp(-dt / 0.2f))

        val duty = TROT_DUTY + (CRAWL_DUTY - TROT_DUTY) * slow + (GALLOP_DUTY - TROT_DUTY) * gal
        val maxStride = stride.maxOf { abs(it) }
        val sway = if (slow > 0.01f) {
            slow * bodySway(min(1f, maxStride / (RobotConfig.STRIDE_MAX * 0.3f)))
        } else 0f

        return angles { l ->
            val offset = TROT_OFFSET[l] + (CRAWL_BLEND_OFFSET[l] - TROT_OFFSET[l]) * slow +
                (GALLOP_OFFSET[l] - TROT_OFFSET[l]) * gal
            val p = ((phase + offset) % 1f + 1f) % 1f
            val s = stride[l]
            val activity = min(1f, abs(s) / (RobotConfig.STRIDE_MAX * (0.3f + (HIGH_BASE_MM / RobotConfig.STRIDE_MAX - 0.3f) * hs)))
            // The robot is front heavy: in the gallop the fronts spend most of the cycle on the
            // ground and are airborne briefly and low, while the rears take the long swing.
            val front = l < 2
            val legDuty = duty + (if (front) GALLOP_FRONT_DUTY_EXTRA else -GALLOP_FRONT_DUTY_EXTRA) * gal
            val legLift = lift * (1f + (if (front) GALLOP_FRONT_LIFT - 1f else 0f) * gal) *
                (if (front) 1f else RobotConfig.REAR_LIFT_SCALE)
            val bias = footBias(l, gal, slow)
            if (p < legDuty) {                                   // stance: foot slides back
                Pair(s / 2f - s * (p / legDuty) + sway + bias, RobotConfig.STAND_Z + legZOffset[l])
            } else {                                             // swing: foot lifts and moves forward
                val u = (p - legDuty) / (1f - legDuty)
                // Crawl: minimum-jerk forward motion (starts and ends at rest) and a flat-topped
                // bell for the lift, so nothing starts or stops abruptly. Others: cosine/sine.
                val xCos = -s / 2f + s * (1f - cos(PI.toFloat() * u)) / 2f
                val xMj = -s / 2f + s * (u * u * u * (10f - 15f * u + 6f * u * u))
                // The conveyor's jump is the plain quick cosine/sine hop, not the eased crawl motion.
                val ease = if (conveyor && !crawl) 0f else slow
                val xSmooth = xCos + (xMj - xCos) * ease
                val q = u * (1f - u)
                val upCos = legLift * sin(PI.toFloat() * u)
                val upBell = legLift * 64f * q * q * q
                val upSmooth = (upCos + (upBell - upCos) * ease) * activity
                // High step: the foot goes up to a tip (twice the base width high) and back down.
                val xTri = -s / 2f + s * u
                val upTri = min(2f * abs(s), RobotConfig.MAX_LIFT_MM) * (1f - abs(2f * u - 1f))
                val x = xSmooth + (xTri - xSmooth) * hs
                val up = upSmooth + (upTri - upSmooth) * hs
                Pair(x + sway + bias, RobotConfig.STAND_Z + legZOffset[l] - up)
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
                shift += (if (front) SWAY_FRONT_MM else -SWAY_REAR_MM) * w * w
            }
        }
        return shift * activity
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
