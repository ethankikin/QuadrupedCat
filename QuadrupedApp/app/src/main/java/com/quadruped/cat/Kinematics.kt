package com.quadruped.cat

import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.hypot

object Kinematics {
    /**
     * Two-link inverse kinematics in a leg's fore-aft plane, giving the joint angles the firmware
     * expects (logical degrees, identical for all four legs - the firmware does the left/right
     * mirroring).
     *
     * Side view with the front to the right: the hip angle turns the upper leg clockwise from
     * horizontal-backward (0 = backward, 90 = straight down, 135 = 45 deg forward of vertical).
     * The knee angle is the interior angle between the segments (0 = folded, 180 = straight) and
     * the knee points backward for the standing pose.
     *
     * @param x foot position forward of the hip (mm)
     * @param z foot position below the hip (mm)
     * @return [hip, knee] in degrees. Unreachable targets are clamped to what the leg can reach.
     */
    fun ik(x: Float, z: Float): FloatArray {
        val l1 = RobotConfig.L1
        val l2 = RobotConfig.L2
        val d = hypot(x, z).coerceIn(abs(l1 - l2) + 1f, l1 + l2 - 1f)
        val knee = acos(((l1 * l1 + l2 * l2 - d * d) / (2f * l1 * l2)).coerceIn(-1f, 1f))
        val beta = acos(((l1 * l1 + d * d - l2 * l2) / (2f * l1 * d)).coerceIn(-1f, 1f))
        val psi = atan2(z, -x)          // foot direction, clockwise from horizontal-backward
        val hipDeg = Math.toDegrees((psi - beta).toDouble()).toFloat()
        val kneeDeg = Math.toDegrees(knee.toDouble()).toFloat()
        return floatArrayOf(
            hipDeg.coerceIn(0f, RobotConfig.HIP_MAX_DEG),
            kneeDeg.coerceIn(0f, RobotConfig.KNEE_MAX_DEG)
        )
    }
}
