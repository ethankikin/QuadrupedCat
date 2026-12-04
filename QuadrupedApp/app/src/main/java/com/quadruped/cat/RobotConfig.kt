package com.quadruped.cat

/**
 * Robot geometry and tuning. Lengths in mm. Legs are ordered FL, FR, RL, RR; servo order is
 * hip, knee per leg (index = leg * 2 + joint), matching QuadrupedFirmware.ino.
 *
 * Leg and body geometry is measured; gait and balance gains are untuned starting values.
 */
object RobotConfig {
    // --- Leg geometry ---
    const val L1 = 90f            // hip joint to knee joint (measured: 9 cm)
    const val L2 = 80f            // knee joint to foot (measured: 8 cm)
    const val HIP_GROUND_REST = 16f   // hip axis height above ground with the body resting on it (measured)
    const val STAND_Z = 105f      // hip-to-foot vertical distance when standing (< L1 + L2); was 120, lowered for a lower centre of gravity
    // Hip (logical angle, 0..135): rotates in the fore-aft plane. 0 = upper leg horizontal pointing
    // backward, 90 = straight down, 135 = 45 deg forward of vertical. On the left side it turns
    // clockwise as seen from the robot's left.
    // Knee (logical angle, 0..270): 0 = lower leg fully folded against the upper leg, 180 = straight.
    // Raising it turns the lower leg counterclockwise (seen from the robot's left), so the knee angle
    // is the interior angle between the two segments. Expected stand (L1 90, L2 80, 120 mm down,
    // foot under the hip): hip ~48, knee ~90, i.e. the knee points backward. Verified: the robot stands.

    // --- Body geometry (hip positions relative to body centre; x forward, y left) ---
    // Physical body is 240 x 100 x 45 mm (L x W x H); the values below are the hip AXIS spacing,
    // not the body outline. Foot tips touch the ground 35 mm outside the body's side edge.
    const val FOOT_OFFSET_Y = 35f     // sideways foot offset beyond the body edge (measured); used for the leveling lever arm
    const val BODY_LENGTH = 180f  // front-rear hip distance (measured)
    const val BODY_WIDTH = 100f   // left-right hip distance (measured)
    val LEG_X = floatArrayOf(0.5f, 0.5f, -0.5f, -0.5f).map { it * BODY_LENGTH }.toFloatArray()
    // Left/right lever arm for leveling is where the feet touch the ground: the hip axes plus the sideways foot offset.
    val LEG_Y = floatArrayOf(1f, -1f, 1f, -1f).map { it * (BODY_WIDTH / 2f + FOOT_OFFSET_Y) }.toFloatArray()

    // --- Phone / camera mount (measured) ---
    // Phone in landscape, back camera facing forward, centred on the body, pitched down.
    const val CAM_HEIGHT_REST = 168f      // camera height above ground with all motors at 0 (body on the ground)
    const val CAM_OFFSET_LEFT = 55f       // camera is this far left of the robot centreline
    const val CAM_PITCH_DOWN_DEG = 10f    // optical axis points this far below horizontal
    // Camera height above the ground when standing: rest height, minus the hip height at rest,
    // plus the hip-to-foot distance. Assumes the feet are on the ground and the body is level.
    val CAM_HEIGHT_STAND = CAM_HEIGHT_REST - HIP_GROUND_REST + STAND_Z

    // --- Joint limits (logical degrees, as enforced by the firmware) ---
    const val HIP_MAX_DEG = 135f
    const val KNEE_MAX_DEG = 270f

    // --- Servo trim (logical degrees added to each joint, order hipFL, kneeFL, hipFR, kneeFR, hipRL, kneeRL, hipRR, kneeRR) ---
    // Horns are never mounted exactly. Measured as a tip error in mm, converted by arc length
    // (hip: 90 mm upper leg, knee: 80 mm lower leg). Hip + = foot lower; knee + = leg longer = foot lower.
    private fun hipTrim(mmDown: Float) = Math.toDegrees((mmDown / L1).toDouble()).toFloat()
    private fun kneeTrim(mmDown: Float) = Math.toDegrees((mmDown / L2).toDouble()).toFloat()
    val JOINT_TRIM_DEG = floatArrayOf(
        0f, kneeTrim(5f),       // FL: knee tip down 5 mm
        0f, kneeTrim(5f),       // FR: knee tip down 5 mm
        0f, kneeTrim(-5f),            // RL: knee tip up 5 mm
        hipTrim(8f), kneeTrim(-5f)    // RR: hip tip down 8 mm, knee tip up 5 mm
    )

    // Centre of mass (measured): ~30 mm behind the front hip axes, i.e. ~60 mm ahead of the body
    // centre, so the fronts carry ~80% of the weight. Rear feet are placed forward to share it.
    const val REAR_FOOT_FORWARD = 25f
    // The rear legs were seen moving only ~60% as much as the fronts (lightly loaded, so they lag
    // and slip). Every stance foot must slide back at body speed or it drags, so the rears are
    // commanded more to make up the difference.
    const val REAR_STRIDE_SCALE = 1.1f
    const val REAR_LIFT_SCALE = 1.2f
    const val GALLOP_EXTRA_REAR_FORWARD = 15f

    // --- Gait (trot) ---
    const val GAIT_HZ = 1.5f
    const val STRIDE_MAX = 150f   // foot travel front-to-back at full command (was 50, 80, 110)
    const val STEP_HEIGHT = 50f// foot lift during swing
    // Climbing: when the depth camera sees a step the legs can reach, the swing lift is raised to
    // the step's height plus a margin instead of stopping. Higher than CLIMB_MAX_MM it stops.
    const val CLIMB_MAX_MM = 55f     // tallest step it will try to step onto
    const val CLIMB_MARGIN_MM = 15f   // extra foot clearance above the step edge
    const val MAX_LIFT_MM = 70f      // never lift a foot higher than this (leg geometry / body clearance)

    // --- Balance (leveling by adjusting leg lengths) ---
    const val BALANCE_KP = 0.3f           // mm of leg length per mm of lever arm per rad of tilt
    const val BALANCE_KI = 2.0f           // integral gain, per second
    const val MAX_LEG_OFFSET = 30f        // mm, clamp on any leg's length adjustment
    const val MAX_INTEGRAL_RAD = 0.4f

    // --- Control loop ---
    const val CONTROL_HZ = 50
    const val COMMAND_TIMEOUT_MS = 500L   // planner command older than this is treated as STOP
}
