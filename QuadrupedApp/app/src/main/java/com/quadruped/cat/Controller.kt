package com.quadruped.cat

import android.os.SystemClock

/**
 * Fixed-rate control loop (CONTROL_HZ) on its own thread: planner command + tilt in,
 * 8 servo angles out over USB. Keeps running independently of the camera frame rate.
 */
class Controller(private val arduino: ArduinoLink, private val tilt: TiltSensor) {
    private companion object {
        const val STAND_UP_MS = 2000L      // time to rise from the zero pose to standing
    }

    private val gait = Gait()

    /** When false nothing is sent and the servos hold their last pose. */
    @Volatile var enabled = false

    /** When true, sends all 8 joints at angle 0 and ignores the gait, whether or not [enabled]. */
    @Volatile var holdZero = false

    /** Height (mm) of a reachable step ahead, or 0: the feet are lifted higher to step onto it. */
    var climbHeight: Float
        get() = gait.climbHeightMm
        set(v) { gait.climbHeightMm = v }

    /** Gait style: false = trot (diagonal pairs), true = crawl (one leg at a time). */
    var crawl: Boolean
        get() = gait.crawl
        set(v) { gait.crawl = v }

    /** Gallop (bound) timing at 3 Hz; only applies when crawl is off. */
    var gallop: Boolean
        get() = gait.gallop
        set(v) { gait.gallop = v }

    /** Tilt leveling. Off by default: it relies on the phone mounting assumed in TiltSensor. */
    @Volatile var balance = false

    /** Most recent angles computed (for display); starts as the standing pose. */
    @Volatile var lastAngles: FloatArray = gait.standAngles(); private set

    @Volatile private var command = Command.STOP
    @Volatile private var commandMs = 0L
    @Volatile private var running = false
    private var thread: Thread? = null

    fun setCommand(c: Command) {
        command = c
        commandMs = SystemClock.elapsedRealtime()
    }

    fun start() {
        if (running) return
        running = true
        thread = Thread(::loop, "controller").also { it.start() }
    }

    fun stop() {
        running = false
        thread?.join(500)
        thread = null
    }

    private fun loop() {
        val periodMs = 1000L / RobotConfig.CONTROL_HZ
        var last = SystemClock.elapsedRealtime()
        var lastConnectTry = 0L
        var integralPitch = 0f
        var integralRoll = 0f
        var wasEnabled = false
        var prevActive = false
        var rampStartMs = 0L
        val legOffset = FloatArray(4)

        while (running) {
            val now = SystemClock.elapsedRealtime()
            val dt = ((now - last) / 1000f).coerceIn(0.001f, 0.1f)
            last = now

            if (!arduino.connected && now - lastConnectTry > 2000) {
                lastConnectTry = now
                arduino.connect()
            }

            arduino.drain()

            // Rising edge of "servos running": start the stand-up ramp from the zero pose.
            val active = enabled && !holdZero
            if (active && !prevActive) rampStartMs = now
            prevActive = active

            if (holdZero) {
                // Manual override: every joint at logical angle 0 (hip: leg backward, knee: folded).
                lastAngles = FloatArray(8)
                arduino.sendAngles(lastAngles)
            } else if (enabled) {
                val pitch = tilt.pitchUp
                val roll = tilt.rollLeftUp
                integralPitch = (integralPitch + RobotConfig.BALANCE_KI * pitch * dt)
                    .coerceIn(-RobotConfig.MAX_INTEGRAL_RAD, RobotConfig.MAX_INTEGRAL_RAD)
                integralRoll = (integralRoll + RobotConfig.BALANCE_KI * roll * dt)
                    .coerceIn(-RobotConfig.MAX_INTEGRAL_RAD, RobotConfig.MAX_INTEGRAL_RAD)
                val pitchCmd = RobotConfig.BALANCE_KP * pitch + integralPitch
                val rollCmd = RobotConfig.BALANCE_KP * roll + integralRoll
                // Nose up -> shorten front legs / lengthen rear; left up -> shorten left legs.
                for (l in 0 until 4) {
                    legOffset[l] = if (balance) {
                        (-(RobotConfig.LEG_X[l] * pitchCmd + RobotConfig.LEG_Y[l] * rollCmd))
                            .coerceIn(-RobotConfig.MAX_LEG_OFFSET, RobotConfig.MAX_LEG_OFFSET)
                    } else 0f
                }
                if (!balance) { integralPitch = 0f; integralRoll = 0f }

                val stale = now - commandMs > RobotConfig.COMMAND_TIMEOUT_MS
                val rampT = (now - rampStartMs) / STAND_UP_MS.toFloat()
                val angles = if (rampT < 1f) {
                    // Stand up: ease from all joints at 0 (resting) to the standing pose. The gait
                    // does not start until the robot is up.
                    val s = rampT * rampT * (3f - 2f * rampT)          // smoothstep
                    val stand = gait.standAngles()
                    FloatArray(8) { stand[it] * s }
                } else {
                    gait.step(dt, if (stale) Command.STOP else command, legOffset)
                }
                lastAngles = trimmed(angles)
                arduino.sendAngles(lastAngles)
                wasEnabled = true
            } else if (wasEnabled) {
                lastAngles = trimmed(gait.standAngles())
                arduino.sendAngles(lastAngles, force = true)   // leave the servos in a standing pose
                wasEnabled = false
                integralPitch = 0f
                integralRoll = 0f
            }

            val sleep = periodMs - (SystemClock.elapsedRealtime() - now)
            if (sleep > 0) Thread.sleep(sleep)
        }
        if (wasEnabled) arduino.sendAngles(trimmed(gait.standAngles()), force = true)
    }

    /** Adds the per-servo mounting trim (RobotConfig.JOINT_TRIM_DEG), keeping joints inside their limits. */
    private fun trimmed(a: FloatArray) = FloatArray(8) {
        val max = if (it % 2 == 0) RobotConfig.HIP_MAX_DEG else RobotConfig.KNEE_MAX_DEG
        (a[it] + RobotConfig.JOINT_TRIM_DEG[it]).coerceIn(0f, max)
    }
}
