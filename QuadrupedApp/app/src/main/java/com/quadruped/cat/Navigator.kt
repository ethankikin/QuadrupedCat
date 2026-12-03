package com.quadruped.cat

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * Walks the robot to a queue of waypoints given in ARCore world coordinates (metres; x right,
 * z backward at the start, so "forward" at heading 0 is -z). The robot's position and heading come
 * from ARCore, so waypoints are only as accurate as its tracking, which drifts over time.
 *
 * Steering: turn on the spot while the target is far off to the side, otherwise walk forward and
 * correct the heading. If the depth planner sees something close ahead the robot turns away from
 * it, walks a short way past, then carries on to the waypoint.
 */
class Navigator {
    companion object {
        const val ARRIVE_M = 0.20f          // a waypoint counts as reached inside this radius
        const val MAX_RANGE_M = 10f         // refuses targets further than this from the robot
        const val BLOCKED_M = 0.45f         // centre clearance below this counts as an obstacle
        const val TURN_IN_PLACE_DEG = 30f
        const val NO_PROGRESS_MS = 25_000L
        const val BLOCKED_GIVE_UP_MS = 10_000L
        const val BYPASS_MS = 1500L
    }

    private val lock = Any()
    private val waypoints = ArrayList<FloatArray>()      // [x, z]
    @Volatile var status = "idle"; private set

    private var robotX = 0f
    private var robotZ = 0f
    private var bestDist = Float.MAX_VALUE
    private var bestMs = 0L
    private var blockedSinceMs = 0L
    private var avoidDir = 0f                // +1 = turning left, -1 = right while blocked
    private var bypassUntilMs = 0L

    val active: Boolean get() = synchronized(lock) { waypoints.isNotEmpty() }

    // Pose sanity check: ARCore can lose its place (dark or featureless view, strong vibration)
    // and then report positions that are metres out. Such a jump cancels the route.
    private var obsMs = 0L
    private var obsX = 0f
    private var obsZ = 0f
    private var obsTracking = false

    /** Forget the last pose, e.g. after the map origin was reset. */
    fun resetObservation() = synchronized(lock) { obsMs = 0L; obsTracking = false }

    /** Call every frame, whether or not a route is active. */
    fun observe(nowMs: Long, tracking: Boolean, x: Float, z: Float) = synchronized(lock) {
        if (tracking && obsMs != 0L) {
            val jump = hypot(x - obsX, z - obsZ)
            val dt = ((nowMs - obsMs) / 1000f).coerceAtLeast(0.001f)
            val impossible = if (obsTracking) jump > 0.25f && jump / dt > 1.5f   // > 1.5 m/s
                             else jump > 0.5f                                    // moved while tracking was lost
            if (impossible && waypoints.isNotEmpty()) {
                waypoints.clear()
                status = "cancelled: position jumped %.1f m (tracking unreliable) - use Reset map".format(jump)
            }
        }
        if (tracking) { obsX = x; obsZ = z; obsMs = nowMs }
        obsTracking = tracking
    }

    /** Remaining waypoints, first = the one being walked to. */
    fun list(): List<FloatArray> = synchronized(lock) { waypoints.map { it.copyOf() } }

    /** Sets (or, with [add], appends) a waypoint. Returns a message for the caller. */
    fun goTo(x: Float, z: Float, add: Boolean): String {
        if (!x.isFinite() || !z.isFinite()) return "bad target"
        synchronized(lock) {
            if (hypot(x - robotX, z - robotZ) > MAX_RANGE_M) return "too far (limit ${MAX_RANGE_M.toInt()} m)"
            if (!add) waypoints.clear()
            if (waypoints.isEmpty()) resetProgress()
            waypoints.add(floatArrayOf(x, z))
            status = "heading to waypoint 1 of ${waypoints.size}"
        }
        return "ok"
    }

    fun clear(reason: String = "cancelled") {
        synchronized(lock) {
            if (waypoints.isEmpty()) return
            waypoints.clear()
            status = reason
        }
    }

    private fun resetProgress() {
        bestDist = Float.MAX_VALUE
        bestMs = android.os.SystemClock.elapsedRealtime()
        blockedSinceMs = 0L
        bypassUntilMs = 0L
    }

    /**
     * Call once per frame while [active]. Returns the walking command; the robot stands still
     * (STOP) whenever it can't safely follow the route.
     * @param yawDeg heading as ARCore reports it: 0 = facing -z, increasing clockwise on the map
     */
    fun update(
        nowMs: Long, tracking: Boolean, servosOn: Boolean,
        x: Float, z: Float, yawDeg: Float,
        left: Float, centre: Float, right: Float,
    ): Command {
        synchronized(lock) {
            robotX = x; robotZ = z
            val target = waypoints.firstOrNull() ?: return Command.STOP
            if (!servosOn) { status = "waiting: enable the servos"; bestMs = nowMs; return Command.STOP }
            if (!tracking) { status = "waiting: camera lost tracking"; bestMs = nowMs; return Command.STOP }

            val dx = target[0] - x
            val dz = target[1] - z
            val dist = hypot(dx, dz)
            if (dist < ARRIVE_M) {
                waypoints.removeAt(0)
                resetProgress()
                status = if (waypoints.isEmpty()) "arrived" else "reached a waypoint, ${waypoints.size} to go"
                return Command.STOP
            }
            if (dist < bestDist - 0.05f) { bestDist = dist; bestMs = nowMs }
            if (nowMs - bestMs > NO_PROGRESS_MS) {
                waypoints.clear(); status = "gave up: no progress for ${NO_PROGRESS_MS / 1000} s"
                return Command.STOP
            }

            // Obstacle ahead: turn away from it (towards the more open side).
            val blocked = centre > 0f && centre < BLOCKED_M
            if (blocked) {
                if (blockedSinceMs == 0L) {
                    blockedSinceMs = nowMs
                    avoidDir = if (left >= right) 1f else -1f
                }
                if (nowMs - blockedSinceMs > BLOCKED_GIVE_UP_MS) {
                    waypoints.clear(); status = "gave up: path blocked"
                    return Command.STOP
                }
                bypassUntilMs = nowMs + BYPASS_MS
                status = "obstacle ahead: turning ${if (avoidDir > 0) "left" else "right"}"
                return Command(0f, 0f, 0.7f * avoidDir)
            }
            blockedSinceMs = 0L
            if (nowMs < bypassUntilMs) {                     // step past the obstacle before re-aiming
                status = "going round an obstacle"
                return Command(0.6f, 0f, 0f)
            }

            // Heading error: positive = the target is to the right (clockwise on the map).
            val bearing = Math.toDegrees(atan2(dx.toDouble(), -dz.toDouble())).toFloat()
            var err = bearing - yawDeg
            while (err > 180f) err -= 360f
            while (err < -180f) err += 360f

            status = "walking to waypoint 1 of ${waypoints.size}, %.1f m away".format(dist)
            val wz = (-err / 45f).coerceIn(-1f, 1f)           // left turn is +wz
            if (abs(err) > TURN_IN_PLACE_DEG) {
                val dir = if (wz > 0) 1f else -1f
                return Command(0f, 0f, dir * maxOf(0.6f, abs(wz)))
            }
            val align = (1f - abs(err) / TURN_IN_PLACE_DEG).coerceIn(0.35f, 1f)
            val slow = (dist / 0.6f).coerceIn(0.4f, 1f)       // ease off near the target
            return Command(align * slow, 0f, wz * 0.8f)
        }
    }
}
