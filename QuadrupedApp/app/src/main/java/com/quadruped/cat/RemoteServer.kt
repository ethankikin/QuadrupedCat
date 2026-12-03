package com.quadruped.cat

import android.content.Context
import fi.iki.elonen.NanoHTTPD
import java.security.MessageDigest

/**
 * Tiny HTTP server that lets a browser on the same network watch and drive the robot.
 *
 *   GET /                         the dashboard page (public; contains no secrets)
 *   GET /api/state?k=CODE         JSON snapshot of the robot's state
 *   GET /api/drive?k=CODE&vx=&wz= drive command, -1..1 (valid for 500 ms, so send it repeatedly)
 *   GET /api/act?k=CODE&a=NAME    switch something: see [Host.act]
 *   GET /api/cam?k=CODE&mode=rgb|depth   latest camera / depth picture as a JPEG
 *   GET /api/goto?k=CODE&x=&z=[&add=1]   walk to a map point (or &clear=1 to cancel)
 *
 * Every /api call needs the access code that the phone shows on its screen. Nothing is served
 * over TLS, so only use it on a network you trust.
 */
class RemoteServer(
    private val context: Context,
    private val code: String,
    private val host: Host,
    port: Int = PORT,
) : NanoHTTPD(port) {

    interface Host {
        fun stateJson(): String
        /** Handles an action such as "enable"; returns a short result message. */
        fun act(name: String): String
        fun drive(vx: Float, wz: Float)
        /** JPEG of the latest camera ("rgb") or depth ("depth") frame, or null if none yet. */
        fun camera(mode: String): ByteArray?
        /** Walk to (x, z) in ARCore world metres; [add] queues it behind existing waypoints. */
        fun goTo(x: Float, z: Float, add: Boolean): String
        fun clearWaypoints()
        /** USB link events numbered above [after] as a JSON array of {n, t (ms since app start), e}. */
        fun usbLog(after: Int): String
    }

    companion object { const val PORT = 8080 }

    private val page: String by lazy {
        context.assets.open("remote.html").bufferedReader().use { it.readText() }
    }

    override fun serve(session: IHTTPSession): Response {
        val uri = session.uri
        if (uri == "/" || uri == "/index.html") {
            return noStore(newFixedLengthResponse(Response.Status.OK, "text/html; charset=utf-8", page))
        }
        if (!uri.startsWith("/api/")) {
            return newFixedLengthResponse(Response.Status.NOT_FOUND, "text/plain", "not found")
        }
        val params = session.parms
        val given = params["k"] ?: ""
        if (!MessageDigest.isEqual(given.toByteArray(), code.toByteArray())) {
            return json(Response.Status.UNAUTHORIZED, """{"error":"bad code"}""")
        }
        return when (uri) {
            "/api/state" -> json(Response.Status.OK, host.stateJson())
            "/api/drive" -> {
                val vx = (params["vx"]?.toFloatOrNull() ?: 0f).coerceIn(-1f, 1f)
                val wz = (params["wz"]?.toFloatOrNull() ?: 0f).coerceIn(-1f, 1f)
                host.drive(if (vx.isFinite()) vx else 0f, if (wz.isFinite()) wz else 0f)
                json(Response.Status.OK, """{"ok":true}""")
            }
            "/api/cam" -> {
                val jpeg = host.camera(params["mode"] ?: "rgb")
                if (jpeg == null) {
                    noStore(newFixedLengthResponse(Response.Status.SERVICE_UNAVAILABLE, "text/plain", "no frame yet"))
                } else {
                    noStore(newFixedLengthResponse(
                        Response.Status.OK, "image/jpeg", java.io.ByteArrayInputStream(jpeg), jpeg.size.toLong()))
                }
            }
            "/api/usblog" -> json(Response.Status.OK, host.usbLog(params["after"]?.toIntOrNull() ?: 0))
            "/api/goto" -> {
                if (params["clear"] != null) {
                    host.clearWaypoints()
                    json(Response.Status.OK, """{"ok":true,"msg":"cleared"}""")
                } else {
                    val x = params["x"]?.toFloatOrNull()
                    val z = params["z"]?.toFloatOrNull()
                    if (x == null || z == null) {
                        json(Response.Status.BAD_REQUEST, """{"error":"need x and z"}""")
                    } else {
                        val msg = host.goTo(x, z, params["add"] == "1")
                        json(Response.Status.OK, """{"ok":${msg == "ok"},"msg":"${msg.replace("\"", "'")}"}""")
                    }
                }
            }
            "/api/act" -> {
                val msg = host.act(params["a"] ?: "")
                json(Response.Status.OK, """{"ok":true,"msg":"${msg.replace("\"", "'")}"}""")
            }
            else -> json(Response.Status.NOT_FOUND, """{"error":"unknown call"}""")
        }
    }

    private fun json(status: Response.Status, body: String) =
        noStore(newFixedLengthResponse(status, "application/json", body))

    private fun noStore(r: Response): Response {
        r.addHeader("Cache-Control", "no-store")
        return r
    }
}
