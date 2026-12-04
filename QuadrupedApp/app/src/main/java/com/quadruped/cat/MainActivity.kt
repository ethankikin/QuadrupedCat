package com.quadruped.cat

import android.Manifest
import android.content.pm.PackageManager
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.os.Bundle
import android.os.SystemClock
import android.view.Gravity
import android.view.Surface
import android.view.WindowManager
import android.widget.Button
import android.graphics.Bitmap
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Config
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.NotYetAvailableException
import java.nio.ByteOrder
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

class MainActivity : AppCompatActivity(), GLSurfaceView.Renderer {

    private lateinit var glView: GLSurfaceView
    private lateinit var status: TextView
    private lateinit var toggle: Button
    private lateinit var walkTestBtn: Button
    private lateinit var levelBtn: Button
    private lateinit var gaitBtn: Button
    private lateinit var convBtn: Button
    private lateinit var autoBtn: Button
    /** When true the legs follow the depth planner's commands; off by default so the robot stays put. */
    @Volatile private var autoDrive = false
    private lateinit var zeroBtn: Button
    /** Manual test: walk straight forward at a gentle speed instead of following the depth planner. */
    @Volatile private var walkTest = false
    private lateinit var depthView: ImageView
    private lateinit var legsView: LegsView

    private val stepDetector = StepDetector()
    private var prevVx = 0f        // last forward command, to estimate how far the robot has walked
    /** When on (default) the robot refuses to walk forward when a step is detected just ahead. */
    @Volatile private var stepStop = true
    // Pictures for the browser: the colour image is only converted while a browser is asking for it.
    @Volatile private var camWantMs = 0L
    @Volatile private var rgbJpeg: ByteArray? = null
    @Volatile private var depthBitmap: Bitmap? = null
    private var lastRgbMs = 0L

    private var session: Session? = null
    private var installRequested = false
    private var cameraTexture = 0
    private var viewportChanged = false
    private var viewW = 0
    private var viewH = 0

    private val planner = DepthPlanner()
    // The last depth picture that had enough confident pixels, shown (and used) briefly when a
    // frame comes back mostly empty or noisy, e.g. while the robot shakes.
    private companion object {
        const val MIN_GOOD_DEPTH = 0.2f     // share of confident pixels for a usable depth frame
        const val DEPTH_HOLD_MS = 1500L     // how long the last good frame stands in for bad ones
        const val MAX_POSE_SPEED = 0.8f     // m/s; faster than the robot can move = ARCore diverged
    }
    private var poseMs = 0L
    private var poseX = 0f
    private var poseY = 0f
    private var poseZ = 0f
    private var lastResetMs = 0L
    private var depthBadUntil = 0L
    @Volatile private var resetCount = 0
    private var lastGoodBmp: Bitmap? = null
    private var lastGoodMs = 0L
    private lateinit var arduino: ArduinoLink
    private lateinit var tilt: TiltSensor
    private lateinit var controller: Controller

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        glView = GLSurfaceView(this).apply {
            preserveEGLContextOnPause = true
            setEGLContextClientVersion(2)
            setRenderer(this@MainActivity)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
        }
        status = TextView(this).apply {
            setTextColor(0xFFFFFFFF.toInt()); setPadding(24, 24, 24, 24)
        }
        arduino = ArduinoLink(this)
        tilt = TiltSensor(this)
        controller = Controller(arduino, tilt)
        toggle = Button(this).apply {
            text = "Enable servos"
            setOnClickListener { setServos(!controller.enabled) }
        }
        walkTestBtn = Button(this).apply {
            text = "Walk test: off"
            setOnClickListener { setWalkTest(!walkTest) }
        }
        autoBtn = Button(this).apply {
            text = "Auto: off"
            setOnClickListener { setAuto(!autoDrive) }
        }
        levelBtn = Button(this).apply {
            text = "Level: off"
            setOnClickListener { setLevel(!controller.balance) }
        }
        convBtn = Button(this).apply {
            text = "Conveyor: off"
            setOnClickListener { setConveyor(!controller.conveyor) }
        }
        gaitBtn = Button(this).apply {
            text = "High step: off"
            setOnClickListener { setHighStep(!controller.highStep) }
        }
        zeroBtn = Button(this).apply {
            text = "All to 0"
            setOnClickListener { setZero(!controller.holdZero) }
        }
        val calibrate = Button(this).apply {
            text = "Calibrate level"
            setOnClickListener { tilt.calibrate() }
        }
        depthView = ImageView(this).apply { scaleType = ImageView.ScaleType.FIT_CENTER }
        legsView = LegsView(this)
        val density = resources.displayMetrics.density
        setContentView(FrameLayout(this).apply {
            addView(glView)
            addView(depthView)
            addView(status)
            addView(legsView, FrameLayout.LayoutParams(
                (440 * density).toInt(), (150 * density).toInt(), Gravity.BOTTOM or Gravity.START))
            addView(LinearLayout(context).apply {
                orientation = LinearLayout.HORIZONTAL
                // Seven buttons no longer fit at the default size: compact them so none gets squashed.
                for (b in listOf(autoBtn, walkTestBtn, convBtn, gaitBtn, levelBtn, calibrate, toggle, zeroBtn)) {
                    b.textSize = 11f
                    b.minWidth = 0; b.minimumWidth = 0
                    b.setPadding(16, 0, 16, 0)
                    addView(b)
                }
            }, FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT,
                Gravity.BOTTOM or Gravity.END))
        })
    }

    // --- Switches shared by the on-screen buttons and the browser remote (safe from any thread) ---

    private fun setServos(on: Boolean) {
        controller.enabled = on
        runOnUiThread { toggle.text = if (on) "Disable servos" else "Enable servos" }
    }

    private fun setWalkTest(on: Boolean) {
        walkTest = on
        runOnUiThread { walkTestBtn.text = if (on) "Walk test: ON" else "Walk test: off" }
    }

    private fun setAuto(on: Boolean) {
        autoDrive = on
        runOnUiThread { autoBtn.text = if (on) "Auto: ON" else "Auto: off" }
    }

    private fun setLevel(on: Boolean) {
        controller.balance = on
        runOnUiThread { levelBtn.text = if (on) "Level: ON" else "Level: off" }
    }

    private fun setCrawl(on: Boolean) = setGait(if (on) "crawl" else "trot")

    private fun setGait(name: String) {
        controller.crawl = name == "crawl"
        controller.gallop = name == "gallop"
    }

    private fun setConveyor(on: Boolean) {
        controller.conveyor = on
        runOnUiThread { convBtn.text = if (on) "Conveyor: ON" else "Conveyor: off" }
    }

    private fun setHighStep(on: Boolean) {
        controller.highStep = on
        runOnUiThread { gaitBtn.text = if (on) "High step: ON" else "High step: off" }
    }

    private fun setZero(on: Boolean) {
        controller.holdZero = on
        runOnUiThread { zeroBtn.text = if (on) "Zero: ON" else "All to 0" }
    }

    // --- Browser remote (see RemoteServer.kt) ---

    private var remote: RemoteServer? = null
    @Volatile private var remoteInfo = "remote: off"
    @Volatile private var remoteVx = 0f
    @Volatile private var remoteWz = 0f
    @Volatile private var remoteMs = 0L
    @Volatile private var stateJson = "{}"
    private var lastStateMs = 0L

    private val remoteHost = object : RemoteServer.Host {
        override fun stateJson() = this@MainActivity.stateJson

        override fun drive(vx: Float, wz: Float) {
            remoteVx = vx; remoteWz = wz
            remoteMs = SystemClock.elapsedRealtime()
        }

        override fun camera(mode: String): ByteArray? {
            if (mode == "depth") {
                val bmp = depthBitmap ?: return null
                val out = java.io.ByteArrayOutputStream()
                bmp.compress(Bitmap.CompressFormat.JPEG, 80, out)
                return out.toByteArray()
            }
            camWantMs = SystemClock.elapsedRealtime()
            return rgbJpeg
        }

        override fun usbLog(after: Int): String = org.json.JSONArray().apply {
            arduino.eventsAfter(after).forEach {
                put(org.json.JSONObject().put("n", it.n).put("t", it.ms).put("e", it.text))
            }
        }.toString()

        override fun act(name: String): String {
            when (name) {
                "enable" -> setServos(true)
                "disable" -> { stopMotion(); setServos(false) }
                "stop" -> stopMotion()
                "zero" -> setZero(true)
                "zeroOff" -> setZero(false)
                "walktest" -> setWalkTest(true)
                "walktestOff" -> setWalkTest(false)
                "auto" -> setAuto(true)
                "autoOff" -> setAuto(false)
                "level" -> setLevel(true)
                "levelOff" -> setLevel(false)
                "resetmap" -> resetSession = true
                "stepstop" -> stepStop = true
                "stepstopOff" -> stepStop = false
                "calfloor" -> stepDetector.requestCalibration()
                "crawl" -> setCrawl(true)
                "trot" -> setCrawl(false)
                "gallop" -> setGait("gallop")
                "fallguard" -> controller.fallGuard = true
                "fallguardOff" -> controller.fallGuard = false
                "conveyor" -> setConveyor(true)
                "conveyorOff" -> setConveyor(false)
                "highstep" -> setHighStep(true)
                "highstepOff" -> setHighStep(false)
                "calibrate" -> tilt.calibrate()
                else -> return "unknown action"
            }
            return name
        }
    }

    /** Stops every source of walking; the robot keeps standing if the servos are enabled. */
    private fun stopMotion() {
        remoteVx = 0f; remoteWz = 0f; remoteMs = 0L
        setWalkTest(false)
        setAuto(false)
    }

    /** Access code for the remote, generated once and kept so the browser doesn't need a new one. */
    private fun remoteCode(): String {
        val prefs = getSharedPreferences("remote", MODE_PRIVATE)
        prefs.getString("code", null)?.let { return it }
        val code = "%06d".format(java.security.SecureRandom().nextInt(1_000_000))
        prefs.edit().putString("code", code).apply()
        return code
    }

    /** This phone's IPv4 address on the local network, if it has one. */
    private fun localIp(): String? = runCatching {
        java.net.NetworkInterface.getNetworkInterfaces().toList()
            .filter { it.isUp && !it.isLoopback }
            .flatMap { it.inetAddresses.toList() }
            .firstOrNull { it is java.net.Inet4Address && !it.isLoopbackAddress }
            ?.hostAddress
    }.getOrNull()

    private fun startRemote() {
        if (remote != null) return
        val code = remoteCode()
        remoteInfo = try {
            remote = RemoteServer(applicationContext, code, remoteHost).also { it.start() }
            "remote: http://${localIp() ?: "<phone ip>"}:${RemoteServer.PORT}   code $code"
        } catch (e: Exception) {
            remote = null
            "remote failed: ${e.message}"
        }
    }

    private fun stopRemote() {
        remote?.stop()
        remote = null
        remoteInfo = "remote: off"
    }

    private fun newSession(): Session = Session(this).also { s ->
        s.configure(s.config.apply {
            depthMode = if (s.isDepthModeSupported(Config.DepthMode.AUTOMATIC))
                Config.DepthMode.AUTOMATIC else Config.DepthMode.DISABLED
            updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
        })
    }

    /** Set from the browser: restart ARCore so the map origin and pose start again from zero. */
    @Volatile private var resetSession = false

    override fun onResume() {
        super.onResume()
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA)
            != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.CAMERA), 1)
            return
        }
        if (session == null) {
            when (ArCoreApk.getInstance().requestInstall(this, !installRequested)) {
                ArCoreApk.InstallStatus.INSTALL_REQUESTED -> { installRequested = true; return }
                ArCoreApk.InstallStatus.INSTALLED -> {}
            }
            session = newSession()
        }
        session?.resume()
        glView.onResume()
        arduino.start()
        tilt.start()
        controller.start()
        startRemote()
    }

    override fun onPause() {
        super.onPause()
        stopRemote()
        stopMotion()
        setServos(false)                    // the controller leaves the servos standing
        setLevel(false)
        setZero(false)
        controller.stop()
        tilt.stop()
        arduino.stop()
        glView.onPause()
        session?.pause()
    }

    override fun onDestroy() {
        session?.close()
        super.onDestroy()
    }

    override fun onRequestPermissionsResult(code: Int, perms: Array<out String>, results: IntArray) {
        super.onRequestPermissionsResult(code, perms, results)
        if (results.firstOrNull() != PackageManager.PERMISSION_GRANTED) finish()
    }

    /** Snapshot of everything the browser dashboard shows. Non-finite numbers are sent as 0. */
    private fun buildState(trackingState: String, cmd: Command, pose: FloatArray, yawDeg: Float): String {
        fun f(x: Float): Double = if (x.isFinite()) x.toDouble() else 0.0
        fun arr(vararg xs: Float) = org.json.JSONArray().apply { xs.forEach { put(f(it)) } }
        return org.json.JSONObject().apply {
            put("tracking", trackingState)
            put("servos", controller.enabled)
            put("walkTest", walkTest)
            put("crawl", controller.crawl)
            put("gallop", controller.gallop)
            put("highStep", controller.highStep)
            put("conveyor", controller.conveyor)
            put("fallGuard", controller.fallGuard)
            put("fallEvents", controller.fallEvents)
            put("autoResets", resetCount)
            put("auto", autoDrive)
            put("level", controller.balance)
            put("zero", controller.holdZero)
            put("remoteFresh", SystemClock.elapsedRealtime() - remoteMs < 500)
            put("usb", arduino.connected)
            put("usbNote", arduino.note)
            put("sent", arduino.sentCount)
            put("retries", arduino.retries)
            put("connects", arduino.connects)
            put("drops", arduino.drops)
            put("usbEvent", arduino.events)
            put("usbDevices", arduino.devices())
            put("tx", arduino.lastSent)
            put("rx", arduino.lastRx)
            put("vx", f(cmd.vx))
            put("wz", f(cmd.wz))
            put("pitch", f(Math.toDegrees(tilt.pitchUp.toDouble()).toFloat()))
            put("roll", f(Math.toDegrees(tilt.rollLeftUp.toDouble()).toFloat()))
            put("pose", arr(pose[0], pose[1], pose[2]))
            put("yaw", f(yawDeg))
            put("depthTrusted", f(DepthVisualizer.lastConfidentFraction * 100f))
            put("depthAny", f(DepthVisualizer.lastValidFraction * 100f))
            put("step", org.json.JSONObject().apply {
                put("ahead", stepDetector.ahead)
                put("blocking", stepDetector.blocking)
                put("climbable", stepDetector.climbable)
                put("climbing", stepDetector.climbing)
                put("remembered", stepDetector.rememberedDistMm != null)
                put("rememberedMm", f(stepDetector.rememberedDistMm ?: 0f))
                put("tall", stepDetector.tall)
                put("climbMax", RobotConfig.CLIMB_MAX_MM.toDouble())
                put("lift", f(minOf(RobotConfig.MAX_LIFT_MM, maxOf(RobotConfig.STEP_HEIGHT,
                    if (stepDetector.climbing) stepDetector.climbHeightMm + RobotConfig.CLIMB_MARGIN_MM else 0f))))
                put("stop", stepStop)
                put("heightMm", f(stepDetector.heightMm))
                put("distMm", f(stepDetector.distMm))
                put("floorMed", f(stepDetector.floorMedMm))
                put("noise", f(stepDetector.noiseMm))
                put("bias", f(stepDetector.floorBiasMm))
                put("min", StepDetector.STEP_MIN_MM.toDouble())
            })
            put("clear", arr(planner.lastLeft, planner.lastCentre, planner.lastRight))
            put("angles", arr(*controller.lastAngles))
        }.toString()
    }

    /**
     * Converts an ARCore camera image (YUV_420_888) to a small JPEG: every second pixel, so a
     * 640x480 image becomes 320x240. Keeps the work (and heat) of the browser stream low.
     */
    private fun yuvToJpeg(img: android.media.Image): ByteArray {
        val w = (img.width / 2) and 1.inv()          // even output size
        val h = (img.height / 2) and 1.inv()
        val nv21 = ByteArray(w * h * 3 / 2)
        val yPlane = img.planes[0]
        val uPlane = img.planes[1]
        val vPlane = img.planes[2]
        var pos = 0
        // Take each plane's buffer once: ARCore hands out a fresh buffer on every .buffer call,
        // so setting the position on one call and reading from another reads row 0 every time.
        val y = yPlane.buffer
        val u = uPlane.buffer
        val v = vPlane.buffer
        for (row in 0 until h) {
            val base = row * 2 * yPlane.rowStride
            for (col in 0 until w) nv21[pos++] = y.get(base + col * 2 * yPlane.pixelStride)
        }
        for (row in 0 until h / 2) {
            for (col in 0 until w / 2) {
                nv21[pos++] = v.get(row * 2 * vPlane.rowStride + col * 2 * vPlane.pixelStride)
                nv21[pos++] = u.get(row * 2 * uPlane.rowStride + col * 2 * uPlane.pixelStride)
            }
        }
        val out = java.io.ByteArrayOutputStream()
        android.graphics.YuvImage(nv21, android.graphics.ImageFormat.NV21, w, h, null)
            .compressToJpeg(android.graphics.Rect(0, 0, w, h), 55, out)
        return out.toByteArray()
    }

    // --- GLSurfaceView.Renderer (runs on the GL thread) ---

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0f, 0f, 0f, 1f)
        val tex = IntArray(1)
        GLES20.glGenTextures(1, tex, 0)
        cameraTexture = tex[0]
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTexture)
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        viewW = width; viewH = height; viewportChanged = true
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT)
        if (resetSession) {
            resetSession = false
            poseMs = 0L                                  // the new session's pose starts again from zero
            try { session?.pause(); session?.close() } catch (e: Exception) { /* already closed */ }
            session = try { newSession().also { it.resume() } } catch (e: Exception) { null }
            viewportChanged = true
        }
        val s = session ?: return
        s.setCameraTextureName(cameraTexture)
        if (viewportChanged) {
            s.setDisplayGeometry(Surface.ROTATION_90, viewW, viewH)
            viewportChanged = false
        }
        val frame = s.update()
        var tracking = frame.camera.trackingState == TrackingState.TRACKING

        // ARCore can run away on the robot (vibration, a bare floor): the pose then flies several
        // metres while the robot stands still and the depth turns to noise. The robot cannot move
        // faster than ~0.4 m/s, so a faster pose means tracking has diverged: restart ARCore and
        // ignore depth until it settles.
        val nowT = SystemClock.elapsedRealtime()
        val tr = frame.camera.pose.translation
        if (tracking) {
            val dtP = (nowT - poseMs) / 1000f
            if (poseMs > 0 && dtP in 0.01f..1f) {
                val dist = Math.sqrt(((tr[0] - poseX) * (tr[0] - poseX) + (tr[1] - poseY) * (tr[1] - poseY) +
                    (tr[2] - poseZ) * (tr[2] - poseZ)).toDouble()).toFloat()
                if (dist / dtP > MAX_POSE_SPEED && nowT - lastResetMs > 4000) {
                    lastResetMs = nowT
                    depthBadUntil = nowT + 3000
                    resetSession = true
                    resetCount++
                    tracking = false
                }
            }
        }
        poseMs = nowT; poseX = tr[0]; poseY = tr[1]; poseZ = tr[2]

        var cmd = Command.STOP
        var info = "tracking=${frame.camera.trackingState}"
        var depthBmp: Bitmap? = null
        try {
            frame.acquireDepthImage16Bits().use { img ->
                val plane = img.planes[0]
                val stride = plane.rowStride / 2
                val buf = plane.buffer.order(ByteOrder.LITTLE_ENDIAN).asShortBuffer()
                val intr = frame.camera.imageIntrinsics
                val focalYPerHeight = intr.focalLength[1] / intr.imageDimensions[1]
                val frameBmp = DepthVisualizer.render(buf, img.width, img.height, stride)
                val nowD = SystemClock.elapsedRealtime()
                val good = DepthVisualizer.lastConfidentFraction >= MIN_GOOD_DEPTH && nowD > depthBadUntil
                if (good) {
                    // Only a frame with enough confident pixels drives the step detector and planner.
                    stepDetector.update(buf, img.width, img.height, stride, focalYPerHeight)
                    if (tracking) {
                        cmd = planner.plan(buf, img.width, img.height, stride, focalYPerHeight)
                    }
                    stepDetector.annotate(frameBmp)
                    lastGoodBmp = frameBmp; lastGoodMs = nowD
                    depthBmp = frameBmp
                } else if (nowD - lastGoodMs < DEPTH_HOLD_MS && lastGoodBmp != null) {
                    // Shaking or no parallax: keep showing the last good picture instead of black
                    // or colour noise, and keep the last step reading. The planner has no fresh
                    // data, so the command stays STOP (cmd is only set from a good frame).
                    depthBmp = lastGoodBmp
                } else {
                    stepDetector.clear()
                    depthBmp = frameBmp
                }
            }
            info += "\nclearance L=%.2f C=%.2f R=%.2f m".format(
                planner.lastLeft, planner.lastCentre, planner.lastRight)
        } catch (e: NotYetAvailableException) {
            info += " (no depth yet - move the phone)"
            stepDetector.clear()
        }
        val p = frame.camera.pose.translation
        val zAxis = frame.camera.pose.zAxis       // the camera looks along -Z
        val yawDeg = Math.toDegrees(Math.atan2(-zAxis[0].toDouble(), zAxis[2].toDouble())).toFloat()
        val nowMs = SystemClock.elapsedRealtime()

        val stepBlock = stepStop && stepDetector.blocking
        // A step the legs can reach: lift the feet higher and keep walking. The step drops out of
        // the camera's view before the feet reach it, so it is remembered and counted down.
        val gaitHz = if ((controller.crawl || controller.conveyor) && !controller.highStep) 1.0f else RobotConfig.GAIT_HZ
        stepDetector.track(nowMs, tracking, p[0], p[2], yawDeg, prevVx * RobotConfig.STRIDE_MAX * gaitHz)
        controller.climbHeight = if (stepDetector.climbing) stepDetector.climbHeightMm else 0f

        // Who drives the legs: Walk test, then a fresh browser command, then the planner if Auto
        // is on. A browser command older than 500 ms counts as released, so losing the Wi-Fi
        // link makes the robot stop walking.
        val remoteFresh = nowMs - remoteMs < 500
        cmd = when {
            walkTest -> Command(1.0f, 0f, 0f)
            remoteFresh -> Command(remoteVx, 0f, remoteWz)
            autoDrive -> if (stepBlock) Command(0f, 0f, if (planner.lastLeft >= planner.lastRight) 0.7f else -0.7f) else cmd
            else -> Command.STOP
        }
        // Never walk forward into a step; turning on the spot is still allowed.
        if (stepBlock && cmd.vx > 0f) cmd = Command(0f, 0f, cmd.wz)
        controller.setCommand(cmd)
        prevVx = cmd.vx

        // Colour picture for the browser, only while it is being requested (at most 5 per second).
        if (nowMs - camWantMs < 1500 && nowMs - lastRgbMs > 200) {
            lastRgbMs = nowMs
            try {
                frame.acquireCameraImage().use { rgbJpeg = yuvToJpeg(it) }
            } catch (e: Exception) { /* no image this frame */ }
        }
        depthBitmap = depthBmp
        if (nowMs - lastStateMs > 150) {
            lastStateMs = nowMs
            stateJson = buildState(frame.camera.trackingState.name, cmd, p, yawDeg)
        }
        val text = "$remoteInfo\n$info\nusb=${if (arduino.connected) "open" else if (arduino.devices() != "none") "PORT CLOSED, device still listed" else "NO DEVICE"} (${arduino.note}) sent=${arduino.sentCount} retries=${arduino.retries} " +
            "servos=${controller.enabled} walkTest=$walkTest level=${controller.balance}\n" +
            "link: connects=${arduino.connects} drops=${arduino.drops} devices now: ${arduino.devices()}\nusb events:\n   ${arduino.events}\n" +
            "tx: ${arduino.lastSent}\nrx: ${arduino.lastRx}\n" +
            "cmd vx=%.2f wz=%.2f\ntilt pitch=%.1f roll=%.1f deg\npose x=%.2f y=%.2f z=%.2f".format(
                cmd.vx, cmd.wz, Math.toDegrees(tilt.pitchUp.toDouble()),
                Math.toDegrees(tilt.rollLeftUp.toDouble()), p[0], p[1], p[2])
        val bmp = depthBmp
        runOnUiThread {
            status.text = text
            if (bmp != null) depthView.setImageBitmap(bmp)
            legsView.angles = controller.lastAngles
            legsView.invalidate()
        }
    }
}
