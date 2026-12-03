package com.quadruped.cat

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbManager
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import java.util.Locale

/** Sends servo angles to the Arduino over USB serial (see QuadrupedFirmware.ino). */
class ArduinoLink(private val context: Context) {

    private val usb = context.getSystemService(Context.USB_SERVICE) as UsbManager
    private var port: UsbSerialPort? = null

    val connected: Boolean get() = port != null

    private val permissionAction = "com.quadruped.cat.USB_PERMISSION"

    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context, i: Intent) {
            if (i.action == permissionAction) connect()
        }
    }

    /** Plug / unplug events from the system, so a re-attached Mega is picked up straight away. */
    private val usbEventReceiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context, i: Intent) {
            val dev = if (android.os.Build.VERSION.SDK_INT >= 33)
                i.getParcelableExtra(UsbManager.EXTRA_DEVICE, android.hardware.usb.UsbDevice::class.java)
            else @Suppress("DEPRECATION") i.getParcelableExtra<android.hardware.usb.UsbDevice>(UsbManager.EXTRA_DEVICE)
            val what = dev?.let { "%04X:%04X %s".format(it.vendorId, it.productId, it.deviceName) } ?: "?"
            if (i.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) {
                log("ACTION_USB_DEVICE_ATTACHED $what | devices=[${devices()}]")
                connect()
            } else {
                val since = System.currentTimeMillis() - lastErrorMs
                val after = if (lastError.isNotEmpty() && since < 5000) " ${since}ms after serial error [$lastError]"
                            else " (no serial error in the last 5 s)"
                log("ACTION_USB_DEVICE_DETACHED $what$after | devices=[${devices()}]")
                drops++
                close()
            }
        }
    }

    fun start() {
        val filter = IntentFilter(permissionAction)
        context.registerReceiver(receiver, filter, Context.RECEIVER_NOT_EXPORTED)
        // Protected system broadcasts: only the system can send these.
        val usbFilter = IntentFilter().apply {
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        context.registerReceiver(usbEventReceiver, usbFilter, Context.RECEIVER_EXPORTED)
        connect()
    }

    fun stop() {
        runCatching { context.unregisterReceiver(receiver) }
        runCatching { context.unregisterReceiver(usbEventReceiver) }
        close()
    }

    /** Opens the first serial device, requesting permission first if needed. */
    @Synchronized
    fun connect() {
        if (port != null) return
        // After a failure give the USB serial chip a moment before reopening. Reopening at once
        // (as before) just stalled again and produced a rapid open/fail loop.
        if (System.currentTimeMillis() - closedMs < 1500) return
        val driver = UsbSerialProber.getDefaultProber().findAllDrivers(usb).firstOrNull()
        if (driver == null) {
            val all = usb.deviceList.values.joinToString { "%04X:%04X".format(it.vendorId, it.productId) }
            note = "no serial driver found (USB devices: ${all.ifEmpty { "none" }})"
            return
        }
        if (!usb.hasPermission(driver.device)) {
            note = "waiting for USB permission - tap OK on the popup"
            val pi = PendingIntent.getBroadcast(
                context, 0,
                Intent(permissionAction).setPackage(context.packageName),
                PendingIntent.FLAG_MUTABLE
            )
            usb.requestPermission(driver.device, pi)
            return
        }
        val conn = usb.openDevice(driver.device)
        if (conn == null) {
            note = "openDevice failed"
            return
        }
        try {
            port = driver.ports[0].also {
                it.open(conn)
                it.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                // Do NOT assert DTR here: on the Mega it resets the board, which detaches every
                // servo (the legs go limp) each time the link reconnects. drain() asserts it only
                // as a fallback if the board stays silent.
                it.dtr = false
                it.rts = false
            }
            openMs = System.currentTimeMillis()
            lastDataMs = openMs; silent = false; lastOk = -1; lastAtt = -1
            rxTotal = 0
            rxLine.setLength(0)
            io = SerialInputOutputManager(port, ioListener).also { it.start() }
            dtrAsserted = false
            connects++
            note = "open"
            log("opened")
        } catch (e: Exception) {
            note = "open failed: ${e.message}"
            close()
        }
    }

    // Link statistics for the on-screen debug line.
    @Volatile var connects = 0; private set
    @Volatile var drops = 0; private set
    @Volatile var events = "none"; private set
    private val history = ArrayDeque<String>()

    /** Everything UsbManager currently lists (vendor:product and system name), or "none". */
    fun devices(): String =
        usb.deviceList.values.joinToString { "%04X:%04X %s".format(it.vendorId, it.productId, it.deviceName) }
            .ifEmpty { "none" }

    @Volatile private var lastError = ""
    @Volatile private var lastErrorMs = 0L
    private val handler = android.os.Handler(android.os.Looper.getMainLooper())

    /**
     * Records a serial failure with the exact exception and the system's device list at that
     * moment, then again 1 s later (a real unplug shows up in the list, a stalled chip doesn't).
     */
    private fun serialError(kind: String, e: Exception?, message: String?) {
        val text = if (e != null) "${e.javaClass.simpleName}: ${e.message}" else message ?: "?"
        lastError = "$kind $text"
        lastErrorMs = System.currentTimeMillis()
        log("$kind $text | devices=[${devices()}]")
        handler.postDelayed({ log("1 s after $kind: devices=[${devices()}]") }, 1000)
    }

    /** Keeps the last few link events (newest first) with the time and how long the port had been open. */
    @Synchronized
    private fun log(msg: String) {
        val t = java.text.SimpleDateFormat("HH:mm:ss", Locale.US).format(java.util.Date())
        val up = if (port != null) " (open ${(System.currentTimeMillis() - openMs) / 1000}s, rx=$rxTotal)" else ""
        history.addFirst("$t $msg$up${phoneState()}")
        while (history.size > 14) history.removeLast()
        events = history.joinToString("\n   ")
        eventLog.add(UsbEvent(++eventCount, android.os.SystemClock.elapsedRealtime() - startMs, msg))
        while (eventLog.size > 1000) eventLog.removeAt(0)
    }

    /** One row of the dashboard's USB table. [ms] is the time since the app started. */
    class UsbEvent(val n: Int, val ms: Long, val text: String)
    private val eventLog = ArrayList<UsbEvent>()
    @Volatile var eventCount = 0; private set
    private val startMs = android.os.SystemClock.elapsedRealtime()

    /** Events numbered above [after], oldest first. */
    @Synchronized
    fun eventsAfter(after: Int): List<UsbEvent> = eventLog.filter { it.n > after }

    // Notices when the set of USB devices Android lists changes (checked a few times a second).
    private var lastDevices: String? = null
    private var lastDevCheckMs = 0L
    private fun watchDevices() {
        val now = android.os.SystemClock.elapsedRealtime()
        if (now - lastDevCheckMs < 250) return
        lastDevCheckMs = now
        val cur = devices()
        val prev = lastDevices
        lastDevices = cur
        if (prev == null) log("device list at start: [$cur]")
        else if (prev != cur) log("device list changed: [$prev] -> [$cur]")
    }
    /** Phone battery level and temperature, to spot OTG power or heat problems. */
    private fun phoneState(): String {
        val b = context.registerReceiver(null, IntentFilter(Intent.ACTION_BATTERY_CHANGED)) ?: return ""
        val level = b.getIntExtra("level", -1)
        val temp = b.getIntExtra("temperature", 0) / 10f
        val volt = b.getIntExtra("voltage", 0)
        return " [phone ${level}% ${temp}C ${volt}mV]"
    }
    private var openMs = 0L
    private var rxTotal = 0L
    private var dtrAsserted = false

    /** Human-readable connection state / last error, shown in the UI. */
    @Volatile var note = "starting"; private set
    @Volatile var sentCount = 0; private set
    @Volatile var lastSent = ""; private set

    /** Sends 8 servo angles in degrees: A,a0,...,a7 (hip, knee per leg; FL, FR, RL, RR). */
    fun sendAngles(angles: FloatArray, force: Boolean = false) {
        // Normal updates are limited to 25 Hz (the servos are slew-limited, so more adds nothing
        // and just loads the USB link). Pass force = true for one-off poses that must go out.
        val now = System.nanoTime()
        if (!force && now - lastWriteNs < 40_000_000L) return
        // A pose that hasn't moved is only repeated as a keep-alive 4 times a second: every write
        // is a chance for the USB link to stall, and a standing robot needs almost none.
        val prev = lastAngles
        val unchanged = prev != null && angles.indices.all { Math.abs(angles[it] - prev[it]) < 0.15f }
        if (!force && unchanged && now - lastWriteNs < 250_000_000L) return
        lastWriteNs = now
        lastAngles = angles.copyOf()
        write(angles.joinToString(",", "A,", "\n") { String.format(Locale.US, "%.1f", it) })
    }

    private var lastWriteNs = 0L
    private var lastAngles: FloatArray? = null

    @Synchronized
    private fun write(line: String) {
        val p = port ?: return
        val bytes = line.toByteArray(Charsets.US_ASCII)
        var error: String? = null
        var lastEx: Exception? = null
        // A single failed transfer is retried: closing and reopening the port resets the Mega
        // (DTR), which drops the servo signals, so only give up after repeated failures.
        for (attempt in 0 until 3) {
            try {
                p.write(bytes, 300)
                sentCount++
                lastSent = line.trim()
                if (attempt > 0) retries++
                return
            } catch (e: Exception) {
                error = e.message
                lastEx = e
                try { Thread.sleep(20) } catch (_: InterruptedException) {}
            }
        }
        note = "write failed 3x: $error"
        serialError("WRITE failed 3x", lastEx, error)
        drops++
        close()  // unplugged or failed; reconnect via connect()
    }

    /** Number of writes that only succeeded after a retry (a sign of a flaky link). */
    @Volatile var retries = 0; private set

    private val rxBuf = ByteArray(256)
    private val rxLine = StringBuilder()
    /** Last complete line received from the Arduino (its STAT report), for the UI. */
    @Volatile var lastRx = ""; private set

    /**
     * Reads and discards whatever the Arduino has sent. Must be called regularly: if the phone
     * never reads, the Arduino's USB-serial chip can stall and writes then time out.
     */
    fun drain() {
        watchDevices()
        val p = port ?: return
        // Fallback: if the board says nothing for a few seconds, assert DTR once (some
        // boards only talk with it set). On a Mega this resets the board.
        if (!dtrAsserted && rxTotal == 0L && System.currentTimeMillis() - openMs > 4000) {
            dtrAsserted = true
            try { p.dtr = true; note = "no data from board - asserted DTR" } catch (_: Exception) {}
        }
        watchBoard(false)
    }

    /**
     * Incoming bytes arrive on the library's reader thread (SerialInputOutputManager), which
     * blocks waiting for data. This replaces polling the port with a 5 ms read timeout from the
     * control loop, which on this phone seems to leave the Mega's USB chip refusing writes.
     */
    private val ioListener = object : SerialInputOutputManager.Listener {
        override fun onNewData(data: ByteArray) {
            val n = data.size
            rxTotal += n
            watchBoard(true)
            for (i in 0 until n) {
                val c = data[i].toInt().toChar()
                if (c == '\n') {
                    if (rxLine.isNotEmpty()) {
                        lastRx = rxLine.toString()
                        if (lastRx.startsWith("STAT")) checkStat(lastRx)
                    }
                    rxLine.setLength(0)
                } else if (c != '\r' && rxLine.length < 200) {
                    rxLine.append(c)
                }
            }
        }

        override fun onRunError(e: Exception) {
            synchronized(this@ArduinoLink) {
                if (io == null) return                       // we closed the port ourselves
                note = "read failed: ${e.message}"
                serialError("READ failed", e, null)
                drops++
                close()
            }
        }
    }

    private var io: SerialInputOutputManager? = null

    // --- Board watchdog: notices the Arduino going silent or restarting while the USB port stays open ---
    private var lastDataMs = 0L
    private var silent = false
    private var lastOk = -1L
    private var lastAtt = -1

    private fun watchBoard(gotData: Boolean) {
        val now = System.currentTimeMillis()
        if (gotData) {
            if (silent) log("board data RESUMED after ${(now - lastDataMs) / 1000f}s of silence")
            silent = false
            lastDataMs = now
        } else if (!silent && lastDataMs != 0L && now - lastDataMs > 2500) {
            silent = true
            log("board went SILENT (no STAT for 2.5s) - port still open")
        }
    }

    /** STAT att=1 mode=A ok=123 ...: a falling ok counter or att 1 -> 0 means the board restarted. */
    private fun checkStat(line: String) {
        val ok = Regex("ok=(\\d+)").find(line)?.groupValues?.get(1)?.toLongOrNull() ?: return
        val att = Regex("att=(\\d)").find(line)?.groupValues?.get(1)?.toIntOrNull() ?: -1
        if ((lastOk >= 0 && ok < lastOk) || (lastAtt == 1 && att == 0)) {
            log("ARDUINO RESET (counters restarted: ok $lastOk -> $ok, att $lastAtt -> $att)")
        }
        lastOk = ok
        lastAtt = att
    }

    private var closedMs = 0L

    @Synchronized
    private fun close() {
        val m = io
        io = null
        runCatching { m?.stop() }
        runCatching { port?.close() }
        port = null
        closedMs = System.currentTimeMillis()
    }
}
