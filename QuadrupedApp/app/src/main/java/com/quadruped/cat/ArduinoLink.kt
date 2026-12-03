package com.quadruped.cat

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbManager
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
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
            if (i.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) {
                log("ATTACHED by system")
                connect()
            } else {
                log("DETACHED by system (device vanished)")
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

    /** Keeps the last few link events (newest first) with the time and how long the port had been open. */
    @Synchronized
    private fun log(msg: String) {
        val t = java.text.SimpleDateFormat("HH:mm:ss", Locale.US).format(java.util.Date())
        val up = if (port != null) " (open ${(System.currentTimeMillis() - openMs) / 1000}s, rx=$rxTotal)" else ""
        history.addFirst("$t $msg$up${phoneState()}")
        while (history.size > 5) history.removeLast()
        events = history.joinToString("\n   ")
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
        lastWriteNs = now
        write(angles.joinToString(",", "A,", "\n") { String.format(Locale.US, "%.1f", it) })
    }

    private var lastWriteNs = 0L

    @Synchronized
    private fun write(line: String) {
        val p = port ?: return
        val bytes = line.toByteArray(Charsets.US_ASCII)
        var error: String? = null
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
                try { Thread.sleep(20) } catch (_: InterruptedException) {}
            }
        }
        note = "write failed 3x: $error"
        log("WRITE failed 3x: $error")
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
    @Synchronized
    fun drain() {
        val p = port ?: return
        try {
            val n = p.read(rxBuf, 5)
            rxTotal += n
            // Fallback: if the board says nothing for a few seconds, assert DTR once (some
            // boards only talk with it set). On a Mega this resets the board.
            if (!dtrAsserted && rxTotal == 0L && System.currentTimeMillis() - openMs > 4000) {
                p.dtr = true
                dtrAsserted = true
                note = "no data from board - asserted DTR"
            }
            watchBoard(n > 0)
            for (i in 0 until n) {
                val c = rxBuf[i].toInt().toChar()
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
        } catch (e: Exception) {
            note = "read failed: ${e.message}"
            log("READ failed: ${e.message}")
            close()
        }
    }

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
        runCatching { port?.close() }
        port = null
        closedMs = System.currentTimeMillis()
    }
}
