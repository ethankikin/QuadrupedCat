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
            val what = if (i.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) "attached" else "detached"
            events = "$what at ${java.text.SimpleDateFormat("HH:mm:ss", Locale.US).format(java.util.Date())}"
            if (i.action == UsbManager.ACTION_USB_DEVICE_ATTACHED) {
                connect()
            } else {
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
            rxTotal = 0
            dtrAsserted = false
            connects++
            note = "open"
        } catch (e: Exception) {
            note = "open failed: ${e.message}"
            close()
        }
    }

    // Link statistics for the on-screen debug line.
    @Volatile var connects = 0; private set
    @Volatile var drops = 0; private set
    @Volatile var events = "none"; private set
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
            for (i in 0 until n) {
                val c = rxBuf[i].toInt().toChar()
                if (c == '\n') {
                    if (rxLine.isNotEmpty()) lastRx = rxLine.toString()
                    rxLine.setLength(0)
                } else if (c != '\r' && rxLine.length < 200) {
                    rxLine.append(c)
                }
            }
        } catch (e: Exception) {
            note = "read failed: ${e.message}"
            close()
        }
    }

    @Synchronized
    private fun close() {
        runCatching { port?.close() }
        port = null
    }
}
