package com.isdc2027.gcs

import android.app.NativeActivity
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Bundle
import android.util.Log
import com.hoho.android.usbserial.driver.UsbSerialDriver
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import java.io.IOException
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Standalone NativeActivity host + multi-band USB OTG telemetry/LoRa router for ISDC 2027 GCS.
 *
 * Bridges:
 *  - SiK 433 / 868 / 915 MHz telemetry radios, Pixhawk native USB-C, FTDI/CH340 adapters
 *    bidirectionally <-> 127.0.0.1:14550 (MAVLink UDP read by Rust `MavlinkUdpReader`)
 *  - ESP32 / LoRa Spotter / Kill TX / Reyax / Wio-E5 dongles
 *    bidirectionally <-> 127.0.0.1:14556 (TCP stream read by Rust `gcs-lora-bridge`)
 */
class IsdcMainActivity : NativeActivity() {

    companion object {
        private const val TAG = "ISDC_OTG"
        private const val ACTION_USB_PERMISSION = "com.isdc2027.gcs.USB_PERMISSION"
        private const val MAVLINK_UDP_PORT = 14550
        private const val LORA_TCP_PORT = 14556
        private val FC_NATIVE_VIDS = setOf(0x2DAE, 0x3162, 0x1209, 0x26AC, 0x0483)
        private val ESP32_NATIVE_VIDS = setOf(0x303A)
    }

    private lateinit var usbManager: UsbManager
    private var multicastLock: WifiManager.MulticastLock? = null
    private val running = AtomicBoolean(true)

    private val activeDevices = ConcurrentHashMap<Int, ActiveBridge>()
    private val pendingPermissions = ConcurrentHashMap.newKeySet<Int>()

    private var loraServer: ServerSocket? = null
    private val loraClients = CopyOnWriteArrayList<Socket>()

    private class ActiveBridge(
        val deviceId: Int,
        val port: UsbSerialPort,
        val stopFlag: AtomicBoolean = AtomicBoolean(false),
    )

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            when (intent.action) {
                ACTION_USB_PERMISSION -> {
                    val dev: UsbDevice? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                        intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                    } else {
                        @Suppress("DEPRECATION")
                        intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
                    }
                    if (dev != null) {
                        pendingPermissions.remove(dev.deviceId)
                        if (intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                            probeAndOpenDevice(dev)
                        } else {
                            Log.w(TAG, "USB OTG permission denied for ${dev.deviceName}")
                        }
                    }
                }
                UsbManager.ACTION_USB_DEVICE_ATTACHED -> scanUsbDrivers()
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    val dev: UsbDevice? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                        intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                    } else {
                        @Suppress("DEPRECATION")
                        intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
                    }
                    dev?.let { detachDevice(it.deviceId) }
                }
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        usbManager = getSystemService(Context.USB_SERVICE) as UsbManager

        try {
            val wifi = applicationContext.getSystemService(Context.WIFI_SERVICE) as? WifiManager
            multicastLock = wifi?.createMulticastLock("isdc_gcs_mcast")?.apply {
                setReferenceCounted(true)
                acquire()
            }
        } catch (e: Exception) {
            Log.w(TAG, "MulticastLock unavailable: ${e.message}")
        }

        val filter = IntentFilter().apply {
            addAction(ACTION_USB_PERMISSION)
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            registerReceiver(usbReceiver, filter, Context.RECEIVER_NOT_EXPORTED)
        } else {
            registerReceiver(usbReceiver, filter)
        }

        startLoraTcpBridge()
        startUsbWatchdogLoop()
        scanUsbDrivers()
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        scanUsbDrivers()
    }

    override fun onDestroy() {
        running.set(false)
        try {
            unregisterReceiver(usbReceiver)
        } catch (_: Exception) {
        }
        for (id in activeDevices.keys.toList()) {
            detachDevice(id)
        }
        loraClients.forEach { runCatching { it.close() } }
        loraClients.clear()
        runCatching { loraServer?.close() }
        runCatching {
            if (multicastLock?.isHeld == true) {
                multicastLock?.release()
            }
        }
        super.onDestroy()
    }

    private fun startUsbWatchdogLoop() {
        Thread({
            while (running.get()) {
                try {
                    scanUsbDrivers()
                    Thread.sleep(3000)
                } catch (_: InterruptedException) {
                    break
                } catch (e: Exception) {
                    Log.w(TAG, "USB watchdog tick error: ${e.message}")
                }
            }
        }, "ISDC-USB-Watchdog").start()
    }

    private fun startLoraTcpBridge() {
        Thread({
            try {
                val srv = ServerSocket(LORA_TCP_PORT, 4, InetAddress.getByName("127.0.0.1"))
                loraServer = srv
                while (running.get()) {
                    val sock = srv.accept()
                    sock.tcpNoDelay = true
                    loraClients.add(sock)
                    Thread({
                        val buf = ByteArray(1024)
                        try {
                            val inp = sock.getInputStream()
                            while (running.get() && !sock.isClosed) {
                                val n = inp.read(buf)
                                if (n <= 0) break
                                val payload = buf.copyOf(n)
                                // Forward outbound LoRa commands (`KILL`, `PING`, `AT+BAND?`) to attached serial ports
                                activeDevices.values.forEach { bridge ->
                                    if (!bridge.stopFlag.get()) {
                                        runCatching { bridge.port.write(payload, 50) }
                                    }
                                }
                            }
                        } catch (_: Exception) {
                        } finally {
                            loraClients.remove(sock)
                            runCatching { sock.close() }
                        }
                    }, "ISDC-LoRa-TCP-TX").start()
                }
            } catch (e: Exception) {
                Log.w(TAG, "LoRa TCP bridge stopped: ${e.message}")
            }
        }, "ISDC-LoRa-TCP-Srv").start()
    }

    private fun scanUsbDrivers() {
        val drivers: List<UsbSerialDriver> = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
        for (driver in drivers) {
            val dev = driver.device
            if (activeDevices.containsKey(dev.deviceId)) continue
            if (usbManager.hasPermission(dev)) {
                probeAndOpenDevice(dev, driver)
            } else if (pendingPermissions.add(dev.deviceId)) {
                val permIntent = Intent(ACTION_USB_PERMISSION).apply { setPackage(packageName) }
                val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                    PendingIntent.FLAG_MUTABLE
                } else {
                    0
                }
                val pi = PendingIntent.getBroadcast(this, dev.deviceId, permIntent, flags)
                usbManager.requestPermission(dev, pi)
            }
        }
    }

    private fun probeAndOpenDevice(dev: UsbDevice, preDriver: UsbSerialDriver? = null) {
        if (activeDevices.containsKey(dev.deviceId)) return
        val driver = preDriver ?: UsbSerialProber.getDefaultProber().probeDevice(dev) ?: return
        val port = driver.ports.firstOrNull() ?: return
        val conn = usbManager.openDevice(dev) ?: return

        try {
            port.open(conn)
            val isFcNative = dev.vendorId in FC_NATIVE_VIDS
            val isEspNative = dev.vendorId in ESP32_NATIVE_VIDS
            val initialBaud = if (isFcNative || isEspNative) 115200 else 57600
            port.setParameters(initialBaud, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
            runCatching {
                port.dtr = !isEspNative
                port.rts = !isEspNative
            }
        } catch (e: Exception) {
            Log.e(TAG, "Failed opening USB device ${dev.deviceName}: ${e.message}")
            runCatching { port.close() }
            return
        }

        val bridge = ActiveBridge(dev.deviceId, port)
        activeDevices[dev.deviceId] = bridge
        startBridgeWorker(dev, bridge)
    }

    private fun detachDevice(deviceId: Int) {
        activeDevices.remove(deviceId)?.let { bridge ->
            bridge.stopFlag.set(true)
            runCatching { bridge.port.close() }
            Log.i(TAG, "Detached USB OTG device $deviceId")
        }
    }

    private fun startBridgeWorker(dev: UsbDevice, bridge: ActiveBridge) {
        Thread({
            val port = bridge.port
            val isFcNative = dev.vendorId in FC_NATIVE_VIDS
            val isEspNative = dev.vendorId in ESP32_NATIVE_VIDS

            val bauds = when {
                isEspNative -> intArrayOf(115200)
                isFcNative -> intArrayOf(115200, 921600, 57600)
                else -> intArrayOf(57600, 115200, 921600, 230400) // SiK 433 / 868 / 915 MHz + USB-UART
            }

            var modeIsLora = isEspNative
            var detectedBaud = bauds[0]

            // Quick protocol + auto-baud probe across SiK / Pixhawk / ESP32-SX1262 links
            val probeBuf = ByteArray(512)
            if (!isEspNative && !isFcNative) {
                outer@ for (b in bauds) {
                    if (bridge.stopFlag.get() || !running.get()) return@Thread
                    runCatching {
                        port.setParameters(b, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                    }
                    val deadline = System.currentTimeMillis() + 350L
                    val sample = StringBuilder()
                    while (System.currentTimeMillis() < deadline && !bridge.stopFlag.get()) {
                        val n = try {
                            port.read(probeBuf, 40)
                        } catch (_: IOException) {
                            break
                        }
                        if (n > 0) {
                            val hasMav = (0 until n).any { i ->
                                probeBuf[i] == 0xFD.toByte() || probeBuf[i] == 0xFE.toByte()
                            }
                            if (hasMav) {
                                detectedBaud = b
                                modeIsLora = false
                                forwardToMavlinkUdpPlaceholder(probeBuf, n)
                                break@outer
                            }
                            sample.append(String(probeBuf, 0, n, Charsets.ISO_8859_1))
                            val txt = sample.toString()
                            if (txt.contains("{") || txt.contains("+RCV") || txt.contains("+BAND") ||
                                txt.contains("KILL") || txt.contains("ARMED_OK") || txt.contains("RSSI=")
                            ) {
                                detectedBaud = b
                                modeIsLora = true
                                broadcastLoraBytes(probeBuf, n)
                                break@outer
                            }
                        }
                    }
                }
                if (!modeIsLora) {
                    runCatching {
                        port.setParameters(detectedBaud, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                    }
                }
            }

            if (modeIsLora) {
                Log.i(TAG, "USB OTG device ${dev.deviceName} bound as LoRa bridge @ $detectedBaud")
                val buf = ByteArray(1024)
                while (!bridge.stopFlag.get() && running.get()) {
                    try {
                        val n = port.read(buf, 50)
                        if (n > 0) {
                            broadcastLoraBytes(buf, n)
                        }
                    } catch (e: IOException) {
                        Log.w(TAG, "LoRa USB read error: ${e.message}")
                        break
                    }
                }
            } else {
                Log.i(TAG, "USB OTG device ${dev.deviceName} bound as MAVLink @ $detectedBaud")
                bridgeMavlinkUdp(bridge, port)
            }
            detachDevice(dev.deviceId)
        }, "ISDC-USB-Bridge-${dev.deviceId}").start()
    }

    private fun forwardToMavlinkUdpPlaceholder(data: ByteArray, len: Int) {
        runCatching {
            DatagramSocket().use { tmp ->
                tmp.send(
                    DatagramPacket(
                        data,
                        len,
                        InetAddress.getByName("127.0.0.1"),
                        MAVLINK_UDP_PORT,
                    ),
                )
            }
        }
    }

    private fun broadcastLoraBytes(buf: ByteArray, len: Int) {
        val slice = buf.copyOf(len)
        for (sock in loraClients) {
            try {
                sock.getOutputStream().write(slice)
            } catch (_: IOException) {
                loraClients.remove(sock)
                runCatching { sock.close() }
            }
        }
    }

    private fun bridgeMavlinkUdp(bridge: ActiveBridge, port: UsbSerialPort) {
        val udp = DatagramSocket(0, InetAddress.getByName("127.0.0.1"))
        val gcsAddr = InetAddress.getByName("127.0.0.1")

        val txThread = Thread({
            val pktBuf = ByteArray(2048)
            val pkt = DatagramPacket(pktBuf, pktBuf.size)
            while (!bridge.stopFlag.get() && running.get() && !udp.isClosed) {
                try {
                    udp.receive(pkt)
                    if (pkt.length > 0) {
                        port.write(pkt.data.copyOfRange(pkt.offset, pkt.offset + pkt.length), 80)
                    }
                } catch (_: IOException) {
                    if (bridge.stopFlag.get() || !running.get()) break
                }
            }
        }, "ISDC-MAV-UDP-TX")
        txThread.start()

        val rxBuf = ByteArray(1024)
        try {
            while (!bridge.stopFlag.get() && running.get()) {
                val n = port.read(rxBuf, 25)
                if (n > 0) {
                    val out = DatagramPacket(rxBuf, n, gcsAddr, MAVLINK_UDP_PORT)
                    udp.send(out)
                }
            }
        } catch (e: IOException) {
            Log.w(TAG, "MAVLink USB OTG closed: ${e.message}")
        } finally {
            runCatching { udp.close() }
            runCatching { txThread.interrupt() }
        }
    }
}
