package com.nml.exo.remote

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.Context
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import androidx.lifecycle.LiveData
import androidx.lifecycle.MutableLiveData
import java.io.IOException
import java.io.OutputStream
import java.util.UUID
import java.util.concurrent.Executors

data class BluetoothUiState(
    val connected: Boolean = false,
    val connecting: Boolean = false,
    val deviceName: String? = null,
    val deviceAddress: String? = null,
    val error: String? = null
)

/** Owns the short-lived RFCOMM connection used by the HC-05-compatible port. */
class BluetoothSerialManager(context: Context) {
    companion object {
        private const val TAG = "ExoBluetooth"
        val SPP_UUID: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
        private const val HEARTBEAT_PERIOD_MS = 3_000L
        private const val HEARTBEAT_MAX_MISSES = 3
        private const val ASSIST_HEARTBEAT_PERIOD_MS = 250L
        private const val INFO_CAPTURE_TIMEOUT_MS = 1_200L
        private const val INFO_CAPTURE_QUIET_MS = 220L
    }

    private val appContext = context.applicationContext
    private val adapter: BluetoothAdapter? =
        (appContext.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager)?.adapter
    private val executor = Executors.newCachedThreadPool()
    private val mainHandler = Handler(Looper.getMainLooper())
    private val _state = MutableLiveData(BluetoothUiState())
    val state: LiveData<BluetoothUiState> = _state
    private val _received = MutableLiveData<String>()
    val received: LiveData<String> = _received
    private val _heartbeatAlive = MutableLiveData(false)
    val heartbeatAlive: LiveData<Boolean> = _heartbeatAlive
    private val _deviceInfo = MutableLiveData<String?>()
    val deviceInfo: LiveData<String?> = _deviceInfo

    @Volatile private var socket: BluetoothSocket? = null
    @Volatile private var output: OutputStream? = null
    @Volatile private var lastFirmwareHeartbeatAt = 0L
    @Volatile private var heartbeatProbePending = false
    @Volatile private var heartbeatMisses = 0
    @Volatile private var assistLeaseActive = false
    @Volatile private var capturingInfo = false
    private val infoLines = mutableListOf<String>()
    private val finishInfoCapture = Runnable { finishInfoCapture() }

    private val heartbeatMonitor = object : Runnable {
        override fun run() {
            val localSocket = socket ?: return
            if (heartbeatProbePending) {
                heartbeatMisses = (heartbeatMisses + 1).coerceAtMost(HEARTBEAT_MAX_MISSES)
                Log.w(TAG, "HEARTBEAT_MISS strike=$heartbeatMisses/$HEARTBEAT_MAX_MISSES")
            }
            if (heartbeatMisses >= HEARTBEAT_MAX_MISSES) {
                Log.w(TAG, "HEARTBEAT_TIMEOUT strikes=$heartbeatMisses/$HEARTBEAT_MAX_MISSES")
                if (socket === localSocket) {
                    disconnectImmediate("Firmware heartbeat timed out")
                }
                return
            }

            // The firmware probes the app too. This reverse probe prevents a
            // stale RFCOMM socket from being reported as connected forever.
            Log.d(TAG, "HEARTBEAT_TX remote:heartbeat")
            heartbeatProbePending = true
            send("remote:heartbeat")
            if (socket === localSocket) {
                mainHandler.postDelayed(this, HEARTBEAT_PERIOD_MS)
            }
        }
    }

    private val assistHeartbeat = object : Runnable {
        override fun run() {
            val localSocket = socket ?: return
            if (!assistLeaseActive) return
            Log.d(TAG, "ASSIST_HEARTBEAT_TX remote:assist_heartbeat")
            send("remote:assist_heartbeat")
            if (assistLeaseActive && socket === localSocket) {
                mainHandler.postDelayed(this, ASSIST_HEARTBEAT_PERIOD_MS)
            }
        }
    }

    @SuppressLint("MissingPermission")
    fun pairedDevices(): List<BluetoothDevice> =
        adapter?.bondedDevices?.sortedBy { it.name ?: it.address }?.toList().orEmpty()

    fun isBluetoothAvailable(): Boolean = adapter != null

    @SuppressLint("MissingPermission")
    fun isBluetoothEnabled(): Boolean = adapter?.isEnabled == true

    @SuppressLint("MissingPermission")
    fun connect(device: BluetoothDevice) {
        Log.i(TAG, "CONNECT_REQUEST name=${device.name ?: "<unnamed>"} address=${device.address}")
        disconnectImmediate()
        publish(BluetoothUiState(connecting = true, deviceName = device.name, deviceAddress = device.address))
        executor.execute {
            try {
                val newSocket = device.createRfcommSocketToServiceRecord(SPP_UUID)
                Log.i(TAG, "SOCKET_CONNECTING uuid=$SPP_UUID")
                newSocket.connect()
                socket = newSocket
                output = newSocket.outputStream
                Log.i(TAG, "SOCKET_CONNECTED input/output streams opened")
                lastFirmwareHeartbeatAt = SystemClock.elapsedRealtime()
                heartbeatProbePending = false
                heartbeatMisses = 0
                startHeartbeatMonitor()
                publish(BluetoothUiState(true, false, device.name, device.address))
                executor.execute { readLoop(newSocket) }
                // Handshake: the phone connection should be visible on the
                // OLED, and the response gives the app a firmware-path check.
                send("remote:open")
                // An app can reconnect while the previous firmware lease is
                // sitting in a confirmation/result/focus page. The explicit
                // sync is idempotent and puts that page back at navigation
                // without changing motor or Assist state.
                mainHandler.postDelayed({
                    if (socket === newSocket) send("remote:sync")
                }, 120L)
                // Give the open response a chance to arrive first, then ask
                // for the multi-line firmware report on the same BT port.
                mainHandler.postDelayed({
                    if (socket === newSocket) requestDeviceInfo()
                }, 350L)
                // `info` identifies the firmware and motor inventory. Query
                // torque state separately because the normal info response is
                // intentionally lightweight and does not probe every motor.
                mainHandler.postDelayed({
                    if (socket === newSocket) requestMotorState()
                }, 1_700L)
            } catch (error: IOException) {
                Log.e(TAG, "SOCKET_CONNECT_FAILED message=${error.message}", error)
                try { socket?.close() } catch (_: IOException) { }
                socket = null
                output = null
                publish(BluetoothUiState(error = error.message ?: "Connection failed"))
            }
        }
    }

    @Synchronized
    fun send(command: String): Boolean {
        val normalized = command.trimEnd('\r', '\n')
        if (normalized.equals("info", ignoreCase = true)) beginInfoCapture()
        // Keep the Bluetooth framing compatible with older firmware images
        // that used ';' as the command terminator. Current firmware also
        // accepts the following newline, so the line reader remains safe.
        val line = if (normalized.endsWith(';')) {
            normalized + "\n"
        } else {
            normalized + ";\n"
        }
        Log.d(TAG, "TX command=${normalized} wire=${wirePreview(line)} bytes=${line.toByteArray(Charsets.UTF_8).size}")
        return try {
            val stream = output ?: run {
                Log.w(TAG, "TX_DROPPED no output stream command=$normalized")
                return false
            }
            stream.write(line.toByteArray(Charsets.UTF_8))
            stream.flush()
            Log.d(TAG, "TX_FLUSHED command=$normalized")
            true
        } catch (error: IOException) {
            Log.e(TAG, "TX_FAILED command=$normalized message=${error.message}", error)
            disconnect()
            false
        }
    }

    fun disconnect() {
        executor.execute { disconnectImmediate() }
    }

    fun close() {
        disconnectImmediate()
        executor.shutdownNow()
    }

    /** Requests the firmware report and exposes it through [deviceInfo]. */
    fun requestDeviceInfo(): Boolean = send("info")

    /** Requests the aggregate per-motor torque state for the app's HUD. */
    fun requestMotorState(): Boolean = send("get_enabled:all")

    /** Keep the firmware's one-second Assist lease alive while remote Assist is prepared/active. */
    fun setAssistLeaseActive(active: Boolean) {
        assistLeaseActive = active
        mainHandler.removeCallbacks(assistHeartbeat)
        if (active && socket != null) {
            Log.i(TAG, "ASSIST_HEARTBEAT_MONITOR_STARTED periodMs=$ASSIST_HEARTBEAT_PERIOD_MS")
            mainHandler.post(assistHeartbeat)
        } else {
            Log.i(TAG, "ASSIST_HEARTBEAT_MONITOR_STOPPED")
        }
    }

    private fun disconnectImmediate(error: String? = null) {
        Log.i(TAG, "DISCONNECT reason=${error ?: "requested"} hadSocket=${socket != null}")
        mainHandler.removeCallbacks(heartbeatMonitor)
        mainHandler.removeCallbacks(assistHeartbeat)
        assistLeaseActive = false
        lastFirmwareHeartbeatAt = 0L
        heartbeatProbePending = false
        heartbeatMisses = 0
        capturingInfo = false
        mainHandler.removeCallbacks(finishInfoCapture)
        mainHandler.post { _heartbeatAlive.value = false }
        val oldSocket = socket
        socket = null
        output = null
        try { oldSocket?.close() } catch (_: IOException) { }
        publish(BluetoothUiState(error = error))
    }

    private fun readLoop(localSocket: BluetoothSocket) {
        val frame = StringBuilder()
        Log.i(TAG, "READ_LOOP_STARTED")
        try {
            val input = localSocket.inputStream
            val buffer = ByteArray(256)
            while (socket === localSocket) {
                val count = input.read(buffer)
                if (count < 0) break
                Log.d(TAG, "RX_BYTES count=$count data=${wirePreview(String(buffer, 0, count, Charsets.UTF_8))}")
                for (index in 0 until count) {
                    val character = buffer[index].toInt().and(0xFF).toChar()
                    when (character) {
                        ';' -> {
                            processFrame(frame.toString().trim())
                            frame.clear()
                        }
                        '\n' -> {
                            if (frame.isNotBlank()) processFrame(frame.toString().trim())
                            frame.clear()
                        }
                        '\r' -> Unit
                        else -> frame.append(character)
                    }
                }
            }
        } catch (error: IOException) {
            Log.e(TAG, "READ_FAILED message=${error.message}", error)
            if (socket === localSocket) {
                disconnectImmediate(error.message ?: "Bluetooth connection closed")
            }
        } finally {
            Log.i(TAG, "READ_LOOP_FINISHED")
            if (socket === localSocket) {
                disconnectImmediate("Bluetooth connection closed")
            }
        }
    }

    /** Answer the firmware lease probe without surfacing heartbeat traffic as terminal output. */
    private fun processFrame(message: String) {
        Log.i(TAG, "RX_FRAME message=$message")
        if (message.equals("remote:heartbeat", ignoreCase = true)) {
            recordHeartbeat("firmware probe")
            Log.d(TAG, "HEARTBEAT_RX firmware probe; sending acknowledgement")
            send("remote:heartbeat_ack")
        } else if (message.equals("OK: remote heartbeat", ignoreCase = true)) {
            // This is the response to the app-initiated probe.
            recordHeartbeat("app probe acknowledged by firmware")
            Log.d(TAG, "HEARTBEAT_RX app probe acknowledged by firmware")
            // Keep the app's OLED mirror converged even when a button frame
            // or its immediate acknowledgement was delayed/lost. The query
            // is read-only and does not alter the firmware menu phase.
            send("remote:state")
        } else if (message.equals("OK: remote assist heartbeat", ignoreCase = true)) {
            Log.d(TAG, "ASSIST_HEARTBEAT_RX firmware acknowledged")
        } else if (captureInfoLine(message)) {
            Log.d(TAG, "INFO_CAPTURE_LINE message=$message")
        } else {
            publishReceived(message)
        }
    }

    private fun startHeartbeatMonitor() {
        mainHandler.removeCallbacks(heartbeatMonitor)
        Log.i(TAG, "HEARTBEAT_MONITOR_STARTED periodMs=$HEARTBEAT_PERIOD_MS maxMisses=$HEARTBEAT_MAX_MISSES")
        mainHandler.postDelayed(heartbeatMonitor, HEARTBEAT_PERIOD_MS)
    }

    private fun recordHeartbeat(source: String) {
        lastFirmwareHeartbeatAt = SystemClock.elapsedRealtime()
        heartbeatProbePending = false
        heartbeatMisses = 0
        mainHandler.post { _heartbeatAlive.value = true }
        Log.d(TAG, "HEARTBEAT_OK source=$source strikes=0/$HEARTBEAT_MAX_MISSES")
    }

    @Synchronized
    private fun beginInfoCapture() {
        capturingInfo = true
        infoLines.clear()
        mainHandler.removeCallbacks(finishInfoCapture)
        mainHandler.postDelayed(finishInfoCapture, INFO_CAPTURE_TIMEOUT_MS)
        Log.i(TAG, "INFO_REQUEST_CAPTURE_STARTED")
    }

    @Synchronized
    private fun captureInfoLine(message: String): Boolean {
        if (!capturingInfo || !isLikelyInfoLine(message)) return false
        infoLines += message
        mainHandler.removeCallbacks(finishInfoCapture)
        mainHandler.postDelayed(finishInfoCapture, INFO_CAPTURE_QUIET_MS)
        return true
    }

    private fun isLikelyInfoLine(message: String): Boolean =
        message.startsWith("Name:") ||
            message.startsWith("Version:") ||
            message.startsWith("USB ") ||
            message.startsWith("Assist Protocol:") ||
            message.startsWith("Model Step Ms:") ||
            message.startsWith("I/O Profile:") ||
            message.startsWith("Side:") ||
            message.startsWith("Number of Motors:") ||
            message.startsWith("Motor ")

    @Synchronized
    private fun finishInfoCapture() {
        if (!capturingInfo) return
        capturingInfo = false
        val report = infoLines.joinToString("\n").trim()
        _deviceInfo.postValue(report.ifBlank { null })
        Log.i(TAG, "INFO_CAPTURE_FINISHED lines=${infoLines.size} chars=${report.length}")
    }

    private fun publish(newState: BluetoothUiState) {
        Log.i(TAG, "STATE connected=${newState.connected} connecting=${newState.connecting} device=${newState.deviceName} error=${newState.error}")
        mainHandler.post { _state.value = newState }
    }

    private fun publishReceived(message: String) {
        if (message.isNotBlank()) mainHandler.post { _received.value = message }
    }

    private fun wirePreview(value: String): String = value
        .replace("\\", "\\\\")
        .replace("\r", "\\r")
        .replace("\n", "\\n")
}
