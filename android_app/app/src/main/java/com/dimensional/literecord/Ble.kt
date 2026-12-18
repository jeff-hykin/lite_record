package com.dimensional.literecord

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanFilter
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.ParcelUuid
import org.json.JSONObject
import java.util.UUID
import java.util.concurrent.Executors
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit

// The recorder's Bluetooth handshake: the same service and characteristics as dimensional-droid (docs/bluetooth_handshake.md there)
object Handshake {
    val SERVICE: UUID = UUID.fromString("d5ba0d28-37aa-48e4-8f99-234b761afb38")
    val WIFI_DIRECT: UUID = UUID.fromString("01dfaaa8-d840-4734-bf81-74aaac3360c6")
    val DEVICE: UUID = UUID.fromString("0e54d7e2-eb7d-4510-b0d2-e0c08eb3ebcd")
}

// a device seen advertising the service; `device` is its device characteristic once read
class Found(val bluetooth: BluetoothDevice, var advertisedName: String?, var rssi: Int) {
    var device: JSONObject? = null
    var error: String? = null
    val isRecorder get() = device?.optString("app") == "lite_record"
    val name: String
        get() = device?.optString("name")?.takeIf { it.isNotBlank() } ?: advertisedName ?: bluetooth.address
}

// Connects, reads characteristics, disconnects. Blocking: one call at a time on a worker thread, since Android runs one GATT operation at a time.
@SuppressLint("MissingPermission")
class GattRead(private val context: Context, private val device: BluetoothDevice) : BluetoothGattCallback() {
    private sealed class Event {
        class State(val status: Int, val state: Int) : Event()
        class Mtu(val mtu: Int, val status: Int) : Event()
        class Services(val status: Int) : Event()
        class Read(val uuid: UUID, val status: Int, val value: ByteArray) : Event()
    }

    private val events = LinkedBlockingQueue<Event>()

    override fun onConnectionStateChange(gatt: BluetoothGatt, status: Int, newState: Int) {
        events.put(Event.State(status, newState))
    }

    override fun onMtuChanged(gatt: BluetoothGatt, mtu: Int, status: Int) {
        events.put(Event.Mtu(mtu, status))
    }

    override fun onServicesDiscovered(gatt: BluetoothGatt, status: Int) {
        events.put(Event.Services(status))
    }

    override fun onCharacteristicRead(gatt: BluetoothGatt, characteristic: BluetoothGattCharacteristic, value: ByteArray, status: Int) {
        events.put(Event.Read(characteristic.uuid, status, value))
    }

    @Deprecated("Android 12 and older call this one")
    @Suppress("DEPRECATION")
    override fun onCharacteristicRead(gatt: BluetoothGatt, characteristic: BluetoothGattCharacteristic, status: Int) {
        if (Build.VERSION.SDK_INT < 33) {
            events.put(Event.Read(characteristic.uuid, status, characteristic.value ?: ByteArray(0)))
        }
    }

    private inline fun <reified T : Event> await(what: String, ms: Long): T {
        val deadline = System.currentTimeMillis() + ms
        while (true) {
            val left = deadline - System.currentTimeMillis()
            val event = events.poll(left.coerceAtLeast(0), TimeUnit.MILLISECONDS) ?: throw ApiError("Bluetooth: timed out $what")
            if (event is T) {
                return event
            }
            if (event is Event.State && event.state == BluetoothProfile.STATE_DISCONNECTED) {
                throw ApiError("Bluetooth: disconnected $what (status ${event.status})")
            }
        }
    }

    private fun connect(): BluetoothGatt {
        val gatt = device.connectGatt(context, false, this, BluetoothDevice.TRANSPORT_LE)
        try {
            val state = await<Event.State>("connecting", 12_000)
            if (state.status != BluetoothGatt.GATT_SUCCESS || state.state != BluetoothProfile.STATE_CONNECTED) {
                throw ApiError("Bluetooth: could not connect (status ${state.status})")
            }
            return gatt
        } catch (error: Exception) {
            gatt.close()
            throw error
        }
    }

    // reads each characteristic as text; Android reads a value longer than the MTU in pieces (long read) on its own, and the larger MTU makes that one piece
    fun read(characteristics: List<UUID>): Map<UUID, String> {
        // status 133 on the first connect is common on Android; one retry clears most of them
        val gatt = runCatching { connect() }.getOrElse {
            events.clear()
            connect()
        }
        try {
            if (gatt.requestMtu(517)) {
                runCatching { await<Event.Mtu>("asking for a larger MTU", 4000) }
            }
            if (!gatt.discoverServices()) {
                throw ApiError("Bluetooth: could not list services")
            }
            await<Event.Services>("listing services", 10_000)
            val service = gatt.getService(Handshake.SERVICE) ?: throw ApiError("Bluetooth: no lite_record service on this device")
            val values = LinkedHashMap<UUID, String>()
            for (uuid in characteristics) {
                val characteristic = service.getCharacteristic(uuid) ?: throw ApiError("Bluetooth: characteristic $uuid missing")
                if (!gatt.readCharacteristic(characteristic)) {
                    throw ApiError("Bluetooth: could not read $uuid")
                }
                val read = await<Event.Read>("reading", 10_000)
                if (read.status != BluetoothGatt.GATT_SUCCESS) {
                    throw ApiError("Bluetooth: read failed (status ${read.status})")
                }
                values[uuid] = String(read.value, Charsets.UTF_8)
            }
            return values
        } finally {
            gatt.disconnect()
            gatt.close()
        }
    }
}

// Scans for the service and reads each new device's device characteristic, so the list can show names and grey out non-recorders
@SuppressLint("MissingPermission")
class Scanner(private val context: Context, private val onChange: () -> Unit) {
    val found = LinkedHashMap<String, Found>()
    private val main = Handler(Looper.getMainLooper())
    // every GATT connection goes through this one thread, the scan's identifying reads and a tap's handshake read alike
    val gattWorker = Executors.newSingleThreadExecutor()
    private var scanning = false
    private val adapter get() = (context.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager?)?.adapter

    private val callback = object : ScanCallback() {
        override fun onScanResult(callbackType: Int, result: ScanResult) {
            main.post { seen(result) }
        }

        override fun onBatchScanResults(results: MutableList<ScanResult>) {
            main.post { results.forEach { seen(it) } }
        }

        override fun onScanFailed(errorCode: Int) {
            main.post {
                scanning = false
                failure = "Bluetooth scan failed (code $errorCode)"
                onChange()
            }
        }
    }

    var failure: String? = null
        private set

    val isScanning get() = scanning

    private fun seen(result: ScanResult) {
        val address = result.device.address
        val existing = found[address]
        if (existing != null) {
            existing.rssi = result.rssi
            return
        }
        val entry = Found(result.device, result.scanRecord?.deviceName, result.rssi)
        found[address] = entry
        onChange()
        identify(entry)
    }

    fun identify(entry: Found) {
        gattWorker.execute {
            try {
                val text = GattRead(context, entry.bluetooth).read(listOf(Handshake.DEVICE))[Handshake.DEVICE]
                entry.device = JSONObject(text ?: "{}")
                entry.error = null
            } catch (error: Exception) {
                entry.error = error.message ?: error.toString()
            }
            main.post(onChange)
        }
    }

    fun start() {
        val adapter = adapter
        if (adapter == null) {
            failure = "This phone has no Bluetooth"
            onChange()
            return
        }
        if (!adapter.isEnabled) {
            failure = "Bluetooth is off"
            onChange()
            return
        }
        val scanner = adapter.bluetoothLeScanner
        if (scanner == null) {
            failure = "Bluetooth scanning is unavailable"
            onChange()
            return
        }
        stop()
        failure = null
        val filter = ScanFilter.Builder().setServiceUuid(ParcelUuid(Handshake.SERVICE)).build()
        val settings = ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build()
        try {
            scanner.startScan(listOf(filter), settings, callback)
            scanning = true
        } catch (error: SecurityException) {
            failure = "Bluetooth permission was not granted"
        }
        onChange()
    }

    fun stop() {
        if (!scanning) {
            return
        }
        scanning = false
        runCatching { adapter?.bluetoothLeScanner?.stopScan(callback) }
    }
}
