package com.dimensional.literecord

import android.Manifest
import android.app.Activity
import android.app.AlertDialog
import android.bluetooth.BluetoothAdapter
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.SharedPreferences
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.view.View
import android.view.ViewGroup
import android.view.WindowInsets
import android.view.inputmethod.EditorInfo
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import android.window.OnBackInvokedDispatcher
import org.json.JSONObject
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executors

// One activity, two screens: finding a recorder (Bluetooth or an address), then controlling it (ControlScreen)
class MainActivity : Activity() {
    val main = Handler(Looper.getMainLooper())
    // every HTTP call goes through this one thread, so a press and a status poll never race
    val net = Executors.newSingleThreadExecutor()
    lateinit var prefs: SharedPreferences
    private lateinit var root: FrameLayout
    private lateinit var scanner: Scanner
    private lateinit var wifiDirect: WifiDirect
    private var control: ControlScreen? = null
    private var connecting = false

    // the home screen's live parts
    private lateinit var devicesBox: LinearLayout
    private lateinit var scanState: TextView
    private lateinit var statusLine: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        prefs = getSharedPreferences("lite_record", MODE_PRIVATE)
        scanner = Scanner(this) { if (control == null) renderDevices() }
        wifiDirect = WifiDirect(this)
        root = FrameLayout(this).apply { setBackgroundColor(Palette.background) }
        // drawn edge to edge (Android 15+ always is): keep content clear of the bars and the keyboard
        root.setOnApplyWindowInsetsListener { view, insets ->
            if (Build.VERSION.SDK_INT >= 30) {
                val bars = insets.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.ime() or WindowInsets.Type.displayCutout())
                // the same on both sides, so a camera cutout on one edge doesn't push everything off centre
                val side = maxOf(bars.left, bars.right)
                view.setPadding(side, bars.top, side, bars.bottom)
            } else {
                @Suppress("DEPRECATION")
                val side = maxOf(insets.systemWindowInsetLeft, insets.systemWindowInsetRight)
                @Suppress("DEPRECATION")
                view.setPadding(side, insets.systemWindowInsetTop, side, insets.systemWindowInsetBottom)
            }
            insets
        }
        setContentView(root)
        if (Build.VERSION.SDK_INT >= 33) {
            onBackInvokedDispatcher.registerOnBackInvokedCallback(OnBackInvokedDispatcher.PRIORITY_DEFAULT) { goBack() }
        }
        // rescan as soon as Bluetooth is switched on
        registerReceiver(bluetoothState, IntentFilter(BluetoothAdapter.ACTION_STATE_CHANGED))
        showHome()
    }

    private val bluetoothState = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            if (intent.getIntExtra(BluetoothAdapter.EXTRA_STATE, 0) == BluetoothAdapter.STATE_ON && control == null && !connecting && hasPermissions()) {
                scanner.start()
            }
        }
    }

    override fun onConfigurationChanged(newConfig: android.content.res.Configuration) {
        super.onConfigurationChanged(newConfig)
        control?.fitToScreen()
    }

    @Deprecated("Android 12 and older")
    override fun onBackPressed() {
        goBack()
    }

    private fun goBack() {
        val screen = control
        if (screen == null) {
            finish()
        } else if (!screen.back()) {
            leaveControl()
        }
    }

    override fun onDestroy() {
        runCatching { unregisterReceiver(bluetoothState) }
        scanner.stop()
        control?.close()
        wifiDirect.leave()
        super.onDestroy()
    }

    override fun onPause() {
        super.onPause()
        scanner.stop()
    }

    override fun onResume() {
        super.onResume()
        if (control == null && !connecting && hasPermissions()) {
            scanner.start()
        }
    }

    // -- permissions -------------------------------------------------------

    private fun neededPermissions(): List<String> {
        val wanted = mutableListOf<String>()
        if (Build.VERSION.SDK_INT >= 31) {
            wanted += Manifest.permission.BLUETOOTH_SCAN
            wanted += Manifest.permission.BLUETOOTH_CONNECT
        }
        if (Build.VERSION.SDK_INT >= 33) {
            wanted += Manifest.permission.NEARBY_WIFI_DEVICES
        } else {
            wanted += Manifest.permission.ACCESS_FINE_LOCATION
        }
        return wanted.filter { checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED }
    }

    private fun hasPermissions() = neededPermissions().isEmpty()

    private fun askPermissions() {
        val missing = neededPermissions()
        if (missing.isEmpty()) {
            scanner.start()
        } else {
            requestPermissions(missing.toTypedArray(), 1)
        }
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (hasPermissions()) {
            scanner.start()
        } else {
            renderDevices()
        }
    }

    // -- the home screen ---------------------------------------------------

    private fun showHome() {
        control = null
        root.removeAllViews()
        val content = column(20)
        content.addView(label("lite_record", 30f, Palette.text, bold = true))
        content.addView(label("Handheld sensor recorder", 14f, Palette.muted))
        statusLine = label("", 14f, Palette.text).apply {
            background = rounded(Palette.raised, 12)
            setPadding(dp(14), dp(12), dp(14), dp(12))
            visibility = View.GONE
        }
        content.addView(statusLine, matchWidth().top(16, this))

        val nearbyHeader = row()
        nearbyHeader.addView(sectionTitle("Nearby recorders"), weighted())
        scanState = label("", 13f, Palette.accent, bold = true).apply {
            setPadding(dp(8), dp(20), dp(4), dp(8))
            setOnClickListener { askPermissions() }
        }
        nearbyHeader.addView(scanState)
        content.addView(nearbyHeader, matchWidth())
        devicesBox = column()
        content.addView(devicesBox, matchWidth())

        content.addView(sectionTitle("Connect by address"))
        val addressCard = card()
        addressCard.addView(label("Same network, or 10.0.2.2:8099 from an emulator", 13f, Palette.muted))
        val address = EditText(this).apply {
            setText(prefs.getString("last_address", "10.0.2.2:8099"))
            hint = "192.168.1.20:8099"
            setHintTextColor(Palette.faint)
            setTextColor(Palette.text)
            textSize = 16f
            isSingleLine = true
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_URI
            imeOptions = EditorInfo.IME_ACTION_GO
            background = rounded(Palette.raised, 10)
            setPadding(dp(14), dp(12), dp(14), dp(12))
        }
        val go = { connectByAddress(address.text.toString()) }
        address.setOnEditorActionListener { _, _, _ -> go(); true }
        addressCard.addView(address, matchWidth().top(10, this))
        addressCard.addView(button("Connect") { go() }, matchWidth().top(10, this))
        content.addView(addressCard, matchWidth())

        val scroll = ScrollView(this).apply {
            isFillViewport = true
            isVerticalScrollBarEnabled = false
            addView(centeredMax(content))
        }
        root.addView(scroll)
        renderDevices()
        if (hasPermissions()) {
            scanner.start()
        } else {
            askPermissions()
        }
    }

    private fun setStatus(text: String?, error: Boolean = false) {
        if (control != null) {
            return
        }
        statusLine.text = text ?: ""
        statusLine.setTextColor(if (error) Palette.red else Palette.text)
        statusLine.visibility = if (text.isNullOrBlank()) View.GONE else View.VISIBLE
    }

    private fun renderDevices() {
        if (!::devicesBox.isInitialized) {
            return
        }
        devicesBox.removeAllViews()
        scanState.text = when {
            !hasPermissions() -> "Allow"
            scanner.isScanning -> "Scanning…"
            else -> "Scan"
        }
        val failure = scanner.failure ?: if (!hasPermissions()) "Bluetooth and nearby-device permissions are needed to find recorders." else null
        if (scanner.found.isEmpty()) {
            val empty = card()
            empty.addView(label(failure ?: "No recorders found yet. Is the recorder on and near?", 14f, if (failure != null) Palette.amber else Palette.muted))
            if (failure != null) {
                val off = hasPermissions() && failure == "Bluetooth is off"
                val text = if (!hasPermissions()) "Allow" else if (off) "Turn on Bluetooth" else "Try again"
                empty.addView(button(text, Palette.raised) {
                    if (off) {
                        runCatching { startActivity(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE)) }
                    } else {
                        askPermissions()
                    }
                }, matchWidth().top(12, this))
            }
            devicesBox.addView(empty, matchWidth())
            return
        }
        for (entry in scanner.found.values) {
            devicesBox.addView(deviceCard(entry), matchWidth().top(if (devicesBox.childCount == 0) 0 else 10, this))
        }
    }

    private fun deviceCard(entry: Found): View {
        val card = row().apply {
            background = pressable(Palette.card, 16, Palette.line)
            setPadding(dp(16), dp(14), dp(16), dp(14))
        }
        val identified = entry.device != null
        val usable = entry.isRecorder
        card.addView(dot(if (usable) Palette.green else Palette.faint, 12))
        val text = column()
        text.addView(label(entry.name, 17f, Palette.text, bold = true))
        val detail = when {
            entry.error != null -> "${entry.error} · tap to retry"
            !identified -> "Reading…"
            usable -> listOfNotNull(entry.device?.optString("version")?.takeIf { it.isNotBlank() }?.let { "v$it" }, entry.device?.optString("machine_id")?.take(8)).joinToString(" · ")
            else -> "Not a lite_record (${entry.device?.optString("app")?.ifBlank { "unknown" }})"
        }
        text.addView(label(detail, 13f, if (entry.error != null) Palette.amber else Palette.muted))
        card.addView(text, weighted())
        if (usable) {
            card.addView(label("›", 26f, Palette.muted))
        }
        when {
            usable -> card.setOnClickListener { connectOverWifiDirect(entry) }
            entry.error != null -> card.setOnClickListener {
                entry.error = null
                renderDevices()
                scanner.identify(entry)
            }
            identified -> card.alpha = 0.45f
        }
        return card
    }

    // -- connecting --------------------------------------------------------

    private fun normalizeAddress(typed: String): String? {
        var text = typed.trim().trimEnd('/')
        if (text.isEmpty()) {
            return null
        }
        if (!text.startsWith("http://") && !text.startsWith("https://")) {
            text = "http://$text"
        }
        val hostPart = text.substringAfter("://")
        if (!hostPart.contains(':')) {
            text = "$text:8099"
        }
        return text
    }

    private fun connectByAddress(typed: String) {
        val base = normalizeAddress(typed) ?: return
        if (connecting) {
            return
        }
        prefs.edit().putString("last_address", typed.trim()).apply()
        connecting = true
        setStatus("Connecting to $base…")
        net.execute {
            try {
                val probe = apiFor(base, "addr:$base")
                val status = probe.status()
                // a recorder that names itself in its status gets its password remembered per machine, like one found over Bluetooth
                val machine = status.optString("machine_id").takeIf { it.isNotBlank() }
                val api = if (machine != null) apiFor(base, machine) else probe
                val name = status.optString("name").takeIf { it.isNotBlank() } ?: "lite_record"
                unlock(api, machine ?: "addr:$base")
                main.post { openControl(api, name, machine ?: "addr:$base", viaWifiDirect = false) }
            } catch (error: Exception) {
                main.post {
                    connecting = false
                    setStatus("Could not reach $base: ${error.message ?: error}", error = true)
                }
            }
        }
    }

    private fun connectOverWifiDirect(entry: Found) {
        if (connecting) {
            return
        }
        connecting = true
        scanner.stop()
        renderDevices()
        val step = { text: String -> main.post { setStatus(text) } }
        step("Reading ${entry.name}'s Wi-Fi Direct details…")
        scanner.gattWorker.execute {
            try {
                val values = GattRead(this, entry.bluetooth).read(listOf(Handshake.WIFI_DIRECT, Handshake.DEVICE))
                val device = JSONObject(values[Handshake.DEVICE] ?: "{}")
                val wifi = JSONObject(values[Handshake.WIFI_DIRECT] ?: "{}")
                if (!wifi.optBoolean("available")) {
                    throw ApiError("Wi-Fi Direct is not available on the recorder: ${wifi.optString("reason").ifBlank { "no reason given" }}")
                }
                val ssid = wifi.getString("ssid")
                step("Joining $ssid…")
                val owner = wifiDirect.join(ssid, wifi.getString("passphrase"), wifi.optInt("freq", 0))
                val host = wifi.optString("host").ifBlank { owner ?: "192.168.49.1" }
                val port = wifi.optInt("port", device.optInt("http_port", 8099))
                val base = "http://$host:$port"
                val machine = device.optString("machine_id").ifBlank { "addr:$base" }
                val api = apiFor(base, machine)
                step("Reaching the recorder at $base…")
                // the group is up before its addresses are, so give the first requests a moment
                var lastError: Exception? = null
                for (attempt in 1..15) {
                    try {
                        api.status()
                        lastError = null
                        break
                    } catch (error: Exception) {
                        lastError = error
                        Thread.sleep(1000)
                    }
                }
                lastError?.let { throw it }
                unlock(api, machine)
                val name = device.optString("name").ifBlank { entry.name }
                main.post { openControl(api, name, machine, viaWifiDirect = true) }
            } catch (error: Exception) {
                main.post {
                    connecting = false
                    setStatus("Could not connect to ${entry.name}: ${error.message ?: error}", error = true)
                    scanner.start()
                }
            }
        }
    }

    private fun passwordKey(machine: String) = "password:$machine"

    fun savedPassword(machine: String): String? = prefs.getString(passwordKey(machine), null)

    private fun apiFor(base: String, machine: String) = Api(
        base,
        savedPassword = { savedPassword(machine) },
        askPassword = { message -> askPassword(message) },
        passwordAccepted = { prefs.edit().putString(passwordKey(machine), it).apply() },
    )

    // with an operator password set and none (or a stale one) remembered, ask up front; cancelling still connects, since recording needs no password
    private fun unlock(api: Api, machine: String) {
        var offered = savedPassword(machine)
        var message = "This recorder has an operator password. It is remembered for this recorder."
        while (true) {
            val access = runCatching { api.access(offered) }.getOrNull() ?: return
            if (!access.optBoolean("password_required") || access.optBoolean("allowed")) {
                if (offered != null) {
                    prefs.edit().putString(passwordKey(machine), offered).apply()
                }
                return
            }
            offered = askPassword(message) ?: return
            message = "That password was not right. Try again."
        }
    }

    // Blocking (call off the main thread): shows the password dialog and waits for an answer; null when cancelled
    fun askPassword(message: String): String? {
        val answered = CountDownLatch(1)
        var answer: String? = null
        main.post {
            val field = EditText(this).apply {
                inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_PASSWORD
                hint = "operator password"
                setTextColor(Palette.text)
                setHintTextColor(Palette.faint)
                // a password field defaults to monospace
                typeface = android.graphics.Typeface.DEFAULT
            }
            val box = FrameLayout(this).apply {
                setPadding(dp(22), dp(8), dp(22), 0)
                addView(field)
            }
            AlertDialog.Builder(this)
                .setTitle("Operator password")
                .setMessage(message)
                .setView(box)
                .setPositiveButton("Unlock") { _, _ -> answer = field.text.toString().ifEmpty { null } }
                .setNegativeButton("Cancel", null)
                .setOnDismissListener { answered.countDown() }
                .show()
            field.requestFocus()
        }
        answered.await()
        return answer
    }

    // -- the control screen ------------------------------------------------

    private fun openControl(api: Api, name: String, machine: String, viaWifiDirect: Boolean) {
        connecting = false
        scanner.stop()
        root.removeAllViews()
        val screen = ControlScreen(this, api, name, machine)
        control = screen
        root.addView(screen.view, FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT))
        if (!viaWifiDirect) {
            wifiDirect.leave()
        }
    }

    fun leaveControl() {
        control?.close()
        control = null
        // leaving the recorder's group gives the radio back; the phone's own Wi-Fi was never dropped
        net.execute { wifiDirect.leave() }
        showHome()
    }

    fun toast(text: String) {
        Toast.makeText(this, text, Toast.LENGTH_LONG).show()
    }
}
