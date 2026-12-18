package com.dimensional.literecord

import android.animation.ObjectAnimator
import android.animation.ValueAnimator
import android.annotation.SuppressLint
import android.content.res.ColorStateList
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.text.TextUtils
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import org.json.JSONArray
import org.json.JSONObject

// The recorder's controls: start/stop, the elapsed time, each sensor, recent recordings, and the full web UI in a tab
@SuppressLint("SetJavaScriptEnabled")
class ControlScreen(private val activity: MainActivity, private val api: Api, title: String, private val machine: String) {
    private val context = activity
    val view: LinearLayout = context.column()
    private val body = FrameLayout(context)
    private val controlTab: ScrollView
    private var webView: WebView? = null
    private var closed = false

    private lateinit var tabControl: TextView
    private lateinit var tabWeb: TextView
    private lateinit var linkDot: View
    private lateinit var linkText: TextView
    private lateinit var recordButton: FrameLayout
    private lateinit var recordShape: View
    private lateinit var recordCaption: TextView
    private lateinit var stateDot: View
    private lateinit var elapsed: TextView
    private lateinit var stats: TextView
    private lateinit var warning: TextView
    private lateinit var sensorsBox: LinearLayout
    private lateinit var recordingsBox: LinearLayout
    private lateinit var recordingsCount: TextView
    private val pulse: ObjectAnimator

    // the last status, and when it arrived, so the elapsed time can tick between polls
    private var recording: JSONObject? = null
    private var recordingAt = 0L
    private var busy = false
    private var polling = false
    private var polls = 0

    init {
        view.addView(context.centeredMax(topBar(title)), matchWidth())
        view.addView(context.centeredMax(tabs()), matchWidth())
        controlTab = ScrollView(context).apply {
            isVerticalScrollBarEnabled = false
            addView(context.centeredMax(controlContent()))
        }
        body.addView(controlTab)
        view.addView(body, LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f))
        pulse = ObjectAnimator.ofFloat(stateDot, "alpha", 1f, 0.25f).apply {
            duration = 700
            repeatMode = ValueAnimator.REVERSE
            repeatCount = ValueAnimator.INFINITE
        }
        showTab(web = false)
        poll(withRecordings = true)
        tick()
    }

    // -- layout --------------------------------------------------------------

    private fun topBar(title: String): View = context.row().apply {
        setPadding(context.dp(8), context.dp(8), context.dp(16), context.dp(8))
        addView(context.label("‹", 30f, Palette.text).apply {
            setPadding(context.dp(12), 0, context.dp(12), context.dp(4))
            background = context.pressable(Palette.background, 12)
            setOnClickListener { activity.leaveControl() }
        })
        val text = context.column()
        text.addView(context.label(title, 19f, Palette.text, bold = true).apply {
            isSingleLine = true
            ellipsize = TextUtils.TruncateAt.END
        })
        text.addView(context.label(api.base.substringAfter("://"), 12f, Palette.muted))
        addView(text, weighted())
        val link = context.row().apply {
            background = context.rounded(Palette.raised, 20)
            setPadding(context.dp(10), context.dp(6), context.dp(12), context.dp(6))
        }
        linkDot = context.dot(Palette.faint, 8)
        linkText = context.label("…", 12f, Palette.muted, bold = true)
        link.addView(linkDot)
        link.addView(linkText)
        addView(link)
    }

    private fun tabs(): View {
        val bar = context.row().apply {
            background = context.rounded(Palette.card, 12, Palette.line)
            setPadding(context.dp(4), context.dp(4), context.dp(4), context.dp(4))
        }
        fun tab(text: String, web: Boolean) = context.label(text, 14f, Palette.muted, bold = true).apply {
            gravity = Gravity.CENTER
            setPadding(0, context.dp(9), 0, context.dp(9))
            setOnClickListener { showTab(web) }
        }
        tabControl = tab("Control", web = false)
        tabWeb = tab("Web UI", web = true)
        bar.addView(tabControl, weighted())
        bar.addView(tabWeb, weighted())
        return FrameLayout(context).apply {
            setPadding(context.dp(16), context.dp(4), context.dp(16), context.dp(8))
            addView(bar)
        }
    }

    private fun controlContent(): View {
        val content = context.column(16).apply { setPadding(context.dp(16), context.dp(4), context.dp(16), context.dp(24)) }

        // the record card: one big button, the state and elapsed time under it
        val recordCard = context.card().apply {
            gravity = Gravity.CENTER_HORIZONTAL
            setPadding(context.dp(16), context.dp(24), context.dp(16), context.dp(20))
        }
        recordShape = View(context)
        recordButton = FrameLayout(context).apply {
            background = RippleDrawable(
                ColorStateList.valueOf(0x33FFFFFF),
                GradientDrawable().apply {
                    shape = GradientDrawable.OVAL
                    setColor(Palette.raised)
                    setStroke(context.dp(4), Palette.line)
                },
                null,
            )
            isClickable = true
            setOnClickListener { toggleRecording() }
            addView(recordShape, FrameLayout.LayoutParams(context.dp(64), context.dp(64), Gravity.CENTER))
        }
        recordCard.addView(recordButton, LinearLayout.LayoutParams(context.dp(168), context.dp(168)))
        fitToScreen()
        recordCaption = context.label("", 15f, Palette.muted, bold = true).apply { gravity = Gravity.CENTER }
        recordCard.addView(recordCaption, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT).top(14, context))
        val stateRow = context.row()
        stateDot = context.dot(Palette.faint, 12)
        elapsed = context.label("--:--:--", 34f, Palette.text, bold = true).apply { typeface = Typeface.MONOSPACE }
        stateRow.addView(stateDot)
        stateRow.addView(elapsed)
        // an invisible twin of the dot keeps the time centred
        stateRow.addView(context.dot(Palette.faint, 12).apply {
            visibility = View.INVISIBLE
            (layoutParams as LinearLayout.LayoutParams).apply { marginEnd = 0; marginStart = context.dp(10) }
        })
        recordCard.addView(stateRow, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT).top(8, context))
        stats = context.label("", 13f, Palette.muted).apply { gravity = Gravity.CENTER }
        recordCard.addView(stats, matchWidth().top(4, context))
        warning = context.label("", 13f, Palette.amber).apply {
            gravity = Gravity.CENTER
            visibility = View.GONE
        }
        recordCard.addView(warning, matchWidth().top(8, context))
        content.addView(recordCard, matchWidth())

        content.addView(context.sectionTitle("Sensors"))
        sensorsBox = context.card()
        content.addView(sensorsBox, matchWidth())

        val recordingsHeader = context.row()
        recordingsHeader.addView(context.sectionTitle("Recent recordings"), weighted())
        recordingsCount = context.label("", 12f, Palette.muted).apply { setPadding(0, context.dp(20), context.dp(4), context.dp(8)) }
        recordingsHeader.addView(recordingsCount)
        content.addView(recordingsHeader, matchWidth())
        recordingsBox = context.card()
        content.addView(recordingsBox, matchWidth())
        return content
    }

    // a short (landscape) screen gets a smaller button, so the elapsed time stays in view
    fun fitToScreen() {
        val size = minOf(168, (context.resources.configuration.screenHeightDp * 0.28).toInt())
        recordButton.layoutParams = LinearLayout.LayoutParams(context.dp(size), context.dp(size))
    }

    private fun showTab(web: Boolean) {
        tabControl.background = if (web) null else context.rounded(Palette.raised, 9)
        tabControl.setTextColor(if (web) Palette.muted else Palette.text)
        tabWeb.background = if (web) context.rounded(Palette.raised, 9) else null
        tabWeb.setTextColor(if (web) Palette.text else Palette.muted)
        controlTab.visibility = if (web) View.GONE else View.VISIBLE
        if (web && webView == null) {
            webView = makeWebView().also { body.addView(it) }
        }
        webView?.visibility = if (web) View.VISIBLE else View.GONE
    }

    private fun makeWebView() = WebView(context).apply {
        setBackgroundColor(Palette.background)
        isVerticalScrollBarEnabled = false
        isHorizontalScrollBarEnabled = false
        settings.javaScriptEnabled = true
        settings.domStorageEnabled = true
        webViewClient = object : WebViewClient() {
            // the web UI keeps the operator password in localStorage; hand it ours so it doesn't ask again
            override fun onPageStarted(view: WebView, url: String?, favicon: android.graphics.Bitmap?) = sharePassword(view)
            override fun onPageFinished(view: WebView, url: String?) = sharePassword(view)
        }
        loadUrl(api.base + "/")
    }

    private fun sharePassword(view: WebView) {
        val password = activity.savedPassword(machine) ?: return
        view.evaluateJavascript("try{localStorage.setItem('lite_record_password',${JSONObject.quote(password)})}catch(e){}", null)
    }

    // Back: inside the web UI first, then out of this screen
    fun back(): Boolean {
        val web = webView
        if (web != null && web.visibility == View.VISIBLE) {
            if (web.canGoBack()) {
                web.goBack()
            } else {
                showTab(web = false)
            }
            return true
        }
        return false
    }

    fun close() {
        closed = true
        pulse.cancel()
        webView?.destroy()
        webView = null
    }

    // -- data ------------------------------------------------------------------

    // the next poll is scheduled once this one answers, so a slow recorder is never asked twice at once
    private fun poll(withRecordings: Boolean = false) {
        if (closed || polling) {
            return
        }
        polling = true
        val fetchRecordings = withRecordings || polls % 5 == 0
        polls++
        activity.net.execute {
            val status = runCatching { api.status() }
            val recordings = if (fetchRecordings && status.isSuccess) runCatching { api.recordings() }.getOrNull() else null
            activity.main.post {
                polling = false
                if (closed) {
                    return@post
                }
                status.onSuccess { render(it) }.onFailure { offline(it) }
                recordings?.let { renderRecordings(it) }
                activity.main.postDelayed({ poll() }, 1000)
            }
        }
    }

    private fun tick() {
        if (closed) {
            return
        }
        renderElapsed()
        activity.main.postDelayed({ tick() }, 250)
    }

    private fun toggleRecording() {
        if (busy) {
            return
        }
        val stopping = recording?.optBoolean("active") == true
        busy = true
        recordCaption.text = if (stopping) "Stopping…" else "Starting…"
        recordButton.alpha = 0.6f
        activity.net.execute {
            val result = runCatching { if (stopping) api.stop() else api.start() }
            val recordings = runCatching { api.recordings() }.getOrNull()
            activity.main.post {
                busy = false
                recordButton.alpha = 1f
                if (closed) {
                    return@post
                }
                result.onSuccess { renderRecording(it) }.onFailure {
                    activity.toast("Could not ${if (stopping) "stop" else "start"}: ${it.message ?: it}")
                    renderRecording(recording)
                }
                recordings?.let { renderRecordings(it) }
            }
        }
    }

    private fun offline(error: Throwable) {
        linkDot.background = context.circle(Palette.red)
        linkText.text = "Offline"
        linkText.setTextColor(Palette.red)
        stats.text = "Can't reach the recorder: ${error.message ?: error}"
    }

    private fun render(status: JSONObject) {
        linkDot.background = context.circle(Palette.green)
        linkText.text = "Live"
        linkText.setTextColor(Palette.green)
        renderRecording(status.optJSONObject("recording"))
        val tfWarning = status.optString("tf_warning").takeIf { it.isNotBlank() && it != "null" }
        warning.text = tfWarning ?: ""
        warning.visibility = if (tfWarning == null) View.GONE else View.VISIBLE
        renderSensors(status.optJSONObject("sensors"))
    }

    private fun renderRecording(status: JSONObject?) {
        recording = status
        recordingAt = System.currentTimeMillis()
        val active = status?.optBoolean("active") == true
        recordShape.background = if (active) context.rounded(Palette.red, 10) else context.circle(Palette.red)
        val size = if (active) 52 else 72
        recordShape.layoutParams = FrameLayout.LayoutParams(context.dp(size), context.dp(size), Gravity.CENTER)
        if (!busy) {
            recordCaption.text = if (active) "Stop recording" else "Start recording"
        }
        recordCaption.setTextColor(if (active) Palette.red else Palette.muted)
        stateDot.background = context.circle(if (active) Palette.red else Palette.faint)
        if (active && !pulse.isRunning) {
            pulse.start()
        } else if (!active && pulse.isRunning) {
            pulse.cancel()
            stateDot.alpha = 1f
        }
        stats.text = if (status == null) "" else if (active) {
            val file = status.optString("path").substringAfterLast('/')
            "${formatBytes(status.optLong("bytes"))} · ${String.format("%,d", status.optLong("messages"))} messages · ${status.optLong("dropped")} dropped\n$file"
        } else {
            "Ready to record"
        }
        renderElapsed()
    }

    private fun renderElapsed() {
        val status = recording
        val active = status?.optBoolean("active") == true
        if (!active) {
            elapsed.text = "00:00:00"
            elapsed.setTextColor(Palette.faint)
            return
        }
        val seconds = status!!.optDouble("seconds", 0.0) + (System.currentTimeMillis() - recordingAt) / 1000.0
        elapsed.text = formatElapsed(seconds.toLong())
        elapsed.setTextColor(Palette.text)
    }

    private fun sensorName(kind: String) = when (kind) {
        "realsense" -> "RealSense"
        "orbbec" -> "Orbbec"
        "oak_d", "oakd" -> "OAK-D"
        "livox" -> "Livox Mid-360"
        "gps" -> "GPS"
        else -> kind.replaceFirstChar { it.uppercase() }
    }

    private fun renderSensors(sensors: JSONObject?) {
        sensorsBox.removeAllViews()
        if (sensors == null || sensors.length() == 0) {
            sensorsBox.addView(context.label("No sensors reported", 14f, Palette.muted))
            return
        }
        for (kind in sensors.keys()) {
            val sensor = sensors.optJSONObject(kind) ?: continue
            val error = sensor.optString("error").takeIf { it.isNotBlank() && it != "null" }
            val running = sensor.optBoolean("running")
            val color = when {
                error != null -> Palette.red
                running -> Palette.green
                else -> Palette.faint
            }
            val row = context.row().apply { setPadding(0, context.dp(6), 0, context.dp(6)) }
            row.addView(context.dot(color, 10))
            val text = context.column()
            text.addView(context.label(sensorName(kind), 15f, Palette.text, bold = true))
            val detail = sensor.optString("detail")
            if (detail.isNotBlank()) {
                text.addView(context.label(detail, 13f, Palette.muted))
            }
            if (error != null) {
                text.addView(context.label(error, 13f, Palette.red))
            }
            row.addView(text, weighted())
            row.addView(context.label(if (error != null) "error" else if (running) "on" else "off", 12f, color, bold = true))
            sensorsBox.addView(row, matchWidth())
        }
    }

    private fun renderRecordings(list: JSONArray) {
        recordingsBox.removeAllViews()
        recordingsCount.text = if (list.length() == 0) "" else "${list.length()} total"
        if (list.length() == 0) {
            recordingsBox.addView(context.label("No recordings yet", 14f, Palette.muted))
            return
        }
        val writing = recording?.takeIf { it.optBoolean("active") }?.optString("path")
        for (index in 0 until minOf(list.length(), 20)) {
            val file = list.optJSONObject(index) ?: continue
            val row = context.row().apply { setPadding(0, context.dp(7), 0, context.dp(7)) }
            val live = writing != null && file.optString("path") == writing
            row.addView(context.dot(if (live) Palette.red else Palette.accent, 8))
            val text = context.column()
            text.addView(context.label(file.optString("name"), 14f, Palette.text, bold = true).apply {
                isSingleLine = true
                ellipsize = TextUtils.TruncateAt.MIDDLE
            })
            val when_ = formatAgo(file.optLong("modified"))
            text.addView(context.label(listOf(formatBytes(file.optLong("bytes")), when_, if (live) "recording now" else "").filter { it.isNotBlank() }.joinToString(" · "), 12f, Palette.muted))
            row.addView(text, weighted())
            recordingsBox.addView(row, matchWidth())
        }
    }
}
