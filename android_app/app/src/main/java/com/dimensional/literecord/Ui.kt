package com.dimensional.literecord

import android.content.Context
import android.content.res.ColorStateList
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView

// The palette and the few view builders every screen uses: the app has no layout XML and no AndroidX
object Palette {
    const val background = 0xFF0E1116.toInt()
    const val card = 0xFF161B24.toInt()
    const val raised = 0xFF1F2632.toInt()
    const val line = 0xFF2A3240.toInt()
    const val text = 0xFFE6EAF0.toInt()
    const val muted = 0xFF8B95A5.toInt()
    const val faint = 0xFF5A6372.toInt()
    const val accent = 0xFF4F8CFF.toInt()
    const val red = 0xFFFF4D4F.toInt()
    const val green = 0xFF3DD68C.toInt()
    const val amber = 0xFFF5B942.toInt()
}

fun Context.dp(value: Number): Int = (value.toFloat() * resources.displayMetrics.density).toInt()

fun Context.rounded(color: Int, radiusDp: Number, strokeColor: Int? = null): GradientDrawable = GradientDrawable().apply {
    setColor(color)
    cornerRadius = dp(radiusDp).toFloat()
    if (strokeColor != null) {
        setStroke(dp(1), strokeColor)
    }
}

fun Context.circle(color: Int): GradientDrawable = GradientDrawable().apply {
    shape = GradientDrawable.OVAL
    setColor(color)
}

// a background that shows a ripple when pressed
fun Context.pressable(color: Int, radiusDp: Number, strokeColor: Int? = null) =
    RippleDrawable(ColorStateList.valueOf(0x33FFFFFF), rounded(color, radiusDp, strokeColor), null)

fun Context.label(text: String = "", sizeSp: Float = 15f, color: Int = Palette.text, bold: Boolean = false): TextView = TextView(this).apply {
    this.text = text
    textSize = sizeSp
    setTextColor(color)
    if (bold) {
        typeface = Typeface.create("sans-serif-medium", Typeface.NORMAL)
    }
}

fun Context.column(paddingDp: Int = 0): LinearLayout = LinearLayout(this).apply {
    orientation = LinearLayout.VERTICAL
    setPadding(dp(paddingDp), dp(paddingDp), dp(paddingDp), dp(paddingDp))
}

fun Context.row(): LinearLayout = LinearLayout(this).apply {
    orientation = LinearLayout.HORIZONTAL
    gravity = Gravity.CENTER_VERTICAL
}

fun Context.button(text: String, color: Int = Palette.accent, textColor: Int = 0xFFFFFFFF.toInt(), onClick: () -> Unit): TextView =
    label(text, 15f, textColor, bold = true).apply {
        gravity = Gravity.CENTER
        background = pressable(color, 12)
        setPadding(dp(18), dp(12), dp(18), dp(12))
        isClickable = true
        setOnClickListener { onClick() }
    }

fun Context.card(): LinearLayout = column(16).apply {
    background = rounded(Palette.card, 16, Palette.line)
}

fun Context.sectionTitle(text: String): TextView = label(text.uppercase(), 12f, Palette.muted, bold = true).apply {
    letterSpacing = 0.08f
    setPadding(dp(4), dp(20), dp(4), dp(8))
}

fun Context.dot(color: Int, sizeDp: Int = 10): View = View(this).apply {
    background = circle(color)
    layoutParams = LinearLayout.LayoutParams(dp(sizeDp), dp(sizeDp)).apply { marginEnd = dp(10) }
}

fun matchWidth() = LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)

fun weighted(weight: Float = 1f) = LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, weight)

fun LinearLayout.LayoutParams.top(marginDp: Int, context: Context) = apply { topMargin = context.dp(marginDp) }

fun formatBytes(bytes: Long): String {
    val units = listOf("B", "KB", "MB", "GB", "TB")
    var value = bytes.toDouble()
    var unit = 0
    while (value >= 1024 && unit < units.size - 1) {
        value /= 1024
        unit++
    }
    return if (unit == 0) "$bytes B" else String.format("%.1f %s", value, units[unit])
}

fun formatElapsed(totalSeconds: Long): String {
    val hours = totalSeconds / 3600
    val minutes = (totalSeconds % 3600) / 60
    val seconds = totalSeconds % 60
    return String.format("%02d:%02d:%02d", hours, minutes, seconds)
}

fun formatAgo(epochSeconds: Long): String {
    if (epochSeconds <= 0) {
        return ""
    }
    val ago = System.currentTimeMillis() / 1000 - epochSeconds
    return when {
        ago < 60 -> "just now"
        ago < 3600 -> "${ago / 60} min ago"
        ago < 86400 -> "${ago / 3600} h ago"
        else -> "${ago / 86400} d ago"
    }
}

// holds one child centred and no wider than `maxDp`, so a landscape phone or tablet doesn't stretch the cards edge to edge
fun Context.centeredMax(child: View, maxDp: Int = 600): FrameLayout {
    val max = dp(maxDp)
    val frame = object : FrameLayout(this) {
        override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
            val width = View.MeasureSpec.getSize(widthMeasureSpec)
            val inner = View.MeasureSpec.makeMeasureSpec(minOf(width, max), View.MeasureSpec.EXACTLY)
            child.measure(inner, getChildMeasureSpec(heightMeasureSpec, 0, child.layoutParams.height))
            setMeasuredDimension(width, child.measuredHeight)
        }
    }
    frame.addView(child, FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.CENTER_HORIZONTAL))
    return frame
}
