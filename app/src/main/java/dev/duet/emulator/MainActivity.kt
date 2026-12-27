package dev.duet.emulator

import android.app.Activity
import android.graphics.Color
import android.graphics.Typeface
import android.os.Bundle
import android.view.Gravity
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.TextView

class MainActivity : Activity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val nativeVersion = runCatching {
            System.loadLibrary("duet_core")
            nativeVersion()
        }.getOrElse { "unavailable" }

        val title = TextView(this).apply {
            text = "DUET"
            textSize = 36f
            typeface = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)
            setTextColor(Color.rgb(236, 240, 243))
            gravity = Gravity.START
        }

        val subtitle = TextView(this).apply {
            text = "Nintendo DS emulator"
            textSize = 18f
            setTextColor(Color.rgb(142, 164, 178))
            gravity = Gravity.START
        }

        val status = TextView(this).apply {
            text = "Foundation build $nativeVersion\n\n" +
                "The emulator core is not implemented yet.\n" +
                "This build exists to validate the Android and NDK pipeline."
            textSize = 16f
            setTextColor(Color.rgb(201, 212, 220))
            setLineSpacing(0f, 1.25f)
            gravity = Gravity.START
        }

        val content = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(72, 120, 72, 72)
            setBackgroundColor(Color.rgb(15, 20, 25))
            addView(title)
            addView(subtitle, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT,
            ).apply { topMargin = 8 })
            addView(status, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT,
            ).apply { topMargin = 48 })
        }

        setContentView(content)
    }

    private external fun nativeVersion(): String
}
