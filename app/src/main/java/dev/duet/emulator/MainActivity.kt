package dev.duet.emulator

import android.app.Activity
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.Typeface
import android.os.Bundle
import android.view.Gravity
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView

class MainActivity : Activity() {
    private var frameSession = 0L

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        var libraryLoaded = true
        val nativeVersion = runCatching {
            System.loadLibrary("duet_core")
            nativeVersion()
        }.getOrElse {
            libraryLoaded = false
            "unavailable"
        }

        val frame = Bitmap.createBitmap(FRAME_WIDTH, FRAME_HEIGHT, Bitmap.Config.ARGB_8888)
        val frameDelivered = if (libraryLoaded) {
            runCatching {
                frameSession = nativeCreateFrameSession()
                frameSession != 0L && nativePresentFrame(frameSession, frame)
            }.getOrElse { false }
        } else {
            false
        }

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

        val frameView = ImageView(this).apply {
            setImageBitmap(frame)
            scaleType = ImageView.ScaleType.FIT_CENTER
            setBackgroundColor(Color.BLACK)
            contentDescription = "Completed emulator frame"
        }

        val status = TextView(this).apply {
            text = when {
                frameDelivered ->
                    "Completed 256 x 192 frame delivered by native core $nativeVersion."
                libraryLoaded ->
                    "Native core $nativeVersion did not deliver a frame."
                else ->
                    "Native core unavailable."
            }
            textSize = 16f
            setTextColor(Color.rgb(201, 212, 220))
            setLineSpacing(0f, 1.25f)
            gravity = Gravity.START
        }

        val content = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(72, 96, 72, 72)
            setBackgroundColor(Color.rgb(15, 20, 25))
            addView(title)
            addView(subtitle, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT,
            ).apply { topMargin = 8 })
            addView(frameView, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                0,
                1f,
            ).apply { topMargin = 40 })
            addView(status, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT,
            ).apply { topMargin = 24 })
        }

        setContentView(content)
    }

    override fun onDestroy() {
        if (frameSession != 0L) {
            runCatching { nativeDestroyFrameSession(frameSession) }
            frameSession = 0L
        }
        super.onDestroy()
    }

    private external fun nativeVersion(): String
    private external fun nativeCreateFrameSession(): Long
    private external fun nativeDestroyFrameSession(handle: Long)
    private external fun nativePresentFrame(handle: Long, frame: Bitmap): Boolean

    private companion object {
        const val FRAME_WIDTH = 256
        const val FRAME_HEIGHT = 192
    }
}
