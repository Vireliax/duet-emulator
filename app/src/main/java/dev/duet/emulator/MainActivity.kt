package dev.duet.emulator

import android.app.Activity
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.Typeface
import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioTrack
import android.os.Bundle
import android.view.Gravity
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView

class MainActivity : Activity() {
    @Volatile
    private var frameSession = 0L
    @Volatile
    private var audioRunning = false
    private var audioThread: Thread? = null
    private var audioTrack: AudioTrack? = null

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
        if (frameSession != 0L) {
            startAudioPlayback()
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

    // Builds, initialises, and starts a streaming stereo AudioTrack, returning
    // null if the device rejects the sample rate or the track cannot start.
    private fun createAudioTrack(sampleRate: Int): AudioTrack? {
        val minBufferBytes = AudioTrack.getMinBufferSize(
            sampleRate,
            AudioFormat.CHANNEL_OUT_STEREO,
            AudioFormat.ENCODING_PCM_16BIT,
        )
        if (minBufferBytes <= 0) return null
        val bufferBytes = maxOf(minBufferBytes, AUDIO_CHUNK_FRAMES * 4 * 4)
        val track = runCatching {
            AudioTrack.Builder()
                .setAudioAttributes(
                    AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_GAME)
                        .setContentType(AudioAttributes.CONTENT_TYPE_MUSIC)
                        .build(),
                )
                .setAudioFormat(
                    AudioFormat.Builder()
                        .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                        .setSampleRate(sampleRate)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_STEREO)
                        .build(),
                )
                .setBufferSizeInBytes(bufferBytes)
                .setTransferMode(AudioTrack.MODE_STREAM)
                .build()
        }.getOrNull() ?: return null
        if (track.state != AudioTrack.STATE_INITIALIZED) {
            track.release()
            return null
        }
        if (runCatching { track.play() }.isFailure) {
            track.release()
            return null
        }
        return track
    }

    // Streams the native core's stereo samples through AudioTrack on a
    // dedicated thread. The emulation thread only pushes into the native
    // lock-free ring, so playback backpressure never stalls emulation.
    private fun startAudioPlayback() {
        if (audioRunning) return
        val track = createAudioTrack(AUDIO_SAMPLE_RATE)
            ?: createAudioTrack(AUDIO_FALLBACK_SAMPLE_RATE)
            ?: return
        audioTrack = track
        audioRunning = true
        audioThread = Thread({
            val chunk = ShortArray(AUDIO_CHUNK_FRAMES * 2)
            try {
                while (audioRunning) {
                    val session = frameSession
                    if (session == 0L) break
                    val frames = nativeReadAudio(session, chunk, AUDIO_CHUNK_FRAMES)
                    if (frames <= 0) {
                        try {
                            Thread.sleep(AUDIO_IDLE_SLEEP_MS)
                        } catch (_: InterruptedException) {
                            break
                        }
                        continue
                    }
                    if (track.write(chunk, 0, frames * 2, AudioTrack.WRITE_BLOCKING) < 0) {
                        break
                    }
                }
            } finally {
                runCatching { track.stop() }
            }
        }, "duet-audio").apply {
            isDaemon = true
            start()
        }
    }

    private fun stopAudioPlayback() {
        audioRunning = false
        val thread = audioThread
        audioThread = null
        val track = audioTrack
        audioTrack = null
        if (track != null) {
            // Stop and flush first so a blocking write() returns promptly and
            // the reader thread can exit before the track or native session
            // is released.
            runCatching {
                track.pause()
                track.flush()
                track.stop()
            }
        }
        if (thread != null) {
            thread.interrupt()
            // Join without dropping the thread: nativeDestroyFrameSession()
            // must not run while the reader can still call nativeReadAudio().
            // The only blocking calls are write() (unblocked above),
            // Thread.sleep() (interrupted), and a short native ring drain.
            runCatching { thread.join() }
        }
        if (track != null) {
            runCatching { track.release() }
        }
    }

    override fun onDestroy() {
        stopAudioPlayback()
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
    private external fun nativeReadAudio(handle: Long, buffer: ShortArray, maxFrames: Int): Int

    private companion object {
        const val FRAME_WIDTH = 256
        const val FRAME_HEIGHT = 192

        // The core mixes one stereo sample every 1024 master cycles:
        // 33513982 / 1024 = 32728.498 Hz. 32728 Hz is the nearest integer
        // AudioTrack rate; 32768 Hz is only a fallback for devices that reject
        // the hardware-derived rate.
        const val AUDIO_SAMPLE_RATE = 32728
        const val AUDIO_FALLBACK_SAMPLE_RATE = 32768
        const val AUDIO_CHUNK_FRAMES = 512
        const val AUDIO_IDLE_SLEEP_MS = 5L
    }
}
