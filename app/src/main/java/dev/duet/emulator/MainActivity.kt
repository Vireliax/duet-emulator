package dev.duet.emulator

import android.app.Activity
import android.app.AlertDialog
import android.content.Context
import android.content.DialogInterface
import android.content.Intent
import android.content.SharedPreferences
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.Typeface
import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioTrack
import android.net.Uri
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.provider.DocumentsContract
import android.provider.OpenableColumns
import android.view.Choreographer
import android.view.Gravity
import android.view.KeyEvent
import android.view.MotionEvent
import android.view.View
import android.view.ViewGroup
import android.view.WindowManager
import android.widget.Button
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.RadioButton
import android.widget.RadioGroup
import android.widget.ScrollView
import android.widget.TextView
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors

/**
 * Single-activity Android shell for Duet.
 *
 * All document selection, asset validation, session control, and audio
 * teardown run on a private worker executor so the UI thread never waits on
 * native boot, worker joins, or file reads. The native session owns the
 * emulation worker; this class only forwards input, presents frames copied
 * from the session's staged frame buffers, and streams audio on its own
 * thread. One session is owned per process; the loader is shown until a game
 * is started and is restored when the session stops.
 */
class MainActivity : Activity() {

    @Volatile
    private var sessionHandle = 0L
    @Volatile
    private var audioRunning = false
    private var audioThread: Thread? = null
    private var audioTrack: AudioTrack? = null

    private lateinit var prefs: SharedPreferences
    private val mainHandler = Handler(Looper.getMainLooper())
    private var ops: ExecutorService? = null
    @Volatile
    private var destroyed = false
    private var libraryLoaded = false
    private var nativeVersionLabel = "unavailable"

    // Loader UI.
    private lateinit var loaderRoot: View
    private lateinit var emulatorRoot: View
    private lateinit var loaderStatus: TextView
    private lateinit var loaderMessage: TextView
    private lateinit var startButton: Button
    private lateinit var firmwareRadio: RadioButton
    private lateinit var directRadio: RadioButton
    private lateinit var bootModeGroup: RadioGroup
    private lateinit var romLabel: TextView
    private lateinit var romFolderLabel: TextView
    private lateinit var firmwareLabel: TextView
    private lateinit var bios7Label: TextView
    private lateinit var bios9Label: TextView
    private lateinit var keyTableLabel: TextView
    private lateinit var pickRomButton: Button
    private lateinit var pickRomFolderButton: Button
    private lateinit var pickFirmwareButton: Button
    private lateinit var pickBios7Button: Button
    private lateinit var pickBios9Button: Button
    private lateinit var pickKeyTableButton: Button

    // Emulator UI.
    private lateinit var topScreen: ImageView
    private lateinit var bottomScreen: ImageView
    private lateinit var pauseButton: Button
    private lateinit var stopButton: Button
    private lateinit var emuStatus: TextView
    private lateinit var frameA: Bitmap
    private lateinit var frameB: Bitmap
    private val controlButtons = mutableListOf<Button>()

    // Session/UI state (main thread unless noted).
    private var operationInFlight = false
    private var loaderBusy = false
    private var emulatorActive = false
    private var pausedByUser = false
    private var autoPaused = false
    private var inputEnabled = false
    private var touchButtonsMask = 0
    private var gamepadMask = 0
    private var extraInputMask = 0
    private var lastFrameSequence = 0L
    private var frameCallbackScheduled = false
    private var restoreInFlight = false
    private var loaderReady = false
    private var foreground = true

    private lateinit var choreographer: Choreographer
    private val frameCallback = Choreographer.FrameCallback { onVsync() }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        prefs = getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
        ops = Executors.newSingleThreadExecutor { runnable ->
            Thread(runnable, "duet-ops").apply { isDaemon = true }
        }
        choreographer = Choreographer.getInstance()

        libraryLoaded = runCatching {
            System.loadLibrary("duet_core")
            nativeVersionLabel = nativeVersion()
            true
        }.getOrElse { false }

        frameA = Bitmap.createBitmap(FRAME_WIDTH, FRAME_HEIGHT, Bitmap.Config.ARGB_8888)
        frameB = Bitmap.createBitmap(FRAME_WIDTH, FRAME_HEIGHT, Bitmap.Config.ARGB_8888)

        buildUi()
        setContentView(buildRoot())

        if (!libraryLoaded) {
            val detail = "The native emulator library could not be loaded."
            loaderStatus.text = detail
            loaderMessage.text = detail
            updateLoaderControls()
        } else {
            acquireSession()
        }
    }

    // Creates the process-wide native session on the ops worker. If a
    // previous activity instance is still queued on its own ops worker while
    // being recreated, the native layer temporarily reports the session as
    // busy; retry briefly instead of blocking the UI thread.
    private fun acquireSession() {
        val executor = ops ?: return
        loaderBusy = true
        updateLoaderControls()
        loaderMessage.text = "Preparing native core\u2026"
        executor.execute {
            var handle = 0L
            for (attempt in 0 until 40) {
                if (destroyed) return@execute
                handle = runCatching { nativeCreateSession() }.getOrDefault(0L)
                if (handle != 0L) break
                try {
                    Thread.sleep(25L)
                } catch (_: InterruptedException) {
                    break
                }
            }
            if (handle != 0L) {
                sessionHandle = handle
            }
            mainHandler.post {
                if (destroyed) return@post
                loaderBusy = false
                if (handle != 0L) {
                    loaderMessage.text = ""
                    restorePersistedAssets()
                } else {
                    val detail = "Another Duet session is already active. Close the other session and try again."
                    loaderStatus.text = detail
                    loaderMessage.text = detail
                    updateLoaderControls()
                }
            }
        }
    }

    // --- UI construction -----------------------------------------------------

    private fun dp(value: Int): Int =
        (value * resources.displayMetrics.density + 0.5f).toInt()

    private fun buildRoot(): View {
        val root = FrameLayout(this)
        root.setBackgroundColor(COLOR_BACKGROUND)
        root.addView(loaderRoot, FrameLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.MATCH_PARENT,
        ))
        root.addView(emulatorRoot, FrameLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.MATCH_PARENT,
        ))
        emulatorRoot.visibility = View.GONE
        return root
    }

    private fun buildUi() {
        buildLoaderUi()
        buildEmulatorUi()
    }

    private fun buildLoaderUi() {
        val column = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(24), dp(28), dp(24), dp(28))
        }

        val title = TextView(this).apply {
            text = "DUET"
            textSize = 32f
            typeface = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)
            setTextColor(Color.rgb(236, 240, 243))
        }
        val subtitle = TextView(this).apply {
            text = "Nintendo DS emulator \u00b7 native core $nativeVersionLabel"
            textSize = 14f
            setTextColor(Color.rgb(142, 164, 178))
        }
        loaderStatus = TextView(this).apply {
            text = "Select a ROM, firmware, and BIOS files you own."
            textSize = 15f
            setTextColor(Color.rgb(201, 212, 220))
            setLineSpacing(0f, 1.25f)
            setPadding(0, dp(16), 0, dp(8))
        }

        val assetsTitle = TextView(this).apply {
            text = "FILES"
            textSize = 12f
            typeface = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)
            setTextColor(Color.rgb(142, 164, 178))
            setPadding(0, dp(12), 0, dp(4))
        }

        romLabel = assetLabel()
        romFolderLabel = assetLabel()
        updateRomFolderLabel()
        firmwareLabel = assetLabel()
        bios7Label = assetLabel()
        bios9Label = assetLabel()
        keyTableLabel = assetLabel()

        pickRomButton = assetButton("Choose") { onPickRomClicked() }
        pickRomFolderButton = assetButton("Choose folder") { pickRomFolder() }
        pickFirmwareButton = assetButton("Choose") { pickAsset(KIND_FIRMWARE, REQUEST_FIRMWARE) }
        pickBios7Button = assetButton("Choose") { pickAsset(KIND_BIOS7, REQUEST_BIOS7) }
        pickBios9Button = assetButton("Choose") { pickAsset(KIND_BIOS9, REQUEST_BIOS9) }
        pickKeyTableButton = assetButton("Choose") { pickAsset(KIND_KEYTABLE, REQUEST_KEYTABLE) }

        val bootTitle = TextView(this).apply {
            text = "BOOT MODE"
            textSize = 12f
            typeface = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)
            setTextColor(Color.rgb(142, 164, 178))
            setPadding(0, dp(16), 0, dp(4))
        }
        firmwareRadio = RadioButton(this).apply {
            id = View.generateViewId()
            text = "Firmware boot"
            textSize = 14f
            setTextColor(Color.rgb(201, 212, 220))
        }
        directRadio = RadioButton(this).apply {
            id = View.generateViewId()
            text = "Direct boot"
            textSize = 14f
            setTextColor(Color.rgb(201, 212, 220))
        }
        bootModeGroup = RadioGroup(this).apply {
            orientation = LinearLayout.HORIZONTAL
            addView(firmwareRadio)
            addView(directRadio)
        }
        val savedDirect = prefs.getBoolean(PREF_BOOT_DIRECT, false)
        if (savedDirect) directRadio.isChecked = true else firmwareRadio.isChecked = true
        bootModeGroup.setOnCheckedChangeListener { _, _ ->
            prefs.edit().putBoolean(PREF_BOOT_DIRECT, directRadio.isChecked).apply()
            if (!emulatorActive && !operationInFlight && !loaderBusy) {
                requestLoaderRefresh()
            }
        }

        startButton = Button(this).apply {
            text = "Start emulation"
            textSize = 17f
            isAllCaps = false
            setOnClickListener { startEmulation() }
        }
        loaderMessage = TextView(this).apply {
            text = ""
            textSize = 14f
            setTextColor(Color.rgb(201, 212, 220))
            setLineSpacing(0f, 1.25f)
            setPadding(0, dp(12), 0, 0)
        }
        val note = TextView(this).apply {
            text = "Duet does not include ROMs, firmware, BIOS files, or key tables. Use files you own. " +
                "Direct boot of KEY1-encrypted ROMs needs the 0x1048-byte key table. " +
                "Files are opened read-only in place through Android's document picker, " +
                "or from an optional ROM folder you choose."
            textSize = 12f
            setTextColor(Color.rgb(142, 164, 178))
            setLineSpacing(0f, 1.3f)
            setPadding(0, dp(18), 0, 0)
        }

        column.addView(title)
        column.addView(subtitle, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ).apply { topMargin = dp(4) })
        column.addView(loaderStatus)
        column.addView(assetsTitle)
        column.addView(assetRow("ROM", romLabel, pickRomButton))
        column.addView(assetRow("ROM folder (optional)", romFolderLabel, pickRomFolderButton))
        column.addView(assetRow("Firmware (256 KiB)", firmwareLabel, pickFirmwareButton))
        column.addView(assetRow("ARM7 BIOS (16 KiB)", bios7Label, pickBios7Button))
        column.addView(assetRow("ARM9 BIOS (4 KiB)", bios9Label, pickBios9Button))
        column.addView(assetRow("Key table (optional, 4,168 bytes)", keyTableLabel, pickKeyTableButton))
        column.addView(bootTitle)
        column.addView(bootModeGroup)
        column.addView(startButton, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ).apply { topMargin = dp(16) })
        column.addView(loaderMessage)
        column.addView(note)

        loaderRoot = ScrollView(this).apply {
            isFillViewport = true
            setBackgroundColor(COLOR_BACKGROUND)
            addView(column)
        }
    }

    private fun assetLabel(): TextView = TextView(this).apply {
        text = "Not selected"
        textSize = 14f
        setTextColor(Color.rgb(236, 240, 243))
        maxLines = 2
        ellipsize = android.text.TextUtils.TruncateAt.MIDDLE
    }

    private fun assetButton(textValue: String, action: () -> Unit): Button = Button(this).apply {
        text = textValue
        textSize = 13f
        isAllCaps = false
        minWidth = 0
        minimumWidth = 0
        setPadding(dp(14), 0, dp(14), 0)
        setOnClickListener { action() }
    }

    private fun assetRow(title: String, value: TextView, action: Button): View {
        val row = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(0, dp(5), 0, dp(5))
        }
        val name = TextView(this).apply {
            text = title
            textSize = 13f
            setTextColor(Color.rgb(142, 164, 178))
            layoutParams = LinearLayout.LayoutParams(dp(124), ViewGroup.LayoutParams.WRAP_CONTENT)
        }
        row.addView(name)
        row.addView(value, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f))
        row.addView(action, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ).apply { marginStart = dp(8) })
        return row
    }

    private fun buildEmulatorUi() {
        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Color.BLACK)
        }

        val topBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(COLOR_BACKGROUND)
            setPadding(dp(12), dp(8), dp(12), dp(8))
        }
        emuStatus = TextView(this).apply {
            text = "Running"
            textSize = 14f
            setTextColor(Color.rgb(201, 212, 220))
        }
        pauseButton = Button(this).apply {
            text = "Pause"
            textSize = 14f
            isAllCaps = false
            isFocusable = false
            setOnClickListener { onPauseResumeClicked() }
        }
        stopButton = Button(this).apply {
            text = "Stop"
            textSize = 14f
            isAllCaps = false
            isFocusable = false
            setOnClickListener { onStopClicked() }
        }
        topBar.addView(emuStatus, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f))
        topBar.addView(pauseButton, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ).apply { marginEnd = dp(8) })
        topBar.addView(stopButton, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ))

        topScreen = ImageView(this).apply {
            setImageBitmap(frameA)
            scaleType = ImageView.ScaleType.FIT_CENTER
            setBackgroundColor(Color.BLACK)
            contentDescription = "Top screen"
            isFocusable = false
        }
        bottomScreen = ImageView(this).apply {
            setImageBitmap(frameB)
            scaleType = ImageView.ScaleType.FIT_CENTER
            setBackgroundColor(Color.BLACK)
            contentDescription = "Bottom touch screen"
            isFocusable = false
            setOnTouchListener { _, event -> onBottomScreenTouch(event) }
        }

        val controls = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(COLOR_BACKGROUND)
            setPadding(dp(8), dp(6), dp(8), dp(10))
        }
        val rowOne = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
        }
        rowOne.addView(controlButton("L", BUTTON_L))
        rowOne.addView(controlButton("R", BUTTON_R))
        rowOne.addView(controlButton("Select", BUTTON_SELECT))
        rowOne.addView(controlButton("Start", BUTTON_START))
        val rowTwo = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(0, dp(4), 0, 0)
        }
        rowTwo.addView(controlButton("Up", BUTTON_UP))
        rowTwo.addView(controlButton("Down", BUTTON_DOWN))
        rowTwo.addView(controlButton("Left", BUTTON_LEFT))
        rowTwo.addView(controlButton("Right", BUTTON_RIGHT))
        rowTwo.addView(controlButton("B", BUTTON_B))
        rowTwo.addView(controlButton("A", BUTTON_A))
        controls.addView(rowOne)
        controls.addView(rowTwo)

        root.addView(topBar, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ))
        root.addView(topScreen, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            0,
            1f,
        ))
        root.addView(bottomScreen, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            0,
            1f,
        ))
        root.addView(controls, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT,
        ))
        emulatorRoot = root
    }

    private fun controlButton(label: String, bit: Int): Button {
        val button = Button(this).apply {
            text = label
            textSize = 13f
            isAllCaps = false
            isFocusable = false
            isFocusableInTouchMode = false
            minimumWidth = 0
            minimumHeight = dp(44)
            setPadding(dp(2), 0, dp(2), 0)
            setOnTouchListener { view, event ->
                when (event.actionMasked) {
                    MotionEvent.ACTION_DOWN -> {
                        view.isPressed = true
                        setTouchButton(bit, true)
                        true
                    }
                    MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                        view.isPressed = false
                        setTouchButton(bit, false)
                        true
                    }
                    else -> true
                }
            }
        }
        controlButtons.add(button)
        return button
    }

    // --- Asset selection and persisted access --------------------------------

    private fun pickAsset(kind: String, requestCode: Int) {
        if (sessionHandle == 0L || operationInFlight || loaderBusy) {
            return
        }
        val intent = Intent(Intent.ACTION_OPEN_DOCUMENT).apply {
            addCategory(Intent.CATEGORY_OPENABLE)
            type = "*/*"
            flags = Intent.FLAG_GRANT_READ_URI_PERMISSION or
                Intent.FLAG_GRANT_PERSISTABLE_URI_PERMISSION
        }
        runCatching { startActivityForResult(intent, requestCode) }.onFailure {
            loaderMessage.text = "No document picker is available on this device."
        }
    }

    // --- Optional ROM folder -------------------------------------------------

    private fun updateRomFolderLabel() {
        val name = prefs.getString(PREF_ROM_FOLDER_NAME, null)
        romFolderLabel.text = if (name.isNullOrBlank()) "Not set (file picker)" else name
    }

    private fun pickRomFolder() {
        if (sessionHandle == 0L || operationInFlight || loaderBusy || emulatorActive) return
        val intent = Intent(Intent.ACTION_OPEN_DOCUMENT_TREE).apply {
            flags = Intent.FLAG_GRANT_READ_URI_PERMISSION or
                Intent.FLAG_GRANT_PERSISTABLE_URI_PERMISSION
        }
        runCatching { startActivityForResult(intent, REQUEST_ROM_FOLDER) }.onFailure {
            loaderMessage.text = "No folder picker is available on this device."
        }
    }

    // Runs on the ops worker: keeps read access to the chosen folder and
    // resolves its display name, then stores both in SharedPreferences.
    private fun adoptRomFolder(treeUri: Uri) {
        val executor = ops ?: return
        val fallbackName = treeUri.lastPathSegment
            ?.substringAfter(':')
            ?.takeIf { it.isNotBlank() } ?: "ROM folder"
        executor.execute {
            runCatching {
                contentResolver.takePersistableUriPermission(
                    treeUri,
                    Intent.FLAG_GRANT_READ_URI_PERMISSION,
                )
            }
            val name = queryTreeDisplayName(treeUri) ?: fallbackName
            mainHandler.post {
                if (destroyed) return@post
                prefs.edit()
                    .putString(PREF_ROM_FOLDER_URI, treeUri.toString())
                    .putString(PREF_ROM_FOLDER_NAME, name)
                    .apply()
                updateRomFolderLabel()
                loaderMessage.text = "ROM folder set: $name"
            }
        }
    }

    private fun queryTreeDisplayName(treeUri: Uri): String? {
        return try {
            val documentUri = DocumentsContract.buildDocumentUriUsingTree(
                treeUri,
                DocumentsContract.getTreeDocumentId(treeUri),
            )
            queryDisplayName(documentUri)
        } catch (_: Exception) {
            null
        }
    }

    private fun onPickRomClicked() {
        if (sessionHandle == 0L || operationInFlight || loaderBusy || emulatorActive) return
        val folder = prefs.getString(PREF_ROM_FOLDER_URI, null)
        val treeUri = if (folder != null) runCatching { Uri.parse(folder) }.getOrNull() else null
        if (treeUri == null) {
            pickAsset(KIND_ROM, REQUEST_ROM)
        } else {
            listRomsInFolder(treeUri)
        }
    }

    private fun isRomFileName(name: String): Boolean =
        name.substringAfterLast('.', "").lowercase() in ROM_EXTENSIONS

    // Provider queries stay on duet-ops; the ROM list dialog is built on the
    // UI thread from the sorted name/document-id pairs.
    private fun listRomsInFolder(treeUri: Uri) {
        val executor = ops ?: return
        if (operationInFlight || loaderBusy || emulatorActive) return
        val folderName = prefs.getString(PREF_ROM_FOLDER_NAME, null) ?: "ROM folder"
        operationInFlight = true
        updateLoaderControls()
        loaderMessage.text = "Reading $folderName\u2026"
        executor.execute {
            val entries = mutableListOf<Pair<String, String>>()
            var readable = true
            try {
                val projection = arrayOf(
                    DocumentsContract.Document.COLUMN_DOCUMENT_ID,
                    DocumentsContract.Document.COLUMN_DISPLAY_NAME,
                    DocumentsContract.Document.COLUMN_MIME_TYPE,
                )
                val childrenUri = DocumentsContract.buildChildDocumentsUriUsingTree(
                    treeUri,
                    DocumentsContract.getTreeDocumentId(treeUri),
                )
                val cursor = contentResolver.query(childrenUri, projection, null, null, null)
                if (cursor == null) {
                    readable = false
                } else {
                    cursor.use {
                        val idIndex = it.getColumnIndex(DocumentsContract.Document.COLUMN_DOCUMENT_ID)
                        val nameIndex = it.getColumnIndex(DocumentsContract.Document.COLUMN_DISPLAY_NAME)
                        val mimeIndex = it.getColumnIndex(DocumentsContract.Document.COLUMN_MIME_TYPE)
                        if (idIndex < 0 || nameIndex < 0) {
                            readable = false
                        } else {
                            while (it.moveToNext()) {
                                if (mimeIndex >= 0 &&
                                    it.getString(mimeIndex) == DocumentsContract.Document.MIME_TYPE_DIR
                                ) {
                                    continue
                                }
                                val id = it.getString(idIndex) ?: continue
                                val name = it.getString(nameIndex) ?: continue
                                if (isRomFileName(name)) entries.add(name to id)
                            }
                        }
                    }
                }
            } catch (_: Throwable) {
                readable = false
            }
            entries.sortBy { it.first.lowercase() }
            mainHandler.post {
                if (destroyed) return@post
                operationInFlight = false
                updateLoaderControls()
                if (!readable) {
                    loaderMessage.text =
                        "Could not read the ROM folder. Choose the folder again or browse for a file."
                    pickAsset(KIND_ROM, REQUEST_ROM)
                } else {
                    showRomFolderDialog(treeUri, folderName, entries)
                }
            }
        }
    }

    private fun showRomFolderDialog(
        treeUri: Uri,
        folderName: String,
        entries: List<Pair<String, String>>,
    ) {
        if (destroyed || isFinishing) return
        val browse = DialogInterface.OnClickListener { _, _ -> pickAsset(KIND_ROM, REQUEST_ROM) }
        if (entries.isEmpty()) {
            AlertDialog.Builder(this)
                .setTitle("No ROMs in $folderName")
                .setMessage(
                    "Add .nds, .srl, .dsi, or .ids files to this folder, " +
                        "choose another folder, or browse for a file."
                )
                .setPositiveButton("Browse other file\u2026", browse)
                .setNegativeButton(android.R.string.cancel, null)
                .show()
            return
        }
        val names = entries.map { it.first }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("ROMs in $folderName")
            .setItems(names) { _, which ->
                val entry = entries[which]
                val childUri = DocumentsContract.buildDocumentUriUsingTree(treeUri, entry.second)
                loadAssetAsync(
                    KIND_ROM,
                    childUri,
                    entry.first,
                    persistOnSuccess = true,
                    removePrefOnFailure = false,
                )
            }
            .setPositiveButton("Browse other file\u2026", browse)
            .setNegativeButton(android.R.string.cancel, null)
            .show()
    }

    @Deprecated("Uses the framework document picker without AndroidX.")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        super.onActivityResult(requestCode, resultCode, data)
        if (resultCode != RESULT_OK || data == null) return
        if (requestCode == REQUEST_ROM_FOLDER) {
            data.data?.let { adoptRomFolder(it) }
            return
        }
        val kind = when (requestCode) {
            REQUEST_ROM -> KIND_ROM
            REQUEST_FIRMWARE -> KIND_FIRMWARE
            REQUEST_BIOS7 -> KIND_BIOS7
            REQUEST_BIOS9 -> KIND_BIOS9
            REQUEST_KEYTABLE -> KIND_KEYTABLE
            else -> return
        }
        val uri = data.data ?: return
        // Provider queries and persistable-permission requests happen on the
        // ops worker in loadAssetAsync, never on the UI thread.
        loadAssetAsync(kind, uri, null, persistOnSuccess = true, removePrefOnFailure = false)
    }

    private fun queryDisplayName(uri: Uri): String? {
        return try {
            contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)
                ?.use { cursor ->
                    if (cursor.moveToFirst()) {
                        val index = cursor.getColumnIndex(OpenableColumns.DISPLAY_NAME)
                        if (index >= 0) cursor.getString(index) else null
                    } else null
                }
        } catch (_: Exception) {
            null
        }
    }

    private fun restorePersistedAssets() {
        if (restoreInFlight) return
        val executor = ops ?: return
        restoreInFlight = true
        loaderBusy = true
        updateLoaderControls()
        loaderMessage.text = "Restoring saved files\u2026"
        executor.execute {
            val failures = mutableListOf<String>()
            for (kind in ASSET_KINDS) {
                if (destroyed) return@execute
                val uriString = prefs.getString(uriKey(kind), null) ?: continue
                val uri = runCatching { Uri.parse(uriString) }.getOrNull()
                if (uri == null) {
                    failures.add(kind)
                    continue
                }
                val code = loadAssetOnOps(kind, uri)
                if (code != 0) failures.add(kind)
            }
            mainHandler.post {
                if (destroyed) return@post
                restoreInFlight = false
                loaderBusy = false
                val editor = prefs.edit()
                for (kind in failures) {
                    editor.remove(uriKey(kind)).remove(nameKey(kind))
                }
                editor.apply()
                requestLoaderRefresh()
                loaderMessage.text = if (failures.isNotEmpty()) {
                    "Some saved files could not be restored. Choose them again."
                } else {
                    ""
                }
            }
        }
    }

    private fun loadAssetAsync(
        kind: String,
        uri: Uri,
        displayName: String?,
        persistOnSuccess: Boolean,
        removePrefOnFailure: Boolean,
    ) {
        val executor = ops ?: return
        if (operationInFlight || loaderBusy || emulatorActive) return
        operationInFlight = true
        updateLoaderControls()
        loaderMessage.text = "Opening ${displayName ?: uri.lastPathSegment ?: "selected file"}\u2026"
        executor.execute {
            if (persistOnSuccess) {
                runCatching {
                    contentResolver.takePersistableUriPermission(
                        uri,
                        Intent.FLAG_GRANT_READ_URI_PERMISSION,
                    )
                }
            }
            val resolvedName = displayName ?: queryDisplayName(uri)
                ?: uri.lastPathSegment ?: "selected file"
            val code = loadAssetOnOps(kind, uri)
            val firmwareDetail = if (kind == KIND_FIRMWARE && code == SESSION_FIRMWARE_INVALID) {
                runCatching { nativeFirmwareErrorName(sessionHandle) }.getOrDefault("")
            } else {
                ""
            }
            mainHandler.post {
                if (destroyed) return@post
                operationInFlight = false
                if (code == 0) {
                    if (persistOnSuccess) {
                        prefs.edit()
                            .putString(uriKey(kind), uri.toString())
                            .putString(nameKey(kind), resolvedName)
                            .apply()
                    }
                    loaderMessage.text = "Loaded ${assetTitle(kind)}: ${resolvedName}"
                } else {
                    val editor = prefs.edit()
                    if (removePrefOnFailure) {
                        editor.remove(uriKey(kind)).remove(nameKey(kind))
                    }
                    editor.apply()
                    val base = assetErrorMessage(kind, code)
                    loaderMessage.text = if (firmwareDetail.isNotEmpty() && firmwareDetail != "none") {
                        "$base ($firmwareDetail)"
                    } else {
                        base
                    }
                }
                requestLoaderRefresh()
            }
        }
    }

    // Runs on the ops executor. Returns a SessionError code.
    private fun loadAssetOnOps(kind: String, uri: Uri): Int {
        val handle = sessionHandle
        if (handle == 0L) return 4
        return try {
            contentResolver.openFileDescriptor(uri, "r")?.use { descriptor ->
                when (kind) {
                    KIND_ROM -> nativeLoadRom(handle, descriptor.fd)
                    KIND_FIRMWARE -> nativeLoadFirmware(handle, descriptor.fd)
                    KIND_BIOS7 -> nativeLoadBios7(handle, descriptor.fd)
                    KIND_BIOS9 -> nativeLoadBios9(handle, descriptor.fd)
                    KIND_KEYTABLE -> nativeLoadKeyTable(handle, descriptor.fd)
                    else -> 4
                }
            } ?: 4
        } catch (_: Throwable) {
            4
        }
    }

    private fun assetErrorMessage(kind: String, code: Int): String {
        val base = sessionErrorMessage(code)
        return "${assetTitle(kind)} could not be loaded. $base"
    }

    private fun assetTitle(kind: String): String = when (kind) {
        KIND_ROM -> "ROM"
        KIND_FIRMWARE -> "Firmware"
        KIND_BIOS7 -> "ARM7 BIOS"
        KIND_BIOS9 -> "ARM9 BIOS"
        KIND_KEYTABLE -> "Key table"
        else -> "File"
    }

    private fun uriKey(kind: String): String = "uri_$kind"
    private fun nameKey(kind: String): String = "name_$kind"

    // --- Loader state --------------------------------------------------------

    private fun currentBootModeFirmware(): Boolean = firmwareRadio.isChecked

    // Asks the ops worker to read native asset/boot state and post the result
    // back to the UI thread, so loader checks never block the UI.
    private fun requestLoaderRefresh() {
        val executor = ops ?: return
        val handle = sessionHandle
        if (handle == 0L) return
        val firmwareBoot = currentBootModeFirmware()
        executor.execute {
            val mask = nativeAssetMask(handle)
            val check = nativeCheckBoot(handle, firmwareBoot)
            val firmwareError = runCatching { nativeFirmwareErrorName(handle) }.getOrDefault("")
            mainHandler.post {
                if (destroyed) return@post
                applyLoaderState(mask, check, firmwareBoot, firmwareError)
            }
        }
    }

    private fun applyLoaderState(mask: Int, check: Int, firmwareBoot: Boolean, firmwareError: String) {
        if (emulatorActive) return
        romLabel.text = assetLabelText(KIND_ROM, mask and ASSET_ROM != 0)
        firmwareLabel.text = assetLabelText(KIND_FIRMWARE, mask and ASSET_FIRMWARE != 0)
        bios7Label.text = assetLabelText(KIND_BIOS7, mask and ASSET_BIOS7 != 0)
        bios9Label.text = assetLabelText(KIND_BIOS9, mask and ASSET_BIOS9 != 0)
        keyTableLabel.text = assetLabelText(KIND_KEYTABLE, mask and ASSET_KEYTABLE != 0)
        loaderReady = check == 0
        when {
            check == 0 -> {
                loaderStatus.text = if (firmwareBoot) {
                    "Ready for firmware boot."
                } else {
                    "Ready for direct boot."
                }
            }
            check == SESSION_MISSING_ROM -> loaderStatus.text = "Select a valid Nintendo DS ROM."
            check == SESSION_MISSING_FIRMWARE -> loaderStatus.text = "Select a 256 KiB firmware image."
            check == SESSION_MISSING_BIOS -> loaderStatus.text =
                "Firmware boot needs the ARM7 and ARM9 BIOS images."
            else -> {
                val message = sessionErrorMessage(check)
                loaderStatus.text = if (firmwareError.isNotEmpty() && firmwareError != "none") {
                    "$message ($firmwareError)"
                } else {
                    message
                }
            }
        }
        updateLoaderControls()
    }

    private fun assetLabelText(kind: String, loaded: Boolean): String {
        if (!loaded) return "Not selected"
        val name = prefs.getString(nameKey(kind), null)
        return name ?: "Loaded"
    }

    private fun updateLoaderControls() {
        val enabled = sessionHandle != 0L && !operationInFlight && !loaderBusy && !emulatorActive
        for (button in listOf(pickRomButton, pickRomFolderButton, pickFirmwareButton, pickBios7Button, pickBios9Button, pickKeyTableButton)) {
            button.isEnabled = enabled
        }
        firmwareRadio.isEnabled = enabled
        directRadio.isEnabled = enabled
        startButton.isEnabled = enabled && loaderReady
    }

    // --- Start, pause, stop --------------------------------------------------

    private fun startEmulation() {
        if (operationInFlight || loaderBusy || emulatorActive) return
        val handle = sessionHandle
        if (handle == 0L) return
        val executor = ops ?: return
        val firmwareBoot = currentBootModeFirmware()
        operationInFlight = true
        startButton.isEnabled = false
        updateLoaderControls()
        loaderMessage.text = "Starting emulation\u2026"
        executor.execute {
            val check = nativeCheckBoot(handle, firmwareBoot)
            if (check != 0) {
                mainHandler.post {
                    if (destroyed) return@post
                    operationInFlight = false
                    loaderMessage.text = sessionErrorMessage(check)
                    requestLoaderRefresh()
                }
                return@execute
            }
            val code = nativeStart(handle, firmwareBoot)
            if (code != 0) {
                val stage = runCatching { nativeBootStageName(handle) }.getOrDefault("idle")
                val bootError = runCatching { nativeBootErrorName(handle) }.getOrDefault("none")
                mainHandler.post {
                    if (destroyed) return@post
                    operationInFlight = false
                    loaderMessage.text =
                        "${sessionErrorMessage(code)} (stage: $stage, boot: $bootError)"
                    requestLoaderRefresh()
                }
                return@execute
            }
            startAudioPlayback()
            mainHandler.post {
                if (destroyed) return@post
                operationInFlight = false
                enterEmulatorUi()
            }
        }
    }

    private fun enterEmulatorUi() {
        emulatorActive = true
        pausedByUser = false
        autoPaused = false
        inputEnabled = foreground
        touchButtonsMask = 0
        gamepadMask = 0
        extraInputMask = 0
        lastFrameSequence = 0L
        loaderRoot.visibility = View.GONE
        emulatorRoot.visibility = View.VISIBLE
        topScreen.setImageBitmap(frameA)
        bottomScreen.setImageBitmap(frameB)
        emuStatus.text = "Running"
        pauseButton.text = "Pause"
        pauseButton.isEnabled = true
        stopButton.isEnabled = true
        updateEmulatorControls()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        scheduleFrame()
        if (!foreground) {
            pauseForBackground()
        }
    }

    private fun updateEmulatorControls() {
        val busy = operationInFlight
        pauseButton.isEnabled = !busy
        stopButton.isEnabled = !busy
        pauseButton.text = if (pausedByUser) "Resume" else "Pause"
        emuStatus.text = when {
            busy && pausedByUser -> "Resuming\u2026"
            busy -> "Pausing\u2026"
            pausedByUser -> "Paused"
            else -> "Running"
        }
    }

    private fun onPauseResumeClicked() {
        if (!emulatorActive || operationInFlight) return
        val handle = sessionHandle
        if (handle == 0L) return
        val executor = ops ?: return
        if (pausedByUser) {
            operationInFlight = true
            updateEmulatorControls()
            executor.execute {
                val code = nativeResume(handle)
                if (code == 0) {
                    startAudioPlayback()
                }
                mainHandler.post {
                    if (destroyed) return@post
                    operationInFlight = false
                    if (code == 0) {
                        pausedByUser = false
                        autoPaused = false
                        inputEnabled = foreground
                        updateEmulatorControls()
                        scheduleFrame()
                        maybePauseIfBackgrounded()
                    } else {
                        emuStatus.text = sessionErrorMessage(code)
                        updateEmulatorControls()
                    }
                }
            }
        } else {
            operationInFlight = true
            inputEnabled = false
            clearAndReleaseInputs()
            stopFrameCallbacks()
            updateEmulatorControls()
            executor.execute {
                stopAudioPlayback()
                val code = nativePause(handle)
                mainHandler.post {
                    if (destroyed) return@post
                    operationInFlight = false
                    if (code == 0) {
                        pausedByUser = true
                        updateEmulatorControls()
                    } else {
                        emuStatus.text = sessionErrorMessage(code)
                        updateEmulatorControls()
                        maybePauseIfBackgrounded()
                    }
                }
            }
        }
    }

    private fun onStopClicked() {
        if (!emulatorActive || operationInFlight) return
        val handle = sessionHandle
        if (handle == 0L) return
        val executor = ops ?: return
        operationInFlight = true
        inputEnabled = false
        clearAndReleaseInputs()
        stopFrameCallbacks()
        updateEmulatorControls()
        executor.execute {
            stopAudioPlayback()
            // The session is either running or paused; stop() handles both.
            val stopCode = nativeStop(handle)
            nativeReleaseInputs(handle)
            nativeClearAudio(handle)
            mainHandler.post {
                if (destroyed) return@post
                operationInFlight = false
                pausedByUser = false
                autoPaused = false
                emulatorActive = false
                inputEnabled = false
                loaderRoot.visibility = View.VISIBLE
                emulatorRoot.visibility = View.GONE
                window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
                if (stopCode == 0) {
                    loaderMessage.text = "Session stopped."
                } else {
                    loaderMessage.text = "${sessionErrorMessage(stopCode)}"
                }
                requestLoaderRefresh()
            }
        }
    }

    // --- Frame presentation --------------------------------------------------

    private fun scheduleFrame() {
        if (frameCallbackScheduled || !emulatorActive || !foreground || pausedByUser || autoPaused || destroyed) {
            return
        }
        frameCallbackScheduled = true
        choreographer.postFrameCallback(frameCallback)
    }

    private fun stopFrameCallbacks() {
        if (frameCallbackScheduled) {
            choreographer.removeFrameCallback(frameCallback)
            frameCallbackScheduled = false
        }
    }

    private fun onVsync() {
        frameCallbackScheduled = false
        if (!emulatorActive || !foreground || pausedByUser || autoPaused || destroyed) return
        val handle = sessionHandle
        if (handle == 0L) return
        val sequence = runCatching { nativeFrameSequence(handle) }.getOrDefault(0L)
        if (sequence != 0L && sequence != lastFrameSequence) {
            lastFrameSequence = sequence
            if (runCatching { nativeCopyFrame(handle, ENGINE_A, frameA) }.getOrDefault(false)) {
                topScreen.invalidate()
            }
            if (runCatching { nativeCopyFrame(handle, ENGINE_B, frameB) }.getOrDefault(false)) {
                bottomScreen.invalidate()
            }
        }
        scheduleFrame()
    }

    // --- Input ---------------------------------------------------------------

    private fun setTouchButton(bit: Int, down: Boolean) {
        if (down) {
            touchButtonsMask = touchButtonsMask or bit
        } else {
            touchButtonsMask = touchButtonsMask and bit.inv()
        }
        pushButtons()
    }

    // All native input mutations go through the single-thread ops executor in
    // submission order. A queued release therefore cannot overtake and erase
    // a newer press, and focus loss never blocks the UI on native locks.
    private fun runOnOps(action: (Long) -> Unit) {
        val handle = sessionHandle
        val executor = ops
        if (handle == 0L || executor == null) return
        runCatching { executor.execute { runCatching { action(handle) } } }
    }

    private fun pushButtons() {
        if (sessionHandle == 0L) return
        val active = inputEnabled && foreground && emulatorActive && !pausedByUser && !autoPaused
        val mask = if (active) {
            (touchButtonsMask or gamepadMask) and KEY_MASK
        } else {
            0
        }
        val extra = if (active) extraInputMask and EXTRA_INPUT_MASK else 0
        runOnOps { handle ->
            nativeSetButtons(handle, mask)
            nativeSetExtraInputs(handle, extra)
        }
    }

    private fun clearAndReleaseInputs() {
        touchButtonsMask = 0
        gamepadMask = 0
        extraInputMask = 0
        for (button in controlButtons) {
            button.isPressed = false
        }
        runOnOps { handle -> nativeReleaseInputs(handle) }
    }

    private fun onBottomScreenTouch(event: MotionEvent): Boolean {
        val handle = sessionHandle
        if (handle == 0L) return false
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                if (!inputEnabled || !foreground || !emulatorActive || pausedByUser || autoPaused) return true
                val view = bottomScreen
                val width = view.width
                val height = view.height
                if (width <= 0 || height <= 0 || event.x < 0f || event.y < 0f ||
                    event.x >= width || event.y >= height) {
                    runOnOps { h -> nativeSetTouch(h, false, 0, 0, 0) }
                    return true
                }
                val scale = minOf(width.toFloat() / FRAME_WIDTH, height.toFloat() / FRAME_HEIGHT)
                val displayedWidth = FRAME_WIDTH * scale
                val displayedHeight = FRAME_HEIGHT * scale
                val left = (width - displayedWidth) / 2f
                val top = (height - displayedHeight) / 2f
                val relativeX = event.x - left
                val relativeY = event.y - top
                if (relativeX < 0f || relativeY < 0f ||
                    relativeX >= displayedWidth || relativeY >= displayedHeight) {
                    runOnOps { h -> nativeSetTouch(h, false, 0, 0, 0) }
                    return true
                }
                val x = (relativeX / scale).toInt().coerceIn(0, FRAME_WIDTH - 1)
                val y = (relativeY / scale).toInt().coerceIn(0, FRAME_HEIGHT - 1)
                val pressure = (event.pressure * 255f).toInt().coerceIn(1, 255)
                runOnOps { h -> nativeSetTouch(h, true, x, y, pressure) }
                return true
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                if (inputEnabled) {
                    runOnOps { h -> nativeSetTouch(h, false, 0, 0, 0) }
                }
                return true
            }
            else -> return true
        }
    }

    override fun dispatchKeyEvent(event: KeyEvent): Boolean {
        if (!emulatorActive) return super.dispatchKeyEvent(event)
        val bit = keyBitForKeyCode(event.keyCode)
        val extraBit = if (bit == 0) extraBitForKeyCode(event.keyCode) else 0
        if (bit != 0 || extraBit != 0) {
            val down = event.action == KeyEvent.ACTION_DOWN
            val up = event.action == KeyEvent.ACTION_UP
            if (down || up) {
                // Ignore auto-repeat downs; the button is already held.
                if (down && event.repeatCount > 0) return true
                if (bit != 0) {
                    gamepadMask = if (down) gamepadMask or bit else gamepadMask and bit.inv()
                } else {
                    extraInputMask = if (down) extraInputMask or extraBit else extraInputMask and extraBit.inv()
                }
                pushButtons()
                return true
            }
        }
        return super.dispatchKeyEvent(event)
    }

    // Extra ARM7 EXTKEYIN host inputs (X, Y). These are not part of the GBA
    // KEYINPUT mask; nativeSetExtraInputs forwards them to Touchscreen.
    private fun extraBitForKeyCode(keyCode: Int): Int = when (keyCode) {
        KeyEvent.KEYCODE_BUTTON_X -> EXTRA_INPUT_X
        KeyEvent.KEYCODE_BUTTON_Y -> EXTRA_INPUT_Y
        else -> 0
    }

    private fun keyBitForKeyCode(keyCode: Int): Int = when (keyCode) {
        KeyEvent.KEYCODE_BUTTON_A, KeyEvent.KEYCODE_BUTTON_1 -> BUTTON_A
        KeyEvent.KEYCODE_BUTTON_B, KeyEvent.KEYCODE_BUTTON_2 -> BUTTON_B
        KeyEvent.KEYCODE_BUTTON_SELECT -> BUTTON_SELECT
        KeyEvent.KEYCODE_BUTTON_START -> BUTTON_START
        KeyEvent.KEYCODE_DPAD_RIGHT -> BUTTON_RIGHT
        KeyEvent.KEYCODE_DPAD_LEFT -> BUTTON_LEFT
        KeyEvent.KEYCODE_DPAD_UP -> BUTTON_UP
        KeyEvent.KEYCODE_DPAD_DOWN -> BUTTON_DOWN
        KeyEvent.KEYCODE_BUTTON_R1, KeyEvent.KEYCODE_BUTTON_R2 -> BUTTON_R
        KeyEvent.KEYCODE_BUTTON_L1, KeyEvent.KEYCODE_BUTTON_L2 -> BUTTON_L
        else -> 0
    }

    // --- Lifecycle -----------------------------------------------------------

    override fun onPause() {
        foreground = false
        super.onPause()
        onBackgrounded()
    }

    override fun onResume() {
        super.onResume()
        foreground = true
        resumeFromAutoPause()
        if (emulatorActive) {
            window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        }
    }

    private fun resumeFromAutoPause() {
        if (!emulatorActive || !foreground || !autoPaused || pausedByUser || operationInFlight) {
            return
        }
        val handle = sessionHandle
        val executor = ops
        if (handle == 0L || executor == null) return
        operationInFlight = true
        updateEmulatorControls()
        executor.execute {
            val code = nativeResume(handle)
            if (code == 0) {
                startAudioPlayback()
            }
            mainHandler.post {
                if (destroyed) return@post
                operationInFlight = false
                if (code == 0) {
                    autoPaused = false
                    inputEnabled = foreground
                    updateEmulatorControls()
                    scheduleFrame()
                    maybePauseIfBackgrounded()
                } else {
                    emuStatus.text = sessionErrorMessage(code)
                    updateEmulatorControls()
                }
            }
        }
    }

    private fun maybePauseIfBackgrounded() {
        if (!foreground && emulatorActive && !pausedByUser && !autoPaused && !operationInFlight) {
            pauseForBackground()
        }
    }

    private fun onBackgrounded() {
        if (!emulatorActive) return
        window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        inputEnabled = false
        clearAndReleaseInputs()
        stopFrameCallbacks()
        if (pausedByUser || operationInFlight) return
        pauseForBackground()
    }

    private fun pauseForBackground() {
        if (!emulatorActive || pausedByUser || autoPaused || operationInFlight) return
        val handle = sessionHandle
        val executor = ops
        if (handle == 0L || executor == null) return
        autoPaused = true
        operationInFlight = true
        updateEmulatorControls()
        executor.execute {
            stopAudioPlayback()
            val code = nativePause(handle)
            mainHandler.post {
                if (destroyed) return@post
                operationInFlight = false
                if (code != 0) {
                    autoPaused = false
                    emuStatus.text = sessionErrorMessage(code)
                    updateEmulatorControls()
                } else {
                    updateEmulatorControls()
                    // The activity may have returned to the foreground while
                    // the background pause was still finishing.
                    resumeFromAutoPause()
                }
            }
        }
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (!hasFocus) {
            inputEnabled = false
            clearAndReleaseInputs()
        } else if (emulatorActive && foreground && !pausedByUser && !autoPaused && !operationInFlight) {
            inputEnabled = true
            pushButtons()
        }
    }

    override fun onDestroy() {
        destroyed = true
        stopFrameCallbacks()
        inputEnabled = false
        touchButtonsMask = 0
        gamepadMask = 0
        extraInputMask = 0
        val executor = ops
        if (executor != null) {
            executor.execute {
                stopAudioPlayback()
                // Read the handle on the ops worker so it also catches a
                // session created by an acquire task that was already queued.
                val handle = sessionHandle
                sessionHandle = 0L
                if (handle != 0L) {
                    runCatching { nativeStop(handle) }
                    runCatching { nativeClearAudio(handle) }
                    runCatching { nativeDestroySession(handle) }
                }
            }
            executor.shutdown()
        }
        ops = null
        super.onDestroy()
    }

    override fun onBackPressed() {
        if (emulatorActive) {
            // Keep the session safe: leave to the loader only through Stop,
            // otherwise backgrounding is handled by onPause.
            onStopClicked()
            return
        }
        @Suppress("DEPRECATION")
        super.onBackPressed()
    }

    // --- Audio ---------------------------------------------------------------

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
    // dedicated thread. The emulation worker only pushes into the native
    // lock-free ring, so playback backpressure never stalls emulation.
    // Called only from the ops executor.
    private fun startAudioPlayback() {
        if (audioRunning) return
        val handle = sessionHandle
        if (handle == 0L) return
        val track = createAudioTrack(AUDIO_SAMPLE_RATE)
            ?: createAudioTrack(AUDIO_FALLBACK_SAMPLE_RATE)
            ?: return
        audioTrack = track
        audioRunning = true
        audioThread = Thread({
            val chunk = ShortArray(AUDIO_CHUNK_FRAMES * 2)
            try {
                while (audioRunning) {
                    val session = sessionHandle
                    if (session == 0L) break
                    val frames = runCatching {
                        nativeReadAudio(session, chunk, AUDIO_CHUNK_FRAMES)
                    }.getOrDefault(0)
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

    // Stops and joins the audio reader before the session is paused, stopped,
    // or destroyed so clearAudio()/destroy never race an active drain. Called
    // only from the ops executor.
    private fun stopAudioPlayback() {
        audioRunning = false
        val thread = audioThread
        audioThread = null
        val track = audioTrack
        audioTrack = null
        if (track != null) {
            runCatching {
                track.pause()
                track.flush()
                track.stop()
            }
        }
        if (thread != null) {
            thread.interrupt()
            runCatching { thread.join(AUDIO_JOIN_TIMEOUT_MS) }
        }
        if (track != null) {
            runCatching { track.release() }
        }
    }

    // --- Error text ----------------------------------------------------------

    private fun sessionErrorMessage(code: Int): String {
        val name = runCatching { nativeErrorName(code) }.getOrDefault("error-$code")
        return when (name) {
            "none" -> "Ready."
            "null-data" -> "The selected file could not be read."
            "empty-data" -> "The selected file is empty."
            "too-large" -> "The selected file is too large."
            "io-error" -> "The selected file could not be read. Check that it is still available."
            "rom-too-small" -> "That file is too small to be a Nintendo DS ROM."
            "rom-header-crc" ->
                "That ROM header checksum is invalid, so the file may be corrupt or unsupported."
            "rom-layout" -> "That ROM boot layout is invalid or unsupported."
            "firmware-wrong-size" -> "The firmware image must be exactly 256 KiB."
            "firmware-invalid" -> "The firmware image is not a valid Nintendo DS firmware."
            "bios7-wrong-size" -> "The ARM7 BIOS image must be exactly 16 KiB."
            "bios9-wrong-size" -> "The ARM9 BIOS image must be exactly 4 KiB."
            "key-table-wrong-size" -> "The key table must be exactly 4,168 bytes (0x1048)."
            "busy" -> "Stop the current session before changing files."
            "not-running" -> "The emulator is not running."
            "not-paused" -> "The emulator is not paused."
            "invalid-boot-mode" -> "That boot mode is not supported."
            "missing-firmware" -> "Select a 256 KiB firmware image before starting."
            "missing-bios" ->
                "Firmware boot needs both the ARM7 (16 KiB) and ARM9 (4 KiB) BIOS images."
            "missing-rom" -> "Select a Nintendo DS ROM before starting."
            "invalid-cartridge" -> "The selected ROM is not valid for booting."
            "boot-failed" -> "The emulator could not boot with these files."
            "thread-create-failed" -> "Could not start the emulation thread."
            else -> "Operation failed: $name."
        }
    }

    private external fun nativeVersion(): String
    private external fun nativeErrorName(code: Int): String
    private external fun nativeCreateSession(): Long
    private external fun nativeDestroySession(handle: Long)
    private external fun nativeLoadRom(handle: Long, fd: Int): Int
    private external fun nativeLoadFirmware(handle: Long, fd: Int): Int
    private external fun nativeLoadBios7(handle: Long, fd: Int): Int
    private external fun nativeLoadBios9(handle: Long, fd: Int): Int
    private external fun nativeLoadKeyTable(handle: Long, fd: Int): Int
    private external fun nativeAssetMask(handle: Long): Int
    private external fun nativeCheckBoot(handle: Long, firmwareBoot: Boolean): Int
    private external fun nativeStart(handle: Long, firmwareBoot: Boolean): Int
    private external fun nativePause(handle: Long): Int
    private external fun nativeResume(handle: Long): Int
    private external fun nativeStop(handle: Long): Int
    private external fun nativeFrameSequence(handle: Long): Long
    private external fun nativeCopyFrame(handle: Long, engine: Int, bitmap: Bitmap): Boolean
    private external fun nativeReadAudio(handle: Long, buffer: ShortArray, maxFrames: Int): Int
    private external fun nativeClearAudio(handle: Long)
    private external fun nativeSetButtons(handle: Long, pressedMask: Int)
    private external fun nativeSetExtraInputs(handle: Long, mask: Int)
    private external fun nativeSetTouch(handle: Long, active: Boolean, x: Int, y: Int, pressure: Int)
    private external fun nativeReleaseInputs(handle: Long)
    private external fun nativeFirmwareErrorName(handle: Long): String
    private external fun nativeBootStageName(handle: Long): String
    private external fun nativeBootErrorName(handle: Long): String

    private companion object {
        const val PREFS_NAME = "duet_loader"
        const val PREF_BOOT_DIRECT = "boot_direct"
        const val REQUEST_ROM = 1001
        const val REQUEST_FIRMWARE = 1002
        const val REQUEST_BIOS7 = 1003
        const val REQUEST_BIOS9 = 1004
        const val REQUEST_KEYTABLE = 1005
        const val REQUEST_ROM_FOLDER = 1006

        const val PREF_ROM_FOLDER_URI = "rom_folder_uri"
        const val PREF_ROM_FOLDER_NAME = "rom_folder_name"

        const val KIND_ROM = "rom"
        const val KIND_FIRMWARE = "firmware"
        const val KIND_BIOS7 = "bios7"
        const val KIND_BIOS9 = "bios9"
        const val KIND_KEYTABLE = "keytable"
        val ASSET_KINDS = arrayOf(KIND_ROM, KIND_FIRMWARE, KIND_BIOS7, KIND_BIOS9, KIND_KEYTABLE)
        val ROM_EXTENSIONS = setOf("nds", "srl", "dsi", "ids")

        // Must match nativeAssetMask() in native/src/jni.cpp.
        const val ASSET_ROM = 1
        const val ASSET_FIRMWARE = 2
        const val ASSET_BIOS7 = 4
        const val ASSET_BIOS9 = 8
        const val ASSET_KEYTABLE = 16

        // Must match SessionError in native/include/duet/system/session.h.
        const val SESSION_FIRMWARE_INVALID = 9
        const val SESSION_MISSING_FIRMWARE = 16
        const val SESSION_MISSING_BIOS = 17
        const val SESSION_MISSING_ROM = 18

        const val FRAME_WIDTH = 256
        const val FRAME_HEIGHT = 192
        const val ENGINE_A = 0
        const val ENGINE_B = 1

        const val KEY_MASK = 0x03FF
        const val BUTTON_A = 1 shl 0
        const val BUTTON_B = 1 shl 1
        const val BUTTON_SELECT = 1 shl 2
        const val BUTTON_START = 1 shl 3
        const val BUTTON_RIGHT = 1 shl 4
        const val BUTTON_LEFT = 1 shl 5
        const val BUTTON_UP = 1 shl 6
        const val BUTTON_DOWN = 1 shl 7
        const val BUTTON_R = 1 shl 8
        const val BUTTON_L = 1 shl 9
        // Must match EmulatorSession::kExtraInput* in session.h.
        const val EXTRA_INPUT_MASK = 0x0F
        const val EXTRA_INPUT_X = 1 shl 0
        const val EXTRA_INPUT_Y = 1 shl 1

        // The core mixes one stereo sample every 1024 master cycles:
        // 33513982 / 1024 = 32728.498 Hz. 32728 Hz is the nearest integer
        // AudioTrack rate; 32768 Hz is only a fallback for devices that reject
        // the hardware-derived rate.
        const val AUDIO_SAMPLE_RATE = 32728
        const val AUDIO_FALLBACK_SAMPLE_RATE = 32768
        const val AUDIO_CHUNK_FRAMES = 512
        const val AUDIO_IDLE_SLEEP_MS = 5L
        const val AUDIO_JOIN_TIMEOUT_MS = 2000L

        val COLOR_BACKGROUND = Color.rgb(15, 20, 25)
    }
}
