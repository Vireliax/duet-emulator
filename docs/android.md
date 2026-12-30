# Android integration (Milestone 12)

This document describes how the Android shell (`app/src/main/java/dev/duet/emulator/MainActivity.kt`), the JNI adapter (`native/src/jni.cpp`), and the platform-neutral `EmulatorSession` (see [docs/execution.md](execution.md)) fit together. Duet still bundles no ROMs, BIOS images, firmware, or keys; every file is supplied by the user through Android's document picker.

## Responsibilities and boundaries

- **Core (`duet_system`):** `EmulatorSession` owns the `Machine`, the continuous worker thread, frame staging, audio ring, and input state. It has no Android, JNI, file I/O, or UI dependencies.
- **JNI (`native/src/jni.cpp`):** a thin Android adapter. It reads asset file descriptors, keeps ROM storage alive (read-only `mmap` where possible), exposes a single process-wide session handle, copies staged frames into a Bitmap, drains audio into a `short[]`, and forwards input/diagnostics.
- **Activity (`MainActivity.kt`):** owns the loader and emulator views, SAF pickers, SharedPreferences, the frame callbacks, the `AudioTrack` reader thread, and lifecycle/input policy. All file reads, session control (start/pause/resume/stop/acquire/destroy), and audio teardown run on a single background executor named `duet-ops`; the UI thread never waits on native locks, boot, or worker joins.

## JNI ownership and threading

- `gSessionMutex` plus one `gSession` pointer enforce one native session per process. Every JNI handle call locks the mutex, validates the handle against `gSession`, and returns an error/0 for stale handles. The emulation worker never takes this mutex, so frame/audio production cannot deadlock against lifecycle calls.
- `nativeCreateSession()` returns 0 while a session already exists; `nativeDestroySession(handle)` clears `gSession`, stops/joins the session worker (destroying the `EmulatorSession`), and only then unmaps/retains ROM storage. `nativeReadAudio`, `nativeCopyFrame`, and other UI/audio-thread calls are serialised with destroy by the same mutex.
- Asset loads use the caller's file descriptor: `nativeLoadRom(handle, fd)`. For a regular file, the adapter `mmap`s the descriptor read-only (`PROT_READ`, `MAP_PRIVATE`) and passes the mapping to `EmulatorSession::loadRom()` as a non-owning view, so a typical SAF ROM is mounted without copying the whole image. Providers that cannot be mapped/non-regular descriptors are read once into an owned heap buffer as a fallback. If validation fails, the temporary mapping/buffer is released and the previous ROM (if any) stays valid until a successful replacement takes ownership.
- `nativeCopyFrame(handle, engine, bitmap)` validates the target as 256x192 `ARGB_8888`, locks its pixels, copies the staged Engine A (0) or Engine B (1) frame with an R/B swap into Android's RGBA byte order, and unlocks. `nativeFrameSequence` lets the UI skip copies when no new frame arrived.

## Loader flow

- The loader offers four user-supplied inputs: ROM, firmware (256 KiB), ARM7 BIOS (16 KiB), and ARM9 BIOS (4 KiB), plus a firmware-boot/direct-boot radio choice. Each Choose button launches `Intent.ACTION_OPEN_DOCUMENT` (`CATEGORY_OPENABLE`, `*/*`, read + persistable permissions). On result, loading runs entirely on `duet-ops`: it requests a persistable read permission when the provider allows it, queries the display name, opens `contentResolver.openFileDescriptor(uri, "r")`, and calls the matching native loader. No provider query or file read happens on the UI thread.
- Successful choices persist the URI, display name, and boot mode in SharedPreferences (`duet_loader`). Persisted files are restored automatically on next launch; an entry that fails to restore is removed and the loader asks the user to choose it again. Some providers grant only one-off read access; those files work for the current launch but cannot be restored later.
- After each load or boot-mode change, a loader refresh runs `nativeAssetMask()` and `nativeCheckBoot()` on `duet-ops` and posts the result to the UI. The Start button is enabled only when `checkBoot` returns 0 (firmware boot: firmware + both BIOS images, optional ROM; direct boot: firmware + validated ROM) and no operation is in flight. Error text maps stable `SessionError` names to plain explanations; firmware validation failures append `nativeFirmwareErrorName()`, and failed starts append boot stage/boot error names.
- Session acquisition is asynchronous. On launch the activity asks `duet-ops` to create the session; if a previous activity instance's cleanup is still queued, it retries briefly (up to about one second) instead of blocking the UI. If a session still cannot be created, the loader reports that another Duet session is active.
- No ROM/firmware/BIOS/key files are bundled. Direct boot still copies raw cartridge binaries without KEY1 secure-area decryption; firmware boot relies on the user-supplied BIOS.

## Emulator presentation and audio

- The emulator view has a status bar (Pause/Resume, Stop), a top `ImageView` showing Engine A, a bottom `ImageView` showing Engine B (both `FIT_CENTER`, 256x192 reusable `Bitmap`s), and two rows of on-screen controls. A `Choreographer` vsync callback checks `nativeFrameSequence()` and copies both engines only when a new frame exists. Frame pacing comes from the core's own VBlank point and wall-clock pacing; the UI never steps the machine.
- Audio playback starts after a successful Start/Resume on `duet-ops`: an `AudioTrack` in streaming mode is created at 32,728 Hz (the closest integer rate to the core's 32,728.498 Hz output grid) and retried once at 32,768 Hz if the device rejects the rate/track; the buffer is at least four 512-frame chunks. A dedicated daemon thread reads 512-frame chunks from `nativeReadAudio`, sleeps briefly when no frames are available (underrun), and writes with blocking mode. The core's worker only pushes into the lock-free ring, so a slow audio device drops newest frames instead of stalling emulation.
- Before any pause, stop, or destroy, `stopAudioPlayback()` runs on `duet-ops`: it clears the running flag, pauses/flushes/stops the track to unblock a pending write, interrupts and joins the reader (2 s timeout), and releases the track. Only after that are `nativeClearAudio`/`nativeStop`/`nativeDestroySession` called, so ring clearing never races an active drain.

## Input

- **On-screen controls:** L, R, Select, Start, Up, Down, Left, Right, B, A map to the DS keypad bits (A=bit 0, B=1, Select=2, Start=3, Right=4, Left=5, Up=6, Down=7, R=8, L=9). Press/release updates a pressed mask and calls `nativeSetButtons()`; the core still drives `KEYINPUT` active-low.
- **Gamepad/keys:** `dispatchKeyEvent` maps `KEYCODE_BUTTON_A`/`BUTTON_1`, `BUTTON_B`/`BUTTON_2`, `BUTTON_SELECT`, `BUTTON_START`, D-pad up/down/left/right, `BUTTON_R1`/`R2` to R, and `BUTTON_L1`/`L2` to L while the emulator is active; auto-repeat downs are ignored. A second padded mask combines with on-screen buttons.
- **Touch:** touches on the bottom `ImageView` are mapped from the view's `FIT_CENTER` displayed rectangle (letterboxing included) to DS coordinates 0..255 x 0..191 and sent with `nativeSetTouch()`; outside the displayed image or on cancel/up, touch is released. The session clamps stored coordinates to frame bounds. **The core has no TSC2046 touchscreen SPI peripheral yet** (SPI device 2 returns `0xFF`), so no guest code can read these coordinates until that hardware is added; this is a documented limitation, not a working touchscreen.
- Inputs are released on pause, stop, background, and window-focus loss; the release is queued on `duet-ops` so focus loss never blocks the UI on native state. All native input mutations (buttons, touch, release) are submitted to the single-thread `duet-ops` executor in order, so a queued release cannot overtake and erase a newer press after focus returns. Input is ignored while paused, backgrounded, or not running.

## Lifecycle

- The manifest declares `configChanges` for orientation, screen size/layout, keyboard/navigation, and UI mode, so rotation and resizing do not recreate the activity or tear down a running session.
- `onPause()` marks the activity backgrounded, clears keep-screen-on, disables/releases inputs, stops frame callbacks, and auto-pauses a running session unless the user already paused or an operation is in flight. `onResume()` marks it foreground, re-enables keep-screen-on, and automatically resumes a background-paused session (unless the user paused it); if the activity returns while a background pause is still finishing, the pause completion triggers the resume.
- User Pause stops audio and pauses the session; Resume restarts audio and frame callbacks; Stop stops audio, calls `nativeStop`, releases inputs, clears audio, resets flags, clears keep-screen-on, and returns to the loader. Back while the emulator is active behaves like Stop; back on the loader finishes the activity.
- `onDestroy()` marks the activity destroyed, stops frame callbacks, queues audio teardown plus read-handle/stop/clear-audio/destroy on `duet-ops` (reading the handle on that worker also catches a session created by an already-queued acquire), shuts the executor down, and then calls `super.onDestroy()`. The audio thread is never left running against a destroyed session.

## Limitations and verification

- No commercial game has been shown to boot or run; host tests and Android CI use synthetic fixtures or simply compile/link the debug APK. No Android device or emulator run is claimed here.
- The touchscreen peripheral (TSC2046) is not implemented; touch coordinates are stored only. Save states, fast-forward, controller remapping UI, and multi-session support are not provided. One session is allowed per process.
- The debug APK is built by the Android CI `build-debug` job (JDK 17, Android SDK platform/build-tools 35, NDK 27.0.12077973, CMake 3.22.1); the `cpu-tests` job runs all eight host suites.
