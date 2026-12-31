# Continuous emulation session (Milestones 12-13)

This document is the reference for `duet::system::EmulatorSession`, the platform-neutral layer that turns the deterministic `Machine` timeline into a continuous, controllable emulator without adding a second scheduler. The Android shell and JNI adapter (see [docs/android.md](android.md)) are thin wrappers around this API.

## Boundaries

- `native/include/duet/system/session.h` and `native/src/system/session.cpp` live in `duet_system`. They contain no Android, JNI, Kotlin, UI, or host file-I/O code.
- The session owns one `Machine` and attaches itself as both its `FrameSink` and `AudioSink`. The existing master clock, timers, display timing, DMA, Game Card, sound mixing, and VBlank frame render/delivery remain the only emulation timeline.
- ROM bytes are not copied into the core: `loadRom()` validates and stores a non-owning view, and the caller (the Android JNI layer) keeps the storage alive until `clearRom()` or session destruction. Firmware and BIOS images are copied once by the existing `Machine`/`MemoryBus` loaders.
- Portable OS primitives (thread, mutex, condition variable, monotonic time) are implemented inside `session.cpp` using Win32 APIs on Windows and pthreads/`clock_gettime` elsewhere. The public CMake target links `Threads::Threads`. No OS threading is introduced into CPU or device code.

## State model and API

`EmulatorSession::State` is `Idle -> Running <-> Paused -> Idle`. All state transitions are guarded by the session's implementation; `state()`/isRunning() read an atomic snapshot.

| Group | Methods | Contract |
|---|---|---|
| Assets (only while `Idle`) | `loadRom`, `clearRom`, `loadFirmware`, `clearFirmware`, `loadArm7Bios`, `loadArm9Bios`, `loadKeyTable`, `clearKeyTable`, `hasRom`, `hasFirmware`, `hasArm7Bios`, `hasArm9Bios`, `hasKeyTable`, `lastFirmwareError` | Any asset call while Running/Paused returns `Busy` (clear calls are ignored). A rejected load leaves the previous asset in place. ROM validation shares `validateCartridgeForBoot()` with boot: size > 0, <= 512 MiB, header CRC at `0x15E`, and ARM9/ARM7 load/entry layout. Firmware must be exactly 256 KiB and pass `Firmware` validation; ARM7/ARM9 BIOS must be exactly 16 KiB/4 KiB. The optional key table must be exactly `0x1048` bytes (`NullData`/`KeyTableWrongSize` otherwise); it is copied into the machine's Game Card controller and retained across stop/reset. Direct boot uses it to decrypt an encrypted secure area, while firmware boot relies on the BIOS. |
| Boot and run | `checkBoot(BootMode)`, `start(BootMode)`, `pause()`, `resume()`, `stop()`, `bootMode()`, `bootStage()`, `bootError()` | `checkBoot` is read-only. Firmware boot requires firmware and both BIOS images; a loaded ROM is validated if present. Direct boot requires firmware and a validated ROM. `start` re-checks, mounts the ROM (or unmounts when absent), calls `Machine::bootFirmware()` or `Machine::bootDirect()`, and leaves the machine untouched on validation failure. `pause()` parks the worker between slices and clears held inputs; `resume()` restarts pacing; `stop()` joins the worker, releases inputs, resets the machine, and invalidates staged frames while keeping assets. |
| Video | `onFrame`, `frameSequence()`, `copyFrame(engine, dest, stridePixels, convertToAndroidRgba)` | At the existing VBlank point `onFrame()` copies the primary Engine A frame and `engineBFrameBuffer()` into two reusable 256x192 staging buffers under a frame mutex and increments `frameSequence`. `copyFrame` supports `Renderer::kEngineA`/`kEngineB`, requires stride >= 256, copies row by row, optionally swaps red and blue channels for Android `ARGB_8888` byte order, and returns `false` before any frame or after start/stop invalidation. No per-frame heap allocation occurs. |
| Audio | `onAudioFrame`, `drainAudio`, `clearAudio()`, `droppedAudioFrames()` | The sink pushes stereo frames into a fixed 16,384-frame lock-free SPSC ring (worker producer, one platform consumer). A full ring drops the newest frame and increments the drop counter; the worker never blocks. `drainAudio()` returns up to `maxFrames` interleaved signed 16-bit L/R pairs. `clearAudio()` resets ring indices and the drop counter and is only valid while the worker is paused/stopped and no drain is active. |
| Input | `setButtons(mask)`, `setTouch(active, x, y, pressure = 128)`, `setExtraInputs(mask)`, `releaseInputs()`, `keyInput()`, `touchActive()`, `touchX()`, `touchY()`, `touchPressure()`, `extraInputs()` | `mask` bit i means button i held (`Keypad::Button` A=0 through L=9); only bits 9:0 are kept. The worker applies the pending mask, touch state, and extra-input mask atomically at its next slice boundary; `Keypad` keeps its active-low `KEYINPUT` encoding (`keyInput()` returns the applied active-low value, `0x03FF` with nothing held). Touch coordinates are clamped to 0..255 / 0..191 and forwarded with the pressure hint (1..255; 0 becomes 1 while active; release keeps the last pressure reading) to the TSC2046 controller on SPI device 2, where guest code reads X/Y/Z1/Z2 and `EXTKEYIN` pen-down. Extra inputs are host-only `EXTKEYIN` flags (`kExtraInputX`/`kExtraInputY`/`kExtraInputDebug`/`kExtraInputHingeClosed`, mask `0x0F`): they are independent of `KEYINPUT` and clear `EXTKEYIN` bits 0/1/3 or set bit 7; `extraInputs()` returns the mask last applied by the worker (0 before start and after pause/stop/release). Pause and stop clear pending inputs, release the touch (the last applied pressure reading is kept), and clear applied extra inputs; `start()` releases inputs and resets the applied pressure to 128. |
| Errors | `SessionError`, `sessionErrorName()` | Stable codes/names listed in `session.h`; asset validation maps to the specific ROM/firmware/BIOS codes, lifecycle misuse to `Busy`/`NotRunning`/`NotPaused`, and boot failures to the corresponding missing/invalid/boot-failed code. |

## Worker loop and pacing

- One worker thread calls `Machine::runMasterCycles(kSliceCycles)` where `kSliceCycles = kMasterClockHz / 500` (about 67,027 cycles, or about 2 ms of DS master time). Between slices it applies pending input and checks pause/stop requests.
- Wall-clock pacing uses a monotonic clock. Slices are scheduled every `kSliceNanoseconds`; if the host falls more than 100 ms behind the deadline, the deadline resets to "now" (a catch-up cap) instead of fast-forwarding without limit. `resume()` and `start()` reset pacing.
- `pause()` increments a pause epoch and sets a request, wakes the worker, and waits until the worker has acknowledged an epoch at least as new as the request. The worker finishes the current slice, clears input in the machine, records the current pause epoch, and waits on a condition variable. Because acknowledgement is epoch-based, a pause issued immediately after `resume()` (before the parked worker wakes) is still acknowledged instead of being lost. `stop()` sets the stop request, joins the thread, then resets the machine and clears staged frame/audio state.
- Deterministic scheduling inside the machine is unchanged: splitting execution across slices does not change machine semantics, because each slice is just another `runMasterCycles()` call on the same timeline. Wall-clock pacing only controls when slices run; it does not alter cycle counts, timers, or event order.

## Failure behavior and diagnostics

- `checkBoot()` performs no mutation. `start()` only mounts/boots after `checkBoot()` succeeds, so a failed start does not leave a half-mounted cartridge or a partially reset machine; if thread creation fails, state returns to `Idle` and the machine is reset.
- After a failed start, `bootStage()`/`bootError()` retain the existing `BootController` diagnostics, and `lastFirmwareError()` exposes `Firmware::validationError()` for firmware problems.
- A session operation never calls back into Android/JNI. The Android adapter serialises its own handle calls with a separate mutex that the worker never takes, and stops/joins the audio drain before clearing audio or destroying the session.

## Tests (Milestones 12-13)

`duet_session_tests` (synthetic fixtures only, no copyrighted files) covers:

- ROM, firmware, and BIOS loading/validation, size/CRC/layout failures, and unchanged-asset behavior;
- `checkBoot` for firmware and direct boot, missing assets, invalid cartridges, and `start()` mapping of boot failures;
- key-table validation (`NullData`, `KeyTableWrongSize` for zero/short/long data), idle-only loading/clearing, retention across stop/reset, and touch pressure forwarding/clamping/release/pause behavior (Milestone 13);
- extra-input masking (`kExtraInputMask`), host-only flag application, and clearing on pause/stop/start/release;
- continuous execution across slices, multi-frame Engine A/Engine B staging, `copyFrame` stride/conversion checks, and frame invalidation on stop;
- pause/resume/stop, input application/release, pause clearing keypad state, touch clamping/state;
- repeated start/stop cycles, audio ring drain/drop/clear behavior, and clean worker shutdown;
- error-code ordering and stable names.

Thread-safety is exercised with real host threads; the tests use synthetic ROM/firmware/BIOS images and do not demonstrate commercial-game compatibility. The Android JNI and Kotlin layers are compiled by the Android CI debug-APK job.

## Known limitations

- Touch coordinates and pressure are forwarded to the emulated TSC2046 controller and are observable by guest code through SPI device 2 and `EXTKEYIN`, but the controller has no analogue settling/debounce delay, fixed battery/temperature/AUX channels, and does not raise a guest interrupt. Host-only extra inputs (`X`/`Y`/`DEBUG`/hinge) are exposed through `setExtraInputs()` and are not mapped from `KEYINPUT`; the session does not model a hardware hinge sensor. Encrypted direct boot requires a user-supplied key table; a failed or missing-key-table decryption leaves the secure area untouched and is not surfaced as a boot error.
- Save states, JIT, online multiplayer, fast-forward/frame-skip, firmware/cartridge menus, 3D, and sound/display capture remain out of scope. Concrete save chips exist in the core but the session has no save-chip selection, save-data loading, or `BackupStorage`/file persistence wiring yet; Powerman's registers exist without engine gating.
- Frame presentation remains a per-engine VBlank snapshot; the session stages two frames (Engine A and Engine B) and does not composite them into one surface.
- Audio uses the existing fixed output grid (one stereo frame per 1024 master cycles, about 32,728.5 Hz); the Android layer requests the nearest integer sample rate and falls back to 32,768 Hz when needed, which runs slightly fast rather than resampling. Underruns drop the newest frame in the ring; the session does not block emulation to wait for the audio device.
