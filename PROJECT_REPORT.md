# Duet — Technical Feasibility Report

**Status:** initial research complete; this document is the technical foundation for the foundation stage. It was updated to reflect the decision to target Android first.

**Evidence date:** 27 December 2026.

## 1. Verdict

Duet is conditionally feasible as an original Nintendo DS emulator. It is a multi-stage systems project, not a conventional app. The highest-risk requirements are local wireless multiplayer, Download Play, and sustained performance on low-end Android hardware.

The selected approach is:

1. Build an accurate, deterministic, interpreted NTR-mode core first.
2. Use a software renderer as the correctness reference.
3. Add JIT, NEON, fastmem, GPU offload, and threading only after measurements justify them.
4. Treat wireless as a shared virtual medium with synchronized virtual time, not ordinary packet forwarding.
5. Target Android first. Keep OS dependencies out of the core so a Windows frontend can be added later.

Copying melonDS or DSperate code would make Duet a derivative under GPLv3. Duet therefore uses an independent design and implementation, with public references used for specifications, behavior, and test comparisons.

### Verified versus assumed

- **Verified:** the hardware platform, reference-project architectures, licenses, Android graphics requirements, and the existence of wireless/Download Play implementations in melonDS and DSperate.
- **Not yet verified:** Duet's own performance on target devices, stability of its proposed synchronization protocol, reliability of Android Wi-Fi, and Download Play compatibility. Each requires a prototype and recorded evidence.

## 2. Reference projects

| Project | Verified findings | What Duet takes from it |
|---|---|---|
| **DSperate** | GPLv3. ARM9/ARM7 interpreters and ARM-to-AArch64/ARM-to-ARMv7 recompilers, fastmem, event-bound CPU interleaving, software 2D/3D rendering, optional Vulkan/GLES 3D. Published builds target Linux ARM handhelds. Its LAN layer uses ENet, UDP discovery on port 7063, traffic on port 7064, and melonDS-compatible framing. It claims LAN multiplayer and Download Play across devices. | Evidence that a lean, software-first design can be fast on low-end ARM. Its private-platform and Linux orientation make it a reference, not a base. |
| **melonDS** | GPLv3. Accuracy-focused core with x86-64 and AArch64 JITs, fastmem, OpenGL compute-based 3D with software fallback, and same-process plus ENet LAN multiplayer. LAN traffic carries timestamps and uses CMD/reply/ACK frames with a 25 ms default receive timeout. | Best open reference for hardware behavior, test methodology, and separating the radio model from multiplayer transport. |
| **DraStic** | Closed source. Official documentation describes CPU-side DS 3D rendering, GPU use mainly for scaling/filtering, frameskip that skips drawing while preserving geometry processing, and multithreaded 3D that can introduce glitches. | Evidence that CPU rendering and careful deferral can outperform a naive GPU-first design on weak hardware. No code or binary is reused. |

DSperate's technique notes are secondary empirical evidence derived from observing a proprietary binary. They are useful for forming hypotheses, not as a normative hardware specification or a blueprint to copy.

## 3. Hardware Duet must emulate

| Subsystem | Nintendo DS / DS Lite | Primary difficulty |
|---|---|---|
| **CPU** | ARM946E-S (ARMv5TE, about 67 MHz) and ARM7TDMI (ARMv4T, about 33.5 MHz), with CP15, TCM, and caches on ARM9. | Flags, exceptions, Thumb interworking, CP15/TCM behavior, self-modifying code, and cycle accounting. The CPUs share memory and IPC and cannot be treated as independent threads. |
| **Memory and DMA** | 4 MB main RAM, banked WRAM, banked VRAM, TCM, I/O registers, cartridge space. | Region- and CPU-dependent latency, VRAM remapping, cache effects, and DMA timing. Fastmem must preserve these semantics. |
| **Timers and system control** | Per-CPU timers, IRQs, IPC FIFOs/sync, RTC, SPI devices, power management, touchscreen, microphone, cartridge interface. | One coherent clock and event model. |
| **Video** | Two 2D engines, one 3D geometry/raster engine, 656 KB VRAM, two 256x192 displays. | 3D depth ordering, translucency, shadows, edge marking, antialiasing, texture formats, and display capture do not map directly to ordinary GPU triangles. Mid-frame register changes and scanline effects complicate batching. |
| **Audio** | Sixteen channels, PCM/ADPCM/PSG/noise, capture units, microphone. | Accurate generation and resampling to the device rate without underruns on weak hardware. |
| **Wireless** | 802.11b baseband/RF hardware, local multiplayer, Download Play. | Polled, time-bounded exchanges. Ordinary LAN jitter can look like a radio error to the game. |

**Initial product scope:** NTR-mode DS/DS Lite only. Exclude DSi mode, DSiWare, cameras, online WFC, internet tunneling, and GBA slot peripherals. Add them only after the core and local wireless are dependable.

## 4. Recommended architecture

- **Platform-neutral C++17 core** behind a small C ABI.
- **Kotlin Android frontend** using JNI, safe file access, lifecycle handling, and Android audio/graphics surfaces.
- **Native core boundaries:** machine/scheduler, CPUs, memory/DMA, video, audio, cartridge/IO, wireless radio model, and savestates.
- **One master timeline measured in ARM9 cycles.** Both CPUs run until the next scheduled event. Timers, DMA completion, scanlines, IPC dependencies, and wireless events share one scheduler.
- **One emulation thread owns both CPUs.** Rendering workers and audio output may be asynchronous later, but CPU execution stays deterministic.
- **Lazy work with explicit checkpoints.** Batch rendering and derived state until a scanline, VBlank, guest readback, or display capture requires the result.
- **Software renderer is the oracle.** Vulkan and OpenGL ES are presentation backends first. GPU 3D is optional later and must pass the same tests as software rendering.
- **Frame-oriented boundary.** The core produces video, audio, and feedback; frontends never own emulation state. Savestates serialize the core but not transport objects.
- **Determinism is testable.** Instruction traces, input replay, frame hashes, audio hashes, and headless execution are core features.

### CPU and memory direction

Start with interpreters for both CPUs. Add an ARM64 JIT for ARM9 first, then ARM7, keeping an interpreter as the differential-test reference. Use one-pass block compilation, direct block linking, an inline indirect-branch cache, fastmem, cycle countdowns, and mapping of guest flags to host flags before considering a more complex optimizing IR. AArch64 has NEON by definition. A future Windows x64 frontend will require its own JIT backend or a clearly documented interpreter fallback.

### Graphics, audio, and platform choices

| Area | Decision |
|---|---|
| Software rendering | Native-resolution 2D and 3D software renderer first; SIMD kernels where measurements justify them. |
| GPU path | Vulkan presentation first, OpenGL ES 3.x fallback on Android. GPU-accelerated 3D is a later, separately tested renderer. |
| Audio | Oboe on Android, fed from a buffer; audio is not the master clock. |
| Android build | Gradle, Android NDK, CMake, `arm64-v8a` first. |
| JIT memory | W^X-safe allocation, correct instruction-cache flushing, and no 4 KB page-size assumptions. |
| Future desktop | A separate C++ shell can use the same core and a Vulkan renderer without core changes. |

## 5. Local wireless and Download Play

DS local multiplayer uses a PCF-like polling scheme: the game host sends a frame, clients answer in assigned windows, and a missing reply may be treated as a radio error. Public maintainer explanations describe the useful radio-level tolerance as very small. The emulator must therefore provide consistent virtual radio timing while hiding real-network jitter.

### Proposed design

1. **Virtual radio medium in the core:** model beacons, polled transfers, CMD/reply/ACK frames, channel occupancy, and timestamps in virtual time.
2. **Synchronized session outside the core:** one participant is the session leader and publishes a shared virtual clock and a committed horizon. Peers send timestamped wireless frames, hold or advance their emulated clocks within that horizon, and pause on underrun.
3. **Transport split:** reliable ordering for join, player-list, and configuration messages; a latency-oriented channel for timing-sensitive frames. ENet or a small UDP protocol is sufficient. TCP is a poor fit for the timing-sensitive traffic.
4. **Discovery:** UDP broadcast plus manual address entry as a fallback. On Android, account for multicast/broadcast filtering and current local-network permissions.
5. **Session rules:** fast-forward, frameskip, and savestates are disabled while a live session requires a shared clock.

### Constraints

- melonDS' own documentation recommends wired Ethernet and warns that Wi-Fi and VPN/tunnel connections are generally unsuitable. Android phones may therefore need USB-C Ethernet for dependable play. Phone Wi-Fi is best-effort.
- Duet must not promise interoperability with a real DS, melonDS, or DSperate. Compatibility with those implementations is a separate project.
- No internet matchmaking, cloud infrastructure, or dedicated servers are planned.

### Download Play

Download Play is a use case of the same wireless stack. It requires firmware boot with a user-supplied BIOS/firmware dump (or a very large high-level reimplementation), complete enough wireless emulation to serve a demo image, and correct launch/reset of the downloaded program. melonDS supports Download Play with original firmware and DSperate claims it over LAN, so it is demonstrated as achievable, but Duet's version remains unproven and should be scheduled after basic synchronized multiplayer.

## 6. Performance policy

Performance is a defining feature, but every optimization needs evidence.

- Correct interpreter before JIT; software renderer before GPU 3D.
- Measure consistent FPS, frame-time percentiles, frame pacing, CPU usage, memory, and thermal behavior where the platform exposes it.
- Compare low-end, mid-range, and high-end Android classes, not one handset.
- Evaluate sustained sessions and battery/thermal throttling, not only cold benchmarks.
- Avoid per-title hacks that trade compatibility for an artificial FPS gain.
- Never make a settings change the default until it passes the same correctness suite as the reference path.

Details and the proposed metric definitions are in [docs/performance.md](docs/performance.md).

## 7. Licensing and clean-room policy

- Duet is **GPL-3.0-or-later**.
- melonDS and DSperate are GPLv3; DraStic is proprietary. Their implementations must not be copied.
- GPLv3 lets Duet share knowledge and, only with explicit maintainer approval and provenance, compatible code. It does not permit copying proprietary code, stripping notices, or incorporating GPL-incompatible dependencies.
- Public distribution requires source availability for binaries and keeps derivative emulator improvements open.
- BIOS, firmware, commercial ROMs, and unauthorized test-ROM binaries are never distributed by the project.
- Suitable permissive dependencies include ENet (MIT), Oboe (Apache-2.0), and Vulkan-Headers (Apache-2.0). Any dependency addition requires a license review.
- GBATEK is a key hardware reference; its text should not be copied wholesale without confirming redistribution terms.

## 8. Testing and references

| Purpose | Resource |
|---|---|
| CPU correctness | armwrestler, arm7wrestler, Rockwrestler, StrikerX3/nds-tests |
| Timing and system behavior | NTR Aging, Timing MEGA test; see the NDS Tests emulation wiki |
| 3D rasterization | Polyrastertest (MIT) |
| Hardware reference | GBATEK; Akkit DS Wi-Fi hardware reference |
| Reference behavior | melonDS, plus real hardware where available |
| Platform requirements | Android Developers: Vulkan guidance, Wi-Fi permissions, local-network discovery, W^X/JIT memory |

Duet should build its own automated suite: interpreter-versus-JIT differential tests, seeded instruction tests, deterministic input replays with frame/audio hashes, public test-ROM runs, reference-emulator comparisons, and transport fault-injection tests for delay, jitter, loss, and reordering.

## 9. Roadmap

Timelines assume a small experienced team and are order-of-magnitude estimates.

| Phase | Deliverable | Gate |
|---|---|---|
| **0. Foundation** | License, repository, CI, Android shell, native build path, documentation. | Reproducible debug APK from CI. |
| **1. NTR machine core** | Interpreters, memory, DMA, timers, IRQ/IPC, cartridge direct boot, 2D, basic 3D, SPU, headless harness. | CPU test ROMs pass; homebrew and a small commercial smoke set boot with video and audio. |
| **2. Usable Android alpha** | Firmware boot, fuller 3D, audio, input, saves/states, Android UI and rendering. | Matching output across paths; compatibility and performance results are tracked. |
| **3. Performance** | ARM64 JIT, fastmem, SIMD renderer kernels, optional workers, benchmark framework. | Measured budgets on named hardware classes with no interpreter regressions. |
| **4. Local wireless** | Virtual radio, discovery, host/client sync, wired two-player LAN, then Download Play and larger sessions. | Repeated two-player Windows/Android or Android/Android sessions over wired LAN; Download Play success rate recorded. |
| **5. Hardening** | Compatibility, Android Wi-Fi tuning, thermal/battery work, diagnostics. | Stable criteria based on device coverage and game-hours. |

Immediate engineering spikes after foundation: CPU/timing harness, software-rendered 3D comparison, and synthetic LAN clock-sync measurements. These are intentionally not part of the foundation stage.
