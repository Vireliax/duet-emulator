# Architecture

This document records the boundaries for the foundation. It does not add emulator implementation. Decisions come from [PROJECT_REPORT.md](../PROJECT_REPORT.md); changes that contradict them need a written explanation.

## Dependency direction

```text
Android Kotlin shell ──JNI──┐
Future desktop shell ───────┤
                            ▼
                  Platform-neutral C++17 core
                  ├── machine + event scheduler
                  ├── ARM9 / ARM7 execution
                  ├── memory, DMA, IRQ, IPC, timers
                  ├── cartridge and I/O
                  ├── 2D / 3D video + software reference
                  ├── SPU / audio mixing
                  └── wireless radio model
                            │
               frame/audio buffers + input events
                            │
                  Platform render / audio adapters
```

The core must not include Android, JNI, Kotlin, JNIEnv, ANativeWindow, or UI headers. The Android-specific code belongs in `native/platform/android` when that layer is introduced. A future Windows frontend should be another adapter.

## Planned modules

| Area | Responsibility | Boundary rule |
|---|---|---|
| **Machine** | Master clock, event scheduler, CPU interleaving, reset, savestate orchestration. | Owns emulation time. No OS threads for individual CPUs. |
| **CPU** | ARM9 and ARM7 state, interpreters, and later JIT backends. | One execution interface; interpreter remains the correctness reference. |
| **Memory** | Address translation, RAM/VRAM/WRAM/TCM, MMIO, DMA, fastmem, code-cache invalidation. | CPU and DMA go through explicit bus interfaces. |
| **Video** | 2D engines, 3D geometry, software renderer, compositor, capture. | No frontend surface ownership; output is a core frame buffer. |
| **Audio** | SPU channels, capture, resampling. | Audio output is a consumer, not the emulation clock. |
| **Wireless** | Baseband/MAC state, virtual medium, frame timing. | No sockets in the radio model. |
| **Session** | Discovery, transport, host/client clock protocol. | No emulation state ownership; it schedules the machine through an interface. |
| **Platform** | JNI, Android lifecycle, permissions, storage, input, Oboe, Vulkan/GLES surfaces. | Thin; no emulation rules. |

## Threading and determinism

1. The emulation thread owns both CPUs, memory, and the scheduler.
2. Rendering or audio workers may be added later at explicit handoff points.
3. Guest-visible readbacks (display capture, texture reads) force rendering to a checkpoint.
4. Fast-forward, frameskip, and savestates are disabled when a synchronized wireless session requires a shared clock.
5. Instruction traces, input replay, and frame/audio hashes are designed in early so every optimization can be compared with the interpreter/software path.

## Performance-critical direction

The order is deliberate:

1. Correct interpreters and a software renderer.
2. Event-driven scheduling and lazy rendering behind observable checkpoints.
3. Fastmem and a simple block JIT for ARM64, ARM9 first.
4. NEON kernels and optional worker threads where profiling shows a gain.
5. Optional GPU-accelerated 3D behind the same conformance tests.
6. A separate x86-64 JIT only if/when Windows x64 becomes a target.

## Current foundation placeholder

`native/CMakeLists.txt` builds `libduet_core.so` with a version query only. It exists to prove the NDK, CMake, JNI, and APK path. It is not an emulator core and should be replaced incrementally by the real module structure.
