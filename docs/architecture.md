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

## Current implementation state (Milestone 1)

The first core module is in place: a platform-neutral CPU foundation shared by both processors. It implements the state and a focused instruction subset, not a complete CPU.

| Path | Responsibility |
|---|---|
| `native/include/duet/cpu/cpu.h` | Public CPU interface: `CpuModel`, `ProcessorMode`, `StepResult`, CPSR flag constants, the fetch-only `Bus`, and `Cpu`. |
| `native/src/cpu/cpu.cpp` | Reset, CPSR/SPSR masking, physical register banking, mode mapping, register/PC read and write rules, and `Cpu::step` fetch dispatch. |
| `native/src/cpu/arm.cpp` | ARM-state decode and execute (data processing, branches, `BX`, and ARM946E-S `BLX`/`CLZ`). |
| `native/src/cpu/thumb.cpp` | Thumb-state decode and execute for formats 1–5 (except `MUL`), 12, 13, 16, 18, and 19. |
| `native/src/cpu/alu.cpp` | Interpreter helpers: shifts and `RRX`, add-with-carry and overflow, condition evaluation, and `CLZ`. |
| `native/tests/` | Host-side unit tests for state, banking, flags, ARM/Thumb instructions, interworking, and unsupported encodings. |

Build layout in `native/CMakeLists.txt`:

- `duet_cpu` (static library) contains only the CPU sources and public headers. It does not include Android, JNI, or OS headers, and can be built on any host with a C++17 compiler.
- `duet_core` (shared library) is defined only for Android builds. It keeps `jni.cpp` and `version.cpp`, links `duet_cpu` and `log`, and remains the only JNI entry point. The app does not execute guest code yet.
- `duet_cpu_tests` is built only when `-DDUET_BUILD_TESTS=ON` and not for Android. CI runs it in the `cpu-tests` job.

Deliberate boundaries for this milestone:

- Execution is fetch-only. The `Bus` provides `read16`/`read32` for instruction fetch; there are no data accesses, MMIO, or memory regions yet.
- `Cpu` selects ARM7TDMI or ARM946E-S behavior through `CpuModel`. Format differences are gated explicitly (for example, Q-bit storage, `BLX`, and `CLZ` exist only on ARM946E-S).
- Unsupported encodings return `StepResult::Unimplemented` before mutating state or advancing the PC. Condition-failed ARM instructions are treated as NOPs and do advance.
- Exceptions and SWI, CP15/TCM/caches, cycle timing, and the machine/scheduler layer are out of scope and will be added behind this interface rather than inside the instruction decoders.
