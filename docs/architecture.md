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

## Current implementation state (Milestones 1–2)

Two core modules are in place: a platform-neutral CPU interpreter foundation shared by both processors, and the first shared memory bus. They implement a focused instruction subset and a small part of the DS memory map, not a complete CPU or machine.

| Path | Responsibility |
|---|---|
| `native/include/duet/cpu/cpu.h` | Public CPU interface: `CpuModel`, `ProcessorMode`, `StepResult`, CPSR flag constants, the CPU-aware `Bus` interface, and `Cpu`. |
| `native/src/cpu/cpu.cpp` | Reset, CPSR/SPSR masking, physical register banking, mode mapping, register/PC read and write rules, and `Cpu::step` fetch dispatch. |
| `native/src/cpu/arm.cpp` | ARM-state decode and execute: data processing, branches, `BX`, ARM946E-S `BLX`/`CLZ`, single data transfer, and halfword/signed transfers. |
| `native/src/cpu/thumb.cpp` | Thumb-state decode and execute for formats 1–11 (except `MUL`), 12, 13, 16, 18, and 19. |
| `native/src/cpu/alu.cpp` | Interpreter helpers: shifts and `RRX`, add-with-carry and overflow, condition evaluation, and `CLZ`. |
| `native/include/duet/memory/memory_bus.h`, `native/src/memory/memory_bus.cpp` | `duet::memory::MemoryBus`: main RAM, shared WRAM with `WRAMCNT`, ARM7 private WRAM. |
| `native/tests/` | Host-side unit tests for state, banking, flags, ARM/Thumb instructions, interworking, unsupported encodings, the memory map, and CPU data accesses. |

Build layout in `native/CMakeLists.txt`:

- `duet_cpu` (static library) contains only the CPU sources and public headers. It does not include Android, JNI, or OS headers, and can be built on any host with a C++17 compiler.
- `duet_memory` (static library) contains `MemoryBus` and depends only on the `duet_cpu` public headers. It has no Android, JNI, or OS dependencies either.
- `duet_core` (shared library) is defined only for Android builds. It keeps `jni.cpp` and `version.cpp`, links `duet_cpu`, `duet_memory`, and `log`, and remains the only JNI entry point. The app does not execute guest code yet.
- `duet_cpu_tests`, `duet_memory_tests`, and `duet_cpu_memory_tests` are built only when `-DDUET_BUILD_TESTS=ON` and not for Android. CI runs all three in the `cpu-tests` job.

### Bus interface

`cpu::Bus` is the only way a CPU reaches memory:

- `fetch16`/`fetch32` read instruction halfwords and words.
- `read8`/`read16`/`read32` and `write8`/`write16`/`write32` are data accesses.
- Every call names the initiating `CpuModel`, because the DS memory map is CPU-dependent: the same address can decode to shared WRAM on ARM9 and to private WRAM on ARM7.
- The primitives require natural alignment (halfword accesses need bit 0 clear, word accesses need bits 1:0 clear). A misaligned call is rejected and the CPU must never issue one: in ARM state it pre-aligns or rotates where the architecture says so, and it refuses UNPREDICTABLE unaligned transfers.
- A method returns `false` when the access is unmapped or otherwise rejected; a failed read leaves the output untouched. Each successful call transfers the full width or changes nothing.
- `Cpu::step(Bus&)` fetches through the bus and returns `StepResult::Ok`, `StepResult::Unimplemented`, or `StepResult::DataFault`. Both error results are atomic: no register, flag, PC, or memory change. Fetch and data reads currently use the same decode path (no separate instruction/data paths for ARM9 caches or TCM yet).

### Memory map (`duet::memory::MemoryBus`)

All regions start zeroed. That is an emulator choice for determinism, not a hardware claim: real RAM contents are undefined at power-on.

| Region | ARM9 | ARM7 | Notes |
|---|---|---|---|
| Main RAM | `0x02000000–0x02FFFFFF` | same | 4 MiB, mirrored every 4 MiB on both CPUs. |
| Shared WRAM window | `0x03000000–0x03FFFFFF` | `0x03000000–0x037FFFFF` | Two 16 KiB banks, allocated by `WRAMCNT`, mirrored over the allocated size across each CPU's window. |
| ARM7 private WRAM | not visible (that range is shared WRAM) | `0x03800000–0x03FFFFFF` | 64 KiB, mirrored every 64 KiB, invisible to ARM9. |
| `WRAMCNT` | `0x04000247` | unmapped | ARM9-only 8-bit read/write register; bits 1:0 are used. |

`WRAMCNT` allocation:

| Value | ARM9 | ARM7 |
|---|---|---|
| 0 | Both banks (32 KiB) | None: the ARM7 shared window mirrors its 64 KiB private WRAM. |
| 1 | Upper bank (16 KiB) | Lower bank (16 KiB) |
| 2 | Lower bank (16 KiB) | Upper bank (16 KiB) |
| 3 | None: every ARM9 shared-window access fails. | Both banks (32 KiB) |

On ARM9, `0x03800000–0x03FFFFFF` is part of the mirrored shared-WRAM window (it fails when ARM9 has 0 KiB allocated); on ARM7 the same addresses are private WRAM. `WRAMCNT` reads return the stored 2-bit value; bits 7:2 are ignored and read as zero. Only an 8-bit access at exactly `0x04000247` from ARM9 reaches it; 16/32-bit accesses at that address and every ARM7 access fail. The register resets to 0, which is an emulator choice because hardware power-up state is not treated as fixed here. Host code can also use `MemoryBus::setWramControl()` and `wramControl()`.

Everything else is unmapped and every access fails: BIOS, TCM, palette RAM, VRAM, OAM, the GBA slot, game-card ROM, and all other I/O registers. This is an explicit emulator boundary for this milestone, not a claim that the hardware ignores those addresses. Bus faults are returned to the CPU as `StepResult::DataFault`; there is no exception vectoring yet.

### CPU data access rules

- **Condition-failed ARM instructions** are NOPs: they advance the PC and never touch the bus.
- **ARM single data transfer** covers all addressing-mode-2 forms: immediate offsets, register offsets with immediate shifts (including `LSR #32`, `ASR #32`, and `RRX` using the current C flag), pre- and post-indexing, up and down, and writeback. Post-indexed forms (`P = 0`) always write back; `P = 0, W = 1` (the `LDRT`/`STRT` encoding) runs like an ordinary post-indexed transfer because privilege is not modeled.
- **ARM halfword and signed transfers** cover all six addressing-mode-3 forms for `LDRH`, `STRH`, `LDRSB`, and `LDRSH`, including the 8-bit immediate split across bits 11:8 and 3:0.
- **No load or store updates condition flags.**
- **Unaligned ARM word loads** read the naturally aligned word and rotate it right by `8 * address[1:0]`. This assumes CP15 `A = 0` and `U = 0`; ARM946E-S behavior with `U = 1` or ARMv6-style unaligned support is deferred with CP15.
- **Unaligned ARM word stores** align the address down to a word boundary and store the full word. Byte transfers accept any address.
- **Unaligned ARM halfword accesses** (`LDRH`, `STRH`, `LDRSH` at an odd address) are UNPREDICTABLE before ARMv6 and return `StepResult::Unimplemented` before any bus access or writeback. `LDRSB` accepts any byte address.
- **PC as an operand:** ordinary reads of R15 use `PC+8`. `STR PC` stores `PC+12`, the ARM7TDMI-documented IMPLEMENTATION DEFINED choice, applied uniformly to both models.
- **`LDR PC`:** on both models the source address must be word-aligned; an unaligned source is refused as `Unimplemented` before any bus access (the ARMv5T architecture marks a non-word-aligned address for a PC load UNPREDICTABLE, and Duet applies the same refusal to ARM7TDMI). ARM946E-S uses bit 0 of the loaded value to select Thumb state; in Thumb state it clears bit 0 only (`PC = value & ~1`), and in ARM state it clears bits 1:0 (`PC = value & ~3`). Loaded values with `bits[1:0] == 0b10` are refused as `Unimplemented` after the read, before writeback or any other state change. ARM7TDMI word-aligns the target and leaves the instruction-set state unchanged.
- **Writeback** is applied when a load branches to the PC (except on a refused ARM946E-S target).

Refused UNPREDICTABLE ARM forms return `StepResult::Unimplemented` before any bus access, with no writeback or other change:

- writeback (`P = 0` or `W = 1`) when `Rd == Rn`, for loads and stores;
- writeback with `Rn = 15`;
- `Rm = 15` as an offset register;
- a register-specified shift amount (bit 4 set) in single data transfer;
- non-zero bits 11:8 in register-offset halfword/signed transfers;
- `LDRB`/`STRB`/`LDRH`/`LDRSH`/`LDRSB` into `R15`, and `STRH` with `R15` as source;
- `LDR` into `R15` from an unaligned source address;
- halfword/signed space encodings that belong to swap/multiply (`S = 0, H = 0`) or to signed stores / `LDRD`/`STRD` (`S = 1, L = 0`).

Thumb load/store formats 6–11:

- **Format 6** PC-relative load: base `(PC+4) & ~3`, offset `word8 * 4`.
- **Format 7** register-offset `STR`/`STRB`/`LDR`/`LDRB`.
- **Format 8** register-offset `STRH`/`LDRH`/`LDRSB`/`LDRSH` (available on both models).
- **Format 9** immediate-offset word and byte loads/stores (`imm5 * 4` or `imm5`).
- **Format 10** immediate-offset halfword loads/stores (`imm5 * 2`).
- **Format 11** SP-relative word loads/stores (`word8 * 4`) using the current mode's banked SP.

Thumb loads and stores never write back a base register and never change flags. Unaligned Thumb word or halfword accesses, including an unaligned SP plus offset in format 11, return `StepResult::Unimplemented` before any bus access; byte accesses accept any address.

### Deliberate boundaries

- `Cpu` selects ARM7TDMI or ARM946E-S behavior through `CpuModel`. The data-access difference implemented so far is `LDR PC`; the other gated instructions remain `BLX`, `CLZ`, and the Q flag.
- Unsupported encodings return `StepResult::Unimplemented` before mutating state or advancing the PC. Bus faults return `StepResult::DataFault` atomically.
- Deferred to later milestones: exceptions, SWI, push/pop, LDM/STM, multiplies, saturation/DSP instructions, MRS/MSR, CP15/TCM/caches, cycle timing, MMIO peripherals, DMA, the game-card interface, and the machine/scheduler layer. They will be added behind these interfaces rather than inside the instruction decoders.
