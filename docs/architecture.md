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

## Current implementation state (Milestones 1-3)

Two core modules are in place: a platform-neutral CPU interpreter foundation shared by both processors, and the first shared memory bus. They implement a focused instruction subset, the first CPU exception-entry path (SWI), and a small part of the DS memory map, not a complete CPU or machine.

| Path | Responsibility |
|---|---|
| `native/include/duet/cpu/cpu.h` | Public CPU interface: `CpuModel`, `ProcessorMode`, `StepResult`, CPSR flag constants, the CPU-aware `Bus` interface, and `Cpu`. |
| `native/src/cpu/cpu.cpp` | Reset, CPSR/SPSR masking, physical register banking, mode mapping, register/PC read and write rules, user-bank access helpers, SWI exception entry, and `Cpu::step` fetch dispatch. |
| `native/src/cpu/arm.cpp` | ARM-state decode and execute: data processing, `MUL`/`MLA`/`UMULL`/`UMLAL`/`SMULL`/`SMLAL`, `MRS`/`MSR`, branches, `BX`, ARM946E-S `BLX`/`CLZ`, single data transfer, halfword/signed transfers, `LDM`/`STM` (including the `S`-bit forms), and `SWI`. |
| `native/src/cpu/thumb.cpp` | Thumb-state decode and execute for formats 1-17 (including `MUL`, `PUSH`/`POP`, `LDMIA`/`STMIA`, and `SWI`), 18, and 19. |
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
- `Cpu::step(Bus&)` fetches through the bus and returns `StepResult::Ok`, `StepResult::Unimplemented`, or `StepResult::DataFault`. A refused encoding (`Unimplemented`) never changes registers, flags, PC, or memory. A bus fault (`DataFault`) is atomic for multi-word loads, but a multi-word store that fails partway keeps the words already written (see "Multi-word faults" below). Fetch and data reads currently use the same decode path (no separate instruction/data paths for ARM9 caches or TCM yet).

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

Everything else is unmapped and every access fails: BIOS, TCM, palette RAM, VRAM, OAM, the GBA slot, game-card ROM, and all other I/O registers. This is an explicit emulator boundary for this milestone, not a claim that the hardware ignores those addresses. Bus faults are returned to the CPU as `StepResult::DataFault`; there is no data-abort exception vectoring yet. The only exception entry implemented so far is `SWI` (see below), and its vectors are outside this map.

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

### Multi-word faults

- **Loads are atomic:** `LDM`, Thumb `LDMIA`, and `POP` stage every word and commit registers, writeback, PC, and CPSR only after all reads succeed. If any read faults, the step returns `StepResult::DataFault` with no register, writeback, PC, or CPSR change; the failed access is the last one recorded and no later words are read.
- **Stores are partial:** `STM`, Thumb `STMIA`, and `PUSH` write words in ascending register order and stop at the first failed write. Earlier words remain in memory, the failed write is the last access attempted, and registers, writeback, PC, and CPSR stay unchanged. This is the only place a `DataFault` leaves a visible side effect; it is documented in `cpu.h`.
- **Post-read refusals:** two interworking checks happen after the reads and before any state change: ARM946E-S `LDM`/`POP {PC}` whose loaded target has `bits[1:0] == 0b10`, and `LDM(3)` when the restored SPSR selects ARM state and the loaded PC has bit 1 set. Both return `StepResult::Unimplemented` with the CPU state untouched.

### ARM multiply instructions

- `MUL`, `MLA`, `UMULL`, `UMLAL`, `SMULL`, and `SMLAL` are decoded from the group-0 multiply space. `SWP`/`SWPB`, multiply-extension (DSP), and media encodings in the same space stay `Unimplemented`.
- Operands are read into temporaries before any destination is written, so `Rd == Rm` is allowed on ARM946E-S. ARM7TDMI refuses `Rd == Rm` for `MUL`/`MLA` and `RdHi`/`RdLo == Rm` for the long forms, matching the pre-ARMv5 UNPREDICTABLE restrictions; `Rd == Rs` stays allowed on both models. Long forms with `RdHi == RdLo` and any use of `R15` as an operand or destination are refused on both models. `UMLAL`/`SMLAL` add the old 64-bit accumulator pair first, and `RdLo == Rs` is allowed.
- With `S == 1`, `N` and `Z` are updated (for long forms from bit 63 and the full 64-bit result), while `C` and `V` are left unchanged on both models. Thumb format-4 `MUL` (`Rd = Rd * Rs`) behaves the same way and refuses `Rd == Rs` on both models.
- Multiply timing is not modeled.

### ARM block transfers and Thumb multiple transfers

- `LDM`/`STM` (group 4) cover `IA`, `IB`, `DA`, and `DB` with or without writeback. Registers always transfer in ascending register order from the lowest address. Addresses are formed from the word-aligned base (`base & ~3`), while writeback stores `base +/- 4N` from the raw base value.
- Refused before any bus access: an empty register list, `Rn = 15`, `LDM` with writeback when the base is in the list, and `STM` with writeback when the base is in the list and is not the lowest-numbered register listed. `STM` with the base in the list otherwise stores the original base value (including the `W = 0` form, where lower-numbered registers may also be listed). `LDM` with `W = 0` and the base in the list lets the loaded value win.
- `S == 0` loads that include R15 follow the same target rules as `LDR PC`: ARM946E-S uses bit 0 to select Thumb state and refuses `bits[1:0] == 0b10` after the reads; ARM7TDMI masks the target to a word boundary and leaves the instruction-set state unchanged. `LDM` never changes the condition flags.
- `S == 1` selects `LDM(2)`/`STM(2)` (no PC in the list, privileged-only, `W` must be 0) or `LDM(3)` (PC in the list, privileged-only). `LDM(2)`/`STM(2)` access the User bank for R8-R14 through explicit user-bank helpers while R0-R7 are shared, and `STM(2)` stores `PC + 12` for a listed R15. `LDM(3)` restores CPSR from the current bank's SPSR, performs writeback in the old mode first, and then branches to the loaded value: the restored SPSR.T selects ARM or Thumb state (`value & ~3` or `value & ~1`). `LDM(3)` refuses after the reads if the restored SPSR has `T == 0` and the loaded PC has bit 1 set.
- Thumb format 15 `LDMIA Rb!, list` / `STMIA Rb!, list`: always write back; `LDMIA` lets a loaded base value win over writeback; `STMIA` refuses a list that contains the base together with a lower-numbered register, and otherwise stores the original base. Empty lists are refused. The Thumb forms have no `S` bit and never change flags.
- Thumb format 14 `PUSH`/`POP`: `PUSH` stores R0-R7 in ascending order and then LR (current bank) at the highest address, `SP = SP - 4N`; `POP` loads R0-R7 and then PC, `SP = SP + 4N`. Addresses use `SP & ~3` and SP keeps its raw low bits. An empty list with no LR/PC is refused. `POP {PC}` follows the same model split as `LDM` with PC: ARM946E-S selects the state from bit 0 and refuses `bits[1:0] == 0b10` after the reads; ARM7TDMI clears only bit 0 and stays in Thumb state. Only the `0xB400`- and `0xBC00`-range encodings are `PUSH`/`POP`; `0xB600`/`0xBE00` stay `Unimplemented`.

### PSR transfer (MRS/MSR)

- `MRS` copies CPSR (or the current mode's SPSR) to a non-R15 register; `MRS SPSR` in User or System mode is refused. The ARM946E-S Q flag is visible in bit 27; ARM7TDMI masks it out.
- `MSR` (register and rotated-immediate forms) updates CPSR or the current bank's SPSR in the bytes selected by bits 19:16: `f` (31:24), `s` (23:16), `x` (15:8), and `c` (7:0).
- Writable bits follow the pre-ARMv6 ARM ARM pseudocode: `UserMask` is `0xF0000000` on ARM7TDMI and `0xF8000000` on ARM946E-S (Q is writable only on ARM9); the control byte only receives bits 3:0 (the mode field), so `I`, `F`, and `T` cannot be written by `MSR` on these architectures. Privileged `MSR CPSR` also refuses any operand with bit 5 (`T`) set, even when only `f` is selected. User-mode `MSR CPSR` masks the operand to the flag byte and ignores mode and control bits without refusing.
- Unallocated flag-byte bits in the operand are refused regardless of the field mask: bits 26:24 on both models, plus bit 27 on ARM7TDMI (`UnallocMask` `0x0FFFFF00` on ARM7TDMI, `0x07FFFF00` on ARM946E-S). A field mask of zero is a no-op.
- If the `c` field is selected, the resulting mode field `(old & 0x10) | (operand & 0x0F)` must decode to a valid mode; otherwise the whole `MSR` is refused before any change. For an SPSR write, `old` is the current SPSR: because bit 4 is not writable, every SPSR resets to zero and refuses mode-field writes until bit 4 has been set by a valid write.
- SPSR writes use the same operand rules and allow the T bit; `MSR SPSR` in User or System mode is refused.
- MSR/MRS decode uses field-mask-agnostic patterns (`0x0FB0FFF0`/`0x0FB0F000`), so any combination of `f`/`s`/`x`/`c` reaches the PSR path rather than being decoded as a data-processing instruction.

### SWI and exception entry

- `SWI` (ARM, condition-checked, 24-bit comment ignored; Thumb `0xDFxx`) enters Supervisor mode through `enterSwiException(returnAddress)`: the Supervisor LR receives the return address (`PC + 4` for ARM, `PC + 2` for Thumb), SPSR_svc receives the old CPSR (including the T bit), the mode becomes Supervisor with `I` set, `T` clear, and `F` preserved, and PC is set to the model's SWI vector. Existing Supervisor LR/SPSR values are overwritten; other banks are untouched.
- SWI vectors: ARM7TDMI `0x00000008`, ARM946E-S `0xFFFF0008` (high vectors are assumed; CP15 `V` is not modeled). Neither vector is mapped by the current `MemoryBus`, so the step after an SWI reports `StepResult::DataFault` from the fetch until a BIOS/vector mapping or CP15 exists.
- Exception return works through the existing data-processing path `MOVS PC, LR` (any `S == 1` data-processing write to R15): CPSR is restored from the current bank's SPSR and the PC is loaded with interworking (bit 0 selects Thumb state on ARM946E-S). In User or System mode that form has no SPSR and is refused. `LDM(3)` is the other implemented return path.
- Data faults and undefined instructions do not vector anywhere yet: they are reported to the caller as `StepResult::DataFault` / `StepResult::Unimplemented`. The remaining exception vectors (undef, IRQ, abort, reset) and their entry/return sequences are deferred.

### Deliberate boundaries

- `Cpu` selects ARM7TDMI or ARM946E-S behavior through `CpuModel`. Model differences implemented so far: `BLX`, `CLZ`, the Q flag, `LDR PC`/`LDM`/`POP {PC}` interworking, ARM7TDMI multiply-overlap refusals, `MSR` writable-Q and unallocated-bit masks, and the SWI vector.
- Unsupported encodings return `StepResult::Unimplemented` without mutating state or advancing the PC (after the reads, for the two post-read interworking checks listed under "Multi-word faults"). Multi-word load faults are atomic; multi-word store faults keep earlier writes as described above.
- Deferred to later milestones: the remaining exception vectors and entry/return sequences (reset, undefined instruction, IRQ, data abort, FIQ), `SWP`/`SWPB`, saturation/DSP/media instructions, coprocessor and CP15 instructions (including TCM, caches, and CP15 `V`), cycle timing, MMIO peripherals (interrupt control, timers, DMA, IPC), the game-card interface, and the machine/scheduler layer. They will be added behind these interfaces rather than inside the instruction decoders.
