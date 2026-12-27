# Changelog

All notable changes to Duet are documented here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and [Semantic Versioning](https://semver.org/). During early development, versions remain on `0.x.x`.

## [Unreleased]

### Added

- Added a platform-independent C++17 CPU foundation shared by ARM946E-S (ARM9) and ARM7TDMI (ARM7), including architectural state, CPSR/SPSR masking, mode banking, exception-mode SPSRs, and deterministic reset.
- Added ARM-state execution for all 16 data-processing opcodes (immediate and shifted-register operands, all condition codes), `B`, `BL`, and `BX`, plus ARM946E-S `BLX` and `CLZ`.
- Added Thumb-state execution for formats 1–5 (except `MUL`), 12, 13, 16, 18, and 19, with ARM/Thumb interworking and ARMv5T `BLX` gated to ARM946E-S.
- Added host-side CPU unit tests and a `cpu-tests` CI job that runs before the Android debug build. The Android JNI library now links the CPU static library.
- Added the CPU-aware `cpu::Bus` interface (`fetch16`/`fetch32` and naturally aligned 8/16/32-bit data reads and writes) and `StepResult::DataFault` for accesses the bus rejects.
- Added `duet::memory::MemoryBus`: 4 MiB of main RAM mirrored across `0x02000000–0x02FFFFFF`, two 16 KiB shared-WRAM banks with `WRAMCNT` allocation and per-CPU windows, the 64 KiB ARM7 private WRAM, and the ARM9-only 8-bit `WRAMCNT` register at `0x04000247`. Every other address is currently unmapped.
- Added ARM single data transfer (`LDR`/`STR`/`LDRB`/`STRB`) and halfword/signed transfer (`LDRH`/`STRH`/`LDRSB`/`LDRSH`) instructions with all addressing modes, pre/post-index writeback, unaligned word-load rotation, word-store alignment, `STR PC` storing PC+12, and model-specific `LDR PC` behavior.
- Added Thumb load/store formats 6–11: PC-relative load, register-offset word/byte and halfword/signed transfers, immediate word/byte and halfword transfers, and SP-relative word transfers using the current mode's banked SP.
- Added host-side `duet_memory_tests` and `duet_cpu_memory_tests` covering the memory map, WRAM allocation, addressing-mode matrices, alignment, PC-as-operand cases, rejected UNPREDICTABLE forms, atomic bus faults, and storing an instruction word that is then fetched and executed. The Android JNI library also links the new `duet_memory` static library.
- Added ARM multiply instructions: `MUL`, `MLA`, `UMULL`, `UMLAL`, `SMULL`, and `SMLAL`, with model-specific refusal of pre-ARMv5 UNPREDICTABLE operand overlaps, N/Z-only flag updates when `S` is set (C and V unchanged), and Thumb format-4 `MUL`.
- Added ARM block data transfer (`LDM`/`STM` in `IA`, `IB`, `DA`, and `DB` forms) with writeback and base-in-list rules, model-specific `PC` interworking, the `S`-bit user-bank forms `LDM(2)`/`STM(2)`, and the exception-return form `LDM(3)`. Multi-word loads are atomic on a bus fault; multi-word stores stop at the first failed write and keep earlier words in memory.
- Added Thumb `PUSH`/`POP` (format 14) and `LDMIA`/`STMIA` (format 15), including banked SP/LR use, model-specific `POP {PC}` interworking, and base-in-list handling.
- Added `MRS` and `MSR` (register and rotated-immediate forms) with the ARM ARM field masks for ARM7TDMI and ARM946E-S: flag-byte writes on both models, Q writable only on ARM946E-S, control writes restricted to the mode field, unallocated-bit and T-bit refusals, and SPSR transfer rules.
- Added ARM and Thumb `SWI` exception entry: Supervisor mode with I set, return address in LR_svc, old CPSR in SPSR_svc, and model-specific vectors (`0x00000008` on ARM7TDMI, `0xFFFF0008` on ARM946E-S). Exception return is available through `MOVS PC, LR` and `LDM(3)`.
- Extended `duet_cpu_tests` and `duet_cpu_memory_tests` with multiply, PSR transfer, `LDM`/`STM`, `PUSH`/`POP`, Thumb multiple-transfer, and `SWI` coverage, including addressing-mode matrices, base-in-list and model-split cases, user-bank forms, and multi-word fault behavior across an unmapped boundary.
- Added the ARM9 CP15 system-control interface (`MRC`/`MCR` to coprocessor 15, ARM state, privileged only): ID/feature registers (`c0`), control register (`c1`, reset `0x2078` with `V = 1`, `M`/`C`/`I`/`B`/`V`/`RR`/TCM enable and load bits), cacheable/bufferable/access-permission bitmaps (`c2`, `c3`, `c5`), protection regions (`c6`), cache-maintenance operations (`c7`), TCM region registers (`c9`), process IDs (`c13`), and the legacy `c15,c8,2` wait-for-interrupt no-op. CPU ID reads return `0x41059461` (`opcode_2 = 0`), `0x0F0D2112` (`opcode_2 = 1`), and `0x00140180` (`opcode_2 = 2`). Unsupported CP15 fields return `StepResult::Unimplemented`; ARM7TDMI, User-mode CP15 access, other coprocessors, and CDP/LDC/STC raise Undefined Instruction.
- Added ARM9 TCM storage and mapping: 32 KiB ITCM fixed at address 0 and a movable, size-programmable DTCM (16 KiB at base 0 after reset), with configurable sizes validated for alignment and address-space wraparound. TCM hits never reach the bus, fetches come only from ITCM or the cache/bus path (never DTCM), contents persist across disabling, and reset empties and disables both.
- Added initial ARM9 instruction and data caches: 8 KiB 4-way × 64-set I-cache and 4 KiB 4-way × 32-set D-cache with 32-byte lines, deterministic per-set round-robin replacement, line fills via `read32`/`fetch32`, write-back for bufferable regions, write-through for non-bufferable regions, no allocate on write miss, and MVA/set-way clean and invalidate operations. Missing `M`/`C`/`I` bits or a missing/disabled protection region bypass the caches.
- Added the remaining exception foundations: Undefined Instruction (architecturally UNDEFINED encodings such as ARM7 `BLX`/`CLZ`, ARM7 CP15, non-CP15 coprocessor space, `UDF`, Thumb `0xDE**` and unallocated Thumb groups), Prefetch Abort (bus-rejected instruction fetch), Data Abort (bus-rejected data access or misaligned TCM access), and level-triggered IRQ/FIQ inputs (`setIrqLine`/`setFiqLine`, sampled at the start of `step()` with FIQ priority). Vectors follow the ARM946E-S `V` bit (`0xFFFF0000` when set, reset default) and are fixed low on ARM7TDMI. Exception return works through `MOVS PC, LR`, `SUBS PC, LR, #4/#8`, and `LDM(3)`. At most one exception is taken per step; a faulting vector fetch raises a Prefetch Abort on the next step.
- Added BIOS memory driven only by user-supplied images: `MemoryBus::loadArm7Bios()` (16 KiB at `0x00000000–0x00003FFF`, ARM7 only, not mirrored) and `loadArm9Bios()` (4 KiB mirrored every 4 KiB across `0xFFFF0000–0xFFFFFFFF`, ARM9 only), with `hasArm7Bios()`/`hasArm9Bios()`. Images must be exactly the expected size; unloaded BIOS regions fail every access; loaded BIOS is read-only (writes are accepted and ignored). Duet bundles no BIOS or firmware.
- Added the Area X integration tests: a DS-like boot sequence with ITCM/DTCM/caches and an IRQ during cached execution, cached write-back fault handling, low-vector execution from ITCM with a DTCM stack, a multi-word store aborting partway with a pending IRQ, an ARM/Thumb exception return matrix, reset clearing CP15/TCM/cache state, ARM7 and ARM9 sharing one `MemoryBus` without cache or TCM visibility, and direct `MemoryBus` calls bypassing the ARM9 TCMs and caches.

### Changed

- Clarified that Duet is independently maintained and does not accept outside contributions or pull requests. Replaced `CONTRIBUTING.md` with a brief maintenance notice, removed the pull-request template and the README contribution invitation, and kept the repository public under `GPL-3.0-or-later`.
- Replaced `StepResult::DataFault` with real exception entry: rejected instruction fetches now take a Prefetch Abort and rejected data accesses take a Data Abort, both returning `StepResult::Ok`. `StepResult::Ok` now means "instruction executed or exception taken"; `StepResult::Unimplemented` remains the emulator-boundary refusal with no state change. Existing tests that pinned the old `DataFault` result were updated to assert the abort vector, mode, LR, SPSR, and CPSR instead.
- Fixed `MSR CPSR_c` / `MSR SPSR_c` in privileged modes to write the `I` and `F` interrupt-mask bits in addition to the mode field. A privileged `MSR CPSR` operand with the `T` bit set is still refused; `MSR SPSR` may set `T`; User-mode `MSR CPSR` still ignores control bits. M2/M3 tests that expected `I`/`F` to stay unchanged were corrected.
- Data aborts leave all general-purpose registers and writeback unchanged on both CPU models, including for partial multi-word stores (earlier stored words remain in memory). ARM7TDMI silicon updates the base register on some aborts; this rollback is a documented deliberate deviation.
- `Cpu::reset()` now puts ARM7TDMI at PC `0x00000000` and ARM946E-S at PC `0xFFFF0000` with CP15 state at its DS reset defaults and interrupt lines cleared. Branch and PC-load paths mask the target (`~3` in ARM state, `~1` in Thumb state), and `Cpu::reg` documentation notes the PC-read semantics.

### Notes

- Milestones 1-4 are in place: the interpreter subset, all exception foundations (reset, Undefined Instruction, `SWI`, Prefetch Abort, Data Abort, IRQ, FIQ), ARM9 CP15/TCM/caches, user-supplied BIOS vectors, and the initial shared memory bus. The machine is still incomplete: `SWP`/`SWPB`, saturation/DSP/media instructions, coprocessors other than CP15, cycle timing, MMIO peripherals (interrupt control, timers, DMA, IPC), `BIOSPROT`, palette/VRAM/OAM, game-card ROM, and the machine/scheduler layer are not implemented. The APK still cannot run games, and no game-compatibility claim is made.
- Deliberate emulator choices and hardware uncertainties are documented in `docs/architecture.md`, including: RAM/BIOS contents start zeroed, `WRAMCNT` resets to 0, ARM9 reset assumes high vectors (`V = 1`), the ARM9 BIOS 4 KiB image is mirrored over the top 64 KiB (GBATEK describes a 32 KiB decode), BIOS writes are ignored rather than trapped, cache write-miss does not allocate, dirty lines are discarded on reset, eviction write-back failures leave the new line installed, ARM7/main-bus writes do not snoop ARM9 caches, the `c6`/`c5` access-permission bits are not enforced, `c1` endianness is stored only, and `c6` writes with `opcode_2 = 1` are refused.

## [0.1.0] - 2026-12-27

### Added

- Established the public project foundation and GPL-3.0-or-later license.
- Added research findings, architecture boundaries, performance policy, and contribution rules.
- Added a minimal Android shell and an Android NDK/CMake placeholder library for `arm64-v8a`.
- Added a reproducible debug APK build workflow and tagged-release workflow.

### Notes

- This is a foundation build. The emulator core is not implemented and the APK cannot run games.
