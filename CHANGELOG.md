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

### Changed

- Clarified that Duet is independently maintained and does not accept outside contributions or pull requests. Replaced `CONTRIBUTING.md` with a brief maintenance notice, removed the pull-request template and the README contribution invitation, and kept the repository public under `GPL-3.0-or-later`.

### Notes

- Loads, stores, multiplies, block transfers, `PUSH`/`POP`, `MRS`/`MSR`, `SWI` entry, and a first shared memory bus are in place, but the machine is still incomplete: the remaining exception vectors (reset, undefined instruction, IRQ, data abort, FIQ), `SWP`, saturation/DSP/media instructions, coprocessor/CP15, TCM/caches, cycle timing, BIOS/TCM/VRAM/OAM/palette/other MMIO, DMA, and the game-card interface are not implemented. Unsupported and refused UNPREDICTABLE encodings return `StepResult::Unimplemented` without changing state; multi-word loads are atomic on a bus fault, while multi-word stores stop at the failing word and keep earlier writes. The APK still cannot run games.
- Neither SWI vector is mapped by the current memory bus (`0x00000008` is outside main RAM and `0xFFFF0008` is outside the modelled ARM9 high-vector region), so the fetch after an `SWI` reports `DataFault` until a vector source is added.
- Deliberate emulator choices while hardware behavior is unmodeled are documented in `docs/architecture.md`: memory starts zeroed, `WRAMCNT` resets to 0, pre-ARMv6 unaligned word-load rotation assumes CP15 A=0/U=0, `STR PC` stores PC+12 on both models, every unmapped region fails the access instead of returning open-bus data, `MSR` control writes change only the mode field (I/F/T are not writable, following the pre-ARMv6 ARM ARM pseudocode), multiply `S` updates N/Z only, and ARM946E-S assumes high vectors (`0xFFFF0008`) because CP15 `V` is not modelled.

## [0.1.0] - 2026-12-27

### Added

- Established the public project foundation and GPL-3.0-or-later license.
- Added research findings, architecture boundaries, performance policy, and contribution rules.
- Added a minimal Android shell and an Android NDK/CMake placeholder library for `arm64-v8a`.
- Added a reproducible debug APK build workflow and tagged-release workflow.

### Notes

- This is a foundation build. The emulator core is not implemented and the APK cannot run games.
