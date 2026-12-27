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

### Notes

- Loads, stores, and a first shared memory bus are in place, but the machine is still incomplete: exceptions, SWI, multiplies, block transfers, push/pop, CP15/TCM/caches, cycle timing, BIOS/TCM/VRAM/OAM/palette/other MMIO, DMA, and the game-card interface are not implemented. Unsupported and refused UNPREDICTABLE encodings return `StepResult::Unimplemented` without changing state; bus faults return `StepResult::DataFault` atomically. The APK still cannot run games.
- Deliberate emulator choices while hardware behavior is unmodeled are documented in `docs/architecture.md`: memory starts zeroed, `WRAMCNT` resets to 0, pre-ARMv6 unaligned word-load rotation assumes CP15 A=0/U=0, `STR PC` stores PC+12 on both models, and every unmapped region fails the access instead of returning open-bus data.

## [0.1.0] - 2026-12-27

### Added

- Established the public project foundation and GPL-3.0-or-later license.
- Added research findings, architecture boundaries, performance policy, and contribution rules.
- Added a minimal Android shell and an Android NDK/CMake placeholder library for `arm64-v8a`.
- Added a reproducible debug APK build workflow and tagged-release workflow.

### Notes

- This is a foundation build. The emulator core is not implemented and the APK cannot run games.
