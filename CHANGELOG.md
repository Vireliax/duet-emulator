# Changelog

All notable changes to Duet are documented here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and [Semantic Versioning](https://semver.org/). During early development, versions remain on `0.x.x`.

## [Unreleased]

### Added

- Added a platform-independent C++17 CPU foundation shared by ARM946E-S (ARM9) and ARM7TDMI (ARM7), including architectural state, CPSR/SPSR masking, mode banking, exception-mode SPSRs, and deterministic reset.
- Added ARM-state execution for all 16 data-processing opcodes (immediate and shifted-register operands, all condition codes), `B`, `BL`, and `BX`, plus ARM946E-S `BLX` and `CLZ`.
- Added Thumb-state execution for formats 1–5 (except `MUL`), 12, 13, 16, 18, and 19, with ARM/Thumb interworking and ARMv5T `BLX` gated to ARM946E-S.
- Added host-side CPU unit tests and a `cpu-tests` CI job that runs before the Android debug build. The Android JNI library now links the CPU static library.

### Notes

- The CPU supports fetch-only execution with a focused instruction subset. Data memory, loads/stores, multiplies, exceptions, CP15/TCM/caches, and cycle timing remain for later milestones; unsupported encodings return `StepResult::Unimplemented` without changing state. The APK still cannot run games.

## [0.1.0] - 2026-12-27

### Added

- Established the public project foundation and GPL-3.0-or-later license.
- Added research findings, architecture boundaries, performance policy, and contribution rules.
- Added a minimal Android shell and an Android NDK/CMake placeholder library for `arm64-v8a`.
- Added a reproducible debug APK build workflow and tagged-release workflow.

### Notes

- This is a foundation build. The emulator core is not implemented and the APK cannot run games.
