# Duet

Duet is an original, open-source Nintendo DS emulator, designed first for Android and built around a platform-independent C++17 core. Windows support is a future goal; it is not part of the current build scope.

> **Status: early CPU and memory foundation.** Duet cannot run games yet. The repository contains project documentation, a minimal Android shell, and a platform-independent C++17 core with an interpreter foundation for the ARM946E-S (ARM9) and ARM7TDMI (ARM7), ARM/Thumb loads, stores, multiplies, block transfers, push/pop, PSR transfer, software-interrupt exception entry, and a first shared memory bus (main RAM and WRAM). There is no full exception vector set, CP15, DMA, MMIO peripheral set, or bootable machine yet.

## Direction

- **Performance with evidence:** correct interpreter first, then measured JIT, SIMD, fastmem, and rendering improvements.
- **Correctness first:** a software renderer is the reference; compatibility is never traded for artificial frame-rate gains.
- **Android first:** Kotlin application shell, Android NDK native core, Oboe audio, Vulkan with an OpenGL ES fallback.
- **Local multiplayer only:** future LAN discovery and synchronized local wireless between Duet instances. No matchmaking, cloud service, or dedicated servers.
- **Independent implementation:** melonDS, DSperate, DraStic, and hardware documentation inform design and testing; their implementations are not copied.

## Repository layout

```text
app/                    Minimal Android shell (Kotlin)
native/                 Platform-neutral C++17 CPU and memory core, Android JNI library, and host tests
docs/                   Architecture and performance policies
scripts/                Release-note extraction
.github/workflows/      Android CI and tagged-release workflows
PROJECT_REPORT.md       Research findings, feasibility, and constraints
CONTRIBUTING.md         Independent-maintenance notice and clean-room rules
CHANGELOG.md            Release history and unreleased changes
```

The planned emulator modules and dependency rules are described in [docs/architecture.md](docs/architecture.md).

## CPU and memory foundation (Milestones 1-3)

The emulator core starts with a correctness-first interpreter and shared-bus foundation used by both DS processors, selected with `CpuModel::Arm7Tdmi` or `CpuModel::Arm946eS`:

- **Architectural state:** shared R0–R7 and non-FIQ R8–R12, FIQ R8–R14, banked R13/R14 and SPSRs for FIQ, IRQ, Supervisor, Abort, and Undefined modes, User/System sharing, and deterministic reset into Supervisor mode with IRQ/FIQ masked. CPSR bits are masked per model (ARM9 keeps the Q flag).
- **ARM state:** all 16 data-processing opcodes with immediate operands, immediate shifts, and register-specified shifts (`LSL`, `LSR`, `ASR`, `ROR`, `RRX`); `MUL`, `MLA`, `UMULL`, `UMLAL`, `SMULL`, and `SMLAL`; `MRS`/`MSR` with model-specific field and flag masks; `B`, `BL`, and `BX`; all 15 condition codes; and `SWI`. ARM946E-S additionally implements `BLX` (immediate and register) and `CLZ`.
- **ARM loads and stores:** single data transfer (`LDR`/`STR`/`LDRB`/`STRB`) with immediate and shifted-register offsets, pre/post-indexing, and writeback; halfword and signed transfers (`LDRH`/`STRH`/`LDRSB`/`LDRSH`) with immediate and register offsets. Word loads rotate unaligned addresses, word stores align the address, and `LDR PC` follows ARMv5T interworking on ARM946E-S and word-aligned branches on ARM7TDMI (an `LDR PC` from an unaligned source address is refused as UNPREDICTABLE).
- **ARM block transfers:** `LDM`/`STM` in all four addressing modes with writeback, model-specific `PC` interworking, and the `S`-bit user-bank (`LDM(2)`/`STM(2)`) and exception-return (`LDM(3)`) forms.
- **Thumb state:** formats 1-17 (including `MUL`, `PUSH`/`POP`, `LDMIA`/`STMIA`, and `SWI`), 18, and 19, including ARM/Thumb interworking through `BX`. The `BL`/`BLX` pair and format-5 `BLX` are gated to ARM946E-S.
- **SWI exception entry:** ARM and Thumb `SWI` enter Supervisor mode with `I` set, LR_svc holding the return address, SPSR_svc holding the old CPSR, and PC at the model's vector (`0x00000008` on ARM7TDMI, `0xFFFF0008` on ARM946E-S). `MOVS PC, LR` and `LDM(3)` return from the exception.
- **Shared memory bus:** `cpu::Bus` exposes instruction fetch, 8/16/32-bit data reads and writes, and names the initiating processor. `duet::memory::MemoryBus` maps 4 MiB main RAM (mirrored), the 32 KiB shared WRAM with `WRAMCNT` allocation, and the 64 KiB ARM7 private WRAM.
- **Step result:** unsupported or architecturally UNPREDICTABLE forms return `StepResult::Unimplemented` without changing registers, flags, PC, or memory; rejected fetches or data accesses return `StepResult::DataFault`. Multi-word loads are atomic on a fault; multi-word stores stop at the failing word, so words already written remain in memory.

### Memory map (Milestone 2)

| Region | ARM9 | ARM7 | Notes |
|---|---|---|---|
| Main RAM | `0x02000000–0x02FFFFFF` | same | 4 MiB, mirrored every 4 MiB. |
| Shared WRAM | `0x03000000–0x03FFFFFF` | `0x03000000–0x037FFFFF` | Two 16 KiB banks allocated by `WRAMCNT`, mirrored across each CPU's window. |
| ARM7 private WRAM | not visible (that range is shared WRAM) | `0x03800000–0x03FFFFFF` | 64 KiB, mirrored. |
| `WRAMCNT` | `0x04000247` (8-bit) | not accessible | Shared-WRAM allocation register. |

`WRAMCNT` values `0–3` select ARM9 32 KiB / ARM7 0 KiB, ARM9 upper 16 KiB / ARM7 lower 16 KiB, ARM9 lower 16 KiB / ARM7 upper 16 KiB, or ARM9 0 KiB / ARM7 32 KiB. With 0 KiB the ARM7 shared window mirrors its private WRAM; on ARM9, `0x03800000–0x03FFFFFF` is part of the shared-WRAM window, not ARM7 private WRAM. Every other address is currently unmapped and produces a bus fault; see [docs/architecture.md](docs/architecture.md) for the exact mapping and deliberate emulator choices.

Not implemented yet: the remaining exception vectors and entry/return sequences (reset, undefined instruction, IRQ, data abort, FIQ), `SWP`/`SWPB`, saturation/DSP/media instructions, coprocessor and CP15 instructions, TCM/caches, cycle timing, BIOS/TCM/palette/VRAM/OAM/MMIO regions, DMA, the game-card interface, and any bootable machine. Those arrive in later milestones. Neither SWI vector is mapped by the current memory bus yet, so the fetch after a `SWI` reports a bus fault until vector memory exists.

## Running the host tests

The native core has no Android or OS dependencies. With CMake 3.22.1+ and a C++17 compiler:

```bash
cmake -S native -B native/build/host -DDUET_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build native/build/host --parallel
ctest --test-dir native/build/host --output-on-failure
```

This builds and runs the CPU, memory, and CPU-memory test executables. CI runs the same commands in the `cpu-tests` job on Linux before building the Android debug APK.

## Building the Android app

Requirements:

- JDK 17
- Android SDK platform 35 and build-tools 35.0.0
- Android NDK 27.0.12077973
- CMake 3.22.1
- `arm64-v8a` device or emulator

```bash
# Linux/macOS
./gradlew :app:assembleDebug

# Windows
gradlew.bat :app:assembleDebug
```

The debug APK is written to `app/build/outputs/apk/debug/app-debug.apk`. It is debug-signed by the Android toolchain and is suitable only for testing.

Local SDK path configuration belongs in `local.properties` and is never committed.

## Versioning and releases

Duet uses [Semantic Versioning](https://semver.org/) and remains on `0.x.x` during early development.

- **Patch:** fixes and small corrections.
- **Minor:** new functionality.
- **Major:** breaking changes.
- `gradle.properties` is the source of truth for `duet.version` and the monotonic `duet.versionCode`.
- Every release must have a matching `CHANGELOG.md` entry under `## [x.y.z] - YYYY-MM-DD`.
- Maintainers publish by pushing a `vX.Y.Z` tag. The release workflow validates the version, builds the APK, and creates a GitHub Release with the APK and changelog notes.

Public GitHub Releases provide debug-signed APKs during the `0.x` phase. Release signing credentials are not stored in the repository; production signing will be added through repository secrets before a stable release. The full maintainer checklist is in [docs/releasing.md](docs/releasing.md).

## ROMs, BIOS, and firmware

Duet does not include Nintendo BIOS, firmware, or commercial game files. Users must supply any system files and games they are legally entitled to use. Do not attach or link such files in issues, discussions, or release artifacts.

## Maintenance

Duet is independently maintained and does not accept outside contributions or pull requests; see [CONTRIBUTING.md](CONTRIBUTING.md). Research references and verified findings are kept in [PROJECT_REPORT.md](PROJECT_REPORT.md).

## License

Duet is licensed under the GNU General Public License v3.0 or later (`GPL-3.0-or-later`). See [LICENSE](LICENSE).
