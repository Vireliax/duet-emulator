# Duet

Duet is an original, open-source Nintendo DS emulator, designed first for Android and built around a platform-independent C++17 core. Windows support is a future goal; it is not part of the current build scope.

> **Status: early CPU and memory foundation (Milestone 4).** Duet cannot run games yet. The repository contains project documentation, a minimal Android shell, and a platform-independent C++17 core with an interpreter foundation for the ARM946E-S (ARM9) and ARM7TDMI (ARM7), all exception foundations (reset, undefined instruction, SWI, prefetch abort, data abort, IRQ, FIQ), ARM9 CP15 system control with TCMs and initial caches, BIOS vector mapping from user-supplied images, and a shared memory bus (main RAM and WRAM). There is no DMA, MMIO peripheral set, or bootable machine yet, and no game runs.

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

## CPU and memory foundation (Milestones 1-4)

The emulator core starts with a correctness-first interpreter and shared-bus foundation used by both DS processors, selected with `CpuModel::Arm7Tdmi` or `CpuModel::Arm946eS`:

- **Architectural state:** shared R0–R7 and non-FIQ R8–R12, FIQ R8–R14, banked R13/R14 and SPSRs for FIQ, IRQ, Supervisor, Abort, and Undefined modes, User/System sharing, and deterministic reset. ARM7TDMI resets to PC `0x00000000`, ARM946E-S to PC `0xFFFF0000` (high vectors) with its CP15 control register at the DS reset value. Both reset to Supervisor mode in ARM state with IRQ/FIQ masked and interrupt lines cleared. CPSR bits are masked per model (ARM9 keeps the Q flag).
- **ARM state:** all 16 data-processing opcodes with immediate operands, immediate shifts, and register-specified shifts (`LSL`, `LSR`, `ASR`, `ROR`, `RRX`); `MUL`, `MLA`, `UMULL`, `UMLAL`, `SMULL`, and `SMLAL`; `MRS`/`MSR` with model-specific field and flag masks (privileged `MSR CPSR_c`/`SPSR_c` write `I` and `F`; `T` is writable in an SPSR but refused in CPSR); `B`, `BL`, and `BX`; all 15 condition codes; and `SWI`. ARM946E-S additionally implements `BLX` (immediate and register) and `CLZ`; ARM7TDMI takes Undefined Instruction for them.
- **ARM loads and stores:** single data transfer (`LDR`/`STR`/`LDRB`/`STRB`) with immediate and shifted-register offsets, pre/post-indexing, and writeback; halfword and signed transfers (`LDRH`/`STRH`/`LDRSB`/`LDRSH`) with immediate and register offsets. Word loads rotate unaligned addresses, word stores align the address, and `LDR PC` follows ARMv5T interworking on ARM946E-S and word-aligned branches on ARM7TDMI (an `LDR PC` from an unaligned source address is refused as UNPREDICTABLE).
- **ARM block transfers:** `LDM`/`STM` in all four addressing modes with writeback, model-specific `PC` interworking, and the `S`-bit user-bank (`LDM(2)`/`STM(2)`) and exception-return (`LDM(3)`) forms.
- **Thumb state:** formats 1-17 (including `MUL`, `PUSH`/`POP`, `LDMIA`/`STMIA`, and `SWI`), 18, and 19, including ARM/Thumb interworking through `BX`. The `BL`/`BLX` pair and format-5 `BLX` are gated to ARM946E-S.
- **Exceptions:** Undefined Instruction (architecturally UNDEFINED encodings), `SWI`, Prefetch Abort (rejected instruction fetch), Data Abort (rejected data access), and level-triggered IRQ/FIQ inputs enter their modes through one entry path: LR_<mode> holds the return address, SPSR_<mode> holds the old CPSR, `I` is set (`F` too only for FIQ), `T` is cleared, and PC moves to the vector. Vectors are at offset `0x00` (reset), `0x04`, `0x08`, `0x0C`, `0x10`, `0x18`, `0x1C` from the vector base: low `0x00000000` on ARM7TDMI and selectable `0x00000000`/`0xFFFF0000` on ARM946E-S through the CP15 `V` bit (reset default high). Return uses `MOVS PC, LR`, `SUBS PC, LR, #4/#8`, or `LDM(3)`. IRQ/FIQ are sampled at the start of `step()` with FIQ first; at most one exception is taken per step. See [docs/architecture.md](docs/architecture.md) for exact LR values, priorities, and return sequences.
- **ARM9 CP15 system control (ARM946E-S only):** privileged `MRC`/`MCR` to coprocessor 15 for ID/feature registers (`c0`: main ID `0x41059461`, cache type `0x0F0D2112`, TCM status `0x00140180`), control (`c1`), cacheable/bufferable/access-permission bitmaps (`c2`, `c3`, `c5`), protection regions (`c6`), cache-maintenance operations (`c7`), TCM region registers (`c9`), process IDs (`c13`), and a legacy wait-for-interrupt no-op (`c15,c8,2`). ARM7TDMI CP15 encodings, User-mode CP15 access, and other coprocessors are Undefined Instructions; unsupported CP15 fields return `StepResult::Unimplemented` without changing state.
- **ARM9 TCMs:** 32 KiB ITCM fixed at address 0 and a movable, size-programmable DTCM (16 KiB at base 0 after reset), validated for size, alignment, and wraparound. TCM hits never touch the bus; ITCM can serve instruction fetches, DTCM never does; contents persist while disabled and reset empties them.
- **ARM9 initial caches:** 8 KiB I-cache (4 ways × 64 sets) and 4 KiB D-cache (4 ways × 32 sets) with 32-byte lines, deterministic per-set round-robin replacement, write-back for bufferable regions, write-through otherwise, no allocate on write miss, and invalidate/clean operations by MVA or set/way. Cacheability requires the matching `c1`, `c2`, and `c6` region settings; cache and TCM contents are private to the ARM9 and are not snooped by ARM7 or host writes to main RAM.
- **Shared memory bus:** `cpu::Bus` exposes instruction fetch, 8/16/32-bit data reads and writes, and names the initiating processor. `duet::memory::MemoryBus` maps 4 MiB main RAM (mirrored), the 32 KiB shared WRAM with `WRAMCNT` allocation, the 64 KiB ARM7 private WRAM, and host-uploaded ARM7 (16 KiB) and ARM9 (4 KiB, mirrored across the top 64 KiB) BIOS images that supply the vector memory. Duet bundles no BIOS or firmware; without an uploaded image the BIOS region fails every access.
- **Step result:** `StepResult::Ok` means the instruction executed (including a condition-failed NOP) or an exception was taken. Unsupported encodings and refused UNPREDICTABLE forms return `StepResult::Unimplemented` without changing registers, flags, PC, or memory. A rejected fetch or data access no longer has its own result: it raises a Prefetch or Data Abort. Multi-word loads are atomic; multi-word stores keep the words already written before the fault, and both models roll back registers and writeback on an abort.

### Memory map (Milestone 4)

| Region | ARM9 | ARM7 | Notes |
|---|---|---|---|
| ARM7 BIOS | not visible (ITCM/unmapped at `0x00000000–0x00003FFF`) | `0x00000000–0x00003FFF` | 16 KiB user-supplied image, not mirrored; unmapped until uploaded. |
| Main RAM | `0x02000000–0x02FFFFFF` | same | 4 MiB, mirrored every 4 MiB. |
| Shared WRAM | `0x03000000–0x03FFFFFF` | `0x03000000–0x037FFFFF` | Two 16 KiB banks allocated by `WRAMCNT`, mirrored across each CPU's window. |
| ARM7 private WRAM | not visible (that range is shared WRAM) | `0x03800000–0x03FFFFFF` | 64 KiB, mirrored. |
| `WRAMCNT` | `0x04000247` (8-bit) | not accessible | Shared-WRAM allocation register. |
| ARM9 BIOS | `0xFFFF0000–0xFFFFFFFF` | not accessible | 4 KiB user-supplied image mirrored every 4 KiB; unmapped until uploaded. |

`WRAMCNT` values `0–3` select ARM9 32 KiB / ARM7 0 KiB, ARM9 upper 16 KiB / ARM7 lower 16 KiB, ARM9 lower 16 KiB / ARM7 upper 16 KiB, or ARM9 0 KiB / ARM7 32 KiB. With 0 KiB the ARM7 shared window mirrors its private WRAM; on ARM9, `0x03800000–0x03FFFFFF` is part of the shared-WRAM window, not ARM7 private WRAM. The ARM9 TCMs and caches sit inside the ARM9 CPU in front of the bus and are not part of this map. Every other address is currently unmapped and produces a Prefetch or Data Abort; see [docs/architecture.md](docs/architecture.md) for the exact mapping, BIOS upload rules, and deliberate emulator choices.

Not implemented yet: `SWP`/`SWPB`, saturation/DSP/media instructions, coprocessors other than CP15, cycle timing, `BIOSPROT`, palette/VRAM/OAM, MMIO peripherals (interrupt control, timers, DMA, IPC), the game-card interface, and any bootable machine. Those arrive in later milestones. With user-supplied BIOS images (or ITCM low vectors on ARM9) the exception vectors can be executed, but the APK still has no machine loop and cannot run games.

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
