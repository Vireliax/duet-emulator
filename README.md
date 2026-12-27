# Duet

Duet is an original, open-source Nintendo DS emulator, designed first for Android and built around a platform-independent C++17 core. Windows support is a future goal; it is not part of the current build scope.

> **Status: early CPU foundation.** Duet cannot run games yet. The repository contains project documentation, a minimal Android shell, and a platform-independent C++17 CPU foundation for the ARM946E-S (ARM9) and ARM7TDMI (ARM7). There is no memory bus, exception model, or emulated machine yet.

## Direction

- **Performance with evidence:** correct interpreter first, then measured JIT, SIMD, fastmem, and rendering improvements.
- **Correctness first:** a software renderer is the reference; compatibility is never traded for artificial frame-rate gains.
- **Android first:** Kotlin application shell, Android NDK native core, Oboe audio, Vulkan with an OpenGL ES fallback.
- **Local multiplayer only:** future LAN discovery and synchronized local wireless between Duet instances. No matchmaking, cloud service, or dedicated servers.
- **Independent implementation:** melonDS, DSperate, DraStic, and hardware documentation inform design and testing; their implementations are not copied.

## Repository layout

```text
app/                    Minimal Android shell (Kotlin)
native/                 Platform-neutral C++17 CPU core, Android JNI library, and host tests
docs/                   Architecture and performance policies
scripts/                Release-note extraction
.github/workflows/      Android CI and tagged-release workflows
PROJECT_REPORT.md       Research findings, feasibility, and constraints
CONTRIBUTING.md         Contribution, branch, commit, and clean-room rules
CHANGELOG.md            Release history and unreleased changes
```

The planned emulator modules and dependency rules are described in [docs/architecture.md](docs/architecture.md).

## CPU foundation (Milestone 1)

The first emulator module is a correctness-first interpreter foundation shared by both DS processors, selected with `CpuModel::Arm7Tdmi` or `CpuModel::Arm946eS`:

- **Architectural state:** shared R0–R7 and non-FIQ R8–R12, FIQ R8–R14, banked R13/R14 and SPSRs for FIQ, IRQ, Supervisor, Abort, and Undefined modes, User/System sharing, and deterministic reset into Supervisor mode with IRQ/FIQ masked. CPSR bits are masked per model (ARM9 keeps the Q flag).
- **ARM state:** all 16 data-processing opcodes with immediate operands, immediate shifts, and register-specified shifts (`LSL`, `LSR`, `ASR`, `ROR`, `RRX`); `B`, `BL`, and `BX`; all 15 condition codes. ARM946E-S additionally implements `BLX` (immediate and register) and `CLZ`.
- **Thumb state:** formats 1–5 (except `MUL`), 12, 13, 16, 18, and 19, including ARM/Thumb interworking through `BX`. The `BL`/`BLX` pair and format-5 `BLX` are gated to ARM946E-S.
- **Step result:** unsupported encodings return `StepResult::Unimplemented` without changing registers, flags, or the PC.

Not implemented yet: loads and stores, push/pop, LDM/STM, multiplies, saturation/DSP instructions, MRS/MSR, SWI and exceptions, CP15/TCM/caches, cycle timing, MMIO, and data memory. Those arrive in later milestones.

## Running the CPU tests

The CPU core has no Android or OS dependencies. With CMake 3.22.1+ and a C++17 compiler:

```bash
cmake -S native -B native/build/host -DDUET_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build native/build/host --parallel
ctest --test-dir native/build/host --output-on-failure
```

CI runs these commands in the `cpu-tests` job on Linux before building the Android debug APK.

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

Duet does not include Nintendo BIOS, firmware, or commercial game files. Users must supply any system files and games they are legally entitled to use. Do not attach or link such files in issues, pull requests, discussions, or release artifacts.

## Contributing

Read [CONTRIBUTING.md](CONTRIBUTING.md) before opening a pull request. Research references and verified findings are kept in [PROJECT_REPORT.md](PROJECT_REPORT.md).

## License

Duet is licensed under the GNU General Public License v3.0 or later (`GPL-3.0-or-later`). See [LICENSE](LICENSE).
