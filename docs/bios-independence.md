# BIOS-independent boot: scope, architecture, and phased roadmap

This document proposes — and does not implement — a DraStic-style, BIOS-independent boot path for Duet. The goal is for Duet to run ordinary Nintendo DS software without executing Nintendo's ARM7/ARM9 BIOS or requiring a firmware dump, while keeping the current user-supplied BIOS/firmware path available as an optional compatibility fallback.

Nothing in this document changes the current boot behavior. Today:

- **Firmware boot** executes the user-supplied 16 KiB ARM7 BIOS, 4 KiB ARM9 BIOS, and 256 KiB firmware image.
- **Direct boot** skips the BIOS boot sequence and sets up RAM, CP15, registers, and the cartridge, but still requires a valid 256 KiB firmware image for user settings and header CRCs, and a user-supplied key table when an encrypted KEY1 secure area must be decrypted.
- Game-issued BIOS services (SWI calls, exception vectors, interrupt wait/halt helpers, decompression, etc.) are only available when the real BIOS runs; the synthetic test suites do not provide a replacement BIOS.

No Nintendo BIOS, firmware, ROM, or key-table data may be copied, bundled, or reconstructed from a dump. The replacement must be written from public hardware documentation and validated with independent tests.

## Why a BIOS-independent path

A clean-room boot path would:

- remove the legal and practical requirement to obtain three proprietary files before starting a game;
- make emulator startup deterministic across devices (language, nickname, calibration, RTC base, default settings);
- avoid depending on undocumented BIOS internals for common services;
- leave the real-BIOS/firmware path untouched for software that relies on exact BIOS behavior or encrypted data the open path cannot legally unlock.

It would **not** by itself make commercial games playable. Missing 3D geometry/rendering, host save-persistence wiring (EEPROM/FRAM/FLASH chips now exist in the core), sound capture, display capture, DSP/media instructions, and other hardware still limit compatibility independently.

## Scope and hard boundaries

### In scope

1. **ARM7 and ARM9 BIOS service replacement (HLE):** clean-room implementations of the documented BIOS SWI surface, exception-vector handling, interrupt wait/halt helpers, and the platform services games call during normal execution.
2. **Virtual boot-environment provider:** a clean-room replacement for the parts of the firmware image Duet currently consumes (user settings, language, nickname, touch calibration, RTC initialization, firmware/header identification), without reproducing Nintendo's firmware bytes.
3. **Boot orchestration:** a BIOS-free boot mode that initializes the machine and enters the cartridge without fetching from a real BIOS vector region or requiring a firmware file.
4. **Optional real-asset override:** retain firmware boot and direct boot with user-supplied BIOS/firmware/key table exactly as separate selectable paths. Selecting a BIOS-free mode must never silently load or execute supplied BIOS bytes.
5. **Test and diagnostics infrastructure:** synthetic tests and an optional local real-game probe harness that records milestones without including ROMs or proprietary files in the repository.

### Out of scope (and must be stated as unsupported)

- Bundling or extracting Nintendo keys, BIOS code, firmware data, or ROMs.
- Reproducing the firmware menu, cartridge menu, Wi-Fi setup, or PictoChat.
- Guaranteeing behavior for software that depends on undocumented BIOS timing, bugs, or internal RAM contents. The real-BIOS path remains the fallback for that software.
- Solving encrypted retail ROMs without a user-supplied key table. Existing direct boot leaves encrypted secure areas unchanged without a key table, and BIOS-driven encrypted KEY1 card traffic in Duet's emulated controller likewise cannot be decoded without the user-supplied key table. A BIOS-free path has the same legal/technical limit unless the user supplies a key table.
- Making 3D, host save persistence, sound capture, or other missing hardware appear implemented.

## Proposed architecture

Keep the existing dependency direction: CPU and memory remain independent of system policy, and platform-neutral services stay host-agnostic.

```
                 +-----------------------------+
                 |         Machine             |
                 |  boot orchestration         |
                 |  BIOS-free / real-BIOS mode |
                 +------+---------------+------+
                        |               |
             +----------v----+   +------v-------------+
             | Cpu (both)    |   | VirtualFirmware    |
             | SWI/exception |   | settings provider  |
             | hook          |   +--------------------+
             +------+--------+
                    |
          +---------v-----------+
          | BiosHle (system/)   |
          | - Arm7BiosServices  |
          | - Arm9BiosServices  |
          | - vector/trap glue  |
          +---------+-----------+
                    |
     +--------------+---------------+
     |                              |
+----v----+                   +-----v------+
| Memory  |                   | Peripherals |
| Bus/RAM |                   | Timer, IRQ, |
| BIOS    |                   | RTC, IPC,   |
| vectors |                   | card, etc.  |
+---------+                   +------------+
```

### 1. SWI intercept and synthetic vectors

- Add a small callback interface owned by `Cpu` (for example a `SwiHandler`/service hook installed by `Machine`). The CPU decode path recognizes ARM and Thumb `SWI` and dispatches to the hook with the CPU model and 24-bit comment; if no hook is installed, behavior matches today. The hook runs synchronously in the CPU slot and may read/write registers and memory through the existing bus. No heap allocation on the fast path.
- In BIOS-free mode, `MemoryBus` supplies clean-room vector/trap pages (or the CPU exception path invokes `BiosHle` directly): ARM7 low vectors and ARM9 high/low vectors must handle Undefined, SWI, Prefetch Abort, Data Abort, IRQ, and FIQ without requiring an uploaded Nintendo BIOS. The vector bytes must be original, minimal constants generated by Duet, not extracted from BIOS dumps.
- Interrupt wait/halt services must integrate with the existing `InterruptController`, timer/display/card IRQ sources, and the ARM7 halt state. Where real BIOS behavior waits with interrupts masked/unmasked, the HLE service must poll the same `IE & IF`/wake conditions as the scheduler rather than inventing a second timing model.
- Keep real-BIOS services and HLE services mutually exclusive per boot session. A debug flag may log unhandled SWIs/milestones, but production behavior must be deterministic.

### 2. BIOS service modules

Define a platform-neutral `duet::system::BiosHle` (or `duet::bios`) layer with separate ARM7 and ARM9 service tables. Implement in groups, from public documentation:

- **ARM7:** decompression/filtering (LZ77, Huffman, run-length, difference filters), bit-unpack, CRC-16, division/square-root helpers where not already handled by hardware, interrupt wait/halt/sleep helpers, sound-driver control calls, RTC/date helpers, card/secure-area-related calls, and the documented reset/miscellaneous calls.
- **ARM9:** the documented ARM9 SWI entry points and wrappers that interact with ARM7 IPC, interrupt wait helpers, cache/TCM-related calls where applicable, and miscellaneous reset/power calls.
- **Unknown or privileged calls:** return the documented failure/error convention or raise the same exception class as hardware; never silently no-op unless the public documentation specifies it. Track which SWIs each test ROM exercises.

Exact SWI numbers and register/return conventions must be enumerated from public hardware documentation during Phase 0 and captured in tests, rather than inferred from a BIOS dump. Service implementations must not call into a real BIOS image or reuse Nintendo code.

### 3. Virtual firmware and settings provider

- Introduce a provider interface (for example `FirmwareProvider`) with two implementations:
  - **Real firmware:** the existing validated 256 KiB `Firmware` with SPI flash behavior.
  - **Virtual firmware:** clean-room generated defaults (fixed documented language/nickname, neutral touch calibration, deterministic RTC base, version/identifier bytes selected by Duet) exposed through the same user-settings/header accessors and an SPI flash-compatible response path. Generated bytes must be original, not copied from a firmware dump.
- Boot orchestration reads settings through the provider instead of assuming a real firmware object. A BIOS-free session must start with no firmware file, no BIOS files, and no key table unless the user explicitly supplies one for encrypted content.
- Preserve the current real-firmware path and diagnostics unchanged. Add a distinct `BootMode` (for example `BiosFree`) rather than weakening validation of `Firmware`/`Direct`; existing tests and callers keep their current contracts.

### 4. Boot orchestration

- Add `Machine::bootBiosFree()` (name provisional) that:
  1. validates only the cartridge (and key table if present), using the existing cartridge validation;
  2. resets the machine;
  3. applies the documented direct-boot RAM/CP15/register/cartridge state, using virtual firmware settings instead of a real firmware image;
  4. installs the `BiosHle` hooks and clean-room vector pages;
  5. starts both CPUs at the cartridge entry points (or a minimal clean-room startup stub that enters them).
- Do not run or mount user BIOS bytes in this mode even if they remain loaded in host memory from an earlier selection. Switching modes must fully reset and detach the real BIOS path.
- The existing `bootFirmware()` and `bootDirect()` remain available. Android/JNI/session validation must allow BIOS-free start without BIOS/firmware files and report the same stable diagnostics for missing/bad cartridge or key table.
- Encrypted secure areas: reuse the existing clear/destroyed/all-zero handling and user-supplied key-table decryption. Without a key table, leave encrypted bytes untouched and surface a diagnostic; never fabricate decrypted data.

### 5. Host/Android integration

- Add the new boot mode to `EmulatorSession` and JNI, with a validation matrix that shows which assets are required per mode (cartridge only for BIOS-free; firmware/BIOS for firmware boot; firmware + cartridge, optional key table, for direct boot).
- Expose a clear Android loader choice such as **Built-in BIOS (no BIOS/firmware files needed)** alongside the existing firmware/direct options. Do not remove the existing pickers or automatically reuse stale selections.
- Update `docs/boot.md`, `docs/execution.md`, `docs/android.md`, and `README.md` when implementation starts; state that BIOS-free mode still needs the user's ROM and does not include keys or Nintendo files.

## Phased roadmap

Each phase ends with tests and documentation before the next begins. Phases 1-3 can proceed behind an internal feature flag so current boot behavior is unchanged until Phase 4.

| Phase | Deliverable | Exit criteria |
|---|---|---|
| 0. Inventory and contracts | Enumerate documented ARM7/ARM9 SWIs, vector/exception behavior, firmware settings consumed by boot, and existing tests. Define the hook/provider interfaces and a synthetic SWI test matrix. | No code changes required. Every planned service has a public-documentation reference and a test case signature; legal/clean-room notes recorded. |
| 1. SWI hook and virtual vectors | Add the CPU SWI hook and clean-room vector/trap support; wire a no-op/unsupported service table initially. | Both CPU models dispatch ARM/Thumb SWIs to a test hook; existing real-BIOS behavior is byte-for-byte unchanged when no hook is active; synthetic exception tests run without any uploaded BIOS. |
| 2. Virtual firmware and settings provider | Add the provider abstraction, a clean-room generated firmware implementation, and provider-aware boot setup. Keep real firmware validation separate. | Boot state and settings tests pass with no firmware mounted; existing firmware validation/SPI tests unchanged; generated bytes are independently defined by Duet. |
| 3. ARM7/ARM9 BIOS service groups | Implement documented SWI groups incrementally (decompression/checksum/bit-unpack, math, wait/halt/power, sound-driver hooks, RTC/card/IPC helpers). Unknown calls have documented failure behavior. | Each SWI group passes synthetic vector tests through real CPU stepping; no real BIOS is read; coverage counters/logging show which calls real diagnostics exercise. |
| 4. BIOS-free boot mode | Add boot orchestration and `EmulatorSession`/JNI/Android mode selection; keep firmware/direct boot intact. | A synthetic cartridge boots from both CPUs with zero BIOS/firmware assets; optional real BIOS/firmware paths still pass their full suites; mode-switch/reset and error diagnostics tested. |
| 5. Compatibility hardening | Add local-only real-game probes (not CI fixtures) with milestone logging: SWIs used, abort vectors, display/audio/input state, unhandled services. Fix only demonstrated hardware/HLE bugs with regressions. | A compatibility matrix records boot method, exact ROM title/code, observed frames/audio/input, and remaining failures without claiming gameplay beyond evidence. Optional real-BIOS fallback remains green. |

Estimate the effort as several focused milestones rather than a single change: Phase 3's service table is the largest correctness surface, and Phase 5 will expose missing hardware beyond BIOS (notably 3D, host save persistence/backing wiring, and sound capture). Do not schedule or advertise a release, tag, or APK until the chosen phase's tests and independent review are complete.

## Validation and non-copyright strategy

- **Synthetic first:** unit tests for every SWI with known inputs/outputs derived from public documentation; synthetic ROMs that execute SWIs, take exceptions, wait for IRQs, and verify memory/register effects without proprietary files. Clearly label fixtures as synthetic.
- **Real-asset tests stay local:** any user-supplied BIOS/firmware/ROM/key-table files remain outside the repository and are never staged or committed. Probes report exact ROM title/code, boot method, frame counts, screen stats, audio sample counts, and abort/unhandled counters.
- **Independent review:** review the HLE service implementations and vector code for originality, missing architectural effects, register clobbering, and test coverage before enabling the mode by default.
- **No false claims:** until a phase is implemented and tested, describe it as planned. Do not present `DISP3DCNT`/`GXSTAT` stubs as 3D or report visible frames as title-screen/gameplay completion.
