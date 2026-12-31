# BIOS and firmware independence

This document records Duet's progress toward running ROMs without requiring user-supplied system files, the licensing and compatibility findings behind the built-in fallback assets, and the limits that remain. It replaces the earlier proposal-only version of this page.

## Status

Branch `feat/bios-firmware-independence` adds an automatic, ROM-only **direct boot** path that fills missing firmware and BIOS files with Duet's own built-in fallback assets. It is not a complete BIOS-free boot environment or a complete firmware replacement:

- **Built-in default firmware** is an original, generated 256 KiB settings/header image for direct boot -- not a bootable firmware with a menu, boot code, or Nintendo data.
- **Built-in BIOS helper** is the BSD-2-Clause FreeBIOS NTR ARM7/ARM9 pair. It is legally reusable and works for direct-boot vectors/services, but it has no Nintendo-style boot flow and is unsuitable as complete firmware-boot BIOS.
- **No complete clean-room BIOS/firmware boot** has been implemented. Explicit firmware boot still requires authentic user-supplied firmware and BIOS images.
- **HeartGold with built-in assets** does not render the ESRB screen: it stays solid blue and idles. Authentic user-supplied BIOS and firmware remain the working combination (details below).

Nothing in this work bundles Nintendo BIOS, firmware, keys, ROMs, or other copyrighted data. All built-in bytes are original Duet-generated data or BSD-2-Clause FreeBIOS data with its notice preserved (see `THIRD_PARTY_NOTICES.md`). User-supplied files remain optional and always take precedence.

## What changed

- `duet::firmware::Firmware` gained `FirmwareOrigin {None, User, BuiltIn}`, `origin()`, `isBuiltIn()`, `generateDefaultImage()`, and `loadDefault()`. `Firmware::load()` records `User`; `clear()` resets to `None`. The generated image has a valid header, Wi-Fi block/CRC, and two default user-settings areas only.
- `duet::memory::MemoryBus` loads the padded FreeBIOS NTR images through `loadBuiltinArm7Bios()` and `loadBuiltinArm9Bios()` and records `BiosOrigin {None, User, BuiltIn}` per CPU. User uploads still record `User`; built-ins are installed only when the matching asset is missing.
- `BootMode::Auto` was added to the boot controller/session. Auto resolves to ROM-only direct boot, installs built-in firmware/BIOS only when missing, preserves any user-loaded assets, and requires a validated ROM. Explicit `BootMode::Direct` keeps its contract (loaded firmware, user or built-in, plus a validated ROM). Explicit `BootMode::Firmware` stays authentic-user-only and rejects any built-in firmware/BiOS with `SessionError::FirmwareBootUnsupported` (value 23, name `firmware-boot-unsupported`).
- `EmulatorSession` exposes `firmwareBuiltIn()`, `arm7BiosBuiltIn()`, and `arm9BiosBuiltIn()`. JNI adds `nativeBuiltinMask(handle)` (bit 1 firmware, bit 2 ARM7 BIOS, bit 4 ARM9 BIOS) and changes `nativeCheckBoot`/`nativeStart` to the single-argument Auto path.
- The Android loader no longer shows a firmware/direct radio selector. It automatically uses Auto, labels built-in fallbacks in the optional rows (`Built-in defaults (auto)`, `FreeBIOS helper (auto)`), keeps the user pickers optional, and uses the normal flow Select ROM -> Launch -> Play.
- `SystemBus` now accepts halfword accesses to `AUXSPIDATA` (`0x040001A2`) on both CPU banks, mirroring the existing `SPIDATA` halfword path. HeartGold's ARM7 issued a 16-bit `STRH` there and aborted before this fix.

## Licensing and compatibility findings

### FreeBIOS (melonDS freebios)

Source inspected outside the repository: `freebios/src/bios_common.s`, `freebios/FreeBIOS_Data.h`, and `freebios/drastic_bios_readme.txt` in the melonDS repository.

- **License:** BSD-2-Clause, "Copyright (c) 2013, Gilead Kutnick. All rights reserved." Redistribution and use in source and binary forms, with or without modification, are permitted provided the copyright notice, conditions, and disclaimer are retained. Duet keeps the full notice in the generated array header (`native/src/memory/builtin_bios.cpp`), in `THIRD_PARTY_NOTICES.md`, and links it from `README.md`.
- **Provenance:** FreeBIOS is an independent custom BIOS replacement, not affiliated with or derived from Nintendo's BIOS. The NTR images are 1,876 bytes (ARM9) and 8,240 bytes (ARM7), zero-padded to Duet's 4 KiB ARM9 and 16 KiB ARM7 mappings.
- **Coverage:** it provides both ARM7 and ARM9 vector tables and SWI handlers for direct-boot use. A native test executes FreeBIOS SWI 09h (signed divide) through each CPU's reset vector and verifies `100 / 7 -> r0=14, r1=2` and return to Supervisor mode on ARM7 and ARM9.
- **Why it is not suitable as complete firmware-boot BIOS:** the reset handler is an infinite loop, Huffman decompression is a stub (`swi_huffman_decompress` branches to `swi_complete`), and there is no Nintendo-style firmware/cartridge boot or decryption flow. It cannot run the firmware boot sequence, so Duet never presents it as complete firmware and explicit firmware boot rejects it.
- **HeartGold probe:** with FreeBIOS, the game did not abort once `AUXSPIDATA` halfword access was added, but it never progressed past a solid blue screen (see evidence below). The SWI trace showed only implemented FreeBIOS services, not the Huffman stub, so the stall's root cause is not yet identified.

### Built-in default firmware

`Firmware::generateDefaultImage()` writes an original 256 KiB image with identifier `MAC`, original-DS console type, valid 256 KiB chip-size and boot-part address fields, user-settings offset `0x3FE00`, a zeroed `0xE0`-byte Wi-Fi block with matching CRC, and two default user-settings areas at `0x3FE00`/`0x3FF00` (version 5, counters 0/1, zeroed payload, matching CRC-16). `Firmware::loadDefault()` marks it `FirmwareOrigin::BuiltIn`.

It supplies firmware validation fields and deterministic user settings to direct boot. It contains no boot code, menu, or Nintendo data, and is never treated as bootable firmware. Explicit `BootMode::Firmware` rejects it with `FirmwareBootUnsupported`.

## Automatic boot policy

| Flow | Validation | Assets used |
|---|---|---|
| Auto (Android/JNI/default session) | validated ROM required | installs generated firmware + FreeBIOS ARM7/ARM9 only when missing; keeps user-loaded firmware/BIOS (user precedence); resolves to Direct |
| Direct (explicit session/machine API) | loaded firmware + validated ROM | requires firmware (user or built-in) + valid ROM; fresh session still reports `MissingFirmware` |
| Firmware (explicit session/machine API) | user firmware + both user BIOS; optional ROM validated when present | rejects any built-in firmware/BIOS with `FirmwareBootUnsupported` |

Explicit modes remain available to native callers/tests; Android and JNI always use Auto.

## Android UI

The obsolete boot-mode radio group was removed. The loader lists the ROM plus optional firmware (256 KiB), ARM7 BIOS (16 KiB), ARM9 BIOS (4 KiB), and key table (4,168 bytes) rows. When Auto will supply a fallback, the row reads `Built-in defaults (auto)` or `FreeBIOS helper (auto)`; otherwise it shows the selected user file name or `Not selected`. The primary button reads `Launch`, and status text guides the normal flow (`Choose a Nintendo DS ROM to launch.`, `Ready to launch.`, `Launching...`). User-selected files still override built-ins automatically. Error messages include `firmware-boot-unsupported` for the defensive internal path.

## Verification and local real-game evidence

All eight host suites pass on 2026-12-31: **91,550 checks, 0 failures** (CPU 28,630; memory 723; CPU-memory 25,000; audio 3,166; cart 5,505; system 20,895; boot 6,997; session 634). New coverage includes:

- generated default firmware validation, header/Wi-Fi/settings layout, origin tracking, user override, and clearing;
- FreeBIOS image integrity/padding, origin tracking, user replacement, and real SWI 09h divide execution on ARM7 and ARM9;
- direct boot with built-in firmware + FreeBIOS (settings copy at `0x027FFC80`, vector mapping, BIOSPROT blocking after handoff, cartridge entry execution);
- session Auto boot with no user assets, persistence across stop/start, explicit Direct/Firmware contracts, `FirmwareBootUnsupported`, and mixed user/built-in origin preservation;
- `AUXSPIDATA` halfword access through `SystemBus`, including low-byte transfer, upper-byte ignore, per-CPU isolation, rejection of 32-bit access, and transfer completion.

Local HeartGold probes used user-supplied files kept outside the checkout and never committed: `Pokemon - HeartGold Version (USA).nds` (`POKEMON HG`, `IPKE`), supplied firmware, ARM7/ARM9 BIOS images, and no key table.

- **User-file direct boot (authentic BIOS/firmware):** renders the ESRB notice at frame 150, fades by frame 300, and shows `GAME FREAK PRESENTS` from frame 600 through 900. No title screen or gameplay was demonstrated (3D remains unimplemented).
- **Generated firmware + authentic BIOS:** renders the ESRB notice normally, so the generated settings/header image is compatible with this stage and is not the blocker.
- **FreeBIOS + any firmware:** does not render the ESRB screen. Initially it aborted at frame 11 (tick 93,445) on ARM7 `STRH r1,[r0]` at `0x037FF8B4` with `r0=0x040001A2` (Abort mode). After the `AUXSPIDATA` halfword fix, the run no longer aborts but stalls on solid blue frames (`#0808DE`) from frame 60 through frame 420. ARM9 idles in `while(1)` at `0x020D21EC-0x020D21F8` (`0x020D21F8` is `b 0x020D21F4`, calling the ARM9 WFI routine at `0x020D3F58`), and ARM7 idles in FreeBIOS `swi_halt` at `0x1158`. SWI traces showed ARM9 Thumb SWI 0x03 (WaitByLoop, 25 calls) and 0x0B (CpuSet, 1 call); ARM7 used 0x03 (8,914), 0x06 Halt (3,818), 0x0B (1), and 0x0E CRC16 (2), all implemented in FreeBIOS; the Huffman stub (0x13) was never called. Root cause is not identified; do not treat FreeBIOS as booting HeartGold.
- **User-file firmware boot:** still fails with an ARM9 Undefined Instruction at `0x02800000` and produces no display or audio (the no-key-table KEY1 gap documented in `docs/boot.md`).

## Remaining work and limits

- Built-in FreeBIOS does not boot firmware and has not booted HeartGold; its HeartGold stall needs further investigation (interrupt/software-IRQ handling, cache/TCM, timing, or direct-boot expectations are untested hypotheses, not conclusions).
- A complete BIOS-free environment (HLE SWI services, clean-room vectors, and generated interactive firmware boot) remains unimplemented; the roadmap phases for those are still future work.
- Authentic user-supplied BIOS/firmware remains the accurate compatibility path. User files are never overwritten by built-ins.
- Other known hardware gaps (3D engine, sound/display capture, microphone, save persistence in session/Android, wireless) still prevent commercial title screens/gameplay independently of BIOS/firmware status.
