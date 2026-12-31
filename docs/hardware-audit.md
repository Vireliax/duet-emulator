# Nintendo DS hardware gap audit

**Date:** 2026-12-31
**Scope:** Duet's platform-neutral C++17 core (`native/`) and its Android/JNI wrapper (`app/`, `native/src/jni.cpp`), on branch `feat/hardware-completion` (based on released `main` at `e13d684`).
**Method:** source inspection of every core subsystem, comparison against public DS hardware documentation (principally GBATEK), and the existing synthetic/test evidence. No Nintendo code, BIOS, firmware, keys, or ROM data was used or added. This is a gap audit, not a claim of full Nintendo DS compatibility: no commercial game has been demonstrated to reach its title screen or gameplay.

A status word describes the current code, not the original hardware:

- **Implemented** — the documented register/behavior surface is modeled for the original DS and covered by tests; remaining uncertainties are listed in the component section.
- **Partial** — a working subset exists, or a register/feature is modeled without full behavior.
- **Stub** — registers exist only to return plausible status (called out inside the covering area).
- **Missing** — no usable implementation exists; accesses typically abort or fall through as unmapped.

## Summary

| # | Area | Status | Priority | Main remaining gap |
|---|---|---|---|---|
| 1 | ARM9 CPU (ARM946E-S) | Partial | P1 | saturation/DSP/media instructions, remaining ARMv5T encodings |
| 2 | ARM7 CPU (ARM7TDMI) | Partial | P1 | saturation/DSP instructions, remaining ARMv4T edge cases |
| 3 | ARM9 CP15 / TCM / caches | Partial | P2 | immediate/no-timing model, `U`/`XP` bits, coprocessors other than CP15 |
| 4 | Memory map and bus | Partial | P2 | DSi/debug regions, exact ARM9 BIOS window decode |
| 5 | Interrupt controller | Partial | P1 | GBA-slot, geometry-FIFO, hinge, Wi-Fi reason/sources |
| 6 | Hardware timers | Implemented | P2 | deterministic slot timing rather than cycle-exact silicon timing |
| 7 | DMA | Partial | P1 | main-memory-display, GBA-cartridge, geometry-FIFO and wireless triggers |
| 8 | IPC | Implemented | P3 | no known functional gap for original DS sync/FIFO |
| 9 | Keypad and EXTKEYIN | Implemented | P3 | X/Y/DEBUG/hinge are host-only; no rumble/debug hardware |
| 10 | Touchscreen (TSC2046) | Partial | P2 | no settling/debounce, fixed battery/temperature/AUX, /PENIRQ not an IRQ |
| 11 | RTC (S-35180-class) | Partial | P1 | INT1 frequency modes, oscillator adjustment timing, persistence |
| 12 | Powerman (SPI device 0) | Partial | P1 | register model only; engines/backlight/shutdown not gated |
| 13 | SPI host | Implemented | P3 | reserved device 3 returns `0xFF` by design |
| 14 | Firmware, BIOS, boot | Partial | P0 | BIOS-free HLE boot absent; firmware boot not reaching handoff in diagnostic |
| 15 | 2D graphics engines | Partial | P1 | VBlank snapshot rendering, display/capture modes, 3D layer |
| 16 | 3D graphics engine | Missing (status stubs only) | P0 | geometry, rendering, textures, clear image, fog, edge marking |
| 17 | Display capture, VRAM/main-memory display | Missing | P1 | capture unit and display-source switching |
| 18 | Sound channels and mixer | Partial | P2 | hold bit, repeat corner cases, power gating by Powerman |
| 19 | Sound capture and microphone | Missing | P1 | capture units `0x04000508-0x0400051F`, microphone input |
| 20 | Game Card controller and encryption | Partial | P1 | write transfers, DSi/3DS commands, NAND/IR, timing detail |
| 21 | Save chips and persistence | Partial | P1 | chips implemented in core; host/Android/session backing-store wiring absent |
| 22 | Wireless, IR, local multiplayer | Missing | P2 | entire wireless/IR/RFU hardware and synchronization |
| 23 | Android/JNI/session integration | Partial | P2 | no save-backup selection/persistence, no 3D/capture, no DEBUG/hinge UI |
| 24 | Firmware/cartridge menu UI | Missing | P2 | no DS firmware settings menu or cartridge menu emulation |

**Counts:** 24 audited areas — **4 Implemented**, **15 Partial**, **5 Missing** (the 3D area has status stubs `DISP3DCNT`/`GXSTAT` but no engine).

## Priority key

- **P0** — blocks boot or any 3D game from running at all.
- **P1** — blocks most commercial games from progressing past initialization, menus, or gameplay.
- **P2** — compatibility/accuracy or UX gap that matters after P0/P1 work.
- **P3** — low-risk polish or documented model boundary.

## 1. CPU and memory

### 1.1 ARM9 (ARM946E-S) — Partial (P1)

**Implemented:** ARM and Thumb interpreters, all condition codes, data processing with shifts, `MUL`/`MLA`/`UMULL`/`UMLAL`/`SMULL`/`SMLAL`, `SWP`/`SWPB`, `MRS`/`MSR`, branches, `BX`/`BLX`, `CLZ`, single/halfword/signed transfers, `LDM`/`STM` including the `S`-bit forms, `SWI`, CP15 `MRC`/`MCR`, reset/undefined/SWI/prefetch-abort/data-abort/IRQ/FIQ exceptions, model-specific PC interworking, Q flag, multi-word abort rollback, deterministic reset.

**Gaps:** ARMv5TE saturation instructions (`QADD`/`QSUB`/`QDADD`/`QDSUB`), DSP multiplies (`SMULxy`/`SMLAxy`/`SMULWy`/`SMLAWy`/`SMLALxy`), `LDRD`/`STRD`, `PLD`, `BKPT`, `MCRR`/`MRRC` and coprocessors other than CP15, and any ARMv5T encoding not covered by the tests. Unsupported encodings return `StepResult::Unimplemented` without state change rather than executing.

**Impact:** missing instructions trap to Undefined and can stop game code; most games avoid DSP ops but toolchains/media code may use them. Remaining corner cases reduce general robustness.

**Dependencies:** none external; decoder/exception core only.

### 1.2 ARM7 (ARM7TDMI) — Partial (P1)

**Implemented:** the shared ARM/Thumb interpreter (with ARM7TDMI model differences such as `BLX`/`CLZ` being Undefined, ARM7TDMI multiply-overlap refusals, `LDR PC` word-aligned behavior), exceptions, full CPSR banking, and `SWP`/`SWPB`.

**Gaps:** ARMv4T saturation/DSP extensions do not exist on ARM7TDMI (so none are missing for this core), but remaining decode/edge coverage, GBA-mode CPU state (`0x40` HALT request is a no-op), and sleep mode are absent. As with ARM9, unsupported encodings return `Unimplemented`.

**Impact:** shared decoder gaps affect both CPUs; GBA mode and sleep are deliberately unmodeled and can stall software that relies on them.

**Dependencies:** shared CPU core.

### 1.3 ARM9 CP15, TCMs, caches — Partial (P2)

**Implemented:** ID/feature registers, control `c1`, cacheable/bufferable/access-permission bitmaps `c2`/`c3`/`c5`, protection regions `c6`, cache maintenance `c7`, TCM region `c9`, process IDs `c13`, legacy wait-for-interrupt no-op; 32 KiB ITCM, movable 16 KiB-default DTCM with size/alignment validation; 8 KiB I-cache and 4 KiB D-cache with deterministic replacement and write-back/write-through rules.

**Gaps:** caches/TCMs are functional but immediate (no cycle timing); `c1` endianness bit is stored only; `U` (unaligned-access) and `XP` bits are unimplemented; cache and TCM contents are not snooped by ARM7/host writes; exact ARM9 BIOS window decode is a documented ambiguity (4 KiB image mirrored over 64 KiB vs. 32 KiB per some documentation); cache lockdown/way operations beyond the implemented `c7` set are not modeled.

**Impact:** generally invisible to games that flush caches correctly; media/cache-lock code or non-cache-line-aligned self-modifying code can diverge.

**Dependencies:** CPU core and memory bus; no external service.

### 1.4 Memory map and bus — Partial (P2)

**Implemented:** 4 MiB main RAM mirrored, 32 KiB shared WRAM with `WRAMCNT`, 64 KiB ARM7 private WRAM, user-uploaded ARM7 (16 KiB) and ARM9 (4 KiB) BIOS mappings, `BIOSPROT` read restrictions driven by executing PC, validated exact-width MMIO bus with per-CPU ownership, empty GBA-slot open-bus windows `0x08000000-0x0AFFFFFF`, and strict failure for unmapped addresses.

**Gaps:** no DSi/3DS memory regions or extended mode, no debug/IO regions beyond those listed, no GBA cartridge/SRAM space (open bus only), and no BIOS/firmware write-back. Unmapped accesses raise Prefetch/Data Abort.

**Impact:** fine for original-DS direct boot; DSi-only software and GBA-slot features abort or get open bus.

**Dependencies:** none.

## 2. System control and timing

### 2.1 Interrupt controller — Partial (P1)

Both CPUs have `IME` (bit 0 only), `IE`/`IF` with implemented masks and level-triggered IRQ output. Implemented ARM9 mask `0x003F3F7F`: bits 0-2 display, 3-6 timers, 8-11 DMA, 12 keypad, 13 GBA slot (bit present, **no source**), 16-20 IPC/Game Card, 21 geometry FIFO (bit present, **no source**). ARM7 mask `0x01DF3FFF`: bits 0-13 (including RTC bit 7 now sourced), 16-20 IPC/Game Card, 22 hinge (**no source**), 23 SPI (sourced), 24 Wi-Fi (**no source**).

**Implemented sources:** display VBlank/HBlank/VCount, timers 0-3, RTC `/INT` falling edge into bit 7 (only with `RCNT` in general-purpose mode and SI interrupt enabled), DMA completion, keypad, IPC, Game Card 19/20, SPI 23.

**Gaps:** no GBA-slot IRQ 13, geometry-FIFO IRQ 21, hinge IRQ 22, or Wi-Fi IRQ 24 sources; no FIQ sources from peripherals; no DSi `IE2`/`IF2`.

**Impact:** the missing sources correspond to missing GBA slot, 3D, lid-closed wake, and wireless hardware.

### 2.2 Hardware timers — Implemented (P2)

Four private 16-bit up-counter timers per CPU with prescalers F/1, F/64, F/256, F/1024, cascade, reload, start/stop, exact chunked ticking without drift, and IRQ bits 3-6. Documented emulator choices: prescaler phase resets on start/stop/prescaler change; Timer 0 masks cascade; a cascade chain propagates within one tick call.

**Gaps/limits:** deterministic slot-based ticking is not a claim of cycle-accurate silicon phase/timing, and the CPU interleave is a fixed ARM9, ARM7, ARM9 schedule. Timers are not gated by Powerman power bits.

**Impact:** usually none for software that polls/uses timer IRQs with tolerance; tight cycle-count code may differ.

### 2.3 DMA — Partial (P1)

Each CPU has four channels with SAD/DAD/CNT, ARM9 `DMAnFILL`, count/address/control masks, immediate and display-derived triggers, cartridge DMA, one unit per controller per tick, lower-index priority, repeat, pass IRQs, CPU slot skipping, and bus transfers under the owning CPU.

**Gaps:** the trigger enum names `MainMemoryDisplay` (4), `GbaCartridge` (6), `GeometryFifo` (7), and `Wireless` (8), but no source raises them because display capture/main-memory display, GBA slot, 3D geometry FIFO, and wireless are missing. Timing is one unit per master tick rather than hardware bus-cycle granularity; there is no sound-capture DMA trigger (the sound unit's internal refill is separate and implemented). Powerman gating is absent.

**Impact:** games using main-memory display/3D FIFO/wireless DMA wait forever; ordinary VRAM/RAM/display-start/cartridge transfers work.

### 2.4 IPC — Implemented (P3)

Shared `IPCSYNC`, per-CPU `IPCFIFOCNT` views, two 16-word FIFO queues, `IPCFIFOSEND`/`IPCFIFORECV`, error/flush W1C, and edge-triggered IRQ bits 16-18. No known functional gap for the original DS block within the documented deterministic model.

### 2.5 Keypad and EXTKEYIN — Implemented (P3)

Shared active-low `KEYINPUT`, private `KEYCNT` per CPU, host button API, keypad IRQ bit 12 with documented evaluation policy. `EXTKEYIN` (ARM7 read-only, idle `0x7F`) exposes pen-down bit 6 (cleared while touched and `/PENIRQ` enabled) plus host-only X (bit 0), Y (bit 1), DEBUG (bit 3), and hinge-closed (bit 7) inputs via `Touchscreen` and `EmulatorSession`.

**Gaps:** the extra buttons/hinge have no physical sensor model and are host flags only; there is no rumble or debug hardware; `EXTKEYIN` writes are ignored (read-only).

### 2.6 Touchscreen (TSC2046 on SPI device 2) — Partial (P2)

Implemented SPI command/reply framing, chip select, 12/8-bit conversions, X/Y/Z1/Z2/battery/temperature/AUX channels, released readings, and power-down modes 0/2 for `/PENIRQ`. Pressure scales Z2; X/Y stay pixel-exact.

**Gaps:** no analogue settling or pen debounce delay; battery, temperature, and AUX are fixed values; pressure does not change X/Y or the pen-down flag; `/PENIRQ` is visible through `EXTKEYIN`/channel reads but not wired to an interrupt controller input.

**Impact:** games that only poll touch work; games relying on pen IRQ timing or realistic ADC noise may differ.

### 2.7 RTC (S-35180-class, ARM7 `0x04000138`) — Partial (P1)

**Implemented:** bit-banged port with LSB-first and bit-reversed commands, status 1/2, date-time, time-only, alarm 1/2, clock-adjust, free registers, leap-year handling, deterministic 2024-01-01 epoch with one second per 33,513,982 master cycles. Alarm 1 fires when status-2 bits 0-3 = 4; alarm 2 fires when status-2 bit 6 is set; per-field compare-enable bit 7 (hour compare includes AM/PM in both 12- and 24-hour modes); alarms evaluate at second 00; flags are status-1 bits 4/5, read-to-clear; status-1 GP bits persist; `/INT` asserts while an enabled alarm flag is set. `/INT` is wired to SIO SI; a high-to-low edge raises ARM7 IRQ 7 when `RCNT` is in general-purpose mode (`(rcnt & 0xC000) == 0x8000`) and bit 8 (SI interrupt enable) is set. Enabling bit 8 while `/INT` is already low creates no edge.

**Gaps:** INT1 frequency/per-minute modes, oscillator-adjustment timing (byte stored, tick rate unchanged), DSi extended commands, battery-backed persistence across `Machine::reset()`/runs, and host wall-clock synchronization. The epoch is fixed and deterministic.

**Impact:** games reading the date/time and using alarms work within the model; games expecting real wall-clock date, alarm frequency modes, or persistence across sessions differ.

### 2.8 Powerman (Mitsumi 3152A/3205B on SPI device 0) — Partial (P1)

**Implemented:** index protocol with auto-increment and old-DS/DS-Lite register mirroring, control register (sound amp, old-DS mute, backlights, LED blink, shutdown request), battery-low input, microphone amp/gain, DS-Lite brightness/force-max/external-power state, and host-visible accessors. Attached to the SPI host and reset with the machine.

**Gaps:** no audio/video engine or backlight output is gated by these bits; shutdown request does not stop the machine; battery/external-power state has no host/UI input path; microphone amp/gain is not wired to an audio input; Powerman-selected console model defaults to Old DS (no automatic DS-Lite selection).

**Impact:** software can configure the device and read back state, which unblocks many init sequences, but power/backlight/shutdown/microphone effects are not observable.

### 2.9 SPI host — Implemented (P3)

ARM7-only `SPICNT`/`SPIDATA`, masks, live busy bit, `64 << baud` timing, chip-select hold, absent-device handling, protocol reset, and IRQ bit 23. Device 0 Powerman, 1 firmware flash, 2 touchscreen, 3 reserved (returns `0xFF`). No known original-DS functional gap beyond the device models above.

## 3. Graphics

### 3.1 2D graphics engines — Partial (P1)

**Implemented:** both engines render independently into separate frame buffers; backgrounds cover text, classic affine, extended affine, 256-color/direct-color bitmap, and mode 6 large bitmap across BG modes 0-7 (mode 7 uses text interpretation); sprites cover normal, affine, double-size affine, bitmap, semi-transparent, and OBJ-window types with 1D/2D/bitmap-rect mapping; windows, alpha blending, brightness increase/decrease, master brightness, mosaic, extended palettes, priority/transparency composition, forced blank/display-mode handling, and BGR555 conversion. Engine A delivers a frame to the sink at VBlank.

**Gaps:** rendering is a VBlank frame snapshot, not per-scanline rasterization (mid-frame scroll/window changes are lost); display capture, VRAM display, and main-memory display are absent; 3D layer output is absent (BG mode 7/3D) ; some documented edge behaviors (e.g., exact OBJ priority edge cases, mosaic origin rounding, blend/brightness rounding) are approximations or documented choices.

**Impact:** 2D-only titles can display and react, but scanline effects and 3D layers are wrong/missing.

### 3.2 3D graphics engine — Missing (P0)

`DISP3DCNT` (`0x04000060`, 16-bit ARM9) stores control bits 0-11 and 14 and treats status bits 12-13 as zero/W1C; `GXSTAT` (`0x04000600`, 32-bit ARM9) is a status stub reporting an empty, non-busy FIFO with stored IRQ mode bits and stack-error acknowledge. There is no GXFIFO/command port, matrix stack, geometry engine, vertex/polygon processing, texture/palette RAM, clear-image/color, fog, edge marking, anti-aliasing, or 3D rendering. The missing Geometry-FIFO DMA trigger and IRQ 21 are part of this gap.

**Impact:** 3D titles cannot progress past 3D initialization or render anything; this is the largest single compatibility gap.

### 3.3 Display capture, VRAM display, main-memory display — Missing (P1)

No capture unit registers (graphics-engine capture source, capture destination, capture size/offset, average/blend, master enable), no captured-frame feedback into VRAM or main memory, no VRAM display mode or main-memory display FIFO/DMA path. Engine B's DISPCNT mask intentionally excludes capture-related bits. The `MainMemoryDisplay` DMA trigger is never raised.

**Impact:** games using screen capture (e.g., certain effects/tools) or display sources other than the 2D/3D composition show wrong output or stall on DMA.

## 4. Audio

### 4.1 Sound channels and mixer — Partial (P2)

**Implemented:** 16 ARM7 channels with CNT/SAD/TMR/PNT/LEN, 32-byte FIFOs with 16-byte internal sound-DMA refill through the ARM7 bus, PCM8/PCM16/IMA-ADPCM, PSG square (8-13) and noise (14-15), timers, volume/pan/divider, repeat/loop modes, one-shot busy timing, `SOUNDCNT` mixer/mute/direct channel 1/3 routing, `SOUNDBIAS`, 10-bit clip, and deterministic stereo output at one frame per 1024 master cycles.

**Gaps:** channel hold bit stored but unmodeled; repeat field 0/3 and one-shot busy-clear timing are implementation-defined; noise divider does not scale the LFSR clock; ADPCM loop nibble alignment is not hardware-verified; `SOUNDCNT` bits 7/14 are outside the mask; Powerman sound-amplifier/mute bits do not gate audio; no host resampling in the core.

**Impact:** ordinary music/SFX playback works within the model; exact noisy/timing corner cases and mute behavior may differ.

### 4.2 Sound capture and microphone — Missing (P1)

Sound capture units (`0x04000508-0x0400051F`: capture control/source/destination/length/timer, capture register reads) are unregistered and every access is rejected. There is no microphone input path through the TSC2046 AUX channel or Powerman mic amp/gain, and no capture DMA/IRQ. `POWCNT2` is a stored register only.

**Impact:** games that use the microphone or in-game sound capture (singing/voice features, audio recording, some effects) fail or get data aborts in their audio setup.

## 5. Cartridge, encryption, save memory

### 5.1 Game Card controller and encryption — Partial (P1)

**Implemented:** private per-CPU `AUXSPICNT`/`AUXSPIDATA`/`ROMCTRL`/command/seed banks, shared `EXMEMCNT` ownership, unencrypted `9F`/`00`/`90`/`3C`, documented KEY1/KEY2 protocols with a user-supplied `0x1048`-byte key table, KEY1 secure-area decryption for direct boot, deterministic byte timing/gap delays/two-word FIFO stalls, IRQ 19/20, cartridge DMA via existing DMA controllers, SPI save transport with CS hold and timing, and mount/unmount/reset/ownership cancellation.

**Gaps:** WR=1 write transfers are no-ops; ROMCTRL bit 28 (1T-ROM/gap-clock repeated-command behavior) is stored only; no NAND/NOR/IR/rumble cartridge hardware; DSi `3D` and 3DS `3E`/`A0`/debug commands unsupported; KEY1/KEY2 use documented protocols with a few emulator-defined choices (`00` mirroring, `B7` below-`0x8000` mapping, bit-13 output semantics); timing is deterministic, not electrical/cycle-exact; BIOS-driven encrypted KEY1 traffic requires the user key table.

**Impact:** most plain DS cartridges can be read via unencrypted/KEY2 commands; encrypted firmware-boot path depends on key table and timing; write-capable or DSi/3DS carts are unsupported.

### 5.2 Save chips and persistence — Partial (P1)

**Implemented in the core:** `SaveChipBase`, `BackupStorage` host backing interface, `EepromBackupMemory` (0.5 KiB 8+1-bit addressing; 8/32/64 KiB 16-bit; 128 KiB 24-bit; WREN/WRDI/RDSR/WRSR, RDID returning `0xFF`, quarter/half/all WP protection, status-only SRWD, modelled ~5 ms write cycle, reset retaining data and WP/SRWD), `FramBackupMemory` (immediate in-memory writes with storage commit on `/CS` release/reset, no WIP, 16/24-bit forms), and `FlashBackupMemory` (24-bit addresses, WREN/WRDI/RDSR/RDID, READ/FAST READ, page program with 1->0 bits, 0A page write that erases the page before writing, page/sector erase, deep power-down/release, optional leading `00` prefix, deterministic busy delays). Chips tick through `GameCardController::tick()`, attach through `Cartridge::backupMemory()`, and have unit tests through direct SPI and `AUXSPI`.

**Gaps:** the session/Android host does not yet create a chip from the cartridge's save type, attach a `BackupStorage` file, or expose save import/export; chip selection/size configuration is manual in C++ tests; NAND, infrared, rumble, and non-SPI backup types are not modeled; persistence across runs requires a host-implemented `BackupStorage`.

**Impact:** C++ hosts can attach saves and persist them; Android gameplay still loses cartridge saves on stop, which is a user-visible gap.

## 6. Boot, firmware, BIOS

### 6.1 Firmware, BIOS, boot — Partial (P0)

**Implemented:** user-supplied 256 KiB firmware validation (identifier, console, chip size, boot addresses, settings offset, Wi-Fi CRC, user-settings areas, newest-area selection), SPI flash command set, ARM7 SPI host, `POSTFLG`/`BIOSPROT`/`HALT`, `POWCNT1`/`POWCNT2` storage, direct boot (RAM/CP15/register setup, raw ARM7 binary, secure-area decryption with key table, deterministic diagnostics), and firmware boot entry (validates assets, resets, attaches firmware flash, leaves CPUs at reset vectors).

**Gaps:** no BIOS-free HLE boot (the proposed clean-room path in `docs/bios-independence.md` is unimplemented); firmware boot relies on the user BIOS and the local HeartGold diagnostic stopped in an ARM9 Undefined loop after the ARM7 BIOS filled the boot area with `E7FFDEFF` (no key table supplied), with no display/audio; encrypted direct boot needs the key table and failures are silent (bytes unchanged); only original-DS 256 KiB firmware layout is accepted; no firmware menu/cartridge menu; no boot-time firmware write-back; `BiosInvalid` is unreachable because invalid uploads are rejected earlier.

**Impact:** direct boot can start game code on the tested diagnostic but no title/gameplay has been shown; firmware boot is not yet functional on real firmware in the recorded test.

## 7. Input, frontend, access

### 7.1 Android/JNI/session integration — Partial (P2)

**Implemented:** `EmulatorSession` worker, pacing, dual-engine frame staging, audio ring, input state, key table; JNI single-session adapter; `MainActivity` SAF loader (ROM/folder/firmware/BIOS/key-table), boot mode, dual-screen view, AudioTrack, on-screen/touch/gamepad input, lifecycle handling. Newly wired: `setExtraInputs`/`extraInputs` (X/Y/DEBUG/hinge mask, host-only) in session, JNI `nativeSetExtraInputs`, and Android gamepad `BUTTON_X`/`BUTTON_Y` -> EXTKEYIN X/Y. Extra inputs are cleared on pause/stop/release/start.

**Gaps:** no save-chip selection/backing-store or save file import/export in the UI; no DEBUG/hinge input UI; no microphone permission/input; no 3D/capture presentation; extra-input mapping is host-only and not configurable; Android APK build could not be run locally (see verification below).

### 7.2 Firmware/cartridge menu UI — Missing (P2)

No emulation of the DS firmware settings menu, pictochat/download-play, or cartridge menu; direct boot bypasses firmware UI and firmware boot relies on the real BIOS for whatever it reaches.

## 8. Wireless and multiplayer — Missing (P2)

No Wi-Fi/RFU hardware (registers, baseband, RF, packet engine, MAC, timers), no IR port, no wireless IRQ 24 or DMA trigger 8, no timer-derived LAN clocking, no local multiplayer/synchronization layer. `POWCNT2` Wi-Fi bits are stored only; `IE`/`IF` bit 24 and the Wireless DMA trigger exist as placeholders. The documented product direction is future local LAN play between Duet instances; none of that hardware/foundation exists yet.

## 9. Additional hardware and non-hardware gaps found

- **GBA slot:** open-bus reads only; no GBA cartridge, SRAM, link, or IRQ 13 / `GbaCartridge` DMA trigger.
- **Power/backlight/sleep:** `HALT` accepts `0x40`/`0xC0` as no-ops (GBA mode/sleep unmodeled); Powerman shutdown/backlight/LED state is not reflected in execution or rendering.
- **Microphone/ADC:** no microphone input, no capture, no host audio input permission.
- **Rumble/debug:** no rumble actuator, debug button host path (DEBUG flag exists in session/touchscreen but has no Android control), or Nintendo debug hardware.
- **DSi/3DS:** no extended mode, `IE2`/`IF2`, DSi cartridge commands, extended RTC commands, camera, SD, or DSi firmware layout.
- **Timing/accuracy:** deterministic instruction-slot scheduler, immediate caches/TCMs, snapshot rendering, and modelled timing delays are documented choices, not cycle-accurate silicon models.
- **Saves:** save states and persistence wiring are not implemented in the session/Android front end.

## 10. Verification and exact results

Host suites were rebuilt from the current working tree (all core objects recompiled, clang++ C++17 with `-Wall -Wextra -Wpedantic -O1`) and run on 2026-12-31:

| Suite | Checks | Failures |
|---|---:|---:|
| `duet_cpu_tests` | 28,630 | 0 |
| `memory tests` (`duet_memory_tests`) | 723 | 0 |
| `duet_cpu_memory_tests` | 25,000 | 0 |
| `duet_audio_tests` | 3,166 | 0 |
| `duet_cart_tests` | 5,505 | 0 |
| `duet_system_tests` | 20,878 | 0 |
| `duet_boot_tests` | 6,879 | 0 |
| `session tests` (`duet_session_tests`) | 545 | 0 |
| **Total** | **91,326** | **0** |

Added coverage in this pass: EEPROM/FRAM/FLASH save-chip command, protection, busy, boundary, storage/persistence, and AUXSPI integration tests in `duet_cart_tests` (including 0A page erase of untouched bytes, post-reset WP/SRWD retention, status-only SRWD, transactional failed `attachStorage()`, reset/commit while selected, storage lifecycle boundaries, busy/tick boundaries, deterministic write/erase stress, and AUXSPI ownership/reset commit paths); Powerman direct/SPI-through-machine tests, EXTKEYIN host-input tests, and RTC alarm/flag/IRQ-7 tests (including AM/PM comparison in 24- and 12-hour modes) in `duet_system_tests`; extra-input masking/application/pause-stop-release clearing tests and a session-level synthetic guest EXTKEYIN read (ARM7 reads `0x04000136`, ARM9 renders the value to the backdrop) in `duet_session_tests`. Validation fixes: failed `attachStorage()` loads are now transactional, and FLASH `0A` erase marks the chip dirty even when no data byte follows.

**Android:** the Kotlin/JNI changes (`nativeSetExtraInputs`, gamepad X/Y mapping, extra-input mask lifecycle) are **not compiled locally**: this machine has no Android SDK, no JDK 17, and no `local.properties`. Android CI run `52983910047` on `feat/hardware-completion` (commit `5011c84`) passed both jobs: `cpu-tests` (all eight host suites built and passed) and `build-debug` (`./gradlew :app:assembleDebug` with JDK 17/NDK 27, APK uploaded). No device/emulator run was available.

**Real-game evidence:** synthetic tests prove register/plumbing behavior only. The local outside-repository HeartGold diagnostic produced frames/audio under direct boot without a title screen or gameplay (a validation re-run showed the ESRB notice, then the `GAME FREAK PRESENTS` intro through frame 900); firmware boot entered ARM9 Undefined at `0x02800000` (no key table supplied) with no display/audio. No ROM/BIOS/firmware/key files are in the repository.

## 11. Recommended next priorities

1. **P0 — 3D graphics foundation:** GXFIFO/command ports, geometry engine basics (matrix stacks, vertices, polygons, culling, fog/edge/alpha state, texture/palette RAM), clear-image/color, 3D layer composition into the frame, GEOMETRY FIFO IRQ 21 and DMA trigger 7. Start with a minimal clear-image/glClear path and synthetic command/state tests before full rasterization.
2. **P0 — firmware boot unblock:** investigate the recorded ARM9 Undefined at `0x02800000` with a supplied key table and capture the missing card/BIOS behavior; this likely needs correct KEY1/KEY2 timing/card state and possibly GBA-slot/BIOS assumptions.
3. **P1 — save persistence in session/Android:** auto-select EEPROM/FRAM/FLASH from cartridge header/save type, attach a file-backed `BackupStorage`, expose save import/export, and test through `EmulatorSession`.
4. **P1 — sound capture + microphone:** register map `0x04000508-0x0400051F`, capture buffers/timers/IRQs, microphone source via host input/Powerman gain, and a session/JNI/Android path.
5. **P1 — RTC/Powerman completeness:** RTC interrupt frequency/per-minute modes, oscillator adjust, host clock/persistence; wire Powerman sound/backlight/mic/shutdown state where observable.
6. **P1 — DISPCNT/capture/VRAM display + DMA triggers:** display capture unit, VRAM/main-memory display, `MainMemoryDisplay` DMA trigger, and exact per-scanline rendering where feasible.
7. **P1 — CPU decode coverage:** ARMv5TE DSP/saturation instructions, `LDRD`/`STRD`, `PLD`, and remaining encodings with deterministic tests.
8. **P2 — hidden sources/hardware:** GBA slot/IRQ 13, hinge IRQ 22, wireless/IR/shared local multiplayer, DS-Lite Powerman selection, touchscreen settling/IRQ.
9. **P2 — BIOS-free HLE boot:** begin the documented roadmap in `docs/bios-independence.md` only after P0/P1 hardware gaps no longer mask BIOS behavior.
10. **P2 — verification:** run Android debug build in CI and a device smoke test; keep all documentation claims tied to observed results.
