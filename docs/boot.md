# Firmware and boot sequence (Milestones 10 and 13)

This document is the reference for Duet's platform-neutral firmware abstraction, SPI firmware flash and host, POSTFLG/BIOSPROT registers, and the supported boot paths. The implementation lives in `native/include/duet/firmware/`, `native/include/duet/memory/`, `native/include/duet/system/spi.h`, `native/include/duet/system/boot.h`, and their `native/src/` counterparts; `SystemBus` maps the registers and `Machine` ticks the SPI host on the shared master clock.

Duet bundles no Nintendo firmware, BIOS images, ROMs, or keys. It includes two independently created built-in fallback assets for automatic direct boot: a generated 256 KiB default settings/header firmware image and the BSD-2-Clause FreeBIOS NTR ARM7/ARM9 helper images (see `THIRD_PARTY_NOTICES.md` and [docs/bios-independence.md](bios-independence.md)). Explicit firmware boot still requires authentic user-supplied firmware and BIOS images; any user-supplied asset takes precedence over a built-in.

## Clean-room scope and evidence

Behavior is implemented from public Nintendo DS hardware documentation (principally GBATEK's DS Firmware, SPI, and POSTFLG/BIOSPROT sections) and exercised with synthetic firmware and cartridge fixtures. Other emulators (melonDS) were consulted only as a behavioral reference for direct-boot register/RAM values, not as a source to copy code or as proof of hardware accuracy. Nothing here claims that a commercial game reaches its title screen or is playable; separate real-game diagnostics are reported only as far as they were observed.

## Firmware image

`duet::firmware::Firmware` holds one validated user-supplied image of exactly 256 KiB (`kImageSize = 0x40000`), the capacity of the original DS SPI firmware flash. Hosts read their own file and pass bytes to `load()`; no file I/O lives in the core. A failed `load()` records the error in `validationError()` and leaves any previously loaded image untouched.

`Firmware::validateImage(data, size)` checks:

- **Size:** non-null and exactly `0x40000` bytes (512 KiB DSi/iQue images are rejected).
- **Identifier:** bytes `0x08..0x0A` are `"MAC"` or bytes `0x08..0x0B` are `"XBOO"`.
- **Console type:** byte `0x1D` is `0xFF` (original DS), `0x00`, or `0x20`.
- **Chip size:** the field at `0x14` has chip-size code `2` (2 × 128 KiB = 256 KiB) in bits 12-15.
- **Boot part addresses:** the part 1 (`0x0C`), part 2 (`0x10`), part 3 (`0x00`), part 4 (`0x02`), and part 5 (`0x16`) address fields, shifted as documented, are nonzero and inside the 256 KiB image.
- **User-settings offset:** the field at `0x20` shifted left by 3 is exactly `0x3FE00`.
- **Wi-Fi configuration:** its length field at `0x2C` is nonzero, fits below `0x200`, and the CRC-16 at `0x2A` (seed `0x0000`, covering the length field at `0x2C` for `wifiLength` bytes) matches.
- **User settings:** at least one of the two areas at `0x3FE00` / `0x3FF00` has version `5`, update counter `<= 0x7F`, and a matching CRC-16 (seed `0xFFFF` over the first `0x70` bytes stored at `+0x72`).

`crc16()` is the reflected CRC-16 with polynomial `0xA001` used by the DS BIOS (`SWI 0Eh`).

User-settings selection follows GBATEK: when both areas are valid, area 1 is newer if and only if `count1 == ((count0 + 1) & 0x7F)`; otherwise area 0 is newer. When only one area is valid, that area is used. `copyUserSettings()` returns the newest area's `0x70` bytes.

### Built-in default firmware

`Firmware::generateDefaultImage()` writes an original Duet-generated 256 KiB image: `MAC` identifier, original-DS console type, valid 256 KiB chip-size and boot-part address fields, user-settings offset `0x3FE00`, a zeroed `0xE0`-byte Wi-Fi block with matching CRC, and two default user-settings areas at `0x3FE00`/`0x3FF00` (version 5, counters 0 and 1, zeroed payload, matching CRC-16). `Firmware::loadDefault()` loads it with `FirmwareOrigin::BuiltIn`; `Firmware::load()` records `User`, and `clear()` resets to `None`. The image supplies direct-boot settings/header fields only: it has no boot code, menu, or Nintendo data and is never presented as complete bootable firmware.

### Built-in BIOS helper (FreeBIOS)

`native/src/memory/builtin_bios.cpp` contains the FreeBIOS NTR ARM9 and ARM7 images (1,876 and 8,240 bytes) zero-padded to Duet's 4 KiB ARM9 and 16 KiB ARM7 mappings, with the BSD-2-Clause notice. `MemoryBus::loadBuiltinArm7Bios()` and `loadBuiltinArm9Bios()` install them and record `BiosOrigin::BuiltIn`; user uploads record `User`. FreeBIOS is an independent replacement, not Nintendo-derived; it supplies vectors and implemented SWIs for direct boot (SWI 09h divide is verified on both CPUs), but its reset handler is an infinite loop, its Huffman decompression is a stub, and it has no Nintendo-style firmware/cartridge boot or decryption flow. It is therefore unsuitable as complete firmware-boot BIOS and is rejected by explicit firmware boot at the session level. See `THIRD_PARTY_NOTICES.md`.

## SPI flash device

The `Firmware` object also exposes the SPI flash chip that the guest talks to. `resetFlashDevice()` (and `Machine::reset()` via the SPI host) clears protocol state — deselect, WEL = 0, leave deep power-down, abort any command — while keeping the image and any guest-written bytes. `clear()` discards the image entirely.

`setChipSelect(bool)` drives `/CS` and `transfer(mosi)` performs one byte exchange while selected. Supported commands:

| Opcode | Command | Behavior |
|---|---|---|
| `06` | WREN | Sets WEL. |
| `04` | WRDI | Clears WEL. |
| `9F` | RDID | Returns `20 40 12` then `FF`. |
| `05` | RDSR | Returns bit 1 = WEL, bit 0 = WIP (always 0). |
| `03` | READ | 3-byte address, then endless read wrapping at 256 KiB. |
| `0B` | FAST READ | As READ with one dummy byte first. |
| `02` | PP | 3-byte address + up to 256 data bytes; page program (AND with existing bytes), wraps inside the addressed 256-byte page, commits on `/CS` release when WEL is set. |
| `0A` | PW | 3-byte address + data; page write (unprogrammed page bytes become `0xFF`), same wrap/commit rules. |
| `DB` | Page erase | Erases the addressed 256-byte page on release. |
| `D8` | Sector erase | Erases the addressed 64 KiB sector on release. |
| `B9` | Deep power-down | Ignores everything except `AB`. |
| `AB` | Release | Leaves deep power-down. |

Extra program bytes beyond 256 are ignored, unknown opcodes return `0xFF` and leave state unchanged, and erase/program release with WEL clear is a no-op. A missing image behaves like an absent chip (`0xFF` reads, no writes).

## SPI host

`duet::system::SpiController` implements the original DS ARM7 SPI host:

| Address | Register | Width | Access |
|---|---|---|---|
| `0x040001C0` | `SPICNT` | 16-bit | ARM7 only, read/write; stored mask `0xCF03` (excluding live busy bit 7) |
| `0x040001C2` | `SPIDATA` | 8-bit | ARM7 only, read/write |

`SPICNT` bits: 0-1 baud, 7 live busy, 8-9 device (0 Powerman, 1 Firmware, 2 Touchscreen, 3 Reserved), 10 16-bit bug flag (stored, no behavior), 11 CS hold, 14 IRQ enable, 15 enable.

- A `SPIDATA` write starts one byte exchange only when the host is enabled and idle; writes while disabled or busy are ignored.
- The byte takes `64 << baud` master cycles. Completion clears busy, stores the received byte, raises ARM7 IRQ bit 23 (`IF`) when IRQ enable is set, and releases chip select if hold is clear (or the host was disabled / the device changed during the byte).
- While hold is set, chip select stays asserted across bytes. Clearing hold while idle does not deselect immediately; the next completed transfer releases it. Disabling the host or changing the device while idle deselects immediately.
- Device 0 exchanges bytes with `Powerman`; device 1 with a loaded firmware exchanges bytes with the `Firmware` SPI flash; device 2 exchanges bytes with the owned TSC2046 `Touchscreen` controller (see below); the reserved device 3 and a missing firmware return `0xFF` and accept writes as no-ops.
- `SPIDATA` reads return the last received byte when enabled and idle, otherwise `0`. Busy reads as bit 7 of `SPICNT`.
- `reset()` clears host registers/busy and resets the attached flash's protocol state without touching flash contents.

`Machine` attaches its owned `Firmware` and `Touchscreen` to the SPI host, routes the completion IRQ to the ARM7 interrupt controller bit 23, and calls `SpiController::tick(masterCycle)` once per master cycle so transfers complete on the shared timeline. Split `runMasterCycles()` chunks produce identical results.

### Touchscreen controller and EXTKEYIN

`duet::system::Touchscreen` (Milestone 13, `native/include/duet/system/touchscreen.h`) models a TSC2046-class controller on SPI device 2. The host supplies panel state through `setTouch(active, x, y, pressure)`; coordinates are clamped to the 256x192 DS screen and `pressure` is a 1..255 contact-strength hint (0 becomes 1 while active).

- **SPI framing:** a command byte with bit 7 set starts a conversion; bits 6:4 select the channel (0 temperature 0, 1 Y, 2 battery, 3 Z1, 4 Z2, 5 X, 6 AUX/microphone, 7 temperature 1), bit 3 selects 8-bit instead of 12-bit, bit 2 selects single-ended reference, and bits 1:0 select the power-down mode (0 and 2 keep `/PENIRQ` enabled; 1 and 3 disable it). Each following byte returns one leading zero bit, then the 12-bit result MSB first, then zeros: byte 0 carries result bits 11..5 in bits 6..0 and byte 1 carries bits 4..0 in bits 7..3, with the low nibble masked for 8-bit conversions. A new command clocked while a reply is pending still clocks out the previous reply first. Chip select is driven by the SPI host; deselecting aborts the command/reply sequence and requires a fresh command.
- **Channel values:** while touched, X = `pixel_x << 4`, Y = `pixel_y << 4`, battery = 0, temperature 0/7 = 0, AUX single-ended = `0x800` (differential `0xFFF`), `Z1 = max(Xadc, 0x100)`, and `Z2 = Z1 + (0xFFF - Z1) * (256 - pressure) / 255`. While released, X = `0x000` and Y = Z1 = Z2 = `0xFFF` (AUX stays `0x800` single-ended).
- **`EXTKEYIN` (`0x04000136`):** ARM7-only read-only 16-bit register mapped by `SystemBus`; writes are ignored. Idle reads `0x007F`; while the panel is touched and the controller's power-down mode keeps `/PENIRQ` enabled, bit 6 reads low (`0x003F`). Host-only inputs clear bit 0 (X), bit 1 (Y), and bit 3 (DEBUG) when pressed, independent of `KEYINPUT`; a host hinge-closed flag sets bit 7 (open by default). Pause/stop/start/session release and `Touchscreen::reset()` clear these host-only flags.
- **Deliberate simplifications:** there is no analogue settling or pen debounce delay; battery and temperature channels read fixed values; AUX reads a fixed centre value; pressure only affects Z2 (Z1 depends only on X) and does not change X/Y or pen-down state; and `/PENIRQ` is not wired to an interrupt controller input (guest code observes it through `EXTKEYIN` and channel reads).

## POSTFLG and BIOSPROT

### POSTFLG (`0x04000300`, 8/16/32-bit, both CPUs)

Owned by `BootController`. Bit 0 is set-only on both CPUs; on ARM9 bit 1 is a normal read/write bit. ARM7 writes are accepted only while ARM7's executing PC is below `0x4000` (inside ARM7 BIOS); `Machine` informs the register through the execution-PC hook that `Cpu::step()` drives. Host direct reads/writes with no executing instruction follow the outside-BIOS rule. Reset clears POSTFLG.

The register also accepts naturally aligned 16-bit and 32-bit accesses on both CPUs: the low byte carries the POSTFLG bits above (`0x03` on ARM9, bit 0 on ARM7), and the upper bytes read as zero and ignore writes. HeartGold reads POSTFLG with `LDRH` from both ARM9 and ARM7, so narrower-only handling produced data aborts.

### ARM7 HALT (`0x04000301`, 8-bit, ARM7 only)

`Arm7Halt` models the ARM7 HALT/sleep command byte next to POSTFLG. Reads return zero. Writes are masked with `0xC0` and the low six bits are ignored: `0x80` (HALT) latches the halted state until the ARM7 interrupt controller has an enabled pending interrupt (`IE & IF != 0`, independent of `IME` and `CPSR.I`); `0x40` (GBA mode request) and `0xC0` (sleep mode) are accepted as deterministic no-ops because neither mode is implemented. While halted, the ARM7 receives no instruction slots but DMA, timers, SPI, the display, and the other peripherals continue to run on the shared master clock. On wake the normal ARM7 IRQ check decides whether a pending enabled interrupt is taken; a halted ARM7 with `IME` or `CPSR.I` clear wakes without taking an IRQ. `Machine::reset()` clears the halt latch.

### BIOSPROT (`0x04000308`, 32-bit, ARM7 only)

Implemented in `MemoryBus`. Reset value is 0 (protection disabled; M2 behavior is preserved, so a loaded ARM7 BIOS is readable by ARM7). The first nonzero write locks the register to `value & ~1`; later writes are ignored. While the locked value is nonzero:

- ARM7 reads/fetches below `0x4000` return `0xFF` bytes unless ARM7 is executing inside the BIOS.
- Code executing below BIOSPROT can read the whole ARM7 BIOS; code executing at or above BIOSPROT can read only addresses at or above BIOSPROT.
- Code executing outside the BIOS always sees `0xFF`.
- ARM9 access to its own BIOS is unaffected.

`Machine::reset()` clears BIOSPROT and its lock while keeping uploaded BIOS images.

## Boot controller

`duet::system::BootController` orchestrates the two supported paths and records deterministic diagnostics:

- `BootMode`: `None`, `Firmware`, `Direct`, `Auto`. `Auto` resolves to ROM-only direct boot and fills missing firmware/BIOS with built-in assets while preserving user-supplied assets.
- `BootStage`: `Idle`, `ValidateFirmware`, `ValidateBios`, `ValidateCartridge`, `Reset`, `FirmwareMount`, `MemorySetup`, `CpuInit`, `Handoff`.
- `BootError`: `None`, `FirmwareMissing`, `FirmwareInvalid`, `BiosMissing`, `BiosInvalid`, `CartridgeMissing`, `CartridgeInvalid`, `MemorySetupFailed`, `CpuInitFailed`.
- `firmwareError()` carries the `FirmwareError` from the firmware validation step.

`bootStageName()`, `bootErrorName()`, and `bootModeName()` return stable lowercase diagnostic strings for logs and automated tests. `succeeded()` is true only at stage `Handoff` with no error. Every validation failure leaves the running machine untouched: the machine is reset only after all inputs validate.

Host entry points are `Machine::bootFirmware()` and `Machine::bootDirect()`; `BootController` records the last attempt. `Machine::reset()` clears POSTFLG and the diagnostics state.

`validateCartridgeForBoot()` and `CartridgeIssue` (`missing`, `too-small`, `header-crc`, `layout`) expose the same cartridge checks before boot. `duet::system::EmulatorSession` uses them in `loadRom()` and `checkBoot()` so a bad or unsupported ROM is rejected before any machine change. Its `BootMode::Auto` requires only a validated ROM: `start(Auto)` installs `Firmware::loadDefault()` and the built-in FreeBIOS ARM7/ARM9 only when the matching asset is missing, preserves any user-loaded firmware/BIOS, and then runs direct boot (so `bootMode()` reports `Direct`). Explicit `BootMode::Firmware` requires user-supplied firmware and both user-supplied BIOS images (a loaded ROM is optional but validated when present) and rejects any built-in asset with `SessionError::FirmwareBootUnsupported` (value 23, `firmware-boot-unsupported`). Explicit `BootMode::Direct` requires a loaded firmware image (user or built-in) and a validated ROM; a fresh session still reports `MissingFirmware`. Accessors `firmwareBuiltIn()`, `arm7BiosBuiltIn()`, and `arm9BiosBuiltIn()` report origins to hosts, and JNI adds `nativeBuiltinMask(handle)` (bit 1 firmware, bit 2 ARM7, bit 4 ARM9) while `nativeCheckBoot`/`nativeStart` use Auto. The Android loader calls Auto `checkBoot()` to gate Launch and reports the boot stage/error plus firmware validation detail after failures. See [docs/execution.md](execution.md) and [docs/android.md](android.md).

### Firmware boot

`bootFirmware()` follows the documented DS startup handoff:

1. Validate the loaded firmware (`FirmwareMissing` / `FirmwareInvalid`).
2. Require both BIOS images (`BiosMissing`); an invalid BIOS upload is rejected at upload time by `MemoryBus`. Session-level explicit firmware boot additionally rejects built-in firmware/BIOS with `FirmwareBootUnsupported`; `Machine::bootFirmware()` itself accepts any loaded images.
3. A mounted cartridge is optional, but if one is mounted its header must validate as below (`CartridgeInvalid`).
4. Reset the machine, attach the firmware flash to the SPI host, and leave both CPUs at their reset vectors: ARM9 at `0xFFFF0000`, ARM7 at `0x00000000`, Supervisor mode with IRQ/FIQ masked, registers zeroed, POSTFLG 0, BIOSPROT 0, WRAMCNT 0, and `EXMEMCNT` at its reset value.

The BIOS images then execute on the existing CPU/scheduler timeline when the host steps `Machine`; BIOS code is responsible for configuring WRAM, CP15, protection, displays, and cartridge boot. Duet does not emulate the firmware menu or cartridge boot menu.

### Direct boot

`bootDirect()` reproduces the documented direct-boot state. It requires a loaded valid firmware image (user-supplied or generated built-in; for user settings and firmware header CRCs) and a valid mounted cartridge; BIOS images are not required by the machine path itself, though Auto installs the built-in FreeBIOS vectors/SWIs for direct-boot service calls.

Cartridge validation requires:

- a mounted cartridge of at least `0x200` bytes;
- header CRC at `0x15E` equal to `crc16(cart[0..0x15D], seed 0xFFFF)` (the Nintendo logo bytes are not separately required);
- ARM9 and ARM7 ROM offsets at least `0x200` with `offset + size` inside the cartridge and nonzero size;
- ARM9 load range inside main RAM (`0x02000000-0x02FFFFFF`);
- ARM7 load range inside main RAM or ARM7 private WRAM (`0x03800000-0x0380FFFF`);
- both entry points inside their loaded ranges.

On success the machine is reset and:

- **Memory:** WRAMCNT = 3; the 512-byte header is copied to `0x027FFE00`; chip IDs to `0x027FF800/804` and `0x027FFC00/004`; header and secure-area CRCs (cart offsets `0x15E` / `0x6C`) to `0x027FF808/80A` and `0x027FFC08/C0A`; `0x5835` to `0x027FF850` and `0x027FFC10`; zero bad-cart/secure-disable flags at `0x027FF80C/80E/812` and `0x027FFC0C/C0E/C12`; `0x027FFC30 = 0xFFFF`; `0x027FFC40 = 1`; `0x027FF864 = 0`; `0x027FF868 = userSettingsOffset`; header CRCs to `0x027FF874` (part 5) and `0x027FF876` (part 3/4); the newest user-settings `0x70` bytes to `0x027FFC80`; and the raw cartridge ARM7 binary to its header RAM address and the ARM9 binary to its header RAM address with the KEY1 secure area decrypted as described below.
- **CP15 (ARM9):** control `0x00052078`; cacheable/bufferable `c2`/`c3` entries `0x42`/`0x02`; access permissions `c5` `0x15111011`/`0x05100011`; protection regions 0-7 `0x04000033`, `0x0200002B`, `0`, `0x08000035`, `0x0300001B`, `0`, `0xFFFF001D`, `0x027FF017`; DTCM region `0x0300000A` and ITCM region `0x00000020`.
- **Registers and CPUs:** BIOSPROT locked to `0x1204`; POSTFLG = 1 on both CPUs; POWCNT1 = `0x820F` (ARM9 graphics power) and POWCNT2 = `0x0001` (ARM7 sound/Wi-Fi power); `EXMEMCNT` written `0xE880` (ARM9) then `0x0080` (ARM7), leaving both views reading `0xE880`; `AUXSPICNT = 0x8000` for both slots; the Game Card controller is put directly into its default KEY2 state (`setupDirectBoot()` cancels any active transfer and resets the KEY2 stream) so the game can issue KEY2 commands such as `B7`/`B8` without the BIOS card protocol; firmware attached to SPI. Both CPUs start in Supervisor mode (`CPSR = 0xD3`) with R0-R11 = 0, R12 = R14 = entry point, System/IRQ/Supervisor stack pointers `0x03002F7C`/`0x03003F80`/`0x03003FC0` (ARM9) and `0x0380FD80`/`0x0380FF80`/`0x0380FFC0` (ARM7), and PC at the cartridge entry points.

**Secure area (Milestone 13):** when the ARM9 ROM offset lies in `[0x4000, 0x8000)` and the cartridge is at least `0x4800` bytes, direct boot copies `0x4000..0x47FF` into a temporary buffer and calls `GameCardController::decryptSecureArea()` before loading the ARM9 binary; the stored ROM is never modified and the ARM7 binary is copied as raw cartridge bytes. With a loaded key table, the first 8 bytes are decrypted with the level-2 schedule and checked for `"encryObj"`, the remaining `0x7F8` bytes are decrypted with the level-3 schedule, and the verified 8-byte ID is replaced with `E7FFDEFF` twice as the BIOS does. A block whose first 8 bytes already read `"encryObj"`/`E7FFDEFF` or are all zero is left unchanged and treated as already plain. If the key table is missing or the decrypted ID check fails, the secure-area bytes are left unchanged (the entry code may remain encrypted and fail to execute). Firmware boot does not call this direct-boot helper; instead the user-supplied ARM7 BIOS drives the emulated card through KEY1 commands. Those encrypted card commands still require a user-supplied key table in this implementation, so firmware boot of an encrypted cartridge without one is limited even though the BIOS itself runs. `EmulatorSession::loadKeyTable()` and the Android key-table picker supply the `0x1048`-byte key table.

## Hardware added and deliberately absent

Milestone 10 added the firmware flash and its SPI host, POSTFLG, and BIOSPROT, plus the execution-PC hook that lets those registers observe ARM7's PC. Milestone 13 adds the TSC2046 touchscreen controller on SPI device 2 and the ARM7 `EXTKEYIN` register. Real-game bring-up adds ARM7 HALT (`0x04000301`), the ARM9 integer math coprocessor and `POWCNT1`/`POWCNT2`, wide 32-bit decompositions for adjacent 16-bit display registers and `VRAMCNT` controls, and ARM9 reads of zero/ignored writes in the implemented sound-register window (`0x04000400-0x04000507`); it also accepts byte/halfword/word widths for POSTFLG, ARM7 `SPIDATA`, and `AUXSPICNT` byte lanes, and accepts halfword accesses to `AUXSPIDATA` (`0x040001A2`) on both CPU banks (low byte transferred, upper byte ignored, per-CPU isolated; 32-bit access rejected). A minimal `GXSTAT` and `DISP3DCNT` stub exist only for status reads and configure nothing in the unimplemented 3D engine. Unreleased hardware-completion work adds Powerman on SPI device 0 (register/protocol model with old-DS/DS-Lite mirroring, host battery/external-power flags, and no engine/backlight/shutdown gating yet), concrete EEPROM/FRAM/FLASH save chips in the core with a host `BackupStorage` interface (not yet wired into the session/Android loader), host-only `EXTKEYIN` X/Y/DEBUG/hinge inputs, and RTC alarm flags plus the `/INT` falling-edge ARM7 IRQ 7 (through SIO/`RCNT`; no persistence or oscillator adjustment). Wi-Fi hardware and the reserved SPI device remain absent. The Game Card controller, AUXSPI transport, interrupt controllers, timers, DMA, IPC, display, sound, and master-clock scheduler are the existing M1-M9 implementations; direct boot only writes the documented EXMEMCNT/AUXSPICNT setup values through them.

## Local real-game diagnostic evidence (outside repository)

These observations come from local probes using user-supplied files kept outside the checkout and never committed: the supplied ARM7 and ARM9 BIOS images, 256 KiB firmware, and `Pokemon - HeartGold Version (USA).nds` (header title `POKEMON HG`, game code `IPKE`). No key table was supplied. These are real-game observations, separate from the synthetic fixtures used by the test suites.

- **Direct boot (`Machine::bootDirect()`):** firmware, BIOS images, and the cartridge were loaded, but the BIOS was not executed. A 1,200-frame run recorded no CPU samples in Abort mode (`abortSamples=0/0`). The first non-white frame appeared at frame 125, colored output by frame 240, and full-frame non-white/non-black output from frame 600 onward; final A/B frames had all 49,152 pixels non-white/non-black with dominant colors `#4A52AD`/`#10296B`. Audio delivered 656,476 frames with 1,067,363 nonzero samples (L `[-30848,27648]`, R `[-21504,19200]`). Final ARM9 PC `0x020D3F58` (System mode, `CPSR=0x1F`); ARM7 PC `0x000011C0` (System mode, `CPSR=0x1F`, halted). DISPCNT A `0x00011F10`, B `0x00010A10`; DISP3DCNT `0x0001` and GXSTAT `0x06000000` (status stubs only). A 900-frame validation re-run of the same files showed the ESRB notice at frame 150, its fade at frame 300, and the `GAME FREAK PRESENTS` intro from frame 600 through frame 900 (frames unchanged after frame 600); no title screen or gameplay was demonstrated, and the 3D engine is unimplemented.
- **Automatic/direct boot with generated firmware + authentic BIOS:** the generated default settings image, the user-supplied ARM7/ARM9 BIOS, and the cartridge rendered the ESRB notice normally, showing the generated firmware settings are compatible at this stage.
- **Direct boot with FreeBIOS (user or generated firmware):** before the `AUXSPIDATA` halfword fix, ARM7 aborted at frame 11 (tick 93,445) on `STRH r1,[r0]` at `0x037FF8B4` with `r0=0x040001A2` (Abort mode). After adding `AUXSPIDATA` halfword support to `SystemBus`, the run no longer aborts but stalls on solid blue `#0808DE` frames from frame 60 through 420. ARM9 idles at `0x020D21EC-0x020D21F8` (`0x020D21F8` is `b 0x020D21F4`; `0x020D3F58` is the ARM9 WFI routine) and ARM7 idles in FreeBIOS `swi_halt` at `0x1158`. SWI probes showed ARM9 Thumb SWI 0x03 WaitByLoop (25 calls) and 0x0B CpuSet (1 call); ARM7 used 0x03 (8,914), 0x06 Halt (3,818), 0x0B (1), and 0x0E CRC16 (2), all implemented in FreeBIOS; the Huffman stub (0x13) was never called. Root cause is not identified; FreeBIOS does not boot HeartGold.
- **Firmware boot (`Machine::bootFirmware()`):** the same BIOS, firmware, and cartridge were loaded and the user-supplied BIOS was allowed to run. The boot controller reached `stage=handoff` with no error. At master cycle 5,487,265 (about 9.8 frames), the ARM9 took its first Undefined Instruction exception at `PC=0xFFFF0004` (LR `0x02800004`, SPSR `0x2000005F`). The ARM9 BIOS had read `[0x027FF820] = 0x02800000` (an alias of `0x02000000`) and branched there, where RAM contained `E7FFDEFF`. A probe observed the ARM7 BIOS fill loop at `bios7` `0x3148` writing `E7FFDEFF` over `0x02000000..0x02000200` while preparing the handoff. The no-key-table limit in Duet's emulated KEY1 card path is the known relevant gap; this run did not establish a further CPU or MMIO defect. No display or audio was produced and no cartridge handoff was demonstrated.

## Diagnostics and tests

`duet_boot_tests` builds synthetic 256 KiB firmware images and synthetic cartridges (no copyrighted files) and covers:

- firmware validation errors (missing, size, identifier, console, chip size, boot addresses, settings offset, Wi-Fi CRC, user settings) and newest-area selection;
- SPI flash commands, WEL/commit rules, page wrap, extra program bytes, page/sector erase, deep power-down, and protocol reset;
- SPI host masks, timing (`64 << baud`), busy/ignored writes, CS hold/selection/deselection, absent devices, IRQ bit 23, and bus/MMIO routing;
- POSTFLG bit rules and execution-PC gating; BIOSPROT lock and read restrictions; real `Cpu::step()` execution driving both;
- firmware boot diagnostics, BIOS/cartridge validation, reset state, and deterministic repeated boot;
- direct-boot diagnostics, every cartridge validation rejection, the full RAM/CP15/register state, handoff execution of both CPUs on the shared timeline, repeated boot, non-default user-settings area, and ARM7 binaries loaded into main RAM;
- direct-boot secure-area handling (Milestone 13): an encrypted secure area with a loaded key table decrypts in the ARM9 copy, the stored ROM stays unchanged, the destroyed ID marker is written, plain/all-zero areas are accepted, and a missing key table or wrong game code leaves the bytes unchanged;
- generated default firmware validation/layout/origin/user-override/clear;
- built-in FreeBIOS image integrity/padding/origin replacement and real SWI 09h divide execution on ARM7 and ARM9;
- direct boot with generated firmware + FreeBIOS (settings copy, vector reads, BIOSPROT blocking after handoff, cartridge handoff).

`duet_system_tests` covers the TSC2046 controller and its SPI/`EXTKEYIN` integration through `Machine`, Powerman register/protocol/mirroring behavior, EXTKEYIN host inputs, RTC alarms/flags/`/INT` IRQ 7, and `AUXSPIDATA` halfword access through `SystemBus` (low byte transferred, upper byte ignored, per-CPU isolation, 32-bit rejected, completion returns `0xFF`); `duet_cart_tests` covers the concrete save chips; and `duet_session_tests` covers the shared `validateCartridgeForBoot()`/session loading path with synthetic ROMs, firmware, BIOS images, and key tables, including boot validation for both explicit modes, Auto boot with built-ins only, user-precedence/mixed origins, persistence across stop/start, `FirmwareBootUnsupported` for explicit firmware boot with built-ins, key-table validation/retention, touch pressure forwarding, extra-input masking/clearing, and a synthetic guest ARM7 read of `EXTKEYIN` rendered by ARM9 to a frame.

All tests are synthetic; passing them demonstrates boot plumbing and documented state setup, not compatibility with any commercial firmware or game. Compatibility progress from user-supplied real-game diagnostics is kept separate from these test results and is limited to what the probes actually observed: direct boot produced execution, rendered frames, and audio without a demonstrated title screen or gameplay, generated firmware plus authentic BIOS rendered the ESRB notice, FreeBIOS dry-runs stalled on solid blue with ARM9/ARM7 idle, while user-file firmware boot reached the ARM9 Undefined vector before any display or audio.
