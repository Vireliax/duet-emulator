# Duet

Duet is an original, open-source Nintendo DS emulator, designed first for Android and built around a platform-independent C++17 core. Windows support is a future goal; it is not part of the current build scope.

> **Status: CPU, memory, DS system, graphics foundation, sound hardware, and Game Card hardware (Milestone 9).** Duet cannot run games yet. The repository contains project documentation, a minimal Android shell, and a platform-independent C++17 core with an interpreter foundation for the ARM946E-S (ARM9) and ARM7TDMI (ARM7), all exception foundations (reset, undefined instruction, SWI, prefetch abort, data abort, IRQ, FIQ), ARM9 CP15 system control with TCMs and initial caches, BIOS vector mapping from user-supplied images, a shared memory bus (main RAM and WRAM), and the DS system infrastructure built so far: a deterministic master clock/scheduler, a validated MMIO bus, per-CPU interrupt controllers, hardware timers, keypad registers with a host input interface, four DMA channels per CPU with display-derived triggers, the shared IPC sync and FIFO block, and machine reset. Milestone 7 adds banked VRAM A-I, standard palettes and OAM, display timing with VCOUNT/DISPSTAT and VBlank/HBlank/VCount IRQs, an initial Engine A 2D software renderer (text backgrounds and normal tiled sprites), and a thin Android JNI frame-delivery adapter. Milestone 8 adds the 16-channel DS sound hardware (PCM8/PCM16/IMA-ADPCM playback with per-channel timers, private FIFOs and internal sound-DMA refill, PSG square/noise, mixer/master volume/SOUNDBIAS output, and deterministic stereo PCM delivery) plus a non-blocking Android AudioTrack playback adapter. Milestone 9 adds the Game Card controller and platform-neutral cartridge abstraction: per-CPU `AUXSPICNT`/`AUXSPIDATA`/`ROMCTRL`/command/seed register banks, `EXMEMCNT` ownership, unencrypted `9F`/`00`/`90`/`3C` commands, documented KEY1/KEY2 protocols with a user-supplied `0x1048`-byte key table, deterministic transfer timing/FIFO stalls, IRQ 19/20 routing, cartridge DMA through the existing DMA controllers, and SPI save-memory transport; concrete save chips, audio capture, 3D and the deferred 2D graphics features, and bootable firmware are not implemented, and no game runs.

## Direction

- **Performance with evidence:** correct interpreter first, then measured JIT, SIMD, fastmem, and rendering improvements.
- **Correctness first:** a software renderer is the reference; compatibility is never traded for artificial frame-rate gains.
- **Android first:** Kotlin application shell, Android NDK native core, streaming `AudioTrack` playback (Oboe is an option later), Vulkan with an OpenGL ES fallback.
- **Local multiplayer only:** future LAN discovery and synchronized local wireless between Duet instances. No matchmaking, cloud service, or dedicated servers.
- **Independent implementation:** melonDS, DSperate, DraStic, and hardware documentation inform design and testing; their implementations are not copied.

## Repository layout

```text
app/                    Minimal Android shell (Kotlin) with adaptive launcher icons
native/                 Platform-neutral C++17 CPU, memory, system, video, and audio core, Android JNI library, and host tests
docs/                   Architecture and performance policies
scripts/                Release-note extraction
.github/workflows/      Android CI and tagged-release workflows
PROJECT_REPORT.md       Research findings, feasibility, and constraints
CONTRIBUTING.md         Independent-maintenance notice and clean-room rules
CHANGELOG.md            Release history and unreleased changes
```

The planned emulator modules and dependency rules are described in [docs/architecture.md](docs/architecture.md).

## Emulator core (Milestones 1-9)

The emulator core starts with a correctness-first interpreter, shared-bus, and system-infrastructure foundation used by both DS processors, selected with `CpuModel::Arm7Tdmi` or `CpuModel::Arm946eS`:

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
- **DS system infrastructure (Milestone 5):** a platform-independent `duet::system` layer at `native/include/duet/system/` and `native/src/system/`:
  - **Master clock and scheduler:** `Machine` runs a deterministic 33.513982 MHz master clock. Each `stepMasterCycle()` ticks both timer banks, evaluates minimal display-derived DMA trigger edges, ticks both DMA controllers, then gives the CPUs one instruction slot each in the fixed order ARM9, ARM7, ARM9 (2:1), skipping a CPU while its DMA controller has a pending or active pass, then advances the cycle counter. `runMasterCycles(n)` is exactly `n` ticks, and split runs match one long run. This is a deterministic interleave, not a cycle-accurate timing model.
  - **MMIO and system bus:** `MmioBus` stores descriptors keyed by exact (address, width, CPU) and validates alignment, CPU masks, handlers, and per-CPU overlap before registering. `SystemBus` (`cpu::Bus`) sends instruction fetches straight to `MemoryBus`, tries MMIO first for data accesses, and falls back to `MemoryBus` on a miss (`WRAMCNT` still lives there). Unsupported widths, CPUs, or unmapped registers return `false` and change nothing.
  - **Interrupt controllers:** each CPU has `IME` (16/32-bit, bit 0 only), `IE` (32-bit, implemented mask `0x003F3F7F` ARM9 / `0x01DF3FFF` ARM7), and write-1-to-clear `IF`. The level-triggered IRQ line is `IME[0] && (IE & IF) != 0` and drives the attached CPU; DSi-only `IE2`/`IF2` are deliberately absent.
  - **Hardware timers:** four private up-counter timers per CPU at `0x04000100-0x0400010F` with 16-bit reload/control lanes and a 32-bit combined word, prescalers F/1, F/64, F/256, F/1024, cascade chaining (0→1→2→3 within a tick), start/stop, reload-on-overflow with period `0x10000 - reload`, exact chunked ticking without phase drift, and per-timer IRQ enable into `IF` bits 3-6 (Timer 0 masks the unused cascade bit).
  - **Keypad:** shared active-low `KEYINPUT` (`0x04000130`, writes accepted and ignored), private per-CPU `KEYCNT` (`0x04000132`, mask `0xC3FF`), a host input API (`setButton`/`setPressedMask`), and keypad IRQ evaluation into each CPU's `IF` bit 12.
  - **DMA and IPC (Milestone 6):** each CPU has four DMA channels at `0x040000B0-0x040000DF` (SAD/DAD/CNT word plus 16-bit CNT_L/CNT_H lanes) with documented count/address/control/trigger/IRQ fields, ARM9-only `DMA0FILL-DMA3FILL` at `0x040000E0-0x040000EF`, immediate and display-derived triggers (display-start, HBlank, VBlank from a minimal 355x263 timing generator), one unit per controller per tick, lower-index priority, repeat and pass IRQs, and transfers through `SystemBus` under the owning CPU (bus faults read zero/ignore writes). The shared `Ipc` block provides per-CPU 16-bit `IPCSYNC` and `IPCFIFOCNT` views at `0x04000180`/`0x04000184`, 32-bit write-only `IPCFIFOSEND` at `0x04000188`, 32-bit read-only `IPCFIFORECV` at `0x04100000`, two 16-word queues, disabled/full/empty/flush and error W1C behavior, and edge-triggered FIFO IRQs into `IF` bits 17-18 (IPC sync raises bit 16); FIFO IRQs use the existing masks and sync IRQs target the peer.
  - **Reset:** `Machine::reset()` resets both CPUs, interrupt controllers, timer banks, DMA controllers, IPC state, keypad/KEYCNT, `WRAMCNT`, the display controller, `VRAMCNT` mappings, and the master-cycle counter while retaining RAM/WRAM contents, VRAM/palette/OAM backing contents, uploaded BIOS images, the frame sink, and internal attachments. `MemoryBus::reset()` clears only `WRAMCNT`; `VideoMemory::reset()` clears only `VRAMCNT`.
- **Graphics foundation (Milestone 7):** a platform-independent `duet::video` layer provides the nine VRAM banks A-I (656 KiB) with ARM9-only 8-bit `VRAMCNT` enable/mode/OFS controls, mapping to both engines' BG/OBJ windows, the ARM7 C/D work-RAM window, the LCDC fixed view, and ARM9/ARM7 CPU access rules; standard palette RAM (2 KiB mirrored, both engines' BG/OBJ palettes with BGR555 entries); and OAM for both engines (2 KiB mirrored). Overlapping bank mappings use deterministic OR-on-read/broadcast-on-write semantics, while prohibited modes/OFS and disabled banks are unmapped. `DisplayController` implements DISPCNT, BGxCNT, BGxHOFS/BGxVOFS, per-CPU DISPSTAT, shared VCOUNT, scanline/VBlank/HBlank timing, the 202..212 VCOUNT sync window, and VBlank/HBlank/VCount IRQ edges delivered through callbacks; M6 DMA display triggers and their edge cycles are unchanged. At line 192 the platform-neutral `Renderer` draws a completed 256x192 frame into a single reused ARGB8888 `FrameBuffer` and `Machine` synchronously delivers it to an optional `FrameSink`. The initial renderer supports Engine A text backgrounds (4bpp/8bpp, flips, palette banks, scrolling, all map sizes, BG modes 0-5 as text layers) and normal non-affine 4bpp/8bpp tiled sprites (1D/2D mapping, flips, palette banks, signed X, Y wrap) with priority/transparency composition and BGR555 conversion. Affine/bitmap/extended layers, Engine B rendering, blending, windows, mosaic, 3D, and per-scanline effects are deferred; see [docs/graphics.md](docs/graphics.md). The Android JNI adapter owns a `Machine`, receives completed frames as a `FrameSink`, and copies each frame once into a locked `ARGB_8888` Bitmap for the activity to present; Android headers and Bitmap handling stay outside the core.

- **Game Card hardware (Milestone 9):** a platform-neutral `duet::cart` layer provides `Cartridge`/`RomImage` (non-owning user-supplied ROM views with bounds-safe reads, header chip ID, and an optional `BackupMemory` SPI transport), and `GameCardController` with separate private ARM9/ARM7 register banks for `AUXSPICNT`, `AUXSPIDATA`, `ROMCTRL`, command bytes, and KEY2 seeds plus shared `EXMEMCNT` ownership. Unencrypted `9F`, `00`, `90`, and `3C` commands plus documented KEY1/KEY2 command handling are implemented (KEY1/KEY2 require a user-supplied `0x1048`-byte NDS ARM7 BIOS key table; without it, encrypted commands return deterministic dummy/zero streams, never fabricated ROM data). Timing uses a deterministic master-cycle byte clock with `gap1`/`gap2` command delays, a two-word data FIFO with stall/catch-up, completion at final FIFO read, IRQ 19 (transfer, owning CPU per `AUXSPICNT` bit 14) and IRQ 20 (media change, both CPUs), SPI byte transport (`64 << baud` cycles, chip-select hold), reset/mount/unmount/ownership-change cancellation, and cartridge DMA by raising the existing DMA controllers' `DsCartridge` trigger while card data is ready (no second DMA controller or scheduler). Concrete EEPROM/FRAM/FLASH save chips and persistence are deferred with the SPI transport and follow-up plan documented in [docs/game-card.md](docs/game-card.md).
- **Sound hardware (Milestone 8):** a platform-independent `duet::audio` layer provides `SoundUnit` with 16 ARM7 sound channels at `0x04000400-0x040004FF`, each with a 16-bit reload timer clocked at half the master clock (16,756,991 Hz), PCM8, PCM16 and IMA-ADPCM playback, PSG square (channels 8-13) and noise (channels 14-15) generators, and a private 32-byte sample FIFO refilled in 16-byte bursts by an internal sound-DMA engine that reads ARM7 memory through the existing `SystemBus` (no second DMA controller or scheduler). Channel `CNT` has mask `0xFF7F837F` with bit 31 as live busy; `SAD` (mask `0x07FFFFFC`), `TMR`, `PNT` and `LEN` (22-bit word mask per GBATEK) are ARM7 32/16-bit write-only; `SOUNDCNT` (`0x04000500`, mask `0xBF7F`) and `SOUNDBIAS` (`0x04000504`, mask `0x03FF`, reset `0x0200`) are read/write with the documented byte/halfword/word paths. A channel's timer period is `65536 - TMR` sound clocks; PCM/ADPCM start with a three-tick dummy delay (one tick for PSG/noise; ADPCM consumes its header word and first emits a nibble on the 11th channel-timer tick), looping wraps to `PNT`, one-shot clears busy at the beginning of the last sample period, and repeat field 0 stops FIFO feeding after the region while holding the busy bit; the hold bit is stored but not modelled. `Machine` ticks the unit once per master cycle and mixes one stereo sample every 1024 master cycles (32,728.498 Hz effective; 547 or 548 frames per 560,190-cycle display frame, with 547 in the first frame after reset and the 182-cycle remainder carried) through an optional synchronous `AudioSink`; mixing follows the GBATEK fixed-point pipeline (channel volume/divider, pan, channel 1/3 mixer mutes, mix or direct channel 1/3 output routing, master volume, SOUNDBIAS add, 10-bit clip, centred signed PCM16). Native DS mode has no GBA Direct Sound A/B registers, FIFO_A/FIFO_B ports or DMA1/2 FIFO mode; those are GBA-mode-only, and the direct-from-memory playback channels are sound channels 0-15 as implemented here. Sound capture units (`0x04000508-0x0400051F`) are deferred; see [docs/audio.md](docs/audio.md) for the register map, timing, mixer policy, and known accuracy limitations.

### Memory map (Milestones 5-9)

| Region | ARM9 | ARM7 | Notes |
|---|---|---|---|
| ARM7 BIOS | not visible (ITCM/unmapped at `0x00000000–0x00003FFF`) | `0x00000000–0x00003FFF` | 16 KiB user-supplied image, not mirrored; unmapped until uploaded. |
| Main RAM | `0x02000000–0x02FFFFFF` | same | 4 MiB, mirrored every 4 MiB. |
| Shared WRAM | `0x03000000–0x03FFFFFF` | `0x03000000–0x037FFFFF` | Two 16 KiB banks allocated by `WRAMCNT`, mirrored across each CPU's window. |
| ARM7 private WRAM | not visible (that range is shared WRAM) | `0x03800000–0x03FFFFFF` | 64 KiB, mirrored. |
| `WRAMCNT` | `0x04000247` (8-bit) | not accessible | Shared-WRAM allocation register. |
| ARM9 BIOS | `0xFFFF0000–0xFFFFFFFF` | not accessible | 4 KiB user-supplied image mirrored every 4 KiB; unmapped until uploaded. |
| `TM0`-`TM3` | `0x04000100–0x0400010F` | same | Per-CPU copies via `SystemBus`; 16-bit L/H lanes and 32-bit combined word. |
| `KEYINPUT` | `0x04000130` | same | Shared, 16-bit read (writes ignored); active-low buttons in bits 9:0. |
| `KEYCNT` | `0x04000132` | same | Per-CPU copies, 16-bit; mask `0xC3FF`. |
| `DMA0`-`DMA3` | `0x040000B0`-`0x040000DF` | same | Per-CPU channels; 32-bit SAD/DAD/CNT and 16-bit CNT_L/CNT_H; `CNT` layout and address masks differ on ARM9/ARM7 per channel. |
| `DMA0FILL`-`DMA3FILL` | `0x040000E0`-`0x040000EF` | not accessible | ARM9-only 32-bit general-purpose DMA fill words. |
| `IPCSYNC` / `IPCFIFOCNT` | `0x04000180` / `0x04000184` | same | Per-CPU 16-bit views of the shared IPC state. |
| `IPCFIFOSEND` / `IPCFIFORECV` | `0x04000188` / `0x04100000` | same | Shared 16-word queues; SEND is 32-bit write-only, RECV is 32-bit read-only. |
| `AUXSPICNT` / `AUXSPIDATA` | `0x040001A0` / `0x040001A2` | same | Per-CPU copies; 16-bit control (mask `0xE043`, bit 7 live SPI busy) and 8-bit SPI data latch. |
| `ROMCTRL` / `CARD_COMMAND` | `0x040001A4` / `0x040001A8-0x040001AF` | same | Per-CPU copies; 32-bit ROM control (stored mask `0x7F7F7FFF`, live bit 23 FIFO-nonempty and bit 31 busy) and eight 8-bit write-only command bytes. |
| `CARD_SEED` | `0x040001B0` / `0x040001B4` / `0x040001B8` / `0x040001BA` | same | Per-CPU KEY2 seed low words (32-bit) and high words (16-bit, bits 0-6 only). |
| `EXMEMCNT` | `0x04000204` | same | 16-bit; reset `0x6000`; local low bits per CPU, upper shared bits ARM9-owned; bit 11 selects the card owner (0 = ARM9, 1 = ARM7). |
| Game Card data port | `0x04100010` | same | 32-bit FIFO pop; reads `0xFFFFFFFF` when inactive, empty, or not owned; writes ignored. |
| `IME` / `IE` / `IF` | `0x04000208` / `0x04000210` / `0x04000214` | same | Per-CPU interrupt controller registers; `IME` 16/32-bit, `IE` and `IF` 32-bit; `IF` is write-1-to-clear; includes DMA bits 8-11, display bits 0-2, IPC bits 16-18, and Game Card bits 19-20. |
| `DISPCNT` / `BGxCNT` / `BGxHOFS` / `BGxVOFS` | Engine A `0x04000000-0x0400001F`; Engine B `0x04001000-0x0400101F` | same | Per-engine display registers: ARM9-only 16/32-bit DISPCNT and 16-bit BGxCNT/BGxHOFS/BGxVOFS. |
| `DISPSTAT` / `VCOUNT` | `0x04000004` / `0x04000006` | same | DISPSTAT is per-CPU 16-bit (writable mask `0xFFB8`); VCOUNT is shared. |
| `SOUND0`-`SOUND15` | not accessible | `0x04000400`-`0x040004FF` | ARM7-only channel banks (stride `0x10`): 8/16/32-bit read/write `CNT` (mask `0xFF7F837F`, bit 31 live busy) and 32/16-bit write-only `SAD`/`TMR`/`PNT`/`LEN`. |
| `SOUNDCNT` / `SOUNDBIAS` | not accessible | `0x04000500` / `0x04000504` | ARM7-only global sound control (8/16/32-bit, mask `0xBF7F`) and output bias (16/32-bit, mask `0x03FF`, reset `0x0200`). Sound capture `0x04000508`-`0x0400051F` is unimplemented. |
| `VRAMCNT` A-I / `VRAMSTAT` | `0x04000240-0x04000249` (A-I; `0x04000247` is `WRAMCNT`) | `0x04000240` (read-only `VRAMSTAT`) | ARM9-only 8-bit bank controls; ARM7 C/D work-RAM status bits. |
| Palette / VRAM / OAM | Palette `0x05000000-0x05FFFFFF`; VRAM `0x06000000-0x06FFFFFF` (LCDC view `0x06800000-0x068A3FFF`); OAM `0x07000000-0x07FFFFFF` | C/D mode-2 window `0x06000000-0x0603FFFF` | 2 KiB palette/OAM mirroring; bank mapping, overlap, and 8/16/32-bit access rules are documented in [docs/graphics.md](docs/graphics.md). |

`WRAMCNT` values `0–3` select ARM9 32 KiB / ARM7 0 KiB, ARM9 upper 16 KiB / ARM7 lower 16 KiB, ARM9 lower 16 KiB / ARM7 upper 16 KiB, or ARM9 0 KiB / ARM7 32 KiB. With 0 KiB the ARM7 shared window mirrors its private WRAM; on ARM9, `0x03800000–0x03FFFFFF` is part of the shared-WRAM window, not ARM7 private WRAM. The ARM9 TCMs and caches sit inside the ARM9 CPU in front of the bus and are not part of this map. Every other address is currently unmapped and produces a Prefetch or Data Abort; see [docs/architecture.md](docs/architecture.md) for the exact mapping, BIOS upload rules, and deliberate emulator choices.

Not implemented yet: `SWP`/`SWPB`, saturation/DSP/media instructions, coprocessors other than CP15, cycle-accurate timing, `BIOSPROT`, audio capture/microphone, wireless IRQ sources, concrete save-memory chips (EEPROM/FRAM/FLASH) and persistence, DSi/3DS/debug cartridge commands, cartridge write transfers, 3D and the deferred 2D graphics features (Engine B output, affine/bitmap/extended backgrounds, affine/bitmap/semi-transparent OBJs, blending, windows, mosaic, extended palettes, VRAM/main-memory display, and per-scanline effects; see [docs/graphics.md](docs/graphics.md)), and any bootable firmware. Sound playback supports the documented channel formats, timers, FIFO, mixer and output stage, with implementation-defined repeat behavior, a stored-but-unmodelled hold bit, and deferred capture listed in [docs/audio.md](docs/audio.md). With user-supplied BIOS images the exception vectors and the timer/keypad/DMA/IPC/display/sound/Game Card system can run, and the Android adapter can deliver completed frames and stream audio to `AudioTrack`, but the APK has no game loader or boot path and cannot run games. Game Card details, command behavior, timing, and accuracy limitations are documented in [docs/game-card.md](docs/game-card.md).

## Running the host tests

The native core has no Android or OS dependencies. With CMake 3.22.1+ and a C++17 compiler:

```bash
cmake -S native -B native/build/host -DDUET_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build native/build/host --parallel
ctest --test-dir native/build/host --output-on-failure
```

This builds and runs the CPU, memory, CPU-memory, audio, cartridge, and system test executables (`duet_cpu_tests`, `duet_memory_tests`, `duet_cpu_memory_tests`, `duet_audio_tests`, `duet_cart_tests`, `duet_system_tests`). The audio suite covers register masks and access rules, PCM8/PCM16/ADPCM decode and looping, PSG/noise, FIFO refill and underrun behavior, timer-driven playback, mixing/volume/panning/BIAS, reset, and split-run determinism; the cartridge suite covers Game Card registers/access rules, command sequencing, KEY1/KEY2 encryption and independent vectors, timing/FIFO behavior, SPI transport, interrupts, mount/unmount/reset/ownership, and invalid/unsupported commands; the system suite includes the Milestone 7 graphics, Milestone 8 sound, and Milestone 9 Game Card register/IRQ/DMA/reset integration and split-scheduler determinism coverage. CI runs the same commands in the `cpu-tests` job on Linux before building the Android debug APK.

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

The debug APK is written to `app/build/outputs/apk/debug/app-debug.apk`. It is debug-signed by the Android toolchain and is suitable only for testing. The launcher icon uses the supplied adaptive-icon resources (foreground, background, and monochrome layers, standard and round variants) on API 26+.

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
