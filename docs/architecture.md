# Architecture

This document records the boundaries for the foundation. Decisions come from [PROJECT_REPORT.md](../PROJECT_REPORT.md); changes that contradict them need a written explanation.

## Dependency direction

```text
Android Kotlin shell ──JNI──┐
Future desktop shell ───────┤
                            ▼
                  Platform-neutral C++17 core
                  ├── machine + event scheduler
                  ├── ARM9 / ARM7 execution
                  ├── memory, DMA, IRQ, IPC, timers
                  ├── cartridge and I/O
                  ├── 2D / 3D video + software reference
                  ├── SPU / audio mixing
                  └── wireless radio model
                            │
               frame/audio buffers + input events
                            │
                  Platform render / audio adapters
```

The core must not include Android, JNI, Kotlin, JNIEnv, ANativeWindow, or UI headers. The Android-specific code belongs in `native/platform/android` when that layer is introduced. A future Windows frontend should be another adapter.

## Planned modules

| Area | Responsibility | Boundary rule |
|---|---|---|
| **Machine** | Master clock, event scheduler, CPU interleaving, reset, savestate orchestration. | Owns emulation time. No OS threads for individual CPUs. |
| **CPU** | ARM9 and ARM7 state, interpreters, and later JIT backends. | One execution interface; interpreter remains the correctness reference. |
| **Memory** | Address translation, RAM/VRAM/WRAM/TCM, MMIO, DMA, fastmem, code-cache invalidation. | CPU and DMA go through explicit bus interfaces. |
| **Video** | 2D engines, 3D geometry, software renderer, compositor, capture. | No frontend surface ownership; output is a core frame buffer. |
| **Audio** | 16 sound channels (PCM8/PCM16/IMA-ADPCM/PSG/noise), FIFO refill, mixer and output stage; capture and host resampling remain deferred/frontend concerns. | Audio output is a consumer, not the emulation clock; output goes through a synchronous sample-sink interface. |
| **Wireless** | Baseband/MAC state, virtual medium, frame timing. | No sockets in the radio model. |
| **Session** | Discovery, transport, host/client clock protocol. | No emulation state ownership; it schedules the machine through an interface. |
| **Platform** | JNI, Android lifecycle, permissions, storage, input, Oboe, Vulkan/GLES surfaces. | Thin; no emulation rules. |

## Threading and determinism

1. The emulation thread owns both CPUs, memory, and the scheduler.
2. Rendering or audio workers may be added later at explicit handoff points.
3. Guest-visible readbacks (display capture, texture reads) force rendering to a checkpoint.
4. Fast-forward, frameskip, and savestates are disabled when a synchronized wireless session requires a shared clock.
5. Instruction traces, input replay, and frame/audio hashes are designed in early so every optimization can be compared with the interpreter/software path.

## Performance-critical direction

The order is deliberate:

1. Correct interpreters and a software renderer.
2. Event-driven scheduling and lazy rendering behind observable checkpoints.
3. Fastmem and a simple block JIT for ARM64, ARM9 first.
4. NEON kernels and optional worker threads where profiling shows a gain.
5. Optional GPU-accelerated 3D behind the same conformance tests.
6. A separate x86-64 JIT only if/when Windows x64 becomes a target.

## Current implementation state (Milestones 1-10)

The platform-neutral core now has a focused CPU interpreter shared by both processors, the shared memory bus, and the DS system infrastructure built so far: a deterministic master clock and scheduler, a validated MMIO register bus, per-CPU interrupt controllers, hardware timers, keypad registers with a host input interface, four DMA channels per CPU, and the shared IPC sync and FIFO block, plus machine-level reset. The CPUs implement a focused instruction subset, the complete exception foundation (reset, Undefined Instruction, `SWI`, Prefetch Abort, Data Abort, IRQ, and FIQ), the ARM946E-S system-control block (CP15 registers, TCMs, and initial instruction/data caches), and BIOS vector mapping driven by user-supplied images. Milestone 7 adds the initial platform-neutral graphics foundation: banked VRAM A-I, standard palettes and OAM, display registers/timing with VBlank/HBlank/VCount IRQs, an Engine A 2D software renderer for text backgrounds and normal tiled sprites, and completed-frame delivery to a thin Android JNI adapter. Milestone 8 adds the platform-neutral sound layer: 16 ARM7 sound channels with PCM8/PCM16/IMA-ADPCM playback, PSG square and noise, per-channel timers, private FIFOs with internal sound-DMA refill through the arm7 bus, the GBATEK-style mixer/volume/pan/SOUNDBIAS output stage, deterministic stereo PCM delivery on the existing master clock, and a non-blocking Android `AudioTrack` adapter. Milestone 9 adds the platform-neutral game-card layer: a non-owning cartridge/ROM abstraction with bounds-safe reads and an SPI save-memory transport boundary, plus a `GameCardController` with per-CPU register banks, ownership, unencrypted and KEY1/KEY2 command protocols, deterministic timing/FIFO behavior, IRQ 19/20 routing, and cartridge DMA through the existing DMA controllers. Milestone 10 adds the platform-neutral firmware and boot layer: a validated user-supplied 256 KiB firmware image with SPI flash behavior, the ARM7 SPI host, POSTFLG and BIOSPROT registers, an execution-PC hook driven by `Cpu::step()`, and deterministic firmware-boot and direct-boot paths on the existing machine timeline. This is still not a complete machine: there is no sound capture/microphone, concrete save-memory chip or persistence implementation, DSi/3DS cartridge support, 3D or the deferred 2D graphics features, firmware-menu/cartridge-menu emulation, or KEY1 secure-area decryption for direct boot, and no commercial game has been shown to run.

| Path | Responsibility |
|---|---|
| `native/include/duet/cpu/cpu.h` | Public CPU interface: `CpuModel`, `ProcessorMode`, `StepResult`, CPSR flag constants, the CPU-aware `Bus` interface, interrupt-line inputs, and `Cpu`. |
| `native/src/cpu/cpu.cpp` | Reset, CPSR/SPSR masking, physical register banking, mode mapping, register/PC read and write rules, user-bank access helpers, exception entry (`takeException`), IRQ/FIQ sampling, vector base selection, and `Cpu::step` fetch dispatch. |
| `native/src/cpu/arm.cpp` | ARM-state decode and execute: data processing, `MUL`/`MLA`/`UMULL`/`UMLAL`/`SMULL`/`SMLAL`, `MRS`/`MSR`, branches, `BX`, ARM946E-S `BLX`/`CLZ`, single data transfer, halfword/signed transfers, `LDM`/`STM` (including the `S`-bit forms), `SWI`, CP15 `MRC`/`MCR`, and undefined/coprocessor-space classification. |
| `native/src/cpu/thumb.cpp` | Thumb-state decode and execute for formats 1-17 (including `MUL`, `PUSH`/`POP`, `LDMIA`/`STMIA`, and `SWI`), 18, and 19, with ARM/Thumb interworking and ARM946E-S `BLX`. |
| `native/src/cpu/alu.cpp` | Interpreter helpers: shifts and `RRX`, add-with-carry and overflow, condition evaluation, and `CLZ`. |
| `native/src/cpu/arm9.h`, `native/src/cpu/arm9.cpp` | `Arm9System` (owned by `Cpu` for ARM946E-S only): CP15 register state, TCM storage and address matching, the I-cache and D-cache arrays, and the ARM9 bus adapter that places TCMs and caches in front of the caller's `Bus`. |
| `native/include/duet/memory/memory_bus.h`, `native/src/memory/memory_bus.cpp` | `duet::memory::MemoryBus`: main RAM, shared WRAM with `WRAMCNT`, ARM7 private WRAM, host-uploaded ARM7/ARM9 BIOS images with their vector mappings, the ARM7 `BIOSPROT` register/read restrictions, and advisory per-CPU execution PCs. `reset()` clears `WRAMCNT` to 0 and clears `BIOSPROT`/its lock and execution PCs while retaining RAM/WRAM contents and BIOS images. |
| `native/include/duet/system/mmio_bus.h`, `native/src/system/mmio_bus.cpp` | `MmioBus`/`MmioRegister`: validated table of memory-mapped registers keyed by exact (address, width, CPU), with per-CPU ownership, handlers that cannot fail, and width masking of read results and write values. |
| `native/include/duet/system/interrupt_controller.h`, `native/src/system/interrupt_controller.cpp` | Per-CPU `InterruptController`: `IME`, `IE`, `IF` (write-1-to-clear), implemented-bit masks, and the level-triggered IRQ line `IME[0] && (IE & IF) != 0` driven into the attached CPU. |
| `native/include/duet/system/timers.h`, `native/src/system/timers.cpp` | Per-CPU `TimerBank`: four 16-bit up-counter timers at `0x04000100`, prescalers 1/64/256/1024, cascade chaining, IRQ enable, start/stop, and exact chunked ticking without drift. |
| `native/include/duet/system/keypad.h`, `native/src/system/keypad.cpp` | Shared `Keypad`: active-low `KEYINPUT`, per-CPU `KEYCNT`, host button interface, and keypad IRQ evaluation into each CPU's `IF` bit 12. |
| `native/include/duet/system/dma.h`, `native/src/system/dma.cpp` | Per-CPU `DmaController`: four DMA channels with SAD/DAD/CNT registers, ARM9 FILL words, address/count/control masks, immediate/timed trigger arming, one unit per tick with channel priority, repeat and IRQ handling, and bus transfers under the owning CPU. |
| `native/include/duet/system/ipc.h`, `native/src/system/ipc.cpp` | Shared `Ipc`: per-CPU `IPCSYNC` and `IPCFIFOCNT` views, two 16-word queues for `IPCFIFOSEND`/`IPCFIFORECV`, error/flush semantics, and edge-triggered FIFO IRQs into each CPU's `IF` bits 17-18 (sync uses bit 16). |
| `native/include/duet/video/video_memory.h`, `native/src/video/video_memory.cpp` | `VideoMemory`: nine VRAM banks A-I with `VRAMCNT` controls, CPU/video-engine window mapping, overlap rules, standard palettes, and OAM. |
| `native/include/duet/video/display.h`, `native/src/video/display.cpp` | `DisplayController`: DISPCNT, BGxCNT, BGxHOFS/BGxVOFS, per-CPU DISPSTAT, shared VCOUNT, scanline timing, VBlank/HBlank/VCount IRQ edge callbacks, and the VCOUNT sync window. |
| `native/include/duet/video/renderer.h`, `native/src/video/renderer.cpp` | `Renderer`: stateless Engine A 2D software renderer for text backgrounds and normal tiled OBJs, priority/transparency composition, backdrop, forced blank/display-mode handling, and BGR555-to-ARGB conversion. |
| `native/include/duet/video/frame_buffer.h` | `FrameBuffer` (single reusable heap-backed 256x192 ARGB8888 buffer) and `FrameSink` delivery interface. |
| `native/include/duet/audio/sound.h`, `native/src/audio/sound.cpp` | `SoundUnit`: 16 ARM7 sound channels with CNT/SAD/TMR/PNT/LEN and `SOUNDCNT`/`SOUNDBIAS` state, private 32-byte FIFOs with 16-byte sound-DMA refill bursts, PCM8/PCM16/IMA-ADPCM decoding, PSG square/noise generators, per-channel timers, GBATEK-style mixing/volume/panning/direct output/SOUNDBIAS, deterministic stereo sample delivery via `AudioSink`, and diagnostics. |
| `native/include/duet/cart/cartridge.h`, `native/src/cart/cartridge.cpp` | `duet::cart::Cartridge` storage abstraction, non-owning `RomImage` view with bounds-safe reads and header chip ID, `BackupMemory` SPI transport interface, and cartridge reset/backup hooks. |
| `native/include/duet/cart/game_card.h`, `native/src/cart/game_card.cpp` | `GameCardController`: per-CPU AUXSPI/ROMCTRL/command/seed register banks, EXMEMCNT ownership, unencrypted and KEY1/KEY2 command handling with user-supplied key table, transfer timing and two-word FIFO, SPI byte transport, IRQ callbacks, and mount/unmount/reset/ownership behavior. |
| `native/include/duet/firmware/firmware.h`, `native/src/firmware/firmware.cpp` | `duet::firmware::Firmware`: user-supplied 256 KiB firmware image validation (identifier, console, chip size, boot-part addresses, user-settings offset, Wi-Fi CRC, user-settings areas), CRC-16 helper, newest user-settings selection, header accessors, and the SPI flash command state machine (WREN/WRDI/RDID/RDSR/READ/FAST READ/PP/PW/page erase/sector erase/deep power-down/release). |
| `native/include/duet/system/spi.h`, `native/src/system/spi.cpp` | `SpiController`: ARM7-only `SPICNT`/`SPIDATA` host with stored mask `0xCF03`, live busy bit 7, `64 << baud` byte timing, device selection, CS hold, absent-device `0xFF` responses, flash protocol reset, and ARM7 IRQ bit 23 callback. |
| `native/include/duet/system/boot.h`, `native/src/system/boot.cpp` | `BootController`: POSTFLG register (`0x04000300`) with execution-PC gating, firmware-boot and direct-boot orchestration, cartridge header/range validation, direct-boot RAM/CP15/register setup and raw binary copy, and deterministic mode/stage/error diagnostics. |
| `native/include/duet/system/system_bus.h`, `native/src/system/system_bus.cpp` | `SystemBus` (`cpu::Bus`): MMIO registers first, then `VideoMemory`, then `MemoryBus`; wires the interrupt, timer, keypad, DMA, IPC, display, sound, Game Card, SPI host, POSTFLG, and BIOSPROT registers to their backing objects and forwards execution-PC updates to `MemoryBus`. Sound registers are ARM7-only and the capture range stays unregistered; Game Card registers have private per-CPU banks plus shared `EXMEMCNT`; SPI is ARM7-only, POSTFLG is per-CPU, and BIOSPROT is ARM7-only. |
| `native/include/duet/system/machine.h`, `native/src/system/machine.cpp` | `Machine`: owns both CPUs, `MemoryBus`, video memory/display/renderer/frame buffer, the `SoundUnit`, the `GameCardController`, the `Firmware`, `SpiController`, and `BootController`, interrupt controllers, timer banks, DMA controllers, shared IPC, keypad, and `SystemBus`; `reset()`, `bootFirmware()`, and `bootDirect()`; display timing events, IRQ sinks, DMA triggers, frame rendering/delivery, sound ticking/sample delivery, Game Card ticking and cartridge DRQ triggers, SPI host ticking/IRQ, and deterministic master-clock scheduling via `stepMasterCycle()`/`runMasterCycles()`. |
| `native/tests/` | Host-side unit tests for state, banking, flags, ARM/Thumb instructions, interworking, unsupported encodings, exceptions, CP15, TCMs, caches, the memory map, CPU data accesses, MMIO validation, interrupts, timers, keypad, DMA, IPC, VRAM/palette/OAM, display timing/IRQs, renderer pixels, frame delivery, sound registers/channels/formats/FIFO/mixer/timing, Game Card registers/commands/encryption/timing/FIFO/SPI/IRQ/mount/ownership, cartridge DMA integration, firmware validation/user settings/SPI flash, SPI host timing/IRQ, POSTFLG/BIOSPROT, firmware-boot/direct-boot validation/state/handoff/repeated boot, scheduler determinism, and reset behavior. |

Build layout in `native/CMakeLists.txt`:

- `duet_cpu` (static library) contains only the CPU sources and public headers. It does not include Android, JNI, or OS headers, and can be built on any host with a C++17 compiler.
- `duet_memory` (static library) contains `MemoryBus` and depends only on the `duet_cpu` public headers. It has no Android, JNI, or OS dependencies either.
- `duet_video` (static library) contains `VideoMemory`, `DisplayController`, `Renderer`, and the public `FrameBuffer`/`FrameSink` interface. It depends only on `duet_cpu` (for `CpuModel`) and has no Android, JNI, UI, or system-layer dependencies.
- `duet_audio` (static library) contains `SoundUnit` and the public `AudioSink`/`StereoFrame` interface. It has no Android, JNI, OS, or system-layer dependencies and can be built on any host with a C++17 compiler.
- `duet_cart` (static library) contains the cartridge/ROM abstraction and `GameCardController`. It has no Android, JNI, OS, or system-layer dependencies and can be built on any host with a C++17 compiler.
- `duet_firmware` (static library) contains the firmware image and SPI flash device abstraction. It has no Android, JNI, OS, or system-layer dependencies and can be built on any host with a C++17 compiler.
- `duet_system` (static library) contains the MMIO bus, interrupt controllers, timers, keypad, DMA controllers, IPC, SPI host, boot controller, system bus, and machine scheduler. It depends on `duet_cpu`, `duet_memory`, `duet_video`, `duet_audio`, `duet_cart`, and `duet_firmware`, and has no Android, JNI, or OS dependencies.
- `duet_core` (shared library) is defined only for Android builds. It keeps `jni.cpp` and `version.cpp`, links `duet_cpu`, `duet_memory`, `duet_video`, `duet_audio`, `duet_cart`, `duet_firmware`, `duet_system`, `jnigraphics`, and `log`, and remains the only JNI entry point. `jni.cpp` owns an Android session around a `Machine` that copies completed frames into a caller-provided `ARGB_8888` Bitmap and pushes stereo samples into a fixed lock-free ring drained by `nativeReadAudio`; the activity presents one power-on frame and streams the ring through `AudioTrack` on a dedicated thread. There is no BIOS/game loader yet.
- `duet_cpu_tests`, `duet_memory_tests`, `duet_cpu_memory_tests`, `duet_audio_tests`, `duet_cart_tests`, `duet_system_tests`, and `duet_boot_tests` are built only when `-DDUET_BUILD_TESTS=ON` and not for Android. CI runs all seven in the `cpu-tests` job; the system suite includes the Milestone 7 graphics, Milestone 8 sound, and Milestone 9 Game Card integration tests, and the boot suite covers Milestone 10.

### Bus interface

`cpu::Bus` is the only way a CPU reaches memory:

- `fetch16`/`fetch32` read instruction halfwords and words.
- `read8`/`read16`/`read32` and `write8`/`write16`/`write32` are data accesses.
- Every call names the initiating `CpuModel`, because the DS memory map is CPU-dependent: the same address can decode to shared WRAM on ARM9 and to private WRAM on ARM7.
- The primitives require natural alignment (halfword accesses need bit 0 clear, word accesses need bits 1:0 clear). A misaligned call is rejected and the CPU must never issue one: in ARM state it pre-aligns or rotates where the architecture says so, and it refuses UNPREDICTABLE unaligned transfers. `Cpu::branchTo` also masks every branch target (`~1` in Thumb state, `~3` in ARM state), so the CPU cannot produce a misaligned fetch.
- A method returns `false` when the access is unmapped or otherwise rejected; a failed read leaves the output untouched. Each successful call transfers the full width or changes nothing.
- ARM946E-S places a TCM/cache adapter in front of the caller's bus (see "ARM9 TCMs" and "ARM9 caches"); the adapter issues only aligned, width-preserving accesses to the underlying bus. ARM7TDMI uses the caller's bus directly.
- `Cpu::step(Bus&)` returns `StepResult::Ok` when the instruction at the PC executed (including a condition-failed instruction acting as a NOP) **or when an exception was taken**. It returns `StepResult::Unimplemented` when the encoding is outside this interpreter's scope or is an UNPREDICTABLE form Duet refuses to execute; that result never changes registers, flags, PC, or memory. Bus faults are no longer reported through `StepResult`: an instruction fetch rejected by the bus raises a Prefetch Abort and a rejected data access raises a Data Abort, both returning `Ok` (see "Exceptions").

### Memory map (`duet::memory::MemoryBus`)

All regions start zeroed. That is an emulator choice for determinism, not a hardware claim: real RAM contents are undefined at power-on.

| Region | ARM9 | ARM7 | Notes |
|---|---|---|---|
| ARM7 BIOS | not visible (addresses `0x00000000–0x00003FFF` are the ITCM when it is enabled, otherwise unmapped) | `0x00000000–0x00003FFF` | 16 KiB image, not mirrored. Unmapped until the host uploads an image. |
| Main RAM | `0x02000000–0x02FFFFFF` | same | 4 MiB, mirrored every 4 MiB on both CPUs. |
| Shared WRAM window | `0x03000000–0x03FFFFFF` | `0x03000000–0x037FFFFF` | Two 16 KiB banks, allocated by `WRAMCNT`, mirrored over the allocated size across each CPU's window. |
| ARM7 private WRAM | not visible (that range is shared WRAM) | `0x03800000–0x03FFFFFF` | 64 KiB, mirrored every 64 KiB, invisible to ARM9. |
| `WRAMCNT` | `0x04000247` | unmapped | ARM9-only 8-bit read/write register; bits 1:0 are used. |
| ARM9 BIOS | `0xFFFF0000–0xFFFFFFFF` | unmapped | 4 KiB image mirrored every 4 KiB over the top 64 KiB of address space. Unmapped until the host uploads an image. |

`WRAMCNT` allocation:

| Value | ARM9 | ARM7 |
|---|---|---|
| 0 | Both banks (32 KiB) | None: the ARM7 shared window mirrors its 64 KiB private WRAM. |
| 1 | Upper bank (16 KiB) | Lower bank (16 KiB) |
| 2 | Lower bank (16 KiB) | Upper bank (16 KiB) |
| 3 | None: every ARM9 shared-window access fails. | Both banks (32 KiB) |

On ARM9, `0x03800000–0x03FFFFFF` is part of the mirrored shared-WRAM window (it fails when ARM9 has 0 KiB allocated); on ARM7 the same addresses are private WRAM. `WRAMCNT` reads return the stored 2-bit value; bits 7:2 are ignored and read as zero. Only an 8-bit access at exactly `0x04000247` from ARM9 reaches it; 16/32-bit accesses at that address and every ARM7 access fail. The register resets to 0, which is an emulator choice because hardware power-up state is not treated as fixed here. Host code can also use `MemoryBus::setWramControl()` and `wramControl()`.

In `MemoryBus` alone, everything else is unmapped and every access fails: palette RAM, VRAM, OAM, the GBA slot, game-card ROM, and all other I/O registers. This is an explicit emulator boundary, not a claim that the hardware ignores those addresses. In a `Machine`, the `SystemBus` places the MMIO registers in front of `VideoMemory` (palette/VRAM/OAM) and then `MemoryBus`; `WRAMCNT` stays in `MemoryBus` and is reached when the MMIO and video-memory lookups miss (see "DS system infrastructure" and "Graphics foundation"). The ARM9 TCMs and caches are not part of `MemoryBus`: they sit inside the ARM9 CPU in front of the bus and never appear to other bus users (see below).

### BIOS memory and vectors

Duet bundles no BIOS, firmware, or ROM. BIOS regions are backed only by images the host supplies at runtime:

- `MemoryBus::loadArm7Bios(const std::uint8_t*, std::size_t)` accepts exactly `kArm7BiosSize` (16 KiB, `0x4000`) bytes and maps them at `0x00000000–0x00003FFF` for ARM7 only, not mirrored.
- `MemoryBus::loadArm9Bios(const std::uint8_t*, std::size_t)` accepts exactly `kArm9BiosSize` (4 KiB, `0x1000`) bytes and maps them at `0xFFFF0000–0xFFFFFFFF` for ARM9 only. The image is mirrored every 4 KiB across the entire top 64 KiB window (addresses decode with `address & 0xFFF`).
- A null pointer or wrong-sized image is rejected and leaves the bus unchanged: an under-sized buffer is never silently zero-padded, and an over-sized one is never truncated. A loaded image persists until another upload replaces it, including across `MemoryBus::reset()` (which only clears `WRAMCNT` to 0; RAM and WRAM contents are retained too). `hasArm7Bios()` and `hasArm9Bios()` report whether an image is present.
- Until an image is loaded, every access (fetch or data read) to that CPU's BIOS region fails, which surfaces in the CPU as a Prefetch or Data Abort. BIOS is never zero-filled or fabricated.
- Loaded BIOS memory is readable and fetchable byte by byte, as halfwords, and as words. Every naturally aligned access at an address inside the window succeeds, including the last word of the ARM7 image (`0x00003FFC`) and any word of the mirrored ARM9 image (`0xFFFF0FFC`, `0xFFFF8000`); misaligned requests are rejected at the bus-primitive level.
- Writes to loaded BIOS memory are accepted and ignored, both from guest code (ARM or Thumb, any width) and through the host `MemoryBus::write*` methods: the bus returns success and the content is unchanged. There is no partial byte update. This "ignore the write" policy is a documented emulator choice.
- `BIOSPROT` (`0x04000308`, ARM7-only 32-bit) starts at 0 (protection disabled, so the M2 read behavior above is preserved). The first nonzero write locks the register to `value & ~1` and ignores later writes. While nonzero, ARM7 reads/fetches below `0x4000` return `0xFF` unless ARM7 is executing inside the BIOS: code executing below BIOSPROT can read the whole BIOS, code executing at or above it can read only addresses at or above it, and code executing outside the BIOS always sees `0xFF`. ARM9 BIOS is unaffected. `MemoryBus` learns the executing PC from `Cpu::step()`/`SystemBus::setExecutionPc()`; direct host reads with no executing instruction follow the outside-BIOS rule.
- The ARM9 BIOS mirror is an emulator choice: the DS decodes a 32 KiB ARM9 BIOS window (per GBATEK) while images are mirrored here over the whole 64 KiB top window from a 4 KiB image. Neither CPU can see the other CPU's BIOS.
- The ARM7 low region (`0x00000000–0x00003FFF`) is also where the ARM9 ITCM lives when ITCM is enabled (fixed base 0). On ARM9 the ITCM takes priority over the bus, so enabling ITCM hides whatever the bus would answer there. The BIOS7 image is only reachable by ARM7.

### Reset state

- **ARM7TDMI:** PC `0x00000000`, CPSR `0xD3` (Supervisor, ARM state, `I` and `F` set), all general-purpose and saved status registers cleared.
- **ARM946E-S:** PC `0xFFFF0000` (high vectors, matching the CP15 `V` reset state), CPSR `0xD3`, CP15 control `0x00002078` (`V = 1`, little-endian/round-robin bits as stored), data/instruction cacheable and bufferable bitmaps 0, protection regions 0, D-cache/instruction cache invalidated, both TCMs empty and disabled, process IDs 0, interrupt lines cleared. Real silicon leaves the general-purpose and saved status registers undefined; zeroing is a deterministic emulator choice. `Cpu::reset()` does not reset the bus or any host-uploaded BIOS.
- **Machine (`Machine::reset()`):** resets both CPUs, both interrupt controllers (`IME`, `IE`, and `IF` cleared; CPU IRQ lines deasserted), both timer banks (reload, counter, control, and prescaler phase cleared; all timers stopped), both DMA controllers (registers, FILL words, internal pointers, and pending/active passes cleared), the shared IPC block (queues, sync outputs/enables, FIFO control, errors, last-received latches, and IRQ-edge conditions cleared), the keypad (held buttons and both `KEYCNT` copies cleared), `MemoryBus` `WRAMCNT` to 0, the display controller and `VRAMCNT` mappings to 0, the sound unit (all channel registers/playback state/FIFOs/timers/mixer phase/diagnostics cleared, `SOUNDCNT` 0, `SOUNDBIAS` `0x0200`), the Game Card controller (both private register banks, `EXMEMCNT` back to `0x6000`, protocol/key/FIFO/transfer/SPI state cleared while retaining the mounted cartridge and loaded key table and resetting the mounted cartridge and its backup), `MemoryBus` `BIOSPROT`/its lock and execution PCs, the SPI host registers/busy and attached flash protocol state, POSTFLG and boot diagnostics (retaining the loaded firmware image and its flash contents), and sets the master-cycle counter to 0. Main RAM, WRAM backing contents, VRAM/palette/OAM backing contents, uploaded BIOS images, the frame sink, the audio sink, and all internal attachments remain in place, so a timer, keypad, DMA, IPC, sound, display, or Game Card event raised after reset still reaches its CPU or sink.

### CPU data access rules

- **Condition-failed ARM instructions** are NOPs: they advance the PC and never touch the bus.
- **ARM single data transfer** covers all addressing-mode-2 forms: immediate offsets, register offsets with immediate shifts (including `LSR #32`, `ASR #32`, and `RRX` using the current C flag), pre- and post-indexing, up and down, and writeback. Post-indexed forms (`P = 0`) always write back; `P = 0, W = 1` (the `LDRT`/`STRT` encoding) runs like an ordinary post-indexed transfer because privilege is not modeled.
- **ARM halfword and signed transfers** cover all six addressing-mode-3 forms for `LDRH`, `STRH`, `LDRSB`, and `LDRSH`, including the 8-bit immediate split across bits 11:8 and 3:0.
- **No load or store updates condition flags.**
- **Unaligned ARM word loads** read the naturally aligned word and rotate it right by `8 * address[1:0]`. This assumes pre-ARMv6 semantics with the ARM946E-S unaligned-access bit (`U`) clear; `U` is not implemented and reads as zero.
- **Unaligned ARM word stores** align the address down to a word boundary and store the full word. Byte transfers accept any address.
- **Unaligned ARM halfword accesses** (`LDRH`, `STRH`, `LDRSH` at an odd address) are UNPREDICTABLE before ARMv6 and return `StepResult::Unimplemented` before any bus access or writeback. `LDRSB` accepts any byte address.
- **PC as an operand:** ordinary reads of R15 use `PC+8`. `STR PC` stores `PC+12`, the ARM7TDMI-documented IMPLEMENTATION DEFINED choice, applied uniformly to both models. Every branch/jump that loads the PC aligns the target (`~3` in ARM state, `~1` in Thumb state), including `MOV PC`, `LDR PC`, `LDM {PC}`, `POP {PC}`, and exception returns.
- **`LDR PC`:** on both models the source address must be word-aligned; an unaligned source is refused as `Unimplemented` before any bus access (the ARMv5T architecture marks a non-word-aligned address for a PC load UNPREDICTABLE, and Duet applies the same refusal to ARM7TDMI). ARM946E-S uses bit 0 of the loaded value to select Thumb state; in Thumb state it clears bit 0 only (`PC = value & ~1`), and in ARM state it clears bits 1:0 (`PC = value & ~3`). Loaded values with `bits[1:0] == 0b10` are refused as `Unimplemented` after the read, before writeback or any other state change. ARM7TDMI word-aligns the target and leaves the instruction-set state unchanged.
- **Writeback** is applied when a load branches to the PC (except on a refused ARM946E-S target).

Refused UNPREDICTABLE ARM forms return `StepResult::Unimplemented` before any bus access, with no writeback or other change:

- writeback (`P = 0` or `W = 1`) when `Rd == Rn`, for loads and stores;
- writeback with `Rn = 15`;
- `Rm = 15` as an offset register;
- a register-specified shift amount (bit 4 set) in single data transfer;
- non-zero bits 11:8 in register-offset halfword/signed transfers;
- `LDRB`/`STRB`/`LDRH`/`LDRSH`/`LDRSB` into `R15`, and `STRH` with `R15` as source;
- `LDR` into `R15` from an unaligned source address;
- halfword/signed space encodings that belong to swap/multiply (`S = 0, H = 0`) or to signed stores / `LDRD`/`STRD` (`S = 1, L = 0`).

Thumb load/store formats 6–11:

- **Format 6** PC-relative load: base `(PC+4) & ~3`, offset `word8 * 4`.
- **Format 7** register-offset `STR`/`STRB`/`LDR`/`LDRB`.
- **Format 8** register-offset `STRH`/`LDRH`/`LDRSB`/`LDRSH` (available on both models).
- **Format 9** immediate-offset word and byte loads/stores (`imm5 * 4` or `imm5`).
- **Format 10** immediate-offset halfword loads/stores (`imm5 * 2`).
- **Format 11** SP-relative word loads/stores (`word8 * 4`) using the current mode's banked SP.

Thumb loads and stores never write back a base register and never change flags. Unaligned Thumb word or halfword accesses, including an unaligned SP plus offset in format 11, return `StepResult::Unimplemented` before any bus access; byte accesses accept any address.

### Multi-word faults

- **Loads are atomic:** `LDM`, Thumb `LDMIA`, and `POP` stage every word and commit registers, writeback, PC, and CPSR only after all reads succeed. If any read faults, the instruction takes a Data Abort (LR_abt = instruction address + 8) with no register, writeback, PC, or CPSR change; the failed access is the last one attempted and no later words are read.
- **Stores are partial:** `STM`, Thumb `STMIA`, and `PUSH` write words in ascending register order and stop at the first failed write. Earlier words remain in memory, the failed write is the last access attempted, and registers, writeback, PC, and CPSR are unchanged; the instruction takes a Data Abort. This is the only place a faulting instruction leaves a visible side effect.
- **Abort register state (both models):** Duet leaves every general-purpose register, including the base register and any writeback, unchanged when a data abort is taken. ARM7TDMI silicon documents an IMPLEMENTATION DEFINED base-register update on some aborts; Duet deliberately applies the same atomic register policy to both models.
- **Post-read refusals:** two interworking checks happen after the reads and before any state change: ARM946E-S `LDM`/`POP {PC}` whose loaded target has `bits[1:0] == 0b10`, and `LDM(3)` when the restored SPSR selects ARM state and the loaded PC has bit 1 set. Both return `StepResult::Unimplemented` with the CPU state untouched.

### ARM multiply instructions

- `MUL`, `MLA`, `UMULL`, `UMLAL`, `SMULL`, and `SMLAL` are decoded from the group-0 multiply space. `SWP`/`SWPB`, multiply-extension (DSP), and media encodings in the same space stay `Unimplemented`.
- Operands are read into temporaries before any destination is written, so `Rd == Rm` is allowed on ARM946E-S. ARM7TDMI refuses `Rd == Rm` for `MUL`/`MLA` and `RdHi`/`RdLo == Rm` for the long forms, matching the pre-ARMv5 UNPREDICTABLE restrictions; `Rd == Rs` stays allowed on both models. Long forms with `RdHi == RdLo` and any use of `R15` as an operand or destination are refused on both models. `UMLAL`/`SMLAL` add the old 64-bit accumulator pair first, and `RdLo == Rs` is allowed.
- With `S == 1`, `N` and `Z` are updated (for long forms from bit 63 and the full 64-bit result), while `C` and `V` are left unchanged on both models. Thumb format-4 `MUL` (`Rd = Rd * Rs`) behaves the same way and refuses `Rd == Rs` on both models.
- Multiply timing is not modeled.

### ARM block transfers and Thumb multiple transfers

- `LDM`/`STM` (group 4) cover `IA`, `IB`, `DA`, and `DB` with or without writeback. Registers always transfer in ascending register order from the lowest address. Addresses are formed from the word-aligned base (`base & ~3`), while writeback stores `base +/- 4N` from the raw base value.
- Refused before any bus access: an empty register list, `Rn = 15`, `LDM` with writeback when the base is in the list, and `STM` with writeback when the base is in the list and is not the lowest-numbered register listed. `STM` with the base in the list otherwise stores the original base value (including the `W = 0` form, where lower-numbered registers may also be listed). `LDM` with `W = 0` and the base in the list lets the loaded value win.
- `S == 0` loads that include R15 follow the same target rules as `LDR PC`: ARM946E-S uses bit 0 to select Thumb state and refuses `bits[1:0] == 0b10` after the reads; ARM7TDMI masks the target to a word boundary and leaves the instruction-set state unchanged. `LDM` never changes the condition flags.
- `S == 1` selects `LDM(2)`/`STM(2)` (no PC in the list, privileged-only, `W` must be 0) or `LDM(3)` (PC in the list, privileged-only). `LDM(2)`/`STM(2)` access the User bank for R8-R14 through explicit user-bank helpers while R0-R7 are shared, and `STM(2)` stores `PC + 12` for a listed R15. `LDM(3)` restores CPSR from the current bank's SPSR, performs writeback in the old mode first, and then branches to the loaded value: the restored SPSR.T selects ARM or Thumb state (`value & ~3` or `value & ~1`). `LDM(3)` refuses after the reads if the restored SPSR has `T == 0` and the loaded PC has bit 1 set.
- Thumb format 15 `LDMIA Rb!, list` / `STMIA Rb!, list`: always write back; `LDMIA` lets a loaded base value win over writeback; `STMIA` refuses a list that contains the base together with a lower-numbered register, and otherwise stores the original base. Empty lists are refused. The Thumb forms have no `S` bit and never change flags.
- Thumb format 14 `PUSH`/`POP`: `PUSH` stores R0-R7 in ascending order and then LR (current bank) at the highest address, `SP = SP - 4N`; `POP` loads R0-R7 and then PC, `SP = SP + 4N`. Addresses use `SP & ~3` and SP keeps its raw low bits. An empty list with no LR/PC is refused. `POP {PC}` follows the same model split as `LDM` with PC: ARM946E-S selects the state from bit 0 and refuses `bits[1:0] == 0b10` after the reads; ARM7TDMI clears only bit 0 and stays in Thumb state. Only the `0xB400`- and `0xBC00`-range encodings are `PUSH`/`POP`; `0xB600`/`0xBE00` are Undefined Instructions (ARM9 also reserves `0xB1xx–0xB3xx`, `0xB6xx–0xB7xx`, `0xB9xx–0xBBxx`, and `0xBExx–0xBFxx`).

### PSR transfer (MRS/MSR)

- `MRS` copies CPSR (or the current mode's SPSR) to a non-R15 register; `MRS SPSR` in User or System mode is refused. The ARM946E-S Q flag is visible in bit 27; ARM7TDMI masks it out.
- `MSR` (register and rotated-immediate forms) updates CPSR or the current bank's SPSR in the bytes selected by bits 19:16: `f` (31:24), `s` (23:16), `x` (15:8), and `c` (7:0).
- **Control byte (fixed for Milestone 4):** in privileged modes `MSR CPSR_c` and `MSR SPSR_c` write `I` and `F` as well as the mode field. The privileged control mask is `UserMask | PrivMask | InterruptMask` (`InterruptMask = 0x000000C0`); the SPSR form adds `StateMask` so it may also set `T`, while a privileged `MSR CPSR` operand with `T` set (bit 5) is refused as `Unimplemented` regardless of the field mask. User-mode `MSR CPSR` writes only the flag byte(s) and ignores mode, control, and interrupt bits without refusing. Earlier milestones incorrectly left `I`/`F` unwritable; the behavior and tests have been corrected.
- Writable flag bits follow the pre-ARMv6 ARM ARM pseudocode: `UserMask` is `0xF0000000` on ARM7TDMI and `0xF8000000` on ARM946E-S (Q is writable only on ARM9).
- Unallocated flag-byte bits in the operand are refused regardless of the field mask: bits 26:24 on both models, plus bit 27 on ARM7TDMI (`UnallocMask` `0x0FFFFF00` on ARM7TDMI, `0x07FFFF00` on ARM946E-S). A field mask of zero is a no-op.
- If the `c` field is selected by a privileged write, the resulting mode field `(old & 0x10) | (operand & 0x0F)` must decode to a valid mode; otherwise the whole `MSR` is refused before any change. Bit 4 is preserved from the old value. For an SPSR write, `old` is the current SPSR: every SPSR resets to zero, so a mode-field write is refused until bit 4 has been set by a valid write.
- `MSR SPSR` in User or System mode is refused.
- MSR/MRS decode uses field-mask-agnostic patterns (`0x0FB0FFF0`/`0x0FB0F000`), so any combination of `f`/`s`/`x`/`c` reaches the PSR path rather than being decoded as a data-processing instruction.

### Exceptions

All exception entry goes through one helper, `takeException(kind, returnAddress)`: LR of the target mode receives `returnAddress`, SPSR of the target mode receives the old CPSR, and the new CPSR is `(old & ~(mode | T)) | targetMode | I`, with `F` additionally set only for FIQ (preserved otherwise). The fetched PC becomes the vector address. At most one exception is taken per `step()`; there is no nesting inside a call. If the vector fetch itself faults, that is reported as a Prefetch Abort on the next `step()`.

| Exception | Entry | Vector offset | LR_<mode> |
|---|---|---|---|
| Reset | `Cpu::reset()` | ARM7 base + 0, ARM9 base + 0 (PC starts at the base itself: `0x00000000` / `0xFFFF0000`) | — |
| Undefined Instruction | Architecturally UNDEFINED encoding with passing condition, or `UDF` (`0xE7F000F0`), or a refused coprocessor/CP15 encoding (below) | base + `0x04` | instruction address + 4 (ARM) / + 2 (Thumb) |
| `SWI` | ARM or Thumb `SWI` | base + `0x08` | instruction address + 4 (ARM) / + 2 (Thumb) |
| Prefetch Abort | Instruction fetch rejected by the bus | base + `0x0C` | address of the faulting fetch + 4 |
| Data Abort | Data read/write rejected by the bus or cache/TCM misalignment | base + `0x10` | instruction address + 8 |
| IRQ | `irqLine()` true and `CPSR.I` clear, sampled at the start of `step()` | base + `0x18` | PC at the boundary + 4 (both states) |
| FIQ | `fiqLine()` true and `CPSR.F` clear, sampled before IRQ | base + `0x1C` | PC at the boundary + 4 (both states) |

- **Vector base:** ARM7TDMI always uses `0x00000000`. ARM946E-S uses CP15 control bit 13 (`V`): `0xFFFF0000` when set, `0x00000000` when clear. `V` resets to 1, matching the DS reset state. All vectors for a CPU move together when `V` changes. The vector memory itself is supplied by the BIOS map (or, when `V = 0` on ARM9 with ITCM enabled, by the ITCM, which sits in front of the bus).
- **Priority:** when several events coincide, a completed data access fault wins over a pending interrupt raised during the same instruction (the Data Abort is taken and LR_abt points at the instruction; the IRQ stays pending and is taken later once unmasked). At an instruction boundary, FIQ is sampled before IRQ. A pending unmasked interrupt preempts the next instruction before it executes, so the instruction has no side effects.
- **Return:** Data Abort returns with `SUBS PC, LR, #8` (re-executing the faulting instruction); Prefetch Abort, IRQ, and FIQ return with `SUBS PC, LR, #4`; Undefined and `SWI` return with `MOVS PC, LR`. Those data-processing forms with `S == 1` and `Rd == 15` restore CPSR from the current bank's SPSR and load the PC with interworking on ARM946E-S (`LDM(3)` is the other return path). In User or System mode that form has no SPSR and is refused.
- **IRQ/FIQ length:** LR_irq/LR_fiq hold the address of the next instruction plus 4 in both ARM and Thumb state; there is no state-dependent adjustment.
- **Undefined vs Unimplemented:** architecturally UNDEFINED encodings with a passing condition take the Undefined Instruction exception. This includes ARM7TDMI `BLX` (immediate and register), `CLZ`, Thumb `BLX Rm`/`BLX` suffix, the `UDF` pattern `(instruction & 0x0FF000F0) == 0x07F000F0`, ARM coprocessor-space encodings outside the CP15 rules (CDP, LDC/STC and MCRR/MRRC group 6, bit-4-clear space, coprocessors other than 15, ARM7TDMI CP15 access, User-mode ARM9 CP15 access), Thumb `0xDE**`, and the unallocated Thumb encodings `0xB1xx–0xB3xx`, `0xB6xx–0xB7xx`, `0xB9xx–0xBBxx`, `0xBExx–0xBFxx`. The condition is checked before classification, so a condition-failed UNDEFINED encoding is a NOP. `cond == 0xF` (unconditional space) without a valid BLX remains `Unimplemented`. Other UNPREDICTABLE forms (empty Thumb register lists, ARM9 `BLX Rm` with `Rm = 15`, ARM9 BLX suffix with bit 0 set, Thumb format-5 `h1 = h2 = 0`, CP15 `MRC`/`MCR` with a passing non-`AL` condition or `rd == 15`, and unsupported CP15 fields) stay `Unimplemented`. The full CP15 decode order is listed under "ARM9 system control".
- **Other coprocessors:** all `MRC`/`MCR`/`CDP`/`LDC`/`STC` encodings outside valid ARM946E-S CP15 are Undefined Instructions on both models. A condition-failed coprocessor-space instruction is a NOP on both models.

### ARM9 system control (CP15, TCMs, caches)

The ARM946E-S system-control block lives in `Arm9System` inside `Cpu`; ARM7TDMI has no CP15 and raises Undefined Instruction for every CP15 encoding. The `MRC p15`/`MCR p15` instructions are decoded only in ARM state; a privileged-mode check is applied to every access.

#### CP15 registers

| Register | Access | Behavior |
|---|---|---|
| `c0` (ID/feature) | read | `opcode_2 = 0` main ID `0x41059461`; `opcode_2 = 1` cache type `0x0F0D2112`; `opcode_2 = 2` TCM status `0x00140180`; `opcode_2 = 3..7` return the main ID. Any write is `Unimplemented`. |
| `c1` (control) | read/write | Only `crm = 0, opcode_2 = 0`. Write stores `(value & 0x000FF085) | 0x78`: bits `M`(0), `C`(2), `B`(7), `I`(12), `V`(13), `RR`(14), bit 15, `DTCM enable`(16), `DTCM load`(17), `ITCM enable`(18), `ITCM load`(19) are writable; bits 6:3 are SBO and forced to 1 (the `0x78`), and all other bits, including reserved bit 1, are forced to 0. Reset `0x2078` (`V = 1`). |
| `c2` (cacheable bitmaps) | read/write | `crm = 0`; `opcode_2 = 0` data, `1` instruction. Only bits 7:0 are stored, indexed by region number (not by address bit). |
| `c3` (bufferable bitmap) | read/write | `crm = 0, opcode_2 = 0` only; only bits 7:0 are stored. |
| `c5` (access permission) | read/write | `crm = 0, opcode_2 = 0..3`. Storage only (no permission checking is performed). `opcode_2 < 2` stores 16 bits, `2`/`3` store all 32 bits. |
| `c6` (protection region) | read/write | `crm = 0..7`. Reads with `opcode_2 = 0` or `1` return the region value; writes require `opcode_2 = 0` and store `value & 0xFFFFF03F`. Reset 0. Attribute use only: bit 0 enables the region, `n = (value >> 1) & 0x1F` selects the size `2 << n` bytes, and bits 31:12 hold the base (`base = value & 0xFFFFF000`). A region matches only when it is enabled and `n >= 11` (at least 4 KiB), and the address lies in `[base, base + (2 << n))`. Regions are checked from 7 down to 0 and the first match wins; no match means non-cacheable and non-bufferable. The access-permission bits of `c6` and the `c5` registers are not enforced. |
| `c7` (cache operations) | write | All reads are `Unimplemented`. Writes: `c5,0` invalidate all I-cache; `c5,1` invalidate I-cache line; `c13,1` prefetch I-cache line; `c6,0` invalidate all D-cache; `c6,1` invalidate D-cache line; `c10,1` clean D-cache line by MVA; `c14,1` clean and invalidate D-cache line by MVA; `c10,2` clean D-cache by set/way; `c14,2` clean and invalidate D-cache by set/way; `c10,4` drain write buffer (no-op); `c0,4` wait for interrupt (no-op). Any other `c7` transfer is `Unimplemented`. |
| `c9` (TCM region) | read/write | `crm = 1`; `opcode_2 = 0` data TCM, `1` instruction TCM (other `crm` values are `Unimplemented`). Read returns the stored raw value (`c9,1,1` masks off the base bits). Writes store `value & 0xFFFFF03E` after validation (below). Reset: DTCM `0x0A` (16 KiB at base 0), ITCM `0x0C` (32 KiB). |
| `c13` (process ID) | read/write | `opcode_2 = 1` only; `crm = 0` data PID, `crm = 1` instruction PID (other `crm` values are `Unimplemented`). Full 32-bit storage; not used for address translation. Reset 0. |
| `c15` | write | Only `c8,2` (legacy wait-for-interrupt form) is accepted as a no-op. Every other `c15` read or write is `Unimplemented`. |

Decode rules and refusals. The condition is checked first: a condition-failed instruction is a NOP, and `cond == 0xF` returns `Unimplemented` (except the ARM946E-S `BLX` immediate form). For a passing condition the checks run in this order:

1. **Coprocessor-space shape:** an encoding outside the `MRC`/`MCR` pattern (bits 27:24 not `1110`, or bit 4 clear, which includes `CDP`) or with a coprocessor number other than 15 raises Undefined Instruction on both models. The group-6 encodings (`LDC`/`STC`, `MCRR`/`MRRC`) also raise Undefined Instruction on both models when the condition passes.
2. **Condition:** a CP15 `MRC`/`MCR` with a passing condition other than `AL` (`0b1110`) returns `StepResult::Unimplemented` on both models. This is checked before the model and privilege checks, so a passing non-AL condition is `Unimplemented` even in User mode and on ARM7TDMI.
3. **Model:** ARM7TDMI `MRC`/`MCR` with condition `AL` and coprocessor 15 raises Undefined Instruction (no CP15), with `LR = instruction address + 4`.
4. **Privilege:** on ARM946E-S, a CP15 access in User mode raises Undefined Instruction. This is checked before the `rd == 15` and register checks, so every User-mode CP15 access with a passing `AL` condition traps the same way. System mode is privileged for CP15 purposes, like every other non-User mode.
5. **Transfer register:** `rd == 15` returns `StepResult::Unimplemented`.
6. **Register access:** `opcode_1 != 0` or any register/`crm`/`opcode_2` combination not listed in the table above returns `StepResult::Unimplemented` with no state change; otherwise the read or write completes and returns `Ok`.

Every `Unimplemented` result leaves all state unchanged, including the PC.

#### TCM configuration and mapping

- **ITCM** is fixed at base `0x00000000`; only the size is programmable: `size = 512 << n` bytes where `n = (value >> 1) & 0x1F`. Reset `0x0C` gives `n = 6`, 32 KiB. Writes with a non-zero base field (`value & 0xFFFFF000 != 0`) are refused as `Unimplemented`, as are `n < 3` or `n > 23` (sizes below 4 KiB or above 4 GiB).
- **DTCM** is movable: base `value & 0xFFFFF000`, same size formula. Reset `0x0A` gives `n = 5`, 16 KiB at base 0. Writes with `n < 3`, `n > 23`, a base not aligned to the TCM size, or `base + size > 2^32` are refused as `Unimplemented`.
- **Contents** persist across disabling or reconfiguring a TCM (so shrinking and growing back reveals the old bytes); `Cpu::reset()` zeroes both TCMs. A TCM access never reaches the bus and is invisible to the other CPU and to host `MemoryBus` calls.
- **Mapping priority (ARM9 data path),** evaluated for each access: reads check ITCM (enabled and address inside it, not in ITCM load mode) first; if the ITCM area is in load mode and the DTCM covers the address (and is not itself in load mode), the DTCM serves the read; otherwise an enabled DTCM that covers the address serves it; otherwise the access goes to the cache/outer-bus path. Writes check an enabled ITCM first (even in load mode), then an enabled DTCM (even in DTCM load mode), then the cache/outer-bus path.
- **Fetch** checks an enabled ITCM (in both normal and load mode) first; otherwise it goes to the instruction-cache/outer path. The DTCM never serves instruction fetches, even when it covers the PC address.
- **Bounds and alignment:** a TCM hit requires the entire access to lie inside the TCM (`address + width <= base + size`; accesses straddling the end miss and fall through to the bus). TCM data accesses must be naturally aligned; a misaligned access returns `false` and surfaces as a Data Abort. The ITCM and DTCM are each a single flat buffer aliased by masking the offset with the configured size; `c1` bits 17/19 (`load mode`) only affect the read priority described above.

#### Cache geometry and policies

- **Geometry:** instruction cache 8 KiB = 4 ways × 64 sets; data cache 4 KiB = 4 ways × 32 sets; 32-byte lines (8 words). Set index is `(address >> 5) & (setCount - 1)`; tag is `address >> tagShift` (`tagShift` 11 for I-cache, 10 for D-cache). Replacement is deterministic per-set round-robin (`nextVictim[set]`), advancing only when a line is installed; invalidation does not reset it. The `RR` bit in `c1` is stored but replacement is always this deterministic policy.
- **Cacheability:** data accesses are cacheable when `M && C`, a `c6` region matches the address, and the matching region's bit in the `c2` data bitmap is set. Bufferable requires a matching region and the region's bit in `c3`. Instruction fetches are cacheable when `M && I`, a region matches, and the region's bit in the `c2` instruction bitmap is set. Clearing a bitmap bit does not invalidate lines already resident; those lines continue to be used only if the address is cacheable again (or are invalidated explicitly).
- **Line fill:** reads the 8 words of the line linearly from the line base into a temporary buffer, using `read32` for the data cache and `fetch32` for the instruction cache, then installs the line. If any access fails, nothing is installed, nothing is evicted, no dirty victim is written back, and the demand access returns `false` (Data Abort for a data read; for an instruction fetch the failed fetch is a Prefetch Abort). When a valid dirty victim is chosen on the data side, it is written back after a successful fill. A failed or partially failed victim write-back is not retried: the fill still installs the new line (with the dirty flag clear), so the victim's un-written-back words are lost. Explicit `c7` clean operations behave differently: on a write-back failure they keep the line valid and dirty (see "Maintenance").
- **Reads:** non-cacheable → outer read of the same width. Cacheable → line hit returns from the line; miss fills the line and returns the word from it.
- **Writes:** non-cacheable or cache miss → direct outer write of the same width (no allocate-on-write-miss, even in write-back mode, and no line-fill). Cache hit in a bufferable region (write-back) → update the line and mark it dirty, no bus access. Cache hit in a non-bufferable region (write-through) → outer write first; if it fails the line is unchanged and the instruction takes a Data Abort, otherwise the line is updated.
- **Maintenance:** `invalidateAll` clears valid and dirty bits without write-back. Invalidate-line/clean-line-by-MVA operate on the line matching the address. Clean-by-MVA writes back a dirty line (a failed write-back leaves it dirty and valid; with the clean-and-invalidate form, invalidation is skipped on failure). Set/way clean takes the way from `(operand >> 30) & 3` and the set index from `(operand >> 5) & (setCount - 1)`; an absent line is a no-op, and a failed write-back leaves the line valid and dirty rather than invalidating it.
- **Uncertainties / emulator choices:** the write-back failure outcome above, the no-allocate-on-write-miss rule, the absence of snooping between ARM7/main-bus writes and ARM9 caches, and the fact that cache and TCM operations are immediate (no timing) are documented policies, not cycle-accurate hardware models. Whether a data abort on a store inside a cached line is precise in the same way on silicon is not claimed. The `c1` endianness bit (`B`, bit 7) is stored only (the model is little-endian); the ARM946E-S `U` (unaligned access) and `XP` bits are not implemented, read as zero, and have no effect.

### DS system infrastructure (Milestone 5)

`duet::system` adds the first machine-level devices on top of the CPU and memory modules. `Machine` owns both `Cpu` instances, one `MemoryBus`, per-CPU `InterruptController` and `TimerBank` objects, one shared `Keypad`, and a `SystemBus` that both CPUs use. Existing CPU, CP15, cache, TCM, and `MemoryBus` behavior is unchanged.

#### Master clock and scheduler

- `Machine::kMasterClockHz = 33513982` is the shared 33.513982 MHz master clock (bus and timer clock for both CPUs).
- `Machine::stepMasterCycle()` executes exactly one master tick: it advances the Milestone 8 `SoundUnit`, ticks both timer banks by one cycle, ticks the Milestone 9 Game Card controller and raises cart-DMA triggers for each CPU whose card data is ready, services display timing (M6 DMA trigger edges, M7 line-start/HBlank state and IRQs, and at line 192 the frame render/sink delivery), ticks both DMA controllers, then gives the CPUs instruction slots in the fixed order **ARM9, ARM7, ARM9** (two ARM9 slots and one ARM7 slot per tick, matching the 2:1 core-clock ratio when each instruction gets one core-clock slot), skipping a CPU in that tick while its DMA controller has a pending or active pass, then increments `masterCycles()`. `runMasterCycles(n)` is exactly `n` calls to `stepMasterCycle()`; zero cycles are a no-op.
- Timers advance before the CPU slots, so an overflow on a tick is already visible in `IF` and on the IRQ line when the first CPU slot of that tick is sampled. Each slot is one `Cpu::step(bus)` call; an unmasked pending interrupt is taken at the start of the next slot for that CPU.
- This is a deterministic interleave, not a cycle-accurate timing model: instructions do not consume wait states or variable latencies, and no other device claims time. A run split into arbitrary `runMasterCycles()` chunks produces the same CPU, timer, and interrupt state as one call with the same total (covered by tests).

#### MMIO bus and system bus

- `MmioBus` stores `MmioRegister` entries: `{address, width (Byte/Halfword/Word), cpus (kCpuArm9/kCpuArm7/kCpuBoth), readable, writable, read handler, write handler, context}`.
- `add()` rejects a misaligned address for its width, an empty or unknown CPU mask, an entry with neither direction, a missing handler for an enabled direction, and any other entry with the same `(address, width)` that shares a CPU bit. The same `(address, width)` may be registered for disjoint CPUs (how per-CPU registers share an address), and different widths may overlap the same bytes (for example a 16-bit timer lane and the 32-bit combined word), because lookup matches `(address, width, cpu)` exactly.
- `read()`/`write()` return `false` without calling a handler or changing the output when no entry matches the address, width, and CPU or when the direction is disabled. Handlers run only after all checks pass, cannot fail, receive a write value masked to the register width, and return a read value that the bus masks to the register width. Failed reads leave the caller's output untouched.
- `SystemBus` implements `cpu::Bus`. Fetches go directly to `MemoryBus`. Data accesses try `MmioBus` first with the exact access width; on a miss or a disabled direction the same access falls back to `MemoryBus`. Widths or CPUs that a register does not accept therefore reach `MemoryBus`, which rejects the unmapped system-register addresses; the combined result is `false` with no state or output change. `WRAMCNT` (`0x04000247`) is not in `MmioBus`: it is still the ARM9-only 8-bit register in `MemoryBus`, reached through the fallback path.

| Address | Register | Accepted widths | CPUs | Behavior |
|---|---|---|---|---|
| `0x04000100 + 4n` | `TMnCNT_L` (n = 0..3) | 16-bit | per CPU | Read: current counter. Write: reload register only (running counter unchanged). |
| `0x04000102 + 4n` | `TMnCNT_H` (n = 0..3) | 16-bit | per CPU | Read/write control; implemented mask `0x00C7` (`0x00C3` for Timer 0); unused bits read 0 and ignore writes. |
| `0x04000100 + 4n` | `TMnCNT` combined | 32-bit | per CPU | Read: counter in bits 15:0, control in bits 31:16. Write: L (reload) then H (control), so a start edge uses the new reload. |
| `0x04000130` | `KEYINPUT` | 16-bit | both | Read: active-low buttons in bits 9:0, bits 15:10 zero (`0x03FF` with nothing held). Write: accepted and ignored. |
| `0x04000132` | `KEYCNT` | 16-bit | per CPU | Read/write; implemented mask `0xC3FF` (buttons 9:0, IRQ enable bit 14, AND/OR condition bit 15); bits 13:10 read 0. |
| `0x040000B0 + 0x0C * n` | `DMAnSAD`/`DMAnDAD`/`DMAnCNT` (n = 0..3) | 32-bit (also 16-bit `CNT_L`/`CNT_H` lanes at +8/+10) | per CPU | DMA channel registers; see "DMA and IPC" below. |
| `0x040000E0 + 4n` | `DMAnFILL` (n = 0..3) | 32-bit | ARM9 only | General-purpose DMA fill words; ARM7 accesses are rejected. |
| `0x04000180` | `IPCSYNC` | 16-bit | per CPU | Per-CPU view of the shared sync register. |
| `0x04000184` | `IPCFIFOCNT` | 16-bit | per CPU | Per-CPU FIFO control/status; write-1-to-clear error, write-only flush. |
| `0x04000188` | `IPCFIFOSEND` | 32-bit write-only | per CPU | Pushes one word into this CPU's send queue. |
| `0x04100000` | `IPCFIFORECV` | 32-bit read-only | per CPU | Pops one word from the peer's send queue. |
| `0x04000208` | `IME` | 16-bit and 32-bit | per CPU | Read/write; only bit 0 exists, upper bits read 0 and ignore writes. |
| `0x04000210` | `IE` | 32-bit | per CPU | Read/write; stores only the implemented bits for that CPU. |
| `0x04000214` | `IF` | 32-bit | per CPU | Read: pending bits. Write: write-1-to-clear (bits written 1 are acknowledged; writing 0 leaves them set; cannot set bits). |
| `0x04000247` | `WRAMCNT` | 8-bit | ARM9 only | Handled by `MemoryBus`, not `MmioBus` (see the memory map). |

8-bit accesses to the `duet::system` registers are rejected (they fall through to `MemoryBus` and fail). Per-CPU registers are separate copies at the same address: a write by ARM9 never changes ARM7's `IME`, `IE`, `IF`, timers, or `KEYCNT`, and vice versa. `KEYINPUT` is shared. There are no `IE2`/`IF2` registers: those exist only in DSi mode on ARM7 (`0x04000218`/`0x0400021C`), so on the original-DS machine those addresses stay unmapped and rejected.

#### Interrupt controller

- Each CPU has `IME` (`0x04000208`), `IE` (`0x04000210`), and `IF` (`0x04000214`).
- Implemented `IE`/`IF` bits: ARM9 `0x003F3F7F` (display 0-2, timers 3-6, DMA 8-11, keypad 12, GBA-slot IRQ 13, IPC/game-card 16-20, geometry FIFO 21); ARM7 `0x01DF3FFF` (adds ARM7 SIO/RTC 7, hinge/SPI/Wi-Fi 22-24). Unused bits read 0 and ignore writes; this read-as-zero/ignore-write behavior is an inferred emulator choice because documentation only marks them "not used". Milestone 5 added sources for timer bits 3-6 and keypad bit 12; Milestone 6 adds DMA bits 8-11 and IPC bits 16-18 (see below). Other implemented bits can still be cleared through `IF` writes only (software cannot set pending bits by writing `IF`).
- `IF` is write-1-to-clear. `IME` uses bit 0 only. `IE` and `IF` reset to 0, `IME` to 0.
- The CPU IRQ input is level-triggered: `line = IME[0] && ((IE & IF) != 0)`. It is recomputed on every `IME`, `IE`, or `IF` change and whenever the controller is attached to a CPU. The line stays asserted while a pending, enabled bit remains and `IME` is set, so the CPU (which samples IRQ at the start of `Cpu::step()`) re-enters the handler after returning unless software clears the source's `IF` bit. DS peripherals never drive FIQ; the CPU FIQ input is left untouched.
- Timer 0-3 overflows raise ARM9/ARM7 `IF` bits 3-6; keypad conditions raise `IF` bit 12; DMA completion raises `IF` bits 8-11 and IPC events raise bits 16-18 (Milestone 6).

#### Hardware timers

- Each CPU has four private timers, Timer 0-3, at `0x04000100-0x0400010F`, driven at the 33.513982 MHz master clock. All four timers in a bank are independent of the other CPU's bank.
- `TMnCNT_H` bits: 0-1 prescaler (`00` = F/1, `01` = F/64, `10` = F/256, `11` = F/1024), bit 2 cascade (Timer 1-3 only; Timer 0 masks it out), bit 6 IRQ enable, bit 7 start; bits 3-5 and 8-15 are unused and masked out.
- Reading `TMnCNT_L` returns the current 16-bit up-counter; writing it sets only the reload value and never changes the current counter. The reload value is copied into the counter on a start bit 0 -> 1 edge and after every overflow. A 32-bit write applies L then H, so starting in the same write uses the newly written reload. Stopping (start 1 -> 0 or 0) freezes the counter without reloading; writing the control register again with start already 1 does not reload the counter.
- The counter increments toward `0xFFFF`. A timer at counter value `C` overflows on its `(0xFFFF - C + 1)`-th increment (`0xFFFF` overflows on the next increment), then reloads to the reload value; the period in increments is `0x10000 - reload` (reload `0xFFFF` -> one increment; reload 0 -> 65536 increments).
- A non-cascaded timer increments once every 1/64/256/1024 clock ticks according to its prescaler. The prescaler phase is kept as an exact remainder, so arbitrary `tick()` chunk sizes produce the same counter and overflow count as single ticks with no drift.
- Cascade: Timer `n > 0` with the cascade bit set ignores its own prescaler and increments once for every overflow of Timer `n - 1`, regardless of whether the upstream timer's IRQ is enabled. Timers are evaluated in order 0..3 within a tick call, so a cascade overflow propagates through a chain (0 -> 1 -> 2 -> 3) within the same master tick. Timer 0 masks the cascade bit out (it reads 0 and ignores writes), so Timer 0 always counts at its own prescaler.
- On each overflow with IRQ enable set, the timer ORs `1 << (3 + n)` into its CPU's `IF`; overflows with IRQ disabled still reload and cascade but set no flag.
- Prescaler phase on configuration changes is not specified by hardware documentation. Duet's documented choice: the phase resets to 0 on a start 0 -> 1 edge, on stop, and whenever the prescaler or cascade bits change while the timer remains running. A timer already running across a control rewrite that only changes the IRQ-enable bit keeps its phase.
- Register semantics are cumulative for chunked `tick(n)`: `interrupts_->raise()` is called once per overflowing timer in a call, so a chunk containing many overflows still results in the same single pending `IF` bit.

#### Keypad

- The ten DS buttons (A, B, Select, Start, Right, Left, Up, Down, R, L) are shared by both CPUs. `KEYINPUT` bits 0-9 are active-low (0 = pressed), bits 15:10 read 0, so with nothing held it reads `0x03FF`. Host input enters through `Keypad::setButton(Button, bool)` and `Keypad::setPressedMask(uint16_t)` (bit `i` = button `i` held; only bits 9:0 are used). This is the interface a future Android input adapter will drive.
- Each CPU has a private `KEYCNT` at `0x04000132`: bits 9:0 select buttons, bit 14 enables the keypad IRQ, bit 15 selects the condition (0 = any selected button pressed, 1 = all selected buttons pressed); bits 13:10 read 0. `KEYCNT` resets to 0.
- Keypad IRQ policy (edge versus level timing is not pinned down by hardware documentation; this is Duet's documented choice): the condition is evaluated whenever the held-button set actually changes (for both CPUs) and whenever a CPU writes its own `KEYCNT` (for that CPU only, even if the written value is unchanged). If `KEYCNT` is enabled and the condition holds, `IF` bit 12 is raised for that CPU. Holding a still-satisfied condition after software clears `IF` does not re-raise it; any real button-state change while the condition holds (including pressing or releasing an unselected button) re-raises it. Enabling `KEYCNT` while the condition already holds raises it. An empty selection (bits 9:0 all zero) never raises, including in AND mode where it would otherwise be vacuously true.
- `KEYINPUT` writes from either CPU are accepted and ignored (read-only register), consistent with the BIOS write-ignore policy rather than taking a Data Abort.

#### Reset and persistence

`Machine::reset()` is described under "Reset state". In short, it clears the CPUs, interrupt controllers, timers, DMA controllers, IPC state, keypad state/KEYCNT, `WRAMCNT`, the display controller and `VRAMCNT` mappings, the sound unit, and the master-cycle counter, while keeping main RAM, WRAM contents, VRAM/palette/OAM backing contents, uploaded BIOS images, the frame sink, the audio sink, and the internal wiring between components. A reset machine has no stale pending interrupts, running timers, armed DMA channels, buffered IPC words, or display mode/layer state, and enabling `IME`/`IE` after reset cannot observe an interrupt from before the reset.

#### Hardware uncertainties and deliberate choices (Milestone 5)

- Original DS has only `IME`/`IE`/`IF` per CPU; DSi-only `IE2`/`IF2` are intentionally absent.
- `IME` accepts 16-bit and 32-bit accesses on both CPUs (sources differ on the documented width and libnds uses 32-bit); only bit 0 is implemented.
- Unused `IE`/`IF` bits read as zero and ignore writes.
- Timer prescaler phase resets on start, stop, and prescaler/cascade changes while running (hardware phase is undocumented).
- Timer control mask `0x00C7` (`0x00C3` for Timer 0); reads of `TMnCNT_L` return the current counter; writes change only reload; 32-bit combined access is L then H.
- Cascade chains propagate within one tick call; Timer 0's cascade bit is not implemented (reads 0, writes ignored).
- Register widths are stricter than some hardware-documented aliases: only the widths in the register table are accepted (for example 8-bit `IME` accesses on ARM9 and 32-bit `KEYINPUT`/`KEYCNT`/timer-lane accesses are rejected with no state change and fall through to `MemoryBus`).
- Keypad IRQ is evaluated on real button-set changes and on that CPU's `KEYCNT` writes; empty selections never trigger; writes to `KEYINPUT` are accepted and ignored.
- Scheduler order is the deterministic fixed interleave ARM9, ARM7, ARM9 per master tick with timers, display timing (including DMA trigger edges) and DMA ticks first, not a cycle-accurate timing model.
- `WRAMCNT` remains in `MemoryBus`; MMIO width/CPU mismatches fall through to `VideoMemory`/`MemoryBus` and fail there with the output untouched.
- Not yet implemented in this layer: wireless/RTC/SIO/hinge IRQs and timer-derived LAN clocking. Their `IE`/`IF` bits exist in the masks but have no sources. Display VBlank/HBlank/VCount IRQ sources are provided by Milestone 7's `DisplayController`; Milestone 8's sound hardware adds its own channel timers inside `SoundUnit` and does not raise one of these IRQ lines; Milestone 9's `GameCardController` raises IRQ 19 (transfer complete, transfer-owning CPU) and IRQ 20 (media change, both CPUs) through callbacks wired by `Machine`.

### DMA and IPC (Milestone 6)

`duet::system` adds four DMA channels per CPU and the shared ARM9/ARM7 IPC block. Existing Milestone 1-5 behavior is unchanged except that `Machine` now evaluates display-derived DMA trigger edges and ticks both DMA controllers before the CPU slots, and skips a CPU while that CPU's DMA controller has a pending or active pass.

#### DMA

- Registers: each CPU has DMA0-DMA3 at `0x040000B0 + 0x0C * n` with 32-bit `SAD` (+0) and `DAD` (+4), and a 32-bit `CNT` (+8) that is also exposed as 16-bit `CNT_L` (+8) and `CNT_H` (+10) lanes. `CNT_L` is the count and `CNT_H` holds the control bits. ARM9 also has four 32-bit `DMA0FILL-DMA3FILL` words at `0x040000E0-0x040000EF`; ARM7 accesses to those addresses are rejected.
- `CNT` layout: bits 0-20 count on ARM9 (0 = `0x200000`), 14 bits on ARM7 DMA0-2 (0 = `0x4000`), 16 bits on ARM7 DMA3 (0 = `0x10000`); bits 21-22 destination control (inc, dec, fixed, inc/reload); bits 23-24 source control (inc, dec, fixed, mode 3); bit 25 repeat; bit 26 32-bit unit (0 = 16-bit); bit 30 IRQ on each completed pass; bit 31 enable. ARM9 bits 27-29 select the trigger (0 immediate, 1 VBlank, 2 HBlank, 3 display-start, 4 main-memory display, 5 DS cart, 6 GBA cart, 7 geometry FIFO). ARM7 bit 27 is unused and bits 28-29 select 0 immediate, 1 VBlank, 2 DS cart, 3 wireless (DMA0/2) or GBA cart (DMA1/3). Unused control bits read zero and ignore writes.
- `SAD`, `DAD` and `CNT` always read back the programmed value (masked to the implemented address/count/control bits); transfers use internal pointers and a remaining counter. ARM9 addresses are masked to 28 bits. ARM7 inherits the GBA-style limits: DMA0 `SAD`/`DAD` 27 bits, DMA1/2 `SAD` 28 bits and `DAD` 27 bits, DMA3 both 28 bits. A 16-bit unit advances by 2 and a 32-bit unit by 4; address modes 0/3 increment during a pass, 1 decrements, and 2 stays fixed. Addresses are aligned down to the unit size for each bus access.
- A 0 -> 1 enable edge latches the internal source/destination pointers from `SAD`/`DAD` and marks the channel armed. Disabling a channel cancels a pending or active pass without raising an IRQ. On completion of a non-repeat pass the enable bit is cleared; with repeat set, enable stays set and the next trigger (or, for immediate repeat, the next 0 -> 1 enable edge) starts another pass. Repeat passes reload the count, reload `DAD` at pass start only for destination mode 3, and let the source pointer continue (source mode 3 is treated as increment/reload at pass start). The IRQ bit raises that CPU's `IF` bit `8 + channel` once per completed pass, including each repeat pass.
- Timing: an immediate channel waits two master cycles after the enable edge before its first unit. Each unit takes two master cycles per controller, and at most one unit per controller is performed per master tick. Higher-priority channels (lower index) pause lower channels for the whole of a pass. While any channel has a pending start or active pass the owning CPU is skipped by the scheduler; the two DMA controllers and both CPUs otherwise run independently.
- Transfers go through `SystemBus` under the initiating CPU's ownership, one read then one write per unit. MMIO/IPC side effects on DMA accesses therefore happen normally, and ownership rules apply. A rejected bus read supplies zero for the write, and a rejected write is ignored; the channel continues. DMA does not see ARM9 TCMs or caches because those sit inside the CPU, not on the bus. If a DMA write disables its own channel, the pass stops immediately.
- Display triggers: `Machine` derives them from the shared display counter described under Milestone 7: 355 dots per line at 6 master cycles per dot (2130 cycles/line), 192 visible lines plus 71 blank lines (263 lines, 560190 cycles/frame). Display-start fires at dot 0 of scanlines 2-193 inclusive (first edge at cycle 4260, stopped on line 194), HBlank at dot 256 of visible lines 0-191 (cycle 1536 within the line), and VBlank at the start of line 192. Triggers arm every matching enabled channel on that CPU. Milestone 9 adds the DS cartridge trigger: `Machine` polls each CPU's Game Card `dataReady(slot)` after ticking the controller and calls the existing `DmaController::trigger(Trigger::DsCartridge, cycle)` while data is ready, so repeat cartridge-DMA channels stream words one at a time under the existing priority/pass rules (no second DMA controller or scheduler). Other trigger modes (main-memory display, GBA cartridge, geometry FIFO, wireless) are decoded and stay armed idle because their devices are not modeled yet. Display DMA edges are unchanged by Milestone 7; the separate DISPSTAT HBlank flag/IRQ is at cycle 1606.
- Uncertainties and emulator choices: the two-cycle start delay and two-cycle unit cost are deterministic scheduling choices, not measured silicon timings; repeat with an immediate trigger runs one pass per enable 0 -> 1 edge (undocumented hardware behavior); source mode 3 is treated as increment/reload; and bus faults do not abort a DMA pass.

#### IPC

- `IPCSYNC` at `0x04000180` is a 16-bit register with a per-CPU view. Bits 0-3 read the other CPU's output nibble, bits 8-11 hold and read back this CPU's output nibble, bit 13 is a write-only strobe that raises `IF` bit 16 on the other CPU when that CPU's bit 14 enable is set, and bit 14 stores this CPU's enable for received sync IRQs. Reserved bits and bit 13 read zero.
- `IPCFIFOCNT` at `0x04000184` is a 16-bit per-CPU register; bit 0 send empty, bit 1 send full, bit 2 send-empty IRQ enable, bit 3 write-only flush of this CPU's send queue, bit 8 receive empty, bit 9 receive full, bit 10 receive-not-empty IRQ enable, bit 14 error (write 1 to clear), bit 15 FIFO enable. Reset reads `0x0101` (both FIFOs empty, FIFO disabled). Only bits 2, 10 and 15 are stored control bits.
- `IPCFIFOSEND` (`0x04000188`, 32-bit write-only) pushes one word into this CPU's 16-word send queue when its FIFO is enabled and not full; a disabled write is ignored without setting error, and a write to a full queue is dropped and sets the local error bit. `IPCFIFORECV` (`0x04100000`, 32-bit read-only) returns the oldest word from the peer's queue: when this CPU's FIFO is enabled it is popped and becomes the CPU's last-received word; when disabled it is returned without popping; when empty it sets the local error bit and returns the last popped word, or zero after reset or after the peer flushes its queue. Sending and receiving are mirror images: ARM9's send queue is ARM7's receive queue and vice versa.
- Writing bit 3 flushes only this CPU's own send queue and clears the peer's last-received latch to zero. It does not disturb received data.
- FIFO IRQs are edge-triggered on the per-CPU control condition: `IF` bit 17 is raised when `(bit 2 && send empty)` changes from false to true, and `IF` bit 18 when `(bit 10 && receive not empty)` changes from false to true. Conditions are re-evaluated after control writes, sends, and enabled pops. Acknowledging `IF` does not re-raise an unchanged condition; the condition must go false and true again. Sync and FIFO IRQs use the existing ARM9/ARM7 `IE`/`IF` masks (bits 16-18 are already implemented on both CPUs).
- Uncertainties and emulator choices: subword `IPCFIFOSEND` writes and `IPCFIFORECV` reads are intentionally rejected (hardware behavior is not documented consistently), matching Duet's strict-width policy; empty `IPCFIFORECV` returns the last popped word (zero after reset/flush); disabled `IPCFIFORECV` peeks without popping; and flush clears the peer's last-received latch. Both CPUs may access their own views in any scheduler order, with effects applied immediately.

#### Reset

`Machine::reset()` resets both DMA controllers (registers, FILL words, internal pointers, pending/active state, cycle counter) and the shared IPC block (sync outputs/enables, queues, control bits, error latches, last-received words, IRQ-edge conditions), along with the Milestone 7 display controller and `VRAMCNT` mappings, the Milestone 8 sound unit (`SOUNDCNT` 0, `SOUNDBIAS` `0x0200`, channels/FIFOs/timers/mixer phase cleared), and the Milestone 9 Game Card controller (private register banks, `EXMEMCNT` `0x6000`, protocol/encryption/FIFO/transfer/SPI state cleared; mounted cartridge and loaded key table retained, cartridge and backup reset). Attachments between components, including the frame sink and audio sink, survive reset.

### Graphics foundations (Milestone 7)

`duet::video` is a platform-neutral static library containing `VideoMemory`, `DisplayController`, `Renderer`, and the `FrameBuffer`/`FrameSink` interface. It depends only on `duet_cpu` (for `CpuModel`) and includes no Android, JNI, UI, or system-layer headers. The full register, mapping, and rendering detail lives in [docs/graphics.md](graphics.md); this section summarizes how the layer fits the machine.

#### Video memory, palettes, and OAM

- `VideoMemory` owns the nine VRAM banks A-I (656 KiB total), the standard palette RAM (2 KiB: Engine A BG/OBJ and Engine B BG/OBJ, mirrored every 2 KiB across `0x05000000-0x05FFFFFF`), and OAM (2 KiB: Engine A and Engine B, mirrored every 2 KiB across `0x07000000-0x07FFFFFF`). Bank sizes, `VRAMCNT` addresses, and implemented masks follow GBATEK/melonDS; `0x04000247` stays `WRAMCNT` in `MemoryBus`. ARM7 has a read-only `VRAMSTAT` at `0x04000240`.
- `VRAMCNT` controls are ARM9-only 8-bit registers holding enable (bit 7), mode (bits 0-2), and `OFS` (bits 3-4); reads return the last masked written value (an emulator convention). Banks map into the Engine A BG (512 KiB), Engine B BG (128 KiB), Engine A OBJ (256 KiB), and Engine B OBJ (128 KiB) windows, the LCDC fixed view (`0x06800000-0x068A3FFF`), and the ARM7 C/D work-RAM window (`0x06000000-0x0603FFFF`). Disabled banks, unmodeled modes, and prohibited `OFS` encodings stay unmapped. Overlapping mappings use deterministic OR-on-read/broadcast-on-write semantics.
- ARM9 reads accept 8/16/32 bits; ARM9 writes to video memory require 16/32 bits, and 8-bit writes are accepted and ignored. Palette RAM is ARM9-only. ARM7 accesses are 8/16/32-bit through its C/D work-RAM window.
- `readBgByte`/`readObjByte`, `bgPaletteColor`/`objPaletteColor`, and `oamHalfword` are the renderer-facing accessors; mapping is separate from rendering.
- `VideoMemory::reset()` clears `VRAMCNT` only. Bank, palette, and OAM contents persist across remaps and resets (all start zeroed as a deterministic choice).

#### Display controller and timing

- `DisplayController` owns DISPCNT (Engine A `0x04000000`, Engine B `0x04001000`, ARM9-only 32-bit and 16-bit halfword access), BGxCNT, BGxHOFS/BGxVOFS, the per-CPU 16-bit DISPSTAT views, and the shared 16-bit VCOUNT. It uses the same M6 display geometry: 355 dots x 6 master cycles per line (2130 cycles), 192 visible lines plus 71 blank lines (263 lines, 560190 cycles per frame).
- At cycle 0 of each line `lineStart()` updates VCOUNT, the VBlank flag (lines 192-261), and the VCount-match flag; at cycle 1606 `hblankStart()` sets the HBlank flag (which stays set to the end of the line). DISPSTAT writable bits are `0xFFB8`; bits 0-2 are read-only status. VBlank/HBlank/VCount IRQs raise each CPU's `IF` bits 0/1/2 on flag 0 -> 1 edges only when that CPU's enable bit is set. VCOUNT writes are accepted only when current and written lines are both in 202..212 (link-sync window) and take effect at the next line start.
- The controller depends only on `duet_cpu`. `attachIrqSinks()` supplies non-owning callbacks; `Machine` wires them to the CPUs' `InterruptController::raise`. M6 DMA trigger edges are unchanged and independent: display-start on lines 2-193 at cycle 0, HBlank on visible lines at cycle 1536, VBlank at line 192 cycle 0.
- `Machine` services display timing before DMA and the CPU slots each tick. At line 192 cycle 0, after the M6 DMA triggers and `lineStart()`, it renders a completed frame and synchronously calls the attached `FrameSink`.

#### Renderer

- `Renderer::render` is a stateless Engine A software renderer writing an opaque 256x192 `0xAARRGGBB` frame. Mode 1 (normal graphics display) is rendered; forced blank, display off, and display modes 2/3 yield opaque white. BGR555 converts by replicating each 5-bit channel's high bits into the low three bits.
- Supported: BG0-BG3 text layers per BG mode (mode 0: BG0-3; mode 1: BG0-2; mode 2: BG0-1; mode 3: BG0-2; modes 4/5: BG0-1; modes 6/7: none; BG0 skipped when DISPCNT bit 3 selects 3D), 4bpp/8bpp tiles, all four map sizes, H/V flip, palette banks, 9-bit scroll, and DISPCNT/BGxCNT character/screen base selection. Normal non-affine 4bpp/8bpp tiled OBJs support all documented shapes/sizes, H/V flip, 1D/2D mapping including the 1D boundary bit, signed 9-bit X, 8-bit Y wrap, palette banks, and index-0 transparency. Composition paints priorities 3 down to 0, BG3 down to BG0, OBJ after BG at equal priority with OBJ index 127 down to 0; backdrop is Engine A BG palette entry 0.
- Deferred: Engine B rendering, affine/extended-affine/bitmap backgrounds, BG modes 6/7, 3D, affine/bitmap/semi-transparent/OBJ-window sprites, mosaic, extended palettes, blending/master brightness, windows, display capture, VRAM/main-memory display, per-scanline rasterization, audio-reactive effects, and game-card/firmware boot. No full DS graphics compatibility is claimed.

#### Frame delivery and Android adapter

- `Machine` owns one reusable `FrameBuffer` (heap-backed 256x192 words). `FrameSink::onFrame(const FrameBuffer&)` is called synchronously during `stepMasterCycle()`; a sink must finish before returning and must not retain the reference. The sink survives reset and can be attached/detached at any time.
- `native/src/jni.cpp` is the only Android-specific code. `nativeCreateFrameSession` returns an `AndroidFrameSession` that owns a `Machine` and registers itself as the sink; `nativePresentFrame` validates a 256x192 `ARGB_8888` Bitmap, locks its pixels, runs exactly one frame (560190 master cycles), and copies the completed frame once into the locked Bitmap while swapping red and blue bytes for Android's RGBA byte order. No intermediate buffer or per-frame allocation is used, and `nativeDestroyFrameSession` unregisters and frees the session.
- `MainActivity` creates the Bitmap, presents one frame on startup into an `ImageView`, and destroys the session in `onDestroy`. Presentation is outside the core. With no BIOS/firmware or game loader the delivered power-on frame is white.

#### Uncertainties and emulator choices (Milestone 7)

- Overlapping VRAM bank mappings use OR-on-read and broadcast-on-write because real hardware overlap is not documented consistently; overlapping mappings are discouraged.
- `VRAMCNT` reads return the last written masked value (GBATEK documents write-only; melonDS behaves similarly). `VideoMemory` backing stores start zeroed, and bank/palette/OAM contents survive remap and reset.
- ARM9 8-bit writes to video memory are accepted and ignored rather than rejected. Prohibited modes and `OFS` encodings leave banks unmapped.
- DISPSTAT HBlank is modeled from cycle 1606 of every line (flag and IRQ), while the M6 DMA HBlank trigger remains at cycle 1536 of visible lines. Display-start DMA triggers remain on lines 2-193. Frame render/delivery occurs at line 192 cycle 0 after the DMA triggers and line-start update, so mid-frame register changes are not rasterized.
- The renderer samples display registers, VRAM, palettes, and OAM once at frame render time and implements only the subset listed above; unsupported sprite types and display modes are skipped or produce white. This is a correctness-first reference renderer, not a complete or timing-accurate PPU.

### Sound hardware (Milestone 8)

`duet::audio` is a platform-neutral static library containing `SoundUnit` and the `AudioSink`/`StereoFrame` interface. It has no Android, JNI, OS, or system-layer dependencies. The full register map, timing rules, mixer policy, Android adapter, and known limitations live in [docs/audio.md](audio.md); this section summarizes how the layer fits the machine.

- **Terminology:** native DS mode has no GBA Direct Sound A/B registers, no `FIFO_A`/`FIFO_B` ports, and no DMA1/DMA2 FIFO mode (those are GBA-mode-only). Direct-from-memory playback is the 16 DS sound channels at `0x04000400-0x040004FF`, each with its own timer and 32-byte FIFO refilled in 16-byte bursts by an internal sound-DMA engine. That engine reads through an ARM7 memory callback wired to the existing `SystemBus`; it is not the general-purpose DMA controller and adds no second scheduler.
- **Registers:** ARM7-only channel banks (`CNT` read/write mask `0xFF7F837F` with bit 31 as live busy; write-only `SAD`/`TMR`/`PNT`/`LEN`), ARM7-only `SOUNDCNT` (`0x04000500`, mask `0xBF7F`) and `SOUNDBIAS` (`0x04000504`, mask `0x03FF`, reset `0x0200`), with documented 8/16/32-bit access paths. Capture registers `0x04000508-0x0400051F` are deliberately unregistered and rejected.
- **Channels:** timer period `65536 - TMR` sound clocks (half the master clock, 16,756,991 Hz), start on the 0 -> 1 edge with lazy start on the next sound clock, three dummy periods for PCM/ADPCM (ADPCM then consumes its header and first emits a nibble on the 11th channel-timer tick) and one for PSG/noise, PCM8/PCM16/IMA-ADPCM decoding, PSG square duty tables on channels 8-13, 15-bit LFSR noise on channels 14-15, format 3 on channels 0-7 silent, and a 16-byte minimum region for PCM/ADPCM. Repeat bit 0 loops; repeat field 2 is one-shot with busy clearing at the start of the last sample period; fields 0 and 3 are documented implementation-defined choices; the hold bit (bit 15) is stored but not modelled.
- **FIFO:** 32 bytes per channel with two 16-byte prefetch bursts at start and refill to above 16 bytes after each atomic read; reads below `0x00004000` and rejected bus reads yield zero; short reads return zero and increment the underrun counter.
- **Mixer and output:** GBATEK fixed-point pipeline: per-channel divider shift and volume, pan, channel 1/3 mixer mutes, left/right source selection (mix or direct channel 1/3), master volume, `SOUNDBIAS` add, 10-bit clip, and centred signed PCM16 output `(code - 0x200) * 64`. Master enable bit 15 gates stepping/mixing; bias/clip still run.
- **Timing and delivery:** `Machine::stepMasterCycle()` advances `SoundUnit` first each master cycle; channel timers step every second master cycle and the mixer emits one stereo frame every 1024 master cycles (32,728.498 Hz effective; 547 or 548 frames per 560,190-cycle display frame, with 547 in the first frame after reset and the 182-cycle remainder carried). `AudioSink::onAudioFrame()` is called synchronously with no allocation or blocking; split `runMasterCycles()` chunks produce identical output.
- **Android adapter:** `AndroidFrameSession` also implements `AudioSink`, pushing frames into a fixed 16,384-frame lock-free SPSC ring (newest frame dropped when full); `nativeReadAudio` drains interleaved L/R samples for a dedicated `AudioTrack` thread in `MainActivity`, which uses 32,728 Hz and retries once at 32,768 Hz if the rate or track start is rejected. `nativeReadAudio` and `nativeDestroyFrameSession` are serialised by a mutex; the activity stops/flushes the track, joins the reader thread, releases the track, and only then destroys the native session.
- **Deferred / uncertainties:** sound capture units, microphone, GBA-mode Direct Sound, analogue filtering, host resampling, ADPCM loop-wrap nibble alignment (follows melonDS and skips the low nibble on wrap), repeat fields 0/3 semantics, 22-bit `LEN` mask versus melonDS's 21-bit mask, `BOOST`/bit 14 ignored on write and read as zero (mask `0xBF7F`), the hold bit 15 stored with no effect, noise divider not scaling the LFSR clock, the 1024-cycle output grid versus nominal 32,768 Hz, and the one-shot busy-clear point. No full DS audio compatibility is claimed.

### Game Card hardware (Milestone 9)

`duet::cart` is a platform-neutral static library containing the cartridge/ROM abstraction and `GameCardController`; it has no Android, JNI, OS, or system-layer dependencies. The full register map, command protocols, timing rules, save-memory plan, and accuracy limitations live in [docs/game-card.md](game-card.md); this section summarizes how the layer fits the machine.

- **Abstraction:** `Cartridge` is the storage-side interface (`size()`, bounds-safe `readByte()` returning `0xFF` outside the image, `chipId()` from header offset `0x60`, `reset()`, optional `backupMemory()`); `RomImage` is a non-owning view over caller-supplied bytes and copies no ROM data. Hardware state (registers, ownership, encryption keys/state, timing, FIFO, SPI transport) stays in `GameCardController`. No ROMs, BIOS images, or key tables are bundled.
- **Registers:** private per-CPU 16-bit `AUXSPICNT` (mask `0xE043`, live SPI busy bit 7) and 8-bit `AUXSPIDATA` (`0x040001A0`/`A2`), 32-bit `ROMCTRL` (`0x040001A4`, stored mask `0x7F7F7FFF`, live FIFO-nonempty bit 23 and busy/start bit 31), eight 8-bit write-only command bytes (`0x040001A8-0x040001AF`), KEY2 seed registers (`0x040001B0-0x040001BB`), shared 16-bit `EXMEMCNT` (`0x04000204`, reset `0x6000`, ARM9 writes `(value & 0x88FF) | 0x6000`, ARM7 local bits 0-6 only, bit 11 selects card owner), and the 32-bit Game Card data port (`0x04100010`, two-word FIFO pop; `0xFFFFFFFF` when inactive/empty/not owned). `SystemBus` accepts only the native widths above.
- **Protocol:** unencrypted `9F` (HIGH-Z), `00` (header-region read mirrored within `0xFFF`), `90` (repeated chip ID), and `3C` (enter KEY1) are implemented, as are documented KEY1 `1x`/`2x`/`4x`/`6x`/`Ax` and KEY2 `B7`/`B8` plus stuck behavior when a user-supplied `0x1048`-byte NDS ARM7 BIOS key table is loaded. Without a key table, encrypted command attempts deterministically return the dummy/zero or encrypted-zero streams and never fabricated ROM data. DSi `3D`, 3DS `3E`/`A0`, debug/unknown opcodes, KEY1 invalid commands, and WR=1 write transfers have deterministic documented no-data/zero/HIGH-Z behavior and state rules; see [docs/game-card.md](game-card.md).
- **Timing and FIFO:** deterministic master-cycle model with 5 or 8 cycles per byte clock (ROMCTRL bit 27), command delay `8 + gap1 + (length != 0 ? gap2 : 0)` byte clocks, first word at `start + byteClock * (cmdDelay + 4)`, per-`0x200` gap2 delays, lengths `0`, 4, and `0x100 << N`, two-word FIFO with stall and catch-up from scheduled due times, completion on the final FIFO read (or at `cmdDelay` for zero-length/WR=1), and IRQ 19 only for the owning CPU when its `AUXSPICNT` bit 14 is set. Mount/unmount raises IRQ 20 on both CPUs.
- **SPI transport and save memory:** `AUXSPIDATA` transfers take `64 << baud` master cycles; CS hold (bit 6) keeps the optional `BackupMemory` chip selected across bytes, and slot disable/mode leave/ownership change/reset/mount/unmount cancels and deselects. Concrete EEPROM/FRAM/FLASH chips and persistence are deferred; the `BackupMemory` transport boundary and follow-up plan are documented in [docs/game-card.md](game-card.md). No save data is fabricated.
- **Machine integration:** `Machine` owns the controller, ticks it once per master cycle after audio/timers and before display/DMA, wires the IRQ 19/20 callbacks to each CPU's `InterruptController` (`IF` bits 19/20), and polls `dataReady(slot)` to call the existing `DmaController::trigger(Trigger::DsCartridge, cycle)`. `Machine::reset()` clears controller state while retaining the mounted cartridge and key table, and resets the cartridge and backup. Ownership changes cancel active transfers/SPI without raising IRQ 19.
- **Deferred / uncertainties:** key table is assumed to be the raw `0x1048`-byte BIOS table (controller applies the level-2 gamecode schedule init); `00` header mirroring and the `B7` address-below-`0x8000` mapping rule are emulator-defined; ROMCTRL bit 28 (1T-ROM/gap-clock repeated-command behavior) is stored but unmodeled; IRQ 19 targets only the owning CPU (policy); ownership-change cancellation is policy; bit 31 acts as a request-level start; KEY2 bit 13 output semantics follow Duet's recorded decision (set exposes plaintext, clear exposes the encrypted stream) despite GBATEK's naming; timing is deterministic, not a cycle-accurate card-bus electrical model; no firmware boot, frontend loader, save chip, DSi/3DS command, or write transfer. See [docs/game-card.md](game-card.md) for the full list.

### Firmware and boot sequence (Milestone 10)

`duet::firmware` is a platform-neutral static library holding the user-supplied 256 KiB DS firmware image and its SPI flash device; `duet::system` adds the ARM7 SPI host and `BootController`. The full validation rules, SPI command/register behavior, boot state, diagnostics, and limitations live in [docs/boot.md](boot.md); this section summarizes how the layer fits the machine.

- **Firmware:** `Firmware::validateImage()` and `load()` accept only complete 256 KiB images with a valid `"MAC"`/`"XBOO"` identifier, original-DS console byte, chip-size code 2, in-range boot-part addresses, user-settings offset `0x3FE00`, matching Wi-Fi CRC (seed 0 over the length field plus data), and at least one valid user-settings area (version 5, counter <= `0x7F`, CRC seed `0xFFFF` over `0x70` bytes). A failed load records `validationError()` and keeps the previous image. Newest-area selection uses the GBATEK rule `count1 == ((count0 + 1) & 0x7F)`. No firmware, BIOS, ROM, or key files are bundled, and no host file I/O is in the core.
- **SPI flash:** WREN/WRDI/RDID (`20 40 12`)/RDSR/READ/FAST READ/PP/PW/page erase/sector erase/deep power-down/release with page-contained wrap, commit on `/CS` release with WEL, ignored extra program bytes, and `0xFF` for unknown/absent commands. `resetFlashDevice()` clears protocol state but keeps flash contents.
- **SPI host:** ARM7-only `SPICNT` (`0x040001C0`, stored mask `0xCF03`, live busy bit 7) and `SPIDATA` (`0x040001C2`); `64 << baud` master-cycle byte time; busy/held-CS/device rules; absent devices and missing firmware return `0xFF`; completion raises ARM7 IRQ bit 23 when enabled. `Machine` attaches its firmware, wires IRQ 23, and ticks the host on the shared master clock.
- **POSTFLG and BIOSPROT:** POSTFLG (`0x04000300`) is per-CPU 8-bit, bit 0 set-only, ARM9 bit 1 read/write, ARM7 writable only while executing below `0x4000`; BIOSPROT (`0x04000308`) is ARM7-only, locks on the first nonzero write to `value & ~1`, and `MemoryBus` enforces its executing-PC read rules.
- **Boot paths:** `Machine::bootFirmware()` validates firmware, both BIOS images, and any mounted cartridge, then resets, attaches the flash, and leaves CPUs at reset vectors (ARM9 `0xFFFF0000`, ARM7 `0x00000000`). `Machine::bootDirect()` validates firmware and a cartridge header (header CRC at `0x15E`, offsets >= `0x200`, ranges in main RAM / ARM7 WRAM, entries in loaded range), resets, applies the documented direct-boot RAM (`0x027FFE00` header, `0x027FF8xx`/`0x027FFCxx` parameter blocks, newest user settings at `0x027FFC80`, raw ARM9/ARM7 binaries), CP15 (`c1 = 0x00052078`, c2/c3/c5/c6/c9), and register state (BIOSPROT `0x1204`, POSTFLG 1, WRAMCNT 3, EXMEMCNT/AUXSPICNT setup), then starts both CPUs at the cartridge entries with the documented stack pointers.
- **Diagnostics:** `boot().mode()`, `stage()`, `error()`, `firmwareError()`, and `succeeded()` plus stable lowercase name functions. Validation failures never reset or modify the running machine. `Machine::reset()` clears POSTFLG/diagnostics while retaining the firmware image and mounted cartridge.
- **Deferred / limitations:** only the original DS 256 KiB firmware layout is accepted; Powerman/Touchscreen/RTC/Wi-Fi hardware stays absent; firmware-menu and cartridge-menu behavior is not emulated; direct boot copies raw cartridge binaries without KEY1 secure-area decryption; `BiosInvalid` exists as a diagnostic enum value but invalid BIOS uploads are rejected at upload time (`MemoryBus::load*Bios()` returns `false`). Synthetic fixtures demonstrate plumbing and documented state, not commercial-game compatibility. See [docs/boot.md](boot.md).

### Deliberate boundaries

- `Cpu` selects ARM7TDMI or ARM946E-S behavior through `CpuModel`. Model differences implemented so far: `BLX`, `CLZ`, the Q flag, `LDR PC`/`LDM`/`POP {PC}` interworking, ARM7TDMI multiply-overlap refusals, `MSR` writable-Q and unallocated-bit masks, CP15 presence (ARM9 only; ARM7 CP15 encodings are Undefined Instructions), TCMs and caches (ARM9 only), and the reset vector.
- Unsupported encodings return `StepResult::Unimplemented` without mutating state or advancing the PC (after the reads, for the post-read interworking checks listed under "Multi-word faults"). Architecturally UNDEFINED encodings take the Undefined Instruction exception instead. Multi-word load faults are atomic; multi-word store faults keep earlier writes as described above.
- Known hardware uncertainties intentionally left open in this milestone: the exact ARM9 BIOS window decode (32 KiB per GBATEK versus the 4 KiB image mirrored here over 64 KiB), whether `c6` writes with `opcode_2 = 1` exist on real silicon (refused here), the `c15,c8,2` wait-for-interrupt alias (accepted as a no-op for compatibility with BIOS code), `c1` bit 7 endianness (stored only; the emulator is little-endian) and the `U`/`XP` control bits (not modeled), the relative priority when an abort and an interrupt is recognized in the same cycle (Duet lets the abort win), ARM7TDMI abort base-register writeback (Duet rolls back on both models), whether `M` is required alongside `C`/`I` for cacheability (Duet requires it), the `RR` bit (no effect), write-miss allocation (none), ITCM load-mode read fallback to a covering and non-load-mode DTCM, DTCM never serving fetches, and acceptance of a 4 GiB TCM at base 0.
- Deferred to later milestones: `SWP`/`SWPB`, saturation/DSP/media instructions, coprocessors other than CP15, cycle-accurate timing, the remaining MMIO peripherals (Powerman/Touchscreen/RTC/Wi-Fi, wireless events, sound capture/microphone, concrete save-memory chips and persistence, and the DMA trigger sources that depend on them), DSi/3DS firmware/cartridge support and cartridge write transfers, KEY1 secure-area decryption for direct boot, firmware/cartridge menus, 3D, and the deferred 2D graphics features listed under Milestone 7. They will be added behind these interfaces rather than inside the instruction decoders.

### Deliberate choices and uncertainties (Milestone 6)

- DMA timing is a deterministic scheduling model (two master cycles start delay, two cycles per unit, one unit per controller per tick, CPU slots skipped while its DMA is busy), not a silicon-accurate stall model. A higher-priority channel pauses lower channels for the whole pass rather than only per unit.
- Immediate repeat channels perform one pass per 0 -> 1 enable edge; timed repeat channels re-arm on each trigger. Source address mode 3 is treated as increment/reload at pass start. Register reads return the programmed SAD/DAD/CNT; the running internal pointers and remaining count are not readable.
- Unsupported DMA triggers (main-memory display, DS/GBA cartridge, geometry FIFO, wireless) decode and leave the channel armed but idle. Bus faults during a DMA transfer read zero / ignore the write and do not abort the pass. DMA accesses go through `SystemBus`, so MMIO and IPC side effects and CPU ownership apply; TCMs and caches are invisible to DMA.
- The display counter (355 dots x 6 cycles, 256 visible dots, 192 of 263 visible lines; display-start on scanlines 2-193 inclusive) drives both the M6 DMA triggers and the M7 DisplayController/frame render point. The DMA edge cycles are preserved; see Milestone 7 for the added DISPSTAT/VCOUNT timing and rendering.
- IPC strict-width policy: `IPCFIFOSEND` accepts only 32-bit writes and `IPCFIFORECV` only 32-bit reads; `IPCSYNC` and `IPCFIFOCNT` accept only 16-bit accesses. Empty `IPCFIFORECV` returns the last popped word (zero after reset or a peer flush); disabled `IPCFIFORECV` peeks without popping; flush clears only that CPU's send queue and the peer's last-received latch. FIFO IRQs are edge-triggered on the documented condition terms and are evaluated after control writes, sends, and enabled pops.
