# Graphics foundations (Milestones 7 and 11)

This document describes the platform-neutral graphics layer added by Milestone 7 and completed for 2D by Milestone 11: banked VRAM, standard and extended palettes, OAM, display registers and timing, the software renderer for both display engines, and the Android frame-delivery adapter. It remains a focused software reference, not a claim of Nintendo DS graphics compatibility.

## Boundaries and libraries

- `duet_video` is a static library built from `display.cpp`, `renderer.cpp`, and `video_memory.cpp`. It depends only on `duet_cpu` for the `CpuModel` enum; it does not include Android, JNI, UI, or system-layer headers.
- `VideoMemory` owns the VRAM banks, palette RAM (standard and extended), and OAM, and translates CPU/video-engine offsets to them. It does not render.
- `DisplayController` owns DISPCNT, BGxCNT, BGxHOFS/BGxVOFS, BG2/BG3 affine parameters and reference points, window registers, MOSAIC, BLDCNT/BLDALPHA/BLDY, and MASTER_BRIGHT for both engines, plus the per-CPU DISPSTAT views and shared VCOUNT. It reports IRQ edges through non-owning callbacks so it does not depend on the interrupt controller.
- `Renderer` samples `VideoMemory` and `DisplayController` and writes a complete 256x192 `FrameBuffer` for one engine at a time. It is stateless and does not modify video memory or display registers.
- `Machine` (in `duet_system`) drives `DisplayController` from the master clock, renders both engines at the start of VBlank into persistent per-engine frame buffers, and calls an optional `FrameSink` with the primary Engine A frame.
- `native/src/jni.cpp` is the only Android-specific adapter. It owns a `Machine`, receives completed frames as a `FrameSink`, and copies them into an Android `ARGB_8888` Bitmap. The core knows nothing about Android.

## VRAM, palettes, and OAM

### Banks and controls

VRAM consists of nine independently controlled banks totaling 656 KiB. The ARM9-only 8-bit `VRAMCNT` registers select enable (bit 7), mode (bits 0-2), and offset (bits 3-4). Reads return the last masked value written (an emulator convention; GBATEK documents the registers as write-only).

| Bank | Size | `VRAMCNT` | Implemented mask |
|---|---:|---|---|
| A | 128 KiB | `0x04000240` | `0x9B` |
| B | 128 KiB | `0x04000241` | `0x9B` |
| C | 128 KiB | `0x04000242` | `0x9F` |
| D | 128 KiB | `0x04000243` | `0x9F` |
| E | 64 KiB | `0x04000244` | `0x87` |
| F | 16 KiB | `0x04000245` | `0x9F` |
| G | 16 KiB | `0x04000246` | `0x9F` |
| H | 32 KiB | `0x04000248` | `0x83` |
| I | 16 KiB | `0x04000249` | `0x83` |

`0x04000247` is `WRAMCNT`, not a VRAM bank control. ARM7 has an 8-bit read-only `VRAMSTAT` at `0x04000240`: bit 0 is set when bank C is enabled in mode 2 and bit 1 when bank D is enabled in mode 2; ARM7 writes are accepted and ignored.

Bank placement follows the GBATEK/melonDS slot layout in 16 KiB data slots and 8 KiB extended-palette slots:

- A/B: mode 1 maps 128 KiB into Engine A BG slots 0-7 (each 128 KiB bank covers a 128 KiB block selected by `OFS`); mode 2 maps 128 KiB into Engine A OBJ slots 0-7 when `OFS` bit 1 is clear (bit 0 selects the lower or upper half). Mode 0 is the LCDC fixed view and mode 3 is texture data (not mapped for the CPU or 2D renderer).
- C/D: mode 1 maps 128 KiB into Engine A BG slots 0-7; mode 2 is ARM7 work RAM (below); mode 4 maps C into all Engine B BG slots and D into all Engine B OBJ slots.
- E: mode 1 maps 64 KiB into Engine A BG slots 0-3; mode 2 maps 64 KiB into Engine A OBJ slots 0-3; mode 4 maps four 8 KiB Engine A BG extended-palette slots.
- F/G: mode 1 or 2 places the 16 KiB bank in the two 16 KiB slots of the Engine A BG or OBJ window selected by `OFS` (slot base `(OFS & 1) + ((OFS & 2) << 1)`, plus two slots); mode 4 fills an Engine A BG extended-palette slot pair (slots 0/1 or 2/3 selected by `OFS` bit 0); mode 5 fills Engine A OBJ extended-palette slot 0.
- H: mode 1 maps its two 16 KiB halves into Engine B BG slots 0/1 and 4/5 (a 32 KiB block at offset 0 and 64 KiB); mode 2 maps four 8 KiB Engine B BG extended-palette slots.
- I: mode 1 maps the 16 KiB bank into Engine B BG slots 2/3/6/7; mode 2 mirrors it across all Engine B OBJ slots; mode 3 fills Engine B OBJ extended-palette slot 0.

Any other mode, or a prohibited `OFS` encoding, leaves that bank unmapped. Disabled banks are unmapped. Two banks mapped to the same slot use a deterministic emulator convention: reads are the bitwise OR of all mapped banks and writes are broadcast to all of them. Real hardware behavior for overlap is not guaranteed. To use Engine A BG and Engine A OBJ at the same time, map two different banks (for example bank A mode 1 and bank B mode 2).

### CPU windows

All addresses below are byte addresses. ARM9 reads accept 8, 16, and 32 bits; ARM9 writes to video memory must be 16 or 32 bits, and 8-bit writes are accepted and ignored. Palette RAM is ARM9-only.

| Window | ARM9 address range | Notes |
|---|---|---|
| Standard palettes | `0x05000000-0x05FFFFFF` | 2 KiB mirrored every 2 KiB: A BG `0x000-0x1FF`, A OBJ `0x200-0x3FF`, B BG `0x400-0x5FF`, B OBJ `0x600-0x7FF`. |
| Engine A BG VRAM | `0x06000000-0x061FFFFF` | 512 KiB, mirrored every 512 KiB. |
| Engine B BG VRAM | `0x06200000-0x063FFFFF` | 128 KiB, mirrored every 128 KiB. |
| Engine A OBJ VRAM | `0x06400000-0x065FFFFF` | 256 KiB, mirrored every 256 KiB. |
| Engine B OBJ VRAM | `0x06600000-0x067FFFFF` | 128 KiB, mirrored every 128 KiB. |
| LCDC/plain view | `0x06800000-0x068A3FFF` | Banks at fixed offsets; only enabled mode-0 banks are readable/writable and holes read zero/ignore writes. The window above `0x068A3FFF` reads zero/ignores writes. |
| OAM | `0x07000000-0x07FFFFFF` | 2 KiB mirrored every 2 KiB: A OAM `0x000-0x3FF`, B OAM `0x400-0x7FF`. |

ARM7 sees only banks C and D when enabled in mode 2, at `0x06000000 + OFS.0 * 128 KiB` inside the `0x06000000-0x0603FFFF` window. Unmapped areas of that window read zero and ignore writes. Unlike other VRAM writes, ARM7 work-RAM writes accept 8-bit accesses.

`VideoMemory::readBgByte`/`readObjByte` expose logical Engine A/B BG and OBJ byte spaces to the renderer. `bgPaletteColor`/`objPaletteColor` return raw BGR555 standard palette entries; `extBgPaletteColor(engine, slot, index)` and `extObjPaletteColor(engine, index)` read the per-engine extended palettes with the same OR-overlap rule. While an extended-palette bank is mapped, reads through its CPU address window return zero (the related CPU window behaves as unreadable). `oamHalfword` exposes raw Engine A/B OAM halfwords.

Bank contents, palettes (including extended palettes), and OAM persist across remaps and across `Machine::reset()`/`VideoMemory::reset()`, which clear VRAMCNT mappings only. All backing stores start zeroed as a deterministic emulator choice.

## Display registers and timing

The ARM9 has a DISPCNT at `0x04000000` (Engine A) and `0x04001000` (Engine B), implemented for 32-bit and 16-bit accesses; 16-bit accesses at `+0` and `+2` read/write one halfword and preserve the other, and 8-bit accesses are rejected (as are ARM7 accesses). BGxCNT (`0x04000008`/B `0x04001008`, four 16-bit registers each), BGxHOFS/BGxVOFS (`0x04000010`/B `0x04001010`, two 16-bit registers per BG), and the per-CPU 16-bit DISPSTAT at `0x04000004` (accessible by both CPUs) are also implemented. VCOUNT at `0x04000006` is shared by both CPUs. Engine B DISPCNT masks to `0xC0B1FFF7`; offsets store all 16 bits and the renderer uses bits 0-8 as 9-bit offsets.

Adjacent 16-bit registers also accept naturally aligned 32-bit ARM9 accesses, decomposed into their low/high halves: BG0CNT/BG1CNT and BG2CNT/BG3CNT, each BG's HOFS/VOFS pair, affine PA/PB and PC/PD pairs, WIN0H/WIN1H, WIN0V/WIN1V, WININ/WINOUT, and BLDCNT/BLDALPHA. HeartGold's ARM9 uses a word store to Engine B `0x04001010` (BG2HOFS/BG2VOFS); rejecting wide pairs turned that store into a Data Abort.

`DISP3DCNT` at `0x04000060` is a 16-bit ARM9-only stub for the 3D display control register: control bits 0-11 and 14 are stored, status bits 12-13 always read zero and accept write-1-to-clear as a no-op, bit 15 is unused, and ARM7 or 32-bit accesses remain rejected. `POWCNT1` (`0x04000304`, ARM9) stores the graphics-power mask `0x820F`; `POWCNT2` at the same address on ARM7 stores the sound/Wi-Fi power mask `0x0003`. Both accept 16-bit and 32-bit accesses, with the upper half read as zero and ignored on writes.

GXSTAT at `0x04000600` (ARM9-only, 32-bit) has a minimal geometry-status stub so games can read status during startup: because no command FIFO, matrix stacks, or geometry engine are modeled, it always reports the FIFO as empty and less than half full (bits 25-26 set) with no busy or stack-pointer flags. Bits 30-31 store the FIFO IRQ mode; writing 1 to bit 15 is accepted as the stack-error acknowledge and clears the stored error flag. The `DISP3DCNT` and `GXSTAT` stubs described above store their control bits but do not enable any 3D output: GXFIFO, the geometry command ports, matrix stacks, and 3D rendering remain unimplemented.

Milestone 11 adds per-engine registers at Engine A offsets and the same offsets plus `0x1000` for Engine B:

| Register | Engine A | Width | Implemented bits / notes |
|---|---|---|---|
| BG2/BG3 affine parameters | `0x04000020-0x0400002C` (BG2), `0x04000030-0x0400003C` (BG3) | 16-bit PA/PB/PC/PD, 32-bit reference X/Y | Full 16-bit parameters; raw 32-bit reference points (internal 28-bit affine reference point is not modeled). |
| WIN0H/WIN1H/WIN0V/WIN1V | `0x04000040-0x04000046` | 16-bit | Full 16 bits. |
| WININ/WINOUT | `0x04000048` / `0x0400004A` | 16-bit | Mask `0x3F3F`. |
| MOSAIC | `0x0400004C` | 16-bit | Full 16 bits. |
| BLDCNT | `0x04000050` | 16-bit | Mask `0x3FFF`. |
| BLDALPHA | `0x04000052` | 16-bit | Mask `0x1F1F`. |
| BLDY | `0x04000054` | 16-bit | Mask `0x001F`. |
| MASTER_BRIGHT | `0x0400006C` | 16-bit | Mask `0xC01F`. |

All new registers are cleared by reset.

Timing uses the M6 display counter: 355 dots per line at 6 master cycles per dot = 2130 cycles/line, 192 visible lines plus 71 blank lines = 263 lines, 560190 cycles/frame.

- VCOUNT is the physical line 0..262, updated at cycle 0 of every line.
- VBlank flag (DISPSTAT bit 0) is set on lines 192-261 and clear on line 262 and lines 0-191.
- HBlank flag (DISPSTAT bit 1) is set from cycle 1606 of every line through the end of that line.
- VCount match flag (DISPSTAT bit 2) is set while that CPU's LYC equals VCOUNT, updated at line starts.
- Writable DISPSTAT bits are `0xFFB8`: IRQ enables (bits 3-5), LYC bit 8 (bit 7), and LYC bits 7-0 (bits 8-15).
- DISPSTAT bits 0-2 are read-only status. IRQ bits: VBlank = `IF` bit 0, HBlank = bit 1, VCount = bit 2, each raised on the corresponding flag's 0-to-1 edge only when that CPU's enable bit is set. Rewriting DISPSTAT while a flag stays set does not create another edge.
- Each CPU has an independent DISPSTAT IRQ-enable/LYC/status view; VCOUNT and the physical line are shared.
- VCOUNT writes are latched and applied at the next line start only when both the current and written lines are in 202..212 (the link-synchronization window); writes outside it are ignored.

`DisplayController` emits IRQ notifications through `attachIrqSinks()`. `Machine` supplies callbacks that raise the corresponding bits on each CPU's `InterruptController`; the video library itself never links against `duet_system`.

The M6 DMA display triggers are preserved unchanged and are independent of the DISPSTAT edges: display-start at cycle 0 of lines 2..193, HBlank at cycle 1536 (dot 256) of visible lines 0..191, and VBlank at cycle 0 of line 192. The display HBlank flag/IRQ is at cycle 1606.

At line 192, cycle 0, after DMA triggers and the line-start update, `Machine` renders one complete frame for Engine A into `frameBuffer()` and one for Engine B into `engineBFrameBuffer()`, then synchronously calls the registered `FrameSink` with the Engine A frame. Mid-frame register changes are not rasterized per scanline.

## Software renderer

`Renderer::renderEngine(vram, display, engine, out)` renders one engine independently; `Renderer::render(vram, display, out)` is the Engine A convenience entry point. Both write an opaque 256x192 frame in `FrameBuffer` and do not modify video memory or display state. Each engine uses its own DISPCNT, BG/OBJ layers, palettes, OAM, windows, mosaic, and colour-effect registers; only the physical VRAM contents and the bank mapping are shared. BGR555 colors convert to `0xAARRGGBB` by replicating each 5-bit channel's high bits into the low bits of its 8-bit value (for example 5-bit red `0x1F` becomes `0xFF`). Forced blank, display mode 0, and display modes 2/3 (VRAM display/main-memory display) produce an opaque white frame.

### Background layers

Layer kinds are chosen per engine from the BG mode and BG index: mode 0 BG0-3 text; mode 1 BG0-2 text and BG3 classic affine; mode 2 BG0-1 text and BG2/BG3 classic affine; mode 3 BG0-2 text and BG3 extended affine; mode 4 BG0-1 text, BG2 classic affine, and BG3 extended affine; mode 5 BG0-1 text and BG2/BG3 extended affine; mode 6 BG2 large bitmap; mode 7 BG0/BG1 text (reference behavior). BG0 is skipped when DISPCNT bit 3 selects the 3D engine.

- Text layers: 4bpp (16 colors, 16 palette banks) and 8bpp tiles; 16-bit map entries with 10-bit tile number, H/V flip, and 4-bit palette bank for 4bpp; map sizes 256x256, 512x256, 256x512, and 512x512 using 2 KiB map blocks; `BGxHOFS`/`BGxVOFS` 9-bit scrolling; character base from the 4-bit BGxCNT character-base field (bits 2-5, 0..15 x 16 KiB) plus DISPCNT bits 24-26, and screen base from BGxCNT bits 8-12 plus DISPCNT bits 27-29.
- Classic affine layers: 8-bit map at the screen base, 8bpp tiles (64 bytes), 256x256 texel space, 16-bit signed PA/PB/PC/PD applied to the reference point and incremented once per rendered line, bits 8-12/27-29 base selection, and overflow-to-transparent unless BGxCNT bit 13 enables wrapping.
- Extended affine layers: 16-bit map entries with 10-bit tile number, H/V flip, and 4-bit palette bank; tile data is 8bpp; reference point, transform, wrapping, and overflow handling as for classic affine layers.
- Bitmap layers: 256-color (palette index, index 0 transparent) or 15-bit direct color with the alpha flag (bit 15) selecting opaque pixels; screen base from BGxCNT bits 8-12, overflow/wrap per BGxCNT bit 13, and mode 6 BG2 uses the 512x1024 large-bitmap layout ignoring the screen-base field.
- Extended palettes: when DISPCNT bit 30 (BG) is set, the 16-color/256-color palette lookup uses the mapped extended BG palette slot selected by the BG's palette-bank/control bits instead of the standard BG palette. Extended palettes are per engine and use the same BGR555 conversion.

### Sprites

OBJ rendering uses the engine's OAM and OBJ palette/extended OBJ palette and supports normal, affine, double-size affine, bitmap, semi-transparent, and OBJ-window sprites. OBJ display off (DISPCNT bit 12 clear) skips all sprite processing, including OBJ-window sprites.

- Normal 4bpp/8bpp tiled sprites: all documented shapes/sizes, H/V flip, 2D mapping, and 1D mapping including the DISPCNT bits 20-21 boundary; 9-bit signed X; 8-bit Y with wrap at 256; palette banks; and index-0 transparency.
- Affine and double-size affine tiled sprites: rotation/scaling parameters from the four halfwords at OAM byte offsets `group*32 + {6,14,22,30}` (PA/PB/PC/PD), 8bpp tile data, bounding-box and double-size centering rules, and transparent out-of-bounds pixels.
- Bitmap sprites: 2D, 1D, and bitmap-rect addressing controlled by DISPCNT bits 5/6/22, 15-bit direct color with the alpha flag, and the attr2 alpha nibble (nibble+1 over 16, semi-transparent only when the OBJ is marked semi-transparent/blended); a clear alpha flag or zero nibble disables the pixel/sprite as documented. Reserved combinations draw nothing.
- Semi-transparent tiled sprites (sprite mode bits 10-11 = 1) participate in alpha blending; OBJ-window sprites (mode 2) contribute only to the OBJ window mask and are never composited.

### Composition and effects

Composition samples all enabled layers per pixel, selects the top and second candidates by priority (BG priority from BGxCNT, OBJ priority from attr2, with the renderer's rank tie-break: lower OAM index in front at equal OBJ priority and OBJ in front of BG at equal priority), and applies effects before converting to ARGB:

- Windows: WIN0, WIN1, OBJ window, and outside masks from WININ/WINOUT and WIN0H/WIN1H/WIN0V/WIN1V. WIN0 overrides WIN1, which overrides the OBJ window overlay, which overrides the outside mask. Window coordinates support the hardware's wrapped range when start > end and treat start == end as empty. If DISPCNT has no window enable bit set, the full screen is treated as one region with all layers enabled and WINOUT is ignored. Window masks gate layers and the colour-effect enable bit.
- Alpha blending: BLDCNT target-1/target-2 selection and mode 1 blend the top and second candidates with BLDALPHA EVA/EVB (clamped to 16) using 5-bit channel math `min(31, (top * eva + second * evb + 8) >> 4)`. Blend happens only when target-1 matches the top layer, target-2 matches the second/backdrop layer, and the window effect bit allows it. Semi-transparent/bitmap OBJ blending uses the OBJ's alpha nibble against the second layer.
- Brightness increase/decrease: BLDCNT modes 2/3 apply BLDY (clamped to 16) in 5-bit space to target-1 layers using the documented rounding bias; master brightness (MASTER_BRIGHT mode 1 increase / mode 2 decrease) applies to the final composited pixel with its own factor and bias, after BG/OBJ effects.
- Mosaic: MOSAIC horizontal/vertical sizes affect text BG (when BGxCNT bit 6 is set), affine BG, and OBJ layers; vertical sampling uses the block start line and horizontal sampling is applied as a post-pass for OBJ. OBJ-window sprites skip mosaic.
- Backdrop: Engine palette entry 0 (BG palette index 0) is the backdrop for that engine.

### Deferred and accuracy limitations

- Both engines are rendered into their own core `FrameBuffer`s and staged by `EmulatorSession`; Android shows Engine A in the top `ImageView` and Engine B in the bottom `ImageView` (two separate views, not one combined surface).
- No 3D rendering, texture mapping, BG0 3D layer integration, display capture, or VRAM/main-memory display modes. These produce white/blank as described above or are skipped.
- Rendering is a frame snapshot at VBlank (line 192, cycle 0), not per-scanline rasterization: mid-frame register, palette, OAM, and VRAM changes do not affect earlier lines, and effects/raster splits are not cycle-accurate. Affine reference points are stored as raw written values rather than an internal accumulated reference register.
- Colour math is performed on 5-bit BGR555 channels with integer rounding; it is not a bit-exact hardware model. Mode 6 large-bitmap and mode 7 BG behavior follow this renderer's reference interpretation (mode 7 draws BG0/BG1 as text). Some obscure extended-palette/blending/priority corner cases remain implementation-defined.
- Tests use synthetic VRAM/palette/OAM fixtures and reference vectors only; passing them does not demonstrate commercial game compatibility or full DS graphics accuracy.
- Audio, game-card/firmware boot, and the other deferred machine features are outside this layer.

## Frame delivery and Android presentation

`Machine` owns two reusable `FrameBuffer` objects: `frameBuffer()` for Engine A and `engineBFrameBuffer()` for Engine B. `Renderer::renderEngine` writes directly into them at the VBlank render point with fixed per-scanline stack buffers and no renderer heap allocation per frame. Pixels are `uint32_t` `0xAARRGGBB` with alpha `0xFF`; on a little-endian host the bytes are B, G, R, A. `FrameSink::onFrame(const FrameBuffer&)` is called synchronously during `Machine::stepMasterCycle()` with the primary Engine A frame. A sink must finish consuming the frame before returning and must not retain the reference. The sink pointer is retained across `Machine::reset()`, and a sink can be attached or detached at any time; passing `nullptr` stops delivery. Determinism is preserved: repeated renders with unchanged state are bit-identical, and the existing display timing/scheduler is unchanged.

Milestone 12 replaces the one-frame adapter with `duet::system::EmulatorSession` (see [docs/execution.md](execution.md)) and a thin JNI adapter in `native/src/jni.cpp`:

- `EmulatorSession` registers itself as the `FrameSink` and `AudioSink` for its owned `Machine`. At the existing VBlank call it snapshots the primary Engine A frame (the argument) and `Machine::engineBFrameBuffer()` (Engine B) into two reusable 256x192 staging buffers under a frame mutex, sets `frameValid`, and increments `frameSequence()`. No per-frame allocation is used. `copyFrame(engine, dest, stridePixels, convertToAndroidRgba)` copies Engine A (`Renderer::kEngineA`) or Engine B (`Renderer::kEngineB`) row by row with optional red/blue swap for Android's RGBA byte order; `stop()`/`start()` invalidate staged frames.
- The JNI adapter exposes the session to `MainActivity`: `nativeFrameSequence(handle)` reports the latest snapshot counter, and `nativeCopyFrame(handle, engine, bitmap)` validates a 256x192 `ARGB_8888` Bitmap, locks its pixels with `AndroidBitmap_lockPixels`, copies the requested staged engine frame with R/B conversion (the single unavoidable copy from core output to Android bitmap format), and unlocks it. It never steps the machine; the session worker owns execution.
- `MainActivity` owns two reusable 256x192 bitmaps in two `FIT_CENTER` `ImageView`s: Engine A is the top screen and Engine B is the bottom touch screen. On `Choreographer` vsync it checks `nativeFrameSequence` and copies both engines only when a new frame has arrived. Presenting two screens this way is an Android UI choice; the core still renders each engine independently at VBlank with the existing timing and no combined surface.

## Tests

The M11 coverage lives in `native/tests/system_tests.cpp` as five focused test functions using synthetic fixtures: display register access/masks/reset and extended-palette mapping; background modes and affine/extended/bitmap transforms, wrapping, overflow, and mosaic; sprite affine/double-size/bitmap/semi-transparent/priority/OBJ-window cases; windows, blending, brightness, and independent Engine B effects; and machine-level dual-engine VBlank integration, reset, determinism, and scanline/frame-boundary coverage. Existing Milestone 7-11 tests and all other host suites (CPU, memory, CPU-memory, audio, cartridge, boot, and the Milestone 12 session suite) are kept as regressions. CI also runs the Android debug build. These tests are synthetic and do not claim game compatibility.
