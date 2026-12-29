# Graphics foundations (Milestone 7)

This document describes the platform-neutral graphics layer added by Milestone 7: banked VRAM, standard palettes, OAM, display registers and timing, the initial 2D software renderer, and the Android frame-delivery adapter. It is a foundation, not a claim of Nintendo DS graphics compatibility.

## Boundaries and libraries

- `duet_video` is a static library built from `display.cpp`, `renderer.cpp`, and `video_memory.cpp`. It depends only on `duet_cpu` for the `CpuModel` enum; it does not include Android, JNI, UI, or system-layer headers.
- `VideoMemory` owns the VRAM banks, palette RAM, and OAM, and translates CPU/video-engine offsets to them. It does not render.
- `DisplayController` owns DISPCNT, BGxCNT, BGxHOFS/BGxVOFS, the per-CPU DISPSTAT views, and the shared VCOUNT. It reports IRQ edges through non-owning callbacks so it does not depend on the interrupt controller.
- `Renderer` samples `VideoMemory` and `DisplayController` and writes a complete 256x192 `FrameBuffer`. It is stateless and does not modify video memory or display registers.
- `Machine` (in `duet_system`) drives `DisplayController` from the master clock, renders at the start of VBlank, and calls an optional `FrameSink`.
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

Bank placement follows the GBATEK/melonDS slot layout in 16 KiB slots:

- A/B: mode 1 maps 128 KiB into Engine A BG; mode 2 maps 128 KiB into Engine A OBJ when `OFS` bit 1 is clear (OFS bit 0 selects the lower or upper 128 KiB half). Mode 3 is texture data, which is not mapped for the CPU or 2D renderer.
- C/D: mode 1 maps 128 KiB into Engine A BG; mode 2 is ARM7 work RAM (below); mode 4 maps C into Engine B BG and D into Engine B OBJ. Arm7 work RAM requires `OFS` bit 1 clear.
- E: mode 1 maps 64 KiB into Engine A BG; mode 2 maps 64 KiB into Engine A OBJ.
- F/G: mode 1 or 2 places the 16 KiB bank in the two 16 KiB slots of the Engine A BG or OBJ window selected by `OFS` (slot base `(OFS & 1) + ((OFS & 2) << 1)`, plus two slots).
- H: mode 1 maps its two 16 KiB halves into Engine B BG slots 0/1 and 4/5 (a 32 KiB block at offset 0 and 64 KiB).
- I: mode 1 maps the 16 KiB bank into Engine B BG slots 2/3/6/7; mode 2 mirrors it across Engine B OBJ.

Any other mode, or a prohibited `OFS` encoding, leaves that bank unmapped. Disabled banks are unmapped. Two banks mapped to the same slot use a deterministic emulator convention: reads are the bitwise OR of all mapped banks and writes are broadcast to all of them. Real hardware behavior for overlap is not guaranteed.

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
| OAM | `0x07000000-0x07FFFFFF` | 2 KiB mirrored every 2 KiB: A OAM `0x000-0x3FF`, B OAM `0x400-0x7FF`. Later accessors use OAM entries; sprite rendering currently reads Engine A. |

ARM7 sees only banks C and D when enabled in mode 2, at `0x06000000 + OFS.0 * 128 KiB` inside the `0x06000000-0x0603FFFF` window. Unmapped areas of that window read zero and ignore writes. Unlike other VRAM writes, ARM7 work-RAM writes accept 8-bit accesses.

`VideoMemory::readBgByte`/`readObjByte` expose logical Engine A/B BG and OBJ byte spaces to the renderer. `bgPaletteColor`/`objPaletteColor` return raw BGR555 palette entries, and `oamHalfword` exposes raw Engine A/B OAM halfwords.

Bank contents, palettes, and OAM persist across remaps and across `Machine::reset()`/`VideoMemory::reset()`, which clear VRAMCNT mappings only. All backing stores start zeroed as a deterministic emulator choice.

## Display registers and timing

The ARM9 has a DISPCNT at `0x04000000` (Engine A) and `0x04001000` (Engine B), implemented for 32-bit and 16-bit accesses; 16-bit accesses at `+0` and `+2` read/write one halfword and preserve the other, and 8-bit accesses are rejected (as are ARM7 accesses). BGxCNT (`0x04000008`/B `0x04001008`, four 16-bit registers each), BGxHOFS/BGxVOFS (`0x04000010`/B `0x04001010`, two 16-bit registers per BG), and the per-CPU 16-bit DISPSTAT at `0x04000004` (accessible by both CPUs) are also implemented. VCOUNT at `0x04000006` is shared by both CPUs. Engine B DISPCNT masks to `0xC0B1FFF7`; offsets store all 16 bits and the renderer uses bits 0-8 as 9-bit offsets.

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

At line 192, cycle 0, after DMA triggers and the line-start update, `Machine` renders one complete frame and synchronously calls the registered `FrameSink`. Mid-frame register changes are not rasterized per scanline.

## Software renderer

`Renderer::render` writes an opaque 256x192 frame in `FrameBuffer`. Interior rendering is Engine A only and uses the current display registers, VRAM mapping, palettes, and OAM sampled once at frame render time. BGR555 colors convert to `0xAARRGGBB` by replicating each 5-bit channel's high bits into the low bits of its 8-bit value (for example 5-bit red `0x1F` becomes `0xFF`).

Supported:

- Normal graphics display (DISPCNT display mode 1). Forced blank (bit 7), display off (mode 0), and modes 2/3 (VRAM display/main-memory display) produce an opaque white frame.
- BG0-BG3 text layers according to BG mode: mode 0 has BG0-3 text; mode 1 has BG0-2 text; mode 2 has BG0-1 text; mode 3 has BG0-2 text; modes 4 and 5 have BG0-1 text; modes 6 and 7 have no text layers. BG0 is skipped when DISPCNT bit 3 selects the 3D engine.
- Text layers: 4bpp (16 colors, 16 palette banks) and 8bpp tiles; 16-bit map entries with 10-bit tile number, H/V flip, and 4-bit palette bank for 4bpp; map sizes 256x256, 512x256, 256x512, and 512x512 using 2 KiB map blocks; `BGxHOFS`/`BGxVOFS` 9-bit scrolling; character base from the 4-bit BGxCNT character-base field (bits 2-5, 0..15 x 16 KiB) plus DISPCNT bits 24-26, and screen base from BGxCNT bits 8-12 plus DISPCNT bits 27-29. Mosaic bits are ignored.
- OBJ layer: normal (non-affine) 4bpp/8bpp tiled sprites with all documented sprite shapes/sizes, H/V flip, 2D tile mapping, and 1D tile mapping including the DISPCNT bits 20-21 boundary; 9-bit signed X; 8-bit Y with wrap at 256; palette banks; and index-0 transparency. Disabled, affine, double-size affine, semi-transparent, OBJ-window, bitmap, and prohibited-shape sprites are skipped.
- Composition: backdrop is Engine A BG palette entry 0. Priority 0 is front-most; painter order is priority 3 down to 0, BG3 down to BG0, with OBJ after BGs at equal priority and OBJ index 127 down to 0 so lower-numbered sprites are in front at equal priority. Only index-0 transparency is applied.

Deferred and not claimed:

- Engine B rendering, extended palettes (DISPCNT bits 30-31), Engine B display output.
- Affine, extended-affine, and bitmap backgrounds; BG modes 6/7; 3D rendering; BG0 3D integration.
- Affine and bitmap OBJs, semi-transparent OBJs, OBJ windows, mosaic, color special effects (blending, master brightness), windows, display capture, VRAM display, and main-memory display.
- Per-scanline rasterization and mid-frame effects.
- Audio, game-card/firmware boot, and any claim of full DS graphics compatibility.

## Frame delivery and Android presentation

`FrameBuffer` is a single reusable 256x192 buffer owned by `Machine`. Pixels are `uint32_t` `0xAARRGGBB` with alpha `0xFF`; on a little-endian host the bytes are B, G, R, A. `FrameSink::onFrame(const FrameBuffer&)` is called synchronously during `Machine::stepMasterCycle()` at the VBlank render point. A sink must finish consuming the frame before returning and must not retain the reference. The sink pointer is retained across `Machine::reset()`, and a sink can be attached or detached at any time; passing `nullptr` stops delivery.

The Android adapter in `native/src/jni.cpp` exposes a session to `MainActivity`:

- `nativeCreateFrameSession()` returns a handle to an `AndroidFrameSession` that owns a `Machine` and registers itself as the frame sink. `nativeDestroyFrameSession(handle)` removes the sink and frees the session.
- `nativePresentFrame(handle, bitmap)` validates that the Bitmap is 256x192 `ARGB_8888`, locks its pixels with `AndroidBitmap_lockPixels`, runs the machine for exactly `kDisplayFrameCycles` (560190) master cycles so one completed frame is delivered, and unlocks the Bitmap. It returns whether a frame was delivered.
- The sink copies directly from the core's FrameBuffer into the locked Bitmap stride by stride, swapping red and blue channels in one pass to produce Android's RGBA byte order. No intermediate frame buffer or per-frame allocation is used; this is the single unavoidable copy from core output to the Android surface-bitmap format.
- Android presentation lives entirely outside the core: `MainActivity` creates the Bitmap, presents one frame on startup, shows it in an `ImageView`, and destroys the session when the activity is destroyed. Because no BIOS/firmware or game loader exists yet, the frame is the core's power-on output (currently white).
