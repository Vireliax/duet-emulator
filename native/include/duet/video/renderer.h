#pragma once

#include <cstdint>

#include "duet/video/display.h"
#include "duet/video/frame_buffer.h"
#include "duet/video/video_memory.h"

namespace duet::video {

// Deterministic, platform-neutral software renderer for the parts of the
// Nintendo DS 2D engines implemented in Milestone 7.
//
// Supported (Engine A only, rendered on demand into a 256x192 FrameBuffer):
//   * Normal graphics display (DISPCNT display mode 1) with BG0-BG3 text
//     layers in BG modes 0-5, as far as each layer is a text layer in that
//     mode. BG0 is skipped when DISPCNT bit 3 selects the 3D engine.
//   * Text layers: 4bpp (16-color, 16 palette banks) and 8bpp (256-color)
//     tiles, 16-bit map entries with H/V flip, all four map sizes
//     (256x256, 512x256, 256x512, 512x512), 9-bit BGxHOFS/BGxVOFS scrolling,
//     DISPCNT character/screen base extensions and BGxCNT character/screen
//     bases. Mosaic bits are accepted but not applied.
//   * OBJ layer: normal (non-affine) 4bpp/8bpp tiled sprites with all
//     documented shapes and sizes, H/V flip, 2D and 1D tile mapping (including
//     the DISPCNT 1D boundary), 9-bit signed X, 8-bit Y with wrap-around at
//     256, palette banks, and index-0 transparency.
//   * Layer composition by priority: priority 0 is front-most, OBJ is in
//     front of BGs at equal priority, BG0 is in front of BG1-BG3 at equal
//     priority, and lower-numbered OBJs are in front of higher-numbered OBJs
//     at equal priority. Only index 0 transparency is applied.
//   * Backdrop color is Engine A BG palette entry 0.
//   * Forced blank (DISPCNT bit 7), display mode 0 (display off), and display
//     modes 2/3 (VRAM display / main-memory display) produce a white frame.
//
// Deferred / not implemented (treated as if the unsupported layer is absent,
// or documented at the call site):
//   * Engine B rendering and extended palettes (DISPCNT bits 30-31).
//   * Affine, extended-affine, and bitmap BG layers (BG modes 2-5 layers of
//     those types, and BG mode 6/7).
//   * Affine and bitmap OBJs, semi-transparent OBJ mode, OBJ windows, mosaic,
//     colour special effects (blending, master brightness), windows, 3D,
//     display capture, VRAM display, and main-memory display.
//   * Mid-frame register changes: the renderer samples DISPCNT, BGxCNT,
//     BGxHOFS/VOFS, OAM, and VRAM once at frame render time (start of
//     VBlank), so per-scanline effects are not reproduced.
//   * OBJs with prohibited shape 3 or disabled/prohibited sprite types are
//     skipped.
//
// The renderer is stateless and never modifies VideoMemory or
// DisplayController state.
class Renderer {
public:
    static constexpr unsigned kEngineA = VideoMemory::kEngineA;

    Renderer() noexcept = default;

    // Renders one full frame from the current video memory and display
    // registers. Any pixel not covered by an enabled supported layer receives
    // the Engine A BG palette entry 0 backdrop color.
    void render(const VideoMemory& vram, const DisplayController& display,
                FrameBuffer& out) const noexcept;

    // Converts BGR555 (0bbbbbgggggrrrrr) to opaque 0xAARRGGBB, replicating the
    // high bits of each 5-bit channel into the low bits of its 8-bit value.
    static std::uint32_t bgr555ToArgb(std::uint16_t bgr555) noexcept;
};

}  // namespace duet::video
