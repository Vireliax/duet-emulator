#pragma once

#include <cstdint>

#include "duet/video/display.h"
#include "duet/video/frame_buffer.h"
#include "duet/video/video_memory.h"

namespace duet::video {

// Deterministic, platform-neutral software renderer for both Nintendo DS 2D
// engines (Engine A and Engine B), rendered on demand into a 256x192
// FrameBuffer with no heap allocation or frame-to-frame state.
//
// Supported:
//   * Normal graphics display (DISPCNT display mode 1). Forced blank,
//     display off, Engine A VRAM/main-memory display modes, and Engine B
//     display mode 0 produce a white frame.
//   * BG modes 0-7 layer types: text layers (4bpp/8bpp, all four map sizes,
//     9-bit scrolling, H/V flip, standard and extended palettes), classic
//     affine layers (8-bit map entries, 8bpp tiles, wrapping/overflow),
//     extended affine layers (16-bit map entries with palette banks, wrap and
//     overflow), 256-color and direct-color bitmap layers (all sizes and
//     wrapping), mode 6 BG2 large 256-color bitmap, and mode 7 text BG0/BG1.
//     Engine A BG0 is skipped when DISPCNT bit 3 selects 3D; Engine B BG0 is
//     always text.
//   * Extended palettes from VRAM (DISPCNT bit 30 BG, bit 31 OBJ) when the
//     banks are mapped by VRAMCNT.
//   * OBJ layer: normal, affine, double-size affine, disabled, 4bpp/8bpp
//     tiled, bitmap, semi-transparent, and OBJ-window sprites; all shapes and
//     sizes; 2D and 1D tile/bitmap mapping including the DISPCNT boundaries;
//     9-bit signed X; 8-bit wrapped Y; palette banks; index-0 transparency;
//     9-bit priority key (priority then OAM index) and OBJ-in-front-of-BG at
//     equal priority.
//   * Windows 0/1 and OBJ window with the documented coordinate quirks,
//     per-layer enables, and per-pixel special-effect enable.
//   * BG and OBJ mosaic (BG vertical/horizontal sampling, OBJ vertical
//     sampling and post-pass horizontal latch).
//   * Colour special effects: alpha blending with EVA/EVB, brightness
//     increase/decrease with EVY, semi-transparent tiled OBJ and bitmap OBJ
//     alpha blending, backdrop participation, and per-engine master
//     brightness. Colour math operates on 5-bit BGR555 channels rather than
//     the hardware's 6-bit internal channels.
//
// The renderer samples all registers and memory once per frame at render time
// (start of VBlank in Machine), so mid-frame register changes are not
// reproduced. 3D rendering, display capture, and VRAM/main-memory display
// bitmap output are not implemented (those display modes produce white, as in
// Milestone 7). The renderer never modifies VideoMemory or DisplayController.
class Renderer {
public:
    static constexpr unsigned kEngineA = VideoMemory::kEngineA;
    static constexpr unsigned kEngineB = VideoMemory::kEngineB;

    Renderer() noexcept = default;

    // Renders one full frame for Engine A from the current video memory and
    // display registers. Equivalent to renderEngine(..., kEngineA, out).
    void render(const VideoMemory& vram, const DisplayController& display,
                FrameBuffer& out) const noexcept;

    // Renders one full frame for the selected engine.
    void renderEngine(const VideoMemory& vram, const DisplayController& display,
                      unsigned engine, FrameBuffer& out) const noexcept;

    // Converts BGR555 (0bbbbbgggggrrrrr) to opaque 0xAARRGGBB, replicating the
    // high bits of each 5-bit channel into the low bits of its 8-bit value.
    static std::uint32_t bgr555ToArgb(std::uint16_t bgr555) noexcept;
};

}  // namespace duet::video
