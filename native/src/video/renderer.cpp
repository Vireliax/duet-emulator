#include "duet/video/renderer.h"

namespace duet::video {

namespace {

constexpr std::uint32_t kScreenWidth = FrameBuffer::kWidth;
constexpr std::uint32_t kScreenHeight = FrameBuffer::kHeight;

// ---------------------------------------------------------------------------
// Small numeric helpers
// ---------------------------------------------------------------------------

std::int32_t signExtend9(std::uint32_t value) noexcept {
    const std::uint32_t masked = value & 0x1FFu;
    return (masked & 0x100u) != 0u
               ? static_cast<std::int32_t>(masked) - 0x200
               : static_cast<std::int32_t>(masked);
}

std::int32_t signExtend16(std::uint16_t value) noexcept {
    return value >= 0x8000u
               ? static_cast<std::int32_t>(value) - 0x10000
               : static_cast<std::int32_t>(value);
}

std::int32_t signExtend28(std::uint32_t value) noexcept {
    const std::uint32_t masked = value & 0x0FFFFFFFu;
    return (masked & 0x08000000u) != 0u
               ? static_cast<std::int32_t>(masked) - 0x10000000
               : static_cast<std::int32_t>(masked);
}

std::uint16_t readBg16(const VideoMemory& vram, unsigned engine,
                       std::uint32_t offset) noexcept {
    const std::uint16_t low = vram.readBgByte(engine, offset);
    const std::uint16_t high = vram.readBgByte(engine, offset + 1u);
    return static_cast<std::uint16_t>(low | (high << 8));
}

// ---------------------------------------------------------------------------
// BGR555 colour arithmetic (5 bits per channel)
// ---------------------------------------------------------------------------

std::uint16_t blendChannels(std::uint16_t top, std::uint16_t bottom,
                            std::uint32_t eva, std::uint32_t evb) noexcept {
    const auto mix = [eva, evb](std::uint32_t a, std::uint32_t b) {
        const std::uint32_t value = (a * eva + b * evb + 8u) >> 4;
        return value > 31u ? 31u : value;
    };
    const std::uint32_t r = mix(top & 0x1Fu, bottom & 0x1Fu);
    const std::uint32_t g = mix((top >> 5) & 0x1Fu, (bottom >> 5) & 0x1Fu);
    const std::uint32_t b = mix((top >> 10) & 0x1Fu, (bottom >> 10) & 0x1Fu);
    return static_cast<std::uint16_t>(r | (g << 5) | (b << 10));
}

std::uint16_t brightenUp(std::uint16_t color, std::uint32_t factor,
                         std::uint32_t bias) noexcept {
    const auto up = [factor, bias](std::uint32_t v) {
        const std::uint32_t delta = ((31u - v) * factor + bias) >> 4;
        const std::uint32_t out = v + delta;
        return out > 31u ? 31u : out;
    };
    const std::uint32_t r = up(color & 0x1Fu);
    const std::uint32_t g = up((color >> 5) & 0x1Fu);
    const std::uint32_t b = up((color >> 10) & 0x1Fu);
    return static_cast<std::uint16_t>(r | (g << 5) | (b << 10));
}

std::uint16_t brightenDown(std::uint16_t color, std::uint32_t factor,
                           std::uint32_t bias) noexcept {
    const auto down = [factor, bias](std::uint32_t v) {
        const std::uint32_t delta = (v * factor + bias) >> 4;
        return v > delta ? v - delta : 0u;
    };
    const std::uint32_t r = down(color & 0x1Fu);
    const std::uint32_t g = down((color >> 5) & 0x1Fu);
    const std::uint32_t b = down((color >> 10) & 0x1Fu);
    return static_cast<std::uint16_t>(r | (g << 5) | (b << 10));
}

// ---------------------------------------------------------------------------
// Per-scanline working buffers
// ---------------------------------------------------------------------------

struct BgPixel {
    std::uint16_t color = 0u;
    bool opaque = false;
};

enum class ObjKind : std::uint8_t {
    Normal = 0u,
    Semi = 1u,     // tiled semi-transparent OBJ (global EVA/EVB)
    Bitmap = 2u,   // bitmap OBJ (alpha from attribute 2)
};

struct ObjPixel {
    std::uint16_t color = 0u;
    std::uint8_t prio = 0u;
    std::uint8_t alpha = 0u;  // bitmap OBJ 1..16
    ObjKind kind = ObjKind::Normal;
    bool opaque = false;
    bool mosaic = false;
};

// Engine independent view of the display registers for one frame.
struct Registers {
    std::uint32_t dispCnt = 0u;
    unsigned engine = 0u;
    unsigned bgMode = 0u;

    std::uint16_t mosaic = 0u;
    std::uint16_t bldCnt = 0u;
    std::uint32_t eva = 0u;
    std::uint32_t evb = 0u;
    std::uint32_t evy = 0u;
    std::uint16_t masterBright = 0u;

    std::uint16_t winIn = 0u;
    std::uint16_t winOut = 0u;
    std::uint16_t winH[2] = {0u, 0u};
    std::uint16_t winV[2] = {0u, 0u};
};

constexpr int kSpriteWidths[16] = {
    8, 16, 8, 8,
    16, 32, 8, 8,
    32, 32, 16, 8,
    64, 64, 32, 8,
};
constexpr int kSpriteHeights[16] = {
    8, 8, 16, 8,
    16, 8, 32, 8,
    32, 16, 32, 8,
    64, 32, 64, 8,
};

// ---------------------------------------------------------------------------
// Backgrounds
// ---------------------------------------------------------------------------

enum class BgKind : std::uint8_t {
    None = 0u,
    Text,
    Affine,
    Extended,
    LargeBitmap,
};

BgKind bgKindFor(unsigned bgMode, unsigned bg) noexcept {
    switch (bgMode) {
    case 0u:
        return bg <= 3u ? BgKind::Text : BgKind::None;
    case 1u:
    case 3u:
        if (bg <= 2u) return BgKind::Text;
        return bg == 3u ? (bgMode == 1u ? BgKind::Affine : BgKind::Extended)
                        : BgKind::None;
    case 2u:
        if (bg <= 1u) return BgKind::Text;
        return (bg == 2u || bg == 3u) ? BgKind::Affine : BgKind::None;
    case 4u:
        if (bg <= 1u) return BgKind::Text;
        if (bg == 2u) return BgKind::Affine;
        return bg == 3u ? BgKind::Extended : BgKind::None;
    case 5u:
        if (bg <= 1u) return BgKind::Text;
        return (bg == 2u || bg == 3u) ? BgKind::Extended : BgKind::None;
    case 6u:
        // Large 256-color bitmap on BG2 (reference renderer draws it on both
        // engines even though GBATEK marks Engine B mode 6 reserved).
        return bg == 2u ? BgKind::LargeBitmap : BgKind::None;
    case 7u:
        // Reserved mode behaves as text-mode BG0/BG1 (reference renderer).
        return bg <= 1u ? BgKind::Text : BgKind::None;
    default:
        return BgKind::None;
    }
}

std::uint32_t bgCharBase(const Registers& regs, std::uint16_t bgCnt) noexcept {
    std::uint32_t base = (static_cast<std::uint32_t>(bgCnt >> 2) & 0xFu) * 0x4000u;
    if (regs.engine == VideoMemory::kEngineA) {
        base += ((regs.dispCnt >> 24) & 7u) * 0x10000u;
    }
    return base;
}

std::uint32_t bgScreenBase(const Registers& regs, std::uint16_t bgCnt) noexcept {
    std::uint32_t base = (static_cast<std::uint32_t>(bgCnt >> 8) & 0x1Fu) * 0x800u;
    if (regs.engine == VideoMemory::kEngineA) {
        base += ((regs.dispCnt >> 27) & 7u) * 0x10000u;
    }
    return base;
}

void drawTextBackground(const VideoMemory& vram, const DisplayController& display,
                        const Registers& regs, unsigned bg, std::uint16_t bgCnt,
                        unsigned y, BgPixel* line) noexcept {
    const std::uint32_t charBase = bgCharBase(regs, bgCnt);
    const std::uint32_t screenBase = bgScreenBase(regs, bgCnt);

    const std::uint32_t hofs = display.readBgHOffset(regs.engine, bg);
    const std::uint32_t vofs = display.readBgVOffset(regs.engine, bg);
    const bool depth8 = (bgCnt & 0x0080u) != 0u;
    const bool mosaic = (bgCnt & 0x0040u) != 0u;
    const bool wide = (bgCnt & 0x4000u) != 0u;
    const bool tall = (bgCnt & 0x8000u) != 0u;
    const bool useExtPal = (regs.dispCnt & (1u << 30)) != 0u;
    const unsigned extSlot =
        (bg < 2u && (bgCnt & 0x2000u) != 0u) ? (2u + bg) : bg;

    const std::uint32_t mosaicV = ((regs.mosaic >> 4) & 0xFu) + 1u;
    const std::uint32_t sampleY = mosaic ? (y - (y % mosaicV)) : y;
    const std::uint32_t yoff = vofs + sampleY;
    std::uint32_t rowOffset;
    if (tall) {
        rowOffset = (yoff & 0x1F8u) << 3;
        if (wide) {
            rowOffset += (yoff & 0x100u) << 3;
        }
    } else {
        rowOffset = (yoff & 0xF8u) << 3;
    }
    const std::uint32_t xBlockMask = wide ? 0x100u : 0u;
    const std::uint32_t tileY = yoff & 7u;

    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        const std::uint32_t sampleX = mosaic
            ? (x - (x % ((regs.mosaic & 0xFu) + 1u)))
            : x;
        const std::uint32_t sx = hofs + sampleX;
        const std::uint32_t mapOffset = screenBase + rowOffset +
                                        ((sx & 0xF8u) >> 2) +
                                        ((sx & xBlockMask) << 3);
        const std::uint16_t entry = readBg16(vram, regs.engine, mapOffset);
        const std::uint32_t tileNumber = entry & 0x03FFu;
        const bool hflip = (entry & 0x0400u) != 0u;
        const bool vflip = (entry & 0x0800u) != 0u;
        std::uint32_t tileX = sx & 7u;
        std::uint32_t pixelY = tileY;
        if (hflip) tileX = 7u - tileX;
        if (vflip) pixelY = 7u - pixelY;

        if (depth8) {
            const std::uint32_t address = charBase + tileNumber * 64u +
                                          pixelY * 8u + tileX;
            const std::uint8_t color = vram.readBgByte(regs.engine, address);
            if (color != 0u) {
                const std::uint32_t bank = (entry >> 12) & 0xFu;
                line[x].color = useExtPal
                    ? vram.extBgPaletteColor(regs.engine, extSlot,
                                             bank * 256u + color)
                    : vram.bgPaletteColor(regs.engine, color);
                line[x].opaque = true;
            }
        } else {
            const std::uint32_t address = charBase + tileNumber * 32u +
                                          pixelY * 4u + (tileX >> 1);
            const std::uint8_t packed = vram.readBgByte(regs.engine, address);
            const std::uint8_t color = static_cast<std::uint8_t>(
                (tileX & 1u) != 0u ? (packed >> 4) : (packed & 0x0Fu));
            if (color != 0u) {
                const std::uint32_t bank = (entry >> 12) & 0xFu;
                line[x].color = vram.bgPaletteColor(regs.engine, bank * 16u + color);
                line[x].opaque = true;
            }
        }
    }
}

struct AffineParams {
    std::int32_t a = 0;
    std::int32_t b = 0;
    std::int32_t c = 0;
    std::int32_t d = 0;
    std::int32_t lineX = 0;
    std::int32_t lineY = 0;
};

AffineParams affineForLine(const DisplayController& display, const Registers& regs,
                           unsigned affineIndex, unsigned y) noexcept {
    AffineParams p;
    p.a = signExtend16(display.readBgParam(regs.engine, affineIndex, 0u));
    p.b = signExtend16(display.readBgParam(regs.engine, affineIndex, 1u));
    p.c = signExtend16(display.readBgParam(regs.engine, affineIndex, 2u));
    p.d = signExtend16(display.readBgParam(regs.engine, affineIndex, 3u));
    const std::int32_t refX = signExtend28(display.readBgRefX(regs.engine, affineIndex));
    const std::int32_t refY = signExtend28(display.readBgRefY(regs.engine, affineIndex));
    p.lineX = refX + static_cast<std::int32_t>(y) * p.b;
    p.lineY = refY + static_cast<std::int32_t>(y) * p.d;
    return p;
}

void drawAffineBackground(const VideoMemory& vram, const DisplayController& display,
                          const Registers& regs, unsigned bg, std::uint16_t bgCnt,
                          unsigned y, BgPixel* line) noexcept {
    const std::uint32_t charBase = bgCharBase(regs, bgCnt);
    const std::uint32_t screenBase = bgScreenBase(regs, bgCnt);
    const bool mosaic = (bgCnt & 0x0040u) != 0u;
    const std::uint32_t mosaicH = (regs.mosaic & 0xFu) + 1u;
    const std::uint32_t mosaicV = ((regs.mosaic >> 4) & 0xFu) + 1u;
    const std::uint32_t sampleY = mosaic ? (y - (y % mosaicV)) : y;
    const AffineParams p = affineForLine(display, regs, bg - 2u, sampleY);

    std::uint32_t coordMask = 0u;
    std::uint32_t yShift = 0u;
    switch ((bgCnt >> 14) & 3u) {
    case 0u: coordMask = 0x07800u; yShift = 4u; break;
    case 1u: coordMask = 0x0F800u; yShift = 5u; break;
    case 2u: coordMask = 0x1F800u; yShift = 6u; break;
    default: coordMask = 0x3F800u; yShift = 7u; break;
    }
    const std::uint32_t overflowMask = (bgCnt & 0x2000u) != 0u
        ? 0u
        : ~(coordMask | 0x7FFu);

    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        const std::uint32_t sampleX = mosaic ? (x - (x % mosaicH)) : x;
        const std::int32_t finalX =
            p.lineX + static_cast<std::int32_t>(sampleX) * p.a;
        const std::int32_t finalY =
            p.lineY + static_cast<std::int32_t>(sampleX) * p.c;
        const std::uint32_t fx = static_cast<std::uint32_t>(finalX);
        const std::uint32_t fy = static_cast<std::uint32_t>(finalY);
        if (((fx | fy) & overflowMask) != 0u) {
            continue;
        }
        const std::uint32_t mapIndex =
            (((fy & coordMask) >> 11) << yShift) + ((fx & coordMask) >> 11);
        const std::uint8_t tileNumber =
            vram.readBgByte(regs.engine, screenBase + mapIndex);
        const std::uint32_t tileX = (fx >> 8) & 7u;
        const std::uint32_t tileY = (fy >> 8) & 7u;
        const std::uint8_t color = vram.readBgByte(
            regs.engine, charBase + static_cast<std::uint32_t>(tileNumber) * 64u +
                             tileY * 8u + tileX);
        if (color != 0u) {
            line[x].color = vram.bgPaletteColor(regs.engine, color);
            line[x].opaque = true;
        }
    }
}

void drawExtendedAffineBackground(const VideoMemory& vram,
                                  const DisplayController& display,
                                  const Registers& regs, unsigned bg,
                                  std::uint16_t bgCnt, unsigned y,
                                  BgPixel* line) noexcept {
    const std::uint32_t charBase = bgCharBase(regs, bgCnt);
    const std::uint32_t screenBase = bgScreenBase(regs, bgCnt);
    const bool mosaic = (bgCnt & 0x0040u) != 0u;
    const std::uint32_t mosaicH = (regs.mosaic & 0xFu) + 1u;
    const std::uint32_t mosaicV = ((regs.mosaic >> 4) & 0xFu) + 1u;
    const std::uint32_t sampleY = mosaic ? (y - (y % mosaicV)) : y;
    const AffineParams p = affineForLine(display, regs, bg - 2u, sampleY);
    const bool useExtPal = (regs.dispCnt & (1u << 30)) != 0u;

    std::uint32_t coordMask = 0u;
    std::uint32_t yShift = 0u;
    switch ((bgCnt >> 14) & 3u) {
    case 0u: coordMask = 0x07800u; yShift = 4u; break;
    case 1u: coordMask = 0x0F800u; yShift = 5u; break;
    case 2u: coordMask = 0x1F800u; yShift = 6u; break;
    default: coordMask = 0x3F800u; yShift = 7u; break;
    }
    const std::uint32_t overflowMask = (bgCnt & 0x2000u) != 0u
        ? 0u
        : ~(coordMask | 0x7FFu);

    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        const std::uint32_t sampleX = mosaic ? (x - (x % mosaicH)) : x;
        const std::int32_t finalX =
            p.lineX + static_cast<std::int32_t>(sampleX) * p.a;
        const std::int32_t finalY =
            p.lineY + static_cast<std::int32_t>(sampleX) * p.c;
        const std::uint32_t fx = static_cast<std::uint32_t>(finalX);
        const std::uint32_t fy = static_cast<std::uint32_t>(finalY);
        if (((fx | fy) & overflowMask) != 0u) {
            continue;
        }
        std::uint32_t tileX = (fx >> 8) & 7u;
        std::uint32_t tileY = (fy >> 8) & 7u;
        const std::uint32_t mapIndex =
            (((fy & coordMask) >> 11) << yShift) + ((fx & coordMask) >> 11);
        const std::uint16_t entry =
            readBg16(vram, regs.engine, screenBase + mapIndex * 2u);
        const std::uint32_t tileNumber = entry & 0x03FFu;
        if ((entry & 0x0400u) != 0u) tileX = 7u - tileX;
        if ((entry & 0x0800u) != 0u) tileY = 7u - tileY;
        const std::uint8_t color = vram.readBgByte(
            regs.engine, charBase + tileNumber * 64u + tileY * 8u + tileX);
        if (color != 0u) {
            const std::uint32_t bank = (entry >> 12) & 0xFu;
            line[x].color = useExtPal
                ? vram.extBgPaletteColor(regs.engine, bg, bank * 256u + color)
                : vram.bgPaletteColor(regs.engine, color);
            line[x].opaque = true;
        }
    }
}

void drawBitmapBackground(const VideoMemory& vram, const DisplayController& display,
                          const Registers& regs, unsigned bg, std::uint16_t bgCnt,
                          unsigned y, BgPixel* line) noexcept {
    const bool mosaic = (bgCnt & 0x0040u) != 0u;
    const std::uint32_t mosaicH = (regs.mosaic & 0xFu) + 1u;
    const std::uint32_t mosaicV = ((regs.mosaic >> 4) & 0xFu) + 1u;
    const std::uint32_t sampleY = mosaic ? (y - (y % mosaicV)) : y;
    const AffineParams p = affineForLine(display, regs, bg - 2u, sampleY);
    const bool directColor = (bgCnt & 0x0004u) != 0u;

    std::uint32_t xMask = 0u;
    std::uint32_t yMask = 0u;
    std::uint32_t yShift = 0u;
    switch ((bgCnt >> 14) & 3u) {
    case 0u: xMask = 0x07FFFu; yMask = 0x07FFFu; yShift = 7u; break;
    case 1u: xMask = 0x0FFFFu; yMask = 0x0FFFFu; yShift = 8u; break;
    case 2u: xMask = 0x1FFFFu; yMask = 0x0FFFFu; yShift = 9u; break;
    default: xMask = 0x1FFFFu; yMask = 0x1FFFFu; yShift = 9u; break;
    }
    const std::uint32_t ofxMask = (bgCnt & 0x2000u) != 0u ? 0u : ~xMask;
    const std::uint32_t ofyMask = (bgCnt & 0x2000u) != 0u ? 0u : ~yMask;
    const std::uint32_t base = (static_cast<std::uint32_t>(bgCnt & 0x1F00u)) << 6;

    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        const std::uint32_t sampleX = mosaic ? (x - (x % mosaicH)) : x;
        const std::int32_t finalX =
            p.lineX + static_cast<std::int32_t>(sampleX) * p.a;
        const std::int32_t finalY =
            p.lineY + static_cast<std::int32_t>(sampleX) * p.c;
        const std::uint32_t fx = static_cast<std::uint32_t>(finalX);
        const std::uint32_t fy = static_cast<std::uint32_t>(finalY);
        if (((fx & ofxMask) != 0u) || ((fy & ofyMask) != 0u)) {
            continue;
        }
        const std::uint32_t offset =
            base + ((((fy & yMask) >> 8) << yShift) + ((fx & xMask) >> 8));
        if (directColor) {
            const std::uint16_t color = readBg16(vram, regs.engine, offset * 2u);
            if ((color & 0x8000u) != 0u) {
                line[x].color = static_cast<std::uint16_t>(color & 0x7FFFu);
                line[x].opaque = true;
            }
        } else {
            const std::uint8_t color = vram.readBgByte(regs.engine, offset);
            if (color != 0u) {
                line[x].color = vram.bgPaletteColor(regs.engine, color);
                line[x].opaque = true;
            }
        }
    }
}

void drawLargeBitmapBackground(const VideoMemory& vram,
                               const DisplayController& display,
                               const Registers& regs, std::uint16_t bgCnt,
                               unsigned y, BgPixel* line) noexcept {
    const bool mosaic = (bgCnt & 0x0040u) != 0u;
    const std::uint32_t mosaicH = (regs.mosaic & 0xFu) + 1u;
    const std::uint32_t mosaicV = ((regs.mosaic >> 4) & 0xFu) + 1u;
    const std::uint32_t sampleY = mosaic ? (y - (y % mosaicV)) : y;
    const AffineParams p = affineForLine(display, regs, 0u, sampleY);

    std::uint32_t xMask = 0u;
    std::uint32_t yMask = 0u;
    std::uint32_t yShift = 0u;
    switch ((bgCnt >> 14) & 3u) {
    case 0u: xMask = 0x1FFFFu; yMask = 0x3FFFFu; yShift = 9u; break;
    case 1u: xMask = 0x3FFFFu; yMask = 0x1FFFFu; yShift = 10u; break;
    case 2u: xMask = 0x1FFFFu; yMask = 0x0FFFFu; yShift = 9u; break;
    default: xMask = 0x1FFFFu; yMask = 0x1FFFFu; yShift = 9u; break;
    }
    const std::uint32_t ofxMask = (bgCnt & 0x2000u) != 0u ? 0u : ~xMask;
    const std::uint32_t ofyMask = (bgCnt & 0x2000u) != 0u ? 0u : ~yMask;

    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        const std::uint32_t sampleX = mosaic ? (x - (x % mosaicH)) : x;
        const std::int32_t finalX =
            p.lineX + static_cast<std::int32_t>(sampleX) * p.a;
        const std::int32_t finalY =
            p.lineY + static_cast<std::int32_t>(sampleX) * p.c;
        const std::uint32_t fx = static_cast<std::uint32_t>(finalX);
        const std::uint32_t fy = static_cast<std::uint32_t>(finalY);
        if (((fx & ofxMask) != 0u) || ((fy & ofyMask) != 0u)) {
            continue;
        }
        const std::uint32_t offset =
            (((fy & yMask) >> 8) << yShift) + ((fx & xMask) >> 8);
        const std::uint8_t color = vram.readBgByte(regs.engine, offset);
        if (color != 0u) {
            line[x].color = vram.bgPaletteColor(regs.engine, color);
            line[x].opaque = true;
        }
    }
}

void drawBackgroundLine(const VideoMemory& vram, const DisplayController& display,
                        const Registers& regs, unsigned bg, unsigned y,
                        BgPixel* line) noexcept {
    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        line[x] = BgPixel{};
    }
    if (regs.engine == VideoMemory::kEngineA && (regs.dispCnt & (0x0100u << bg)) == 0u) {
        return;
    }
    if (regs.engine == VideoMemory::kEngineB && (regs.dispCnt & (0x0100u << bg)) == 0u) {
        return;
    }
    if (bg == 0u && regs.engine == VideoMemory::kEngineA &&
        (regs.dispCnt & 0x0008u) != 0u) {
        return;  // BG0 3D layer is not implemented.
    }
    const BgKind kind = bgKindFor(regs.bgMode, bg);
    if (kind == BgKind::None) {
        return;
    }
    const std::uint16_t bgCnt = display.readBgCnt(regs.engine, bg);
    switch (kind) {
    case BgKind::Text:
        drawTextBackground(vram, display, regs, bg, bgCnt, y, line);
        break;
    case BgKind::Affine:
        drawAffineBackground(vram, display, regs, bg, bgCnt, y, line);
        break;
    case BgKind::Extended:
        if ((bgCnt & 0x0080u) != 0u) {
            drawBitmapBackground(vram, display, regs, bg, bgCnt, y, line);
        } else {
            drawExtendedAffineBackground(vram, display, regs, bg, bgCnt, y, line);
        }
        break;
    case BgKind::LargeBitmap:
        drawLargeBitmapBackground(vram, display, regs, bgCnt, y, line);
        break;
    case BgKind::None:
        break;
    }
}

// ---------------------------------------------------------------------------
// Sprites
// ---------------------------------------------------------------------------

struct SpriteContext {
    const VideoMemory* vram = nullptr;
    const DisplayController* display = nullptr;
    const Registers* regs = nullptr;
    ObjPixel* line = nullptr;
    bool* window = nullptr;
    unsigned y = 0u;
    std::uint32_t sampleY = 0u;  // vertical mosaic sample line for this scanline
};

void spritePixel(SpriteContext& ctx, int x, bool isWindow, bool opaque,
                 std::uint16_t color, std::uint8_t prio, bool mosaic,
                 ObjKind kind, std::uint8_t alpha) noexcept {
    if (x < 0 || x >= static_cast<int>(kScreenWidth)) {
        return;
    }
    const auto index = static_cast<std::uint32_t>(x);
    if (isWindow) {
        if (opaque) {
            ctx.window[index] = true;
        }
        return;
    }
    ObjPixel& pixel = ctx.line[index];
    if (opaque) {
        if (!pixel.opaque || prio < pixel.prio) {
            pixel.color = color;
            pixel.prio = prio;
            pixel.alpha = alpha;
            pixel.kind = kind;
            pixel.mosaic = mosaic;
            pixel.opaque = true;
        }
    } else if (!pixel.opaque) {
        pixel.prio = prio;
        pixel.mosaic = mosaic;
    }
}

// Resolves a sprite texel coordinate into a BGR555 colour. Returns true when
// opaque. Only tiled sprites use 4bpp/8bpp palette lookups; bitmap sprites
// pass through colour index == -1 style visibility.
bool resolveTiledTexel(const VideoMemory& vram, const Registers& regs,
                       std::uint16_t attr0, std::uint16_t attr2, bool window,
                       std::uint32_t base, std::uint32_t rowStride,
                       std::uint32_t colStride, std::uint32_t localX,
                       std::uint32_t localY, std::uint16_t& color) noexcept {
    const bool depth8 = (attr0 & 0x2000u) != 0u;
    const std::uint32_t tileCol = localX >> 3;
    const std::uint32_t tileRow = localY >> 3;
    const std::uint32_t pixelX = localX & 7u;
    const std::uint32_t pixelY = localY & 7u;
    const std::uint32_t address =
        base + tileRow * rowStride + tileCol * colStride +
        (depth8 ? (pixelY * 8u + pixelX) : (pixelY * 4u + (pixelX >> 1)));
    const std::uint8_t packed = vram.readObjByte(regs.engine, address);
    std::uint32_t index = 0u;
    if (depth8) {
        index = packed;
    } else {
        index = (pixelX & 1u) != 0u ? (packed >> 4) : (packed & 0x0Fu);
    }
    if (index == 0u) {
        return false;
    }
    const std::uint32_t bank = (attr2 >> 12) & 0xFu;
    if (window) {
        color = 0u;
    } else if (depth8) {
        color = (regs.dispCnt & (1u << 31)) != 0u
            ? vram.extObjPaletteColor(regs.engine, bank * 256u + index)
            : vram.objPaletteColor(regs.engine, index);
    } else {
        color = vram.objPaletteColor(regs.engine, bank * 16u + index);
    }
    return true;
}

void drawNormalSprite(SpriteContext& ctx, std::uint16_t attr0,
                      std::uint16_t attr1, std::uint16_t attr2, int width,
                      int height, int xpos, bool isWindow,
                      bool hideWindow) noexcept {
    const auto& regs = *ctx.regs;
    const auto& vram = *ctx.vram;
    const bool depth8 = (attr0 & 0x2000u) != 0u;
    const bool hflip = (attr1 & 0x1000u) != 0u;
    const bool vflip = (attr1 & 0x2000u) != 0u;
    // OBJ window sprites never receive mosaic.
    const bool mosaic = (attr0 & 0x1000u) != 0u && !isWindow;
    const std::uint32_t tileNumber = attr2 & 0x03FFu;
    const std::uint8_t prio = static_cast<std::uint8_t>((attr2 >> 10) & 3u);
    const unsigned spriteMode = static_cast<unsigned>((attr0 >> 10) & 3u);

    // Vertical mosaic samples an earlier line. If that line falls outside the
    // sprite (mosaic block latched before the sprite top) row 0 is used.
    const int sampleLine = mosaic ? static_cast<int>(ctx.sampleY)
                                  : static_cast<int>(ctx.y);
    int localY = (sampleLine - static_cast<int>(attr0 & 0xFFu)) & 0xFF;
    if (localY >= height) {
        if (mosaic) {
            localY = 0;
        } else {
            return;
        }
    }

    // Clamp horizontal range.
    int xStart = xpos < 0 ? 0 : xpos;
    int xEnd = xpos + width > static_cast<int>(kScreenWidth)
                   ? static_cast<int>(kScreenWidth)
                   : xpos + width;
    if (xStart >= xEnd) {
        return;
    }

    const bool oneDimensional = (regs.dispCnt & 0x0010u) != 0u;
    const unsigned boundaryShift = (regs.dispCnt >> 20) & 3u;

    const std::uint32_t colStride = depth8 ? 64u : 32u;
    std::uint32_t base = 0u;
    std::uint32_t rowStride = 0u;
    if (!hideWindow) {
        if (oneDimensional) {
            base = (tileNumber * 32u) << boundaryShift;
            rowStride = static_cast<std::uint32_t>(width >> 3) *
                        (depth8 ? 64u : 32u);
        } else {
            base = tileNumber * 32u;
            rowStride = 1024u;
        }
    }

    const bool bitmap = spriteMode == 3u && !isWindow;
    if (bitmap) {
        const unsigned alphaNibble = attr2 >> 12;
        if (alphaNibble == 0u) {
            return;
        }
        const auto alpha = static_cast<std::uint8_t>(alphaNibble + 1u);
        const ObjKind kind = ObjKind::Bitmap;
        const bool dimFlag = (regs.dispCnt & 0x0040u) != 0u;
        const bool reserved = dimFlag && (regs.dispCnt & 0x0020u) != 0u;
        if (reserved) {
            return;
        }
        std::uint32_t bmpBase = 0u;
        std::uint32_t bmpRowStride = 0u;
        if (dimFlag) {
            bmpBase = tileNumber << (7u + ((regs.dispCnt >> 22) & 1u));
            bmpRowStride = static_cast<std::uint32_t>(width) * 2u;
        } else if ((regs.dispCnt & 0x0020u) != 0u) {
            bmpBase = ((tileNumber & 0x01Fu) << 4) + ((tileNumber & 0x3E0u) << 7);
            bmpRowStride = 512u;
        } else {
            bmpBase = ((tileNumber & 0x00Fu) << 4) + ((tileNumber & 0x3F0u) << 7);
            bmpRowStride = 256u;
        }
        for (int sx = xStart; sx < xEnd; ++sx) {
            int localX = sx - xpos;
            if (hflip) localX = width - 1 - localX;
            const std::uint32_t address =
                bmpBase + static_cast<std::uint32_t>(localY) * bmpRowStride +
                static_cast<std::uint32_t>(localX) * 2u;
            const std::uint16_t color = static_cast<std::uint16_t>(
                vram.readObjByte(regs.engine, address) |
                (static_cast<std::uint16_t>(
                     vram.readObjByte(regs.engine, address + 1u)) << 8));
            const bool opaque = (color & 0x8000u) != 0u;
            spritePixel(ctx, sx, isWindow, opaque,
                        static_cast<std::uint16_t>(color & 0x7FFFu), prio,
                        mosaic, kind, alpha);
        }
        return;
    }

    const ObjKind kind = spriteMode == 1u ? ObjKind::Semi : ObjKind::Normal;
    for (int sx = xStart; sx < xEnd; ++sx) {
        int localX = sx - xpos;
        if (hflip) localX = width - 1 - localX;
        std::uint32_t renderY = static_cast<std::uint32_t>(localY);
        if (vflip) renderY = static_cast<std::uint32_t>(height - 1 - localY);
        std::uint16_t color = 0u;
        bool opaque = false;
        if (hideWindow) {
            // OBJ window sprites still need colour index 0 transparency; the
            // tiled address is computed with the regular stride.
            if (oneDimensional) {
                const std::uint32_t wbase = (tileNumber * 32u) << boundaryShift;
                const std::uint32_t wrow =
                    static_cast<std::uint32_t>(width >> 3) * (depth8 ? 64u : 32u);
                opaque = resolveTiledTexel(vram, regs, attr0, attr2, true, wbase,
                                           wrow, colStride,
                                           static_cast<std::uint32_t>(localX),
                                           renderY, color);
            } else {
                opaque = resolveTiledTexel(vram, regs, attr0, attr2, true,
                                           tileNumber * 32u, 1024u, colStride,
                                           static_cast<std::uint32_t>(localX),
                                           renderY, color);
            }
        } else {
            opaque = resolveTiledTexel(vram, regs, attr0, attr2, false, base,
                                       rowStride, colStride,
                                       static_cast<std::uint32_t>(localX),
                                       renderY, color);
        }
        spritePixel(ctx, sx, isWindow, opaque, color, prio, mosaic, kind, 0u);
    }
}

void drawAffineSprite(SpriteContext& ctx, unsigned number, std::uint16_t attr0,
                      std::uint16_t attr1, std::uint16_t attr2, int width,
                      int height, int boundWidth, int boundHeight, int xpos,
                      bool isWindow, bool hideWindow) noexcept {
    const auto& regs = *ctx.regs;
    const auto& vram = *ctx.vram;
    const bool depth8 = (attr0 & 0x2000u) != 0u;
    const bool mosaic = (attr0 & 0x1000u) != 0u && !isWindow;
    const std::uint32_t tileNumber = attr2 & 0x03FFu;
    const std::uint8_t prio = static_cast<std::uint8_t>((attr2 >> 10) & 3u);
    const unsigned spriteMode = static_cast<unsigned>((attr0 >> 10) & 3u);

    const unsigned group = (attr1 >> 9) & 0x1Fu;
    const std::uint32_t rotBase = group * 32u;
    const std::int32_t pa = signExtend16(
        vram.oamHalfword(regs.engine, rotBase + 6u));
    const std::int32_t pb = signExtend16(
        vram.oamHalfword(regs.engine, rotBase + 14u));
    const std::int32_t pc = signExtend16(
        vram.oamHalfword(regs.engine, rotBase + 22u));
    const std::int32_t pd = signExtend16(
        vram.oamHalfword(regs.engine, rotBase + 30u));

    const int centerX = boundWidth >> 1;
    const int centerY = boundHeight >> 1;

    const int xStart = xpos < 0 ? 0 : xpos;
    const int xEnd = xpos + boundWidth > static_cast<int>(kScreenWidth)
                         ? static_cast<int>(kScreenWidth)
                         : xpos + boundWidth;
    if (xStart >= xEnd) {
        return;
    }

    const bool bitmap = spriteMode == 3u && !isWindow;
    const bool oneDimensional = (regs.dispCnt & 0x0010u) != 0u;
    const unsigned boundaryShift = (regs.dispCnt >> 20) & 3u;
    const std::uint32_t colStride = depth8 ? 64u : 32u;

    std::uint32_t base = 0u;
    std::uint32_t rowStride = 0u;
    std::uint32_t bmpBase = 0u;
    std::uint32_t bmpRowStride = 0u;
    std::uint8_t alpha = 0u;
    if (bitmap) {
        const unsigned alphaNibble = attr2 >> 12;
        if (alphaNibble == 0u) {
            return;
        }
        alpha = static_cast<std::uint8_t>(alphaNibble + 1u);
        const bool dimFlag = (regs.dispCnt & 0x0040u) != 0u;
        if (dimFlag && (regs.dispCnt & 0x0020u) != 0u) {
            return;
        }
        if (dimFlag) {
            bmpBase = tileNumber << (7u + ((regs.dispCnt >> 22) & 1u));
            bmpRowStride = static_cast<std::uint32_t>(width) * 2u;
        } else if ((regs.dispCnt & 0x0020u) != 0u) {
            bmpBase = ((tileNumber & 0x01Fu) << 4) + ((tileNumber & 0x3E0u) << 7);
            bmpRowStride = 512u;
        } else {
            bmpBase = ((tileNumber & 0x00Fu) << 4) + ((tileNumber & 0x3F0u) << 7);
            bmpRowStride = 256u;
        }
    } else {
        if (oneDimensional) {
            base = (tileNumber * 32u) << boundaryShift;
            rowStride = static_cast<std::uint32_t>(width >> 3) *
                        (depth8 ? 64u : 32u);
        } else {
            base = tileNumber * 32u;
            rowStride = 1024u;
        }
    }
    (void)number;

    const std::int32_t sampleLineY =
        mosaic ? static_cast<std::int32_t>(ctx.sampleY)
               : static_cast<std::int32_t>(ctx.y);
    int rowInBound = static_cast<int>((sampleLineY - (attr0 & 0xFF)) & 0xFF);
    if (mosaic && rowInBound >= boundHeight) {
        rowInBound = 0;
    }

    for (int sx = xStart; sx < xEnd; ++sx) {
        const int localX = sx - xpos;
        const std::int32_t relX = localX - centerX;
        const std::int32_t relY = rowInBound - centerY;
        const std::int32_t rotX =
            relX * pa + relY * pb + (static_cast<std::int32_t>(width) << 7);
        const std::int32_t rotY =
            relX * pc + relY * pd + (static_cast<std::int32_t>(height) << 7);
        if (static_cast<std::uint32_t>(rotX) >=
                (static_cast<std::uint32_t>(width) << 8) ||
            static_cast<std::uint32_t>(rotY) >=
                (static_cast<std::uint32_t>(height) << 8)) {
            continue;
        }
        const std::uint32_t texX = static_cast<std::uint32_t>(rotX) >> 8;
        const std::uint32_t texY = static_cast<std::uint32_t>(rotY) >> 8;
        if (bitmap) {
            const std::uint32_t address =
                bmpBase + texY * bmpRowStride + texX * 2u;
            const std::uint16_t color = static_cast<std::uint16_t>(
                vram.readObjByte(regs.engine, address) |
                (static_cast<std::uint16_t>(
                     vram.readObjByte(regs.engine, address + 1u)) << 8));
            const bool opaque = (color & 0x8000u) != 0u;
            spritePixel(ctx, sx, isWindow, opaque,
                        static_cast<std::uint16_t>(color & 0x7FFFu), prio,
                        mosaic, ObjKind::Bitmap, alpha);
        } else {
            std::uint16_t color = 0u;
            const bool opaque = resolveTiledTexel(
                vram, regs, attr0, attr2, isWindow || hideWindow, base,
                rowStride, colStride, texX, texY, color);
            const ObjKind kind = spriteMode == 1u ? ObjKind::Semi : ObjKind::Normal;
            spritePixel(ctx, sx, isWindow, opaque, color, prio, mosaic, kind, 0u);
        }
    }
}

void drawSpritesForLine(SpriteContext& ctx) noexcept {
    const auto& regs = *ctx.regs;
    const auto& vram = *ctx.vram;
    for (std::uint32_t i = 0u; i < kScreenWidth; ++i) {
        ctx.line[i] = ObjPixel{};
        ctx.window[i] = false;
    }
    if ((regs.dispCnt & 0x00001000u) == 0u) {
        return;  // OBJ display disabled: window sprites are not processed.
    }

    // Vertical mosaic sample line for sprites.
    const std::uint32_t objMosaicV = ((regs.mosaic >> 12) & 0xFu) + 1u;
    ctx.sampleY = ctx.y - (ctx.y % objMosaicV);

    for (unsigned number = 0u; number < 128u; ++number) {
        const std::uint32_t oamBase = number * 8u;
        const std::uint16_t attr0 = vram.oamHalfword(regs.engine, oamBase);
        const std::uint16_t attr1 = vram.oamHalfword(regs.engine, oamBase + 2u);
        const std::uint16_t attr2 = vram.oamHalfword(regs.engine, oamBase + 4u);

        const unsigned spriteType = (attr0 >> 8) & 3u;
        if (spriteType == 2u) {
            continue;
        }
        const bool isWindow = ((attr0 >> 10) & 3u) == 2u;
        const bool hideWindow = isWindow;
        const unsigned sizeParam =
            static_cast<unsigned>((attr0 >> 14) | ((attr1 & 0xC000u) >> 12));
        int width = kSpriteWidths[sizeParam];
        int height = kSpriteHeights[sizeParam];
        int boundWidth = width;
        int boundHeight = height;
        if (spriteType == 3u) {
            boundWidth <<= 1;
            boundHeight <<= 1;
        }
        const int rawY = attr0 & 0xFF;
        if (static_cast<int>((ctx.y - rawY) & 0xFFu) >= boundHeight) {
            continue;
        }
        const int xpos = signExtend9(attr1);
        if (xpos <= -boundWidth) {
            continue;
        }
        if ((spriteType & 1u) != 0u) {
            drawAffineSprite(ctx, number, attr0, attr1, attr2, width, height,
                             boundWidth, boundHeight, xpos, isWindow,
                             hideWindow);
        } else {
            drawNormalSprite(ctx, attr0, attr1, attr2, width, height,
                             xpos, isWindow, hideWindow);
        }
    }

    // Horizontal sprite mosaic post-pass.
    const std::uint32_t mosw = (regs.mosaic >> 8) & 0xFu;
    if (mosw != 0u) {
        std::uint32_t mosx = 0u;
        ObjPixel latch;
        for (std::uint32_t i = 0u; i < kScreenWidth; ++i) {
            const ObjPixel cur = ctx.line[i];
            bool take = false;
            if (mosx == 0u) {
                take = true;
            } else if (!cur.mosaic) {
                take = true;
            } else if (!latch.mosaic) {
                take = true;
            } else if (cur.prio < latch.prio) {
                take = true;
            }
            if (take) {
                latch = cur;
            }
            ctx.line[i] = latch;
            if (mosx == mosw) {
                mosx = 0u;
            } else {
                ++mosx;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Windows
// ---------------------------------------------------------------------------

bool windowLineActive(unsigned y, std::uint16_t winV) noexcept {
    const unsigned y1 = (winV >> 8) & 0xFFu;
    const unsigned y2 = winV & 0xFFu;
    if (y1 == y2) {
        return false;
    }
    if (y1 < y2) {
        return y >= y1 && y < y2;
    }
    return y >= y1 || y < y2;
}

void buildWindowMask(const Registers& regs, unsigned y, const bool* objWindow,
                     std::uint8_t* mask) noexcept {
    const bool anyWindow = (regs.dispCnt & 0xE000u) != 0u;
    if (!anyWindow) {
        for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
            mask[x] = 0x3Fu;
        }
        return;
    }
    for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
        mask[x] = static_cast<std::uint8_t>(regs.winOut & 0x3Fu);
    }
    if ((regs.dispCnt & 0x8000u) != 0u && objWindow != nullptr) {
        const std::uint8_t value = static_cast<std::uint8_t>((regs.winOut >> 8) & 0x3Fu);
        for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
            if (objWindow[x]) {
                mask[x] = value;
            }
        }
    }
    // Apply WIN1 first, then WIN0, so WIN0 takes priority where they overlap.
    for (unsigned w = 2u; w-- > 0u;) {
        const std::uint32_t enableBit = 0x2000u << w;  // WIN0 bit13, WIN1 bit14
        if ((regs.dispCnt & enableBit) == 0u) {
            continue;
        }
        if (!windowLineActive(y, regs.winV[w])) {
            continue;
        }
        const unsigned x1 = (regs.winH[w] >> 8) & 0xFFu;
        const unsigned x2 = regs.winH[w] & 0xFFu;
        const std::uint8_t value =
            static_cast<std::uint8_t>(w == 0u ? (regs.winIn & 0x3Fu)
                                              : ((regs.winIn >> 8) & 0x3Fu));
        bool xActive = x1 > x2;  // steady-state carry from previous scanline
        for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
            if (x == x2) {
                xActive = false;
            } else if (x == x1) {
                xActive = true;
            }
            if (xActive) {
                mask[x] = value;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Composition and effects
// ---------------------------------------------------------------------------

struct Candidate {
    std::uint16_t color = 0u;
    std::uint8_t flag = 0u;
    std::uint8_t key = 0xFFu;
    bool present = false;
};

void addCandidate(Candidate& top, Candidate& second, const Candidate& candidate) noexcept {
    if (!candidate.present) {
        return;
    }
    if (!top.present || candidate.key < top.key) {
        second = top;
        top = candidate;
    } else if (!second.present || candidate.key < second.key) {
        second = candidate;
    }
}

std::uint16_t applyEffects(std::uint16_t topColor, std::uint8_t topFlag,
                           std::uint16_t secondColor, std::uint8_t secondFlag,
                           const Registers& regs, std::uint8_t windowBits) noexcept {
    const std::uint16_t bldCnt = regs.bldCnt;
    std::uint32_t target2 = 0u;
    if ((secondFlag & 0x80u) != 0u) {
        target2 = 0x1000u;
    } else {
        target2 = static_cast<std::uint32_t>(secondFlag) << 8;
    }

    std::uint32_t effect = 0u;
    std::uint32_t eva = 0u;
    std::uint32_t evb = 0u;

    if ((topFlag & 0x80u) != 0u && (bldCnt & target2) != 0u) {
        // Semi-transparent tiled OBJ or a bitmap OBJ: alpha blend against the
        // selected second target.
        effect = 1u;
        if ((topFlag & 0x40u) != 0u) {
            eva = topFlag & 0x1Fu;
            evb = 16u - eva;
        } else {
            eva = regs.eva;
            evb = regs.evb;
        }
    } else {
        std::uint32_t firstTarget = topFlag;
        if ((firstTarget & 0x80u) != 0u) {
            firstTarget = 0x10u;
        } else if ((firstTarget & 0x40u) != 0u) {
            firstTarget = 0x01u;
        }
        if ((bldCnt & firstTarget) != 0u && (windowBits & 0x20u) != 0u) {
            effect = (bldCnt >> 6) & 3u;
            if (effect == 1u) {
                if ((bldCnt & target2) != 0u) {
                    eva = regs.eva;
                    evb = regs.evb;
                } else {
                    effect = 0u;
                }
            }
        }
    }

    switch (effect) {
    case 1u:
        return blendChannels(topColor, secondColor, eva, evb);
    case 2u:
        return brightenUp(topColor, regs.evy, 8u);
    case 3u:
        return brightenDown(topColor, regs.evy, 7u);
    default:
        return topColor;
    }
}

std::uint16_t applyMasterBrightness(std::uint16_t color,
                                    std::uint16_t masterBright) noexcept {
    const unsigned mode = (masterBright >> 14) & 3u;
    std::uint32_t factor = masterBright & 0x1Fu;
    if (factor > 16u) {
        factor = 16u;
    }
    if (mode == 1u) {
        return brightenUp(color, factor, 0u);
    }
    if (mode == 2u) {
        return brightenDown(color, factor, 15u);
    }
    return color;
}

}  // namespace

std::uint32_t Renderer::bgr555ToArgb(std::uint16_t bgr555) noexcept {
    const std::uint32_t r5 = bgr555 & 0x1Fu;
    const std::uint32_t g5 = (bgr555 >> 5) & 0x1Fu;
    const std::uint32_t b5 = (bgr555 >> 10) & 0x1Fu;
    const std::uint32_t r8 = (r5 << 3) | (r5 >> 2);
    const std::uint32_t g8 = (g5 << 3) | (g5 >> 2);
    const std::uint32_t b8 = (b5 << 3) | (b5 >> 2);
    return 0xFF000000u | (r8 << 16) | (g8 << 8) | b8;
}

void Renderer::render(const VideoMemory& vram, const DisplayController& display,
                      FrameBuffer& out) const noexcept {
    renderEngine(vram, display, kEngineA, out);
}

void Renderer::renderEngine(const VideoMemory& vram, const DisplayController& display,
                            unsigned engine, FrameBuffer& out) const noexcept {
    if (engine > kEngineB) {
        out.clear(FrameBuffer::kWhite);
        return;
    }

    Registers regs;
    regs.engine = engine;
    regs.dispCnt = display.readDispCnt(engine);
    const std::uint32_t displayMode = (regs.dispCnt >> 16) & 3u;
    const bool forcedBlank = (regs.dispCnt & 0x0080u) != 0u;
    if (forcedBlank || displayMode != 1u) {
        out.clear(FrameBuffer::kWhite);
        return;
    }
    regs.bgMode = regs.dispCnt & 7u;
    regs.mosaic = display.readMosaic(engine);
    regs.bldCnt = display.readBldCnt(engine);
    const std::uint16_t bldAlpha = display.readBldAlpha(engine);
    regs.eva = bldAlpha & 0x1Fu;
    if (regs.eva > 16u) regs.eva = 16u;
    regs.evb = (bldAlpha >> 8) & 0x1Fu;
    if (regs.evb > 16u) regs.evb = 16u;
    regs.evy = display.readBldY(engine) & 0x1Fu;
    if (regs.evy > 16u) regs.evy = 16u;
    regs.masterBright = display.readMasterBright(engine);
    regs.winIn = display.readWinIn(engine);
    regs.winOut = display.readWinOut(engine);
    for (unsigned w = 0u; w < 2u; ++w) {
        regs.winH[w] = display.readWinH(engine, w);
        regs.winV[w] = display.readWinV(engine, w);
    }

    // Per-scanline buffers. Kept on the stack in one block, reused for every
    // scanline; no heap allocation and no state carried between frames.
    BgPixel bgLines[4][kScreenWidth];
    ObjPixel objLine[kScreenWidth];
    bool objWindow[kScreenWidth];
    std::uint8_t windowMask[kScreenWidth];

    const std::uint16_t backdrop = vram.bgPaletteColor(engine, 0u);
    const std::uint8_t bgPriorities[4] = {
        static_cast<std::uint8_t>(display.readBgCnt(engine, 0u) & 3u),
        static_cast<std::uint8_t>(display.readBgCnt(engine, 1u) & 3u),
        static_cast<std::uint8_t>(display.readBgCnt(engine, 2u) & 3u),
        static_cast<std::uint8_t>(display.readBgCnt(engine, 3u) & 3u),
    };
    bool bgEnabled[4];
    for (unsigned bg = 0u; bg < 4u; ++bg) {
        bgEnabled[bg] = (regs.dispCnt & (0x0100u << bg)) != 0u;
    }

    for (unsigned y = 0u; y < kScreenHeight; ++y) {
        for (unsigned bg = 0u; bg < 4u; ++bg) {
            drawBackgroundLine(vram, display, regs, bg, y, bgLines[bg]);
        }

        SpriteContext ctx;
        ctx.vram = &vram;
        ctx.display = &display;
        ctx.regs = &regs;
        ctx.line = objLine;
        ctx.window = objWindow;
        ctx.y = y;
        drawSpritesForLine(ctx);

        buildWindowMask(regs, y, objWindow, windowMask);

        for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
            Candidate top;
            Candidate second;
            const std::uint8_t mask = windowMask[x];

            for (unsigned bg = 0u; bg < 4u; ++bg) {
                if (!bgEnabled[bg] || (mask & (1u << bg)) == 0u) {
                    continue;
                }
                if (!bgLines[bg][x].opaque) {
                    continue;
                }
                Candidate c;
                c.color = bgLines[bg][x].color;
                c.flag = static_cast<std::uint8_t>(1u << bg);
                c.key = static_cast<std::uint8_t>(bgPriorities[bg] * 8u + (bg + 1u));
                c.present = true;
                addCandidate(top, second, c);
            }

            if ((regs.dispCnt & 0x00001000u) != 0u &&
                (mask & 0x10u) != 0u && objLine[x].opaque) {
                Candidate c;
                c.color = objLine[x].color;
                c.key = static_cast<std::uint8_t>(objLine[x].prio * 8u);
                c.present = true;
                switch (objLine[x].kind) {
                case ObjKind::Normal:
                    c.flag = 0x10u;
                    break;
                case ObjKind::Semi:
                    c.flag = 0x80u;
                    break;
                case ObjKind::Bitmap:
                    c.flag = static_cast<std::uint8_t>(0xC0u | objLine[x].alpha);
                    break;
                }
                addCandidate(top, second, c);
            }

            Candidate back;
            back.color = backdrop;
            back.flag = 0x20u;
            back.key = 37u;
            back.present = true;
            addCandidate(top, second, back);

            if (!top.present) {
                out.at(x, y) = bgr555ToArgb(backdrop);
                continue;
            }
            if (!second.present) {
                second.color = 0u;
                second.flag = 0u;
            }
            const std::uint16_t result = applyEffects(
                top.color, top.flag, second.color, second.flag, regs, mask);
            const std::uint16_t finalColor =
                applyMasterBrightness(result, regs.masterBright);
            out.at(x, y) = bgr555ToArgb(finalColor);
        }
    }
}

}  // namespace duet::video
