#include "duet/video/renderer.h"

namespace duet::video {

namespace {

constexpr std::uint32_t kScreenWidth = FrameBuffer::kWidth;
constexpr std::uint32_t kScreenHeight = FrameBuffer::kHeight;

// BG modes and which layers are text layers in each mode (NDS GBATEK):
//   mode 0: BG0-3 text
//   mode 1: BG0-2 text, BG3 affine
//   mode 2: BG0-1 text, BG2-3 affine
//   mode 3: BG0-2 text, BG3 extended
//   mode 4: BG0-1 text, BG2 affine, BG3 extended
//   mode 5: BG0-1 text, BG2-3 extended
//   mode 6: BG0 3D/BG2 large bitmap; mode 7 reserved
bool isTextLayer(unsigned bgMode, unsigned bg) noexcept {
    switch (bgMode) {
    case 0u:
        return bg <= 3u;
    case 1u:
    case 3u:
        return bg <= 2u;
    case 2u:
    case 4u:
    case 5u:
        return bg <= 1u;
    default:
        return false;
    }
}

std::int32_t signExtend9(std::uint32_t value) noexcept {
    const std::uint32_t masked = value & 0x1FFu;
    return (masked & 0x100u) != 0u
               ? static_cast<std::int32_t>(masked) - 0x200
               : static_cast<std::int32_t>(masked);
}

void drawTextBackground(const VideoMemory& vram, const DisplayController& display,
                        FrameBuffer& out, unsigned bg, std::uint16_t bgCnt,
                        std::uint32_t dispCnt) noexcept {
    const std::uint32_t charBase =
        ((dispCnt >> 24) & 7u) * 0x10000u +
        (static_cast<std::uint32_t>(bgCnt >> 2) & 0xFu) * 0x4000u;
    const std::uint32_t screenBase =
        ((dispCnt >> 27) & 7u) * 0x10000u +
        (static_cast<std::uint32_t>(bgCnt >> 8) & 0x1Fu) * 0x800u;

    const std::uint32_t hofs = display.readBgHOffset(Renderer::kEngineA, bg) & 0x1FFu;
    const std::uint32_t vofs = display.readBgVOffset(Renderer::kEngineA, bg) & 0x1FFu;
    const bool depth8 = (bgCnt & 0x0080u) != 0u;
    const unsigned size = static_cast<unsigned>((bgCnt >> 14) & 3u);
    const bool wide = (size & 1u) != 0u;
    const bool tall = (size & 2u) != 0u;
    const std::uint32_t xMask = wide ? 0x1FFu : 0xFFu;
    const std::uint32_t yMask = tall ? 0x1FFu : 0xFFu;

    for (std::uint32_t y = 0u; y < kScreenHeight; ++y) {
        const std::uint32_t sy = (vofs + y) & yMask;
        const std::uint32_t blockY = tall ? ((sy >> 8) & 1u) : 0u;
        const std::uint32_t tileY = (sy & 0xFFu) >> 3;
        const std::uint32_t pixelY = sy & 7u;

        for (std::uint32_t x = 0u; x < kScreenWidth; ++x) {
            const std::uint32_t sx = (hofs + x) & xMask;
            const std::uint32_t blockX = wide ? ((sx >> 8) & 1u) : 0u;
            const std::uint32_t blockIndex = blockY * (wide ? 2u : 1u) + blockX;
            const std::uint32_t tileX = (sx & 0xFFu) >> 3;
            const std::uint32_t pixelX = sx & 7u;

            const std::uint32_t mapOffset =
                screenBase + blockIndex * 0x800u + tileY * 64u + tileX * 2u;
            const std::uint16_t entry = static_cast<std::uint16_t>(
                vram.readBgByte(VideoMemory::kEngineA, mapOffset) |
                (static_cast<std::uint16_t>(
                     vram.readBgByte(VideoMemory::kEngineA, mapOffset + 1u)) << 8));

            const std::uint32_t tileNumber = entry & 0x03FFu;
            const bool hflip = (entry & 0x0400u) != 0u;
            const bool vflip = (entry & 0x0800u) != 0u;
            const std::uint32_t tilePixelX = hflip ? (7u - pixelX) : pixelX;
            const std::uint32_t tilePixelY = vflip ? (7u - pixelY) : pixelY;

            std::uint8_t colorIndex = 0u;
            std::uint32_t paletteIndex = 0u;
            if (depth8) {
                const std::uint32_t tileAddress =
                    charBase + tileNumber * 64u + tilePixelY * 8u + tilePixelX;
                colorIndex = vram.readBgByte(VideoMemory::kEngineA, tileAddress);
                paletteIndex = colorIndex;
            } else {
                const std::uint32_t tileAddress =
                    charBase + tileNumber * 32u + tilePixelY * 4u + (tilePixelX >> 1);
                const std::uint8_t packed =
                    vram.readBgByte(VideoMemory::kEngineA, tileAddress);
                colorIndex = static_cast<std::uint8_t>(
                    (tilePixelX & 1u) != 0u ? (packed >> 4) : (packed & 0x0Fu));
                paletteIndex = static_cast<std::uint32_t>((entry >> 12) & 0x0Fu) * 16u +
                               colorIndex;
            }
            if (colorIndex != 0u) {
                out.at(x, y) = Renderer::bgr555ToArgb(
                    vram.bgPaletteColor(VideoMemory::kEngineA, paletteIndex));
            }
        }
    }
}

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

void drawNormalSprite(const VideoMemory& vram, const DisplayController& display,
                      FrameBuffer& out, unsigned index, std::uint32_t dispCnt,
                      std::uint16_t attr0, std::uint16_t attr1,
                      std::uint16_t attr2) noexcept {
    const unsigned spriteType = (attr0 >> 8) & 3u;
    if (spriteType != 0u) {
        return;  // Disabled, affine, or double-size affine OBJ: deferred.
    }
    const unsigned spriteMode = (attr0 >> 10) & 3u;
    if (spriteMode != 0u) {
        return;  // Semi-transparent, OBJ window, and bitmap OBJ: deferred.
    }
    (void)index;
    (void)display;

    const unsigned shape = (attr0 >> 14) & 3u;
    if (shape == 3u) {
        return;  // Prohibited shape.
    }
    const unsigned size = (attr1 >> 14) & 3u;
    const unsigned sizeIndex = (size << 2) | shape;
    const int width = kSpriteWidths[sizeIndex];
    const int height = kSpriteHeights[sizeIndex];

    const int spriteY = static_cast<int>(attr0 & 0xFFu);
    const int spriteX = signExtend9(attr1);
    const bool depth8 = (attr0 & 0x2000u) != 0u;
    const bool hflip = (attr1 & 0x1000u) != 0u;
    const bool vflip = (attr1 & 0x2000u) != 0u;
    const std::uint32_t tileNumber = attr2 & 0x03FFu;
    const std::uint32_t paletteBank = (attr2 >> 12) & 0x0Fu;
    const bool oneDimensional = (dispCnt & 0x0010u) != 0u;
    const unsigned boundaryShift = static_cast<unsigned>((dispCnt >> 20) & 3u);

    const int xStart = spriteX < 0 ? 0 : spriteX;
    const int xEnd = spriteX + width > 256 ? 256 : spriteX + width;
    if (xStart >= xEnd) {
        return;
    }

    for (int screenY = 0; screenY < 192; ++screenY) {
        const int row = (screenY - spriteY) & 0xFF;
        if (row >= height) {
            continue;
        }
        const int localY = vflip ? (height - 1 - row) : row;
        const std::uint32_t tileRow = static_cast<std::uint32_t>(localY >> 3);
        const std::uint32_t pixelY = static_cast<std::uint32_t>(localY & 7);

        for (int screenX = xStart; screenX < xEnd; ++screenX) {
            int localX = screenX - spriteX;
            if (hflip) {
                localX = width - 1 - localX;
            }
            const std::uint32_t tileCol = static_cast<std::uint32_t>(localX >> 3);
            const std::uint32_t pixelX = static_cast<std::uint32_t>(localX & 7);

            std::uint32_t byteAddress = 0u;
            if (oneDimensional) {
                const std::uint32_t baseUnits =
                    (tileNumber << boundaryShift) +
                    ((tileRow * static_cast<std::uint32_t>(width >> 3))
                     << (depth8 ? 1u : 0u));
                byteAddress =
                    baseUnits * 32u + tileCol * (depth8 ? 64u : 32u) +
                    pixelY * (depth8 ? 8u : 4u) + (depth8 ? pixelX : (pixelX >> 1));
            } else {
                const std::uint32_t baseUnits =
                    tileNumber + tileRow * 32u;
                byteAddress =
                    baseUnits * 32u + tileCol * (depth8 ? 64u : 32u) +
                    pixelY * (depth8 ? 8u : 4u) + (depth8 ? pixelX : (pixelX >> 1));
            }

            const std::uint8_t packed =
                vram.readObjByte(VideoMemory::kEngineA, byteAddress);
            std::uint8_t colorIndex = 0u;
            std::uint32_t paletteIndex = 0u;
            if (depth8) {
                colorIndex = packed;
                paletteIndex = colorIndex;
            } else {
                colorIndex = static_cast<std::uint8_t>(
                    (pixelX & 1u) != 0u ? (packed >> 4) : (packed & 0x0Fu));
                paletteIndex = paletteBank * 16u + colorIndex;
            }
            if (colorIndex != 0u) {
                out.at(static_cast<std::uint32_t>(screenX),
                       static_cast<std::uint32_t>(screenY)) =
                    Renderer::bgr555ToArgb(
                        vram.objPaletteColor(VideoMemory::kEngineA, paletteIndex));
            }
        }
    }
}

void drawSpritePriority(const VideoMemory& vram, const DisplayController& display,
                        FrameBuffer& out, std::uint32_t dispCnt,
                        unsigned priority) noexcept {
    for (int index = 127; index >= 0; --index) {
        const std::uint32_t base = static_cast<std::uint32_t>(index) * 8u;
        const std::uint16_t attr0 = vram.oamHalfword(VideoMemory::kEngineA, base);
        const std::uint16_t attr1 = vram.oamHalfword(VideoMemory::kEngineA, base + 2u);
        const std::uint16_t attr2 = vram.oamHalfword(VideoMemory::kEngineA, base + 4u);
        if (((attr2 >> 10) & 3u) != priority) {
            continue;
        }
        drawNormalSprite(vram, display, out, static_cast<unsigned>(index),
                         dispCnt, attr0, attr1, attr2);
    }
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
    const std::uint32_t dispCnt = display.readDispCnt(kEngineA);
    const std::uint32_t displayMode = (dispCnt >> 16) & 3u;
    const bool forcedBlank = (dispCnt & 0x0080u) != 0u;
    if (forcedBlank || displayMode != 1u) {
        out.clear(FrameBuffer::kWhite);
        return;
    }

    const std::uint32_t backdrop =
        bgr555ToArgb(vram.bgPaletteColor(VideoMemory::kEngineA, 0u));
    out.clear(backdrop);

    const unsigned bgMode = static_cast<unsigned>(dispCnt & 7u);
    const bool bg0Is3d = (dispCnt & 0x0008u) != 0u;
    for (int priority = 3; priority >= 0; --priority) {
        for (int bg = 3; bg >= 0; --bg) {
            const unsigned bgIndex = static_cast<unsigned>(bg);
            if ((dispCnt & (0x0100u << bgIndex)) == 0u) {
                continue;
            }
            if (bgIndex == 0u && bg0Is3d) {
                continue;
            }
            if (!isTextLayer(bgMode, bgIndex)) {
                continue;
            }
            const std::uint16_t bgCnt =
                display.readBgCnt(kEngineA, bgIndex);
            if (static_cast<int>(bgCnt & 3u) != priority) {
                continue;
            }
            drawTextBackground(vram, display, out, bgIndex, bgCnt, dispCnt);
        }

        if ((dispCnt & 0x1000u) != 0u) {
            drawSpritePriority(vram, display, out, dispCnt,
                               static_cast<unsigned>(priority));
        }
    }
}

}  // namespace duet::video
