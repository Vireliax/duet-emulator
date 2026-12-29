#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace duet::video {

// A completed 256x192 display frame in 32-bit ARGB8888 format. Each pixel is
// stored as a host uint32_t with the layout 0xAARRGGBB (alpha always 0xFF).
// On a little-endian host the bytes in memory are B, G, R, A. The Android
// presentation adapter converts this to the memory layout of an Android
// ARGB_8888 Bitmap while copying; the platform-neutral core never includes
// Android headers.
//
// The buffer is owned and reused by the emulator core. A FrameSink receives a
// const reference to that buffer and must consume it before returning (or copy
// it itself); the core does not allocate a new buffer per frame.
class FrameBuffer {
public:
    static constexpr std::uint32_t kWidth = 256u;
    static constexpr std::uint32_t kHeight = 192u;
    static constexpr std::size_t kPixelCount =
        static_cast<std::size_t>(kWidth) * kHeight;
    static constexpr std::uint32_t kOpaque = 0xFF000000u;
    static constexpr std::uint32_t kWhite = 0xFFFFFFFFu;

    using Pixel = std::uint32_t;

    FrameBuffer() noexcept : pixels_(std::make_unique<Pixel[]>(kPixelCount)) {
        clear(kWhite);
    }

    Pixel* data() noexcept { return pixels_.get(); }
    const Pixel* data() const noexcept { return pixels_.get(); }
    std::size_t size() const noexcept { return kPixelCount; }

    Pixel& at(std::uint32_t x, std::uint32_t y) noexcept {
        return pixels_[static_cast<std::size_t>(y) * kWidth + x];
    }
    const Pixel& at(std::uint32_t x, std::uint32_t y) const noexcept {
        return pixels_[static_cast<std::size_t>(y) * kWidth + x];
    }

    void clear(Pixel color) noexcept {
        for (std::size_t i = 0u; i < kPixelCount; ++i) {
            pixels_[i] = color;
        }
    }

private:
    std::unique_ptr<Pixel[]> pixels_;
};

// Receives completed frames from the core. The core calls onFrame() from
// Machine::stepMasterCycle() at the start of VBlank (line 192, dot 0) after
// rendering into its single persistent FrameBuffer. Implementations run
// synchronously on the emulator thread and must not retain the reference.
class FrameSink {
public:
    virtual ~FrameSink() = default;
    virtual void onFrame(const FrameBuffer& frame) = 0;
};

}  // namespace duet::video
