#include "duet/cart/cartridge.h"

#include <limits>

namespace duet::cart {

void RomImage::setImage(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size == 0u ||
        size > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
        clear();
        return;
    }
    data_ = data;
    size_ = size;
}

void RomImage::clear() noexcept {
    data_ = nullptr;
    size_ = 0u;
}

std::uint32_t RomImage::size() const noexcept {
    return static_cast<std::uint32_t>(size_);
}

std::uint8_t RomImage::readByte(std::uint32_t offset) const noexcept {
    if (data_ == nullptr || static_cast<std::size_t>(offset) >= size_) {
        return 0xFFu;
    }
    return data_[offset];
}

std::uint8_t RomImage::headerByte(std::uint32_t offset) const noexcept {
    return readByte(offset);
}

std::uint32_t RomImage::chipId() const noexcept {
    if (data_ == nullptr || size_ < 0x64u) {
        return 0xFFFFFFFFu;
    }
    return static_cast<std::uint32_t>(data_[0x60u]) |
           (static_cast<std::uint32_t>(data_[0x61u]) << 8) |
           (static_cast<std::uint32_t>(data_[0x62u]) << 16) |
           (static_cast<std::uint32_t>(data_[0x63u]) << 24);
}

std::uint32_t RomImage::gameCode() const noexcept {
    return static_cast<std::uint32_t>(readByte(0x0Cu)) |
           (static_cast<std::uint32_t>(readByte(0x0Du)) << 8) |
           (static_cast<std::uint32_t>(readByte(0x0Eu)) << 16) |
           (static_cast<std::uint32_t>(readByte(0x0Fu)) << 24);
}

}  // namespace duet::cart
