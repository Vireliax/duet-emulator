#include "duet/system/powerman.h"

namespace duet::system {

Powerman::Powerman(ConsoleModel model) noexcept : model_(model) {}

void Powerman::resetProtocol() noexcept {
    haveIndex_ = false;
    readMode_ = false;
    address_ = 0u;
}

void Powerman::reset() noexcept {
    selected_ = false;
    resetProtocol();
    reg0_ = 0u;
    reg2_ = 0u;
    reg3_ = 0u;
    reg4_ = 0u;
}

void Powerman::setChipSelect(bool selected) noexcept {
    if (selected_ == selected) {
        return;
    }
    selected_ = selected;
    // Deselecting ends the transaction; the next selected byte is an index.
    resetProtocol();
}

unsigned Powerman::mirrorIndex(unsigned index) const noexcept {
    const unsigned i = index & 0x7Fu;
    if (model_ == ConsoleModel::OldDs) {
        return i & 0x03u;
    }
    if (i <= 4u) {
        return i;
    }
    if (i <= 7u) {
        return 4u;
    }
    const unsigned mirrored = i & 0x07u;
    return mirrored <= 4u ? mirrored : 4u;
}

std::uint8_t Powerman::readRegister(unsigned index) const noexcept {
    switch (mirrorIndex(index)) {
    case 0u: {
        std::uint8_t value = reg0_ & 0x7Fu;
        if (model_ == ConsoleModel::DsLite) {
            value = static_cast<std::uint8_t>(value & ~0x02u);
        }
        return value;
    }
    case 1u:
        return batteryLow_ ? 0x01u : 0x00u;
    case 2u:
        return reg2_ & 0x01u;
    case 3u:
        return reg3_ & 0x03u;
    case 4u: {
        if (model_ == ConsoleModel::OldDs) {
            return 0u;
        }
        std::uint8_t value = static_cast<std::uint8_t>(reg4_ & 0x07u);
        if (externalPower_) {
            value = static_cast<std::uint8_t>(value | 0x08u);
            if ((reg4_ & 0x04u) != 0u) {
                value = static_cast<std::uint8_t>((value & ~0x03u) | 0x03u);
            }
        }
        return static_cast<std::uint8_t>(value | 0x40u);
    }
    default:
        return 0u;
    }
}

void Powerman::writeRegister(unsigned index, std::uint8_t value) noexcept {
    switch (mirrorIndex(index)) {
    case 0u: {
        std::uint8_t next = value & 0x7Fu;
        if (model_ == ConsoleModel::DsLite) {
            next = static_cast<std::uint8_t>(next & ~0x02u);
        }
        reg0_ = next;
        break;
    }
    case 1u:
        // Battery status is read-only.
        break;
    case 2u:
        reg2_ = static_cast<std::uint8_t>(value & 0x01u);
        break;
    case 3u:
        reg3_ = static_cast<std::uint8_t>(value & 0x03u);
        break;
    case 4u:
        if (model_ == ConsoleModel::DsLite) {
            // Bit 3 (external power) and bits 4-7 are read-only.
            reg4_ = static_cast<std::uint8_t>(value & 0x07u);
        }
        break;
    default:
        break;
    }
}

unsigned Powerman::brightness() const noexcept {
    if (model_ == ConsoleModel::OldDs) {
        return 0u;
    }
    if ((reg4_ & 0x04u) != 0u && externalPower_) {
        return 3u;
    }
    return reg4_ & 0x03u;
}

std::uint8_t Powerman::transfer(std::uint8_t out) noexcept {
    if (!selected_) {
        return 0xFFu;
    }
    if (!haveIndex_) {
        haveIndex_ = true;
        readMode_ = (out & 0x80u) != 0u;
        address_ = out & 0x7Fu;
        return 0xFFu;
    }
    if (readMode_) {
        const std::uint8_t value = readRegister(address_);
        address_ = (address_ + 1u) & 0x7Fu;
        return value;
    }
    writeRegister(address_, out);
    address_ = (address_ + 1u) & 0x7Fu;
    return 0xFFu;
}

}  // namespace duet::system
