#include "duet/system/touchscreen.h"

namespace duet::system {

void Touchscreen::reset() noexcept {
    active_ = false;
    x_ = 0u;
    y_ = 0u;
    pressure_ = 128u;
    xPressed_ = false;
    yPressed_ = false;
    debugPressed_ = false;
    hingeClosed_ = false;
    selected_ = false;
    commandActive_ = false;
    control_ = 0u;
    conversion_ = 0u;
    responsePos_ = 0u;
}

void Touchscreen::setTouch(bool active, std::uint16_t x, std::uint16_t y,
                           std::uint8_t pressure) noexcept {
    active_ = active;
    if (x > 255u) x = 255u;
    if (y > 191u) y = 191u;
    x_ = x;
    y_ = y;
    if (pressure == 0u) pressure = 1u;
    pressure_ = pressure;
}

void Touchscreen::setChipSelect(bool selected) noexcept {
    if (selected_ == selected) {
        return;
    }
    selected_ = selected;
    if (!selected_) {
        // A TSC2046 expects a fresh command after chip select goes high.
        commandActive_ = false;
        responsePos_ = 0u;
        conversion_ = 0u;
    }
}

std::uint16_t Touchscreen::convert(std::uint8_t control) const noexcept {
    const unsigned channel = (control >> 4) & 0x7u;
    const bool singleEnded = (control & 0x04u) != 0u;
    std::uint16_t value = 0xFFFu;

    // The TSC2046 only supports differential measurement on the touch
    // channels (Y, Z1, Z2, X); other differential selections return full-scale.
    switch (channel) {
    case 0u:  // Temperature 0 (not modelled)
    case 7u:  // Temperature 1 (not modelled)
        value = 0u;
        break;
    case 1u:  // Y
        value = active_ ? static_cast<std::uint16_t>(y_ << 4) : 0xFFFu;
        break;
    case 2u:  // Battery is grounded on the DS
        value = 0u;
        break;
    case 3u:  // Z1
    case 4u:  // Z2
        if (active_) {
            std::uint32_t base = active_ ? static_cast<std::uint32_t>(x_) << 4 : 0u;
            if (base < 0x100u) base = 0x100u;
            if (channel == 3u) {
                value = static_cast<std::uint16_t>(base);
            } else {
                const std::uint32_t span = 0xFFFu - base;
                const std::uint32_t light = 256u - pressure_;
                value = static_cast<std::uint16_t>(base + (span * light) / 255u);
            }
        } else {
            value = 0xFFFu;
        }
        break;
    case 5u:  // X
        value = active_ ? static_cast<std::uint16_t>(x_ << 4) : 0x000u;
        break;
    case 6u:  // AUX input (microphone): silent mid-scale when not captured
        value = singleEnded ? 0x800u : 0xFFFu;
        break;
    default:
        value = 0xFFFu;
        break;
    }

    if ((control & 0x08u) != 0u) {
        // 8-bit conversion returns the top eight bits in the same reply
        // framing (result bits 11..4), with the low nibble zero.
        value = static_cast<std::uint16_t>(value & 0xFF0u);
    }
    return value;
}

std::uint8_t Touchscreen::transfer(std::uint8_t out) noexcept {
    if (!selected_) {
        return 0xFFu;
    }

    // The reply byte for this transfer is determined by the state before the
    // byte is processed, so a new command written after the first reply byte
    // still clocks out the remaining reply bits during its own eight clocks.
    std::uint8_t reply = 0u;
    if (commandActive_) {
        if (responsePos_ == 0u) {
            reply = static_cast<std::uint8_t>((conversion_ >> 5) & 0x7Fu);
        } else if (responsePos_ == 1u) {
            reply = static_cast<std::uint8_t>((conversion_ << 3) & 0xFFu);
        }
    }

    if ((out & 0x80u) != 0u) {
        control_ = out;
        conversion_ = convert(control_);
        commandActive_ = true;
        responsePos_ = 0u;
    } else if (commandActive_ && responsePos_ < 2u) {
        ++responsePos_;
    }
    return reply;
}

void Touchscreen::setExtraButtons(bool xPressed, bool yPressed,
                                  bool debugPressed,
                                  bool hingeClosed) noexcept {
    xPressed_ = xPressed;
    yPressed_ = yPressed;
    debugPressed_ = debugPressed;
    hingeClosed_ = hingeClosed;
}

bool Touchscreen::penDown() const noexcept {
    if (!active_) {
        return false;
    }
    const unsigned mode = control_ & 0x03u;
    return mode == 0u || mode == 2u;
}

std::uint16_t Touchscreen::extKeyIn() const noexcept {
    std::uint16_t value = kExtKeyInIdleValue;
    if (xPressed_) {
        value = static_cast<std::uint16_t>(value & ~kExtKeyInXMask);
    }
    if (yPressed_) {
        value = static_cast<std::uint16_t>(value & ~kExtKeyInYMask);
    }
    if (debugPressed_) {
        value = static_cast<std::uint16_t>(value & ~kExtKeyInDebugMask);
    }
    if (penDown()) {
        value = static_cast<std::uint16_t>(value & ~kExtKeyInPenDownMask);
    }
    if (hingeClosed_) {
        value = static_cast<std::uint16_t>(value | kExtKeyInHingeMask);
    }
    return value;
}

}  // namespace duet::system
