#pragma once

#include <cstdint>

namespace duet::system {

// TSC2046-compatible DS touchscreen controller attached to the ARM7 SPI host
// (SPICNT device 2). Coordinates are supplied by the host as DS screen pixels
// (X 0..255, Y 0..191); the controller converts them to 12-bit ADC values with
// four fractional bits (X = pixel << 4, Y = pixel << 4), matching the scaling
// expected by DS firmware calibration data. When released the controller
// reports X = 0x000, Y = 0xFFF and Z1/Z2 = 0xFFF, as documented for the part.
//
// SPI protocol (MSB first): a byte with bit 7 set starts a conversion. Bits
// 6:4 select the channel (0 temperature 0, 1 Y, 2 battery, 3 Z1, 4 Z2, 5 X,
// 6 AUX/microphone, 7 temperature 1), bit 3 selects 8-bit conversion instead
// of 12-bit, bit 2 selects single-ended reference, and bits 1:0 select the
// power-down mode (0 and 2 enable /PENIRQ and therefore EXTKEYIN bit 6).
// Each following byte clocks out the reply: one leading zero bit, the result
// MSB first, then zeros. Byte 0 returns result bits 11..5 in bits 6..0 and
// byte 1 returns result bits 4..0 in bits 7..3.
//
// Chip select is controlled by the SPI host. Deselecting the part ends the
// current command/reply sequence; a new command is required after reselecting.
// The controller is deliberately simple: there is no analogue settling or
// pen-debounce delay, and temperature channels read zero.
class Touchscreen {
public:
    static constexpr unsigned kSpiDevice = 2u;
    static constexpr std::uint32_t kExtKeyInAddress = 0x04000136u;
    static constexpr std::uint16_t kExtKeyInIdleValue = 0x007Fu;
    static constexpr std::uint16_t kExtKeyInXMask = 0x0001u;
    static constexpr std::uint16_t kExtKeyInYMask = 0x0002u;
    static constexpr std::uint16_t kExtKeyInDebugMask = 0x0008u;
    static constexpr std::uint16_t kExtKeyInPenDownMask = 0x0040u;
    static constexpr std::uint16_t kExtKeyInHingeMask = 0x0080u;

    Touchscreen() noexcept = default;

    // Clears touch state, chip select and the command/reply state machine.
    void reset() noexcept;

    // Host input. Coordinates are clamped to the 256x192 DS screen. Pressure
    // is a 1..255 contact-strength value used only for the Z2 reading (Z1 is
    // derived from X); zero is treated as the minimum contact strength.
    void setTouch(bool active, std::uint16_t x, std::uint16_t y,
                  std::uint8_t pressure = 128u) noexcept;

    // EXTKEYIN host inputs (independent from the GBA KEYINPUT buttons). X, Y
    // and DEBUG are active-high host press flags; the register reports them
    // active-low. Hinge closed sets bit 7 of EXTKEYIN.
    void setXButton(bool pressed) noexcept { xPressed_ = pressed; }
    void setYButton(bool pressed) noexcept { yPressed_ = pressed; }
    void setDebugButton(bool pressed) noexcept { debugPressed_ = pressed; }
    void setHingeClosed(bool closed) noexcept { hingeClosed_ = closed; }
    void setExtraButtons(bool xPressed, bool yPressed, bool debugPressed,
                         bool hingeClosed) noexcept;
    bool xButtonPressed() const noexcept { return xPressed_; }
    bool yButtonPressed() const noexcept { return yPressed_; }
    bool debugButtonPressed() const noexcept { return debugPressed_; }
    bool hingeClosed() const noexcept { return hingeClosed_; }

    bool touchActive() const noexcept { return active_; }
    std::uint16_t touchX() const noexcept { return x_; }
    std::uint16_t touchY() const noexcept { return y_; }
    std::uint8_t touchPressure() const noexcept { return pressure_; }

    // SPI chip-select line (active low on the part).
    void setChipSelect(bool selected) noexcept;
    bool chipSelected() const noexcept { return selected_; }

    // Exchanges one byte while selected and returns the byte clocked out on
    // MISO during the same eight clocks.
    std::uint8_t transfer(std::uint8_t out) noexcept;

    // /PENIRQ is asserted while the panel is touched and the controller's
    // power-down mode keeps the pen interrupt enabled (modes 0 and 2).
    bool penDown() const noexcept;

    // EXTKEYIN (0x04000136, ARM7 read-only): bit 0 X button, bit 1 Y button,
    // bit 2 set, bit 3 DEBUG, bits 4-5 set, bit 6 pen down (0 = pressed or
    // disabled), bit 7 hinge (0 = open, 1 = closed).
    std::uint16_t extKeyIn() const noexcept;

    std::uint8_t controlByte() const noexcept { return control_; }
    bool conversionPending() const noexcept { return commandActive_; }

private:
    std::uint16_t convert(std::uint8_t control) const noexcept;

    bool active_ = false;
    std::uint16_t x_ = 0u;
    std::uint16_t y_ = 0u;
    std::uint8_t pressure_ = 128u;
    bool xPressed_ = false;
    bool yPressed_ = false;
    bool debugPressed_ = false;
    bool hingeClosed_ = false;

    bool selected_ = false;
    bool commandActive_ = false;
    std::uint8_t control_ = 0u;
    std::uint16_t conversion_ = 0u;
    std::uint8_t responsePos_ = 0u;
};

}  // namespace duet::system
