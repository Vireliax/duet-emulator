#pragma once

#include <cstdint>

#include "duet/firmware/firmware.h"
#include "duet/system/powerman.h"
#include "duet/system/touchscreen.h"

namespace duet::system {

// Original DS SPI host (ARM7 only) exposing the power-management device
// (device 0), the user-supplied firmware flash (device 1) and the
// TSC2046-compatible touchscreen controller (device 2).
//
// Registers:
//   0x040001C0 SPICNT   16-bit, write mask 0xCF03 (bit 7 is live busy)
//   0x040001C2 SPIDATA   8-bit
//
// SPICNT bits: 0-1 baud, 7 busy, 8-9 device (0 Powerman, 1 Firmware,
// 2 Touchscreen, 3 Reserved), 10 16-bit-bug flag, 11 CS hold, 14 IRQ enable,
// 15 transfer enable. Absent devices and a missing firmware image return 0xFF
// and accept writes as no-ops.
//
// A write to SPIDATA while enabled and idle starts one byte exchange. The
// transfer completes in tick() after 64 << baud master cycles, clears bit 7,
// releases chip select unless hold is set, and raises ARM7 IRQ bit 23 when
// SPICNT bit 14 is set. SPIDATA writes while disabled or busy are ignored.
class SpiController {
public:
    static constexpr std::uint32_t kSpiCntAddress = 0x040001C0u;
    static constexpr std::uint32_t kSpiDataAddress = 0x040001C2u;
    static constexpr std::uint16_t kSpiCntWriteMask = 0xCF03u;
    static constexpr std::uint16_t kSpiCntBusy = 0x0080u;
    static constexpr std::uint16_t kSpiCntEnable = 0x8000u;
    static constexpr unsigned kPowermanDevice = Powerman::kSpiDevice;
    static constexpr unsigned kFirmwareDevice = 1u;
    static constexpr unsigned kTouchscreenDevice = Touchscreen::kSpiDevice;
    static constexpr unsigned kIrqBit = 23u;

    using IrqCallback = void (*)(void* context);

    SpiController() noexcept = default;
    SpiController(const SpiController&) = delete;
    SpiController& operator=(const SpiController&) = delete;
    SpiController(SpiController&&) = delete;
    SpiController& operator=(SpiController&&) = delete;

    // Non-owning pointer. Attaching releases any chip select held on the
    // previously attached powerman device but does not alter its registers.
    void attachPowerman(Powerman* powerman) noexcept;
    Powerman* powerman() const noexcept { return powerman_; }

    // Non-owning pointer. Attaching releases any chip select held on the
    // previously attached firmware but does not alter either flash image.
    void attachFirmware(firmware::Firmware* firmware) noexcept;
    firmware::Firmware* firmware() const noexcept { return firmware_; }

    // Non-owning pointer. Attaching releases any chip select held on the
    // previously attached touchscreen but does not alter touch state.
    void attachTouchscreen(Touchscreen* touchscreen) noexcept;
    Touchscreen* touchscreen() const noexcept { return touchscreen_; }

    void attachIrq(IrqCallback callback, void* context) noexcept;

    // Resets host registers/protocol and the attached flash protocol state
    // (deselect, WEL=0, leave deep power-down). Flash contents are kept.
    void reset() noexcept;

    // Advances the SPI clock timeline to the given master cycle.
    void tick(std::uint64_t cycle) noexcept;

    std::uint16_t readSpiCnt() const noexcept {
        return static_cast<std::uint16_t>(cnt_ | (busy_ ? kSpiCntBusy : 0u));
    }
    void writeSpiCnt(std::uint16_t value) noexcept;

    std::uint8_t readSpiData() const noexcept;
    void writeSpiData(std::uint8_t value) noexcept;

    bool busy() const noexcept { return busy_; }
    unsigned device() const noexcept { return (cnt_ >> 8) & 0x3u; }
    bool powermanSelected() const noexcept { return powermanSelected_; }
    bool firmwareSelected() const noexcept { return firmwareSelected_; }
    bool touchscreenSelected() const noexcept { return touchscreenSelected_; }

private:
    void releasePowerman() noexcept;
    void releaseFirmware() noexcept;
    void releaseTouchscreen() noexcept;

    Powerman* powerman_ = nullptr;
    firmware::Firmware* firmware_ = nullptr;
    Touchscreen* touchscreen_ = nullptr;
    IrqCallback irqCallback_ = nullptr;
    void* irqContext_ = nullptr;

    std::uint16_t cnt_ = 0u;
    bool busy_ = false;
    bool powermanSelected_ = false;
    bool firmwareSelected_ = false;
    bool touchscreenSelected_ = false;
    std::uint8_t transferDevice_ = 0u;
    std::uint8_t lastReceived_ = 0u;
    std::uint64_t currentCycle_ = 0u;
    std::uint64_t busyUntil_ = 0u;
};

}  // namespace duet::system
