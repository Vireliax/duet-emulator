#pragma once

#include <cstdint>

namespace duet::system {

// Mitsumi 3152A (old DS) / 3205B (DS-Lite) power-management device on the ARM7
// SPI host (SPICNT device 0).
//
// Protocol: the first byte after chip select is the index register, with
// bit 7 selecting direction (0 = write, 1 = read) and bits 0-6 selecting the
// register. Following bytes read or write sequential registers with the index
// auto-incrementing and wrapping at 0x7F.
//
// Old DS mapping: registers 4..7F mirror registers 0..3.
// DS-Lite mapping: registers 5..7 mirror register 4; registers 8..7F mirror
// registers 0..7 (which maps 5..7 of that window onto register 4 as well).
//
// Register 0 (control, R/W): bit 0 sound amplifier enable, bit 1 sound mute
// (old DS only; DS-Lite reads it as zero), bit 2 lower backlight, bit 3 upper
// backlight, bit 4 power LED blink enable, bit 5 blink speed, bit 6 system
// power (1 = shut down). Bit 7 is always zero.
// Register 1 (battery status, R): bit 0 battery low (power LED red).
// Register 2 (microphone amplifier, R/W): bit 0 enable.
// Register 3 (microphone gain, R/W): bits 0-1 select gain 20/40/80/160.
// Register 4 (DS-Lite only, R/W): bits 0-1 brightness (0..3), bit 2 force
// maximum brightness while external power is present (bit 3, read-only),
// bits 4-7 read as 0x40. When force-max and external power are both set,
// brightness reads as 3.
//
// The register file is host-visible through platform-neutral state accessors;
// no audio or rendering engine is gated by these bits yet.
class Powerman {
public:
    enum class ConsoleModel : std::uint8_t {
        OldDs,
        DsLite,
    };

    static constexpr unsigned kSpiDevice = 0u;

    explicit Powerman(ConsoleModel model = ConsoleModel::OldDs) noexcept;

    // Clears the protocol and register file to their power-on state. Host
    // battery/external-power inputs are retained.
    void reset() noexcept;

    void setConsoleModel(ConsoleModel model) noexcept {
        model_ = model;
        selected_ = false;
        resetProtocol();
    }
    ConsoleModel consoleModel() const noexcept { return model_; }

    void setChipSelect(bool selected) noexcept;
    bool chipSelected() const noexcept { return selected_; }
    std::uint8_t transfer(std::uint8_t out) noexcept;

    // Host-supplied battery/charger state.
    void setBatteryLow(bool low) noexcept { batteryLow_ = low; }
    bool batteryLow() const noexcept { return batteryLow_; }
    void setExternalPower(bool present) noexcept { externalPower_ = present; }
    bool externalPower() const noexcept { return externalPower_; }

    // Register 0 state.
    bool soundAmplifierEnabled() const noexcept { return (reg0_ & 0x01u) != 0u; }
    bool soundMuted() const noexcept {
        return model_ == ConsoleModel::OldDs && (reg0_ & 0x02u) != 0u;
    }
    bool lowerBacklightEnabled() const noexcept { return (reg0_ & 0x04u) != 0u; }
    bool upperBacklightEnabled() const noexcept { return (reg0_ & 0x08u) != 0u; }
    bool powerLedBlinking() const noexcept { return (reg0_ & 0x10u) != 0u; }
    bool powerLedFastBlink() const noexcept { return (reg0_ & 0x20u) != 0u; }
    bool shutdownRequested() const noexcept { return (reg0_ & 0x40u) != 0u; }

    // Registers 2 and 3.
    bool microphoneAmplifierEnabled() const noexcept {
        return (reg2_ & 0x01u) != 0u;
    }
    unsigned microphoneGain() const noexcept { return reg3_ & 0x03u; }
    // Convenience mapping of the gain field to the documented multipliers.
    static unsigned microphoneGainMultiplier(unsigned gain) noexcept {
        switch (gain & 3u) {
        case 0u: return 20u;
        case 1u: return 40u;
        case 2u: return 80u;
        default: return 160u;
        }
    }

    // Register 4 (DS-Lite): effective brightness and force-max flag.
    unsigned brightness() const noexcept;
    bool forceMaxBrightness() const noexcept { return (reg4_ & 0x04u) != 0u; }

    std::uint8_t readRegister(unsigned index) const noexcept;
    void writeRegister(unsigned index, std::uint8_t value) noexcept;

private:
    unsigned mirrorIndex(unsigned index) const noexcept;
    void resetProtocol() noexcept;

    ConsoleModel model_ = ConsoleModel::OldDs;
    bool selected_ = false;
    bool haveIndex_ = false;
    bool readMode_ = false;
    unsigned address_ = 0u;
    std::uint8_t reg0_ = 0u;
    std::uint8_t reg2_ = 0u;
    std::uint8_t reg3_ = 0u;
    std::uint8_t reg4_ = 0u;
    bool batteryLow_ = false;
    bool externalPower_ = false;
};

}  // namespace duet::system
