#pragma once

#include <cstdint>

#include "duet/cpu/cpu.h"
#include "duet/firmware/firmware.h"

namespace duet::cart {
class Cartridge;
}

namespace duet::system {

class Machine;

// Detailed cartridge validation shared by boot and the host session loader so
// a bad ROM is reported before any machine state changes.
enum class CartridgeIssue : std::uint8_t {
    None,
    Missing,
    TooSmall,
    HeaderCrc,
    Layout,
};

const char* cartridgeIssueName(CartridgeIssue issue) noexcept;
CartridgeIssue validateCartridgeForBoot(const cart::Cartridge* cartridge) noexcept;

enum class BootMode : std::uint8_t {
    None,
    Firmware,
    Direct,
    // Automatic boot selection used by the app and default session flow. It
    // resolves to ROM-only Direct boot and fills missing firmware/BIOS assets
    // with Duet's built-ins while preserving any user-supplied assets.
    Auto,
};

enum class BootStage : std::uint8_t {
    Idle,
    ValidateFirmware,
    ValidateBios,
    ValidateCartridge,
    Reset,
    FirmwareMount,
    MemorySetup,
    CpuInit,
    Handoff,
};

enum class BootError : std::uint8_t {
    None,
    FirmwareMissing,
    FirmwareInvalid,
    BiosMissing,
    BiosInvalid,
    CartridgeMissing,
    CartridgeInvalid,
    MemorySetupFailed,
    CpuInitFailed,
};

const char* bootModeName(BootMode mode) noexcept;
const char* bootStageName(BootStage stage) noexcept;
const char* bootErrorName(BootError error) noexcept;

// Owns the documented POSTFLG register (0x04000300) and orchestrates the two
// low-level DS boot paths (BootMode::Auto is resolved by EmulatorSession to
// Direct before calling bootDirect()):
//
//   * Firmware boot: requires a validated user firmware image and both user
//     BIOS images, optionally accepts a mounted cartridge, resets the machine,
//     attaches the firmware flash to the SPI bus, and leaves both CPUs at
//     their reset vectors (ARM9 0xFFFF0000, ARM7 0x00000000). POSTFLG stays 0
//     and BIOSPROT stays 0 so the BIOS performs the real boot.
//
//   * Direct boot: requires a validated firmware image (for firmware/user
//     settings data copied into RAM) and a valid mounted cartridge; BIOS
//     images are not required. It resets the machine, initializes the
//     documented direct-boot RAM/CP15/register state, copies the raw
//     cartridge ARM9/ARM7 binaries to their header RAM addresses, and starts
//     both CPUs at the cartridge entry points. KEY1 secure-area decryption is
//     not performed; raw cartridge bytes are copied and this limitation is
//     documented in docs/boot.md.
//
// Every attempt records a deterministic mode, current/failed stage, error and
// firmware validation error. A failed validation leaves the running machine
// unchanged; the machine is only reset once all inputs validate.
class BootController {
public:
    static constexpr std::uint32_t kPostflgAddress = 0x04000300u;
    static constexpr std::uint32_t kBiosProtAddress = 0x04000308u;
    static constexpr std::uint32_t kDirectBiosProtValue = 0x1204u;

    BootController() noexcept = default;
    BootController(const BootController&) = delete;
    BootController& operator=(const BootController&) = delete;
    BootController(BootController&&) = delete;
    BootController& operator=(BootController&&) = delete;

    // Clears POSTFLG and boot diagnostics. Called by Machine::reset().
    void reset() noexcept;

    BootMode mode() const noexcept { return mode_; }
    BootStage stage() const noexcept { return stage_; }
    BootError error() const noexcept { return error_; }
    firmware::FirmwareError firmwareError() const noexcept {
        return firmwareError_;
    }
    bool succeeded() const noexcept {
        return stage_ == BootStage::Handoff && error_ == BootError::None;
    }

    // POSTFLG register behavior. Bit 0 is set-only on both CPUs; on ARM9 bit 1
    // is read/write, while on ARM7 the register is writable only while ARM7's
    // executing PC is below 0x4000 (inside ARM7 BIOS). hostWritePostflg()
    // bypasses the execution-PC restriction for direct-boot setup while still
    // honoring the documented bit rules.
    std::uint8_t readPostflg(cpu::CpuModel cpu) const noexcept;
    void writePostflg(cpu::CpuModel cpu, std::uint8_t value,
                      std::uint32_t executionPc) noexcept;
    void hostWritePostflg(cpu::CpuModel cpu, std::uint8_t value) noexcept;

    bool bootFirmware(Machine& machine);
    bool bootDirect(Machine& machine);

private:
    bool checkFirmware(const firmware::Firmware& firmware) noexcept;
    bool fail(BootStage stage, BootError error) noexcept;
    void applyCommonDirectState(Machine& machine) noexcept;

    std::uint8_t postflgArm9_ = 0u;
    std::uint8_t postflgArm7_ = 0u;
    BootMode mode_ = BootMode::None;
    BootStage stage_ = BootStage::Idle;
    BootError error_ = BootError::None;
    firmware::FirmwareError firmwareError_ = firmware::FirmwareError::None;
};

}  // namespace duet::system
