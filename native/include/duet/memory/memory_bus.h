#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "duet/cpu/cpu.h"

namespace duet::memory {

// Initial shared memory bus for the main DS address spaces that do not
// depend on unmodeled peripherals:
//
//   ARM7 BIOS      0x00000000-0x00003FFF   ARM7 only, 16 KiB image (not mirrored)
//   Main RAM       0x02000000-0x02FFFFFF   4 MiB, mirrored every 4 MiB on both CPUs
//   Shared WRAM    0x03000000-0x03FFFFFF   ARM9 window (16 MiB), WRAMCNT-allocated
//                  0x03000000-0x037FFFFF   ARM7 window (8 MiB), WRAMCNT-allocated
//   ARM7 WRAM      0x03800000-0x03FFFFFF   ARM7 only, 64 KiB mirrored every 64 KiB
//   WRAMCNT        0x04000247              ARM9 only, 8-bit control register
//   ARM9 BIOS      0xFFFF0000-0xFFFFFFFF   ARM9 only, 4 KiB image mirrored every 4 KiB
//
// BIOS memory is driven only by images the host supplies through
// loadArm7Bios()/loadArm9Bios(); Duet bundles no BIOS or firmware. Until an
// image is loaded the corresponding region is unmapped (accesses fail rather
// than return zeros). Loaded BIOS memory is readable and fetchable; guest
// writes are ignored.
//
// WRAMCNT bits 0-1 select the two 16 KiB shared WRAM banks:
//   0: ARM9 gets both banks (32 KiB), ARM7 gets none; ARM7's shared window
//      mirrors the 64 KiB ARM7 private WRAM instead.
//   1: ARM9 gets the upper bank, ARM7 gets the lower bank.
//   2: ARM9 gets the lower bank, ARM7 gets the upper bank.
//   3: ARM9 gets none (its shared window is empty), ARM7 gets both banks.
//
// Everything else is deliberately unmapped here: palette, VRAM, OAM, the
// GBA cartridge slot, game-card ROM, and every other I/O register. Accesses
// there return false instead of fabricating zeros. That is an emulator
// boundary, not a hardware claim. The ARM9 TCMs and caches sit in front of
// this bus inside the CPU's CP15 block, so they are not visible to it.
// Rejected accesses surface through the CPU as Data or Prefetch Aborts.

class MemoryBus final : public cpu::Bus {
public:
    static constexpr std::uint32_t kMainRamBase = 0x02000000u;
    static constexpr std::uint32_t kMainRamSize = 0x00400000u;
    static constexpr std::uint32_t kMainRamWindowEnd = 0x03000000u;

    static constexpr std::uint32_t kSharedWramBase = 0x03000000u;
    static constexpr std::uint32_t kSharedWramBankSize = 0x00004000u;
    static constexpr std::uint32_t kSharedWramSize = 0x00008000u;
    static constexpr std::uint32_t kArm7SharedWramWindowEnd = 0x03800000u;
    static constexpr std::uint32_t kArm9SharedWramWindowEnd = 0x04000000u;

    static constexpr std::uint32_t kArm7WramBase = 0x03800000u;
    static constexpr std::uint32_t kArm7WramSize = 0x00010000u;
    static constexpr std::uint32_t kArm7WramWindowEnd = 0x04000000u;

    static constexpr std::uint32_t kWramControlAddress = 0x04000247u;

    static constexpr std::uint32_t kArm7BiosBase = 0x00000000u;
    static constexpr std::uint32_t kArm7BiosSize = 0x00004000u;  // 16 KiB image
    static constexpr std::uint32_t kArm9BiosBase = 0xFFFF0000u;
    static constexpr std::uint32_t kArm9BiosSize = 0x00001000u;  // 4 KiB image
    static constexpr std::uint32_t kArm9BiosWindowSize = 0x00010000u;  // mirrored top 64 KiB

    // Backing stores start zeroed. Real RAM content at power-on is not
    // defined; zeroing is a deterministic emulator choice so tests and later
    // boot code do not observe host garbage.
    MemoryBus();

    // WRAMCNT value (only bits 0-1 are implemented). GBATEK does not state a
    // reset value; reset to 0 is an emulator choice, standing in for the
    // system firmware's initial configuration.
    std::uint8_t wramControl() const noexcept { return wramControl_; }
    // Host-side equivalent of an ARM9 8-bit write to 0x04000247.
    void setWramControl(std::uint8_t value) noexcept;

    // Restores the WRAMCNT control value to 0. Main RAM, WRAM contents, and
    // host-uploaded BIOS images are kept: this is a system-control reset, not
    // a power cycle, and the bus itself still has no notion of clearing
    // memory.
    void reset() noexcept;

    // Host-side upload of user-supplied BIOS images. The ARM7 image must be
    // exactly kArm7BiosSize bytes and the ARM9 image exactly kArm9BiosSize
    // bytes; a null pointer or any other size is rejected and leaves the bus
    // unchanged. An uploaded image remains in place until replaced;
    // MemoryBus::reset() keeps it too. Without an image, accesses to that
    // CPU's BIOS region fail.
    bool loadArm7Bios(const std::uint8_t* data, std::size_t size) noexcept;
    bool loadArm9Bios(const std::uint8_t* data, std::size_t size) noexcept;
    bool hasArm7Bios() const noexcept { return arm7BiosLoaded_; }
    bool hasArm9Bios() const noexcept { return arm9BiosLoaded_; }

    bool fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override;
    bool fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override;

    bool read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const override;
    bool read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override;
    bool read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override;

    bool write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) override;
    bool write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) override;
    bool write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) override;

private:
    enum class Buffer : std::uint8_t {
        MainRam,
        SharedWram,
        Arm7Wram,
        Arm7Bios,
        Arm9Bios,
    };

    struct Location {
        Buffer buffer = Buffer::MainRam;
        std::size_t index = 0u;
    };

    // Slice of the two 16 KiB shared-WRAM banks currently visible to a CPU.
    struct SharedAllocation {
        std::size_t start = 0u;
        std::uint32_t size = 0u;
    };

    SharedAllocation arm9SharedAllocation() const noexcept;
    SharedAllocation arm7SharedAllocation() const noexcept;
    bool locate(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t width,
                Location& location) const noexcept;

    const std::uint8_t* bytesAt(const Location& location) const noexcept;
    std::uint8_t* bytesAt(const Location& location) noexcept;

    std::vector<std::uint8_t> mainRam_;
    std::vector<std::uint8_t> sharedWram_;
    std::vector<std::uint8_t> arm7Wram_;
    std::array<std::uint8_t, kArm7BiosSize> arm7Bios_{};
    std::array<std::uint8_t, kArm9BiosSize> arm9Bios_{};
    bool arm7BiosLoaded_ = false;
    bool arm9BiosLoaded_ = false;
    std::uint8_t wramControl_ = 0u;
};

}  // namespace duet::memory
