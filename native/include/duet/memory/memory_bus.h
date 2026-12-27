#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "duet/cpu/cpu.h"

namespace duet::memory {

// Initial shared memory bus for the main DS address spaces that do not
// depend on unmodeled peripherals:
//
//   Main RAM       0x02000000-0x02FFFFFF   4 MiB, mirrored every 4 MiB on both CPUs
//   Shared WRAM    0x03000000-0x03FFFFFF   ARM9 window (33.5 MiB), WRAMCNT-allocated
//                  0x03000000-0x037FFFFF   ARM7 window (8 MiB), WRAMCNT-allocated
//   ARM7 WRAM      0x03800000-0x03FFFFFF   ARM7 only, 64 KiB mirrored every 64 KiB
//   WRAMCNT        0x04000247              ARM9 only, 8-bit control register
//
// WRAMCNT bits 0-1 select the two 16 KiB shared WRAM banks:
//   0: ARM9 gets both banks (32 KiB), ARM7 gets none; ARM7's shared window
//      mirrors the 64 KiB ARM7 private WRAM instead.
//   1: ARM9 gets the upper bank, ARM7 gets the lower bank.
//   2: ARM9 gets the lower bank, ARM7 gets the upper bank.
//   3: ARM9 gets none (its shared window is empty), ARM7 gets both banks.
//
// Everything else is deliberately unmapped in this milestone: TCM, BIOS,
// palette, VRAM, OAM, the GBA cartridge slot, game-card ROM, and every other
// I/O register. Accesses there return false instead of fabricating zeros.
// That is an emulator boundary, not a hardware claim. No DS-level bus fault
// or exception is raised for these accesses yet.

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
    std::uint8_t wramControl_ = 0u;
};

}  // namespace duet::memory
