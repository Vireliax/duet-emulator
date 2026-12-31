#include "duet/memory/memory_bus.h"

#include <cstring>

namespace duet::memory {

MemoryBus::MemoryBus()
    : mainRam_(kMainRamSize, 0u),
      sharedWram_(kSharedWramSize, 0u),
      arm7Wram_(kArm7WramSize, 0u) {}

void MemoryBus::setWramControl(std::uint8_t value) noexcept {
    wramControl_ = static_cast<std::uint8_t>(value & 0x03u);
}

void MemoryBus::reset() noexcept {
    wramControl_ = 0u;
    arm7BiosProt_ = 0u;
    arm7BiosProtLocked_ = false;
    executionPc_.fill(0xFFFFFFFFu);
}

void MemoryBus::setExecutionPc(cpu::CpuModel cpu, std::uint32_t address) {
    const std::size_t slot = cpu == cpu::CpuModel::Arm946eS ? 0u : 1u;
    executionPc_[slot] = address;
}

std::uint32_t MemoryBus::executionPc(cpu::CpuModel cpu) const noexcept {
    const std::size_t slot = cpu == cpu::CpuModel::Arm946eS ? 0u : 1u;
    return executionPc_[slot];
}

void MemoryBus::writeArm7BiosProt(std::uint32_t value) noexcept {
    if (arm7BiosProtLocked_ || value == 0u) {
        return;
    }
    arm7BiosProtLocked_ = true;
    arm7BiosProt_ = value & ~1u;
}

bool MemoryBus::readBlockedByBiosProt(cpu::CpuModel cpu,
                                      std::uint32_t address) const noexcept {
    if (cpu != cpu::CpuModel::Arm7Tdmi || !arm7BiosLoaded_ ||
        arm7BiosProt_ == 0u || address >= kArm7BiosSize) {
        return false;
    }
    const std::uint32_t pc = executionPc_[1u];
    if (pc >= kArm7BiosSize) {
        return true;  // Code outside the ARM7 BIOS can never read it.
    }
    if (pc < arm7BiosProt_) {
        return false;  // Below BIOSPROT may read the entire BIOS.
    }
    return address < arm7BiosProt_;
}

bool MemoryBus::loadArm7Bios(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size != kArm7BiosSize) {
        return false;
    }
    std::memcpy(arm7Bios_.data(), data, kArm7BiosSize);
    arm7BiosLoaded_ = true;
    arm7BiosOrigin_ = BiosOrigin::User;
    return true;
}

bool MemoryBus::loadArm9Bios(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size != kArm9BiosSize) {
        return false;
    }
    std::memcpy(arm9Bios_.data(), data, kArm9BiosSize);
    arm9BiosLoaded_ = true;
    arm9BiosOrigin_ = BiosOrigin::User;
    return true;
}

bool MemoryBus::loadBuiltinArm7Bios() noexcept {
    const std::uint8_t* image = builtinArm7Bios();
    if (image == nullptr) {
        return false;
    }
    std::memcpy(arm7Bios_.data(), image, kArm7BiosSize);
    arm7BiosLoaded_ = true;
    arm7BiosOrigin_ = BiosOrigin::BuiltIn;
    return true;
}

bool MemoryBus::loadBuiltinArm9Bios() noexcept {
    const std::uint8_t* image = builtinArm9Bios();
    if (image == nullptr) {
        return false;
    }
    std::memcpy(arm9Bios_.data(), image, kArm9BiosSize);
    arm9BiosLoaded_ = true;
    arm9BiosOrigin_ = BiosOrigin::BuiltIn;
    return true;
}

MemoryBus::SharedAllocation MemoryBus::arm9SharedAllocation() const noexcept {
    switch (wramControl_) {
    case 0u:
        return {0u, kSharedWramSize};  // Both banks: lower 16 KiB then upper 16 KiB.
    case 1u:
        return {kSharedWramBankSize, kSharedWramBankSize};  // Upper bank only.
    case 2u:
        return {0u, kSharedWramBankSize};  // Lower bank only.
    default:
        return {0u, 0u};  // ARM9 has no shared WRAM.
    }
}

MemoryBus::SharedAllocation MemoryBus::arm7SharedAllocation() const noexcept {
    switch (wramControl_) {
    case 0u:
        return {0u, 0u};  // ARM7 sees private WRAM mirrors in its shared window.
    case 1u:
        return {0u, kSharedWramBankSize};  // Lower bank.
    case 2u:
        return {kSharedWramBankSize, kSharedWramBankSize};  // Upper bank.
    default:
        return {0u, kSharedWramSize};  // Both banks.
    }
}

bool MemoryBus::locate(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t width,
                       Location& location) const noexcept {
    // Main RAM is mirrored through the whole 16 MiB block on both CPUs.
    if (address >= kMainRamBase && address < kMainRamWindowEnd) {
        const std::uint32_t offset = (address - kMainRamBase) & (kMainRamSize - 1u);
        if (offset + width > kMainRamSize) {
            return false;
        }
        location = {Buffer::MainRam, offset};
        return true;
    }

    // BIOS regions. Each image is visible only to its own CPU and only when
    // the host has uploaded one; without an image the region stays unmapped.
    // The ARM9 image is 4 KiB mirrored across the top 64 KiB of the address
    // space. The ARM7 image is 16 KiB at address zero and is not mirrored.
    if (cpu == cpu::CpuModel::Arm946eS) {
        if (arm9BiosLoaded_ && address >= kArm9BiosBase) {
            const std::uint32_t offset = address & (kArm9BiosSize - 1u);
            if (offset + width > kArm9BiosSize) {
                return false;
            }
            location = {Buffer::Arm9Bios, offset};
            return true;
        }
    } else if (arm7BiosLoaded_ && address < kArm7BiosSize) {
        if (address + width > kArm7BiosSize) {
            return false;
        }
        location = {Buffer::Arm7Bios, address};
        return true;
    }

    if (address < kSharedWramBase) {
        return false;
    }

    if (cpu == cpu::CpuModel::Arm946eS) {
        if (address >= kArm9SharedWramWindowEnd) {
            return false;
        }

        // ARM9 sees only shared WRAM here, mirrored across its 16 MiB window.
        // 0x03800000-0x03FFFFFF is part of that window, not ARM7 private WRAM.
        const SharedAllocation allocation = arm9SharedAllocation();
        if (allocation.size == 0u) {
            return false;
        }
        const std::uint32_t offset = (address - kSharedWramBase) & (allocation.size - 1u);
        if (offset + width > allocation.size) {
            return false;
        }
        location = {Buffer::SharedWram, allocation.start + offset};
        return true;
    }

    // ARM7 shared-WRAM window: 0x03000000-0x037FFFFF.
    if (address < kArm7SharedWramWindowEnd) {
        const SharedAllocation allocation = arm7SharedAllocation();
        if (allocation.size == 0u) {
            // With 0 KiB allocated, the window mirrors the 64 KiB ARM7 WRAM.
            const std::uint32_t offset = (address - kSharedWramBase) & (kArm7WramSize - 1u);
            if (offset + width > kArm7WramSize) {
                return false;
            }
            location = {Buffer::Arm7Wram, offset};
            return true;
        }
        const std::uint32_t offset = (address - kSharedWramBase) & (allocation.size - 1u);
        if (offset + width > allocation.size) {
            return false;
        }
        location = {Buffer::SharedWram, allocation.start + offset};
        return true;
    }

    // ARM7 private WRAM: 0x03800000-0x03FFFFFF, mirrored every 64 KiB.
    if (address < kArm7WramWindowEnd) {
        const std::uint32_t offset = (address - kArm7WramBase) & (kArm7WramSize - 1u);
        if (offset + width > kArm7WramSize) {
            return false;
        }
        location = {Buffer::Arm7Wram, offset};
        return true;
    }

    return false;
}

const std::uint8_t* MemoryBus::bytesAt(const Location& location) const noexcept {
    switch (location.buffer) {
    case Buffer::MainRam:
        return mainRam_.data() + location.index;
    case Buffer::SharedWram:
        return sharedWram_.data() + location.index;
    case Buffer::Arm7Wram:
        return arm7Wram_.data() + location.index;
    case Buffer::Arm7Bios:
        return arm7Bios_.data() + location.index;
    case Buffer::Arm9Bios:
        return arm9Bios_.data() + location.index;
    }
    return nullptr;
}

std::uint8_t* MemoryBus::bytesAt(const Location& location) noexcept {
    switch (location.buffer) {
    case Buffer::MainRam:
        return mainRam_.data() + location.index;
    case Buffer::SharedWram:
        return sharedWram_.data() + location.index;
    case Buffer::Arm7Wram:
        return arm7Wram_.data() + location.index;
    case Buffer::Arm7Bios:
        return arm7Bios_.data() + location.index;
    case Buffer::Arm9Bios:
        return arm9Bios_.data() + location.index;
    }
    return nullptr;
}

bool MemoryBus::fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const {
    return read16(cpu, address, value);
}

bool MemoryBus::fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const {
    return read32(cpu, address, value);
}

bool MemoryBus::read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const {
    if (cpu == cpu::CpuModel::Arm946eS && address == kWramControlAddress) {
        value = wramControl_;
        return true;
    }
    if (readBlockedByBiosProt(cpu, address)) {
        value = 0xFFu;
        return true;
    }

    Location location;
    if (!locate(cpu, address, 1u, location)) {
        return false;
    }
    value = *bytesAt(location);
    return true;
}

bool MemoryBus::read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const {
    if ((address & 1u) != 0u) {
        return false;
    }
    if (readBlockedByBiosProt(cpu, address)) {
        value = 0xFFFFu;
        return true;
    }

    Location location;
    if (!locate(cpu, address, 2u, location)) {
        return false;
    }
    const std::uint8_t* bytes = bytesAt(location);
    value = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(bytes[0]) |
        (static_cast<std::uint32_t>(bytes[1]) << 8));
    return true;
}

bool MemoryBus::read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const {
    if ((address & 3u) != 0u) {
        return false;
    }
    if (readBlockedByBiosProt(cpu, address)) {
        value = 0xFFFFFFFFu;
        return true;
    }

    Location location;
    if (!locate(cpu, address, 4u, location)) {
        return false;
    }
    const std::uint8_t* bytes = bytesAt(location);
    value = static_cast<std::uint32_t>(bytes[0]) |
            (static_cast<std::uint32_t>(bytes[1]) << 8) |
            (static_cast<std::uint32_t>(bytes[2]) << 16) |
            (static_cast<std::uint32_t>(bytes[3]) << 24);
    return true;
}

bool MemoryBus::write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) {
    if (cpu == cpu::CpuModel::Arm946eS && address == kWramControlAddress) {
        setWramControl(value);
        return true;
    }

    Location location;
    if (!locate(cpu, address, 1u, location)) {
        return false;
    }
    if (location.buffer == Buffer::Arm7Bios || location.buffer == Buffer::Arm9Bios) {
        return true;  // BIOS memory is read-only; guest writes are ignored.
    }
    *bytesAt(location) = value;
    return true;
}

bool MemoryBus::write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) {
    if ((address & 1u) != 0u) {
        return false;
    }

    Location location;
    if (!locate(cpu, address, 2u, location)) {
        return false;
    }
    if (location.buffer == Buffer::Arm7Bios || location.buffer == Buffer::Arm9Bios) {
        return true;  // BIOS memory is read-only; guest writes are ignored.
    }
    std::uint8_t* bytes = bytesAt(location);
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    return true;
}

bool MemoryBus::write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) {
    if ((address & 3u) != 0u) {
        return false;
    }

    Location location;
    if (!locate(cpu, address, 4u, location)) {
        return false;
    }
    if (location.buffer == Buffer::Arm7Bios || location.buffer == Buffer::Arm9Bios) {
        return true;  // BIOS memory is read-only; guest writes are ignored.
    }
    std::uint8_t* bytes = bytesAt(location);
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    bytes[2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
    bytes[3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
    return true;
}

}  // namespace duet::memory
