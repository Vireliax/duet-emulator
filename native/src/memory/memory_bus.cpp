#include "duet/memory/memory_bus.h"

namespace duet::memory {

MemoryBus::MemoryBus()
    : mainRam_(kMainRamSize, 0u),
      sharedWram_(kSharedWramSize, 0u),
      arm7Wram_(kArm7WramSize, 0u) {}

void MemoryBus::setWramControl(std::uint8_t value) noexcept {
    wramControl_ = static_cast<std::uint8_t>(value & 0x03u);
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
    std::uint8_t* bytes = bytesAt(location);
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    bytes[2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
    bytes[3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
    return true;
}

}  // namespace duet::memory
