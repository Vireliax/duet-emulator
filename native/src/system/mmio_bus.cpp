#include "duet/system/mmio_bus.h"

namespace duet::system {

bool MmioBus::add(const MmioRegister& reg) {
    const std::uint32_t bytes = static_cast<std::uint32_t>(reg.width);
    if (bytes == 0u || bytes > 4u || (bytes & (bytes - 1u)) != 0u) {
        return false;
    }
    if ((reg.address & (bytes - 1u)) != 0u) {
        return false;
    }
    if (reg.cpus == 0u || (reg.cpus & static_cast<std::uint8_t>(~kCpuBoth)) != 0u) {
        return false;
    }
    if (!reg.readable && !reg.writable) {
        return false;
    }
    if (reg.readable && reg.read == nullptr) {
        return false;
    }
    if (reg.writable && reg.write == nullptr) {
        return false;
    }

    for (const MmioRegister& existing : registers_) {
        if (existing.address == reg.address && existing.width == reg.width &&
            (existing.cpus & reg.cpus) != 0u) {
            return false;
        }
    }
    registers_.push_back(reg);
    return true;
}

const MmioRegister* MmioBus::find(std::uint32_t address, MmioWidth width,
                                  std::uint8_t cpu) const noexcept {
    for (const MmioRegister& reg : registers_) {
        if (reg.address == address && reg.width == width && (reg.cpus & cpu) != 0u) {
            return &reg;
        }
    }
    return nullptr;
}

bool MmioBus::read(std::uint32_t address, MmioWidth width, cpu::CpuModel cpu,
                   std::uint32_t& value) const noexcept {
    const MmioRegister* reg = find(address, width, cpuBit(cpu));
    if (reg == nullptr || !reg->readable) {
        return false;
    }

    std::uint32_t result = 0u;
    reg->read(reg->context, result);
    value = result & widthMask(width);
    return true;
}

bool MmioBus::write(std::uint32_t address, MmioWidth width, cpu::CpuModel cpu,
                    std::uint32_t value) noexcept {
    const MmioRegister* reg = find(address, width, cpuBit(cpu));
    if (reg == nullptr || !reg->writable) {
        return false;
    }

    reg->write(reg->context, value & widthMask(width));
    return true;
}

}  // namespace duet::system
