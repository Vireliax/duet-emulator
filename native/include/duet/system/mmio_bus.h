#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "duet/cpu/cpu.h"

namespace duet::system {

enum class MmioWidth : std::uint8_t {
    Byte = 1,
    Halfword = 2,
    Word = 4,
};

inline constexpr std::uint32_t widthMask(MmioWidth width) noexcept {
    switch (width) {
    case MmioWidth::Byte:
        return 0xFFu;
    case MmioWidth::Halfword:
        return 0xFFFFu;
    case MmioWidth::Word:
        return 0xFFFFFFFFu;
    }
    return 0u;
}

// CPU ownership bits used by MmioRegister::cpus.
inline constexpr std::uint8_t kCpuArm9 = 1u << 0;
inline constexpr std::uint8_t kCpuArm7 = 1u << 1;
inline constexpr std::uint8_t kCpuBoth = kCpuArm9 | kCpuArm7;

inline constexpr std::uint8_t cpuBit(cpu::CpuModel cpu) noexcept {
    return cpu == cpu::CpuModel::Arm946eS ? kCpuArm9 : kCpuArm7;
}

// Table index shared by the per-CPU system components (ARM9 = 0, ARM7 = 1).
inline constexpr std::size_t cpuIndex(cpu::CpuModel cpu) noexcept {
    return cpu == cpu::CpuModel::Arm946eS ? 0u : 1u;
}

using MmioReadHandler = void (*)(const void* context, std::uint32_t& value);
using MmioWriteHandler = void (*)(void* context, std::uint32_t value);

// One MMIO register entry. A register is identified by the exact triple
// (address, width, CPU). The table never guesses a width or redirects an
// access: a request must match a registered entry for the initiating CPU or
// it is rejected and the caller falls back to the memory bus.
//
// Read handlers write the value into `value`; the bus returns it masked to
// the entry width. Write handlers receive the written value masked to the
// entry width. Handlers run only after every access check has passed, and
// they cannot fail, so a rejected access never mutates state and a read
// failure leaves the output untouched.
struct MmioRegister {
    std::uint32_t address = 0u;
    MmioWidth width = MmioWidth::Byte;
    std::uint8_t cpus = 0u;
    bool readable = false;
    bool writable = false;
    MmioReadHandler read = nullptr;
    MmioWriteHandler write = nullptr;
    void* context = nullptr;
};

// Flat, immutable-after-registration table of memory-mapped registers.
//
// Entries with the same address and width are allowed only when their CPU
// masks are disjoint; this is how per-CPU copies of a register (interrupt
// controller, timers, KEYCNT) share one address with different backing
// state. Different widths may overlap the same bytes (a 16-bit timer lane and
// the 32-bit combined word, for example) because lookup matches the width
// exactly.
class MmioBus {
public:
    // Validates and registers an entry. Rejects a misaligned address, an empty
    // or unknown CPU mask, an entry that is neither readable nor writable, a
    // missing handler for an enabled direction, and any overlap with an
    // existing entry for the same (address, width) and a shared CPU.
    bool add(const MmioRegister& reg);

    // Reads or writes one register. Returns false without calling a handler
    // or modifying `value` when no entry matches the address, width, and CPU
    // or when the direction is not enabled for that entry.
    bool read(std::uint32_t address, MmioWidth width, cpu::CpuModel cpu,
              std::uint32_t& value) const noexcept;
    bool write(std::uint32_t address, MmioWidth width, cpu::CpuModel cpu,
               std::uint32_t value) noexcept;

    std::size_t size() const noexcept { return registers_.size(); }

private:
    const MmioRegister* find(std::uint32_t address, MmioWidth width,
                             std::uint8_t cpu) const noexcept;

    std::vector<MmioRegister> registers_;
};

}  // namespace duet::system
