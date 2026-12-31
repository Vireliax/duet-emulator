#pragma once

#include <cstdint>

namespace duet::system {

// ARM7 HALT/sleep command byte at 0x04000301 (ARM7-only, byte access; reads
// return 0). Hardware masks writes with 0xC0:
//   0x00  no command
//   0x40  GBA mode request (accepted, not implemented, no side effect)
//   0x80  HALT: stop ARM7 instruction slots until an enabled ARM7 interrupt
//         is pending (IE & IF != 0, regardless of IME or CPSR.I)
//   0xC0  sleep-mode request (accepted, not implemented, no side effect)
// Only HALT is modeled. Machine drives wake-up from the ARM7 interrupt
// controller; this class holds only the halt latch.
class Arm7Halt {
public:
    static constexpr std::uint32_t kAddress = 0x04000301u;

    void reset() noexcept;
    void write(std::uint8_t value) noexcept;
    bool halted() const noexcept;
    void wake() noexcept;

private:
    bool halted_ = false;
};

}  // namespace duet::system
