#include "duet/system/arm7_halt.h"

namespace duet::system {

void Arm7Halt::reset() noexcept {
    halted_ = false;
}

void Arm7Halt::write(std::uint8_t value) noexcept {
    if ((value & 0xC0u) == 0x80u) {
        halted_ = true;
    }
}

bool Arm7Halt::halted() const noexcept {
    return halted_;
}

void Arm7Halt::wake() noexcept {
    halted_ = false;
}

}  // namespace duet::system
