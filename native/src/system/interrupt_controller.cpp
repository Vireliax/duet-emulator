#include "duet/system/interrupt_controller.h"

namespace duet::system {

InterruptController::InterruptController(cpu::CpuModel cpu) noexcept
    : cpu_(cpu),
      implemented_(cpu == cpu::CpuModel::Arm946eS ? kArm9ImplementedBits
                                                   : kArm7ImplementedBits) {}

void InterruptController::attach(cpu::Cpu* cpu) noexcept {
    if (attached_ != nullptr && attached_ != cpu) {
        // Do not leave a stale level-triggered interrupt on the old CPU.
        attached_->setIrqLine(false);
    }
    attached_ = cpu;
    updateLine();
}

void InterruptController::reset() noexcept {
    ime_ = false;
    ie_ = 0u;
    pending_ = 0u;
    updateLine();
}

void InterruptController::setIme(bool enabled) noexcept {
    ime_ = enabled;
    updateLine();
}

void InterruptController::setIe(std::uint32_t value) noexcept {
    ie_ = value & implemented_;
    updateLine();
}

void InterruptController::raise(std::uint32_t bits) noexcept {
    pending_ |= bits & implemented_;
    updateLine();
}

void InterruptController::acknowledge(std::uint32_t bits) noexcept {
    pending_ &= ~(bits & implemented_);
    updateLine();
}

void InterruptController::writeIme(std::uint32_t value) noexcept {
    setIme((value & 1u) != 0u);
}

void InterruptController::writeIe(std::uint32_t value) noexcept {
    setIe(value);
}

void InterruptController::writeIf(std::uint32_t value) noexcept {
    acknowledge(value);
}

void InterruptController::updateLine() noexcept {
    if (attached_ != nullptr) {
        attached_->setIrqLine(line());
    }
}

}  // namespace duet::system
