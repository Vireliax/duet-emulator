#include "duet/system/keypad.h"

#include "duet/system/interrupt_controller.h"

namespace duet::system {
namespace {

constexpr unsigned kNoButton = 10u;

}  // namespace

void Keypad::attach(cpu::CpuModel cpu, InterruptController* interrupts) noexcept {
    interrupts_[cpuIndex(cpu)] = interrupts;
}

void Keypad::reset() noexcept {
    pressed_ = 0u;
    keyCnt_[0] = 0u;
    keyCnt_[1] = 0u;
    rcnt_ = kRcntResetValue;
}

void Keypad::setButton(Button button, bool pressed) noexcept {
    const unsigned bit = static_cast<unsigned>(button);
    if (bit >= kNoButton) {
        return;
    }
    const std::uint16_t mask = static_cast<std::uint16_t>(1u << bit);
    setPressedMask(pressed ? static_cast<std::uint16_t>(pressed_ | mask)
                           : static_cast<std::uint16_t>(pressed_ & ~mask));
}

void Keypad::setPressedMask(std::uint16_t pressedMask) noexcept {
    const std::uint16_t next = static_cast<std::uint16_t>(pressedMask & kKeyInputMask);
    if (next == pressed_) {
        return;
    }
    pressed_ = next;
    evaluate(0u);
    evaluate(1u);
}

std::uint16_t Keypad::keyCnt(cpu::CpuModel cpu) const noexcept {
    return keyCnt_[cpuIndex(cpu)];
}

void Keypad::writeKeyCnt(cpu::CpuModel cpu, std::uint16_t value) noexcept {
    const std::size_t slot = cpuIndex(cpu);
    keyCnt_[slot] = static_cast<std::uint16_t>(value & kKeyCntMask);
    evaluate(slot);
}

bool Keypad::conditionHolds(std::uint16_t control) const noexcept {
    const std::uint16_t mask = static_cast<std::uint16_t>(control & kKeyInputMask);
    if ((control & kCntEnable) == 0u || mask == 0u) {
        return false;
    }
    const std::uint16_t selectedPressed = static_cast<std::uint16_t>(pressed_ & mask);
    if ((control & kCntAnd) != 0u) {
        return selectedPressed == mask;
    }
    return selectedPressed != 0u;
}

void Keypad::evaluate(std::size_t slot) noexcept {
    if (interrupts_[slot] != nullptr && conditionHolds(keyCnt_[slot])) {
        interrupts_[slot]->raise(1u << InterruptController::kKeypadBit);
    }
}

}  // namespace duet::system
