#include "duet/system/timers.h"

#include "duet/system/interrupt_controller.h"

namespace duet::system {
namespace {

constexpr std::uint16_t kPrescalerMask = 0x0003u;
constexpr std::uint16_t kControlCascade = 0x0004u;
constexpr std::uint16_t kControlIrqEnable = 0x0040u;
constexpr std::uint16_t kControlStart = 0x0080u;

}  // namespace

void TimerBank::reset() noexcept {
    for (Timer& timer : timers_) {
        timer = Timer{};
    }
}

std::uint64_t TimerBank::applyIncrements(Timer& timer, std::uint64_t increments) noexcept {
    if (increments == 0u) {
        return 0u;
    }

    // A timer at counter value C overflows after 0x10000 - C increments
    // (when it wraps past 0xFFFF and reloads).
    const std::uint64_t untilFirstOverflow =
        0x10000u - static_cast<std::uint64_t>(timer.counter);
    if (increments < untilFirstOverflow) {
        timer.counter = static_cast<std::uint16_t>(
            static_cast<std::uint64_t>(timer.counter) + increments);
        return 0u;
    }

    const std::uint64_t afterFirst = increments - untilFirstOverflow;
    const std::uint64_t period = 0x10000u - static_cast<std::uint64_t>(timer.reload);
    const std::uint64_t overflows = 1u + afterFirst / period;
    const std::uint64_t leftover = afterFirst % period;
    timer.counter = static_cast<std::uint16_t>(
        static_cast<std::uint64_t>(timer.reload) + leftover);
    return overflows;
}

void TimerBank::tick(std::uint64_t ticks) noexcept {
    if (ticks == 0u) {
        return;
    }

    std::uint64_t overflows = 0u;
    for (unsigned i = 0u; i < kTimerCount; ++i) {
        Timer& timer = timers_[i];
        if ((timer.control & kControlStart) == 0u) {
            overflows = 0u;
            continue;
        }

        std::uint64_t increments = 0u;
        if (i > 0u && (timer.control & kControlCascade) != 0u) {
            // Cascade mode ignores this timer's prescaler (and phase).
            increments = overflows;
        } else {
            const std::uint64_t divisor = kPrescalers[timer.control & kPrescalerMask];
            const std::uint64_t whole = ticks / divisor;
            const std::uint64_t remainder = ticks % divisor;
            const std::uint64_t phase = static_cast<std::uint64_t>(timer.phase) + remainder;
            increments = whole + (phase >= divisor ? 1u : 0u);
            timer.phase = static_cast<std::uint32_t>(phase % divisor);
        }

        overflows = applyIncrements(timer, increments);
        if (overflows != 0u && (timer.control & kControlIrqEnable) != 0u &&
            interrupts_ != nullptr) {
            interrupts_->raise(1u << (InterruptController::kTimer0Bit + i));
        }
    }
}

std::uint16_t TimerBank::reload(unsigned index) const noexcept {
    return index < kTimerCount ? timers_[index].reload : 0u;
}

std::uint16_t TimerBank::counter(unsigned index) const noexcept {
    return index < kTimerCount ? timers_[index].counter : 0u;
}

std::uint16_t TimerBank::control(unsigned index) const noexcept {
    return index < kTimerCount ? timers_[index].control : 0u;
}

void TimerBank::writeReload(unsigned index, std::uint16_t value) noexcept {
    if (index >= kTimerCount) {
        return;
    }
    timers_[index].reload = value;
}

void TimerBank::writeControl(unsigned index, std::uint16_t value) noexcept {
    if (index >= kTimerCount) {
        return;
    }

    Timer& timer = timers_[index];
    const std::uint16_t previous = timer.control;
    const std::uint16_t mask =
        index == 0u ? kTimer0ControlImplementedMask : kControlImplementedMask;
    const std::uint16_t next = static_cast<std::uint16_t>(value & mask);
    const bool wasRunning = (previous & kControlStart) != 0u;
    const bool nowRunning = (next & kControlStart) != 0u;

    timer.control = next;
    if (!wasRunning && nowRunning) {
        // Start edge copies the reload value into the counter.
        timer.counter = timer.reload;
        timer.phase = 0u;
    } else if (!nowRunning) {
        timer.phase = 0u;
    } else if (((previous ^ next) & (kPrescalerMask | kControlCascade)) != 0u) {
        timer.phase = 0u;
    }
}

std::uint32_t TimerBank::readWord(unsigned index) const noexcept {
    return static_cast<std::uint32_t>(counter(index)) |
           (static_cast<std::uint32_t>(control(index)) << 16);
}

void TimerBank::writeWord(unsigned index, std::uint32_t value) noexcept {
    // L first so that a start edge in H picks up the new reload value.
    writeReload(index, static_cast<std::uint16_t>(value & 0xFFFFu));
    writeControl(index, static_cast<std::uint16_t>((value >> 16) & 0xFFFFu));
}

bool TimerBank::running(unsigned index) const noexcept {
    return index < kTimerCount && (timers_[index].control & kControlStart) != 0u;
}

bool TimerBank::cascaded(unsigned index) const noexcept {
    return index < kTimerCount && (timers_[index].control & kControlCascade) != 0u;
}

bool TimerBank::irqEnabled(unsigned index) const noexcept {
    return index < kTimerCount && (timers_[index].control & kControlIrqEnable) != 0u;
}

std::uint16_t TimerBank::prescaler(unsigned index) const noexcept {
    if (index >= kTimerCount) {
        return 1u;
    }
    return static_cast<std::uint16_t>(kPrescalers[timers_[index].control & kPrescalerMask]);
}

}  // namespace duet::system
