#pragma once

#include <cstdint>

namespace duet::system {

class InterruptController;

// One CPU's four hardware timers (TM0-TM3 at 0x04000100-0x0400010F). Each CPU
// has a private bank; both banks count at the 33.513982 MHz timer clock.
//
// TMnCNT_L (16-bit) is the reload register on write and the current 16-bit
// up-counter on read. Writing it does not change the running or frozen
// counter; the reload value is copied into the counter when the timer starts
// (start bit 0 -> 1) and after every overflow. A single 32-bit write at the
// timer base writes both L and H atomically, so a start 0 -> 1 in the same
// access uses the newly written reload value.
//
// TMnCNT_H bits: 0-1 prescaler (F/1, F/64, F/256, F/1024), bit 2 cascade,
// bit 6 IRQ enable, bit 7 start; bits 3-5 and 8-15 are unused. Hardware marks
// bit 2 as not used in TM0CNT_H, so Timer 0 does not implement it (reads 0,
// ignores writes). A cascaded timer ignores its own prescaler and increments
// once for every overflow of the previous timer, whether or not that timer's
// IRQ is enabled. Overflows restart from the reload value, advance the next
// timer in the same tick, and set IF bit 3+n only when the timer's IRQ enable
// is set; otherwise the overflow still happens.
//
// Timing model: a timer tick is one 33.513982 MHz cycle. A non-cascaded timer
// increments every 1/64/256/1024 ticks; the prescaler phase is kept as a
// remainder so large tick chunks do not drift. Starting from reload value R,
// the timer increments to 0xFFFF and overflows on the next increment, so the
// period is 0x10000 - R increments (R = 0xFFFF overflows every increment;
// R = 0 overflows every 65536 increments). Stop freezes the counter.
// Hardware documentation does not specify prescaler phase on start or when
// the prescaler/cascade configuration changes; Duet resets the phase on a
// 0 -> 1 start, on stop, and whenever the prescaler or cascade bits change
// while running. These are documented emulator choices.
class TimerBank {
public:
    static constexpr unsigned kTimerCount = 4u;
    static constexpr std::uint32_t kBaseAddress = 0x04000100u;

    // Prescaler divisors indexed by TMxCNT_H bits 0-1.
    static constexpr std::uint32_t kPrescalers[4] = {1u, 64u, 256u, 1024u};
    static constexpr std::uint16_t kControlImplementedMask = 0x00C7u;
    static constexpr std::uint16_t kTimer0ControlImplementedMask = 0x00C3u;

    TimerBank() noexcept = default;

    // Non-owning link to the timer IRQ destination (bits 3-6).
    void attach(InterruptController* interrupts) noexcept { interrupts_ = interrupts; }
    void reset() noexcept;

    // Advances all four timers by `ticks` master-clock cycles (33.513982 MHz).
    // Timers are evaluated in order 0..3 so a cascade overflow propagates
    // through a chain within the same call. Large chunks are exact for counts
    // and final register state; callers that need per-cycle IRQ timing (the
    // machine scheduler) call tick(1).
    void tick(std::uint64_t ticks) noexcept;

    // 16-bit lane access. Indices outside 0..3 are ignored on write and
    // return zero on read; callers validate indices.
    std::uint16_t reload(unsigned index) const noexcept;
    std::uint16_t counter(unsigned index) const noexcept;
    std::uint16_t control(unsigned index) const noexcept;
    void writeReload(unsigned index, std::uint16_t value) noexcept;
    void writeControl(unsigned index, std::uint16_t value) noexcept;

    // Combined 32-bit access at the timer base: L (bits 0-15) then H
    // (bits 16-31), treated as one operation.
    std::uint32_t readWord(unsigned index) const noexcept;
    void writeWord(unsigned index, std::uint32_t value) noexcept;

    bool running(unsigned index) const noexcept;
    bool cascaded(unsigned index) const noexcept;
    bool irqEnabled(unsigned index) const noexcept;
    std::uint16_t prescaler(unsigned index) const noexcept;

private:
    struct Timer {
        std::uint16_t reload = 0u;
        std::uint16_t counter = 0u;
        std::uint16_t control = 0u;
        std::uint32_t phase = 0u;  // timer-clock ticks toward next increment
    };

    // Increments the counter `increments` times, reloading on wrap, and
    // returns how many overflows occurred.
    static std::uint64_t applyIncrements(Timer& timer, std::uint64_t increments) noexcept;

    Timer timers_[kTimerCount]{};
    InterruptController* interrupts_ = nullptr;
};

}  // namespace duet::system
