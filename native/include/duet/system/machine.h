#pragma once

#include <cstdint>

#include "duet/cpu/cpu.h"
#include "duet/memory/memory_bus.h"
#include "duet/system/interrupt_controller.h"
#include "duet/system/keypad.h"
#include "duet/system/system_bus.h"
#include "duet/system/timers.h"

namespace duet::system {

// The original DS system so far: two CPUs, the memory/MMIO bus, both
// interrupt controllers, both timer banks, the keypad, and a deterministic
// shared master clock.
//
// Clock model: one master tick is one 33.513982 MHz cycle (the bus clock and
// the timer clock for both CPUs). On every tick both timer banks advance by
// one cycle, then the CPUs receive instruction slots in the fixed order
// ARM9, ARM7, ARM9: two ARM9 slots and one ARM7 slot per master tick, which
// matches the 2:1 ARM9:ARM7 core clock ratio when each instruction is given
// one core-clock slot. This is a deterministic interleaving, not a
// cycle-accurate timing model: instructions do not consume memory wait states
// or multi-cycle latencies.
class Machine {
public:
    static constexpr std::uint32_t kMasterClockHz = 33513982u;

    Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;
    Machine(Machine&&) = delete;
    Machine& operator=(Machine&&) = delete;

    // Resets both CPUs, interrupt controllers, timer banks, keypad input and
    // KEYCNT, WRAMCNT, and the master clock. Main RAM, WRAM backing contents
    // and host-uploaded BIOS images are retained.
    void reset();

    cpu::Cpu& arm9() noexcept { return arm9_; }
    cpu::Cpu& arm7() noexcept { return arm7_; }
    const cpu::Cpu& arm9() const noexcept { return arm9_; }
    const cpu::Cpu& arm7() const noexcept { return arm7_; }

    InterruptController& arm9Interrupts() noexcept { return arm9Interrupts_; }
    InterruptController& arm7Interrupts() noexcept { return arm7Interrupts_; }
    const InterruptController& arm9Interrupts() const noexcept { return arm9Interrupts_; }
    const InterruptController& arm7Interrupts() const noexcept { return arm7Interrupts_; }

    TimerBank& arm9Timers() noexcept { return arm9Timers_; }
    TimerBank& arm7Timers() noexcept { return arm7Timers_; }
    const TimerBank& arm9Timers() const noexcept { return arm9Timers_; }
    const TimerBank& arm7Timers() const noexcept { return arm7Timers_; }

    Keypad& keypad() noexcept { return keypad_; }
    const Keypad& keypad() const noexcept { return keypad_; }

    memory::MemoryBus& memory() noexcept { return memory_; }
    const memory::MemoryBus& memory() const noexcept { return memory_; }

    SystemBus& bus() noexcept { return bus_; }
    const SystemBus& bus() const noexcept { return bus_; }

    // Number of master ticks executed since construction or the last reset().
    std::uint64_t masterCycles() const noexcept { return masterCycles_; }

    // Advances the machine by exactly one master tick: timers tick once, then
    // ARM9, ARM7, ARM9 each execute one instruction slot (or take a sampled
    // exception) through the system bus.
    void stepMasterCycle();

    // Repeats stepMasterCycle() `cycles` times.
    void runMasterCycles(std::uint64_t cycles);

private:
    cpu::Cpu arm9_;
    cpu::Cpu arm7_;
    memory::MemoryBus memory_;
    InterruptController arm9Interrupts_;
    InterruptController arm7Interrupts_;
    TimerBank arm9Timers_;
    TimerBank arm7Timers_;
    Keypad keypad_;
    SystemBus bus_;
    std::uint64_t masterCycles_ = 0u;
};

}  // namespace duet::system
