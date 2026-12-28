#include "duet/system/machine.h"

namespace duet::system {

Machine::Machine()
    : arm9_(cpu::CpuModel::Arm946eS),
      arm7_(cpu::CpuModel::Arm7Tdmi),
      arm9Interrupts_(cpu::CpuModel::Arm946eS),
      arm7Interrupts_(cpu::CpuModel::Arm7Tdmi),
      bus_(memory_, arm9Interrupts_, arm7Interrupts_, arm9Timers_, arm7Timers_, keypad_) {
    arm9Interrupts_.attach(&arm9_);
    arm7Interrupts_.attach(&arm7_);
    arm9Timers_.attach(&arm9Interrupts_);
    arm7Timers_.attach(&arm7Interrupts_);
    keypad_.attach(cpu::CpuModel::Arm946eS, &arm9Interrupts_);
    keypad_.attach(cpu::CpuModel::Arm7Tdmi, &arm7Interrupts_);
    reset();
}

void Machine::reset() {
    arm9_.reset();
    arm7_.reset();
    arm9Interrupts_.reset();
    arm7Interrupts_.reset();
    arm9Timers_.reset();
    arm7Timers_.reset();
    keypad_.reset();
    memory_.reset();
    masterCycles_ = 0u;
}

void Machine::stepMasterCycle() {
    // Timers advance first so an overflow on this tick is visible in IF when
    // the CPUs are sampled for interrupts on the same tick.
    arm9Timers_.tick(1u);
    arm7Timers_.tick(1u);

    // Fixed 2:1 interleave: ARM9, ARM7, ARM9 slots within each master tick.
    (void)arm9_.step(bus_);
    (void)arm7_.step(bus_);
    (void)arm9_.step(bus_);

    ++masterCycles_;
}

void Machine::runMasterCycles(std::uint64_t cycles) {
    for (std::uint64_t i = 0u; i < cycles; ++i) {
        stepMasterCycle();
    }
}

}  // namespace duet::system
