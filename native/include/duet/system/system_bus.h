#pragma once

#include <cstdint>

#include "duet/cpu/cpu.h"
#include "duet/memory/memory_bus.h"
#include "duet/system/interrupt_controller.h"
#include "duet/system/keypad.h"
#include "duet/system/mmio_bus.h"
#include "duet/system/timers.h"

namespace duet::system {

// CPU bus for the implemented machine: MMIO registers first, then the
// existing memory bus (main RAM, shared/private WRAM, BIOS, WRAMCNT).
//
// The M5 register set is:
//
//   0x04000100-0x0400010F  TM0-TM3, per CPU, 16-bit lanes and 32-bit word
//   0x04000130             KEYINPUT, both CPUs, 16-bit read (writes ignored)
//   0x04000132             KEYCNT, per CPU, 16-bit read/write
//   0x04000208             IME, per CPU, 16-bit and 32-bit read/write
//   0x04000210             IE, per CPU, 32-bit read/write
//   0x04000214             IF, per CPU, 32-bit read/write (write-1-to-clear)
//
// Interrupt controller, timer and KEYCNT registers are private copies: an
// access is dispatched to the backing object of the initiating CPU. An access
// with an unsupported width, an unsupported CPU, or an unmapped address is
// rejected (false) and changes nothing. Fetch calls go straight to memory.
class SystemBus final : public cpu::Bus {
public:
    SystemBus(memory::MemoryBus& memory,
              InterruptController& arm9Interrupts,
              InterruptController& arm7Interrupts,
              TimerBank& arm9Timers,
              TimerBank& arm7Timers,
              Keypad& keypad);
    SystemBus(const SystemBus&) = delete;
    SystemBus& operator=(const SystemBus&) = delete;
    SystemBus(SystemBus&&) = delete;
    SystemBus& operator=(SystemBus&&) = delete;

    const MmioBus& mmio() const noexcept { return mmio_; }
    memory::MemoryBus& memory() noexcept { return memory_; }
    const memory::MemoryBus& memory() const noexcept { return memory_; }

    bool fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override;
    bool fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override;

    bool read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const override;
    bool read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override;
    bool read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override;

    bool write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) override;
    bool write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) override;
    bool write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) override;

private:
    struct TimerSlot {
        TimerBank* bank = nullptr;
        unsigned index = 0u;
    };

    struct KeyCntSlot {
        Keypad* keypad = nullptr;
        cpu::CpuModel cpu = cpu::CpuModel::Arm7Tdmi;
    };

    void addInterruptRegisters(InterruptController& controller, cpu::CpuModel cpu);
    void addTimerRegisters(TimerBank& bank, cpu::CpuModel cpu);

    // MMIO handlers. Register handlers never fail.
    static void readIme(const void* context, std::uint32_t& value);
    static void writeIme(void* context, std::uint32_t value);
    static void readIe(const void* context, std::uint32_t& value);
    static void writeIe(void* context, std::uint32_t value);
    static void readIf(const void* context, std::uint32_t& value);
    static void writeIf(void* context, std::uint32_t value);

    static void readTimerReload(const void* context, std::uint32_t& value);
    static void writeTimerReload(void* context, std::uint32_t value);
    static void readTimerControl(const void* context, std::uint32_t& value);
    static void writeTimerControl(void* context, std::uint32_t value);
    static void readTimerWord(const void* context, std::uint32_t& value);
    static void writeTimerWord(void* context, std::uint32_t value);

    static void readKeyInput(const void* context, std::uint32_t& value);
    static void ignoreWrite(void* context, std::uint32_t value);
    static void readKeyCnt(const void* context, std::uint32_t& value);
    static void writeKeyCnt(void* context, std::uint32_t value);

    memory::MemoryBus& memory_;
    MmioBus mmio_;
    TimerSlot timerSlots_[2][TimerBank::kTimerCount]{};
    KeyCntSlot keyCntSlots_[2]{};
};

}  // namespace duet::system
