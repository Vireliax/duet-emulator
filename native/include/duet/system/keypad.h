#pragma once

#include <cstdint>

#include "duet/cpu/cpu.h"
#include "duet/system/mmio_bus.h"

namespace duet::system {

class InterruptController;

// Shared keypad state for both CPUs: KEYINPUT (0x04000130) and the per-CPU
// KEYCNT copies (0x04000132). It also owns the adjacent ARM7-only RCNT debug
// serial control register (0x04000134), a plain 16-bit read/write latch with
// no modelled serial peer; it resets to 0x8000 as on DS hardware/emulators.
//
// The ten DS buttons are shared by both CPUs and are active-low in KEYINPUT
// bits 0-9 (A, B, Select, Start, Right, Left, Up, Down, R, L): 0 means pressed.
// Bits 10-15 read zero, so with nothing held KEYINPUT reads 0x03FF. Host
// input enters through setButton()/setPressedMask(); the same interface is
// intended for the future Android input adapter.
//
// Each CPU has its own KEYCNT (bits 0-9 select buttons, bit 14 enable,
// bit 15 condition: 0 = any selected button pressed, 1 = all selected buttons
// pressed; bits 10-13 read zero) and its own keypad IRQ (IF bit 12). KEYCNT
// resets to 0.
//
// Keypad IRQ policy: documentation does not pin down edge versus level
// triggering. Duet evaluates the condition whenever a button state actually
// changes (for both CPUs) and whenever a CPU writes its KEYCNT (for that CPU),
// and raises IF bit 12 if the condition holds. Holding a still-satisfied
// condition after software clears IF does not re-raise it; a new key change
// while the condition holds does. An empty selection (bits 0-9 all zero) never
// raises an IRQ, including in AND mode where it would otherwise be vacuously
// true. Enabling KEYCNT while the condition already holds does raise the IRQ.
class Keypad {
public:
    static constexpr std::uint32_t kKeyInputAddress = 0x04000130u;
    static constexpr std::uint32_t kKeyCntAddress = 0x04000132u;
    static constexpr std::uint32_t kRcntAddress = 0x04000134u;
    static constexpr std::uint16_t kRcntResetValue = 0x8000u;
    static constexpr std::uint16_t kKeyInputMask = 0x03FFu;
    static constexpr std::uint16_t kKeyCntMask = 0xC3FFu;
    static constexpr std::uint16_t kCntEnable = 1u << 14;
    static constexpr std::uint16_t kCntAnd = 1u << 15;

    enum class Button : std::uint8_t {
        A = 0,
        B = 1,
        Select = 2,
        Start = 3,
        Right = 4,
        Left = 5,
        Up = 6,
        Down = 7,
        R = 8,
        L = 9,
    };

    Keypad() noexcept = default;

    // Non-owning per-CPU link to the interrupt controller that receives IF
    // bit 12 for this CPU.
    void attach(cpu::CpuModel cpu, InterruptController* interrupts) noexcept;
    void reset() noexcept;

    // Host input interface. `pressed` is true while the button is held.
    void setButton(Button button, bool pressed) noexcept;
    // Bulk form: bit i set means button i (see Button) is held. Only bits 0-9
    // are used. A call that does not change the held set does not re-evaluate
    // the keypad IRQ.
    void setPressedMask(std::uint16_t pressedMask) noexcept;
    std::uint16_t pressedMask() const noexcept { return pressed_; }

    // KEYINPUT value: active-low bits 0-9, upper bits zero.
    std::uint16_t keyInput() const noexcept {
        return static_cast<std::uint16_t>(~pressed_ & kKeyInputMask);
    }

    std::uint16_t keyCnt(cpu::CpuModel cpu) const noexcept;
    void writeKeyCnt(cpu::CpuModel cpu, std::uint16_t value) noexcept;

    std::uint16_t rcnt() const noexcept { return rcnt_; }
    void writeRcnt(std::uint16_t value) noexcept { rcnt_ = value; }

private:
    bool conditionHolds(std::uint16_t control) const noexcept;
    void evaluate(std::size_t slot) noexcept;

    // Bit i set means button i is currently held.
    std::uint16_t pressed_ = 0u;
    // Indexed by cpuIndex(): ARM9 = 0, ARM7 = 1.
    std::uint16_t keyCnt_[2] = {0u, 0u};
    std::uint16_t rcnt_ = kRcntResetValue;
    InterruptController* interrupts_[2] = {nullptr, nullptr};
};

}  // namespace duet::system
