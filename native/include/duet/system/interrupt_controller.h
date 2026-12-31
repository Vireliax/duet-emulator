#pragma once

#include <cstdint>

#include "duet/cpu/cpu.h"

namespace duet::system {

// One CPU's interrupt controller: IME (0x04000208), IE (0x04000210) and IF
// (0x04000214). Both CPUs have a private copy at the same addresses. The
// original DS has no IE2/IF2 registers (those belong to DSi mode, ARM7 only);
// Duet models the original DS, so only IME/IE/IF exist here.
//
// IF is write-1-to-clear: acknowledging a bit clears it, writing 0 leaves it
// unchanged, and software cannot set a pending bit by writing IF. Only the
// IRQ sources implemented for the CPU can become pending. IE also stores only
// implemented bits. The CPU IRQ input is level-triggered:
//
//     line = IME[0] && ((IE & IF) != 0)
//
// and is recomputed on every change to IME, IE, or IF. DS peripherals are not
// routed to FIQ; FIQ remains a CPU-level input that this block never drives.
class InterruptController {
public:
    static constexpr std::uint32_t kImeAddress = 0x04000208u;
    static constexpr std::uint32_t kIeAddress = 0x04000210u;
    static constexpr std::uint32_t kIfAddress = 0x04000214u;

    // Implemented IE/IF bits on the original DS. Bits 0-2 are display
    // events, 3-6 timers 0-3, 7 ARM7 SIO/RTC, 8-11 DMA 0-3, 12 keypad, 13
    // GBA-slot IRQ, 16-20 IPC/game-card, 21 ARM9 geometry FIFO, 22-24 ARM7
    // hinge/SPI/Wi-Fi. Everything else reads zero and ignores writes.
    // Hardware hardwiring of the unused bits is inferred from documentation
    // ("not used"); Duet's deterministic choice is read-as-zero /
    // ignore-write.
    static constexpr std::uint32_t kArm9ImplementedBits = 0x003F3F7Fu;
    static constexpr std::uint32_t kArm7ImplementedBits = 0x01DF3FFFu;

    // IRQ bit assignments used by system devices.
    static constexpr unsigned kTimer0Bit = 3u;
    static constexpr unsigned kTimer3Bit = 6u;
    static constexpr unsigned kRtcBit = 7u;  // ARM7 SIO/RTC */INT falling edge
    static constexpr unsigned kDma0Bit = 8u;
    static constexpr unsigned kDma3Bit = 11u;
    static constexpr unsigned kKeypadBit = 12u;
    static constexpr unsigned kIpcSyncBit = 16u;
    static constexpr unsigned kIpcSendEmptyBit = 17u;
    static constexpr unsigned kIpcRecvNotEmptyBit = 18u;
    static constexpr unsigned kGameCardTransferBit = 19u;
    static constexpr unsigned kGameCardIreqMcBit = 20u;
    static constexpr unsigned kDmaBit(unsigned channel) noexcept {
        return kDma0Bit + channel;
    }

    explicit InterruptController(cpu::CpuModel cpu) noexcept;

    // Non-owning link to the CPU whose IRQ line this controller drives.
    // Attaching immediately applies the current line state.
    void attach(cpu::Cpu* cpu) noexcept;
    void reset() noexcept;

    cpu::CpuModel cpu() const noexcept { return cpu_; }
    std::uint32_t implementedBits() const noexcept { return implemented_; }

    bool ime() const noexcept { return ime_; }
    std::uint32_t ie() const noexcept { return ie_; }
    std::uint32_t pending() const noexcept { return pending_; }
    bool line() const noexcept { return ime_ && (ie_ & pending_) != 0u; }
    // True when at least one enabled interrupt source is pending (IE & IF),
    // independent of IME. ARM7 HALT wake-up uses this condition.
    bool anyEnabledPending() const noexcept { return (ie_ & pending_) != 0u; }

    void setIme(bool enabled) noexcept;
    void setIe(std::uint32_t value) noexcept;

    // Marks every implemented source in `bits` pending (OR into IF).
    void raise(std::uint32_t bits) noexcept;
    // Acknowledges (clears) every implemented source in `bits`.
    void acknowledge(std::uint32_t bits) noexcept;

    // Register-level helpers for the MMIO table.
    std::uint32_t readIme() const noexcept { return ime_ ? 1u : 0u; }
    std::uint32_t readIe() const noexcept { return ie_; }
    std::uint32_t readIf() const noexcept { return pending_; }
    void writeIme(std::uint32_t value) noexcept;
    void writeIe(std::uint32_t value) noexcept;
    void writeIf(std::uint32_t value) noexcept;

private:
    void updateLine() noexcept;

    cpu::CpuModel cpu_;
    std::uint32_t implemented_;
    cpu::Cpu* attached_ = nullptr;
    bool ime_ = false;
    std::uint32_t ie_ = 0u;
    std::uint32_t pending_ = 0u;
};

}  // namespace duet::system
