#pragma once

#include <array>
#include <cstdint>

#include "duet/cpu/cpu.h"

namespace duet::system {

class InterruptController;

// ARM9 <-> ARM7 inter-processor communication: IPCSYNC, IPCFIFOCNT,
// IPCFIFOSEND and IPCFIFORECV.
//
// State is shared by both CPUs. Each CPU has its own view/control of IPCSYNC
// and IPCFIFOCNT, while the two 16-word FIFO queues are the two directions
// between the CPUs: a word written to IPCFIFOSEND by ARM9 is read from
// IPCFIFORECV by ARM7 and vice versa.
//
// IPCSYNC (0x04000180, 16-bit): bits 0-3 read the other CPU's output nibble;
// bits 8-11 are this CPU's output nibble; bit 13 write sends an IRQ to the
// other CPU when that CPU's bit 14 is set; bit 14 is this CPU's enable for
// received sync IRQs (IF bit 16). Reserved bits and bit 13 read zero.
//
// IPCFIFOCNT (0x04000184, 16-bit): bit 0 send empty, bit 1 send full,
// bit 2 send-empty IRQ enable, bit 3 write-only flush of this CPU's send
// queue, bit 8 receive empty, bit 9 receive full, bit 10 receive-not-empty
// IRQ enable, bit 14 error (write 1 to acknowledge), bit 15 FIFO enable.
// Reset read value is 0x0101 (both sides empty). FIFO IRQs are edge triggered:
// IF bit 17 rises when (bit2 && send empty) goes 0 -> 1, and IF bit 18 rises
// when (bit10 && !receive empty) goes 0 -> 1.
//
// A 32-bit write to IPCFIFOSEND pushes one word when the local FIFO enable is
// set and the queue is not full; otherwise the write is ignored (disabled) or
// sets the local error bit (full). A 32-bit read from IPCFIFORECV returns and
// pops the oldest word when enabled; when disabled it returns the oldest word
// without popping; when empty it sets the error bit and returns the most
// recently popped word, or zero if none has been received since reset or the
// queue was flushed. Flushing an empty/nonempty queue clears the peer's
// last-received latch to zero. Subword FIFO accesses and subword SEND writes
// are intentionally unsupported in Duet (their hardware behavior is not
// documented consistently); only the documented native widths are accepted.
class Ipc {
public:
    static constexpr std::uint32_t kSyncAddress = 0x04000180u;
    static constexpr std::uint32_t kFifoControlAddress = 0x04000184u;
    static constexpr std::uint32_t kFifoSendAddress = 0x04000188u;
    static constexpr std::uint32_t kFifoRecvAddress = 0x04100000u;

    static constexpr std::size_t kFifoCapacity = 16u;

    static constexpr std::uint16_t kSyncOutputMask = 0x0F00u;
    static constexpr std::uint16_t kSyncIrqEnable = 0x4000u;
    static constexpr std::uint16_t kSyncIrqSend = 0x2000u;

    static constexpr std::uint16_t kFifoControlMask = 0x8404u;  // bits 2, 10, 15
    static constexpr std::uint16_t kFifoSendEmpty = 0x0001u;
    static constexpr std::uint16_t kFifoSendFull = 0x0002u;
    static constexpr std::uint16_t kFifoError = 0x4000u;
    static constexpr std::uint16_t kFifoEnable = 0x8000u;

    static constexpr unsigned kSyncIrqBit = 16u;
    static constexpr unsigned kSendEmptyIrqBit = 17u;
    static constexpr unsigned kRecvNotEmptyIrqBit = 18u;

    Ipc() noexcept = default;

    // Non-owning per-CPU link to the interrupt controllers receiving IF bits
    // 16-18. Attachments survive reset().
    void attach(cpu::CpuModel cpu, InterruptController* interrupts) noexcept;
    void reset() noexcept;

    std::uint16_t readSync(cpu::CpuModel cpu) const noexcept;
    void writeSync(cpu::CpuModel cpu, std::uint16_t value) noexcept;
    std::uint16_t readFifoControl(cpu::CpuModel cpu) const noexcept;
    void writeFifoControl(cpu::CpuModel cpu, std::uint16_t value) noexcept;
    void writeFifoSend(cpu::CpuModel cpu, std::uint32_t value) noexcept;
    std::uint32_t readFifoRecv(cpu::CpuModel cpu) noexcept;

private:
    struct Queue {
        std::array<std::uint32_t, kFifoCapacity> words{};
        std::size_t head = 0u;
        std::size_t size = 0u;

        bool empty() const noexcept { return size == 0u; }
        bool full() const noexcept { return size == kFifoCapacity; }
        void push(std::uint32_t value) noexcept;
        std::uint32_t front() const noexcept { return words[head]; }
        void pop() noexcept;
        void clear() noexcept;
    };

    static std::size_t slotOf(cpu::CpuModel cpu) noexcept {
        return cpu == cpu::CpuModel::Arm946eS ? 0u : 1u;
    }
    static std::size_t peerOf(std::size_t slot) noexcept { return slot ^ 1u; }

    void observeIrqConditions() noexcept;

    std::array<Queue, 2> queues_{};
    std::array<std::uint16_t, 2> syncOutput_{};
    std::array<bool, 2> syncIrqEnable_{};
    std::array<std::uint16_t, 2> fifoControl_{};
    std::array<bool, 2> fifoError_{};
    std::array<std::uint32_t, 2> lastReceived_{};
    std::array<bool, 2> sendIrqCondition_{};
    std::array<bool, 2> recvIrqCondition_{};
    std::array<InterruptController*, 2> interrupts_{};
};

}  // namespace duet::system
