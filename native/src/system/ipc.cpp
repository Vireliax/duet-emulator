#include "duet/system/ipc.h"

#include "duet/system/interrupt_controller.h"

namespace duet::system {

void Ipc::Queue::push(std::uint32_t value) noexcept {
    if (size >= kFifoCapacity) {
        return;
    }
    words[(head + size) % kFifoCapacity] = value;
    ++size;
}

void Ipc::Queue::pop() noexcept {
    if (size == 0u) {
        return;
    }
    head = (head + 1u) % kFifoCapacity;
    --size;
}

void Ipc::Queue::clear() noexcept {
    head = 0u;
    size = 0u;
}

void Ipc::attach(cpu::CpuModel cpu, InterruptController* interrupts) noexcept {
    interrupts_[slotOf(cpu)] = interrupts;
}

void Ipc::reset() noexcept {
    queues_ = {};
    syncOutput_.fill(0u);
    syncIrqEnable_.fill(false);
    fifoControl_.fill(0u);
    fifoError_.fill(false);
    lastReceived_.fill(0u);
    sendIrqCondition_.fill(false);
    recvIrqCondition_.fill(false);
}

std::uint16_t Ipc::readSync(cpu::CpuModel cpu) const noexcept {
    const std::size_t slot = slotOf(cpu);
    const std::size_t peer = peerOf(slot);
    std::uint16_t value = static_cast<std::uint16_t>(syncOutput_[peer] & 0x000Fu);
    value |= static_cast<std::uint16_t>((syncOutput_[slot] & 0x000Fu) << 8);
    if (syncIrqEnable_[slot]) {
        value |= kSyncIrqEnable;
    }
    return value;
}

void Ipc::writeSync(cpu::CpuModel cpu, std::uint16_t value) noexcept {
    const std::size_t slot = slotOf(cpu);
    const std::size_t peer = peerOf(slot);
    syncOutput_[slot] = static_cast<std::uint16_t>((value & kSyncOutputMask) >> 8);
    syncIrqEnable_[slot] = (value & kSyncIrqEnable) != 0u;

    if ((value & kSyncIrqSend) != 0u && syncIrqEnable_[peer] &&
        interrupts_[peer] != nullptr) {
        interrupts_[peer]->raise(1u << kSyncIrqBit);
    }
}

std::uint16_t Ipc::readFifoControl(cpu::CpuModel cpu) const noexcept {
    const std::size_t slot = slotOf(cpu);
    const std::size_t peer = peerOf(slot);
    std::uint16_t value = fifoControl_[slot];
    if (queues_[slot].empty()) {
        value |= kFifoSendEmpty;
    }
    if (queues_[slot].full()) {
        value |= kFifoSendFull;
    }
    if (queues_[peer].empty()) {
        value |= 0x0100u;
    }
    if (queues_[peer].full()) {
        value |= 0x0200u;
    }
    if (fifoError_[slot]) {
        value |= kFifoError;
    }
    return value;
}

void Ipc::writeFifoControl(cpu::CpuModel cpu, std::uint16_t value) noexcept {
    const std::size_t slot = slotOf(cpu);
    if ((value & 0x0008u) != 0u) {
        queues_[slot].clear();
        lastReceived_[peerOf(slot)] = 0u;
    }
    if ((value & kFifoError) != 0u) {
        fifoError_[slot] = false;
    }
    fifoControl_[slot] = static_cast<std::uint16_t>(value & kFifoControlMask);
    observeIrqConditions();
}

void Ipc::writeFifoSend(cpu::CpuModel cpu, std::uint32_t value) noexcept {
    const std::size_t slot = slotOf(cpu);
    if ((fifoControl_[slot] & kFifoEnable) == 0u) {
        return;  // Disabled: ignored, no error.
    }
    if (queues_[slot].full()) {
        fifoError_[slot] = true;
        return;
    }
    queues_[slot].push(value);
    observeIrqConditions();
}

std::uint32_t Ipc::readFifoRecv(cpu::CpuModel cpu) noexcept {
    const std::size_t slot = slotOf(cpu);
    const std::size_t peer = peerOf(slot);
    Queue& receive = queues_[peer];

    if (receive.empty()) {
        fifoError_[slot] = true;
        return lastReceived_[slot];
    }

    const std::uint32_t word = receive.front();
    if ((fifoControl_[slot] & kFifoEnable) == 0u) {
        return word;  // Disabled: peek without popping.
    }

    receive.pop();
    lastReceived_[slot] = word;
    observeIrqConditions();
    return word;
}

void Ipc::observeIrqConditions() noexcept {
    for (std::size_t slot = 0u; slot < 2u; ++slot) {
        const bool sendEmpty =
            (fifoControl_[slot] & 0x0004u) != 0u && queues_[slot].empty();
        const bool recvNotEmpty =
            (fifoControl_[slot] & 0x0400u) != 0u &&
            !queues_[peerOf(slot)].empty();

        if (interrupts_[slot] != nullptr) {
            if (sendEmpty && !sendIrqCondition_[slot]) {
                interrupts_[slot]->raise(1u << kSendEmptyIrqBit);
            }
            if (recvNotEmpty && !recvIrqCondition_[slot]) {
                interrupts_[slot]->raise(1u << kRecvNotEmptyIrqBit);
            }
        }
        sendIrqCondition_[slot] = sendEmpty;
        recvIrqCondition_[slot] = recvNotEmpty;
    }
}

}  // namespace duet::system
