#include "duet/system/dma.h"

#include "duet/system/interrupt_controller.h"
#include "duet/system/system_bus.h"

namespace duet::system {

DmaController::DmaController(cpu::CpuModel cpu) noexcept : cpu_(cpu) {}

void DmaController::reset() noexcept {
    channels_ = {};
    fill_ = {};
    currentCycle_ = 0u;
}

unsigned DmaController::countBits(unsigned channel) const noexcept {
    if (isArm9()) {
        return 21u;
    }
    return channel == 3u ? 16u : 14u;
}

std::uint32_t DmaController::countMask(unsigned channel) const noexcept {
    return (1u << countBits(channel)) - 1u;
}

std::uint32_t DmaController::countControlMask(unsigned channel) const noexcept {
    const std::uint32_t control =
        isArm9() ? 0xFFE00000u : 0xF7E00000u;  // ARM7 bit 27 unused
    return control | countMask(channel);
}

std::uint32_t DmaController::sourceAddressMask(unsigned channel) const noexcept {
    if (isArm9()) {
        return 0x0FFFFFFFu;
    }
    // NDS7 inherits the GBA channel limits: DMA0 source is internal memory
    // (27 bits); DMA1-3 sources may use 28 bits.
    return channel == 0u ? 0x07FFFFFFu : 0x0FFFFFFFu;
}

std::uint32_t DmaController::destinationAddressMask(unsigned channel) const noexcept {
    if (isArm9()) {
        return 0x0FFFFFFFu;
    }
    // NDS7 DMA0-2 destinations are internal memory (27 bits); DMA3 uses 28.
    return channel <= 2u ? 0x07FFFFFFu : 0x0FFFFFFFu;
}

std::uint32_t DmaController::effectiveCount(unsigned channel) const noexcept {
    const std::uint32_t raw = channels_[channel].cnt & countMask(channel);
    if (raw == 0u) {
        return 1u << countBits(channel);
    }
    return raw;
}

std::uint32_t DmaController::readSad(unsigned channel) const noexcept {
    return channel < kChannelCount ? channels_[channel].sad : 0u;
}

std::uint32_t DmaController::readDad(unsigned channel) const noexcept {
    return channel < kChannelCount ? channels_[channel].dad : 0u;
}

std::uint32_t DmaController::readCount(unsigned channel) const noexcept {
    return channel < kChannelCount ? (channels_[channel].cnt & 0xFFFFu) : 0u;
}

std::uint32_t DmaController::readControl(unsigned channel) const noexcept {
    return channel < kChannelCount ? ((channels_[channel].cnt >> 16) & 0xFFFFu) : 0u;
}

std::uint32_t DmaController::readCnt(unsigned channel) const noexcept {
    return channel < kChannelCount ? channels_[channel].cnt : 0u;
}

std::uint32_t DmaController::readFill(unsigned channel) const noexcept {
    if (!isArm9() || channel >= kChannelCount) {
        return 0u;
    }
    return fill_[channel];
}

void DmaController::writeSad(unsigned channel, std::uint32_t value) noexcept {
    if (channel >= kChannelCount) {
        return;
    }
    channels_[channel].sad = value & sourceAddressMask(channel);
}

void DmaController::writeDad(unsigned channel, std::uint32_t value) noexcept {
    if (channel >= kChannelCount) {
        return;
    }
    channels_[channel].dad = value & destinationAddressMask(channel);
}

void DmaController::writeCount(unsigned channel, std::uint16_t value) noexcept {
    if (channel >= kChannelCount) {
        return;
    }
    const std::uint32_t next = (channels_[channel].cnt & 0xFFFF0000u) |
                               (static_cast<std::uint32_t>(value) & 0xFFFFu);
    writeCntValue(channel, next);
}

void DmaController::writeControl(unsigned channel, std::uint16_t value) noexcept {
    if (channel >= kChannelCount) {
        return;
    }
    const std::uint32_t next = (channels_[channel].cnt & 0x0000FFFFu) |
                               (static_cast<std::uint32_t>(value) << 16);
    writeCntValue(channel, next);
}

void DmaController::writeCnt(unsigned channel, std::uint32_t value) noexcept {
    if (channel >= kChannelCount) {
        return;
    }
    writeCntValue(channel, value);
}

void DmaController::writeFill(unsigned channel, std::uint32_t value) noexcept {
    if (!isArm9() || channel >= kChannelCount) {
        return;
    }
    fill_[channel] = value;
}

void DmaController::writeCntValue(unsigned channel, std::uint32_t value) noexcept {
    Channel& c = channels_[channel];
    const bool wasEnabled = (c.cnt & kEnableBit) != 0u;
    c.cnt = value & countControlMask(channel);
    const bool isEnabled = (c.cnt & kEnableBit) != 0u;

    if (!wasEnabled && isEnabled) {
        armChannel(channel);
    } else if (wasEnabled && !isEnabled) {
        disarmChannel(channel);
    }
}

void DmaController::armChannel(unsigned channel) noexcept {
    Channel& c = channels_[channel];
    c.curSrc = c.sad;
    c.curDst = c.dad;
    c.remaining = 0u;
    c.startPending = false;
    c.active = false;
    c.startDue = 0u;
    c.nextUnitCycle = 0u;

    if (triggerMode(channel) == Trigger::Immediate) {
        c.startPending = true;
        c.startDue = currentCycle_ + kImmediateStartDelay;
    }
}

void DmaController::disarmChannel(unsigned channel) noexcept {
    Channel& c = channels_[channel];
    c.startPending = false;
    c.active = false;
    c.remaining = 0u;
    c.startDue = 0u;
    c.nextUnitCycle = 0u;
}

bool DmaController::enabled(unsigned channel) const noexcept {
    return channel < kChannelCount && (channels_[channel].cnt & kEnableBit) != 0u;
}

bool DmaController::channelActive(unsigned channel) const noexcept {
    return channel < kChannelCount &&
           (channels_[channel].startPending || channels_[channel].active);
}

bool DmaController::busy() const noexcept {
    for (const Channel& c : channels_) {
        if (c.startPending || c.active) {
            return true;
        }
    }
    return false;
}

DmaController::Trigger DmaController::triggerMode(unsigned channel) const noexcept {
    if (channel >= kChannelCount) {
        return Trigger::Immediate;
    }
    const std::uint32_t cnt = channels_[channel].cnt;
    if (isArm9()) {
        switch ((cnt >> 27) & 7u) {
        case 0u:
            return Trigger::Immediate;
        case 1u:
            return Trigger::VBlank;
        case 2u:
            return Trigger::HBlank;
        case 3u:
            return Trigger::DisplayStart;
        case 4u:
            return Trigger::MainMemoryDisplay;
        case 5u:
            return Trigger::DsCartridge;
        case 6u:
            return Trigger::GbaCartridge;
        default:
            return Trigger::GeometryFifo;
        }
    }

    switch ((cnt >> 28) & 3u) {
    case 0u:
        return Trigger::Immediate;
    case 1u:
        return Trigger::VBlank;
    case 2u:
        return Trigger::DsCartridge;
    default:
        return (channel == 0u || channel == 2u) ? Trigger::Wireless
                                                : Trigger::GbaCartridge;
    }
}

void DmaController::tick(std::uint64_t cycle) noexcept {
    currentCycle_ = cycle;

    for (unsigned channel = 0u; channel < kChannelCount; ++channel) {
        Channel& c = channels_[channel];
        if (c.startPending && cycle >= c.startDue) {
            c.startPending = false;
            beginPass(channel, cycle);
        }
    }

    // The lowest-numbered active channel has priority and keeps lower
    // channels paused until its pass finishes. One unit is moved at most once
    // per master tick for this controller.
    for (unsigned channel = 0u; channel < kChannelCount; ++channel) {
        Channel& c = channels_[channel];
        if (!c.active) {
            continue;
        }
        if (c.nextUnitCycle <= cycle) {
            runUnit(channel, cycle);
        }
        return;
    }
}

void DmaController::trigger(Trigger trigger, std::uint64_t cycle) noexcept {
    currentCycle_ = cycle;
    if (trigger == Trigger::Immediate) {
        return;
    }
    for (unsigned channel = 0u; channel < kChannelCount; ++channel) {
        Channel& c = channels_[channel];
        if ((c.cnt & kEnableBit) == 0u || c.startPending || c.active) {
            continue;
        }
        if (triggerMode(channel) != trigger) {
            continue;
        }
        beginPass(channel, cycle);
    }
}

void DmaController::beginPass(unsigned channel, std::uint64_t cycle) noexcept {
    Channel& c = channels_[channel];
    c.remaining = effectiveCount(channel);
    if (((c.cnt >> kDestControlShift) & 3u) == 3u) {
        c.curDst = c.dad;
    }
    // Source mode 3 is documented as prohibited. Reloading the source at pass
    // start (increment/reload) is a deterministic emulator choice.
    if (((c.cnt >> kSourceControlShift) & 3u) == 3u) {
        c.curSrc = c.sad;
    }
    c.active = true;
    c.nextUnitCycle = cycle;
}

std::uint32_t DmaController::advanceAddress(std::uint32_t pointer, unsigned mode,
                                            std::uint32_t unitSize,
                                            std::uint32_t mask) noexcept {
    switch (mode) {
    case 0u:  // increment
    case 3u:  // increment/reload: increment during the pass
        return (pointer + unitSize) & mask;
    case 1u:  // decrement
        return (pointer - unitSize) & mask;
    default:  // fixed
        return pointer & mask;
    }
}

void DmaController::runUnit(unsigned channel, std::uint64_t cycle) noexcept {
    Channel& c = channels_[channel];
    const std::uint32_t unitSize = (c.cnt & kUnit32Bit) != 0u ? 4u : 2u;
    const unsigned destMode = (c.cnt >> kDestControlShift) & 3u;
    const unsigned srcMode = (c.cnt >> kSourceControlShift) & 3u;
    const std::uint32_t srcMask = sourceAddressMask(channel);
    const std::uint32_t dstMask = destinationAddressMask(channel);
    const std::uint32_t src = (c.curSrc & srcMask) & ~(unitSize - 1u);
    const std::uint32_t dst = (c.curDst & dstMask) & ~(unitSize - 1u);

    std::uint32_t value = 0u;
    if (bus_ != nullptr) {
        if (unitSize == 4u) {
            std::uint32_t read = 0u;
            if (bus_->read32(cpu_, src, read)) {
                value = read;
            }
            (void)bus_->write32(cpu_, dst, value);
        } else {
            std::uint16_t read = 0u;
            if (bus_->read16(cpu_, src, read)) {
                value = read;
            }
            (void)bus_->write16(cpu_, dst, static_cast<std::uint16_t>(value));
        }
    }

    // A DMA access can target MMIO, including this controller's registers. If
    // that access disabled the channel, the pass has been cancelled.
    if (!c.active) {
        return;
    }

    c.curSrc = advanceAddress(c.curSrc, srcMode, unitSize, srcMask);
    c.curDst = advanceAddress(c.curDst, destMode, unitSize, dstMask);
    --c.remaining;

    if (c.remaining == 0u) {
        finishPass(channel);
    } else {
        c.nextUnitCycle = cycle + kCyclesPerUnit;
    }
}

void DmaController::finishPass(unsigned channel) noexcept {
    Channel& c = channels_[channel];
    c.active = false;
    c.remaining = 0u;
    if ((c.cnt & kRepeatBit) == 0u) {
        c.cnt &= ~kEnableBit;
    }
    if ((c.cnt & kIrqBit) != 0u && interrupts_ != nullptr) {
        interrupts_->raise(1u << (kIrqBaseBit + channel));
    }
}

}  // namespace duet::system
