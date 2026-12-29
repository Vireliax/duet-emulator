#include "duet/video/display.h"

namespace duet::video {

namespace {

std::uint16_t lycOf(std::uint16_t dispStat) noexcept {
    return static_cast<std::uint16_t>(((dispStat >> 8) & 0xFFu) |
                                      ((dispStat & 0x80u) << 1));
}

}  // namespace

DisplayController::DisplayController() noexcept {
    reset();
}

void DisplayController::attachIrqSinks(IrqCallback arm9Callback, void* arm9Context,
                                       IrqCallback arm7Callback,
                                       void* arm7Context) noexcept {
    irqCallbacks_[0] = arm9Callback;
    irqContexts_[0] = arm9Context;
    irqCallbacks_[1] = arm7Callback;
    irqContexts_[1] = arm7Context;
}

void DisplayController::reset() noexcept {
    dispCnt_.fill(0u);
    for (auto& cnt : bgCnt_) cnt.fill(0u);
    for (auto& hofs : bgHOffset_) hofs.fill(0u);
    for (auto& vofs : bgVOffset_) vofs.fill(0u);
    dispStat_.fill(0u);
    vcount_ = 0u;
    vcountPending_ = 0u;
    vcountWritePending_ = false;
}

std::uint32_t DisplayController::readDispCnt(unsigned engine) const noexcept {
    return engine < 2u ? dispCnt_[engine] : 0u;
}

void DisplayController::writeDispCnt(unsigned engine, std::uint32_t value) noexcept {
    if (engine == kEngineA) {
        dispCnt_[kEngineA] = value;
    } else if (engine == kEngineB) {
        dispCnt_[kEngineB] = value & kEngineBControlMask;
    }
}

std::uint16_t DisplayController::readBgCnt(unsigned engine, unsigned bg) const noexcept {
    if (engine >= 2u || bg >= 4u) {
        return 0u;
    }
    return bgCnt_[engine][bg];
}

void DisplayController::writeBgCnt(unsigned engine, unsigned bg, std::uint16_t value) noexcept {
    if (engine < 2u && bg < 4u) {
        bgCnt_[engine][bg] = value;
    }
}

std::uint16_t DisplayController::readBgHOffset(unsigned engine, unsigned bg) const noexcept {
    if (engine >= 2u || bg >= 4u) {
        return 0u;
    }
    return bgHOffset_[engine][bg];
}

void DisplayController::writeBgHOffset(unsigned engine, unsigned bg, std::uint16_t value) noexcept {
    if (engine < 2u && bg < 4u) {
        bgHOffset_[engine][bg] = value;
    }
}

std::uint16_t DisplayController::readBgVOffset(unsigned engine, unsigned bg) const noexcept {
    if (engine >= 2u || bg >= 4u) {
        return 0u;
    }
    return bgVOffset_[engine][bg];
}

void DisplayController::writeBgVOffset(unsigned engine, unsigned bg, std::uint16_t value) noexcept {
    if (engine < 2u && bg < 4u) {
        bgVOffset_[engine][bg] = value;
    }
}

std::uint16_t DisplayController::readDispStat(cpu::CpuModel cpu) const noexcept {
    return dispStat_[slot(cpu)];
}

void DisplayController::writeDispStat(cpu::CpuModel cpu, std::uint16_t value) noexcept {
    const std::size_t cpuSlot = slot(cpu);
    const std::uint16_t control =
        static_cast<std::uint16_t>(value & kDispStatWritableMask);
    // Keep the three read-only status bits that are currently stored.
    dispStat_[cpuSlot] = static_cast<std::uint16_t>((dispStat_[cpuSlot] & 0x0007u) | control);
    // Re-evaluate the match flag for reads, but do not synthesize an IRQ edge
    // merely because software rewrote DISPSTAT/LYC mid-line.
    updateMatch(cpuSlot, false);
}

void DisplayController::writeVCount(std::uint16_t value) noexcept {
    const std::uint16_t candidate = static_cast<std::uint16_t>(value & 0x1FFu);
    const bool oldInSyncWindow =
        vcount_ >= kSyncFirstLine && vcount_ <= kSyncLastLine;
    const bool newInSyncWindow =
        candidate >= kSyncFirstLine && candidate <= kSyncLastLine;
    if (oldInSyncWindow && newInSyncWindow) {
        vcountPending_ = candidate;
        vcountWritePending_ = true;
    }
}

void DisplayController::raiseFor(std::size_t cpuSlot, std::uint16_t irqBit) noexcept {
    if (irqCallbacks_[cpuSlot] != nullptr) {
        irqCallbacks_[cpuSlot](irqContexts_[cpuSlot], irqBit);
    }
}

void DisplayController::updateMatch(std::size_t cpuSlot, bool applyEdge) noexcept {
    const bool newMatch = vcount_ == lycOf(dispStat_[cpuSlot]);
    const bool oldMatch = (dispStat_[cpuSlot] & 0x0004u) != 0u;
    if (newMatch) {
        dispStat_[cpuSlot] |= 0x0004u;
    } else {
        dispStat_[cpuSlot] = static_cast<std::uint16_t>(dispStat_[cpuSlot] & ~0x0004u);
    }
    if (applyEdge && newMatch && !oldMatch && (dispStat_[cpuSlot] & 0x0020u) != 0u) {
        raiseFor(cpuSlot, kIrqVCount);
    }
}

void DisplayController::lineStart(std::uint32_t physicalLine) noexcept {
    // Apply a latched VCOUNT write at the scanline boundary; otherwise the
    // shared counter simply follows the physical line.
    if (vcountWritePending_) {
        vcount_ = vcountPending_;
        vcountWritePending_ = false;
    } else {
        vcount_ = static_cast<std::uint16_t>(physicalLine & 0x1FFu);
    }

    // VBlank flag is set on lines 192..261 and cleared on 0..191 and 262.
    const bool newVBlank = physicalLine >= kVBlankFirstLine &&
                           physicalLine <= kVBlankLastFlagLine;
    for (std::size_t cpuSlot = 0u; cpuSlot < 2u; ++cpuSlot) {
        const bool oldVBlank = (dispStat_[cpuSlot] & 0x0001u) != 0u;
        if (newVBlank) {
            if (!oldVBlank) {
                dispStat_[cpuSlot] |= 0x0001u;
                if ((dispStat_[cpuSlot] & 0x0008u) != 0u) {
                    raiseFor(cpuSlot, kIrqVBlank);
                }
            }
        } else if (oldVBlank) {
            dispStat_[cpuSlot] =
                static_cast<std::uint16_t>(dispStat_[cpuSlot] & ~0x0001u);
        }

        // Start of a new line clears the HBlank flag.
        dispStat_[cpuSlot] =
            static_cast<std::uint16_t>(dispStat_[cpuSlot] & ~0x0002u);
    }

    updateMatch(0u, true);
    updateMatch(1u, true);
}

void DisplayController::hblankStart() noexcept {
    for (std::size_t cpuSlot = 0u; cpuSlot < 2u; ++cpuSlot) {
        if ((dispStat_[cpuSlot] & 0x0002u) == 0u) {
            dispStat_[cpuSlot] |= 0x0002u;
            if ((dispStat_[cpuSlot] & 0x0010u) != 0u) {
                raiseFor(cpuSlot, kIrqHBlank);
            }
        }
    }
}

}  // namespace duet::video
