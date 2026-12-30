#include "duet/video/video_memory.h"

#include <cstring>

namespace duet::video {

namespace {

constexpr std::uint32_t kBankAD = 128u * 1024u;

constexpr std::uint32_t kAbgBase = 0x06000000u;
constexpr std::uint32_t kAbgEnd = 0x06200000u;
constexpr std::uint32_t kBbgBase = 0x06200000u;
constexpr std::uint32_t kBbgEnd = 0x06400000u;
constexpr std::uint32_t kAobjBase = 0x06400000u;
constexpr std::uint32_t kAobjEnd = 0x06600000u;
constexpr std::uint32_t kBobjBase = 0x06600000u;
constexpr std::uint32_t kBobjEnd = 0x06800000u;
constexpr std::uint32_t kArm7VramBase = 0x06000000u;
constexpr std::uint32_t kArm7VramEnd = 0x06040000u;

}  // namespace

VideoMemory::VideoMemory() noexcept
    : vram_(std::make_unique<std::uint8_t[]>(kVramSize)),
      palette_(std::make_unique<std::uint8_t[]>(kPaletteMirrorSize)),
      oam_(std::make_unique<std::uint8_t[]>(kOamMirrorSize)) {
    rebuildMapping();
}

void VideoMemory::reset() noexcept {
    bankControl_.fill(0u);
    rebuildMapping();
}

bool VideoMemory::isBankControlAddress(std::uint32_t address) noexcept {
    return bankForControlAddress(address) < kBankCount;
}

unsigned VideoMemory::bankForControlAddress(std::uint32_t address) noexcept {
    for (unsigned i = 0u; i < kBankCount; ++i) {
        if (kBankControlAddresses[i] == address) {
            return i;
        }
    }
    return kBankCount;
}

void VideoMemory::writeBankControl(unsigned bank, std::uint8_t value) noexcept {
    if (bank >= kBankCount) {
        return;
    }
    bankControl_[bank] = static_cast<std::uint8_t>(value & kBankMasks[bank]);
    rebuildMapping();
}

std::uint8_t VideoMemory::readBankControl(unsigned bank) const noexcept {
    return bank < kBankCount ? bankControl_[bank] : 0u;
}

bool VideoMemory::bankEnabled(unsigned bank) const noexcept {
    return bank < kBankCount && (bankControl_[bank] & 0x80u) != 0u;
}

unsigned VideoMemory::bankMode(unsigned bank) const noexcept {
    return bank < kBankCount ? static_cast<unsigned>(bankControl_[bank] & 0x07u) : 0u;
}

unsigned VideoMemory::bankOffset(unsigned bank) const noexcept {
    return bank < kBankCount ? static_cast<unsigned>((bankControl_[bank] >> 3) & 0x03u) : 0u;
}

std::uint8_t VideoMemory::vramStat() const noexcept {
    std::uint8_t value = 0u;
    if (bankEnabled(2u) && bankMode(2u) == 2u) {
        value |= 0x01u;
    }
    if (bankEnabled(3u) && bankMode(3u) == 2u) {
        value |= 0x02u;
    }
    return value;
}

void VideoMemory::clearSlots() noexcept {
    for (auto& slot : aBgSlots_) slot = Slot{};
    for (auto& slot : aObjSlots_) slot = Slot{};
    for (auto& slot : bBgSlots_) slot = Slot{};
    for (auto& slot : bObjSlots_) slot = Slot{};
    for (auto& slot : aBgExtSlots_) slot = Slot{};
    for (auto& slot : aObjExtSlots_) slot = Slot{};
    for (auto& slot : bBgExtSlots_) slot = Slot{};
    for (auto& slot : bObjExtSlots_) slot = Slot{};
}

void VideoMemory::addSource(Slot* slots, unsigned slotCount, unsigned slot,
                            unsigned bank, std::uint32_t bankOffset) noexcept {
    if (slots == nullptr || slot >= slotCount || bank >= kBankCount ||
        slot >= kBankCount * 4u) {
        return;
    }
    Slot& target = slots[slot];
    if (target.count >= kBankCount) {
        return;
    }
    target.sources[target.count].bank = static_cast<std::uint8_t>(bank);
    target.sources[target.count].offset = bankOffset;
    ++target.count;
}

void VideoMemory::rebuildMapping() noexcept {
    clearSlots();
    for (unsigned bank = 0u; bank < kBankCount; ++bank) {
        mapBank(bank, bankEnabled(bank), bankMode(bank), bankOffset(bank));
    }
}

void VideoMemory::mapBank(unsigned bank, bool enabled, unsigned mode,
                          unsigned ofs) noexcept {
    if (!enabled) {
        return;
    }

    // F/G: 16 KiB banks appear in the two 16 KiB slots of the 32 KiB block
    // selected by OFS (slots base and base+2), matching melonDS's mapping.
    auto addFg = [&](Slot* slots, unsigned slotCount, unsigned bankIndex,
                     unsigned offset) {
        const unsigned base = (offset & 0x1u) + ((offset & 0x2u) << 1);
        addSource(slots, slotCount, base, bankIndex, 0u);
        addSource(slots, slotCount, base + 2u, bankIndex, 0u);
    };

    switch (static_cast<Bank>(bank)) {
    case Bank::A:
    case Bank::B:
        if (mode == 1u) {
            if (ofs < 4u) {
                for (unsigned i = 0u; i < 8u; ++i) {
                    addSource(aBgSlots_.data(), kABgSlots, ofs * 8u + i, bank,
                              i * kSlotSize);
                }
            }
        } else if (mode == 2u) {
            if ((ofs & 0x2u) == 0u) {
                const unsigned first = (ofs & 0x1u) * 8u;
                for (unsigned i = 0u; i < 8u; ++i) {
                    addSource(aObjSlots_.data(), kAObjSlots, first + i, bank,
                              i * kSlotSize);
                }
            }
        }
        // mode 0 (LCDC) is handled by the fixed LCDC address decoder;
        // mode 3 (texture) has no CPU or 2D rendering map.
        break;
    case Bank::C:
    case Bank::D:
        if (mode == 1u) {
            if (ofs < 4u) {
                for (unsigned i = 0u; i < 8u; ++i) {
                    addSource(aBgSlots_.data(), kABgSlots, ofs * 8u + i, bank,
                              i * kSlotSize);
                }
            }
        } else if (mode == 2u) {
            // ARM7 work RAM is decoded directly by readArm7VramByte.
        } else if (mode == 4u) {
            if (bank == static_cast<unsigned>(Bank::C)) {
                for (unsigned i = 0u; i < kBbgSlots; ++i) {
                    addSource(bBgSlots_.data(), kBbgSlots, i, bank, i * kSlotSize);
                }
            } else {
                for (unsigned i = 0u; i < kBObjSlots; ++i) {
                    addSource(bObjSlots_.data(), kBObjSlots, i, bank, i * kSlotSize);
                }
            }
        }
        break;
    case Bank::E:
        if (mode == 1u) {
            for (unsigned i = 0u; i < 4u; ++i) {
                addSource(aBgSlots_.data(), kABgSlots, i, bank, i * kSlotSize);
            }
        } else if (mode == 2u) {
            for (unsigned i = 0u; i < 4u; ++i) {
                addSource(aObjSlots_.data(), kAObjSlots, i, bank, i * kSlotSize);
            }
        } else if (mode == 4u) {
            // Engine A BG extended palette: 4 x 8 KiB slots (lower 32 KiB).
            for (unsigned i = 0u; i < kExtBgSlotCount; ++i) {
                addSource(aBgExtSlots_.data(), kExtBgSlotCount, i, bank,
                          i * kExtSlotSize);
            }
        }
        break;
    case Bank::F:
    case Bank::G:
        if (mode == 1u) {
            addFg(aBgSlots_.data(), kABgSlots, bank, ofs);
        } else if (mode == 2u) {
            addFg(aObjSlots_.data(), kAObjSlots, bank, ofs);
        } else if (mode == 4u) {
            // Engine A BG extended palette: 16 KiB fills a pair of 8 KiB slots.
            const unsigned first = (ofs & 0x1u) != 0u ? 2u : 0u;
            addSource(aBgExtSlots_.data(), kExtBgSlotCount, first, bank, 0u);
            addSource(aBgExtSlots_.data(), kExtBgSlotCount, first + 1u, bank,
                      kExtSlotSize);
        } else if (mode == 5u) {
            // Engine A OBJ extended palette: one slot, lower 8 KiB used.
            addSource(aObjExtSlots_.data(), kExtObjSlotCount, 0u, bank, 0u);
        }
        break;
    case Bank::H:
        if (mode == 1u) {
            addSource(bBgSlots_.data(), kBbgSlots, 0u, bank, 0u);
            addSource(bBgSlots_.data(), kBbgSlots, 1u, bank, kSlotSize);
            addSource(bBgSlots_.data(), kBbgSlots, 4u, bank, 0u);
            addSource(bBgSlots_.data(), kBbgSlots, 5u, bank, kSlotSize);
        } else if (mode == 2u) {
            // Engine B BG extended palette: 4 x 8 KiB slots.
            for (unsigned i = 0u; i < kExtBgSlotCount; ++i) {
                addSource(bBgExtSlots_.data(), kExtBgSlotCount, i, bank,
                          i * kExtSlotSize);
            }
        }
        break;
    case Bank::I:
        if (mode == 1u) {
            const unsigned slots[4] = {2u, 3u, 6u, 7u};
            for (const unsigned s : slots) {
                addSource(bBgSlots_.data(), kBbgSlots, s, bank, 0u);
            }
        } else if (mode == 2u) {
            for (unsigned s = 0u; s < kBObjSlots; ++s) {
                addSource(bObjSlots_.data(), kBObjSlots, s, bank, 0u);
            }
        } else if (mode == 3u) {
            // Engine B OBJ extended palette: one slot, lower 8 KiB used.
            addSource(bObjExtSlots_.data(), kExtObjSlotCount, 0u, bank, 0u);
        }
        break;
    }
}

bool VideoMemory::locatePlainBank(std::uint32_t logical, unsigned& bank) noexcept {
    for (unsigned i = 0u; i < kBankCount; ++i) {
        const std::uint32_t start = kBankOffsets[i];
        if (logical >= start && logical < start + kBankSizes[i]) {
            bank = i;
            return true;
        }
    }
    return false;
}

bool VideoMemory::readPaletteByte(std::uint32_t address, std::uint8_t& value) const noexcept {
    value = palette_[address & (kPaletteMirrorSize - 1u)];
    return true;
}

bool VideoMemory::readOamByte(std::uint32_t address, std::uint8_t& value) const noexcept {
    value = oam_[address & (kOamMirrorSize - 1u)];
    return true;
}

bool VideoMemory::writePaletteByte(std::uint32_t address, std::uint8_t value) noexcept {
    palette_[address & (kPaletteMirrorSize - 1u)] = value;
    return true;
}

bool VideoMemory::writeOamByte(std::uint32_t address, std::uint8_t value) noexcept {
    oam_[address & (kOamMirrorSize - 1u)] = value;
    return true;
}

bool VideoMemory::readArm9VramByte(std::uint32_t address, std::uint8_t& value) const noexcept {
    const Slot* slots = nullptr;
    unsigned slotCount = 0u;
    std::uint32_t logical = 0u;

    if (address >= kAbgBase && address < kAbgEnd) {
        slots = aBgSlots_.data();
        slotCount = kABgSlots;
        logical = (address - kAbgBase) & 0x7FFFFu;
    } else if (address >= kBbgBase && address < kBbgEnd) {
        slots = bBgSlots_.data();
        slotCount = kBbgSlots;
        logical = (address - kBbgBase) & 0x1FFFFu;
    } else if (address >= kAobjBase && address < kAobjEnd) {
        slots = aObjSlots_.data();
        slotCount = kAObjSlots;
        logical = (address - kAobjBase) & 0x3FFFFu;
    } else if (address >= kBobjBase && address < kBobjEnd) {
        slots = bObjSlots_.data();
        slotCount = kBObjSlots;
        logical = (address - kBobjBase) & 0x1FFFFu;
    } else if (address >= kLcdcBase) {
        const std::uint32_t lcdc = address - kLcdcBase;
        if (lcdc >= kLcdcSize) {
            value = 0u;
            return true;
        }
        unsigned bank = 0u;
        if (!locatePlainBank(lcdc, bank)) {
            value = 0u;
            return true;
        }
        // LCDC view requires enabled mode 0 (plain ARM9-CPU access).
        if (bankEnabled(bank) && bankMode(bank) == 0u) {
            value = vram_[lcdc];
        } else {
            value = 0u;
        }
        return true;
    } else {
        return false;
    }

    const unsigned slotIndex = logical / kSlotSize;
    const std::uint32_t within = logical % kSlotSize;
    if (slotIndex >= slotCount) {
        value = 0u;
        return true;
    }
    std::uint8_t result = 0u;
    const Slot& slot = slots[slotIndex];
    for (unsigned i = 0u; i < slot.count; ++i) {
        const Source& source = slot.sources[i];
        result = static_cast<std::uint8_t>(
            result | vram_[kBankOffsets[source.bank] + source.offset + within]);
    }
    value = result;
    return true;
}

bool VideoMemory::writeArm9VramByte(std::uint32_t address, std::uint8_t value) noexcept {
    const Slot* slots = nullptr;
    unsigned slotCount = 0u;
    std::uint32_t logical = 0u;

    if (address >= kAbgBase && address < kAbgEnd) {
        slots = aBgSlots_.data();
        slotCount = kABgSlots;
        logical = (address - kAbgBase) & 0x7FFFFu;
    } else if (address >= kBbgBase && address < kBbgEnd) {
        slots = bBgSlots_.data();
        slotCount = kBbgSlots;
        logical = (address - kBbgBase) & 0x1FFFFu;
    } else if (address >= kAobjBase && address < kAobjEnd) {
        slots = aObjSlots_.data();
        slotCount = kAObjSlots;
        logical = (address - kAobjBase) & 0x3FFFFu;
    } else if (address >= kBobjBase && address < kBobjEnd) {
        slots = bObjSlots_.data();
        slotCount = kBObjSlots;
        logical = (address - kBobjBase) & 0x1FFFFu;
    } else if (address >= kLcdcBase) {
        const std::uint32_t lcdc = address - kLcdcBase;
        if (lcdc >= kLcdcSize) {
            return true;
        }
        unsigned bank = 0u;
        if (!locatePlainBank(lcdc, bank)) {
            return true;
        }
        if (bankEnabled(bank) && bankMode(bank) == 0u) {
            vram_[lcdc] = value;
        }
        return true;
    } else {
        return false;
    }

    const unsigned slotIndex = logical / kSlotSize;
    const std::uint32_t within = logical % kSlotSize;
    if (slotIndex >= slotCount) {
        return true;
    }
    const Slot& slot = slots[slotIndex];
    for (unsigned i = 0u; i < slot.count; ++i) {
        const Source& source = slot.sources[i];
        vram_[kBankOffsets[source.bank] + source.offset + within] = value;
    }
    return true;
}

bool VideoMemory::readArm7VramByte(std::uint32_t address, std::uint8_t& value) const noexcept {
    if (address < kArm7VramBase || address >= kArm7VramEnd) {
        return false;
    }
    const std::uint32_t windowOffset = address - kArm7VramBase;
    std::uint8_t result = 0u;
    for (const unsigned bank : {2u, 3u}) {  // C and D
        if (!bankEnabled(bank) || bankMode(bank) != 2u) {
            continue;
        }
        const unsigned ofs = bankOffset(bank);
        if ((ofs & 0x2u) != 0u) {
            continue;  // Prohibited OFS encoding for ARM7 work RAM.
        }
        const std::uint32_t bankWindow = ofs * kBankAD;
        if (windowOffset < bankWindow || windowOffset >= bankWindow + kBankAD) {
            continue;
        }
        result = static_cast<std::uint8_t>(
            result | vram_[kBankOffsets[bank] + (windowOffset - bankWindow)]);
    }
    value = result;
    return true;
}

bool VideoMemory::writeArm7VramByte(std::uint32_t address, std::uint8_t value) noexcept {
    if (address < kArm7VramBase || address >= kArm7VramEnd) {
        return false;
    }
    const std::uint32_t windowOffset = address - kArm7VramBase;
    for (const unsigned bank : {2u, 3u}) {
        if (!bankEnabled(bank) || bankMode(bank) != 2u) {
            continue;
        }
        const unsigned ofs = bankOffset(bank);
        if ((ofs & 0x2u) != 0u) {
            continue;
        }
        const std::uint32_t bankWindow = ofs * kBankAD;
        if (windowOffset < bankWindow || windowOffset >= bankWindow + kBankAD) {
            continue;
        }
        vram_[kBankOffsets[bank] + (windowOffset - bankWindow)] = value;
    }
    return true;
}

bool VideoMemory::read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const noexcept {
    if (cpu == cpu::CpuModel::Arm946eS) {
        if (address >= kPaletteBase && address < kVramBase) {
            return readPaletteByte(address, value);
        }
        if (address >= kVramBase && address < kVramEnd) {
            return readArm9VramByte(address, value);
        }
        if (address >= kOamBase && address < kOamEnd) {
            return readOamByte(address, value);
        }
        return false;
    }
    return readArm7VramByte(address, value);
}

bool VideoMemory::read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const noexcept {
    std::uint8_t bytes[2] = {0u, 0u};
    if (!read8(cpu, address, bytes[0])) {
        return false;
    }
    (void)read8(cpu, address + 1u, bytes[1]);
    value = static_cast<std::uint16_t>(bytes[0] |
                                       (static_cast<std::uint16_t>(bytes[1]) << 8));
    return true;
}

bool VideoMemory::read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const noexcept {
    std::uint8_t bytes[4] = {0u, 0u, 0u, 0u};
    if (!read8(cpu, address, bytes[0])) {
        return false;
    }
    for (unsigned i = 1u; i < 4u; ++i) {
        (void)read8(cpu, address + i, bytes[i]);
    }
    value = static_cast<std::uint32_t>(bytes[0]) |
            (static_cast<std::uint32_t>(bytes[1]) << 8) |
            (static_cast<std::uint32_t>(bytes[2]) << 16) |
            (static_cast<std::uint32_t>(bytes[3]) << 24);
    return true;
}

bool VideoMemory::write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) noexcept {
    if (cpu == cpu::CpuModel::Arm946eS) {
        // ARM9 8-bit writes to video memory are accepted and ignored.
        if (address >= kPaletteBase && address < kVramBase) {
            return true;
        }
        if (address >= kVramBase && address < kVramEnd) {
            return true;
        }
        if (address >= kOamBase && address < kOamEnd) {
            return true;
        }
        return false;
    }
    return writeArm7VramByte(address, value);
}

namespace {

bool isArm9VideoAddress(std::uint32_t address) noexcept {
    return (address >= VideoMemory::kPaletteBase && address < VideoMemory::kVramBase) ||
           (address >= VideoMemory::kVramBase && address < VideoMemory::kVramEnd) ||
           (address >= VideoMemory::kOamBase && address < VideoMemory::kOamEnd);
}

}  // namespace

bool VideoMemory::write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) noexcept {
    const std::uint8_t bytes[2] = {
        static_cast<std::uint8_t>(value & 0xFFu),
        static_cast<std::uint8_t>((value >> 8) & 0xFFu),
    };
    if (cpu == cpu::CpuModel::Arm946eS) {
        if (!isArm9VideoAddress(address)) {
            return false;
        }
        for (unsigned i = 0u; i < 2u; ++i) {
            const std::uint32_t byteAddress = address + i;
            if (byteAddress >= kPaletteBase && byteAddress < kVramBase) {
                (void)writePaletteByte(byteAddress, bytes[i]);
            } else if (byteAddress >= kOamBase && byteAddress < kOamEnd) {
                (void)writeOamByte(byteAddress, bytes[i]);
            } else if (byteAddress >= kVramBase && byteAddress < kVramEnd) {
                (void)writeArm9VramByte(byteAddress, bytes[i]);
            }
        }
        return true;
    }
    if (address < kArm7VramBase || address >= kArm7VramEnd) {
        return false;
    }
    for (unsigned i = 0u; i < 2u; ++i) {
        (void)writeArm7VramByte(address + i, bytes[i]);
    }
    return true;
}

bool VideoMemory::write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) noexcept {
    const std::uint8_t bytes[4] = {
        static_cast<std::uint8_t>(value & 0xFFu),
        static_cast<std::uint8_t>((value >> 8) & 0xFFu),
        static_cast<std::uint8_t>((value >> 16) & 0xFFu),
        static_cast<std::uint8_t>((value >> 24) & 0xFFu),
    };
    if (cpu == cpu::CpuModel::Arm946eS) {
        if (!isArm9VideoAddress(address)) {
            return false;
        }
        for (unsigned i = 0u; i < 4u; ++i) {
            const std::uint32_t byteAddress = address + i;
            if (byteAddress >= kPaletteBase && byteAddress < kVramBase) {
                (void)writePaletteByte(byteAddress, bytes[i]);
            } else if (byteAddress >= kOamBase && byteAddress < kOamEnd) {
                (void)writeOamByte(byteAddress, bytes[i]);
            } else if (byteAddress >= kVramBase && byteAddress < kVramEnd) {
                (void)writeArm9VramByte(byteAddress, bytes[i]);
            }
        }
        return true;
    }
    if (address < kArm7VramBase || address >= kArm7VramEnd) {
        return false;
    }
    for (unsigned i = 0u; i < 4u; ++i) {
        (void)writeArm7VramByte(address + i, bytes[i]);
    }
    return true;
}

std::uint8_t VideoMemory::readBgByte(unsigned engine, std::uint32_t offset) const noexcept {
    if (engine == kEngineA) {
        const std::uint32_t logical = offset & 0x7FFFFu;
        const Slot& slot = aBgSlots_[logical / kSlotSize];
        const std::uint32_t within = logical % kSlotSize;
        std::uint8_t result = 0u;
        for (unsigned i = 0u; i < slot.count; ++i) {
            const Source& source = slot.sources[i];
            result = static_cast<std::uint8_t>(
                result | vram_[kBankOffsets[source.bank] + source.offset + within]);
        }
        return result;
    }
    if (engine == kEngineB) {
        const std::uint32_t logical = offset & 0x1FFFFu;
        const Slot& slot = bBgSlots_[logical / kSlotSize];
        const std::uint32_t within = logical % kSlotSize;
        std::uint8_t result = 0u;
        for (unsigned i = 0u; i < slot.count; ++i) {
            const Source& source = slot.sources[i];
            result = static_cast<std::uint8_t>(
                result | vram_[kBankOffsets[source.bank] + source.offset + within]);
        }
        return result;
    }
    return 0u;
}

std::uint8_t VideoMemory::readObjByte(unsigned engine, std::uint32_t offset) const noexcept {
    if (engine == kEngineA) {
        const std::uint32_t logical = offset & 0x3FFFFu;
        const Slot& slot = aObjSlots_[logical / kSlotSize];
        const std::uint32_t within = logical % kSlotSize;
        std::uint8_t result = 0u;
        for (unsigned i = 0u; i < slot.count; ++i) {
            const Source& source = slot.sources[i];
            result = static_cast<std::uint8_t>(
                result | vram_[kBankOffsets[source.bank] + source.offset + within]);
        }
        return result;
    }
    if (engine == kEngineB) {
        const std::uint32_t logical = offset & 0x1FFFFu;
        const Slot& slot = bObjSlots_[logical / kSlotSize];
        const std::uint32_t within = logical % kSlotSize;
        std::uint8_t result = 0u;
        for (unsigned i = 0u; i < slot.count; ++i) {
            const Source& source = slot.sources[i];
            result = static_cast<std::uint8_t>(
                result | vram_[kBankOffsets[source.bank] + source.offset + within]);
        }
        return result;
    }
    return 0u;
}

std::uint16_t VideoMemory::bgPaletteColor(unsigned engine, unsigned index) const noexcept {
    if (engine > kEngineB) {
        return 0u;
    }
    const std::uint32_t base = engine * 0x400u + (index & 0xFFu) * 2u;
    return static_cast<std::uint16_t>(palette_[base] |
                                       (static_cast<std::uint16_t>(palette_[base + 1u]) << 8));
}

std::uint16_t VideoMemory::objPaletteColor(unsigned engine, unsigned index) const noexcept {
    if (engine > kEngineB) {
        return 0u;
    }
    const std::uint32_t base = engine * 0x400u + 0x200u + (index & 0xFFu) * 2u;
    return static_cast<std::uint16_t>(palette_[base] |
                                       (static_cast<std::uint16_t>(palette_[base + 1u]) << 8));
}

std::uint16_t VideoMemory::extBgPaletteColor(unsigned engine, unsigned slot,
                                             unsigned index) const noexcept {
    if (engine > kEngineB || slot >= kExtBgSlotCount) {
        return 0u;
    }
    const Slot& sourceSlot =
        engine == kEngineA ? aBgExtSlots_[slot] : bBgExtSlots_[slot];
    const std::uint32_t within = (index & 0xFFFu) * 2u;
    std::uint8_t low = 0u;
    std::uint8_t high = 0u;
    for (unsigned i = 0u; i < sourceSlot.count; ++i) {
        const Source& source = sourceSlot.sources[i];
        const std::uint32_t base = kBankOffsets[source.bank] + source.offset + within;
        low = static_cast<std::uint8_t>(low | vram_[base]);
        high = static_cast<std::uint8_t>(high | vram_[base + 1u]);
    }
    return static_cast<std::uint16_t>(low | (static_cast<std::uint16_t>(high) << 8));
}

std::uint16_t VideoMemory::extObjPaletteColor(unsigned engine, unsigned index) const noexcept {
    if (engine > kEngineB) {
        return 0u;
    }
    const Slot& sourceSlot = engine == kEngineA ? aObjExtSlots_[0] : bObjExtSlots_[0];
    const std::uint32_t within = (index & 0xFFFu) * 2u;
    std::uint8_t low = 0u;
    std::uint8_t high = 0u;
    for (unsigned i = 0u; i < sourceSlot.count; ++i) {
        const Source& source = sourceSlot.sources[i];
        const std::uint32_t base = kBankOffsets[source.bank] + source.offset + within;
        low = static_cast<std::uint8_t>(low | vram_[base]);
        high = static_cast<std::uint8_t>(high | vram_[base + 1u]);
    }
    return static_cast<std::uint16_t>(low | (static_cast<std::uint16_t>(high) << 8));
}

std::uint16_t VideoMemory::oamHalfword(unsigned engine, std::uint32_t byteOffset) const noexcept {
    if (engine > kEngineB) {
        return 0u;
    }
    const std::uint32_t base = engine * 0x400u + (byteOffset & 0x3FEu);
    return static_cast<std::uint16_t>(oam_[base] |
                                       (static_cast<std::uint16_t>(oam_[base + 1u]) << 8));
}

}  // namespace duet::video
