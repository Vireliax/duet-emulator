#include "arm9.h"

namespace duet::cpu {
namespace {

std::uint16_t loadLe16(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint16_t>(static_cast<std::uint32_t>(bytes[0]) |
                                      (static_cast<std::uint32_t>(bytes[1]) << 8));
}

std::uint32_t loadLe32(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint32_t>(bytes[0]) |
           (static_cast<std::uint32_t>(bytes[1]) << 8) |
           (static_cast<std::uint32_t>(bytes[2]) << 16) |
           (static_cast<std::uint32_t>(bytes[3]) << 24);
}

void storeLe16(std::uint8_t* bytes, std::uint16_t value) noexcept {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
}

void storeLe32(std::uint8_t* bytes, std::uint32_t value) noexcept {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    bytes[2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
    bytes[3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
}

}  // namespace

Arm9System::Arm9System() noexcept {
    reset();
}

void Arm9System::reset() noexcept {
    control_ = kControlReset;
    dataCacheable_ = 0u;
    instructionCacheable_ = 0u;
    bufferable_ = 0u;
    accessPermission_.fill(0u);
    regions_.fill(0u);
    dtcmRegion_ = kDtcmReset;
    itcmRegion_ = kItcmReset;
    dtcmBase_ = static_cast<std::uint64_t>(dtcmRegion_ & 0xFFFFF000u);
    dtcmSize_ = 512ull << ((dtcmRegion_ >> 1) & 0x1Fu);
    itcmSize_ = 512ull << ((itcmRegion_ >> 1) & 0x1Fu);
    dataProcessId_ = 0u;
    instructionProcessId_ = 0u;

    itcm_.fill(0u);
    dtcm_.fill(0u);

    for (auto& set : icache_) {
        for (CacheLine& line : set) {
            line = CacheLine{};
        }
    }
    for (auto& set : dcache_) {
        for (CacheLine& line : set) {
            line = CacheLine{};
        }
    }
    icacheNextVictim_.fill(0u);
    dcacheNextVictim_.fill(0u);
}

// ---------------------------------------------------------------------------
// CP15
// ---------------------------------------------------------------------------

int Arm9System::regionFor(std::uint32_t address) const noexcept {
    for (int region = 7; region >= 0; --region) {
        const std::uint32_t value = regions_[static_cast<std::size_t>(region)];
        if ((value & 1u) == 0u) {
            continue;  // Region disabled.
        }
        const std::uint32_t n = (value >> 1) & 0x1Fu;
        if (n < 11u) {
            continue;  // Sizes below 4 KiB are not valid protection regions.
        }
        const std::uint64_t base = static_cast<std::uint64_t>(value & 0xFFFFF000u);
        const std::uint64_t size = 2ull << n;  // 2^(n+1) bytes, up to 4 GiB.
        if (static_cast<std::uint64_t>(address) >= base &&
            static_cast<std::uint64_t>(address) < base + size) {
            return region;
        }
    }
    return -1;
}

Arm9System::Attributes Arm9System::dataAttributes(std::uint32_t address) const noexcept {
    Attributes attributes;
    attributes.region = regionFor(address);
    if (attributes.region < 0) {
        return attributes;
    }
    const std::uint32_t bit = 1u << static_cast<std::uint32_t>(attributes.region);
    attributes.cacheable = (control_ & kControlM) != 0u && (control_ & kControlC) != 0u &&
                           (dataCacheable_ & bit) != 0u;
    attributes.bufferable = (bufferable_ & bit) != 0u;
    return attributes;
}

Arm9System::Attributes Arm9System::instructionAttributes(std::uint32_t address) const noexcept {
    Attributes attributes;
    attributes.region = regionFor(address);
    if (attributes.region < 0) {
        return attributes;
    }
    const std::uint32_t bit = 1u << static_cast<std::uint32_t>(attributes.region);
    attributes.cacheable = (control_ & kControlM) != 0u && (control_ & kControlI) != 0u &&
                           (instructionCacheable_ & bit) != 0u;
    return attributes;
}

bool Arm9System::itcmContains(std::uint32_t address, std::uint32_t width) const noexcept {
    // The ITCM area always starts at address zero.
    return (control_ & kControlItcmEnable) != 0u &&
           static_cast<std::uint64_t>(address) + width <= itcmSize_;
}

bool Arm9System::dtcmContains(std::uint32_t address, std::uint32_t width) const noexcept {
    if ((control_ & kControlDtcmEnable) == 0u) {
        return false;
    }
    const std::uint64_t start = static_cast<std::uint64_t>(address);
    return start >= dtcmBase_ && start + width <= dtcmBase_ + dtcmSize_;
}

Arm9System::Cp15Result Arm9System::cp15Read(std::uint32_t crn, std::uint32_t crm,
                                            std::uint32_t opcode1, std::uint32_t opcode2,
                                            bool privileged, std::uint32_t& value) noexcept {
    if (!privileged) {
        return Cp15Result::UndefinedInstruction;
    }
    if (opcode1 != 0u) {
        return Cp15Result::Unimplemented;
    }

    switch (crn) {
    case 0u:  // ID codes.
        if (crm != 0u) {
            return Cp15Result::Unimplemented;
        }
        switch (opcode2) {
        case 0u:
            value = kIdMain;
            return Cp15Result::Ok;
        case 1u:
            value = kIdCacheType;
            return Cp15Result::Ok;
        case 2u:
            value = kIdTcmSize;
            return Cp15Result::Ok;
        case 3u:
        case 4u:
        case 5u:
        case 6u:
        case 7u:
            value = kIdMain;
            return Cp15Result::Ok;
        default:
            return Cp15Result::Unimplemented;
        }

    case 1u:  // Control register.
        if (crm != 0u || opcode2 != 0u) {
            return Cp15Result::Unimplemented;
        }
        value = control_;
        return Cp15Result::Ok;

    case 2u:  // Cacheable bitmaps (0 = data, 1 = instruction).
        if (crm != 0u || opcode2 > 1u) {
            return Cp15Result::Unimplemented;
        }
        value = opcode2 == 0u ? dataCacheable_ : instructionCacheable_;
        return Cp15Result::Ok;

    case 3u:  // Bufferable bitmap.
        if (crm != 0u || opcode2 != 0u) {
            return Cp15Result::Unimplemented;
        }
        value = bufferable_;
        return Cp15Result::Ok;

    case 5u:  // Access permission, storage only.
        if (crm != 0u || opcode2 > 3u) {
            return Cp15Result::Unimplemented;
        }
        value = accessPermission_[opcode2];
        return Cp15Result::Ok;

    case 6u:  // Protection region base and size.
        if (crm > 7u || opcode2 > 1u) {
            return Cp15Result::Unimplemented;
        }
        value = regions_[crm];
        return Cp15Result::Ok;

    case 9u:  // TCM region registers; lockdown (crm == 0) is not modeled.
        if (crm != 1u) {
            return Cp15Result::Unimplemented;
        }
        if (opcode2 == 0u) {
            value = dtcmRegion_;
            return Cp15Result::Ok;
        }
        if (opcode2 == 1u) {
            // The instruction TCM is fixed at address zero, so its base reads 0.
            value = itcmRegion_ & ~0xFFFFF000u;
            return Cp15Result::Ok;
        }
        return Cp15Result::Unimplemented;

    case 13u:  // Process identifier registers.
        if (opcode2 != 1u) {
            return Cp15Result::Unimplemented;
        }
        if (crm == 0u) {
            value = dataProcessId_;
            return Cp15Result::Ok;
        }
        if (crm == 1u) {
            value = instructionProcessId_;
            return Cp15Result::Ok;
        }
        return Cp15Result::Unimplemented;

    default:
        return Cp15Result::Unimplemented;
    }
}

Arm9System::Cp15Result Arm9System::cp15Write(std::uint32_t crn, std::uint32_t crm,
                                             std::uint32_t opcode1, std::uint32_t opcode2,
                                             bool privileged, std::uint32_t value,
                                             Bus& outer) noexcept {
    if (!privileged) {
        return Cp15Result::UndefinedInstruction;
    }
    if (opcode1 != 0u) {
        return Cp15Result::Unimplemented;
    }

    switch (crn) {
    case 0u:  // ID registers are read-only.
        return Cp15Result::Unimplemented;

    case 1u:  // Control register.
        if (crm != 0u || opcode2 != 0u) {
            return Cp15Result::Unimplemented;
        }
        control_ = (value & kControlWriteMask) | kControlSbo;
        return Cp15Result::Ok;

    case 2u:  // Cacheable bitmaps.
        if (crm != 0u || opcode2 > 1u) {
            return Cp15Result::Unimplemented;
        }
        if (opcode2 == 0u) {
            dataCacheable_ = value & 0xFFu;
        } else {
            instructionCacheable_ = value & 0xFFu;
        }
        return Cp15Result::Ok;

    case 3u:  // Bufferable bitmap.
        if (crm != 0u || opcode2 != 0u) {
            return Cp15Result::Unimplemented;
        }
        bufferable_ = value & 0xFFu;
        return Cp15Result::Ok;

    case 5u:  // Access permission, storage only.
        if (crm != 0u || opcode2 > 3u) {
            return Cp15Result::Unimplemented;
        }
        accessPermission_[opcode2] = opcode2 < 2u ? (value & 0xFFFFu) : value;
        return Cp15Result::Ok;

    case 6u:  // Protection region base and size.
        if (crm > 7u || opcode2 != 0u) {
            // Writes with opcode_2 == 1 are not part of the ARM946E-S TRM op set.
            return Cp15Result::Unimplemented;
        }
        regions_[crm] = value & kRegionWriteMask;
        return Cp15Result::Ok;

    case 7u:  // Cache and write-buffer operations.
        return writeCacheOperation(outer, crm, opcode2, value);

    case 9u:  // TCM region registers.
        return writeTcmRegion(crm, opcode2, value);

    case 13u:  // Process identifier registers.
        if (opcode2 != 1u) {
            return Cp15Result::Unimplemented;
        }
        if (crm == 0u) {
            dataProcessId_ = value;
            return Cp15Result::Ok;
        }
        if (crm == 1u) {
            instructionProcessId_ = value;
            return Cp15Result::Ok;
        }
        return Cp15Result::Unimplemented;

    case 15u:  // Legacy wait-for-interrupt encoding (c15, c8, 2).
        if (crm == 8u && opcode2 == 2u) {
            return Cp15Result::Ok;
        }
        return Cp15Result::Unimplemented;

    default:
        return Cp15Result::Unimplemented;
    }
}

Arm9System::Cp15Result Arm9System::writeTcmRegion(std::uint32_t crm, std::uint32_t opcode2,
                                                  std::uint32_t value) noexcept {
    if (crm != 1u || opcode2 > 1u) {
        // c9, c0, 0/1 (TCM lockdown) and other encodings are not modeled.
        return Cp15Result::Unimplemented;
    }
    const bool instruction = opcode2 == 1u;
    const std::uint32_t stored = value & kTcmWriteMask;
    const std::uint32_t n = (stored >> 1) & 0x1Fu;
    if (n < 3u || n > 23u) {
        return Cp15Result::Unimplemented;  // Size below 4 KiB or above 4 GiB.
    }
    if (instruction && (value & 0xFFFFF000u) != 0u) {
        return Cp15Result::Unimplemented;  // The instruction TCM base is fixed at zero.
    }
    const std::uint64_t size = 512ull << n;
    const std::uint64_t base =
        instruction ? 0ull : static_cast<std::uint64_t>(stored & 0xFFFFF000u);
    if ((base & (size - 1ull)) != 0ull) {
        return Cp15Result::Unimplemented;  // Base must be aligned to the area size.
    }
    if (base + size > (1ull << 32)) {
        return Cp15Result::Unimplemented;  // Area would wrap the address space.
    }

    if (instruction) {
        itcmRegion_ = stored;
        itcmSize_ = size;
    } else {
        dtcmRegion_ = stored;
        dtcmBase_ = base;
        dtcmSize_ = size;
    }
    return Cp15Result::Ok;
}

// ---------------------------------------------------------------------------
// Cache maintenance and lookup
// ---------------------------------------------------------------------------

void Arm9System::invalidateAll(CacheSet* sets, std::uint32_t setCount) noexcept {
    for (std::uint32_t setIndex = 0u; setIndex < setCount; ++setIndex) {
        for (CacheLine& line : sets[setIndex]) {
            line.valid = false;
            line.dirty = false;
        }
    }
}

void Arm9System::invalidateLine(CacheSet* sets, std::uint32_t tagShift,
                                std::uint32_t address) noexcept {
    const std::uint32_t setCount = 1u << (tagShift - 5u);
    const std::uint32_t setIndex = (address >> 5) & (setCount - 1u);
    const std::uint32_t tag = address >> tagShift;
    for (CacheLine& line : sets[setIndex]) {
        if (line.valid && line.tag == tag) {
            line.valid = false;
            line.dirty = false;
        }
    }
}

bool Arm9System::writeBackLine(Bus& outer, CacheLine& line, std::uint32_t lineAddress) noexcept {
    bool ok = true;
    for (std::uint32_t word = 0u; word < kLineWords; ++word) {
        const std::uint32_t value = loadLe32(line.data.data() + word * 4u);
        if (!outer.write32(CpuModel::Arm946eS, lineAddress + word * 4u, value)) {
            ok = false;
        }
    }
    if (ok) {
        line.dirty = false;
    }
    return ok;
}

Arm9System::CacheLine* Arm9System::findLine(CacheSet* sets, std::uint32_t tagShift,
                                            std::uint32_t address) noexcept {
    const std::uint32_t setCount = 1u << (tagShift - 5u);
    const std::uint32_t setIndex = (address >> 5) & (setCount - 1u);
    const std::uint32_t tag = address >> tagShift;
    for (CacheLine& line : sets[setIndex]) {
        if (line.valid && line.tag == tag) {
            return &line;
        }
    }
    return nullptr;
}

Arm9System::CacheLine* Arm9System::fillLine(Bus& outer, CacheSet* sets, std::uint32_t tagShift,
                                            std::uint8_t* nextVictim, std::uint32_t address,
                                            bool dataSide) noexcept {
    const std::uint32_t setCount = 1u << (tagShift - 5u);
    const std::uint32_t setIndex = (address >> 5) & (setCount - 1u);
    const std::uint32_t tag = address >> tagShift;
    const std::uint32_t lineBase = address & ~(kLineSize - 1u);

    // Read the whole line into a temporary buffer first so that a failing
    // fill leaves the cache and any dirty victim untouched. Instruction
    // lines are filled with instruction fetches and data lines with data
    // reads, so the bus sees the same access class as a miss without the
    // cache.
    std::array<std::uint8_t, kLineSize> buffer{};
    for (std::uint32_t word = 0u; word < kLineWords; ++word) {
        std::uint32_t value = 0u;
        const std::uint32_t wordAddress = lineBase + word * 4u;
        const bool ok = dataSide ? outer.read32(CpuModel::Arm946eS, wordAddress, value)
                                 : outer.fetch32(CpuModel::Arm946eS, wordAddress, value);
        if (!ok) {
            return nullptr;
        }
        storeLe32(buffer.data() + word * 4u, value);
    }

    CacheSet& set = sets[setIndex];
    std::uint8_t& victim = nextVictim[setIndex];
    const std::uint32_t way = victim & (kWays - 1u);
    victim = static_cast<std::uint8_t>((way + 1u) & (kWays - 1u));
    CacheLine& line = set[way];
    if (dataSide && line.valid && line.dirty) {
        // Write back the evicted dirty line. A failing write-back is not
        // reported as an abort; the line is replaced regardless.
        const std::uint32_t victimAddress = (line.tag << tagShift) | (setIndex << 5);
        (void)writeBackLine(outer, line, victimAddress);
    }
    line.tag = tag;
    line.valid = true;
    line.dirty = false;
    line.data = buffer;
    return &line;
}

void Arm9System::cleanLineByMva(Bus& outer, CacheSet* sets, std::uint32_t tagShift,
                                std::uint32_t address, bool invalidate) noexcept {
    const std::uint32_t setCount = 1u << (tagShift - 5u);
    const std::uint32_t setIndex = (address >> 5) & (setCount - 1u);
    const std::uint32_t tag = address >> tagShift;
    for (CacheLine& line : sets[setIndex]) {
        if (!line.valid || line.tag != tag) {
            continue;
        }
        if (line.dirty) {
            const std::uint32_t lineAddress = (tag << tagShift) | (setIndex << 5);
            if (!writeBackLine(outer, line, lineAddress)) {
                // A failed write-back leaves the line dirty (and, for a
                // clean+invalidate, still valid) rather than losing data.
                return;
            }
        }
        if (invalidate) {
            line.valid = false;
            line.dirty = false;
        }
        return;
    }
}

void Arm9System::cleanLineByIndex(Bus& outer, CacheSet* sets, std::uint32_t setCount,
                                  std::uint32_t tagShift, std::uint32_t operand,
                                  bool invalidate) noexcept {
    const std::uint32_t way = (operand >> 30) & (kWays - 1u);
    const std::uint32_t setIndex = (operand >> 5) & (setCount - 1u);
    CacheLine& line = sets[setIndex][way];
    if (!line.valid) {
        return;
    }
    if (line.dirty) {
        const std::uint32_t lineAddress = (line.tag << tagShift) | (setIndex << 5);
        if (!writeBackLine(outer, line, lineAddress)) {
            return;
        }
    }
    if (invalidate) {
        line.valid = false;
        line.dirty = false;
    }
}

void Arm9System::prefetchLine(Bus& outer, std::uint32_t address) noexcept {
    if (!instructionAttributes(address).cacheable) {
        return;
    }
    if (findLine(icache_.data(), kICacheTagShift, address) != nullptr) {
        return;
    }
    (void)fillLine(outer, icache_.data(), kICacheTagShift, icacheNextVictim_.data(), address,
                   false);
}

Arm9System::Cp15Result Arm9System::writeCacheOperation(Bus& outer, std::uint32_t crm,
                                                       std::uint32_t opcode2,
                                                       std::uint32_t operand) noexcept {
    if (crm == 5u && opcode2 == 0u) {  // Invalidate instruction cache.
        invalidateAll(icache_.data(), kICacheSets);
        return Cp15Result::Ok;
    }
    if (crm == 5u && opcode2 == 1u) {  // Invalidate instruction cache line (MVA).
        invalidateLine(icache_.data(), kICacheTagShift, operand);
        return Cp15Result::Ok;
    }
    if (crm == 13u && opcode2 == 1u) {  // Prefetch instruction cache line (MVA).
        prefetchLine(outer, operand);
        return Cp15Result::Ok;
    }
    if (crm == 6u && opcode2 == 0u) {  // Invalidate data cache.
        invalidateAll(dcache_.data(), kDCacheSets);
        return Cp15Result::Ok;
    }
    if (crm == 6u && opcode2 == 1u) {  // Invalidate data cache line (MVA).
        invalidateLine(dcache_.data(), kDCacheTagShift, operand);
        return Cp15Result::Ok;
    }
    if (crm == 10u && opcode2 == 1u) {  // Clean data cache line (MVA).
        cleanLineByMva(outer, dcache_.data(), kDCacheTagShift, operand, false);
        return Cp15Result::Ok;
    }
    if (crm == 14u && opcode2 == 1u) {  // Clean and invalidate data cache line (MVA).
        cleanLineByMva(outer, dcache_.data(), kDCacheTagShift, operand, true);
        return Cp15Result::Ok;
    }
    if (crm == 10u && opcode2 == 2u) {  // Clean data cache line (set/way).
        cleanLineByIndex(outer, dcache_.data(), kDCacheSets, kDCacheTagShift, operand, false);
        return Cp15Result::Ok;
    }
    if (crm == 14u && opcode2 == 2u) {  // Clean and invalidate data cache line (set/way).
        cleanLineByIndex(outer, dcache_.data(), kDCacheSets, kDCacheTagShift, operand, true);
        return Cp15Result::Ok;
    }
    if (crm == 10u && opcode2 == 4u) {  // Drain write buffer.
        return Cp15Result::Ok;
    }
    if (crm == 0u && opcode2 == 4u) {  // Wait for interrupt.
        return Cp15Result::Ok;
    }
    return Cp15Result::Unimplemented;
}

// ---------------------------------------------------------------------------
// CPU-visible access path
// ---------------------------------------------------------------------------

bool Arm9System::readThroughCache(Bus& outer, std::uint32_t address, std::uint32_t width,
                                  std::uint32_t& value) noexcept {
    if (!dataAttributes(address).cacheable) {
        switch (width) {
        case 1u: {
            std::uint8_t byte = 0u;
            if (!outer.read8(CpuModel::Arm946eS, address, byte)) {
                return false;
            }
            value = byte;
            return true;
        }
        case 2u: {
            std::uint16_t half = 0u;
            if (!outer.read16(CpuModel::Arm946eS, address, half)) {
                return false;
            }
            value = half;
            return true;
        }
        default:
            return outer.read32(CpuModel::Arm946eS, address, value);
        }
    }

    CacheLine* line = findLine(dcache_.data(), kDCacheTagShift, address);
    if (line == nullptr) {
        line = fillLine(outer, dcache_.data(), kDCacheTagShift, dcacheNextVictim_.data(), address,
                        true);
        if (line == nullptr) {
            return false;
        }
    }
    const std::uint32_t offset = address & (kLineSize - 1u);
    if (width == 1u) {
        value = line->data[offset];
    } else if (width == 2u) {
        value = loadLe16(line->data.data() + offset);
    } else {
        value = loadLe32(line->data.data() + offset);
    }
    return true;
}

bool Arm9System::writeThroughCache(Bus& outer, std::uint32_t address, std::uint32_t width,
                                   std::uint32_t value) noexcept {
    auto writeOuter = [&]() noexcept -> bool {
        switch (width) {
        case 1u:
            return outer.write8(CpuModel::Arm946eS, address,
                                static_cast<std::uint8_t>(value & 0xFFu));
        case 2u:
            return outer.write16(CpuModel::Arm946eS, address,
                                 static_cast<std::uint16_t>(value & 0xFFFFu));
        default:
            return outer.write32(CpuModel::Arm946eS, address, value);
        }
    };
    auto applyToLine = [&](CacheLine& line) noexcept {
        const std::uint32_t offset = address & (kLineSize - 1u);
        if (width == 1u) {
            line.data[offset] = static_cast<std::uint8_t>(value & 0xFFu);
        } else if (width == 2u) {
            storeLe16(line.data.data() + offset, static_cast<std::uint16_t>(value & 0xFFFFu));
        } else {
            storeLe32(line.data.data() + offset, value);
        }
    };

    const Attributes attributes = dataAttributes(address);
    if (!attributes.cacheable) {
        return writeOuter();
    }

    CacheLine* line = findLine(dcache_.data(), kDCacheTagShift, address);
    if (line == nullptr) {
        // Write misses never allocate: the store goes straight to the bus.
        return writeOuter();
    }

    if (attributes.bufferable) {
        // Write-back: the cached line is updated and marked dirty; memory is
        // updated only on clean, eviction or invalidation-with-writeback.
        applyToLine(*line);
        line->dirty = true;
        return true;
    }

    // Write-through: memory must accept the store before the line changes.
    if (!writeOuter()) {
        return false;
    }
    applyToLine(*line);
    return true;
}

bool Arm9System::fetch16(Bus& outer, std::uint32_t address, std::uint16_t& value) {
    if ((address & 1u) != 0u) {
        return false;
    }
    if (itcmContains(address, 2u)) {
        const std::uint32_t offset = address & (kItcmPhysicalSize - 1u);
        value = loadLe16(itcm_.data() + offset);
        return true;
    }
    if (instructionAttributes(address).cacheable) {
        CacheLine* line = findLine(icache_.data(), kICacheTagShift, address);
        if (line == nullptr) {
            line = fillLine(outer, icache_.data(), kICacheTagShift, icacheNextVictim_.data(),
                            address, false);
            if (line == nullptr) {
                return false;
            }
        }
        value = loadLe16(line->data.data() + (address & (kLineSize - 1u)));
        return true;
    }
    return outer.fetch16(CpuModel::Arm946eS, address, value);
}

bool Arm9System::fetch32(Bus& outer, std::uint32_t address, std::uint32_t& value) {
    if ((address & 3u) != 0u) {
        return false;
    }
    if (itcmContains(address, 4u)) {
        const std::uint32_t offset = address & (kItcmPhysicalSize - 1u);
        value = loadLe32(itcm_.data() + offset);
        return true;
    }
    if (instructionAttributes(address).cacheable) {
        CacheLine* line = findLine(icache_.data(), kICacheTagShift, address);
        if (line == nullptr) {
            line = fillLine(outer, icache_.data(), kICacheTagShift, icacheNextVictim_.data(),
                            address, false);
            if (line == nullptr) {
                return false;
            }
        }
        value = loadLe32(line->data.data() + (address & (kLineSize - 1u)));
        return true;
    }
    return outer.fetch32(CpuModel::Arm946eS, address, value);
}

bool Arm9System::read8(Bus& outer, std::uint32_t address, std::uint8_t& value) {
    std::uint32_t result = 0u;
    if (itcmContains(address, 1u)) {
        if ((control_ & kControlItcmLoad) == 0u) {
            result = itcm_[address & (kItcmPhysicalSize - 1u)];
            value = static_cast<std::uint8_t>(result);
            return true;
        }
        // Instruction TCM load mode: data reads inside the ITCM area come
        // from the data TCM when it covers the address, or from memory.
        if (dtcmContains(address, 1u) && (control_ & kControlDtcmLoad) == 0u) {
            const std::uint32_t offset =
                static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
            value = dtcm_[offset];
            return true;
        }
    } else if (dtcmContains(address, 1u) && (control_ & kControlDtcmLoad) == 0u) {
        const std::uint32_t offset =
            static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
        value = dtcm_[offset];
        return true;
    }
    if (!readThroughCache(outer, address, 1u, result)) {
        return false;
    }
    value = static_cast<std::uint8_t>(result & 0xFFu);
    return true;
}

bool Arm9System::read16(Bus& outer, std::uint32_t address, std::uint16_t& value) {
    if ((address & 1u) != 0u) {
        return false;
    }
    std::uint32_t result = 0u;
    if (itcmContains(address, 2u)) {
        if ((control_ & kControlItcmLoad) == 0u) {
            const std::uint32_t offset = address & (kItcmPhysicalSize - 1u);
            value = loadLe16(itcm_.data() + offset);
            return true;
        }
        if (dtcmContains(address, 2u) && (control_ & kControlDtcmLoad) == 0u) {
            const std::uint32_t offset =
                static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
            value = loadLe16(dtcm_.data() + offset);
            return true;
        }
    } else if (dtcmContains(address, 2u) && (control_ & kControlDtcmLoad) == 0u) {
        const std::uint32_t offset =
            static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
        value = loadLe16(dtcm_.data() + offset);
        return true;
    }
    if (!readThroughCache(outer, address, 2u, result)) {
        return false;
    }
    value = static_cast<std::uint16_t>(result & 0xFFFFu);
    return true;
}

bool Arm9System::read32(Bus& outer, std::uint32_t address, std::uint32_t& value) {
    if ((address & 3u) != 0u) {
        return false;
    }
    if (itcmContains(address, 4u)) {
        if ((control_ & kControlItcmLoad) == 0u) {
            value = loadLe32(itcm_.data() + (address & (kItcmPhysicalSize - 1u)));
            return true;
        }
        if (dtcmContains(address, 4u) && (control_ & kControlDtcmLoad) == 0u) {
            const std::uint32_t offset =
                static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
            value = loadLe32(dtcm_.data() + offset);
            return true;
        }
    } else if (dtcmContains(address, 4u) && (control_ & kControlDtcmLoad) == 0u) {
        const std::uint32_t offset =
            static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
        value = loadLe32(dtcm_.data() + offset);
        return true;
    }
    return readThroughCache(outer, address, 4u, value);
}

bool Arm9System::write8(Bus& outer, std::uint32_t address, std::uint8_t value) {
    if (itcmContains(address, 1u)) {
        itcm_[address & (kItcmPhysicalSize - 1u)] = value;
        return true;
    }
    if (dtcmContains(address, 1u)) {
        const std::uint32_t offset =
            static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
        dtcm_[offset] = value;
        return true;
    }
    return writeThroughCache(outer, address, 1u, value);
}

bool Arm9System::write16(Bus& outer, std::uint32_t address, std::uint16_t value) {
    if ((address & 1u) != 0u) {
        return false;
    }
    if (itcmContains(address, 2u)) {
        const std::uint32_t offset = address & (kItcmPhysicalSize - 1u);
        storeLe16(itcm_.data() + offset, value);
        return true;
    }
    if (dtcmContains(address, 2u)) {
        const std::uint32_t offset =
            static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
        storeLe16(dtcm_.data() + offset, value);
        return true;
    }
    return writeThroughCache(outer, address, 2u, value);
}

bool Arm9System::write32(Bus& outer, std::uint32_t address, std::uint32_t value) {
    if ((address & 3u) != 0u) {
        return false;
    }
    if (itcmContains(address, 4u)) {
        const std::uint32_t offset = address & (kItcmPhysicalSize - 1u);
        storeLe32(itcm_.data() + offset, value);
        return true;
    }
    if (dtcmContains(address, 4u)) {
        const std::uint32_t offset =
            static_cast<std::uint32_t>(address - dtcmBase_) & (kDtcmPhysicalSize - 1u);
        storeLe32(dtcm_.data() + offset, value);
        return true;
    }
    return writeThroughCache(outer, address, 4u, value);
}

}  // namespace duet::cpu