#pragma once

#include <array>
#include <cstdint>

#include "duet/cpu/cpu.h"

namespace duet::cpu {

// ARM946E-S system control coprocessor (CP15), tightly-coupled memory and
// instruction/data caches. One instance exists per ARM946E-S Cpu; ARM7TDMI
// CPUs never allocate one. See docs/architecture.md ("ARM9 system control")
// for the exact field masks, TCM mapping rules and cache policies.
class Arm9System {
public:
    // Outcome of a CP15 access.
    //   Ok                    the access completed (including no-op operations)
    //   UndefinedInstruction  the instruction is UNDEFINED (User-mode CP15 access)
    //   Unimplemented         emulator-boundary refusal; no state changed
    enum class Cp15Result : std::uint8_t {
        Ok,
        UndefinedInstruction,
        Unimplemented,
    };

    Arm9System() noexcept;
    void reset() noexcept;

    // CP15 MRC/MCR access. The caller has already checked the instruction
    // encoding (MRC/MCR, cond == 1110, coprocessor 15). opcode_1 must be 0.
    Cp15Result cp15Read(std::uint32_t crn, std::uint32_t crm, std::uint32_t opcode1,
                        std::uint32_t opcode2, bool privileged, std::uint32_t& value) noexcept;
    Cp15Result cp15Write(std::uint32_t crn, std::uint32_t crm, std::uint32_t opcode1,
                         std::uint32_t opcode2, bool privileged, std::uint32_t value,
                         Bus& outer) noexcept;

    // Control register (c1) fields the CPU core itself needs.
    bool vectorsHigh() const noexcept { return (control_ & kControlV) != 0u; }
    bool disableLoadTbit() const noexcept { return (control_ & kControlDisableLoadTbit) != 0u; }

    // CPU-visible access path: ITCM, DTCM, caches, then the outer bus.
    bool fetch16(Bus& outer, std::uint32_t address, std::uint16_t& value);
    bool fetch32(Bus& outer, std::uint32_t address, std::uint32_t& value);
    bool read8(Bus& outer, std::uint32_t address, std::uint8_t& value);
    bool read16(Bus& outer, std::uint32_t address, std::uint16_t& value);
    bool read32(Bus& outer, std::uint32_t address, std::uint32_t& value);
    bool write8(Bus& outer, std::uint32_t address, std::uint8_t value);
    bool write16(Bus& outer, std::uint32_t address, std::uint16_t value);
    bool write32(Bus& outer, std::uint32_t address, std::uint32_t value);

private:
    static constexpr std::uint32_t kItcmPhysicalSize = 0x00008000u;  // 32 KiB
    static constexpr std::uint32_t kDtcmPhysicalSize = 0x00004000u;  // 16 KiB
    static constexpr std::uint32_t kLineSize = 32u;
    static constexpr std::uint32_t kLineWords = 8u;
    static constexpr std::uint32_t kWays = 4u;
    static constexpr std::uint32_t kICacheSets = 64u;  // 8 KiB
    static constexpr std::uint32_t kDCacheSets = 32u;  // 4 KiB
    static constexpr std::uint32_t kICacheTagShift = 11u;  // 64 sets * 32 bytes
    static constexpr std::uint32_t kDCacheTagShift = 10u;  // 32 sets * 32 bytes

    static constexpr std::uint32_t kIdMain = 0x41059461u;
    static constexpr std::uint32_t kIdCacheType = 0x0F0D2112u;
    static constexpr std::uint32_t kIdTcmSize = 0x00140180u;

    static constexpr std::uint32_t kControlReset = 0x00002078u;
    static constexpr std::uint32_t kControlWriteMask = 0x000FF085u;
    static constexpr std::uint32_t kControlSbo = 0x00000078u;
    static constexpr std::uint32_t kControlM = 1u << 0;
    static constexpr std::uint32_t kControlC = 1u << 2;
    static constexpr std::uint32_t kControlB = 1u << 7;
    static constexpr std::uint32_t kControlI = 1u << 12;
    static constexpr std::uint32_t kControlV = 1u << 13;
    static constexpr std::uint32_t kControlRR = 1u << 14;
    static constexpr std::uint32_t kControlDisableLoadTbit = 1u << 15;
    static constexpr std::uint32_t kControlDtcmEnable = 1u << 16;
    static constexpr std::uint32_t kControlDtcmLoad = 1u << 17;
    static constexpr std::uint32_t kControlItcmEnable = 1u << 18;
    static constexpr std::uint32_t kControlItcmLoad = 1u << 19;

    static constexpr std::uint32_t kDtcmReset = 0x0000000Au;
    static constexpr std::uint32_t kItcmReset = 0x0000000Cu;
    static constexpr std::uint32_t kTcmWriteMask = 0xFFFFF03Eu;
    static constexpr std::uint32_t kRegionWriteMask = 0xFFFFF03Fu;

    struct CacheLine {
        std::uint32_t tag = 0u;
        bool valid = false;
        bool dirty = false;
        std::array<std::uint8_t, kLineSize> data{};
    };

    using CacheSet = std::array<CacheLine, kWays>;

    // Attributes derived from the protection regions (c6) and the cacheable
    // (c2) / bufferable (c3) bitmaps.
    struct Attributes {
        int region = -1;
        bool cacheable = false;
        bool bufferable = false;
    };

    int regionFor(std::uint32_t address) const noexcept;
    Attributes dataAttributes(std::uint32_t address) const noexcept;
    Attributes instructionAttributes(std::uint32_t address) const noexcept;
    bool itcmContains(std::uint32_t address, std::uint32_t width) const noexcept;
    bool dtcmContains(std::uint32_t address, std::uint32_t width) const noexcept;

    // Cache lookup/fill helpers. Returns the matching line or nullptr.
    CacheLine* findLine(CacheSet* sets, std::uint32_t tagShift, std::uint32_t address) noexcept;
    // Fills a line for `address` into the round-robin victim way of the
    // address's set (the per-set victim pointer advances only here) after
    // reading the whole line through the outer bus: outer.read32 on the data
    // side, outer.fetch32 on the instruction side. Write-back of a dirty
    // victim happens only after the fill succeeded. Returns the installed
    // line or nullptr when the bus rejected any word of the fill (cache
    // unchanged).
    CacheLine* fillLine(Bus& outer, CacheSet* sets, std::uint32_t tagShift,
                        std::uint8_t* nextVictim, std::uint32_t address, bool dataSide) noexcept;
    bool writeBackLine(Bus& outer, CacheLine& line, std::uint32_t lineAddress) noexcept;

    void invalidateAll(CacheSet* sets, std::uint32_t setCount) noexcept;
    void invalidateLine(CacheSet* sets, std::uint32_t tagShift, std::uint32_t address) noexcept;
    void cleanLineByMva(Bus& outer, CacheSet* sets, std::uint32_t tagShift,
                        std::uint32_t address, bool invalidate) noexcept;
    void cleanLineByIndex(Bus& outer, CacheSet* sets, std::uint32_t setCount,
                          std::uint32_t tagShift, std::uint32_t operand,
                          bool invalidate) noexcept;
    void prefetchLine(Bus& outer, std::uint32_t address) noexcept;

    bool readThroughCache(Bus& outer, std::uint32_t address, std::uint32_t width,
                          std::uint32_t& value) noexcept;
    bool writeThroughCache(Bus& outer, std::uint32_t address, std::uint32_t width,
                           std::uint32_t value) noexcept;

    Cp15Result writeCacheOperation(Bus& outer, std::uint32_t crm, std::uint32_t opcode2,
                                   std::uint32_t operand) noexcept;
    Cp15Result writeTcmRegion(std::uint32_t crm, std::uint32_t opcode2,
                              std::uint32_t value) noexcept;

    // c1 control.
    std::uint32_t control_ = kControlReset;
    // c2 cacheable bitmaps (bit n = protection region n), opcode_2 0 = data,
    // 1 = instruction.
    std::uint32_t dataCacheable_ = 0u;
    std::uint32_t instructionCacheable_ = 0u;
    // c3 write-buffer bitmaps (bit n = protection region n).
    std::uint32_t bufferable_ = 0u;
    // c5 access permission registers, opcode_2 0..3. Storage only.
    std::array<std::uint32_t, 4> accessPermission_{};
    // c6 protection region base/size registers 0..7 (value & kRegionWriteMask).
    std::array<std::uint32_t, 8> regions_{};
    // c9 TCM region registers.
    std::uint32_t dtcmRegion_ = kDtcmReset;
    std::uint32_t itcmRegion_ = kItcmReset;
    std::uint64_t dtcmBase_ = 0u;
    std::uint64_t dtcmSize_ = 0u;
    std::uint64_t itcmSize_ = 0u;
    // c13 process ID registers.
    std::uint32_t dataProcessId_ = 0u;
    std::uint32_t instructionProcessId_ = 0u;

    std::array<std::uint8_t, kItcmPhysicalSize> itcm_{};
    std::array<std::uint8_t, kDtcmPhysicalSize> dtcm_{};

    std::array<CacheSet, kICacheSets> icache_{};
    std::array<CacheSet, kDCacheSets> dcache_{};
    std::array<std::uint8_t, kICacheSets> icacheNextVictim_{};
    std::array<std::uint8_t, kDCacheSets> dcacheNextVictim_{};
};

}  // namespace duet::cpu