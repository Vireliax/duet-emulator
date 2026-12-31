#pragma once

#include <cstdint>

namespace duet::system {

// ARM9 hardware math coprocessor (0x04000280-0x040002BF): signed integer
// divider and integer square-root unit. These are plain registers owned by the
// ARM9; the ARM7 sees no entries here and faults on access.
//
// Registers (offsets from kBaseAddress):
//   0x00  DIVCNT        16-bit: bit 0-1 mode (0=32/32, 1=64/32, 2=64/64,
//                       3=reserved alias of 1), bit 14 divide-by-zero,
//                       bit 15 busy (both status read-only)
//   0x10  DIV_NUMER     64-bit signed numerator (two 32-bit words)
//   0x18  DIV_DENOM     64-bit signed denominator
//   0x20  DIV_RESULT    64-bit signed quotient (read-only)
//   0x28  DIVREM_RESULT 64-bit signed remainder (read-only)
//   0x30  SQRTCNT       16-bit: bit 0 mode (0=32-bit, 1=64-bit), bit 15 busy
//   0x34  SQRT_RESULT   32-bit result (read-only)
//   0x38  SQRT_PARAM    64-bit parameter
//
// A division starts whenever DIVCNT, DIV_NUMER or DIV_DENOM is written and
// completes after 18 master clocks in 32/32 mode or 34 clocks otherwise. A
// square root starts whenever SQRTCNT or SQRT_PARAM is written and completes
// after 13 master clocks. While an operation is busy the previous result
// registers stay visible; the result registers update when busy clears.
//
// The whole documented window accepts aligned 8/16/32-bit reads (and 32-bit
// writes to DIVCNT/SQRTCNT are treated as the low 16 bits) so guest code using
// narrower loads cannot be surprised. Result registers are read-only. The
// division semantics follow GBATEK/melonDS: DIV0 produces a +/-1 quotient
// whose 32-bit-mode upper word is complemented, INT_MIN/-1 clamps to INT_MIN,
// and the divide-by-zero flag tests the full 64-bit denominator.
class Arm9Math {
public:
    static constexpr std::uint32_t kBaseAddress = 0x04000280u;
    static constexpr std::uint32_t kSize = 0x40u;

    static constexpr std::uint16_t kDivBusy = 0x8000u;
    static constexpr std::uint16_t kDivByZero = 0x4000u;
    static constexpr std::uint16_t kSqrtBusy = 0x8000u;

    static constexpr unsigned kDiv32Cycles = 18u;
    static constexpr unsigned kDiv64Cycles = 34u;
    static constexpr unsigned kSqrtCycles = 13u;

    Arm9Math() noexcept = default;

    // Clears all registers, results, flags and busy timers.
    void reset() noexcept;

    // Advances the math unit by one 33.51 MHz master clock.
    void tick() noexcept;

    // Returns true when an access of width (1, 2 or 4 bytes) at offset is a
    // documented register lane. write selects the writable register set.
    static bool validAccess(std::uint32_t offset, unsigned width, bool write) noexcept;

    // Register-lane access. On failure value is left untouched and state is
    // unchanged. SystemBus only registers lanes for which validAccess is true,
    // so these return false only for invalid width/alignment combinations.
    bool read(std::uint32_t offset, unsigned width, std::uint32_t& value) const noexcept;
    bool write(std::uint32_t offset, unsigned width, std::uint32_t value) noexcept;

    std::uint16_t divCnt() const noexcept {
        return static_cast<std::uint16_t>(divMode_ |
                                          (divZero_ ? kDivByZero : 0u) |
                                          (divBusy_ != 0u ? kDivBusy : 0u));
    }
    std::uint16_t sqrtCnt() const noexcept {
        return static_cast<std::uint16_t>(sqrtMode_ |
                                          (sqrtBusy_ != 0u ? kSqrtBusy : 0u));
    }
    bool divBusy() const noexcept { return divBusy_ != 0u; }
    bool sqrtBusy() const noexcept { return sqrtBusy_ != 0u; }
    std::uint64_t divNumerator() const noexcept { return pack64(divNumer_); }
    std::uint64_t divDenominator() const noexcept { return pack64(divDenom_); }
    std::uint64_t divResult() const noexcept { return pack64(divResult_); }
    std::uint64_t divRemainder() const noexcept { return pack64(divRemResult_); }
    std::uint32_t sqrtResult() const noexcept { return sqrtResult_; }
    std::uint64_t sqrtParam() const noexcept { return pack64(sqrtParam_); }

private:
    void startDiv() noexcept;
    void finishDiv() noexcept;
    void startSqrt() noexcept;
    void finishSqrt() noexcept;

    static std::uint64_t pack64(const std::uint32_t words[2]) noexcept {
        return (static_cast<std::uint64_t>(words[1]) << 32) |
               static_cast<std::uint64_t>(words[0]);
    }
    static void unpack64(std::uint64_t value, std::uint32_t words[2]) noexcept {
        words[0] = static_cast<std::uint32_t>(value);
        words[1] = static_cast<std::uint32_t>(value >> 32);
    }

    std::uint16_t divMode_ = 0u;       // DIVCNT bits 0-1
    bool divZero_ = false;              // DIVCNT bit 14
    unsigned divBusy_ = 0u;             // master clocks remaining, 0 = ready
    std::uint32_t divNumer_[2] = {0u, 0u};
    std::uint32_t divDenom_[2] = {0u, 0u};
    std::uint32_t divResult_[2] = {0u, 0u};
    std::uint32_t divRemResult_[2] = {0u, 0u};

    std::uint16_t sqrtMode_ = 0u;       // SQRTCNT bit 0
    unsigned sqrtBusy_ = 0u;
    std::uint32_t sqrtResult_ = 0u;
    std::uint32_t sqrtParam_[2] = {0u, 0u};
};

}  // namespace duet::system
