#include "duet/system/arm9_math.h"

namespace duet::system {

namespace {

std::uint32_t widthMask(unsigned width) noexcept {
    if (width == 1u) {
        return 0xFFu;
    }
    if (width == 2u) {
        return 0xFFFFu;
    }
    return 0xFFFFFFFFu;
}

std::uint32_t extractLane(std::uint64_t value, unsigned localOffset,
                          unsigned width) noexcept {
    return static_cast<std::uint32_t>((value >> (localOffset * 8u)) &
                                      widthMask(width));
}

std::uint64_t insertLane64(std::uint64_t value, unsigned localOffset,
                           unsigned width, std::uint32_t lane) noexcept {
    const unsigned shift = localOffset * 8u;
    const std::uint64_t mask =
        static_cast<std::uint64_t>(widthMask(width)) << shift;
    return (value & ~mask) |
           ((static_cast<std::uint64_t>(lane) & widthMask(width)) << shift);
}

std::uint16_t insertLane16(std::uint16_t value, unsigned localOffset,
                           unsigned width, std::uint32_t lane) noexcept {
    const unsigned shift = localOffset * 8u;
    const std::uint32_t mask = widthMask(width) << shift;
    return static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(value) & ~mask) |
        ((lane & widthMask(width)) << shift));
}

bool inRange(std::uint32_t offset, unsigned width, std::uint32_t first,
             std::uint32_t last) noexcept {
    return offset >= first && offset <= last &&
           offset + width - 1u <= last;
}

}  // namespace

void Arm9Math::reset() noexcept {
    divMode_ = 0u;
    divZero_ = false;
    divBusy_ = 0u;
    divNumer_[0] = divNumer_[1] = 0u;
    divDenom_[0] = divDenom_[1] = 0u;
    divResult_[0] = divResult_[1] = 0u;
    divRemResult_[0] = divRemResult_[1] = 0u;
    sqrtMode_ = 0u;
    sqrtBusy_ = 0u;
    sqrtResult_ = 0u;
    sqrtParam_[0] = sqrtParam_[1] = 0u;
}

void Arm9Math::tick() noexcept {
    if (divBusy_ != 0u) {
        --divBusy_;
        if (divBusy_ == 0u) {
            finishDiv();
        }
    }
    if (sqrtBusy_ != 0u) {
        --sqrtBusy_;
        if (sqrtBusy_ == 0u) {
            finishSqrt();
        }
    }
}

bool Arm9Math::validAccess(std::uint32_t offset, unsigned width,
                           bool write) noexcept {
    if (width != 1u && width != 2u && width != 4u) {
        return false;
    }
    if (offset >= kSize || (offset % width) != 0u) {
        return false;
    }
    // Control registers: halfword plus byte/word views; the upper half of a
    // 32-bit access is ignored.
    if (inRange(offset, width, 0x00u, 0x03u) ||
        inRange(offset, width, 0x30u, 0x33u)) {
        // Halfword at the base, word at the base (upper 16 bits ignored), or
        // either byte.
        const std::uint32_t base = offset < 0x10u ? 0x00u : 0x30u;
        return offset == base || (width == 1u && offset == base + 1u);
    }
    // Operand registers.
    if (inRange(offset, width, 0x10u, 0x1Fu) ||
        inRange(offset, width, 0x38u, 0x3Fu)) {
        return true;
    }
    // Result registers are read-only.
    if (!write && (inRange(offset, width, 0x20u, 0x2Fu) ||
                   inRange(offset, width, 0x34u, 0x37u))) {
        return true;
    }
    return false;
}

bool Arm9Math::read(std::uint32_t offset, unsigned width,
                    std::uint32_t& value) const noexcept {
    if (!validAccess(offset, width, false)) {
        return false;
    }
    if (offset < 0x04u) {
        value = extractLane(divCnt(), offset, width);
        return true;
    }
    if (offset >= 0x30u && offset < 0x34u) {
        value = extractLane(sqrtCnt(), offset - 0x30u, width);
        return true;
    }
    if (offset >= 0x10u && offset < 0x20u) {
        value = extractLane(pack64(offset < 0x18u ? divNumer_ : divDenom_),
                            offset & 0x07u, width);
        return true;
    }
    if (offset >= 0x20u && offset < 0x30u) {
        value = extractLane(pack64(offset < 0x28u ? divResult_ : divRemResult_),
                            offset & 0x07u, width);
        return true;
    }
    if (offset >= 0x34u && offset < 0x38u) {
        value = extractLane(static_cast<std::uint64_t>(sqrtResult_),
                            offset - 0x34u, width);
        return true;
    }
    if (offset >= 0x38u && offset < 0x40u) {
        value = extractLane(pack64(sqrtParam_), offset - 0x38u, width);
        return true;
    }
    return false;
}

bool Arm9Math::write(std::uint32_t offset, unsigned width,
                     std::uint32_t value) noexcept {
    if (!validAccess(offset, width, true)) {
        return false;
    }
    if (offset < 0x04u) {
        std::uint32_t merged = insertLane16(divCnt(), offset, width, value);
        if (width == 4u) {
            merged &= 0xFFFFu;
        }
        divMode_ = static_cast<std::uint16_t>(merged & 0x0003u);
        startDiv();
        return true;
    }
    if (offset >= 0x30u && offset < 0x34u) {
        std::uint32_t merged = insertLane16(sqrtCnt(), offset - 0x30u, width, value);
        if (width == 4u) {
            merged &= 0xFFFFu;
        }
        sqrtMode_ = static_cast<std::uint16_t>(merged & 0x0001u);
        startSqrt();
        return true;
    }
    if (offset >= 0x10u && offset < 0x20u) {
        std::uint32_t* operand = offset < 0x18u ? divNumer_ : divDenom_;
        const std::uint32_t local = (offset & 0x07u);
        unpack64(insertLane64(pack64(operand), local, width, value), operand);
        startDiv();
        return true;
    }
    if (offset >= 0x38u && offset < 0x40u) {
        const std::uint32_t local = offset - 0x38u;
        unpack64(insertLane64(pack64(sqrtParam_), local, width, value),
                 sqrtParam_);
        startSqrt();
        return true;
    }
    return false;
}

void Arm9Math::startDiv() noexcept {
    divBusy_ = divMode_ == 0u ? kDiv32Cycles : kDiv64Cycles;
}

void Arm9Math::finishDiv() noexcept {
    const std::uint64_t numerator = pack64(divNumer_);
    const std::uint64_t denominator = pack64(divDenom_);
    std::uint64_t quotient = 0u;
    std::uint64_t remainder = 0u;

    if (divMode_ == 0u) {
        const std::int32_t num = static_cast<std::int32_t>(numerator);
        const std::int32_t den = static_cast<std::int32_t>(denominator);
        if (den == 0) {
            // GBATEK/melonDS: +/-1 quotient with the upper 32 bits of the
            // 32-bit result complemented. The low word is the 32-bit result
            // (+1 for a negative numerator, -1 otherwise); the high word is
            // 0xFFFFFFFF for a negative numerator and zero otherwise.
            quotient = num < 0 ? 0xFFFFFFFF00000001ull
                               : 0x00000000FFFFFFFFull;
            remainder = static_cast<std::uint64_t>(
                static_cast<std::int64_t>(num));
        } else if (num == (-0x7FFFFFFF - 1) && den == -1) {
            quotient = 0x0000000080000000ull;
            remainder = 0u;
        } else {
            quotient = static_cast<std::uint64_t>(
                static_cast<std::int64_t>(num / den));
            remainder = static_cast<std::uint64_t>(
                static_cast<std::int64_t>(num % den));
        }
    } else if (divMode_ == 1u || divMode_ == 3u) {
        const std::int64_t num = static_cast<std::int64_t>(numerator);
        const std::int32_t den = static_cast<std::int32_t>(denominator);
        if (den == 0) {
            quotient = num < 0 ? 1ull : 0xFFFFFFFFFFFFFFFFull;
            remainder = static_cast<std::uint64_t>(num);
        } else if (num == (-0x7FFFFFFFFFFFFFFFll - 1) && den == -1) {
            quotient = 0x8000000000000000ull;
            remainder = 0u;
        } else {
            quotient = static_cast<std::uint64_t>(num / den);
            remainder = static_cast<std::uint64_t>(num % den);
        }
    } else {
        const std::int64_t num = static_cast<std::int64_t>(numerator);
        const std::int64_t den = static_cast<std::int64_t>(denominator);
        if (den == 0) {
            quotient = num < 0 ? 1ull : 0xFFFFFFFFFFFFFFFFull;
            remainder = static_cast<std::uint64_t>(num);
        } else if (num == (-0x7FFFFFFFFFFFFFFFll - 1) && den == -1) {
            quotient = 0x8000000000000000ull;
            remainder = 0u;
        } else {
            quotient = static_cast<std::uint64_t>(num / den);
            remainder = static_cast<std::uint64_t>(num % den);
        }
    }

    unpack64(quotient, divResult_);
    unpack64(remainder, divRemResult_);
    divBusy_ = 0u;
    divZero_ = (divDenom_[0] | divDenom_[1]) == 0u;
}

void Arm9Math::startSqrt() noexcept {
    sqrtBusy_ = kSqrtCycles;
}

void Arm9Math::finishSqrt() noexcept {
    const bool mode64 = (sqrtMode_ & 0x0001u) != 0u;
    std::uint64_t value = mode64 ? pack64(sqrtParam_)
                                 : static_cast<std::uint64_t>(sqrtParam_[0]);
    unsigned nbits = mode64 ? 32u : 16u;
    unsigned topshift = mode64 ? 62u : 30u;

    std::uint32_t result = 0u;
    std::uint64_t remainder = 0u;
    for (unsigned i = 0u; i < nbits; ++i) {
        remainder = (remainder << 2) + ((value >> topshift) & 0x3u);
        value <<= 2;
        result <<= 1;
        const std::uint64_t product =
            (static_cast<std::uint64_t>(result) << 1) + 1u;
        if (remainder >= product) {
            remainder -= product;
            ++result;
        }
    }
    sqrtResult_ = result;
    sqrtBusy_ = 0u;
}

}  // namespace duet::system
