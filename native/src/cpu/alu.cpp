#include "internal.h"

#include "duet/cpu/cpu.h"

namespace duet::cpu::detail {

std::uint32_t signExtend(std::uint32_t value, unsigned bits) noexcept {
    if (bits == 0 || bits >= 32) {
        return value;
    }
    const std::uint32_t signBit = 1u << (bits - 1u);
    const std::uint32_t mask = (1u << bits) - 1u;
    value &= mask;
    return (value ^ signBit) - signBit;
}

std::uint32_t rotateRight(std::uint32_t value, unsigned amount) noexcept {
    amount &= 31u;
    if (amount == 0u) {
        return value;
    }
    return (value >> amount) | (value << (32u - amount));
}

ShiftResult shiftImmediate(std::uint32_t value, std::uint32_t type, std::uint32_t amount,
                           bool carryIn) noexcept {
    if (amount == 0u) {
        return {value, carryIn};
    }

    switch (type & 3u) {
    case 0u:  // LSL
        if (amount < 32u) {
            return {value << amount, ((value >> (32u - amount)) & 1u) != 0u};
        }
        if (amount == 32u) {
            return {0u, (value & 1u) != 0u};
        }
        return {0u, false};
    case 1u:  // LSR
        if (amount < 32u) {
            return {value >> amount, ((value >> (amount - 1u)) & 1u) != 0u};
        }
        if (amount == 32u) {
            return {0u, (value >> 31) != 0u};
        }
        return {0u, false};
    case 2u: {  // ASR
        const bool negative = (value & 0x80000000u) != 0u;
        if (amount < 32u) {
            std::uint32_t result = value >> amount;
            if (negative) {
                result |= ~0u << (32u - amount);
            }
            return {result, ((value >> (amount - 1u)) & 1u) != 0u};
        }
        return {negative ? 0xFFFFFFFFu : 0u, negative};
    }
    default: {  // ROR
        const std::uint32_t rotate = amount & 31u;
        if (rotate == 0u) {
            return {value, (value >> 31) != 0u};
        }
        return {rotateRight(value, rotate), ((value >> (rotate - 1u)) & 1u) != 0u};
    }
    }
}

ShiftResult shiftRegister(std::uint32_t value, std::uint32_t type, std::uint32_t amount,
                          bool carryIn) noexcept {
    const std::uint32_t shiftAmount = amount & 0xFFu;
    if (shiftAmount == 0u) {
        return {value, carryIn};
    }
    return shiftImmediate(value, type, shiftAmount, carryIn);
}

ShiftResult rotateRightWithExtend(std::uint32_t value, bool carryIn) noexcept {
    const std::uint32_t result = (carryIn ? 0x80000000u : 0u) | (value >> 1);
    return {result, (value & 1u) != 0u};
}

AddResult addWithCarry(std::uint32_t lhs, std::uint32_t rhs, std::uint32_t carryIn) noexcept {
    const std::uint64_t sum =
        static_cast<std::uint64_t>(lhs) + static_cast<std::uint64_t>(rhs) + (carryIn & 1u);
    const std::uint32_t value = static_cast<std::uint32_t>(sum);
    const bool carry = (sum >> 32) != 0u;
    const bool overflow = (((lhs ^ value) & (rhs ^ value)) & 0x80000000u) != 0u;
    return {value, carry, overflow};
}

bool conditionPassed(std::uint32_t condition, std::uint32_t cpsr) noexcept {
    const bool n = (cpsr & kCpsrN) != 0u;
    const bool z = (cpsr & kCpsrZ) != 0u;
    const bool c = (cpsr & kCpsrC) != 0u;
    const bool v = (cpsr & kCpsrV) != 0u;

    bool result = false;
    switch ((condition >> 1) & 7u) {
    case 0u:
        result = z;  // EQ / NE
        break;
    case 1u:
        result = c;  // CS / CC
        break;
    case 2u:
        result = n;  // MI / PL
        break;
    case 3u:
        result = v;  // VS / VC
        break;
    case 4u:
        result = c && !z;  // HI / LS
        break;
    case 5u:
        result = n == v;  // GE / LT
        break;
    case 6u:
        result = !z && (n == v);  // GT / LE
        break;
    default:
        result = true;  // AL
        break;
    }

    if ((condition & 1u) != 0u && ((condition >> 1) & 7u) != 7u) {
        result = !result;
    }
    return result;
}

std::uint32_t countLeadingZeros(std::uint32_t value) noexcept {
    if (value == 0u) {
        return 32u;
    }
    std::uint32_t count = 0u;
    std::uint32_t mask = 0x80000000u;
    while ((value & mask) == 0u) {
        ++count;
        mask >>= 1;
    }
    return count;
}

}  // namespace duet::cpu::detail
