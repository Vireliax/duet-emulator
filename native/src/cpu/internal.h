#pragma once

#include <cstdint>

namespace duet::cpu::detail {

struct ShiftResult {
    std::uint32_t value;
    bool carry;
};

struct AddResult {
    std::uint32_t value;
    bool carry;
    bool overflow;
};

std::uint32_t signExtend(std::uint32_t value, unsigned bits) noexcept;
std::uint32_t rotateRight(std::uint32_t value, unsigned amount) noexcept;

// type: 0 = LSL, 1 = LSR, 2 = ASR, 3 = ROR.
ShiftResult shiftImmediate(std::uint32_t value, std::uint32_t type, std::uint32_t amount,
                           bool carryIn) noexcept;
ShiftResult shiftRegister(std::uint32_t value, std::uint32_t type, std::uint32_t amount,
                          bool carryIn) noexcept;
ShiftResult rotateRightWithExtend(std::uint32_t value, bool carryIn) noexcept;

AddResult addWithCarry(std::uint32_t lhs, std::uint32_t rhs, std::uint32_t carryIn) noexcept;
bool conditionPassed(std::uint32_t condition, std::uint32_t cpsr) noexcept;
std::uint32_t countLeadingZeros(std::uint32_t value) noexcept;

}  // namespace duet::cpu::detail
