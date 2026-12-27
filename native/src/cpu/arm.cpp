#include "duet/cpu/cpu.h"

#include "internal.h"

namespace duet::cpu {

StepResult Cpu::executeArm(std::uint32_t instruction) {
    const std::uint32_t condition = instruction >> 28;

    if (condition == 0xFu) {
        // BLX (immediate) is the only unconditional ARM instruction in this
        // milestone. Its top seven bits are 1111101; bit 24 is the H bit.
        if ((instruction & 0xFE000000u) == 0xFA000000u) {
            if (model_ != CpuModel::Arm946eS) {
                return StepResult::Unimplemented;
            }

            const std::uint32_t h = (instruction >> 24) & 1u;
            const std::uint32_t imm24 = instruction & 0x00FFFFFFu;
            const std::uint32_t target =
                pc_ + 8u + (detail::signExtend(imm24, 24u) << 2) + (h << 1);
            bankedReg(14u) = pc_ + 4u;
            cpsr_ |= kCpsrT;
            branchTo(target);
            return StepResult::Ok;
        }
        return StepResult::Unimplemented;
    }

    if (!detail::conditionPassed(condition, cpsr_)) {
        pc_ += 4u;
        return StepResult::Ok;
    }

    const std::uint32_t group = (instruction >> 25) & 7u;

    if (group == 5u) {  // B, BL
        const std::uint32_t imm24 = instruction & 0x00FFFFFFu;
        const std::uint32_t target =
            pc_ + 8u + (detail::signExtend(imm24, 24u) << 2);
        if (((instruction >> 24) & 1u) != 0u) {
            bankedReg(14u) = pc_ + 4u;
        }
        branchTo(target);
        return StepResult::Ok;
    }

    if (group < 2u) {  // Data processing, control extension, and multiplies.
        if (group == 0u) {
            // Control extension space: opcode bits 27:23 == 00010 with S == 0.
            if ((instruction & 0x0F900000u) == 0x01000000u) {
                const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);

                if ((instruction & 0x0FFFFFF0u) == 0x012FFF10u) {  // BX Rm
                    const std::uint32_t target = readReg(rm);
                    if ((target & 1u) != 0u) {
                        cpsr_ |= kCpsrT;
                    } else {
                        cpsr_ &= ~kCpsrT;
                    }
                    branchTo(target & ~1u);
                    return StepResult::Ok;
                }

                if ((instruction & 0x0FFFFFF0u) == 0x012FFF30u) {  // BLX Rm
                    if (model_ != CpuModel::Arm946eS) {
                        return StepResult::Unimplemented;
                    }
                    const std::uint32_t target = readReg(rm);
                    bankedReg(14u) = pc_ + 4u;
                    if ((target & 1u) != 0u) {
                        cpsr_ |= kCpsrT;
                    } else {
                        cpsr_ &= ~kCpsrT;
                    }
                    branchTo(target & ~1u);
                    return StepResult::Ok;
                }

                if ((instruction & 0x0FFF0FF0u) == 0x016F0F10u) {  // CLZ Rd, Rm
                    if (model_ != CpuModel::Arm946eS) {
                        return StepResult::Unimplemented;
                    }
                    const std::uint8_t rd =
                        static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);
                    if (rd == 15u || rm == 15u) {
                        return StepResult::Unimplemented;
                    }
                    bankedReg(rd) = detail::countLeadingZeros(readReg(rm));
                    pc_ += 4u;
                    return StepResult::Ok;
                }

                // MRS, MSR (register), BKPT, DSP instructions, and other
                // unallocated control-space encodings.
                return StepResult::Unimplemented;
            }

            // Multiply, multiply-accumulate, swap, and extra load/store space.
            if ((instruction & 0x00000090u) == 0x00000090u) {
                return StepResult::Unimplemented;
            }
        }

        return executeArmDataProcessing(instruction);
    }

    // Single data transfer, block data transfer, coprocessor, and SWI spaces
    // are not implemented in this milestone.
    return StepResult::Unimplemented;
}

StepResult Cpu::executeArmDataProcessing(std::uint32_t instruction) {
    const std::uint32_t opcode = (instruction >> 21) & 0x0Fu;
    const bool setFlags = ((instruction >> 20) & 1u) != 0u;
    if (opcode >= 8u && opcode <= 11u && !setFlags) {
        // These opcodes are TST/TEQ/CMP/CMN only with S == 1. With S == 0,
        // this encoding space belongs to control or unallocated instructions.
        return StepResult::Unimplemented;
    }

    const std::uint8_t rn = static_cast<std::uint8_t>((instruction >> 16) & 0x0Fu);
    const std::uint8_t rd = static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);
    const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);

    const bool carryIn = (cpsr_ & kCpsrC) != 0u;
    std::uint32_t operand2 = 0u;
    bool shifterCarry = carryIn;

    if (((instruction >> 25) & 1u) != 0u) {
        // Immediate operand: 8-bit value rotated right by an even amount.
        const std::uint32_t imm8 = instruction & 0xFFu;
        const std::uint32_t rotate = ((instruction >> 8) & 0x0Fu) * 2u;
        operand2 = detail::rotateRight(imm8, rotate);
        shifterCarry = rotate == 0u ? carryIn : (operand2 & 0x80000000u) != 0u;
    } else if ((instruction & 0x10u) == 0u) {
        // Register operand with an immediate shift.
        const std::uint32_t shiftType = (instruction >> 5) & 3u;
        const std::uint32_t imm5 = (instruction >> 7) & 0x1Fu;

        if (shiftType == 3u && imm5 == 0u) {
            const detail::ShiftResult shifted =
                detail::rotateRightWithExtend(readReg(rm), carryIn);
            operand2 = shifted.value;
            shifterCarry = shifted.carry;
        } else {
            std::uint32_t amount = imm5;
            if (shiftType == 0u) {
                amount = imm5;  // LSL #0 is encoded as imm5 == 0.
            } else if (shiftType == 1u || shiftType == 2u) {
                amount = imm5 == 0u ? 32u : imm5;  // LSR/ASR #32 is imm5 == 0.
            }
            const detail::ShiftResult shifted =
                detail::shiftImmediate(readReg(rm), shiftType, amount, carryIn);
            operand2 = shifted.value;
            shifterCarry = shifted.carry;
        }
    } else {
        // Register operand shifted by a register (bottom byte of Rs).
        const std::uint8_t rs =
            static_cast<std::uint8_t>((instruction >> 8) & 0x0Fu);
        const std::uint32_t shiftType = (instruction >> 5) & 3u;
        const std::uint32_t amount = readReg(rs) & 0xFFu;
        const detail::ShiftResult shifted =
            detail::shiftRegister(readReg(rm), shiftType, amount, carryIn);
        operand2 = shifted.value;
        shifterCarry = shifted.carry;
    }

    const std::uint32_t operand1 = readReg(rn);

    std::uint32_t result = 0u;
    bool writeResult = true;
    bool logical = false;
    bool carry = shifterCarry;
    bool overflow = false;
    detail::AddResult arithmetic{};

    switch (opcode) {
    case 0u:  // AND
        result = operand1 & operand2;
        logical = true;
        break;
    case 1u:  // EOR
        result = operand1 ^ operand2;
        logical = true;
        break;
    case 2u:  // SUB
        arithmetic = detail::addWithCarry(operand1, ~operand2, 1u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        break;
    case 3u:  // RSB
        arithmetic = detail::addWithCarry(operand2, ~operand1, 1u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        break;
    case 4u:  // ADD
        arithmetic = detail::addWithCarry(operand1, operand2, 0u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        break;
    case 5u:  // ADC
        arithmetic = detail::addWithCarry(operand1, operand2, carryIn ? 1u : 0u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        break;
    case 6u:  // SBC
        arithmetic = detail::addWithCarry(operand1, ~operand2, carryIn ? 1u : 0u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        break;
    case 7u:  // RSC
        arithmetic = detail::addWithCarry(operand2, ~operand1, carryIn ? 1u : 0u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        break;
    case 8u:  // TST
        result = operand1 & operand2;
        logical = true;
        writeResult = false;
        break;
    case 9u:  // TEQ
        result = operand1 ^ operand2;
        logical = true;
        writeResult = false;
        break;
    case 10u:  // CMP
        arithmetic = detail::addWithCarry(operand1, ~operand2, 1u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        writeResult = false;
        break;
    case 11u:  // CMN
        arithmetic = detail::addWithCarry(operand1, operand2, 0u);
        result = arithmetic.value;
        carry = arithmetic.carry;
        overflow = arithmetic.overflow;
        writeResult = false;
        break;
    case 12u:  // ORR
        result = operand1 | operand2;
        logical = true;
        break;
    case 13u:  // MOV
        result = operand2;
        logical = true;
        break;
    case 14u:  // BIC
        result = operand1 & ~operand2;
        logical = true;
        break;
    case 15u:  // MVN
        result = ~operand2;
        logical = true;
        break;
    default:
        return StepResult::Unimplemented;
    }

    const bool writesPc = writeResult && rd == 15u;
    if (writesPc && setFlags &&
        (mode_ == ProcessorMode::User || mode_ == ProcessorMode::System)) {
        // S == 1 with Rd == R15 restores the CPSR from the SPSR. User and
        // System modes have no SPSR, so this form is UNPREDICTABLE.
        return StepResult::Unimplemented;
    }

    if (setFlags && !writesPc) {
        if (logical) {
            setLogicFlags(result, shifterCarry);
        } else {
            setArithmeticFlags(result, carry, overflow);
        }
    }

    if (writeResult) {
        if (rd == 15u) {
            if (setFlags) {
                restoreCpsrFromSpsr();
            }
            branchTo(result);
            return StepResult::Ok;
        }
        bankedReg(rd) = result;
    }

    pc_ += 4u;
    return StepResult::Ok;
}

}  // namespace duet::cpu
