#include "duet/cpu/cpu.h"

#include "internal.h"

namespace duet::cpu {

StepResult Cpu::executeArm(Bus& bus, std::uint32_t instruction) {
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

    if (group == 2u || group == 3u) {  // Single data transfer (immediate/register offset)
        return executeArmSingleDataTransfer(bus, instruction);
    }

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
            // Bits 27:23 == 00010 with S == 0 are shared by the control
            // extension space and extra load/store instructions whose
            // P=1, U=0, I=0, W=0, L=0. Extra load/store, multiply, and swap
            // encodings all have bits 7 and 4 set; control extension
            // instructions never do.
            if ((instruction & 0x00000090u) == 0x00000090u) {
                return executeArmHalfwordTransfer(bus, instruction);
            }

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
            // Halfword and signed transfers are selected inside the helper;
            // multiplies, swaps, and long multiplies stay unimplemented.
            if ((instruction & 0x00000090u) == 0x00000090u) {
                return executeArmHalfwordTransfer(bus, instruction);
            }
        }

        return executeArmDataProcessing(instruction);
    }

    // Block data transfer, coprocessor, and SWI spaces are not implemented
    // in this milestone.
    return StepResult::Unimplemented;
}

StepResult Cpu::executeArmSingleDataTransfer(Bus& bus, std::uint32_t instruction) {
    const bool registerOffset = ((instruction >> 25) & 1u) != 0u;
    const bool preIndex = ((instruction >> 24) & 1u) != 0u;
    const bool add = ((instruction >> 23) & 1u) != 0u;
    const bool isByte = ((instruction >> 22) & 1u) != 0u;
    const bool writeBackBit = ((instruction >> 21) & 1u) != 0u;
    const bool isLoad = ((instruction >> 20) & 1u) != 0u;
    const std::uint8_t rn = static_cast<std::uint8_t>((instruction >> 16) & 0x0Fu);
    const std::uint8_t rd = static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);

    std::uint32_t offset = 0u;
    if (registerOffset) {
        // A register-specified shift amount (bit 4 set) is not part of the
        // single data transfer space.
        if ((instruction & 0x10u) != 0u) {
            return StepResult::Unimplemented;
        }
        const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);
        if (rm == 15u) {
            // Using the PC as the offset register is UNPREDICTABLE.
            return StepResult::Unimplemented;
        }

        const std::uint32_t shiftType = (instruction >> 5) & 3u;
        const std::uint32_t imm5 = (instruction >> 7) & 0x1Fu;
        const bool carryIn = (cpsr_ & kCpsrC) != 0u;
        if (shiftType == 3u && imm5 == 0u) {
            offset = detail::rotateRightWithExtend(readReg(rm), carryIn).value;
        } else {
            std::uint32_t amount = imm5;
            if (shiftType == 1u || shiftType == 2u) {
                amount = imm5 == 0u ? 32u : imm5;  // LSR #32 and ASR #32.
            }
            offset = detail::shiftImmediate(readReg(rm), shiftType, amount, carryIn).value;
        }
    } else {
        offset = instruction & 0xFFFu;
    }

    // Post-indexed forms always write back, including the P=0, W=1 encoding
    // of LDRT/STRT. Privilege is not modeled, so those execute like ordinary
    // post-indexed transfers and still update the base.
    const bool writeBack = !preIndex || writeBackBit;
    if (writeBack && (rn == 15u || rd == rn)) {
        // Writeback to the PC, and writeback colliding with Rd, are
        // UNPREDICTABLE for both loads and stores.
        return StepResult::Unimplemented;
    }
    if (isByte && rd == 15u) {
        // LDRB PC and STRB PC are UNPREDICTABLE.
        return StepResult::Unimplemented;
    }

    const std::uint32_t base = readReg(rn);
    const std::uint32_t index = add ? (base + offset) : (base - offset);
    const std::uint32_t address = preIndex ? index : base;

    if (!isLoad) {
        // Word stores ignore address bits 1:0; byte stores use the exact
        // address. STR PC stores PC+12, following the ARM7TDMI data sheet.
        const std::uint32_t value = rd == 15u ? pc_ + 12u : readReg(rd);
        const bool stored = isByte
                                ? bus.write8(model_, address,
                                             static_cast<std::uint8_t>(value & 0xFFu))
                                : bus.write32(model_, address & ~3u, value);
        if (!stored) {
            return StepResult::DataFault;
        }
        if (writeBack) {
            bankedReg(rn) = index;
        }
        pc_ += 4u;
        return StepResult::Ok;
    }

    if (isByte) {
        std::uint8_t value = 0u;
        if (!bus.read8(model_, address, value)) {
            return StepResult::DataFault;
        }
        if (writeBack) {
            bankedReg(rn) = index;
        }
        bankedReg(rd) = value;
        pc_ += 4u;
        return StepResult::Ok;
    }

    if (rd == 15u && (address & 3u) != 0u) {
        // A word load into the PC requires a word-aligned source address.
        return StepResult::Unimplemented;
    }

    // Pre-ARMv6 word loads read the aligned word and rotate it right by
    // 8 * address[1:0] (CP15 A=0, U=0 assumed for this milestone).
    std::uint32_t value = 0u;
    if (!bus.read32(model_, address & ~3u, value)) {
        return StepResult::DataFault;
    }
    value = detail::rotateRight(value, (address & 3u) * 8u);

    if (rd == 15u) {
        if (model_ == CpuModel::Arm946eS) {
            // ARMv5T: bit 0 selects ARM or Thumb state, and bits[1:0] == 0b10
            // is not a valid target.
            if ((value & 3u) == 2u) {
                return StepResult::Unimplemented;
            }
            if (writeBack) {
                bankedReg(rn) = index;
            }
            if ((value & 1u) != 0u) {
                cpsr_ |= kCpsrT;
                pc_ = value & ~1u;
            } else {
                cpsr_ &= ~kCpsrT;
                pc_ = value & ~3u;
            }
            return StepResult::Ok;
        }

        // ARM7TDMI: the loaded address is word-aligned and the instruction
        // set state is unchanged.
        if (writeBack) {
            bankedReg(rn) = index;
        }
        pc_ = value & ~3u;
        return StepResult::Ok;
    }

    if (writeBack) {
        bankedReg(rn) = index;
    }
    bankedReg(rd) = value;
    pc_ += 4u;
    return StepResult::Ok;
}

StepResult Cpu::executeArmHalfwordTransfer(Bus& bus, std::uint32_t instruction) {
    const bool preIndex = ((instruction >> 24) & 1u) != 0u;
    const bool add = ((instruction >> 23) & 1u) != 0u;
    const bool registerOffset = ((instruction >> 22) & 1u) != 0u;
    const bool writeBackBit = ((instruction >> 21) & 1u) != 0u;
    const bool isLoad = ((instruction >> 20) & 1u) != 0u;
    const std::uint32_t op = (instruction >> 5) & 3u;  // bit 1 = S, bit 0 = H
    const bool isSigned = (op & 2u) != 0u;
    const bool isHalfword = (op & 1u) != 0u;

    // S=0,H=0 belongs to the swap and multiply spaces. Signed stores do not
    // exist, so S=1 with L=0 is unallocated.
    if ((!isSigned && !isHalfword) || (isSigned && !isLoad)) {
        return StepResult::Unimplemented;
    }

    const std::uint8_t rn = static_cast<std::uint8_t>((instruction >> 16) & 0x0Fu);
    const std::uint8_t rd = static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);

    // Byte and halfword loads into the PC are UNPREDICTABLE, as is STRH with
    // the PC as its source.
    if (rd == 15u && (isLoad || !isSigned)) {
        return StepResult::Unimplemented;
    }

    std::uint32_t offset = 0u;
    if (registerOffset) {
        if ((instruction & 0x00000F00u) != 0u) {
            return StepResult::Unimplemented;  // Bits 11:8 are SBZ.
        }
        const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);
        if (rm == 15u) {
            return StepResult::Unimplemented;  // PC as offset register is UNPREDICTABLE.
        }
        offset = readReg(rm);
    } else {
        // The 8-bit immediate is split across bits 11:8 and bits 3:0.
        offset = ((instruction >> 4) & 0xF0u) | (instruction & 0x0Fu);
    }

    const bool writeBack = !preIndex || writeBackBit;
    if (writeBack && (rn == 15u || rd == rn)) {
        return StepResult::Unimplemented;
    }

    const std::uint32_t base = readReg(rn);
    const std::uint32_t index = add ? (base + offset) : (base - offset);
    const std::uint32_t address = preIndex ? index : base;

    if (isHalfword && (address & 1u) != 0u) {
        // Unaligned halfword behavior before ARMv6 is UNPREDICTABLE.
        return StepResult::Unimplemented;
    }

    if (isLoad) {
        std::uint32_t value = 0u;
        if (isHalfword) {
            std::uint16_t half = 0u;
            if (!bus.read16(model_, address, half)) {
                return StepResult::DataFault;
            }
            value = isSigned ? detail::signExtend(half, 16u)
                             : static_cast<std::uint32_t>(half);
        } else {
            std::uint8_t byte = 0u;
            if (!bus.read8(model_, address, byte)) {
                return StepResult::DataFault;
            }
            value = detail::signExtend(byte, 8u);
        }

        if (writeBack) {
            bankedReg(rn) = index;
        }
        bankedReg(rd) = value;
        pc_ += 4u;
        return StepResult::Ok;
    }

    // Only STRH reaches this point with a store.
    if (!bus.write16(model_, address, static_cast<std::uint16_t>(readReg(rd) & 0xFFFFu))) {
        return StepResult::DataFault;
    }
    if (writeBack) {
        bankedReg(rn) = index;
    }
    pc_ += 4u;
    return StepResult::Ok;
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
