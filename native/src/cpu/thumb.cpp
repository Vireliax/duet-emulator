#include "duet/cpu/cpu.h"

#include "internal.h"

namespace duet::cpu {

StepResult Cpu::executeThumb(Bus& bus, std::uint16_t instruction) {
    const std::uint32_t instr = instruction;

    // Format 1: move shifted register (LSL, LSR, ASR by immediate).
    // Bits 15:11 are 00000 for LSL, 00001 for LSR, and 00010 for ASR; the
    // 00011 pattern belongs to format 2.
    const std::uint32_t top5 = instr & 0xF800u;
    if (top5 == 0x0000u || top5 == 0x0800u || top5 == 0x1000u) {
        const std::uint32_t op = (instr >> 11) & 3u;
        const std::uint32_t offset5 = (instr >> 6) & 0x1Fu;
        const std::uint8_t rs = static_cast<std::uint8_t>((instr >> 3) & 7u);
        const std::uint8_t rd = static_cast<std::uint8_t>(instr & 7u);

        const std::uint32_t amount =
            (op != 0u && offset5 == 0u) ? 32u : offset5;
        const detail::ShiftResult shifted = detail::shiftImmediate(
            readReg(rs), op, amount, (cpsr_ & kCpsrC) != 0u);

        bankedReg(rd) = shifted.value;
        setLogicFlags(shifted.value, shifted.carry);
        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 2: add or subtract register/immediate 3-bit value.
    if ((instr & 0xF800u) == 0x1800u) {
        const bool immediate = ((instr >> 10) & 1u) != 0u;
        const bool subtract = ((instr >> 9) & 1u) != 0u;
        const std::uint8_t offset3 = static_cast<std::uint8_t>((instr >> 6) & 7u);
        const std::uint8_t rs = static_cast<std::uint8_t>((instr >> 3) & 7u);
        const std::uint8_t rd = static_cast<std::uint8_t>(instr & 7u);

        const std::uint32_t operand = immediate ? offset3 : readReg(offset3);
        const std::uint32_t lhs = readReg(rs);
        const detail::AddResult sum =
            subtract ? detail::addWithCarry(lhs, ~operand, 1u)
                     : detail::addWithCarry(lhs, operand, 0u);

        bankedReg(rd) = sum.value;
        setArithmeticFlags(sum.value, sum.carry, sum.overflow);
        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 3: move, compare, add, or subtract an 8-bit immediate.
    if ((instr & 0xE000u) == 0x2000u) {
        const std::uint32_t op = (instr >> 11) & 3u;
        const std::uint8_t rd = static_cast<std::uint8_t>((instr >> 8) & 7u);
        const std::uint32_t imm8 = instr & 0xFFu;

        switch (op) {
        case 0u:  // MOV
            bankedReg(rd) = imm8;
            setLogicFlags(imm8, (cpsr_ & kCpsrC) != 0u);
            break;
        case 1u: {  // CMP
            const detail::AddResult difference =
                detail::addWithCarry(readReg(rd), ~imm8, 1u);
            setArithmeticFlags(difference.value, difference.carry, difference.overflow);
            break;
        }
        case 2u: {  // ADD
            const detail::AddResult sum = detail::addWithCarry(readReg(rd), imm8, 0u);
            bankedReg(rd) = sum.value;
            setArithmeticFlags(sum.value, sum.carry, sum.overflow);
            break;
        }
        default: {  // SUB
            const detail::AddResult difference =
                detail::addWithCarry(readReg(rd), ~imm8, 1u);
            bankedReg(rd) = difference.value;
            setArithmeticFlags(difference.value, difference.carry, difference.overflow);
            break;
        }
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 4: ALU operations on low registers. All set condition codes.
    if ((instr & 0xFC00u) == 0x4000u) {
        const std::uint32_t op = (instr >> 6) & 0x0Fu;
        const std::uint8_t rs = static_cast<std::uint8_t>((instr >> 3) & 7u);
        const std::uint8_t rd = static_cast<std::uint8_t>(instr & 7u);

        if (op == 13u) {  // MUL is deferred.
            return StepResult::Unimplemented;
        }

        const std::uint32_t rdValue = readReg(rd);
        const std::uint32_t rsValue = readReg(rs);
        const bool carryIn = (cpsr_ & kCpsrC) != 0u;

        std::uint32_t result = 0u;
        bool writeResult = true;
        bool logical = false;
        bool carry = carryIn;
        bool overflow = false;
        detail::AddResult arithmetic{};
        detail::ShiftResult shifted{};

        switch (op) {
        case 0u:  // AND
            result = rdValue & rsValue;
            logical = true;
            break;
        case 1u:  // EOR
            result = rdValue ^ rsValue;
            logical = true;
            break;
        case 2u:  // LSL
            shifted = detail::shiftRegister(rdValue, 0u, rsValue & 0xFFu, carryIn);
            result = shifted.value;
            carry = shifted.carry;
            logical = true;
            break;
        case 3u:  // LSR
            shifted = detail::shiftRegister(rdValue, 1u, rsValue & 0xFFu, carryIn);
            result = shifted.value;
            carry = shifted.carry;
            logical = true;
            break;
        case 4u:  // ASR
            shifted = detail::shiftRegister(rdValue, 2u, rsValue & 0xFFu, carryIn);
            result = shifted.value;
            carry = shifted.carry;
            logical = true;
            break;
        case 5u:  // ADC
            arithmetic = detail::addWithCarry(rdValue, rsValue, carryIn ? 1u : 0u);
            result = arithmetic.value;
            carry = arithmetic.carry;
            overflow = arithmetic.overflow;
            break;
        case 6u:  // SBC
            arithmetic =
                detail::addWithCarry(rdValue, ~rsValue, carryIn ? 1u : 0u);
            result = arithmetic.value;
            carry = arithmetic.carry;
            overflow = arithmetic.overflow;
            break;
        case 7u:  // ROR
            shifted = detail::shiftRegister(rdValue, 3u, rsValue & 0xFFu, carryIn);
            result = shifted.value;
            carry = shifted.carry;
            logical = true;
            break;
        case 8u:  // TST
            result = rdValue & rsValue;
            logical = true;
            writeResult = false;
            break;
        case 9u:  // NEG
            arithmetic = detail::addWithCarry(0u, ~rsValue, 1u);
            result = arithmetic.value;
            carry = arithmetic.carry;
            overflow = arithmetic.overflow;
            break;
        case 10u:  // CMP
            arithmetic = detail::addWithCarry(rdValue, ~rsValue, 1u);
            result = arithmetic.value;
            carry = arithmetic.carry;
            overflow = arithmetic.overflow;
            writeResult = false;
            break;
        case 11u:  // CMN
            arithmetic = detail::addWithCarry(rdValue, rsValue, 0u);
            result = arithmetic.value;
            carry = arithmetic.carry;
            overflow = arithmetic.overflow;
            writeResult = false;
            break;
        case 12u:  // ORR
            result = rdValue | rsValue;
            logical = true;
            break;
        case 14u:  // BIC
            result = rdValue & ~rsValue;
            logical = true;
            break;
        case 15u:  // MVN
            result = ~rsValue;
            logical = true;
            break;
        default:
            return StepResult::Unimplemented;
        }

        if (writeResult) {
            bankedReg(rd) = result;
        }
        if (logical) {
            setLogicFlags(result, carry);
        } else {
            setArithmeticFlags(result, carry, overflow);
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 5: high-register operations and BX/BLX.
    if ((instr & 0xFC00u) == 0x4400u) {
        const std::uint32_t op = (instr >> 8) & 3u;
        const std::uint32_t h1 = (instr >> 7) & 1u;
        const std::uint32_t h2 = (instr >> 6) & 1u;
        const std::uint8_t rs =
            static_cast<std::uint8_t>(((instr >> 3) & 7u) | (h2 << 3));
        const std::uint8_t rd =
            static_cast<std::uint8_t>((instr & 7u) | (h1 << 3));

        if (op == 3u) {
            if ((instr & 7u) != 0u) {  // The low three bits are SBZ.
                return StepResult::Unimplemented;
            }

            if (h1 == 0u) {  // BX Rm
                const std::uint32_t target = readReg(rs);
                if ((target & 1u) != 0u) {
                    cpsr_ |= kCpsrT;
                } else {
                    cpsr_ &= ~kCpsrT;
                }
                branchTo(target & ~1u);
                return StepResult::Ok;
            }

            // H1 == 1: BLX Rm, added in T variants of ARMv5. A non-zero
            // source encoding (PC) is UNPREDICTABLE and left unimplemented.
            if (model_ != CpuModel::Arm946eS || rs == 15u) {
                return StepResult::Unimplemented;
            }

            const std::uint32_t target = readReg(rs);
            bankedReg(14u) = (pc_ + 2u) | 1u;
            if ((target & 1u) != 0u) {
                cpsr_ |= kCpsrT;
            } else {
                cpsr_ &= ~kCpsrT;
            }
            branchTo(target & ~1u);
            return StepResult::Ok;
        }

        if (h1 == 0u && h2 == 0u) {
            return StepResult::Unimplemented;
        }

        const std::uint32_t left = readReg(rd);
        const std::uint32_t right = readReg(rs);

        if (op == 1u) {  // CMP (sets flags, never writes a register)
            const detail::AddResult difference =
                detail::addWithCarry(left, ~right, 1u);
            setArithmeticFlags(difference.value, difference.carry, difference.overflow);
        } else {
            // ADD and MOV do not update flags. A write to R15 branches
            // directly instead of falling through to the sequential PC bump.
            const std::uint32_t value = op == 0u ? (left + right) : right;
            if (rd == 15u) {
                branchTo(value);
                return StepResult::Ok;
            }
            bankedReg(rd) = value;
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 6: PC-relative load. The base is (PC + 4) with bit 1 forced to
    // zero; bits 1:0 of the instruction address are already zero in Thumb.
    if ((instr & 0xF800u) == 0x4800u) {
        const std::uint8_t rd = static_cast<std::uint8_t>((instr >> 8) & 7u);
        const std::uint32_t word8 = instr & 0xFFu;
        const std::uint32_t address = (readReg(15u) & ~3u) + (word8 << 2);

        std::uint32_t value = 0u;
        if (!bus.read32(model_, address, value)) {
            return StepResult::DataFault;
        }
        bankedReg(rd) = value;
        pc_ += 2u;
        return StepResult::Ok;
    }

    // Formats 7 and 8: register-offset load/store. The whole 0101 space
    // (0x5000-0x5FFF) belongs to these two formats: bit 11 is L/H, bit 10 is
    // B/S, and bit 9 selects format 7 (0) or format 8 (1).
    if ((instr & 0xF000u) == 0x5000u) {
        const std::uint8_t rd = static_cast<std::uint8_t>(instr & 7u);
        const std::uint8_t rb = static_cast<std::uint8_t>((instr >> 3) & 7u);
        const std::uint8_t ro = static_cast<std::uint8_t>((instr >> 6) & 7u);
        const std::uint32_t address = readReg(rb) + readReg(ro);

        if (((instr >> 9) & 1u) == 0u) {
            // Format 7: STR, STRB, LDR, LDRB (L = bit 11, B = bit 10).
            const bool isLoad = ((instr >> 11) & 1u) != 0u;
            const bool isByte = ((instr >> 10) & 1u) != 0u;

            if (isByte) {
                if (isLoad) {
                    std::uint8_t value = 0u;
                    if (!bus.read8(model_, address, value)) {
                        return StepResult::DataFault;
                    }
                    bankedReg(rd) = value;
                } else if (!bus.write8(
                               model_, address,
                               static_cast<std::uint8_t>(readReg(rd) & 0xFFu))) {
                    return StepResult::DataFault;
                }
            } else {
                // Unaligned Thumb word accesses are UNPREDICTABLE before ARMv6.
                if ((address & 3u) != 0u) {
                    return StepResult::Unimplemented;
                }
                if (isLoad) {
                    std::uint32_t value = 0u;
                    if (!bus.read32(model_, address, value)) {
                        return StepResult::DataFault;
                    }
                    bankedReg(rd) = value;
                } else if (!bus.write32(model_, address, readReg(rd))) {
                    return StepResult::DataFault;
                }
            }

            pc_ += 2u;
            return StepResult::Ok;
        }

        // Format 8: STRH, LDRH, LDRSB, LDRSH (H = bit 11, S = bit 10).
        const bool half = ((instr >> 11) & 1u) != 0u;
        const bool sign = ((instr >> 10) & 1u) != 0u;
        if (!half && !sign) {  // STRH
            if ((address & 1u) != 0u) {
                return StepResult::Unimplemented;
            }
            if (!bus.write16(model_, address,
                             static_cast<std::uint16_t>(readReg(rd) & 0xFFFFu))) {
                return StepResult::DataFault;
            }
        } else if (half && !sign) {  // LDRH
            if ((address & 1u) != 0u) {
                return StepResult::Unimplemented;
            }
            std::uint16_t value = 0u;
            if (!bus.read16(model_, address, value)) {
                return StepResult::DataFault;
            }
            bankedReg(rd) = value;
        } else if (!half && sign) {  // LDRSB
            std::uint8_t value = 0u;
            if (!bus.read8(model_, address, value)) {
                return StepResult::DataFault;
            }
            bankedReg(rd) = detail::signExtend(value, 8u);
        } else {  // LDRSH
            if ((address & 1u) != 0u) {
                return StepResult::Unimplemented;
            }
            std::uint16_t value = 0u;
            if (!bus.read16(model_, address, value)) {
                return StepResult::DataFault;
            }
            bankedReg(rd) = detail::signExtend(value, 16u);
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 9: immediate-offset word or byte load/store.
    if ((instr & 0xE000u) == 0x6000u) {
        const bool isByte = ((instr >> 12) & 1u) != 0u;
        const bool isLoad = ((instr >> 11) & 1u) != 0u;
        const std::uint32_t imm5 = (instr >> 6) & 0x1Fu;
        const std::uint8_t rb = static_cast<std::uint8_t>((instr >> 3) & 7u);
        const std::uint8_t rd = static_cast<std::uint8_t>(instr & 7u);
        const std::uint32_t address =
            readReg(rb) + (isByte ? imm5 : (imm5 << 2));

        if (isByte) {
            if (isLoad) {
                std::uint8_t value = 0u;
                if (!bus.read8(model_, address, value)) {
                    return StepResult::DataFault;
                }
                bankedReg(rd) = value;
            } else if (!bus.write8(
                           model_, address,
                           static_cast<std::uint8_t>(readReg(rd) & 0xFFu))) {
                return StepResult::DataFault;
            }
        } else {
            if ((address & 3u) != 0u) {
                return StepResult::Unimplemented;
            }
            if (isLoad) {
                std::uint32_t value = 0u;
                if (!bus.read32(model_, address, value)) {
                    return StepResult::DataFault;
                }
                bankedReg(rd) = value;
            } else if (!bus.write32(model_, address, readReg(rd))) {
                return StepResult::DataFault;
            }
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 10: immediate-offset halfword load/store.
    if ((instr & 0xF000u) == 0x8000u) {
        const bool isLoad = ((instr >> 11) & 1u) != 0u;
        const std::uint32_t imm5 = (instr >> 6) & 0x1Fu;
        const std::uint8_t rb = static_cast<std::uint8_t>((instr >> 3) & 7u);
        const std::uint8_t rd = static_cast<std::uint8_t>(instr & 7u);
        const std::uint32_t address = readReg(rb) + (imm5 << 1);

        if ((address & 1u) != 0u) {
            return StepResult::Unimplemented;
        }
        if (isLoad) {
            std::uint16_t value = 0u;
            if (!bus.read16(model_, address, value)) {
                return StepResult::DataFault;
            }
            bankedReg(rd) = value;
        } else if (!bus.write16(model_, address,
                                static_cast<std::uint16_t>(readReg(rd) & 0xFFFFu))) {
            return StepResult::DataFault;
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 11: SP-relative word load/store. The base is the SP of the
    // current mode and is never modified.
    if ((instr & 0xF000u) == 0x9000u) {
        const bool isLoad = ((instr >> 11) & 1u) != 0u;
        const std::uint8_t rd = static_cast<std::uint8_t>((instr >> 8) & 7u);
        const std::uint32_t address = readReg(13u) + ((instr & 0xFFu) << 2);

        if ((address & 3u) != 0u) {
            return StepResult::Unimplemented;
        }
        if (isLoad) {
            std::uint32_t value = 0u;
            if (!bus.read32(model_, address, value)) {
                return StepResult::DataFault;
            }
            bankedReg(rd) = value;
        } else if (!bus.write32(model_, address, readReg(rd))) {
            return StepResult::DataFault;
        }

        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 12: load address (PC- or SP-relative).
    if ((instr & 0xF000u) == 0xA000u) {
        const bool useSp = ((instr >> 11) & 1u) != 0u;
        const std::uint8_t rd = static_cast<std::uint8_t>((instr >> 8) & 7u);
        const std::uint32_t word8 = instr & 0xFFu;

        const std::uint32_t base =
            useSp ? readReg(13u) : (readReg(15u) & ~3u);
        bankedReg(rd) = base + (word8 << 2);
        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 13: add/subtract immediate offset from the stack pointer.
    if ((instr & 0xFF00u) == 0xB000u) {
        const bool subtract = ((instr >> 7) & 1u) != 0u;
        const std::uint32_t offset = (instr & 0x7Fu) << 2;
        const std::uint32_t sp = readReg(13u);
        bankedReg(13u) = subtract ? (sp - offset) : (sp + offset);
        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 16: conditional branch.
    if ((instr & 0xF000u) == 0xD000u) {
        const std::uint32_t condition = (instr >> 8) & 0x0Fu;
        if (condition >= 0xEu) {
            // 1110 is the permanently undefined instruction; 1111 is SWI.
            return StepResult::Unimplemented;
        }

        if (detail::conditionPassed(condition, cpsr_)) {
            const std::uint32_t offset =
                detail::signExtend(instr & 0xFFu, 8u) << 1;
            branchTo(pc_ + 4u + offset);
        } else {
            pc_ += 2u;
        }
        return StepResult::Ok;
    }

    // Format 18: unconditional branch.
    if ((instr & 0xF800u) == 0xE000u) {
        const std::uint32_t offset =
            detail::signExtend(instr & 0x7FFu, 11u) << 1;
        branchTo(pc_ + 4u + offset);
        return StepResult::Ok;
    }

    // Format 19, H == 10: first half of BL/BLX. It only forms the upper LR.
    if ((instr & 0xF800u) == 0xF000u) {
        const std::uint32_t offset =
            detail::signExtend(instr & 0x7FFu, 11u) << 12;
        bankedReg(14u) = pc_ + 4u + offset;
        pc_ += 2u;
        return StepResult::Ok;
    }

    // Format 19, H == 11: second half of BL (Thumb-to-Thumb call).
    if ((instr & 0xF800u) == 0xF800u) {
        const std::uint32_t target =
            readReg(14u) + ((instr & 0x7FFu) << 1);
        bankedReg(14u) = (pc_ + 2u) | 1u;
        branchTo(target);
        return StepResult::Ok;
    }

    // Format 19, H == 01: second half of BLX (Thumb-to-ARM call).
    if ((instr & 0xF800u) == 0xE800u) {
        if (model_ != CpuModel::Arm946eS || (instr & 1u) != 0u) {
            return StepResult::Unimplemented;
        }

        const std::uint32_t target =
            (readReg(14u) + ((instr & 0x7FFu) << 1)) & ~3u;
        bankedReg(14u) = (pc_ + 2u) | 1u;
        cpsr_ &= ~kCpsrT;
        branchTo(target);
        return StepResult::Ok;
    }

    // Push/pop, LDM/STM, SWI, MUL, and other formats are deliberately left
    // for later milestones.
    return StepResult::Unimplemented;
}

}  // namespace duet::cpu
