#include "duet/cpu/cpu.h"

#include "arm9.h"
#include "internal.h"

namespace duet::cpu {

StepResult Cpu::executeArm(Bus& bus, std::uint32_t instruction) {
    const std::uint32_t condition = instruction >> 28;

    if (condition == 0xFu) {
        // BLX (immediate) is the only unconditional ARM instruction in this
        // milestone. Its top seven bits are 1111101; bit 24 is the H bit.
        if ((instruction & 0xFE000000u) == 0xFA000000u) {
            if (model_ != CpuModel::Arm946eS) {
                // BLX (immediate) is UNDEFINED on the ARM7TDMI.
                return raiseUndefinedInstruction();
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

    // Permanently undefined (UDF): bits 27:20 == 0111 1111 and bits 7:4 ==
    // 1111. It shares the register-offset single data transfer space, so it
    // must be recognised before that decoder runs.
    if ((instruction & 0x0FF000F0u) == 0x07F000F0u) {
        return raiseUndefinedInstruction();
    }

    const std::uint32_t group = (instruction >> 25) & 7u;

    if (group == 2u || group == 3u) {  // Single data transfer (immediate/register offset)
        return executeArmSingleDataTransfer(bus, instruction);
    }

    if (group == 4u) {  // Block data transfer (LDM/STM)
        return executeArmBlockTransfer(bus, instruction);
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

    if (group == 7u) {  // Coprocessor and SWI space.
        if (((instruction >> 24) & 1u) != 0u) {
            // SWI: the 24-bit comment field is ignored by the processor.
            takeException(ExceptionKind::SoftwareInterrupt, pc_ + 4u);
            return StepResult::Ok;
        }
        return executeArmCoprocessor(bus, instruction);
    }

    if (group == 6u) {
        // LDC/STC (coprocessor load/store) and MCRR/MRRC space. No
        // coprocessor other than CP15 exists and CP15 has no load/store, so
        // every encoding here is UNDEFINED on both CPU models.
        return raiseUndefinedInstruction();
    }

    if (group < 2u) {  // Data processing, multiply, PSR transfer, control extension.
        if (group == 0u) {
            // MRS and MSR (register) overlap the opcode 8-11 register
            // encodings with S == 0 that are otherwise unallocated. They are
            // matched before the generic data-processing decode.
            if ((instruction & 0x0FBF0FFFu) == 0x010F0000u ||  // MRS
                (instruction & 0x0FB0FFF0u) == 0x0120F000u) {  // MSR register
                return executeArmPsrTransfer(instruction);
            }

            // Bits 7 and 4 set mark the multiply, swap, and extra load/store
            // space. Bits 6:5 == 00 selects the multiply and swap space; the
            // halfword and signed transfers always have a non-zero op field.
            // Immediate data-processing operands are excluded by group == 0.
            if ((instruction & 0x00000090u) == 0x00000090u) {
                const std::uint32_t extraOp = (instruction >> 5) & 3u;
                if (extraOp != 0u) {
                    return executeArmHalfwordTransfer(bus, instruction);
                }
                // SWP/SWPB: bits 27:23 == 00010 with B in bit 22 and
                // bits 11:4 == 00001001. Both CPU models implement it.
                if ((instruction & 0x0FB00FF0u) == 0x01000090u) {
                    return executeArmSwap(bus, instruction);
                }
                // MUL, MLA, and the long multiplies have bits 27:24 == 0000.
                if ((instruction & 0x0F000000u) == 0x00000000u) {
                    return executeArmMultiply(instruction);
                }
                return StepResult::Unimplemented;
            }
        }

        // MSR (immediate) is the only PSR transfer in the group 1 space and
        // overlaps the unallocated TEQ/CMN immediate forms with S == 0.
        if (group == 1u && (instruction & 0x0FB0F000u) == 0x0320F000u) {
            return executeArmPsrTransfer(instruction);
        }

        if (group == 0u && (instruction & 0x0F900000u) == 0x01000000u) {
            // Control extension space: opcode bits 27:23 == 00010 with S == 0.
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
                    // BLX (register) is UNDEFINED on the ARM7TDMI.
                    return raiseUndefinedInstruction();
                }
                if (rm == 15u) {
                    // BLX with Rm = R15 is UNPREDICTABLE on ARM946E-S.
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
                    // CLZ is UNDEFINED on the ARM7TDMI.
                    return raiseUndefinedInstruction();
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

            // BKPT, DSP instructions, and other unallocated control-space
            // encodings. None exist on the ARM7TDMI, where they are
            // UNDEFINED; the ARM946E-S recognises the space as valid-but-
            // unimplemented instructions and refuses them.
            if (model_ != CpuModel::Arm946eS) {
                return raiseUndefinedInstruction();
            }
            return StepResult::Unimplemented;
        }

        return executeArmDataProcessing(instruction);
    }

    return StepResult::Unimplemented;
}

StepResult Cpu::executeArmCoprocessor(Bus& bus, std::uint32_t instruction) {
    // Coprocessor space after a passed condition with cond != 0xF. Only the
    // ARM946E-S has a coprocessor (CP15); every other encoding here traps as
    // Undefined Instruction on both models.
    //
    //   bits 27:24 == 1110 and bit 4 == 1   MRC/MCR space
    //   anything else (CDP, LDC, STC, ...) undefined
    if ((instruction & 0x0F000000u) != 0x0E000000u || (instruction & 0x10u) == 0u) {
        return raiseUndefinedInstruction();
    }
    if (((instruction >> 8) & 0xFu) != 15u) {
        return raiseUndefinedInstruction();  // No coprocessor other than CP15 exists.
    }
    if ((instruction >> 28) != 0xEu) {
        // CP15 accessible only with the always (0b1110) condition; other
        // conditions are refused before any state changes.
        return StepResult::Unimplemented;
    }
    if (model_ != CpuModel::Arm946eS) {
        return raiseUndefinedInstruction();  // The ARM7TDMI has no CP15.
    }
    if (mode_ == ProcessorMode::User) {
        // CP15 is privileged-only: a User-mode access is UNDEFINED. This is
        // checked before the rd == 15 UNPREDICTABLE refusal so that every
        // User-mode CP15 access traps the same way.
        return raiseUndefinedInstruction();
    }

    const bool readFromCoprocessor = ((instruction >> 20) & 1u) != 0u;
    const std::uint32_t opcode1 = (instruction >> 21) & 7u;
    const std::uint32_t crn = (instruction >> 16) & 0xFu;
    const std::uint8_t rd = static_cast<std::uint8_t>((instruction >> 12) & 0xFu);
    const std::uint32_t opcode2 = (instruction >> 5) & 7u;
    const std::uint32_t crm = instruction & 0xFu;
    const bool privileged = true;

    if (rd == 15u) {
        // Using the PC as the CP15 transfer register is UNPREDICTABLE.
        return StepResult::Unimplemented;
    }

    if (readFromCoprocessor) {
        std::uint32_t value = 0u;
        const Arm9System::Cp15Result result =
            arm9_->cp15Read(crn, crm, opcode1, opcode2, privileged, value);
        if (result == Arm9System::Cp15Result::UndefinedInstruction) {
            return raiseUndefinedInstruction();
        }
        if (result == Arm9System::Cp15Result::Unimplemented) {
            return StepResult::Unimplemented;
        }
        bankedReg(rd) = value;
        pc_ += 4u;
        return StepResult::Ok;
    }

    // MCR: cache maintenance operations reach the caller's bus directly, not
    // the TCM/cache adapter.
    const std::uint32_t value = readReg(rd);
    const Arm9System::Cp15Result result =
        arm9_->cp15Write(crn, crm, opcode1, opcode2, privileged, value, outerBus(bus));
    if (result == Arm9System::Cp15Result::UndefinedInstruction) {
        return raiseUndefinedInstruction();
    }
    if (result == Arm9System::Cp15Result::Unimplemented) {
        return StepResult::Unimplemented;
    }
    pc_ += 4u;
    return StepResult::Ok;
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
            return raiseDataAbort();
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
            return raiseDataAbort();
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
        return raiseDataAbort();
    }
    value = detail::rotateRight(value, (address & 3u) * 8u);

    if (rd == 15u) {
        if (model_ == CpuModel::Arm946eS) {
            if (arm9_->disableLoadTbit()) {
                // c1 bit 15: loading the PC does not switch the instruction
                // set. The current state (ARM here) is kept and the loaded
                // value is simply aligned to it.
                if (writeBack) {
                    bankedReg(rn) = index;
                }
                branchTo(value);
                return StepResult::Ok;
            }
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
    // I bit (22): 1 = split 8-bit immediate, 0 = register offset.
    const bool registerOffset = ((instruction >> 22) & 1u) == 0u;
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
                return raiseDataAbort();
            }
            value = isSigned ? detail::signExtend(half, 16u)
                             : static_cast<std::uint32_t>(half);
        } else {
            std::uint8_t byte = 0u;
            if (!bus.read8(model_, address, byte)) {
                return raiseDataAbort();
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
        return raiseDataAbort();
    }
    if (writeBack) {
        bankedReg(rn) = index;
    }
    pc_ += 4u;
    return StepResult::Ok;
}

StepResult Cpu::executeArmSwap(Bus& bus, std::uint32_t instruction) {
    const bool isByte = ((instruction >> 22) & 1u) != 0u;
    const std::uint8_t rn =
        static_cast<std::uint8_t>((instruction >> 16) & 0x0Fu);
    const std::uint8_t rd =
        static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);
    const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);

    // PC operands are UNPREDICTABLE for SWP/SWPB.
    if (rn == 15u || rd == 15u || rm == 15u) {
        return StepResult::Unimplemented;
    }

    const std::uint32_t address = readReg(rn);
    const std::uint32_t source = readReg(rm);

    if (isByte) {
        std::uint8_t oldValue = 0u;
        if (!bus.read8(model_, address, oldValue)) {
            return raiseDataAbort();
        }
        if (!bus.write8(model_, address,
                        static_cast<std::uint8_t>(source & 0xFFu))) {
            return raiseDataAbort();
        }
        bankedReg(rd) = oldValue;
    } else {
        const std::uint32_t aligned = address & ~3u;
        std::uint32_t oldValue = 0u;
        if (!bus.read32(model_, aligned, oldValue)) {
            return raiseDataAbort();
        }
        oldValue = detail::rotateRight(oldValue, (address & 3u) * 8u);
        if (!bus.write32(model_, aligned, source)) {
            return raiseDataAbort();
        }
        bankedReg(rd) = oldValue;
    }
    pc_ += 4u;
    return StepResult::Ok;
}

StepResult Cpu::executeArmMultiply(std::uint32_t instruction) {
    const bool longForm = ((instruction >> 23) & 1u) != 0u;
    const bool bit22 = ((instruction >> 22) & 1u) != 0u;
    const bool accumulate = ((instruction >> 21) & 1u) != 0u;
    const bool setFlags = ((instruction >> 20) & 1u) != 0u;
    const std::uint8_t rdHi = static_cast<std::uint8_t>((instruction >> 16) & 0x0Fu);
    const std::uint8_t rdLo = static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);
    const std::uint8_t rs = static_cast<std::uint8_t>((instruction >> 8) & 0x0Fu);
    const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);

    if (!longForm) {
        // Bits 27:23 == 00000. Bit 22 set belongs to the swap / extra
        // load-store space; the MUL and MLA forms always have it clear.
        if (bit22) {
            return StepResult::Unimplemented;
        }

        // Rd = bits 19:16, Rn = bits 15:12 (SBZ for MUL), Rs = bits 11:8.
        if (!accumulate && rdLo != 0u) {
            return StepResult::Unimplemented;  // MUL bits 15:12 must be zero.
        }
        const std::uint8_t rd = rdHi;
        const std::uint8_t rn = rdLo;
        if (rd == 15u || rm == 15u || rs == 15u || (accumulate && rn == 15u)) {
            return StepResult::Unimplemented;
        }
        if (model_ == CpuModel::Arm7Tdmi && rd == rm) {
            // ARM7TDMI operand restriction: Rd must differ from Rm.
            return StepResult::Unimplemented;
        }

        // Read every operand before writing Rd so that ARM946E-S
        // multiplications with overlapping registers use the old values.
        const std::uint32_t rmValue = readReg(rm);
        const std::uint32_t rsValue = readReg(rs);
        const std::uint32_t rnValue = accumulate ? readReg(rn) : 0u;
        const std::uint32_t result = rmValue * rsValue + rnValue;
        if (setFlags) {
            setNzFlags((result & 0x80000000u) != 0u, result == 0u);
        }
        bankedReg(rd) = result;
        pc_ += 4u;
        return StepResult::Ok;
    }

    // Long multiply: U = bit 22 selects signed vs unsigned, A = bit 21,
    // S = bit 20, RdHi = 19:16, RdLo = 15:12, Rs = 11:8, Rm = 3:0.
    if (rdHi == 15u || rdLo == 15u || rs == 15u || rm == 15u) {
        return StepResult::Unimplemented;
    }
    if (rdHi == rdLo) {
        return StepResult::Unimplemented;
    }
    if (model_ == CpuModel::Arm7Tdmi && (rdHi == rm || rdLo == rm)) {
        // ARM7TDMI operand restriction: RdHi and RdLo must differ from Rm.
        return StepResult::Unimplemented;
    }

    const std::uint32_t rmValue = readReg(rm);
    const std::uint32_t rsValue = readReg(rs);
    std::uint64_t product = 0u;
    if (bit22) {  // SMULL / SMLAL
        const auto lhs = static_cast<std::int64_t>(static_cast<std::int32_t>(rmValue));
        const auto rhs = static_cast<std::int64_t>(static_cast<std::int32_t>(rsValue));
        product = static_cast<std::uint64_t>(lhs * rhs);
    } else {  // UMULL / UMLAL
        product = static_cast<std::uint64_t>(rmValue) * static_cast<std::uint64_t>(rsValue);
    }
    if (accumulate) {
        const std::uint64_t addend = (static_cast<std::uint64_t>(readReg(rdHi)) << 32) |
                                      static_cast<std::uint64_t>(readReg(rdLo));
        product += addend;
    }
    if (setFlags) {
        // N is bit 63 of the 64-bit result; Z tests all 64 bits.
        setNzFlags((product & 0x8000000000000000ull) != 0u, product == 0u);
    }
    bankedReg(rdLo) = static_cast<std::uint32_t>(product & 0xFFFFFFFFu);
    bankedReg(rdHi) = static_cast<std::uint32_t>(product >> 32);
    pc_ += 4u;
    return StepResult::Ok;
}

StepResult Cpu::executeArmBlockTransfer(Bus& bus, std::uint32_t instruction) {
    const bool preIndex = ((instruction >> 24) & 1u) != 0u;     // P
    const bool add = ((instruction >> 23) & 1u) != 0u;          // U
    const bool psrTransfer = ((instruction >> 22) & 1u) != 0u;  // S
    const bool writeBack = ((instruction >> 21) & 1u) != 0u;    // W
    const bool isLoad = ((instruction >> 20) & 1u) != 0u;       // L
    const std::uint8_t rn = static_cast<std::uint8_t>((instruction >> 16) & 0x0Fu);
    const std::uint32_t list = instruction & 0xFFFFu;

    if (list == 0u || rn == 15u) {
        return StepResult::Unimplemented;
    }

    const bool privileged = mode_ != ProcessorMode::User && mode_ != ProcessorMode::System;
    const bool loadsPc = isLoad && (list & 0x8000u) != 0u;
    const bool baseInList = (list & (1u << rn)) != 0u;

    // S == 1 selects the user-bank forms (LDM(2), STM(2)) or the
    // exception-return form (LDM(3), which also loads the PC).
    const bool psrLoad = psrTransfer && isLoad && loadsPc;
    const bool userBankForm = psrTransfer && !psrLoad;

    if (psrTransfer) {
        if (!privileged) {
            return StepResult::Unimplemented;  // UNPREDICTABLE in User/System.
        }
        // The ARM ARM marks LDM(2)/STM(2) with W == 1 (write-back on a
        // user-bank transfer) UNPREDICTABLE, but ARM7TDMI hardware performs
        // the write-back on the current-mode base register and real games
        // rely on it: Pokemon HeartGold's ARM7 IRQ handler begins with
        // STMIB r0!, {r2-r14}^ to save the interrupted context. Duet accepts
        // the write-back form; the base is read from and written back to the
        // current mode's register while the transfer itself still uses the
        // User bank for R8-R14.
    }

    if (isLoad) {
        if (writeBack && baseInList) {
            return StepResult::Unimplemented;
        }
    } else if (writeBack && baseInList) {
        // STM(1) may write back a base that is in the list only when it is
        // the lowest-numbered register in the list; the original base is
        // stored in that case.
        const std::uint32_t lowerRegisters = (1u << rn) - 1u;
        if ((list & lowerRegisters) != 0u) {
            return StepResult::Unimplemented;
        }
    }

    std::uint32_t count = 0u;
    for (std::uint32_t bits = list; bits != 0u; bits >>= 1) {
        count += bits & 1u;
    }

    const std::uint32_t base = readReg(rn);
    const std::uint32_t alignedBase = base & ~3u;
    const std::uint32_t bytes = count * 4u;
    // Addresses use the aligned base, while write-back preserves the low
    // bits of the raw base (base +/- 4N).
    const std::uint32_t start = add ? (alignedBase + (preIndex ? 4u : 0u))
                                    : (alignedBase - bytes + (preIndex ? 0u : 4u));
    const std::uint32_t writeBackValue = add ? (base + bytes) : (base - bytes);

    if (isLoad) {
        // Stage every word before committing anything to the CPU, so any
        // read fault leaves registers, CPSR, and PC untouched.
        std::array<std::uint32_t, 16> loaded{};
        std::uint32_t address = start;
        for (std::uint8_t index = 0u; index < 16u; ++index) {
            if ((list & (1u << index)) != 0u) {
                if (!bus.read32(model_, address, loaded[index])) {
                    return raiseDataAbort();
                }
                address += 4u;
            }
        }

        // Validate the loaded PC before any state changes.
        if (loadsPc) {
            if (psrLoad) {
                const std::uint32_t savedCpsr = spsr();
                if ((savedCpsr & kCpsrT) == 0u && (loaded[15] & 2u) != 0u) {
                    // An ARM-state return needs a word-aligned target.
                    return StepResult::Unimplemented;
                }
            } else if (model_ == CpuModel::Arm946eS && !arm9_->disableLoadTbit() &&
                       (loaded[15] & 3u) == 2u) {
                // ARMv5T: bits[1:0] == 0b10 is not a valid interworking target.
                return StepResult::Unimplemented;
            }
        }

        if (writeBack) {
            bankedReg(rn) = writeBackValue;
        }
        for (std::uint8_t index = 0u; index < 15u; ++index) {
            if ((list & (1u << index)) != 0u) {
                if (userBankForm) {
                    writeUserReg(index, loaded[index]);
                } else {
                    bankedReg(index) = loaded[index];
                }
            }
        }

        if (!loadsPc) {
            pc_ += 4u;
            return StepResult::Ok;
        }

        if (psrLoad) {
            // LDM(3): the restored SPSR.T selects ARM or Thumb state, then
            // the loaded value is aligned for that state by branchTo().
            restoreCpsrFromSpsr();
            branchTo(loaded[15]);
            return StepResult::Ok;
        }

        if (model_ == CpuModel::Arm946eS) {
            if (arm9_->disableLoadTbit()) {
                // c1 bit 15: no instruction set switch; stay in ARM state.
                branchTo(loaded[15]);
                return StepResult::Ok;
            }
            // ARMv5T: bit 0 selects the instruction set and bits[1:0] == 0b10
            // was rejected above.
            if ((loaded[15] & 1u) != 0u) {
                cpsr_ |= kCpsrT;
                pc_ = loaded[15] & ~1u;
            } else {
                cpsr_ &= ~kCpsrT;
                pc_ = loaded[15] & ~3u;
            }
            return StepResult::Ok;
        }

        // ARM7TDMI: the loaded address is word-aligned and the instruction
        // set state is unchanged.
        pc_ = loaded[15] & ~3u;
        return StepResult::Ok;
    }

    // Store multiple. Values are captured before the first write so that a
    // write-back base that is also in the list stores the original value.
    std::array<std::uint32_t, 16> stored{};
    for (std::uint8_t index = 0u; index < 16u; ++index) {
        if ((list & (1u << index)) != 0u) {
            if (index == 15u) {
                stored[index] = pc_ + 12u;
            } else {
                stored[index] = userBankForm ? readUserReg(index) : readReg(index);
            }
        }
    }

    std::uint32_t address = start;
    for (std::uint8_t index = 0u; index < 16u; ++index) {
        if ((list & (1u << index)) != 0u) {
            if (!bus.write32(model_, address, stored[index])) {
                // Words stored before the fault remain in memory. Later
                // words are not attempted and CPU state (write-back and PC
                // included) is left unchanged.
                return raiseDataAbort();
            }
            address += 4u;
        }
    }

    if (writeBack) {
        bankedReg(rn) = writeBackValue;
    }
    pc_ += 4u;
    return StepResult::Ok;
}

StepResult Cpu::executeArmPsrTransfer(std::uint32_t instruction) {
    const bool useSpsr = ((instruction >> 22) & 1u) != 0u;

    if ((instruction & 0x0FBF0FFFu) == 0x010F0000u) {  // MRS
        const std::uint8_t rd = static_cast<std::uint8_t>((instruction >> 12) & 0x0Fu);
        if (rd == 15u) {
            return StepResult::Unimplemented;
        }
        if (useSpsr) {
            // In User and System modes MRS SPSR is UNPREDICTABLE on ARM
            // hardware, but the instruction completes rather than trapping.
            // Real games rely on that: Pokemon HeartGold's scheduler executes
            // MRS r2, SPSR in System mode while saving a thread context.
            // Read slot 0 (User/System) directly so the access succeeds; see
            // reset() for the seeded value.
            bankedReg(rd) = spsr_[static_cast<std::size_t>(modeSlot(mode_))];
        } else {
            bankedReg(rd) = cpsr_;
        }
        pc_ += 4u;
        return StepResult::Ok;
    }

    // MSR. The immediate form rotates an 8-bit constant right by an even
    // amount; the register form reads Rm before any field is updated.
    std::uint32_t operand = 0u;
    if (((instruction >> 25) & 1u) != 0u) {
        const std::uint32_t rotate = ((instruction >> 8) & 0xFu) * 2u;
        operand = detail::rotateRight(instruction & 0xFFu, rotate);
    } else {
        const std::uint8_t rm = static_cast<std::uint8_t>(instruction & 0x0Fu);
        if (rm == 15u) {
            return StepResult::Unimplemented;
        }
        operand = readReg(rm);
    }

    const std::uint32_t fieldMask = (instruction >> 16) & 0xFu;
    std::uint32_t byteMask = 0u;
    if ((fieldMask & 1u) != 0u) {
        byteMask |= 0x000000FFu;  // control
    }
    if ((fieldMask & 2u) != 0u) {
        byteMask |= 0x0000FF00u;  // extension (unallocated bits only)
    }
    if ((fieldMask & 4u) != 0u) {
        byteMask |= 0x00FF0000u;  // status (unallocated bits only)
    }
    if ((fieldMask & 8u) != 0u) {
        byteMask |= 0xFF000000u;  // flags
    }

    // Bit mask constants from the ARM ARM MSR pseudocode. ARM946E-S (v5TE)
    // additionally implements the Q flag, so bit 27 is writable and is not
    // treated as unallocated.
    const bool arm9 = model_ == CpuModel::Arm946eS;
    const std::uint32_t unallocMask = arm9 ? 0x07FFFF00u : 0x0FFFFF00u;
    const std::uint32_t userMask = arm9 ? 0xF8000000u : 0xF0000000u;
    constexpr std::uint32_t kPrivMask = 0x0000000Fu;
    constexpr std::uint32_t kStateMask = 0x00000020u;
    // The I and F interrupt-disable bits are privileged bits in the control
    // byte: privileged MSR writes to CPSR_c and SPSR_c write them, User-mode
    // CPSR writes ignore them. Writes that try to set T are refused above /
    // below, so the state mask is only ever applied to SPSR.
    constexpr std::uint32_t kInterruptMask = 0x000000C0u;

    // The unallocated-bit check applies to the whole operand, regardless of
    // which fields the instruction selects, and happens before any change.
    if ((operand & unallocMask) != 0u) {
        return StepResult::Unimplemented;
    }

    if (useSpsr) {
        // MSR SPSR is a plain saved-status write: hardware stores the selected
        // fields without trapping or rewriting an invalid mode field. This
        // also covers User/System hidden slot 0 (UNPREDICTABLE on hardware) and
        // real BIOS startup, which clears SPSR with MSR SPSR_fsxc, lr while
        // lr is zero. CPU and ARM7TDMI BIOS both execute that sequence, so
        // refusing invalid SPSR modes left the firmware-boot path stalled.
        const std::size_t index = static_cast<std::size_t>(modeSlot(mode_));
        const std::uint32_t mask =
            byteMask & (userMask | kPrivMask | kInterruptMask | kStateMask);
        const std::uint32_t oldSpsr = spsr_[index];
        spsr_[index] = ((oldSpsr & ~mask) | (operand & mask)) & cpsrMask();
        pc_ += 4u;
        return StepResult::Ok;
    }

    if (mode_ != ProcessorMode::User) {
        // Privileged CPSR write (System mode is privileged for this check).
        // Writing the T bit through MSR is UNPREDICTABLE.
        if ((operand & kStateMask) != 0u) {
            return StepResult::Unimplemented;
        }
        const std::uint32_t mask = byteMask & (userMask | kPrivMask | kInterruptMask);
        if ((mask & kPrivMask) != 0u) {
            const std::uint32_t newMode = (cpsr_ & 0x10u) | (operand & 0x0Fu);
            if (!isValidModeField(newMode)) {
                return StepResult::Unimplemented;
            }
        }
        setCpsr((cpsr_ & ~mask) | (operand & mask));
    } else {
        // User mode: only the condition code flags (and Q on ARM946E-S) are
        // writable; control and execution state bits are ignored.
        const std::uint32_t mask = byteMask & userMask;
        setCpsr((cpsr_ & ~mask) | (operand & mask));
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
