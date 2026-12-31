#include "duet/cpu/cpu.h"

#include "cp15_encoding.h"
#include "test_support.h"

namespace {

using namespace duet::cpu;
using duet::test::TestBus;

constexpr std::uint32_t fN = kCpsrN;
constexpr std::uint32_t fZ = kCpsrZ;
constexpr std::uint32_t fC = kCpsrC;
constexpr std::uint32_t fV = kCpsrV;
constexpr std::uint32_t fQ = kCpsrQ;

constexpr std::uint32_t allFlags = fN | fZ | fC | fV;
constexpr std::uint32_t kArmPc = 0x1000u;
constexpr std::uint32_t kThumbPc = 0x2000u;

void setArmState(Cpu& cpu, std::uint32_t pc) {
    cpu.setCpsr(cpu.cpsr() & ~kCpsrT);
    cpu.setPc(pc);
}

void setThumbState(Cpu& cpu, std::uint32_t pc) {
    cpu.setCpsr(cpu.cpsr() | kCpsrT);
    cpu.setPc(pc);
}

void setMode(Cpu& cpu, ProcessorMode mode) {
    cpu.setCpsr((cpu.cpsr() & ~kCpsrModeMask) | static_cast<std::uint32_t>(mode));
}

void setFlags(Cpu& cpu, bool n, bool z, bool c, bool v) {
    const std::uint32_t bits = (n ? fN : 0u) | (z ? fZ : 0u) | (c ? fC : 0u) | (v ? fV : 0u);
    cpu.setCpsr((cpu.cpsr() & ~allFlags) | bits);
}

bool flagN(const Cpu& cpu) {
    return (cpu.cpsr() & fN) != 0u;
}

bool flagZ(const Cpu& cpu) {
    return (cpu.cpsr() & fZ) != 0u;
}

bool flagC(const Cpu& cpu) {
    return (cpu.cpsr() & fC) != 0u;
}

bool flagV(const Cpu& cpu) {
    return (cpu.cpsr() & fV) != 0u;
}

// ---------------------------------------------------------------------------
// ARM instruction encoding helpers.
// ---------------------------------------------------------------------------

constexpr std::uint32_t armDpRaw(std::uint32_t cond, std::uint32_t opcode, bool setFlags,
                                 std::uint32_t rn, std::uint32_t rd, std::uint32_t operand2) {
    return (cond << 28) | (opcode << 21) | (setFlags ? (1u << 20) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) | operand2;
}

constexpr std::uint32_t armDpImm(std::uint32_t opcode, bool setFlags, std::uint32_t rd,
                                 std::uint32_t rn, std::uint32_t rotate, std::uint32_t imm8,
                                 std::uint32_t cond = 0xEu) {
    const std::uint32_t operand2 =
        (1u << 25) | ((rotate & 0xFu) << 8) | (imm8 & 0xFFu);
    return armDpRaw(cond, opcode, setFlags, rn, rd, operand2);
}

constexpr std::uint32_t armDpReg(std::uint32_t opcode, bool setFlags, std::uint32_t rd,
                                 std::uint32_t rn, std::uint32_t rm, std::uint32_t cond = 0xEu) {
    return armDpRaw(cond, opcode, setFlags, rn, rd, rm & 0xFu);
}

constexpr std::uint32_t armDpShiftImm(std::uint32_t opcode, bool setFlags, std::uint32_t rd,
                                      std::uint32_t rn, std::uint32_t rm, std::uint32_t shiftType,
                                      std::uint32_t imm5, std::uint32_t cond = 0xEu) {
    const std::uint32_t operand2 =
        ((imm5 & 0x1Fu) << 7) | ((shiftType & 3u) << 5) | (rm & 0xFu);
    return armDpRaw(cond, opcode, setFlags, rn, rd, operand2);
}

constexpr std::uint32_t armDpShiftReg(std::uint32_t opcode, bool setFlags, std::uint32_t rd,
                                      std::uint32_t rn, std::uint32_t rm, std::uint32_t shiftType,
                                      std::uint32_t rs, std::uint32_t cond = 0xEu) {
    const std::uint32_t operand2 =
        ((rs & 0xFu) << 8) | ((shiftType & 3u) << 5) | (1u << 4) | (rm & 0xFu);
    return armDpRaw(cond, opcode, setFlags, rn, rd, operand2);
}

constexpr std::uint32_t armBranch(std::uint32_t cond, bool link, std::uint32_t imm24) {
    return (cond << 28) | (5u << 25) | (link ? (1u << 24) : 0u) | (imm24 & 0xFFFFFFu);
}

constexpr std::uint32_t armBx(std::uint32_t cond, std::uint32_t rm) {
    return (cond << 28) | 0x012FFF10u | (rm & 0xFu);
}

constexpr std::uint32_t armBlxReg(std::uint32_t cond, std::uint32_t rm) {
    return (cond << 28) | 0x012FFF30u | (rm & 0xFu);
}

constexpr std::uint32_t armClz(std::uint32_t cond, std::uint32_t rd, std::uint32_t rm) {
    return (cond << 28) | 0x016F0F10u | ((rd & 0xFu) << 12) | (rm & 0xFu);
}

constexpr std::uint32_t armSwap(std::uint32_t cond, bool byte, std::uint32_t rd,
                                 std::uint32_t rm, std::uint32_t rn) {
    return (cond << 28) | 0x01000000u | (byte ? (1u << 22) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) |
           0x90u | (rm & 0xFu);
}

constexpr std::uint32_t armMul(std::uint32_t cond, bool accumulate, bool setFlags,
                               std::uint32_t rd, std::uint32_t rn, std::uint32_t rs,
                               std::uint32_t rm) {
    return (cond << 28) | (accumulate ? (1u << 21) : 0u) | (setFlags ? (1u << 20) : 0u) |
           ((rd & 0xFu) << 16) | ((rn & 0xFu) << 12) | ((rs & 0xFu) << 8) |
           (1u << 7) | (1u << 4) | (rm & 0xFu);
}

constexpr std::uint32_t armMulLong(std::uint32_t cond, bool isSigned, bool accumulate,
                                   bool setFlags, std::uint32_t rdHi, std::uint32_t rdLo,
                                   std::uint32_t rs, std::uint32_t rm) {
    return (cond << 28) | (1u << 23) | (isSigned ? (1u << 22) : 0u) |
           (accumulate ? (1u << 21) : 0u) | (setFlags ? (1u << 20) : 0u) |
           ((rdHi & 0xFu) << 16) | ((rdLo & 0xFu) << 12) | ((rs & 0xFu) << 8) |
           (1u << 7) | (1u << 4) | (rm & 0xFu);
}

constexpr std::uint32_t armMrs(std::uint32_t cond, bool useSpsr, std::uint32_t rd) {
    return (cond << 28) | 0x010F0000u | (useSpsr ? (1u << 22) : 0u) | ((rd & 0xFu) << 12);
}

// fieldMask: bit 0 = control (c), bit 1 = extension (x), bit 2 = status (s),
// bit 3 = flags (f).
constexpr std::uint32_t armMsrReg(std::uint32_t cond, bool useSpsr, std::uint32_t fieldMask,
                                  std::uint32_t rm) {
    return (cond << 28) | 0x0120F000u | (useSpsr ? (1u << 22) : 0u) |
           ((fieldMask & 0xFu) << 16) | (rm & 0xFu);
}

constexpr std::uint32_t armMsrImm(std::uint32_t cond, bool useSpsr, std::uint32_t fieldMask,
                                  std::uint32_t rotate, std::uint32_t imm8) {
    return (cond << 28) | 0x0320F000u | (useSpsr ? (1u << 22) : 0u) |
           ((fieldMask & 0xFu) << 16) | ((rotate & 0xFu) << 8) | (imm8 & 0xFFu);
}

constexpr std::uint32_t armSwi(std::uint32_t cond, std::uint32_t imm24) {
    return (cond << 28) | 0x0F000000u | (imm24 & 0xFFFFFFu);
}

constexpr std::uint32_t armBlxImm(bool h, std::uint32_t imm24) {
    return 0xFA000000u | (h ? (1u << 24) : 0u) | (imm24 & 0xFFFFFFu);
}

// ---------------------------------------------------------------------------
// Thumb instruction encoding helpers.
// ---------------------------------------------------------------------------

constexpr std::uint16_t thumbShiftImm(std::uint32_t op, std::uint32_t rd, std::uint32_t rs,
                                      std::uint32_t offset5) {
    return static_cast<std::uint16_t>((op << 11) | ((offset5 & 0x1Fu) << 6) |
                                      ((rs & 7u) << 3) | (rd & 7u));
}

constexpr std::uint16_t thumbAddSub(bool immediate, bool subtract, std::uint32_t operand3,
                                    std::uint32_t rs, std::uint32_t rd) {
    return static_cast<std::uint16_t>(0x1800u | (immediate ? (1u << 10) : 0u) |
                                      (subtract ? (1u << 9) : 0u) |
                                      ((operand3 & 7u) << 6) | ((rs & 7u) << 3) | (rd & 7u));
}

constexpr std::uint16_t thumbImmOp(std::uint32_t op, std::uint32_t rd, std::uint32_t imm8) {
    return static_cast<std::uint16_t>(0x2000u | ((op & 3u) << 11) |
                                      ((rd & 7u) << 8) | (imm8 & 0xFFu));
}

constexpr std::uint16_t thumbAlu(std::uint32_t op, std::uint32_t rd, std::uint32_t rs) {
    return static_cast<std::uint16_t>(0x4000u | ((op & 0xFu) << 6) |
                                      ((rs & 7u) << 3) | (rd & 7u));
}

constexpr std::uint16_t thumbHi(std::uint32_t op, bool h1, bool h2, std::uint32_t rsLow,
                                std::uint32_t rdLow) {
    return static_cast<std::uint16_t>(0x4400u | ((op & 3u) << 8) |
                                      (h1 ? (1u << 7) : 0u) | (h2 ? (1u << 6) : 0u) |
                                      ((rsLow & 7u) << 3) | (rdLow & 7u));
}

constexpr std::uint16_t thumbLoadAddress(bool useSp, std::uint32_t rd, std::uint32_t word8) {
    return static_cast<std::uint16_t>(0xA000u | (useSp ? (1u << 11) : 0u) |
                                      ((rd & 7u) << 8) | (word8 & 0xFFu));
}

constexpr std::uint16_t thumbSpAdjust(bool subtract, std::uint32_t word7) {
    return static_cast<std::uint16_t>(0xB000u | (subtract ? (1u << 7) : 0u) |
                                      (word7 & 0x7Fu));
}

constexpr std::uint16_t thumbSwi(std::uint32_t imm8) {
    return static_cast<std::uint16_t>(0xDF00u | (imm8 & 0xFFu));
}

constexpr std::uint16_t thumbCondBranch(std::uint32_t cond, std::uint32_t offset8) {
    return static_cast<std::uint16_t>(0xD000u | ((cond & 0xFu) << 8) |
                                      (offset8 & 0xFFu));
}

constexpr std::uint16_t thumbBranch(std::uint32_t offset11) {
    return static_cast<std::uint16_t>(0xE000u | (offset11 & 0x7FFu));
}

constexpr std::uint16_t thumbLongFirst(std::uint32_t offset11) {
    return static_cast<std::uint16_t>(0xF000u | (offset11 & 0x7FFu));
}

constexpr std::uint16_t thumbLongSecondBl(std::uint32_t offset11) {
    return static_cast<std::uint16_t>(0xF800u | (offset11 & 0x7FFu));
}

constexpr std::uint16_t thumbLongSecondBlx(std::uint32_t offset11) {
    return static_cast<std::uint16_t>(0xE800u | (offset11 & 0x7FFu));
}

constexpr std::uint16_t thumbBx(std::uint32_t rsLow, bool highSource) {
    return static_cast<std::uint16_t>(0x4700u | (highSource ? (1u << 6) : 0u) |
                                      ((rsLow & 7u) << 3));
}

constexpr std::uint16_t thumbBlxReg(std::uint32_t rsLow, bool highSource) {
    return static_cast<std::uint16_t>(0x4780u | (highSource ? (1u << 6) : 0u) |
                                      ((rsLow & 7u) << 3));
}

std::uint32_t modeBits(std::uint32_t mode) {
    return mode & kCpsrModeMask;
}

// ---------------------------------------------------------------------------
// State, modes, and banking.
// ---------------------------------------------------------------------------

void testResetState() {
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        // ARM7TDMI starts at address zero; ARM946E-S starts in its high-vector
        // boot region (VINITHI sets CP15 c1.V, so PC = 0xFFFF0000).
        const std::uint32_t resetPc =
            model == CpuModel::Arm946eS ? 0xFFFF0000u : 0x00000000u;
        Cpu cpu(model);
        DUET_CHECK(cpu.model() == model);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | static_cast<std::uint32_t>(ProcessorMode::Supervisor)));
        DUET_CHECK(cpu.pc() == resetPc);
        DUET_CHECK(cpu.spsr() == 0u);
        DUET_CHECK(cpu.reg(15u) == resetPc + 8u);
        DUET_CHECK(!cpu.irqLine());
        DUET_CHECK(!cpu.fiqLine());
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0u);
        }

        cpu.setCpsr(kCpsrN | kCpsrZ | fC | fV | kCpsrT | modeBits(0x12u));
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            cpu.setReg(i, 0x1000u + i);
        }
        cpu.setPc(0x1234u);
        cpu.setSpsr(0xFFFFFFFFu);
        cpu.setIrqLine(true);
        cpu.setFiqLine(true);
        DUET_CHECK(cpu.spsr() != 0u);

        cpu.reset();
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | static_cast<std::uint32_t>(ProcessorMode::Supervisor)));
        DUET_CHECK(cpu.pc() == resetPc);
        DUET_CHECK(cpu.spsr() == 0u);
        DUET_CHECK(!cpu.irqLine());
        DUET_CHECK(!cpu.fiqLine());
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0u);
        }
    }
}

void testCpsrModesAndSpsr() {
    const ProcessorMode modes[] = {
        ProcessorMode::User,       ProcessorMode::Fiq,    ProcessorMode::Irq,
        ProcessorMode::Supervisor, ProcessorMode::Abort,  ProcessorMode::Undefined,
        ProcessorMode::System,
    };

    Cpu arm7(CpuModel::Arm7Tdmi);
    Cpu arm9(CpuModel::Arm946eS);

    arm7.setCpsr(0xFFFFFFFFu);
    DUET_CHECK(arm7.cpsr() == 0xF00000FFu);
    DUET_CHECK(arm7.mode() == ProcessorMode::System);
    DUET_CHECK(arm7.isThumb());

    arm9.setCpsr(0xFFFFFFFFu);
    DUET_CHECK(arm9.cpsr() == 0xF80000FFu);
    DUET_CHECK(arm9.mode() == ProcessorMode::System);
    DUET_CHECK(arm9.isThumb());

    arm7.setCpsr(fQ | fN | static_cast<std::uint32_t>(ProcessorMode::Supervisor));
    DUET_CHECK(arm7.cpsr() == (fN | static_cast<std::uint32_t>(ProcessorMode::Supervisor)));
    DUET_CHECK(arm7.mode() == ProcessorMode::Supervisor);

    arm9.setCpsr(fQ | fV | static_cast<std::uint32_t>(ProcessorMode::Irq));
    DUET_CHECK(arm9.cpsr() == (fQ | fV | static_cast<std::uint32_t>(ProcessorMode::Irq)));

    // Invalid mode fields keep the previous mode but still accept valid bits.
    arm7.setCpsr(fN | fZ | 0x05u);
    DUET_CHECK(arm7.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(arm7.cpsr() == (fN | fZ | static_cast<std::uint32_t>(ProcessorMode::Supervisor)));

    arm7.setCpsr(static_cast<std::uint32_t>(ProcessorMode::User));
    arm7.setCpsr(fC | 0x00u);
    DUET_CHECK(arm7.mode() == ProcessorMode::User);
    DUET_CHECK(arm7.cpsr() == (fC | static_cast<std::uint32_t>(ProcessorMode::User)));

    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        for (const ProcessorMode mode : modes) {
            cpu.setCpsr(fN | kCpsrI | kCpsrF | kCpsrT | static_cast<std::uint32_t>(mode));
            DUET_CHECK(cpu.mode() == mode);
            DUET_CHECK(cpu.isThumb());
        }
    }

    const ProcessorMode exceptionModes[] = {
        ProcessorMode::Fiq, ProcessorMode::Irq, ProcessorMode::Supervisor,
        ProcessorMode::Abort, ProcessorMode::Undefined,
    };
    const std::uint32_t spsrValues[] = {
        fN | 0x1Fu, fZ | 0x1Fu, fC | 0x1Fu, fV | 0x1Fu, fQ | 0x1Fu,
    };

    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        const std::uint32_t mask = model == CpuModel::Arm946eS ? 0xF80000FFu : 0xF00000FFu;
        Cpu cpu(model);

        for (std::size_t i = 0u; i < 5u; ++i) {
            setMode(cpu, exceptionModes[i]);
            cpu.setSpsr(0xFFFFFFFFu);
            DUET_CHECK(cpu.spsr() == mask);

            const std::uint32_t value = (model == CpuModel::Arm946eS)
                                            ? spsrValues[i]
                                            : (spsrValues[i] & ~fQ);
            cpu.setSpsr(value);
            DUET_CHECK(cpu.spsr() == value);
        }

        for (std::size_t i = 0u; i < 5u; ++i) {
            setMode(cpu, exceptionModes[i]);
            const std::uint32_t value = (model == CpuModel::Arm946eS)
                                            ? spsrValues[i]
                                            : (spsrValues[i] & ~fQ);
            DUET_CHECK(cpu.spsr() == value);
        }

        setMode(cpu, ProcessorMode::Supervisor);
        cpu.setSpsr(fC);  // Invalid mode field: previous SPSR mode bits remain.
        DUET_CHECK(cpu.spsr() == (fC | 0x1Fu));

        for (const ProcessorMode mode : {ProcessorMode::User, ProcessorMode::System}) {
            setMode(cpu, mode);
            DUET_CHECK(cpu.spsr() == 0u);
            cpu.setSpsr(0xFFFFFFFFu);
            DUET_CHECK(cpu.spsr() == 0u);
        }
    }
}

void expectSharedHighRegisters(const Cpu& cpu) {
    for (std::uint8_t i = 8u; i < 13u; ++i) {
        DUET_CHECK(cpu.reg(i) == 0x200u + i);
    }
}

void testBankedRegisters() {
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);

        for (std::uint8_t i = 0u; i < 8u; ++i) {
            cpu.setReg(i, 0x100u + i);
        }
        for (std::uint8_t i = 8u; i < 13u; ++i) {
            cpu.setReg(i, 0x200u + i);
        }

        // User and System share R13/R14 and all other non-FIQ registers.
        setMode(cpu, ProcessorMode::User);
        for (std::uint8_t i = 0u; i < 8u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0x100u + i);
        }
        expectSharedHighRegisters(cpu);
        DUET_CHECK(cpu.reg(13u) == 0u);
        DUET_CHECK(cpu.reg(14u) == 0u);
        cpu.setReg(13u, 0x1010u);
        cpu.setReg(14u, 0x1014u);

        setMode(cpu, ProcessorMode::System);
        expectSharedHighRegisters(cpu);
        DUET_CHECK(cpu.reg(13u) == 0x1010u);
        DUET_CHECK(cpu.reg(14u) == 0x1014u);
        cpu.setReg(13u, 0x1F10u);
        cpu.setReg(14u, 0x1F14u);

        setMode(cpu, ProcessorMode::User);
        DUET_CHECK(cpu.reg(13u) == 0x1F10u);
        DUET_CHECK(cpu.reg(14u) == 0x1F14u);

        // FIQ has its own R8-R14; its initial bank is clear.
        setMode(cpu, ProcessorMode::Fiq);
        for (std::uint8_t i = 0u; i < 8u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0x100u + i);
        }
        for (std::uint8_t i = 8u; i < 13u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0u);
        }
        DUET_CHECK(cpu.reg(13u) == 0u);
        DUET_CHECK(cpu.reg(14u) == 0u);
        for (std::uint8_t i = 8u; i < 13u; ++i) {
            cpu.setReg(i, 0x800u + i);
        }
        cpu.setReg(13u, 0x8D0u);
        cpu.setReg(14u, 0x8E0u);

        setMode(cpu, ProcessorMode::Supervisor);
        expectSharedHighRegisters(cpu);
        DUET_CHECK(cpu.reg(13u) == 0u);
        DUET_CHECK(cpu.reg(14u) == 0u);
        cpu.setReg(13u, 0x1300u);
        cpu.setReg(14u, 0x1400u);

        for (const ProcessorMode mode :
             {ProcessorMode::Irq, ProcessorMode::Abort, ProcessorMode::Undefined}) {
            setMode(cpu, mode);
            expectSharedHighRegisters(cpu);
            DUET_CHECK(cpu.reg(13u) == 0u);
            DUET_CHECK(cpu.reg(14u) == 0u);
            cpu.setReg(13u, 0x2000u + static_cast<std::uint32_t>(mode));
            cpu.setReg(14u, 0x3000u + static_cast<std::uint32_t>(mode));
        }

        setMode(cpu, ProcessorMode::Fiq);
        for (std::uint8_t i = 8u; i < 13u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0x800u + i);
        }
        DUET_CHECK(cpu.reg(13u) == 0x8D0u);
        DUET_CHECK(cpu.reg(14u) == 0x8E0u);

        setMode(cpu, ProcessorMode::User);
        expectSharedHighRegisters(cpu);
        DUET_CHECK(cpu.reg(13u) == 0x1F10u);
        DUET_CHECK(cpu.reg(14u) == 0x1F14u);

        setMode(cpu, ProcessorMode::System);
        DUET_CHECK(cpu.reg(13u) == 0x1F10u);
        DUET_CHECK(cpu.reg(14u) == 0x1F14u);

        setMode(cpu, ProcessorMode::Supervisor);
        expectSharedHighRegisters(cpu);
        DUET_CHECK(cpu.reg(13u) == 0x1300u);
        DUET_CHECK(cpu.reg(14u) == 0x1400u);

        for (const ProcessorMode mode :
             {ProcessorMode::Irq, ProcessorMode::Abort, ProcessorMode::Undefined}) {
            setMode(cpu, mode);
            expectSharedHighRegisters(cpu);
            DUET_CHECK(cpu.reg(13u) == 0x2000u + static_cast<std::uint32_t>(mode));
            DUET_CHECK(cpu.reg(14u) == 0x3000u + static_cast<std::uint32_t>(mode));
        }
    }
}

std::uint32_t setFlagBits(bool n, bool z, bool c, bool v) {
    return (n ? fN : 0u) | (z ? fZ : 0u) | (c ? fC : 0u) | (v ? fV : 0u);
}

bool expectedCondition(std::uint32_t condition, bool n, bool z, bool c, bool v) {
    bool result = false;
    switch ((condition >> 1) & 7u) {
    case 0u:
        result = z;
        break;
    case 1u:
        result = c;
        break;
    case 2u:
        result = n;
        break;
    case 3u:
        result = v;
        break;
    case 4u:
        result = c && !z;
        break;
    case 5u:
        result = n == v;
        break;
    case 6u:
        result = !z && (n == v);
        break;
    default:
        result = true;
        break;
    }
    if ((condition & 1u) != 0u && ((condition >> 1) & 7u) != 7u) {
        result = !result;
    }
    return result;
}

void expectFlags(const Cpu& cpu, bool n, bool z, bool c, bool v) {
    DUET_CHECK(flagN(cpu) == n);
    DUET_CHECK(flagZ(cpu) == z);
    DUET_CHECK(flagC(cpu) == c);
    DUET_CHECK(flagV(cpu) == v);
}

void testArmDataProcessing() {
    struct AluCase {
        std::uint32_t opcode;
        std::uint32_t rn;
        std::uint32_t rm;
        bool carryIn;
        std::uint32_t result;
        bool carryOut;
        bool overflow;
        const char* name;
    };

    static const AluCase cases[] = {
        {0u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0x00F000F0u, true, false, "AND"},
        {0u, 0xFFFFFFFFu, 0xFFFFFFFFu, false, 0xFFFFFFFFu, false, false, "AND preserves clear carry"},
        {1u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0xFF00FF00u, true, false, "EOR"},
        {2u, 3u, 10u, false, 0xFFFFFFF9u, false, false, "SUB borrow"},
        {2u, 10u, 3u, false, 7u, true, false, "SUB"},
        {3u, 10u, 3u, true, 0xFFFFFFF9u, false, false, "RSB"},
        {4u, 0xFFFFFFFFu, 1u, false, 0u, true, false, "ADD wrap"},
        {4u, 0x7FFFFFFFu, 1u, false, 0x80000000u, false, true, "ADD overflow"},
        {5u, 0xFFFFFFFFu, 0u, true, 0u, true, false, "ADC"},
        {5u, 0x7FFFFFFFu, 0u, true, 0x80000000u, false, true, "ADC overflow"},
        {6u, 3u, 10u, false, 0xFFFFFFF8u, false, false, "SBC borrow"},
        {6u, 10u, 3u, true, 7u, true, false, "SBC"},
        {7u, 10u, 3u, true, 0xFFFFFFF9u, false, false, "RSC"},
        {7u, 10u, 3u, false, 0xFFFFFFF8u, false, false, "RSC borrow"},
        {12u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0xFFF0FFF0u, true, false, "ORR"},
        {13u, 0x12345678u, 0x80000000u, true, 0x80000000u, true, false, "MOV"},
        {14u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0xF000F000u, true, false, "BIC"},
        {15u, 0x12345678u, 0x0FF00FF0u, true, 0xF00FF00Fu, true, false, "MVN"},
    };

    for (const AluCase& testCase : cases) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, testCase.rn);
        cpu.setReg(2u, testCase.rm);
        cpu.setReg(3u, 0xDEADBEEFu);
        setFlags(cpu, true, true, testCase.carryIn, true);
        bus.write32(kArmPc, armDpReg(testCase.opcode, true, 0u, 1u, 2u));

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == testCase.result);
        DUET_CHECK(cpu.reg(3u) == 0xDEADBEEFu);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        const bool logical = testCase.opcode == 0u || testCase.opcode == 1u ||
                             testCase.opcode == 12u || testCase.opcode == 13u ||
                             testCase.opcode == 14u || testCase.opcode == 15u;
        const bool expectV = logical ? true : testCase.overflow;
        expectFlags(cpu, (testCase.result & 0x80000000u) != 0u, testCase.result == 0u,
                    testCase.carryOut, expectV);
    }

    // Opcode 13 with S == 0 must not touch flags.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(2u, 0x11111111u);
        setFlags(cpu, true, true, true, true);
        bus.write32(kArmPc, armDpReg(13u, false, 0u, 0u, 2u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x11111111u);
        expectFlags(cpu, true, true, true, true);
    }
}

void executeTestOp(std::uint32_t opcode, std::uint32_t lhs, std::uint32_t rhs,
                   std::uint32_t initialFlags, bool n, bool z, bool c, bool v) {
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setArmState(cpu, kArmPc);
    cpu.setReg(0u, 0xCAFEBABEu);
    cpu.setReg(1u, lhs);
    cpu.setReg(2u, rhs);
    cpu.setCpsr((cpu.cpsr() & ~allFlags) | initialFlags);
    bus.write32(kArmPc, armDpReg(opcode, true, 0u, 1u, 2u));

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(0u) == 0xCAFEBABEu);  // Test opcodes never write Rd.
    DUET_CHECK(cpu.pc() == kArmPc + 4u);
    expectFlags(cpu, n, z, c, v);
}

void testArmTestOpcodes() {
    executeTestOp(8u, 0xF0u, 0x0Fu, fC | fV, false, true, true, true);       // TST
    executeTestOp(9u, 0xFFFFFFFFu, 0xFFFFFFFFu, fC | fV, false, true, true, true);  // TEQ
    executeTestOp(10u, 5u, 7u, fN | fZ | fC | fV, true, false, false, false);  // CMP
    executeTestOp(10u, 0x80000000u, 1u, 0u, false, false, true, true);         // CMP overflow
    executeTestOp(11u, 0xFFFFFFFFu, 1u, fC, false, true, true, false);         // CMN wrap
    executeTestOp(11u, 0x7FFFFFFFu, 1u, fC, true, false, false, true);         // CMN overflow
}

void testArmImmediateOperands() {
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setArmState(cpu, kArmPc);

    auto run = [&](std::uint32_t instruction) {
        bus.write32(cpu.pc(), instruction);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    };

    // Rotate field is zero: the immediate carries the old C flag.
    setFlags(cpu, false, false, true, true);
    run(armDpImm(13u, true, 0u, 0u, 0u, 0xFFu));
    DUET_CHECK(cpu.reg(0u) == 0x000000FFu);
    expectFlags(cpu, false, false, true, true);

    // ROR #2 of 0x02 = 0x80000000, carry from bit 31 of the result.
    setFlags(cpu, false, false, false, false);
    run(armDpImm(13u, true, 0u, 0u, 1u, 0x02u));
    DUET_CHECK(cpu.reg(0u) == 0x80000000u);
    expectFlags(cpu, true, false, true, false);

    // ROR #2 of 0x01 = 0x40000000, carry clear; V is preserved.
    setFlags(cpu, false, false, true, true);
    run(armDpImm(13u, true, 0u, 0u, 1u, 0x01u));
    DUET_CHECK(cpu.reg(0u) == 0x40000000u);
    expectFlags(cpu, false, false, false, true);

    // A rotated zero still computes carry from bit 31 (clear), not old C.
    setFlags(cpu, false, false, true, true);
    run(armDpImm(13u, true, 0u, 0u, 5u, 0x00u));
    DUET_CHECK(cpu.reg(0u) == 0u);
    expectFlags(cpu, false, true, false, true);

    // ROR #8 of 0xFF = 0xFF000000, carry set.
    setFlags(cpu, false, false, false, false);
    run(armDpImm(13u, true, 0u, 0u, 4u, 0xFFu));
    DUET_CHECK(cpu.reg(0u) == 0xFF000000u);
    expectFlags(cpu, true, false, true, false);

    // S == 0 does not update flags.
    setFlags(cpu, true, true, true, false);
    run(armDpImm(13u, false, 0u, 0u, 0u, 0x12u));
    DUET_CHECK(cpu.reg(0u) == 0x12u);
    expectFlags(cpu, true, true, true, false);
}

void testArmImmediateShifts() {
    auto run = [](std::uint32_t shiftType, std::uint32_t imm5, std::uint32_t value,
                  bool carryIn, std::uint32_t expected, bool expectedCarry, bool expectedN,
                  bool expectedZ) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, value);
        setFlags(cpu, !expectedN, !expectedZ, carryIn, true);
        bus.write32(kArmPc, armDpShiftImm(13u, true, 0u, 0u, 1u, shiftType, imm5));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == expected);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        expectFlags(cpu, expectedN, expectedZ, expectedCarry, true);
    };

    run(0u, 0u, 0x80000001u, true, 0x80000001u, true, true, false);   // LSL #0
    run(0u, 0u, 0x00000000u, true, 0x00000000u, true, false, true);   // LSL #0 sets Z, keeps C
    run(0u, 1u, 0x80000001u, false, 0x00000002u, true, false, false);
    run(0u, 31u, 0x00000003u, false, 0x80000000u, true, true, false);
    run(1u, 1u, 0x00000003u, false, 0x00000001u, true, false, false);
    run(1u, 0u, 0x80000000u, false, 0x00000000u, true, false, true);  // LSR #32
    run(1u, 0u, 0x7FFFFFFFu, true, 0x00000000u, false, false, true);
    run(2u, 1u, 0x80000001u, false, 0xC0000000u, true, true, false);
    run(2u, 0u, 0x80000000u, false, 0xFFFFFFFFu, true, true, false);  // ASR #32
    run(2u, 0u, 0x7FFFFFFFu, true, 0x00000000u, false, false, true);
    run(3u, 1u, 0x00000001u, false, 0x80000000u, true, true, false);  // ROR #1
    run(3u, 8u, 0x000000FFu, false, 0xFF000000u, true, true, false);  // ROR #8
    run(3u, 0u, 0x00000001u, true, 0x80000000u, true, true, false);   // RRX, old C=1
    run(3u, 0u, 0x00000002u, false, 0x00000001u, false, false, false);  // RRX, old C=0
    run(3u, 0u, 0x00000000u, true, 0x80000000u, false, true, false);
    run(3u, 0u, 0x00000001u, false, 0x00000000u, true, false, true);
}

void testArmRegisterShifts() {
    auto run = [](std::uint32_t shiftType, std::uint32_t amount, std::uint32_t value,
                  bool carryIn, std::uint32_t expected, bool expectedCarry, bool expectedN,
                  bool expectedZ) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, value);
        cpu.setReg(2u, amount);
        setFlags(cpu, !expectedN, !expectedZ, carryIn, true);
        bus.write32(kArmPc, armDpShiftReg(13u, true, 0u, 0u, 1u, shiftType, 2u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == expected);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        expectFlags(cpu, expectedN, expectedZ, expectedCarry, true);
    };

    run(0u, 0u, 0x80000000u, false, 0x80000000u, false, true, false);
    run(0u, 1u, 0x80000000u, false, 0x00000000u, true, false, true);
    run(0u, 32u, 0x00000001u, false, 0x00000000u, true, false, true);
    run(0u, 33u, 0xFFFFFFFFu, true, 0x00000000u, false, false, true);
    run(0u, 0x101u, 0x40000000u, true, 0x80000000u, false, true, false);

    run(1u, 0u, 0x80000000u, true, 0x80000000u, true, true, false);
    run(1u, 32u, 0x80000000u, false, 0x00000000u, true, false, true);
    run(1u, 33u, 0xFFFFFFFFu, true, 0x00000000u, false, false, true);

    run(2u, 32u, 0x80000000u, false, 0xFFFFFFFFu, true, true, false);
    run(2u, 255u, 0x7FFFFFFFu, true, 0x00000000u, false, false, true);
    run(2u, 1u, 0x80000001u, false, 0xC0000000u, true, true, false);

    run(3u, 0u, 0x00000001u, false, 0x00000001u, false, false, false);
    run(3u, 32u, 0x80000001u, false, 0x80000001u, true, true, false);
    run(3u, 33u, 0x80000001u, false, 0xC0000000u, true, true, false);
    run(3u, 0x100u, 0x00000001u, true, 0x00000001u, true, false, false);
    run(3u, 1u, 0x00000001u, false, 0x80000000u, true, true, false);
}

void testArmShiftedOperandsAndPcReads() {
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setArmState(cpu, kArmPc);
    cpu.setReg(1u, 5u);
    cpu.setReg(2u, 3u);
    cpu.setReg(3u, 3u);
    cpu.setReg(4u, 0x80u);

    bus.write32(cpu.pc(), armDpShiftImm(4u, false, 0u, 1u, 2u, 0u, 2u));  // ADD R0,R1,R2,LSL #2
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(0u) == 17u);
    DUET_CHECK(cpu.pc() == 0x1004u);

    bus.write32(cpu.pc(), armDpShiftReg(4u, false, 0u, 1u, 2u, 0u, 3u));  // ADD R0,R1,R2,LSL R3
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(0u) == 29u);

    bus.write32(cpu.pc(), armDpShiftImm(2u, false, 5u, 4u, 4u, 1u, 4u));  // SUB R5,R4,R4,LSR #4
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(5u) == 0x78u);

    Cpu pcpu(CpuModel::Arm946eS);
    TestBus pbus;
    setArmState(pcpu, kArmPc);
    pbus.write32(kArmPc, armDpReg(13u, false, 0u, 0u, 15u));  // MOV R0, R15
    DUET_CHECK(pcpu.step(pbus) == StepResult::Ok);
    DUET_CHECK(pcpu.reg(0u) == 0x1008u);
    pbus.write32(pcpu.pc(), armDpShiftImm(4u, false, 1u, 15u, 15u, 0u, 1u));  // ADD R1,R15,R15,LSL #1
    DUET_CHECK(pcpu.step(pbus) == StepResult::Ok);
    DUET_CHECK(pcpu.reg(1u) == (0x100Cu + 0x2018u));
    DUET_CHECK(pcpu.reg(15u) == 0x1010u);
}

void testArmConditionCodes() {
    for (std::uint32_t cond = 0u; cond <= 14u; ++cond) {
        for (std::uint32_t mask = 0u; mask < 16u; ++mask) {
            const bool n = ((mask >> 3) & 1u) != 0u;
            const bool z = ((mask >> 2) & 1u) != 0u;
            const bool c = ((mask >> 1) & 1u) != 0u;
            const bool v = (mask & 1u) != 0u;

            Cpu cpu(CpuModel::Arm946eS);
            TestBus bus;
            setArmState(cpu, kArmPc);
            cpu.setCpsr((cpu.cpsr() & ~allFlags) | setFlagBits(n, z, c, v));
            cpu.setReg(14u, 0xAAAA5555u);
            bus.write32(kArmPc, armBranch(cond, false, 1u));

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            const bool pass = expectedCondition(cond, n, z, c, v);
            const std::uint32_t expectedPc = pass ? (kArmPc + 8u + 4u) : (kArmPc + 4u);
            DUET_CHECK(cpu.pc() == expectedPc);
            DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        }
    }

    // A failed condition is a NOP, including for a load that would otherwise
    // run and even if its address would fault. Once EQ is true, the same
    // encoding performs the load.
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setArmState(cpu, kArmPc);
    cpu.setReg(0u, 5u);
    cpu.setReg(1u, 0x02000100u);
    cpu.setCpsr((cpu.cpsr() & ~allFlags) | fC);
    bus.write32(0x1000u, armDpImm(4u, true, 0u, 0u, 0u, 1u, 0x0u));  // ADDEQ R0,R0,#1
    bus.write32(0x1004u, 0x05910000u);                                // LDREQ R0,[R1]
    bus.write32(0x02000100u, 0xCAFEBABEu);
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.pc() == 0x1004u);
    DUET_CHECK(cpu.reg(0u) == 5u);
    expectFlags(cpu, false, false, true, false);

    // EQ is still false: the load is a NOP and must not touch R0.
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.pc() == 0x1008u);
    DUET_CHECK(cpu.reg(0u) == 5u);

    // Point back at the same LDREQ with Z set. It now loads from R1.
    cpu.setPc(0x1004u);
    cpu.setCpsr(cpu.cpsr() | fZ);
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.pc() == 0x1008u);
    DUET_CHECK(cpu.reg(0u) == 0xCAFEBABEu);
    DUET_CHECK(cpu.reg(1u) == 0x02000100u);
}

void testArmBranches() {
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0xAAAA5555u);
        bus.write32(kArmPc, armBranch(0xEu, false, 0x3Eu));  // +0xF8 bytes
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1100u);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
    }

    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, armBranch(0xEu, true, 0x3Eu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1100u);
        DUET_CHECK(cpu.reg(14u) == 0x1004u);
    }

    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, armBranch(0xEu, false, 0xFFFFFCu));  // -4 words
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x0FF8u);
    }

    {
        // BL writes LR in the active mode's bank.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setReg(14u, 0x1111u);
        setMode(cpu, ProcessorMode::Irq);
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, armBranch(0xEu, true, 0x3Eu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1100u);
        DUET_CHECK(cpu.reg(14u) == 0x1004u);
        setMode(cpu, ProcessorMode::Supervisor);
        DUET_CHECK(cpu.reg(14u) == 0x1111u);
    }

    {
        // Failed condition: no branch, no link-register write.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0x1234u);
        cpu.setCpsr(cpu.cpsr() & ~allFlags);
        bus.write32(kArmPc, armBranch(0x0u, true, 1u));  // BLEQ with Z=0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.reg(14u) == 0x1234u);

        // Passing condition with the same NE-style encoding.
        bus.write32(cpu.pc(), armBranch(0x1u, false, 1u));  // BNE with Z=0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == (kArmPc + 4u + 8u + 4u));
    }
}

void testArmBxBlxClz() {
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x2001u);
        cpu.setReg(14u, 0xAAAA5555u);
        bus.write32(kArmPc, armBx(0xEu, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.reg(15u) == 0x2004u);

        bus.write16(0x2000u, thumbImmOp(0u, 0u, 42u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 42u);
        DUET_CHECK(cpu.pc() == 0x2002u);
    }

    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, armBx(0xEu, 15u));  // BX PC -> 0x1008, ARM state
        cpu.setReg(14u, 0x3333u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1008u);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x3333u);
    }

    {
        // BLX Rm on ARM946E-S, targeting Thumb.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(3u, 0x2001u);
        bus.write32(kArmPc, armBlxReg(0xEu, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x1004u);
    }

    {
        // BLX Rm targeting ARM: LR stays even so BX LR returns to ARM state.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(3u, 0x2000u);
        bus.write32(kArmPc, armBlxReg(0xEu, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2000u);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x1004u);
    }

    {
        // BLX Rm with Rm = R15 is UNPREDICTABLE on ARM946E-S and is refused
        // without changing state.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t cpsrBefore = cpu.cpsr();
        bus.write32(kArmPc, armBlxReg(0xEu, 15u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == cpsrBefore);
    }

    {
        // ARM7TDMI does not implement BLX register or CLZ: both encodings
        // are UNDEFINED and take the Undefined Instruction trap (low vector
        // 0x00000004, LR_und = instruction + 4, SPSR_und = old CPSR).
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(3u, 0x2001u);
        cpu.setReg(4u, 0x12345678u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armBlxReg(0xEu, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == flags);
        DUET_CHECK(cpu.cpsr() == ((flags & ~kCpsrModeMask) | modeBits(0x1Bu)));
        DUET_CHECK(cpu.reg(3u) == 0x2001u);
        DUET_CHECK(cpu.reg(4u) == 0x12345678u);

        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags2 = cpu.cpsr();
        bus.write32(kArmPc, armClz(0xEu, 0u, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(cpu.reg(0u) == 0u);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == flags2);
        DUET_CHECK(cpu.cpsr() == ((flags2 & ~kCpsrModeMask) | modeBits(0x1Bu)));

        // A failed condition is still a NOP, even for the ARMv5-only forms.
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kArmPc);
        cpu.setCpsr(cpu.cpsr() & ~allFlags);
        cpu.setReg(2u, 1u);
        cpu.setReg(14u, 0xAAAA5555u);
        bus.write32(kArmPc, armBlxReg(0x0u, 3u));  // BLXEQ with Z=0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);

        bus.write32(cpu.pc(), armClz(0x0u, 0u, 3u));  // CLZEQ with Z=0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
    }

    {
        // CLZ values and flag preservation on ARM946E-S.
        const std::uint32_t inputs[] = {0u, 1u, 0x80000000u, 0x00010000u, 0xFFFFFFFFu};
        const std::uint32_t expected[] = {32u, 31u, 0u, 15u, 0u};
        for (std::size_t i = 0u; i < 5u; ++i) {
            Cpu cpu(CpuModel::Arm946eS);
            TestBus bus;
            setArmState(cpu, kArmPc);
            cpu.setReg(3u, inputs[i]);
            cpu.setReg(0u, 0xDEADBEEFu);
            setFlags(cpu, true, true, true, true);
            const std::uint32_t before = cpu.cpsr();
            bus.write32(kArmPc, armClz(0xEu, 0u, 3u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == expected[i]);
            DUET_CHECK(cpu.cpsr() == before);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
        }
    }
}

void testArmBlxImmediate() {
    {
        // Forward call to Thumb at 0x2000: offset = 0xFF8, H = 0.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, armBlxImm(false, 0x3FEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x1004u);
        DUET_CHECK(cpu.reg(15u) == 0x2004u);
    }

    {
        // H = 1 selects bit 1 of the Thumb target address.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, armBlxImm(true, 0x3FEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2002u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x1004u);

        bus.write16(0x2002u, thumbImmOp(0u, 0u, 7u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 7u);
        DUET_CHECK(cpu.pc() == 0x2004u);
    }

    {
        // Backward call: pc 0x2000 -> target 0x1000, offset -0x1008.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, 0x2000u);
        bus.write32(0x2000u, armBlxImm(false, 0xFFFBFEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x2004u);
    }

    {
        // ARM7TDMI: BLX immediate is UNDEFINED and takes the Undefined
        // Instruction trap instead of switching state.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armBlxImm(false, 0x3FEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == before);
        DUET_CHECK(cpu.cpsr() == ((before & ~kCpsrModeMask) | modeBits(0x1Bu)));
    }

    {
        // Other 0xF condition-space encodings are not implemented.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, 0xF0000000u);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
    }
}

void testArmDataProcessingPcAndSpsr() {
    {
        // Writing R15 branches. Non-S forms do not change state or flags.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(2u, 0x3000u);
        setFlags(cpu, true, false, true, false);
        bus.write32(kArmPc, armDpReg(13u, false, 15u, 0u, 2u));  // MOV PC, R2
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x3000u);
        DUET_CHECK(!cpu.isThumb());
        expectFlags(cpu, true, false, true, false);

        // ARM-state PC writes are word-aligned.
        cpu.setReg(2u, 0x3001u);
        bus.write32(0x3000u, armDpReg(4u, false, 15u, 0u, 2u));  // ADD PC, R0, R2
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x3000u);
        DUET_CHECK(!cpu.isThumb());
    }

    {
        // S == 1 with Rd == R15 in a privileged mode restores CPSR from SPSR
        // and branches. A change to Thumb state in SPSR selects Thumb fetch.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Irq);
        setArmState(cpu, kArmPc);
        cpu.setSpsr(kCpsrT | kCpsrC | modeBits(0x10u));
        setFlags(cpu, true, true, false, true);
        cpu.setReg(0u, 0x2001u);
        bus.write32(kArmPc, armDpReg(13u, true, 15u, 0u, 0u));  // MOVS PC, R0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x2000u);
        DUET_CHECK(cpu.cpsr() == (kCpsrT | fC | modeBits(0x10u)));

        bus.write16(0x2000u, thumbImmOp(0u, 1u, 9u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(1u) == 9u);
        DUET_CHECK(cpu.pc() == 0x2002u);
    }

    {
        // S == 1 with Rd == R15 is UNPREDICTABLE in User/System (no SPSR).
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::System);
        setArmState(cpu, kArmPc);
        cpu.setReg(0u, 0x2001u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armDpReg(13u, true, 15u, 0u, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(!cpu.isThumb());
    }
}

void testArmUnsupportedEncodings() {
    struct Case {
        std::uint32_t encoding;
        const char* name;
    };
    static const Case cases[] = {
        {0xE1000080u, "SMLAxy (DSP multiply)"},
        {0xE18100D0u, "signed store / LDRD space"},
        {0xE6000010u, "media space"},
        {0xE12FFF20u, "BKPT"},
    };

    for (const Case& testCase : cases) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(0u, 0x12345678u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, testCase.encoding);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        (void)testCase.name;
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.reg(0u) == 0x12345678u);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);
    }
}

// ---------------------------------------------------------------------------
// ARM SWP and SWPB.
// ---------------------------------------------------------------------------

void testArmSwap() {
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        // Word swap: old memory word moves to Rd, Rm is stored, flags untouched.
        {
            Cpu cpu(model);
            TestBus bus;
            setArmState(cpu, kArmPc);
            bus.write32(0x2000u, 0x11223344u);
            cpu.setReg(0u, 0x2000u);
            cpu.setReg(1u, 0xCAFEBABEu);
            cpu.setReg(2u, 0xDEADBEEFu);
            setFlags(cpu, true, false, true, false);
            const std::uint32_t flags = cpu.cpsr();
            bus.write32(kArmPc, armSwap(0xEu, false, 2u, 1u, 0u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x11223344u);
            DUET_CHECK(cpu.reg(1u) == 0xCAFEBABEu);
            DUET_CHECK(cpu.reg(0u) == 0x2000u);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.read32(model, 0x2000u, memory));
            DUET_CHECK(memory == 0xCAFEBABEu);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == flags);
        }

        // Rd == Rm: both the load and store use the value Rm held before the
        // instruction, and Rd ends up with the old memory word.
        {
            Cpu cpu(model);
            TestBus bus;
            setArmState(cpu, kArmPc);
            bus.write32(0x2000u, 0xAABBCCDDu);
            cpu.setReg(0u, 0x01020304u);
            cpu.setReg(1u, 0x2000u);
            bus.write32(kArmPc, armSwap(0xEu, false, 0u, 0u, 1u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xAABBCCDDu);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.read32(model, 0x2000u, memory));
            DUET_CHECK(memory == 0x01020304u);
        }

        // Rd == Rn: the address is read before Rd is overwritten.
        {
            Cpu cpu(model);
            TestBus bus;
            setArmState(cpu, kArmPc);
            bus.write32(0x3000u, 0x55667788u);
            cpu.setReg(0u, 0x3000u);
            cpu.setReg(1u, 0x99AABBCCu);
            bus.write32(kArmPc, armSwap(0xEu, false, 0u, 1u, 0u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x55667788u);
            DUET_CHECK(cpu.reg(1u) == 0x99AABBCCu);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.read32(model, 0x3000u, memory));
            DUET_CHECK(memory == 0x99AABBCCu);
        }

        // SWPB exchanges one byte at the exact address, leaves the other
        // bytes of the word alone, and zero-extends the loaded byte.
        {
            Cpu cpu(model);
            TestBus bus;
            setArmState(cpu, kArmPc);
            bus.write32(0x2000u, 0x11223344u);
            cpu.setReg(0u, 0x2001u);
            cpu.setReg(1u, 0xFFFFFFABu);
            cpu.setReg(2u, 0xDEADBEEFu);
            setFlags(cpu, false, true, false, true);
            const std::uint32_t flags = cpu.cpsr();
            bus.write32(kArmPc, armSwap(0xEu, true, 2u, 1u, 0u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x00000033u);
            DUET_CHECK(cpu.reg(1u) == 0xFFFFFFABu);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.read32(model, 0x2000u, memory));
            DUET_CHECK(memory == 0x1122AB44u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == flags);
        }

        // Failed condition: NOP, memory and registers untouched.
        {
            Cpu cpu(model);
            TestBus bus;
            setArmState(cpu, kArmPc);
            bus.write32(0x2000u, 0x11223344u);
            cpu.setReg(0u, 0x2000u);
            cpu.setReg(1u, 0xCAFEBABEu);
            cpu.setReg(2u, 0xDEADBEEFu);
            setFlags(cpu, false, false, false, false);  // EQ fails
            bus.write32(kArmPc, armSwap(0x0u, false, 2u, 1u, 0u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0xDEADBEEFu);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.read32(model, 0x2000u, memory));
            DUET_CHECK(memory == 0x11223344u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
        }

        // PC operands are UNPREDICTABLE and refused with no state change.
        {
            const std::uint32_t encodings[] = {
                armSwap(0xEu, false, 2u, 1u, 15u),
                armSwap(0xEu, false, 15u, 1u, 0u),
                armSwap(0xEu, true, 2u, 15u, 0u),
            };
            for (const std::uint32_t encoding : encodings) {
                Cpu cpu(model);
                TestBus bus;
                setArmState(cpu, kArmPc);
                for (std::uint8_t r = 0u; r < 15u; ++r) {
                    cpu.setReg(r, 0x4000u + r);
                }
                const std::uint32_t flags = cpu.cpsr();
                bus.write32(kArmPc, encoding);
                DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
                DUET_CHECK(cpu.pc() == kArmPc);
                DUET_CHECK(cpu.cpsr() == flags);
                for (std::uint8_t r = 0u; r < 15u; ++r) {
                    DUET_CHECK(cpu.reg(r) == 0x4000u + r);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// ARM multiplies (MUL, MLA, UMULL, UMLAL, SMULL, SMLAL).
// ---------------------------------------------------------------------------

void testArmMultiply() {
    // MUL (S = 0): result written, no flags or other registers change.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 7u);
        cpu.setReg(2u, 6u);
        cpu.setReg(3u, 0xAAAAAAAAu);
        cpu.setReg(4u, 0x55555555u);
        setFlags(cpu, true, true, true, true);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armMul(0xEu, false, false, 3u, 0u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 42u);
        DUET_CHECK(cpu.reg(1u) == 7u);
        DUET_CHECK(cpu.reg(2u) == 6u);
        DUET_CHECK(cpu.reg(4u) == 0x55555555u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    // MUL with S = 1: N and Z update, C and V keep their previous values.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xFFFFFFFFu);
        cpu.setReg(2u, 2u);
        setFlags(cpu, false, true, true, true);
        bus.write32(kArmPc, armMul(0xEu, false, true, 3u, 0u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xFFFFFFFEu);
        expectFlags(cpu, true, false, true, true);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x00010000u);
        cpu.setReg(2u, 0x00010000u);
        setFlags(cpu, true, true, false, true);
        bus.write32(kArmPc, armMul(0xEu, false, true, 3u, 0u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0u);
        expectFlags(cpu, false, true, false, true);
    }

    // MLA: Rd = Rm * Rs + Rn, including Rd aliasing Rn.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 10u);
        cpu.setReg(2u, 20u);
        cpu.setReg(3u, 5u);
        cpu.setReg(4u, 0xDEADBEEFu);
        setFlags(cpu, true, true, false, true);
        bus.write32(kArmPc, armMul(0xEu, true, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 205u);
        DUET_CHECK(cpu.reg(3u) == 5u);
        DUET_CHECK(cpu.reg(1u) == 10u);
        DUET_CHECK(cpu.reg(2u) == 20u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        expectFlags(cpu, false, false, false, true);

        // Rd == Rn: the accumulator is read before the destination write.
        setFlags(cpu, true, true, true, false);
        cpu.setReg(4u, 100u);
        bus.write32(cpu.pc(), armMul(0xEu, true, false, 4u, 4u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 300u);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
        expectFlags(cpu, true, true, true, false);
    }

    // MLA with S = 1 producing a negative result.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 1u);
        cpu.setReg(2u, 1u);
        cpu.setReg(3u, 0xFFFFFFFEu);
        setFlags(cpu, false, true, false, false);
        bus.write32(kArmPc, armMul(0xEu, true, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 0xFFFFFFFFu);
        expectFlags(cpu, true, false, false, false);
    }

    // Rd == Rs is permitted on both models; only ARM7TDMI restricts Rd == Rm.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 5u);
        cpu.setReg(7u, 7u);
        bus.write32(kArmPc, armMul(0xEu, false, false, 7u, 0u, 7u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(7u) == 35u);
    }

    // Rd == Rm: allowed on ARM946E-S (operands are read before the write),
    // refused as UNPREDICTABLE on ARM7TDMI for MUL and MLA.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(2u, 3u);
        cpu.setReg(3u, 7u);
        bus.write32(kArmPc, armMul(0xEu, false, false, 2u, 0u, 3u, 2u));  // MUL r2, r2, r3
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(2u) == 21u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        cpu.setReg(2u, 5u);
        cpu.setReg(3u, 7u);
        // MLA r2, r2, r3, r2: 5 * 7 + 5 = 40 (Rm = Rd = Rn = r2).
        bus.write32(cpu.pc(), armMul(0xEu, true, false, 2u, 2u, 3u, 2u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(2u) == 40u);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
    }
    for (const bool accumulate : {false, true}) {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(2u, 3u);
        cpu.setReg(3u, 7u);
        cpu.setReg(4u, 2u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armMul(0xEu, accumulate, true, 2u, accumulate ? 4u : 0u, 3u, 2u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.reg(2u) == 3u);
        DUET_CHECK(cpu.reg(3u) == 7u);
        DUET_CHECK(cpu.reg(4u) == 2u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    // UMULL: unsigned 32 x 32 -> 64. N is bit 63 of the pair; Z tests the
    // whole 64-bit result; C and V keep their previous values.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xFFFFFFFFu);
        cpu.setReg(2u, 0xFFFFFFFFu);
        cpu.setReg(3u, 0xAAAAAAAAu);
        cpu.setReg(4u, 0x55555555u);
        setFlags(cpu, false, true, true, true);
        bus.write32(kArmPc, armMulLong(0xEu, false, false, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0x00000001u);
        DUET_CHECK(cpu.reg(4u) == 0xFFFFFFFEu);
        DUET_CHECK(cpu.reg(1u) == 0xFFFFFFFFu);
        DUET_CHECK(cpu.reg(2u) == 0xFFFFFFFFu);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        expectFlags(cpu, true, false, true, true);
    }
    {
        // Zero product sets Z and clears N.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0u);
        cpu.setReg(2u, 0xFFFFFFFFu);
        cpu.setReg(3u, 0xAAAAAAAAu);
        cpu.setReg(4u, 0x55555555u);
        setFlags(cpu, true, false, false, true);
        bus.write32(kArmPc, armMulLong(0xEu, false, false, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0u);
        DUET_CHECK(cpu.reg(4u) == 0u);
        expectFlags(cpu, false, true, false, true);
    }
    {
        // S = 0 leaves every flag alone.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xFFFFFFFFu);
        cpu.setReg(2u, 0xFFFFFFFFu);
        setFlags(cpu, false, false, false, false);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armMulLong(0xEu, false, false, false, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 1u);
        DUET_CHECK(cpu.reg(4u) == 0xFFFFFFFEu);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    // UMLAL: the old RdHi:RdLo pair is added to the product.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x80000000u);
        cpu.setReg(2u, 2u);  // Product 0x0000000100000000.
        cpu.setReg(3u, 0xFFFFFFFFu);
        cpu.setReg(4u, 0x00000000u);
        setFlags(cpu, false, true, true, false);
        bus.write32(kArmPc, armMulLong(0xEu, false, true, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xFFFFFFFFu);
        DUET_CHECK(cpu.reg(4u) == 0x00000001u);
        expectFlags(cpu, false, false, true, false);

        setFlags(cpu, false, true, false, true);
        cpu.setReg(1u, 0xFFFFFFFFu);
        cpu.setReg(2u, 0xFFFFFFFFu);
        cpu.setReg(3u, 0x00000002u);
        cpu.setReg(4u, 0x00000001u);
        // 0xFFFFFFFE00000001 + 0x0000000100000002 = 0xFFFFFFFF00000003.
        bus.write32(cpu.pc(), armMulLong(0xEu, false, true, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0x00000003u);
        DUET_CHECK(cpu.reg(4u) == 0xFFFFFFFFu);
        expectFlags(cpu, true, false, false, true);
    }

    // UMLAL with RdLo == Rs is permitted on ARM7TDMI and ARM946E-S.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 3u);  // Rm
        cpu.setReg(2u, 3u);  // Rs == RdLo
        // RdLo = r2 = Rs = 3, RdHi = r4 = 0, Rs = r2 = 3, Rm = r1 = 3:
        // product 9 plus addend 0x00000000_00000003 = 12.
        cpu.setReg(4u, 0u);
        bus.write32(kArmPc, armMulLong(0xEu, false, true, false, 4u, 2u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(2u) == 12u);
        DUET_CHECK(cpu.reg(4u) == 0u);
    }

    // SMULL: signed operands with a two's-complement 64-bit result.
    {
        struct LongCase {
            std::uint32_t rm;
            std::uint32_t rs;
            std::uint32_t lo;
            std::uint32_t hi;
            bool n;
            bool z;
        };
        static const LongCase cases[] = {
            {0xFFFFFFFFu, 0x00000002u, 0xFFFFFFFEu, 0xFFFFFFFFu, true, false},   // -1 * 2
            {0xFFFFFFFEu, 0x00000003u, 0xFFFFFFFAu, 0xFFFFFFFFu, true, false},   // -2 * 3
            {0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000001u, 0x00000000u, false, false},  // -1 * -1
            {0x80000000u, 0x80000000u, 0x00000000u, 0x40000000u, false, false},  // min * min
            {0x80000000u, 0x00000002u, 0x00000000u, 0xFFFFFFFFu, true, false},   // min * 2
            {0x7FFFFFFFu, 0x00000002u, 0xFFFFFFFEu, 0x00000000u, false, false},  // max * 2
        };

        for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
            for (const LongCase& testCase : cases) {
                Cpu cpu(model);
                TestBus bus;
                setArmState(cpu, kArmPc);
                cpu.setReg(1u, testCase.rm);
                cpu.setReg(2u, testCase.rs);
                cpu.setReg(3u, 0xAAAAAAAAu);
                cpu.setReg(4u, 0x55555555u);
                setFlags(cpu, false, true, true, false);
                bus.write32(kArmPc, armMulLong(0xEu, true, false, true, 4u, 3u, 2u, 1u));
                DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                DUET_CHECK(cpu.reg(3u) == testCase.lo);
                DUET_CHECK(cpu.reg(4u) == testCase.hi);
                DUET_CHECK(cpu.reg(1u) == testCase.rm);
                DUET_CHECK(cpu.reg(2u) == testCase.rs);
                DUET_CHECK(cpu.pc() == kArmPc + 4u);
                expectFlags(cpu, testCase.n, testCase.z, true, false);
            }
        }
    }

    // SMLAL: signed product plus the old 64-bit accumulator.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xFFFFFFFFu);  // Rm = -1
        cpu.setReg(2u, 3u);           // Rs = 3 -> product -3
        cpu.setReg(3u, 0xFFFFFFF6u);  // Addend -10
        cpu.setReg(4u, 0xFFFFFFFFu);
        setFlags(cpu, false, true, false, true);
        bus.write32(kArmPc, armMulLong(0xEu, true, true, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xFFFFFFF3u);  // -13
        DUET_CHECK(cpu.reg(4u) == 0xFFFFFFFFu);
        expectFlags(cpu, true, false, false, true);

        // A result that is zero after the accumulation sets Z.
        setFlags(cpu, true, false, true, true);
        cpu.setReg(1u, 0xFFFFFFFFu);  // -1
        cpu.setReg(2u, 3u);           // -3
        cpu.setReg(3u, 3u);
        cpu.setReg(4u, 0u);
        bus.write32(cpu.pc(), armMulLong(0xEu, true, true, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0u);
        DUET_CHECK(cpu.reg(4u) == 0u);
        expectFlags(cpu, false, true, true, true);
    }

    // Long multiplies with RdLo or RdHi equal to Rm: allowed on ARM946E-S
    // (operands are read first), refused on ARM7TDMI.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(2u, 0x10000u);
        cpu.setReg(3u, 0x10000u);
        // UMULL r2, r3, r3, r2 -> RdLo = Rm = r2, RdHi = r3.
        bus.write32(kArmPc, armMulLong(0xEu, false, false, false, 3u, 2u, 3u, 2u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(2u) == 0u);
        DUET_CHECK(cpu.reg(3u) == 1u);
    }
    for (const bool unsignedForm : {true, false}) {
        for (const bool hiIsRm : {false, true}) {
            Cpu cpu(CpuModel::Arm7Tdmi);
            TestBus bus;
            setArmState(cpu, kArmPc);
            cpu.setReg(1u, 2u);  // Rm
            cpu.setReg(2u, 3u);  // Rs
            cpu.setReg(3u, 4u);
            cpu.setReg(4u, 5u);
            const std::uint32_t rdHi = hiIsRm ? 1u : 4u;
            const std::uint32_t rdLo = hiIsRm ? 3u : 1u;
            const std::uint32_t flags = cpu.cpsr();
            bus.write32(kArmPc, armMulLong(0xEu, !unsignedForm, false, true, rdHi, rdLo, 2u, 1u));
            DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
            DUET_CHECK(cpu.pc() == kArmPc);
            DUET_CHECK(cpu.reg(3u) == 4u);
            DUET_CHECK(cpu.reg(4u) == 5u);
            DUET_CHECK(cpu.cpsr() == flags);
        }
    }

    // UNPREDICTABLE and unallocated multiply forms are refused with no
    // state change on both models.
    {
        struct Refused {
            std::uint32_t encoding;
            const char* name;
        };
        const Refused cases[] = {
            // RdHi == RdLo.
            {armMulLong(0xEu, false, false, true, 3u, 3u, 2u, 1u), "UMULL RdHi == RdLo"},
            {armMulLong(0xEu, true, true, true, 4u, 4u, 2u, 1u), "SMLAL RdHi == RdLo"},
            // R15 as any operand or destination.
            {armMul(0xEu, false, true, 15u, 0u, 2u, 1u), "MUL Rd = PC"},
            {armMul(0xEu, false, true, 3u, 0u, 2u, 15u), "MUL Rm = PC"},
            {armMul(0xEu, false, true, 3u, 0u, 15u, 1u), "MUL Rs = PC"},
            {armMul(0xEu, true, true, 3u, 15u, 2u, 1u), "MLA Rn = PC"},
            {armMul(0xEu, true, true, 15u, 4u, 2u, 1u), "MLA Rd = PC"},
            {armMulLong(0xEu, false, false, true, 15u, 3u, 2u, 1u), "UMULL RdHi = PC"},
            {armMulLong(0xEu, false, false, true, 4u, 15u, 2u, 1u), "UMULL RdLo = PC"},
            {armMulLong(0xEu, false, false, true, 4u, 3u, 15u, 1u), "UMULL Rs = PC"},
            {armMulLong(0xEu, false, false, true, 4u, 3u, 2u, 15u), "UMULL Rm = PC"},
            {armMulLong(0xEu, true, true, true, 15u, 3u, 2u, 1u), "SMLAL RdHi = PC"},
            // MUL with non-zero SBZ bits 15:12 (the MLA Rn field).
            {armMul(0xEu, false, true, 3u, 1u, 2u, 1u), "MUL with SBZ field set"},
            // Bit 22 set with bit 23 clear is not a MUL/MLA encoding.
            {armMul(0xEu, false, false, 3u, 0u, 2u, 1u) | (1u << 22), "MUL space with bit 22 set"},
            {armMul(0xEu, true, false, 3u, 4u, 2u, 1u) | (1u << 22), "MLA space with bit 22 set"},
        };

        for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
            for (const Refused& testCase : cases) {
                Cpu cpu(model);
                TestBus bus;
                setArmState(cpu, kArmPc);
                for (std::uint8_t i = 0u; i < 15u; ++i) {
                    cpu.setReg(i, 0x1000u + i);
                }
                setFlags(cpu, true, false, true, false);
                const std::uint32_t flags = cpu.cpsr();
                bus.write32(kArmPc, testCase.encoding);
                DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
                (void)testCase.name;
                DUET_CHECK(cpu.pc() == kArmPc);
                DUET_CHECK(cpu.cpsr() == flags);
                for (std::uint8_t i = 0u; i < 15u; ++i) {
                    DUET_CHECK(cpu.reg(i) == 0x1000u + i);
                }
            }
        }
    }

    // A failed condition makes MUL and MLA NOPs: only the PC advances.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 7u);
        cpu.setReg(2u, 6u);
        cpu.setReg(3u, 0xAAAAAAAAu);
        cpu.setReg(4u, 0xBBBBBBBBu);
        setFlags(cpu, false, false, false, false);  // Z clear: EQ fails
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armMul(0x0u, false, true, 3u, 0u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);
        DUET_CHECK(cpu.cpsr() == flags);

        bus.write32(cpu.pc(), armMul(0x0u, true, true, 4u, 3u, 2u, 1u));
        bus.write32(cpu.pc() + 4u, armMulLong(0x0u, false, false, true, 4u, 3u, 2u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
        DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);
        DUET_CHECK(cpu.reg(4u) == 0xBBBBBBBBu);
        DUET_CHECK(cpu.cpsr() == flags);

        // The failed-condition UMULL is skipped as well: neither RdLo (R3)
        // nor RdHi (R4) changes and the PC advances by one word.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 12u);
        DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);
        DUET_CHECK(cpu.reg(4u) == 0xBBBBBBBBu);
        DUET_CHECK(cpu.cpsr() == flags);
    }
}

// ---------------------------------------------------------------------------
// ARM MRS and MSR.
// ---------------------------------------------------------------------------

void testArmPsrTransfer() {
    // MRS Rd, CPSR reads the live CPSR, including Q on ARM946E-S only.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setCpsr(0xF80000D3u);  // N,Z,C,V,Q, I,F, Supervisor
        cpu.setReg(3u, 0xAAAAAAAAu);
        bus.write32(kArmPc, armMrs(0xEu, false, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == cpu.cpsr());
        if (model == CpuModel::Arm946eS) {
            DUET_CHECK(cpu.reg(3u) == 0xF80000D3u);
            DUET_CHECK((cpu.reg(3u) & kCpsrQ) != 0u);
        } else {
            DUET_CHECK(cpu.reg(3u) == 0xF00000D3u);
            DUET_CHECK((cpu.reg(3u) & kCpsrQ) == 0u);
        }
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // MRS Rd, CPSR works in User mode.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::User);
        setArmState(cpu, kArmPc);
        cpu.setCpsr(0x60000010u);
        cpu.setReg(3u, 0xAAAAAAAAu);
        bus.write32(kArmPc, armMrs(0xEu, false, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0x60000010u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // MRS Rd, SPSR returns the active mode's SPSR in every privileged mode.
    for (const ProcessorMode mode : {ProcessorMode::Fiq, ProcessorMode::Irq,
                                     ProcessorMode::Supervisor, ProcessorMode::Abort,
                                     ProcessorMode::Undefined}) {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setMode(cpu, mode);
        setArmState(cpu, kArmPc);
        const std::uint32_t saved = 0xA0000013u;
        cpu.setSpsr(saved);
        cpu.setReg(3u, 0u);
        bus.write32(kArmPc, armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == saved);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // User and System modes have no architectural SPSR. MRS SPSR there is
    // UNPREDICTABLE on ARM hardware but still completes rather than trapping
    // (HeartGold's scheduler executes MRS r2, SPSR in System mode). The core
    // gives those modes deterministic hidden storage seeded with System mode.
    for (const ProcessorMode mode : {ProcessorMode::User, ProcessorMode::System}) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, mode);
        setArmState(cpu, kArmPc);
        cpu.setReg(3u, 0xAAAAAAAAu);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.reg(3u) == 0x0000001Fu);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.spsr() == 0u);  // Public accessor still reports none.
    }

    // MRS with Rd == R15 is refused.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMrs(0xEu, false, 15u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == before);
    }

    // Condition-failed MRS and MSR are NOPs.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        setFlags(cpu, false, false, false, false);  // Z clear: EQ fails
        cpu.setReg(3u, 0xAAAAAAAAu);
        cpu.setReg(1u, 0xFFFFFFFFu);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armMrs(0x0u, false, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);
        DUET_CHECK(cpu.cpsr() == flags);

        bus.write32(cpu.pc(), armMsrReg(0x0u, false, 0x9u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    // MSR CPSR_f writes only the condition flags; other bits are untouched.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xA0000000u);
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x8u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.cpsr() == 0xA00000D3u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // MSR immediate rotates the 8-bit constant right by an even amount:
    // ROR(0x0A, 4) = 0xA0000000. (Bits 26:24 are unallocated, so an operand
    // such as 0xA5000000 is refused even when only flags are selected; that
    // is covered below.)
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        setFlags(cpu, false, false, false, false);
        bus.write32(kArmPc, armMsrImm(0xEu, false, 0x8u, 2u, 0x0Au));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectFlags(cpu, true, false, true, false);
        DUET_CHECK(cpu.cpsr() == 0xA00000D3u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // Unallocated flag-byte bits in the operand (bits 26:24 and, on
    // ARM7TDMI, bit 27) are refused even though only the flags byte is
    // selected.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xA5000000u);  // N, C plus unallocated bits 26 and 24.
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x8u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc);
    }

    // MSR CPSR_c writes the whole control byte in a privileged mode: I, F
    // and the mode field are updated, bit 4 of the mode field is preserved,
    // and fields not named by the mask are left alone even when the operand
    // has bits set in them.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);  // Supervisor with I and F set.
        cpu.setReg(1u, 0xF0000012u);  // IRQ, I and F clear, flags set.
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == modeBits(0x12u));  // Flags were not selected.
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // MSR CPSR_c can set I and F again through the control field.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        cpu.setCpsr(modeBits(0x13u));  // Supervisor, I and F clear.
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x000000D3u);  // Supervisor, I and F set.
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x13u)));
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // Invalid resulting mode fields are refused before any change. The high
    // mode bit comes from the old CPSR, so low bits 0b0000 select User mode
    // from Supervisor mode and low bits 0b0100 would name mode 0x14.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x00000014u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc);

        cpu.setReg(1u, 0x00000000u);
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(cpu.cpsr() == modeBits(0x10u));  // I and F were cleared too.
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // System mode is privileged for MSR: CPSR_c can leave System mode.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setMode(cpu, ProcessorMode::System);
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x00000013u);  // Supervisor
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.cpsr() == modeBits(0x13u));  // I and F cleared by CPSR_c.
    }

    // Privileged MSR refuses an operand with the T bit set, even when only
    // the flags field is selected.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xF0000020u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x8u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc);

        bus.write32(kArmPc, armMsrImm(0xEu, false, 0x1u, 0u, 0x33u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc);
    }

    // User mode: only the condition flags are writable. A combined f+c
    // write updates the flags and ignores T and the mode field, without
    // refusing the instruction.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::User);
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xF000003Fu);  // Flags, T, and a mode field.
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x9u, 1u));  // CPSR_fc, R1
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == 0xF00000D0u);  // I, F, and User mode kept.
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        const std::uint32_t before = cpu.cpsr();
        cpu.setReg(1u, 0x00000013u);
        bus.write32(cpu.pc(), armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
    }

    // Q is writable through the flags byte on ARM946E-S and refused as an
    // unallocated bit on ARM7TDMI.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x68000000u);  // Q | Z | C
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x8u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.cpsr() == 0x680000D3u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        bus.write32(cpu.pc(), armMrs(0xEu, false, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0x680000D3u);

        // Writing the flags byte again with Q clear clears Q:
        // ROR(0x0F, 4) = 0xF0000000.
        bus.write32(cpu.pc(), armMsrImm(0xEu, false, 0x8u, 2u, 0x0Fu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.cpsr() == 0xF00000D3u);
    }
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x68000000u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x8u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc);
    }

    // The unallocated-bit check covers the whole operand, not only the
    // selected fields: bit 8 is refused even when only the control byte is
    // selected. The extension and status bytes are otherwise accepted as
    // no-ops when the operand has no unallocated bits set.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0x00000113u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == before);

        const std::uint32_t before2 = cpu.cpsr();
        bus.write32(kArmPc, armMsrImm(0xEu, false, 0x0u, 12u, 0x01u));  // ROR(1, 24) = 0x00000100
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == before2);

        // x and s selected with a clean operand: accepted, nothing changes.
        cpu.setReg(1u, 0u);
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x6u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.cpsr() == before2);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // An empty field mask is a no-op when the operand is otherwise valid.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xF000001Fu);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x0u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // MSR register with Rm == R15 is refused.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x8u, 15u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == before);
    }

    // MSR SPSR: writing an SPSR from reset (0) is accepted even though the
    // resulting mode field is invalid; bit 4 remains preserved from the old
    // SPSR. Real ARM7/ARM9 BIOS clears SPSR with MSR SPSR_fsxc, lr while lr
    // is zero during startup.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Irq);
        setArmState(cpu, kArmPc);
        DUET_CHECK(cpu.spsr() == 0u);
        cpu.setReg(1u, 0x00000013u);
        bus.write32(kArmPc, armMsrReg(0xEu, true, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0x00000003u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        // With a valid SPSR mode bit 4 set, the mode field can be written.
        cpu.setSpsr(0x00000010u);  // User
        cpu.setReg(1u, 0xF0000013u);
        bus.write32(cpu.pc(), armMsrReg(0xEu, true, 0x9u, 1u));  // SPSR_fc
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0xF0000013u);
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x12u)));
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);

        // MRS reads the value just written.
        bus.write32(cpu.pc(), armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xF0000013u);

        // A mode field that would leave an invalid mode is stored as written
        // rather than refused; restoring it later still keeps the current
        // valid mode because setCpsr() rejects invalid mode bits.
        const std::uint32_t spsrBefore = cpu.spsr();
        cpu.setReg(1u, 0x00000014u);
        bus.write32(cpu.pc(), armMsrReg(0xEu, true, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == ((spsrBefore & ~0xFu) | 0x4u));
        DUET_CHECK(cpu.spsr() != spsrBefore);
        DUET_CHECK(cpu.pc() == kArmPc + 16u);

        // SPSR writes may set T (unlike CPSR writes in privileged modes),
        // and a combined fsxc write updates flags and T together.
        cpu.setSpsr(0x00000010u);
        cpu.setReg(1u, 0xF000003Fu);
        bus.write32(cpu.pc(), armMsrReg(0xEu, true, 0xFu, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0xF000003Fu);
        DUET_CHECK((cpu.spsr() & kCpsrT) != 0u);
        DUET_CHECK(!cpu.isThumb());  // The CPSR is unchanged.
        DUET_CHECK(cpu.pc() == kArmPc + 20u);
    }

    // SPSR immediate form and ARM7TDMI flags-only write.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setMode(cpu, ProcessorMode::Fiq);
        setArmState(cpu, kArmPc);
        cpu.setSpsr(0x0000001Fu);
        // SPSR_f, #ROR(0x0A, 4) = #0xA0000000.
        bus.write32(kArmPc, armMsrImm(0xEu, true, 0x8u, 2u, 0x0Au));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0xA000001Fu);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        // Unallocated bit 27 is refused in SPSR writes on ARM7TDMI.
        const std::uint32_t before = cpu.spsr();
        bus.write32(cpu.pc(), armMsrImm(0xEu, true, 0x8u, 4u, 0x08u));  // 0x08000000
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.spsr() == before);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
    }

    // MSR SPSR in User and System modes also completes (UNPREDICTABLE on
    // hardware) and updates the hidden storage without touching CPSR or any
    // real exception mode's SPSR.
    for (const ProcessorMode mode : {ProcessorMode::User, ProcessorMode::System}) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        // Give IRQ its own SPSR to prove the hidden slot does not alias it.
        setMode(cpu, ProcessorMode::Irq);
        cpu.setSpsr(0x50000012u);
        setMode(cpu, mode);
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xF0000013u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, true, 0x9u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.mode() == mode);

        // MRS SPSR reads the value just written.
        cpu.setReg(3u, 0u);
        bus.write32(kArmPc + 4u, armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xF0000013u);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);

        // Invalid mode fields are stored as written rather than refused.
        cpu.setReg(1u, 0x00000014u);
        bus.write32(kArmPc + 8u, armMsrReg(0xEu, true, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 12u);
        cpu.setReg(3u, 0u);
        bus.write32(kArmPc + 12u, armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xF0000014u);

        setMode(cpu, ProcessorMode::Irq);
        DUET_CHECK(cpu.spsr() == 0x50000012u);
    }
}

// Regression for the real ARM7/ARM9 BIOS startup sequence: after clearing lr
// the BIOS executes "MSR SPSR_fsxc, lr" with lr == 0 while SPSR is zero.
// Refusing the invalid resulting mode froze both CPUs at that instruction and
// blocked firmware boot entirely.
void testArmPsrTransferBiosClearSpsrRegression() {
    for (const CpuModel model : {CpuModel::Arm946eS, CpuModel::Arm7Tdmi}) {
        Cpu cpu(model);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0u);
        DUET_CHECK(cpu.spsr() == 0u);
        bus.write32(kArmPc, armMsrReg(0xEu, true, 0xFu, 14u));  // E16FF00E
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0u);
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x13u)));
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        bus.write32(kArmPc + 4u, armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0u);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
    }
}

// Regression for Pokemon HeartGold's ARM9 context-switch tail, which executes
// in System mode and saves SPSR even though System mode has no architectural
// SPSR. Before the fix, MRS r2, SPSR returned Unimplemented and froze the CPU.
void testArmPsrTransferSystemModeContextSwitchRegression() {
    for (const CpuModel model : {CpuModel::Arm946eS, CpuModel::Arm7Tdmi}) {
        Cpu cpu(model);
        TestBus bus;
        constexpr std::uint32_t kCode = 0x020D330Cu;
        constexpr std::uint32_t kTcb = 0x021E1950u;
        constexpr std::uint32_t kReturn = 0x020E1740u;
        setMode(cpu, ProcessorMode::System);
        setArmState(cpu, kCode);
        cpu.setCpsr(0x6000009Fu);  // Z, C, I, System mode, ARM state.
        cpu.setReg(0u, 0xA000001Fu);  // Target CPSR for MSR CPSR_fsxc: N, C, System.
        cpu.setReg(1u, kTcb);
        cpu.setReg(2u, 0x12345678u);  // Poison for MRS r2, SPSR.
        cpu.setReg(13u, 0xDEADBEEFu);
        cpu.setReg(14u, kReturn);

        // STR r13,[r1,#0x38]; STR r14,[r1,#0x3C]; MRS r2,SPSR;
        // STR r2,[r1,#0x7C]; MSR CPSR_fsxc,r0; BX lr.
        bus.write32(kCode + 0x00u, 0xE581D038u);
        bus.write32(kCode + 0x04u, 0xE581E03Cu);
        bus.write32(kCode + 0x08u, 0xE14F2000u);
        bus.write32(kCode + 0x0Cu, 0xE581207Cu);
        bus.write32(kCode + 0x10u, armMsrReg(0xEu, false, 0xFu, 0u));
        bus.write32(kCode + 0x14u, armBx(0xEu, 14u));

        for (int i = 0; i < 5; ++i) {
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kCode + static_cast<std::uint32_t>(i + 1) * 4u);
        }
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // BX lr
        DUET_CHECK(cpu.pc() == kReturn);
        DUET_CHECK(cpu.mode() == ProcessorMode::System);
        DUET_CHECK(cpu.cpsr() == 0xA000001Fu);

        std::uint32_t stored = 0u;
        DUET_CHECK(bus.read32(model, kTcb + 0x38u, stored) && stored == 0xDEADBEEFu);
        DUET_CHECK(bus.read32(model, kTcb + 0x3Cu, stored) && stored == kReturn);
        // The hidden User/System SPSR value is deterministic (seeded to System
        // mode) and must be stored in the context's saved-PSR slot.
        DUET_CHECK(bus.read32(model, kTcb + 0x7Cu, stored) && stored == 0x0000001Fu);
    }
}

// ---------------------------------------------------------------------------
// Thumb instruction tests.
// ---------------------------------------------------------------------------

void testThumbFormat1Shifts() {
    struct ShiftCase {
        std::uint32_t op;
        std::uint32_t value;
        std::uint32_t offset5;
        bool carryIn;
        std::uint32_t expected;
        bool carryOut;
        bool n;
        bool z;
        const char* name;
    };

    static const ShiftCase cases[] = {
        {0u, 0x80000001u, 0u, true, 0x80000001u, true, true, false, "LSL #0 keeps C"},
        {0u, 0x00000000u, 0u, true, 0x00000000u, true, false, true, "LSL #0 zero keeps C"},
        {0u, 0x80000001u, 1u, false, 0x00000002u, true, false, false, "LSL #1"},
        {0u, 0x00000003u, 31u, false, 0x80000000u, true, true, false, "LSL #31"},
        {0u, 0x00000001u, 31u, false, 0x80000000u, false, true, false, "LSL #31 carry clear"},
        {1u, 0x00000003u, 1u, false, 0x00000001u, true, false, false, "LSR #1"},
        {1u, 0x80000000u, 0u, false, 0x00000000u, true, false, true, "LSR #32"},
        {1u, 0x7FFFFFFFu, 0u, true, 0x00000000u, false, false, true, "LSR #32 carry clear"},
        {2u, 0x80000001u, 1u, false, 0xC0000000u, true, true, false, "ASR #1"},
        {2u, 0x80000000u, 0u, false, 0xFFFFFFFFu, true, true, false, "ASR #32 negative"},
        {2u, 0x7FFFFFFFu, 0u, true, 0x00000000u, false, false, true, "ASR #32 positive"},
    };

    for (const ShiftCase& testCase : cases) {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(1u, testCase.value);
        cpu.setReg(2u, 0xAAAA5555u);
        cpu.setReg(0u, 0xDEADBEEFu);
        cpu.setReg(8u, 0x12345678u);
        setFlags(cpu, !testCase.n, !testCase.z, testCase.carryIn, true);
        bus.write16(kThumbPc, thumbShiftImm(testCase.op, 0u, 1u, testCase.offset5));

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == testCase.expected);
        DUET_CHECK(cpu.reg(1u) == testCase.value);
        DUET_CHECK(cpu.reg(2u) == 0xAAAA5555u);
        DUET_CHECK(cpu.reg(8u) == 0x12345678u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        expectFlags(cpu, testCase.n, testCase.z, testCase.carryOut, true);
    }

    // Rd may alias Rs.
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setThumbState(cpu, kThumbPc);
    cpu.setReg(4u, 0x00000001u);
    setFlags(cpu, false, false, false, false);
    bus.write16(kThumbPc, thumbShiftImm(0u, 4u, 4u, 4u));  // LSL r4, r4, #4
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(4u) == 0x00000010u);
    expectFlags(cpu, false, false, false, false);
    DUET_CHECK(cpu.pc() == kThumbPc + 2u);
}

void checkThumbAddSub(bool immediate, bool subtract, std::uint32_t operand3,
                      std::uint32_t rsValue, std::uint32_t operandRegisterValue,
                      std::uint32_t expected, bool n, bool z, bool c, bool v) {
    Cpu cpu(CpuModel::Arm7Tdmi);
    TestBus bus;
    setThumbState(cpu, kThumbPc);
    cpu.setReg(1u, rsValue);
    cpu.setReg(3u, operandRegisterValue);
    cpu.setReg(0u, 0xDEADBEEFu);
    setFlags(cpu, !n, !z, !c, !v);
    bus.write16(kThumbPc, thumbAddSub(immediate, subtract, operand3, 1u, 0u));

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(0u) == expected);
    DUET_CHECK(cpu.reg(1u) == rsValue);
    DUET_CHECK(cpu.pc() == kThumbPc + 2u);
    expectFlags(cpu, n, z, c, v);
}

void testThumbFormat2AddSub() {
    // ADD Rd, Rs, Rn / ADD Rd, Rs, #imm3.
    checkThumbAddSub(false, false, 3u, 5u, 7u, 12u, false, false, false, false);
    checkThumbAddSub(true, false, 7u, 0xFFFFFFFFu, 0u, 6u, false, false, true, false);
    checkThumbAddSub(false, false, 3u, 0x7FFFFFFFu, 1u, 0x80000000u, true, false, false, true);
    checkThumbAddSub(true, false, 1u, 0xFFFFFFFFu, 0u, 0u, false, true, true, false);
    checkThumbAddSub(true, false, 7u, 0u, 0u, 7u, false, false, false, false);

    // SUB Rd, Rs, Rn / SUB Rd, Rs, #imm3.
    checkThumbAddSub(false, true, 3u, 3u, 10u, 0xFFFFFFF9u, true, false, false, false);
    checkThumbAddSub(false, true, 3u, 10u, 3u, 7u, false, false, true, false);
    checkThumbAddSub(true, true, 5u, 5u, 0u, 0u, false, true, true, false);
    checkThumbAddSub(true, true, 7u, 3u, 0u, 0xFFFFFFFCu, true, false, false, false);
    checkThumbAddSub(true, true, 1u, 0x80000000u, 0u, 0x7FFFFFFFu, false, false, true, true);
    checkThumbAddSub(true, true, 7u, 0u, 0u, 0xFFFFFFF9u, true, false, false, false);

    // Rd == Rs is allowed.
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setThumbState(cpu, kThumbPc);
    cpu.setReg(2u, 100u);
    cpu.setReg(3u, 23u);
    bus.write16(kThumbPc, thumbAddSub(false, false, 3u, 2u, 2u));  // ADD r2, r2, r3
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(2u) == 123u);
    DUET_CHECK(cpu.pc() == kThumbPc + 2u);
}

struct ThumbImmOpCase {
    std::uint32_t op;
    std::uint32_t rdValue;
    std::uint32_t imm8;
    bool carryIn;
    bool initialV;
    std::uint32_t expectedRd;
    bool n;
    bool z;
    bool c;
    bool v;
    const char* name;
};

void runThumbImmOpCase(const ThumbImmOpCase& testCase) {
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setThumbState(cpu, kThumbPc);
    cpu.setReg(2u, testCase.rdValue);
    cpu.setReg(3u, 0xAAAA5555u);
    setFlags(cpu, !testCase.n, !testCase.z, testCase.carryIn, testCase.initialV);
    bus.write16(kThumbPc, thumbImmOp(testCase.op, 2u, testCase.imm8));

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(2u) == testCase.expectedRd);
    DUET_CHECK(cpu.reg(3u) == 0xAAAA5555u);
    DUET_CHECK(cpu.pc() == kThumbPc + 2u);
    expectFlags(cpu, testCase.n, testCase.z, testCase.c, testCase.v);
}

void testThumbFormat3ImmediateOps() {
    // MOV: N/Z update, C and V are preserved.
    runThumbImmOpCase({0u, 0xDEADBEEFu, 0x00u, true, true, 0x00000000u, false, true, true, true, "MOV #0"});
    runThumbImmOpCase({0u, 0xDEADBEEFu, 0xFFu, false, false, 0x000000FFu, false, false, false, false, "MOV #0xFF"});
    runThumbImmOpCase({0u, 0x00000000u, 0x80u, true, false, 0x00000080u, false, false, true, false, "MOV #0x80"});

    // CMP: only flags change.
    runThumbImmOpCase({1u, 5u, 7u, false, false, 5u, true, false, false, false, "CMP borrow"});
    runThumbImmOpCase({1u, 7u, 7u, false, false, 7u, false, true, true, false, "CMP equal"});
    runThumbImmOpCase({1u, 0x80000000u, 1u, false, false, 0x80000000u, false, false, true, true, "CMP overflow"});
    runThumbImmOpCase({1u, 0xFFFFFFFFu, 0xFFFFFFFFu & 0xFFu, false, false, 0xFFFFFFFFu, true, false, true, false, "CMP wrap"});

    // ADD: result and all flags update.
    runThumbImmOpCase({2u, 0xFFFFFFF0u, 0x20u, false, false, 0x00000010u, false, false, true, false, "ADD carry"});
    runThumbImmOpCase({2u, 0x7FFFFFFFu, 1u, false, false, 0x80000000u, true, false, false, true, "ADD overflow"});
    runThumbImmOpCase({2u, 0u, 0u, false, true, 0u, false, true, false, false, "ADD zero"});

    // SUB: result and all flags update.
    runThumbImmOpCase({3u, 3u, 10u, false, false, 0xFFFFFFF9u, true, false, false, false, "SUB borrow"});
    runThumbImmOpCase({3u, 10u, 3u, false, true, 7u, false, false, true, false, "SUB"});
    runThumbImmOpCase({3u, 0x80000000u, 1u, false, false, 0x7FFFFFFFu, false, false, true, true, "SUB overflow"});
    runThumbImmOpCase({3u, 0u, 0u, false, false, 0u, false, true, true, false, "SUB zero"});
}

struct ThumbAluCase {
    std::uint32_t op;
    std::uint32_t rdValue;
    std::uint32_t rsValue;
    bool carryIn;
    std::uint32_t expected;
    bool n;
    bool z;
    bool c;
    bool v;
    bool initialV;
    bool writesResult;
    const char* name;
};

void runThumbAluCase(const ThumbAluCase& testCase) {
    Cpu cpu(CpuModel::Arm7Tdmi);
    TestBus bus;
    setThumbState(cpu, kThumbPc);
    cpu.setReg(1u, testCase.rdValue);
    cpu.setReg(2u, testCase.rsValue);
    cpu.setReg(3u, 0xAAAA5555u);
    setFlags(cpu, !testCase.n, !testCase.z, testCase.carryIn, testCase.initialV);
    bus.write16(kThumbPc, thumbAlu(testCase.op, 1u, 2u));

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.reg(1u) == (testCase.writesResult ? testCase.expected : testCase.rdValue));
    DUET_CHECK(cpu.reg(2u) == testCase.rsValue);
    DUET_CHECK(cpu.reg(3u) == 0xAAAA5555u);
    DUET_CHECK(cpu.pc() == kThumbPc + 2u);
    expectFlags(cpu, testCase.n, testCase.z, testCase.c, testCase.v);
}

void testThumbFormat4Alu() {
    static const ThumbAluCase cases[] = {
        {0u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0x00F000F0u, false, false, true, true, true, true, "AND"},
        {0u, 0x000000F0u, 0x0000000Fu, false, 0x00000000u, false, true, false, false, false, true, "AND zero"},
        {1u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0xFF00FF00u, true, false, true, true, true, true, "EOR"},
        {2u, 0x80000001u, 0x00000001u, false, 0x00000002u, false, false, true, false, false, true, "LSL reg"},
        {2u, 0xFFFFFFFFu, 0x00000021u, false, 0x00000000u, false, true, false, false, false, true, "LSL >= 32"},
        {2u, 0x80000000u, 0x00000100u, false, 0x80000000u, true, false, false, false, false, true, "LSL by 0 after mask"},
        {3u, 0x80000000u, 0x00000020u, false, 0x00000000u, false, true, true, false, false, true, "LSR 32"},
        {3u, 0x80000001u, 0x00000001u, false, 0x40000000u, false, false, true, false, false, true, "LSR reg"},
        {4u, 0x80000000u, 0x00000020u, false, 0xFFFFFFFFu, true, false, true, false, false, true, "ASR 32"},
        {4u, 0x7FFFFFFFu, 0x000000FFu, true, 0x00000000u, false, true, false, false, false, true, "ASR large"},
        {7u, 0x80000001u, 0x00000001u, false, 0xC0000000u, true, false, true, false, false, true, "ROR reg"},
        {7u, 0x00000001u, 0x00000000u, true, 0x00000001u, false, false, true, false, false, true, "ROR by 0 keeps C"},
        {7u, 0x80000001u, 0x00000020u, false, 0x80000001u, true, false, true, false, false, true, "ROR 32"},
        {5u, 0xFFFFFFFFu, 0x00000000u, true, 0x00000000u, false, true, true, false, false, true, "ADC"},
        {5u, 0x7FFFFFFFu, 0x00000000u, true, 0x80000000u, true, false, false, true, false, true, "ADC overflow"},
        {6u, 10u, 3u, true, 7u, false, false, true, false, false, true, "SBC"},
        {6u, 3u, 10u, false, 0xFFFFFFF8u, true, false, false, false, false, true, "SBC borrow"},
        {8u, 0x000000F0u, 0x0000000Fu, true, 0x00000000u, false, true, true, true, true, false, "TST"},
        {8u, 0x000000F0u, 0x000000F0u, false, 0x000000F0u, false, false, false, false, false, false, "TST nonzero"},
        {9u, 0x00001111u, 5u, false, 0xFFFFFFFBu, true, false, false, false, false, true, "NEG"},
        {9u, 0x00001111u, 0u, false, 0x00000000u, false, true, true, false, false, true, "NEG zero"},
        {9u, 0x00001111u, 0x80000000u, false, 0x80000000u, true, false, false, true, false, true, "NEG overflow"},
        {10u, 5u, 7u, false, 0xFFFFFFFEu, true, false, false, false, false, false, "CMP borrow"},
        {10u, 7u, 7u, false, 0x00000000u, false, true, true, false, false, false, "CMP equal"},
        {11u, 0xFFFFFFFFu, 1u, false, 0x00000000u, false, true, true, false, false, false, "CMN wrap"},
        {11u, 0x7FFFFFFFu, 1u, false, 0x80000000u, true, false, false, true, false, false, "CMN overflow"},
        {12u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0xFFF0FFF0u, true, false, true, true, true, true, "ORR"},
        {14u, 0xF0F0F0F0u, 0x0FF00FF0u, true, 0xF000F000u, true, false, true, true, true, true, "BIC"},
        {15u, 0x00000000u, 0x0FF00FF0u, true, 0xF00FF00Fu, true, false, true, true, true, true, "MVN"},
    };

    for (const ThumbAluCase& testCase : cases) {
        runThumbAluCase(testCase);
    }

    // MUL (opcode 13): Rd = Rd * Rs, sets N and Z only; C and V keep
    // their previous values on both models.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(1u, 7u);
        cpu.setReg(2u, 0xFFFFFFFDu);
        setFlags(cpu, false, false, true, true);
        bus.write16(kThumbPc, thumbAlu(13u, 1u, 2u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.reg(1u) == 0xFFFFFFEBu);
        DUET_CHECK(cpu.reg(2u) == 0xFFFFFFFDu);
        expectFlags(cpu, true, false, true, true);
    }
}

void testThumbFormat5HighRegisters() {
    {
        // MOV r8, r1 (source low, destination high), no flag changes.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(1u, 0x12345678u);
        cpu.setReg(8u, 0xAAAAAAAAu);
        setFlags(cpu, true, true, true, true);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbHi(2u, true, false, 1u, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(8u) == 0x12345678u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    {
        // ADD r9, r9, r1 with both high registers, no flag changes.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(9u, 0x00000100u);
        cpu.setReg(1u, 0x00000023u);
        setFlags(cpu, true, false, true, true);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbHi(0u, true, false, 1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(9u) == 0x00000123u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    {
        // ADD r0, r0, SP: high source register R13, low destination R0.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(0u, 0x00000010u);
        cpu.setReg(13u, 0x0300F000u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbHi(0u, false, true, 5u, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x0300F010u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    {
        // CMP r8, r9 sets arithmetic flags and never writes a register.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(8u, 5u);
        cpu.setReg(9u, 7u);
        setFlags(cpu, false, false, true, true);
        bus.write16(kThumbPc, thumbHi(1u, true, true, 1u, 0u));  // rs=9, rd=8
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(8u) == 5u);
        DUET_CHECK(cpu.reg(9u) == 7u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        expectFlags(cpu, true, false, false, false);
    }

    {
        // MOV r0, PC reads PC + 4 with bit 0 clear (bit 1 remains as-is).
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x2002u);
        bus.write16(0x2002u, thumbHi(2u, false, true, 7u, 0u));  // MOV r0, PC (rs=15)
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x2006u);
        DUET_CHECK(cpu.pc() == 0x2004u);
    }

    {
        // MOV PC, r2 branches to the target and does not execute as a normal
        // sequential instruction on top of the write.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(2u, 0x3001u);
        setFlags(cpu, true, false, true, false);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbHi(2u, true, false, 2u, 7u));  // MOV PC, r2
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x3000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == flags);
    }

    {
        // ADD PC, r0, r2 branches directly as well; reads of PC inside the
        // same instruction use PC + 4.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x2000u);
        cpu.setReg(2u, 0x00000100u);
        bus.write16(0x2000u, thumbHi(0u, true, false, 2u, 7u));  // ADD PC, PC, r2
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2104u);  // (0x2004 + 0x100) & ~1
        DUET_CHECK(cpu.isThumb());
    }

    {
        // Low-register ADD/MOV/CMP forms (H1 == H2 == 0) are not valid
        // high-register operations and are left unimplemented.
        for (std::uint32_t op = 0u; op <= 2u; ++op) {
            Cpu cpu(CpuModel::Arm946eS);
            TestBus bus;
            setThumbState(cpu, kThumbPc);
            const std::uint32_t flags = cpu.cpsr();
            bus.write16(kThumbPc, thumbHi(op, false, false, 2u, 1u));
            DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
            DUET_CHECK(cpu.pc() == kThumbPc);
            DUET_CHECK(cpu.reg(1u) == 0u);
            DUET_CHECK(cpu.cpsr() == flags);
        }
    }
}

void testThumbBxBlx() {
    {
        // BX to a low register holding an odd Thumb address stays in Thumb.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(3u, 0x3001u);
        cpu.setReg(9u, 0xAAAA5555u);
        bus.write16(kThumbPc, thumbBx(3u, false));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x3000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(9u) == 0xAAAA5555u);
        DUET_CHECK(cpu.reg(14u) == 0u);
    }

    {
        // BX via high register to an even address switches to ARM state.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(8u, 0x4000u);
        cpu.setReg(14u, 0xAAAA5555u);
        bus.write16(kThumbPc, thumbBx(0u, true));  // BX r8
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x4000u);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.reg(15u) == 0x4008u);

        bus.write32(0x4000u, armDpImm(13u, false, 0u, 0u, 0u, 0x55u));  // MOV r0, #0x55
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x55u);
        DUET_CHECK(cpu.pc() == 0x4004u);
    }

    {
        // BX r14 returns to an ARM caller when LR has bit 0 clear.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(14u, 0x1008u);
        bus.write16(kThumbPc, thumbBx(6u, true));  // rs = 6 | 8 = 14
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1008u);
        DUET_CHECK(!cpu.isThumb());
    }

    {
        // BX with non-zero SBZ bits is not implemented.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(3u, 0x3001u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, static_cast<std::uint16_t>(0x4701u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == flags);
    }

    {
        // BLX low register on ARM946E-S, target Thumb (odd): LR gets the
        // return address with bit 0 set, state stays Thumb.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(3u, 0x5001u);
        bus.write16(kThumbPc, thumbBlxReg(3u, false));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x5000u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == ((kThumbPc + 2u) | 1u));

        bus.write16(0x5000u, thumbImmOp(0u, 4u, 11u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 11u);
        DUET_CHECK(cpu.pc() == 0x5002u);
    }

    {
        // BLX high register on ARM946E-S, target ARM (even): LR has bit 0
        // set, T is cleared, and the target is word-aligned.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(9u, 0x6002u);
        bus.write16(kThumbPc, thumbBlxReg(1u, true));  // rs = 1 | 8 = 9
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x6000u);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == ((kThumbPc + 2u) | 1u));

        bus.write32(0x6000u, armBx(0xEu, 14u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.isThumb());
    }

    {
        // ARM7TDMI does not implement Thumb BLX register: the encoding is
        // UNDEFINED and takes the Undefined Instruction trap (Thumb
        // LR_und = instruction + 2, SPSR_und captures the T bit).
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(3u, 0x5001u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbBlxReg(3u, false));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
        DUET_CHECK(cpu.spsr() == flags);
        DUET_CHECK(cpu.cpsr() == ((flags & ~(kCpsrModeMask | kCpsrT)) | modeBits(0x1Bu) | kCpsrI));
        DUET_CHECK(cpu.reg(3u) == 0x5001u);
    }

    {
        // BLX PC is UNPREDICTABLE and treated as unimplemented; non-zero SBZ
        // bits are also rejected on ARM946E-S.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbBlxReg(7u, true));  // rs = 15 (PC)
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);

        bus.write16(kThumbPc, static_cast<std::uint16_t>(0x4781u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);
    }
}

void testThumbLoadAddressAndSpAdjust() {
    {
        // ADR: PC base has bits 1:0 cleared before adding the scaled offset.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x2002u);
        cpu.setReg(0u, 0xDEADBEEFu);
        setFlags(cpu, true, true, true, true);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(0x2002u, thumbLoadAddress(false, 0u, 0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x2044u);  // ((0x2002 + 4) & ~3) + 0x40
        DUET_CHECK(cpu.pc() == 0x2004u);
        DUET_CHECK(cpu.cpsr() == flags);
    }

    {
        // Word-aligned PC base and maximum offset.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x2000u);
        bus.write16(0x2000u, thumbLoadAddress(false, 5u, 0xFFu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(5u) == 0x2004u + (0xFFu << 2));
        DUET_CHECK(cpu.pc() == 0x2002u);
    }

    {
        // ADD Rd, SP, #imm8<<2 uses the current mode's stack pointer.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(13u, 0x0300F000u);
        bus.write16(kThumbPc, thumbLoadAddress(true, 3u, 0x20u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0x0300F080u);
        DUET_CHECK(cpu.reg(13u) == 0x0300F000u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
    }

    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        setFlags(cpu, true, true, true, true);
        const std::uint32_t flags = cpu.cpsr();

        cpu.setReg(13u, 0x0300F000u);
        bus.write16(kThumbPc, thumbSpAdjust(false, 0x10u));  // ADD SP, #0x40
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(13u) == 0x0300F040u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.cpsr() == flags);

        bus.write16(cpu.pc(), thumbSpAdjust(true, 0x7Fu));  // SUB SP, #0x1FC
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(13u) == 0x0300EE44u);
        DUET_CHECK(cpu.pc() == kThumbPc + 4u);
        DUET_CHECK(cpu.cpsr() == flags);

        // No flags are set even when the address wraps around zero.
        cpu.setReg(13u, 0x00000004u);
        bus.write16(cpu.pc(), thumbSpAdjust(false, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(13u) == 0x00000008u);
        bus.write16(cpu.pc(), thumbSpAdjust(true, 0x7Fu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(13u) == 0xFFFFFE0Cu);
        DUET_CHECK(cpu.pc() == kThumbPc + 8u);
        DUET_CHECK(cpu.cpsr() == flags);
    }
}

void testThumbConditionalBranches() {
    for (std::uint32_t cond = 0u; cond <= 13u; ++cond) {
        for (std::uint32_t mask = 0u; mask < 16u; ++mask) {
            const bool n = ((mask >> 3) & 1u) != 0u;
            const bool z = ((mask >> 2) & 1u) != 0u;
            const bool c = ((mask >> 1) & 1u) != 0u;
            const bool v = (mask & 1u) != 0u;

            Cpu cpu(CpuModel::Arm7Tdmi);
            TestBus bus;
            setThumbState(cpu, kThumbPc);
            cpu.setCpsr((cpu.cpsr() & ~allFlags) | setFlagBits(n, z, c, v));
            cpu.setReg(0u, 0x1234u);
            bus.write16(kThumbPc, thumbCondBranch(cond, 0x10u));

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            const bool pass = expectedCondition(cond, n, z, c, v);
            const std::uint32_t expectedPc = pass ? (kThumbPc + 4u + 0x20u) : (kThumbPc + 2u);
            DUET_CHECK(cpu.pc() == expectedPc);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(cpu.reg(0u) == 0x1234u);
            DUET_CHECK(cpu.cpsr() == ((kCpsrT | static_cast<std::uint32_t>(ProcessorMode::Supervisor) |
                                       kCpsrI | kCpsrF) |
                                      setFlagBits(n, z, c, v)));
        }
    }

    {
        // Backward conditional branch: offset 0xF0 = -16 bytes, target is
        // (PC + 4) - 32.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x2100u);
        setFlags(cpu, false, true, false, false);  // Z set
        bus.write16(0x2100u, thumbCondBranch(0u, 0xF0u));  // BEQ
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2104u - 32u);
        DUET_CHECK(cpu.isThumb());
    }

    {
        // Condition 1110 is permanently undefined and takes the Undefined
        // Instruction trap. Condition 1111 is the SWI format and is covered
        // by the exception tests.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbCondBranch(14u, 0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
        DUET_CHECK(cpu.spsr() == flags);
        DUET_CHECK(cpu.cpsr() == ((flags & ~(kCpsrModeMask | kCpsrT)) | modeBits(0x1Bu) | kCpsrI));
    }
}

void testThumbBranchesAndLongCalls() {
    {
        // Unconditional branch forward and backward.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(14u, 0xAAAA5555u);
        bus.write16(kThumbPc, thumbBranch(0x100u));  // +0x200 bytes
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kThumbPc + 4u + 0x200u);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);

        // Largest positive offset: 0x3FF << 1 = +0x7FE.
        bus.write16(cpu.pc(), thumbBranch(0x3FFu));
        const std::uint32_t before = cpu.pc();
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == before + 4u + 0x7FEu);

        // Negative offsets: 0x400 -> -2048, 0x7FF -> -2.
        cpu.setPc(0x2100u);
        bus.write16(0x2100u, thumbBranch(0x400u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2100u + 4u - 0x800u);

        cpu.setPc(0x2100u);
        bus.write16(0x2100u, thumbBranch(0x7FFu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2102u);
    }

    {
        // BL pair forward. First half: LR = (0x1000 + 4) + (0x10 << 12).
        // Second half at 0x1002: target = LR + (0x20 << 1), LR = 0x1006 | 1.
        for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
            Cpu cpu(model);
            TestBus bus;
            setThumbState(cpu, 0x1000u);
            cpu.setReg(14u, 0xAAAA5555u);

            bus.write16(0x1000u, thumbLongFirst(0x10u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(14u) == 0x1000u + 4u + (0x10u << 12));
            DUET_CHECK(cpu.pc() == 0x1002u);
            DUET_CHECK(cpu.isThumb());

            bus.write16(0x1002u, thumbLongSecondBl(0x20u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == (0x1004u + (0x10u << 12) + (0x20u << 1)));
            DUET_CHECK(cpu.reg(14u) == ((0x1002u + 2u) | 1u));
            DUET_CHECK(cpu.isThumb());
        }
    }

    {
        // BL pair with a negative upper offset: the first half at 0x500000
        // with offset 0x400 (-1024) forms LR = 0x100004. The second half at
        // 0x500002 adds 0x3FF << 1, so the target is 0x100802.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, 0x500000u);
        bus.write16(0x500000u, thumbLongFirst(0x400u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(14u) == 0x100004u);
        DUET_CHECK(cpu.pc() == 0x500002u);

        bus.write16(0x500002u, thumbLongSecondBl(0x3FFu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x100802u);
        DUET_CHECK(cpu.reg(14u) == ((0x500002u + 2u) | 1u));
        DUET_CHECK(cpu.isThumb());
    }

    {
        // BLX pair on ARM946E-S: switches to ARM state, target word-aligned,
        // LR keeps the Thumb return address with bit 0 set.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, 0x1000u);
        // Target 0x2000: LR_first = 0x1004 + (1 << 12) = 0x2004;
        // second offset 0x3FE << 1 = 0x7FC gives 0x2800. Instead choose
        // offset 1<<12 -> 0x2004 then need -4: not possible with positive
        // offset, so target 0x2800.
        bus.write16(0x1000u, thumbLongFirst(0x1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(14u) == 0x2004u);
        DUET_CHECK(cpu.pc() == 0x1002u);

        bus.write16(0x1002u, thumbLongSecondBlx(0x3FEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2800u);
        DUET_CHECK(cpu.reg(14u) == ((0x1002u + 2u) | 1u));
        DUET_CHECK(!cpu.isThumb());

        bus.write32(0x2800u, armBx(0xEu, 14u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x1004u);
        DUET_CHECK(cpu.isThumb());
    }

    {
        // BLX pair with an even second-half offset. BLX requires bit 0 of
        // the second half to be zero; the target is then word-aligned.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, 0x1002u);
        // First half at 0x1002: LR = 0x1006 + 0 = 0x1006 (bit 1 set).
        bus.write16(0x1002u, thumbLongFirst(0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(14u) == 0x1006u);
        DUET_CHECK(cpu.pc() == 0x1004u);

        // Second half offset 0x7FE: target = (0x1006 + 0xFFC) & ~3 = 0x2000.
        bus.write16(0x1004u, thumbLongSecondBlx(0x7FEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2000u);
        DUET_CHECK(cpu.reg(14u) == ((0x1004u + 2u) | 1u));
        DUET_CHECK(!cpu.isThumb());
    }

    {
        // BLX second half with bit 0 set is UNDEFINED.
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, 0x1000u);
        bus.write16(0x1000u, thumbLongFirst(0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        const std::uint32_t lr = cpu.reg(14u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(0x1002u, static_cast<std::uint16_t>(thumbLongSecondBlx(0x10u) | 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == 0x1002u);
        DUET_CHECK(cpu.reg(14u) == lr);
        DUET_CHECK(cpu.cpsr() == flags);
        DUET_CHECK(cpu.isThumb());
    }

    {
        // ARM7TDMI does not implement BLX: the second half alone is
        // UNDEFINED and takes the Undefined Instruction trap (Thumb
        // LR_und = instruction + 2, SPSR_und captures the T bit).
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x1000u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(0x1000u, thumbLongSecondBlx(0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0x1000u + 2u);
        DUET_CHECK(cpu.spsr() == flags);
        DUET_CHECK(cpu.cpsr() == ((flags & ~(kCpsrModeMask | kCpsrT)) | modeBits(0x1Bu) | kCpsrI));

        // The first half is shared with BL and still works on ARM7TDMI.
        setThumbState(cpu, 0x1000u);
        bus.write16(0x1000u, thumbLongFirst(0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(14u) == 0x1000u + 4u + (0x10u << 12));
        DUET_CHECK(cpu.pc() == 0x1002u);
        DUET_CHECK(cpu.isThumb());
    }
}

void testThumbUnsupportedEncodings() {
    // Architecturally UNDEFINED encodings take the Undefined Instruction trap
    // (ARM9 high vector 0xFFFF0004, LR_und = instruction + 2, T cleared,
    // SPSR_und keeps the T bit).
    static const std::uint16_t undefinedCases[] = {
        0xB100u,  // Unallocated space after format 13
        0xB600u,  // Undefined encoding in the format 14 space
        0xB900u,  // Unallocated space above the POP half of format 14
        0xBE00u,  // Undefined encoding in the format 14 space (POP side)
        0xDE00u,  // Permanently undefined (format 16, condition 1110)
    };

    for (const std::uint16_t encoding : undefinedCases) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(0u, 0x12345678u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, encoding);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(0u) == 0x12345678u);
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
        DUET_CHECK(cpu.spsr() == flags);
        DUET_CHECK(cpu.cpsr() == ((flags & ~(kCpsrModeMask | kCpsrT)) | modeBits(0x1Bu) | kCpsrI));
    }

    // UNPREDICTABLE empty register lists are refused with Unimplemented and
    // leave all state untouched.
    static const std::uint16_t refusedCases[] = {
        0xB400u,  // PUSH with an empty register list
        0xBC00u,  // POP with an empty register list
        0xC000u,  // STMIA with an empty register list
        0xC800u,  // LDMIA with an empty register list
    };

    for (const std::uint16_t encoding : refusedCases) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(0u, 0x12345678u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, encoding);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.reg(0u) == 0x12345678u);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);
        DUET_CHECK(cpu.isThumb());
    }
}

void testThumbMultiply() {
    // Rd = Rd * Rs with N and Z updated and C and V preserved, on both
    // models.
    {
        struct MulCase {
            std::uint32_t rd;
            std::uint32_t rs;
            std::uint32_t expected;
            bool n;
            bool z;
        };
        static const MulCase cases[] = {
            {0xFFFFFFFFu, 2u, 0xFFFFFFFEu, true, false},
            {0x00010000u, 0x00010000u, 0x00000000u, false, true},
            {0u, 0x12345678u, 0x00000000u, false, true},
            {0x00000000u, 0x00000000u, 0x00000000u, false, true},
            {7u, 6u, 42u, false, false},
            {0x00000002u, 0x80000000u, 0x00000000u, false, true},
        };
        for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
            for (const MulCase& testCase : cases) {
                Cpu cpu(model);
                TestBus bus;
                setThumbState(cpu, kThumbPc);
                cpu.setReg(1u, testCase.rd);
                cpu.setReg(2u, testCase.rs);
                cpu.setReg(3u, 0xAAAAAAAAu);
                setFlags(cpu, !testCase.n, !testCase.z, true, false);
                bus.write16(kThumbPc, thumbAlu(13u, 1u, 2u));
                DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                DUET_CHECK(cpu.reg(1u) == testCase.expected);
                DUET_CHECK(cpu.reg(2u) == testCase.rs);
                DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);
                DUET_CHECK(cpu.pc() == kThumbPc + 2u);
                DUET_CHECK(cpu.isThumb());
                expectFlags(cpu, testCase.n, testCase.z, true, false);
            }
        }
    }

    // Rd == Rs is UNPREDICTABLE and refused on both models with no change.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(4u, 9u);
        setFlags(cpu, true, false, true, true);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbAlu(13u, 4u, 4u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.reg(4u) == 9u);
        DUET_CHECK(cpu.cpsr() == flags);
        DUET_CHECK(cpu.isThumb());
    }
}

// ---------------------------------------------------------------------------
// SWI and exception entry.
// ---------------------------------------------------------------------------

void testSwiException() {
    // ARM SWI from User mode: Supervisor ARM state, I set, F kept, SVC LR
    // and SPSR capture the return state, PC = model SWI vector. The 24-bit
    // comment field is ignored.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        const std::uint32_t vector =
            model == CpuModel::Arm946eS ? 0xFFFF0008u : 0x00000008u;
        Cpu cpu(model);
        TestBus bus;
        cpu.setSpsr(0x0000001Fu);  // Preload SVC SPSR: SWI must overwrite it.
        cpu.setCpsr(allFlags | kCpsrF | modeBits(0x10u));  // User, F set, ARM
        cpu.setPc(kArmPc);
        cpu.setReg(14u, 0x11111111u);  // User LR
        cpu.setReg(3u, 0xAAAAAAAAu);
        const std::uint32_t before = cpu.cpsr();

        bus.write32(kArmPc, armSwi(0xEu, 0xABCDEFu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == vector);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (allFlags | kCpsrI | kCpsrF | modeBits(0x13u)));
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == before);
        DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);

        // The vector handler returns with MOVS PC, LR, restoring the old
        // CPSR and resuming at the instruction after the SWI.
        bus.write32(vector, armDpReg(13u, true, 15u, 0u, 14u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.spsr() == 0u);             // No SPSR in User mode.
        DUET_CHECK(cpu.reg(14u) == 0x11111111u);  // User LR preserved.

        bus.write32(kArmPc + 4u, armDpImm(13u, false, 5u, 0u, 0u, 0x77u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(5u) == 0x77u);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
    }

    // Thumb SWI: LR_svc = pc + 2 (even), SPSR_svc captures the T bit, the
    // processor enters Supervisor ARM state, and the vector is model-specific.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        const std::uint32_t vector =
            model == CpuModel::Arm946eS ? 0xFFFF0008u : 0x00000008u;
        Cpu cpu(model);
        TestBus bus;
        cpu.setCpsr(kCpsrN | kCpsrT | kCpsrI | modeBits(0x10u));  // User, Thumb, F clear
        cpu.setPc(kThumbPc);
        cpu.setReg(14u, 0x22222222u);
        const std::uint32_t before = cpu.cpsr();

        bus.write16(kThumbPc, thumbSwi(0x42u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == vector);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (kCpsrN | kCpsrI | modeBits(0x13u)));
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
        DUET_CHECK((cpu.reg(14u) & 1u) == 0u);
        DUET_CHECK(cpu.spsr() == before);

        // Exception return restores Thumb state and the User-mode CPSR.
        bus.write32(vector, armDpReg(13u, true, 15u, 0u, 14u));  // MOVS PC, LR
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.reg(14u) == 0x22222222u);

        bus.write16(kThumbPc + 2u, thumbImmOp(0u, 4u, 0x5Au));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 0x5Au);
        DUET_CHECK(cpu.pc() == kThumbPc + 4u);
    }

    // SWI from FIQ mode: the FIQ bank (including FIQ LR and R8) and the FIQ
    // SPSR are untouched, while Supervisor LR and SPSR capture the return
    // state and the CPSR records the FIQ origin.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(kCpsrF | modeBits(0x11u));  // FIQ, F set
        cpu.setPc(kArmPc);
        cpu.setReg(14u, 0x33333333u);  // FIQ LR
        cpu.setReg(8u, 0x88888888u);   // Banked FIQ R8
        cpu.setSpsr(0x0000001Fu);      // FIQ SPSR
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armSwi(0xEu, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.reg(8u) == 0u);  // Supervisor R8, not the FIQ bank.
        DUET_CHECK(cpu.cpsr() == (kCpsrF | kCpsrI | modeBits(0x13u)));
        DUET_CHECK(cpu.spsr() == before);

        // Back in FIQ mode the bank and its SPSR are intact.
        cpu.setCpsr((cpu.cpsr() & ~kCpsrModeMask) | modeBits(0x11u));
        DUET_CHECK(cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(cpu.reg(14u) == 0x33333333u);
        DUET_CHECK(cpu.reg(8u) == 0x88888888u);
        DUET_CHECK(cpu.spsr() == 0x0000001Fu);
    }

    // SWI from Supervisor mode overwrites LR_svc and SPSR_svc.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0x44444444u);
        cpu.setSpsr(0x0000001Fu);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armSwi(0xEu, 0x123456u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000008u);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == before);
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x13u)));

        // A second SWI taken at the vector moves LR_svc and SPSR_svc again.
        bus.write32(0x00000008u, armSwi(0xEu, 0xFFFFFFu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x00000008u);
        DUET_CHECK(cpu.reg(14u) == 0x0000000Cu);
        DUET_CHECK(cpu.spsr() == before);
    }

    // A failed condition makes the ARM SWI a NOP: no exception is taken.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        setFlags(cpu, false, false, false, false);  // Z clear: EQ fails
        cpu.setReg(14u, 0x44444444u);
        cpu.setSpsr(0x0000001Fu);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armSwi(0x0u, 0xABCDEFu));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.reg(14u) == 0x44444444u);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.spsr() == 0x0000001Fu);
    }

    // Condition 1111 in the SWI space (other than BLX immediate) is refused
    // without taking an exception.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0x44444444u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armSwi(0xFu, 0x123456u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.reg(14u) == 0x44444444u);
        DUET_CHECK(cpu.cpsr() == before);
    }

    // The Thumb permanently-undefined 0xDE** encoding takes the Undefined
    // Instruction trap, not the SWI vector: LR_und = instruction + 2, the
    // mode becomes Undefined, and SPSR_und captures the old CPSR with T set.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(14u, 0x44444444u);
        const std::uint32_t before = cpu.cpsr();
        bus.write16(kThumbPc, 0xDE00u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
        DUET_CHECK(cpu.spsr() == before);
        DUET_CHECK(cpu.cpsr() == ((before & ~(kCpsrModeMask | kCpsrT)) | modeBits(0x1Bu) | kCpsrI));
    }
}

void testInterworkingProgram() {
    // An ARM routine calls a Thumb routine through BLX immediate. The
    // Thumb routine saves its return address in r3, calls an ARM helper
    // through BLX register, returns to itself through BX LR, and finally
    // returns to the ARM caller through BX r3. Fetches are taken from the
    // same TestBus.
    //
    //   0x1000  ARM   MOV   r0, #5
    //   0x1004  ARM   BLX   0x2000            ; LR = 0x1008, T = 1
    //   0x1008  ARM   ADD   r0, r0, #1        ; reached on return -> 17
    //   0x100C  ARM   B     .
    //   0x2000  Thumb MOV   r3, LR            ; r3 = 0x1008
    //   0x2002  Thumb MOV   r1, #7
    //   0x2004  Thumb ADD   r0, r0, r1        ; r0 = 12
    //   0x2006  Thumb BLX   r2                ; r2 = 0x3000, LR = 0x2009
    //   0x2008  Thumb ADD   r0, #1            ; r0 = 15 (format 2 imm)
    //   0x200A  Thumb BX    r3                ; 0x1008 (ARM)
    //   0x3000  ARM   ADD   r0, r0, #2        ; r0 = 14
    //   0x3004  ARM   BX    LR                ; returns to 0x2008 (Thumb)
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    setArmState(cpu, 0x1000u);
    cpu.setReg(0u, 0u);
    cpu.setReg(2u, 0x3000u);  // Even target: BLX switches from Thumb to ARM.

    bus.write32(0x1000u, armDpImm(13u, false, 0u, 0u, 0u, 5u));          // MOV r0,#5
    bus.write32(0x1004u, armBlxImm(false, 0x3FDu));                      // BLX 0x2000
    bus.write32(0x1008u, armDpImm(4u, false, 0u, 0u, 0u, 1u));           // ADD r0,r0,#1
    bus.write32(0x100Cu, armBranch(0xEu, false, 0xFFFFFEu));             // B .

    bus.write16(0x2000u, thumbHi(2u, false, true, 6u, 3u));              // MOV r3, LR
    bus.write16(0x2002u, thumbImmOp(0u, 1u, 7u));                        // MOV r1,#7
    bus.write16(0x2004u, thumbAddSub(false, false, 1u, 0u, 0u));         // ADD r0,r0,r1
    bus.write16(0x2006u, thumbBlxReg(2u, false));                        // BLX r2
    bus.write16(0x2008u, thumbAddSub(true, false, 1u, 0u, 0u));          // ADD r0,#1
    bus.write16(0x200Au, thumbBx(3u, false));                            // BX r3

    bus.write32(0x3000u, armDpImm(4u, false, 0u, 0u, 0u, 2u));           // ADD r0,r0,#2
    bus.write32(0x3004u, armBx(0xEu, 14u));                              // BX LR

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // MOV r0,#5
    DUET_CHECK(cpu.reg(0u) == 5u);
    DUET_CHECK(cpu.pc() == 0x1004u);
    DUET_CHECK(!cpu.isThumb());

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // BLX 0x2000
    DUET_CHECK(cpu.pc() == 0x2000u);
    DUET_CHECK(cpu.isThumb());
    DUET_CHECK(cpu.reg(14u) == 0x1008u);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // MOV r3, LR
    DUET_CHECK(cpu.reg(3u) == 0x1008u);
    DUET_CHECK(cpu.pc() == 0x2002u);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // MOV r1,#7
    DUET_CHECK(cpu.reg(1u) == 7u);
    DUET_CHECK(cpu.pc() == 0x2004u);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // ADD r0,r0,r1
    DUET_CHECK(cpu.reg(0u) == 12u);
    DUET_CHECK(cpu.pc() == 0x2006u);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // BLX r2 -> 0x3000 ARM
    DUET_CHECK(cpu.pc() == 0x3000u);
    DUET_CHECK(!cpu.isThumb());
    DUET_CHECK(cpu.reg(14u) == 0x2009u);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // ADD r0,r0,#2
    DUET_CHECK(cpu.reg(0u) == 14u);
    DUET_CHECK(cpu.pc() == 0x3004u);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // BX LR -> 0x2008 Thumb
    DUET_CHECK(cpu.pc() == 0x2008u);
    DUET_CHECK(cpu.isThumb());

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // ADD r0,#1
    DUET_CHECK(cpu.reg(0u) == 15u);
    DUET_CHECK(cpu.pc() == 0x200Au);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // BX r3 -> 0x1008 ARM
    DUET_CHECK(cpu.pc() == 0x1008u);
    DUET_CHECK(!cpu.isThumb());

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // ADD r0,r0,#1
    DUET_CHECK(cpu.reg(0u) == 16u);
    DUET_CHECK(cpu.pc() == 0x100Cu);

    DUET_CHECK(cpu.step(bus) == StepResult::Ok);  // B . (to self)
    DUET_CHECK(cpu.pc() == 0x100Cu);
    DUET_CHECK(cpu.reg(0u) == 16u);
}

// ---------------------------------------------------------------------------
// Milestone 4: ARM946E-S CP15, undefined instructions, and interrupt entry.
// ---------------------------------------------------------------------------

struct PureSnapshot {
    std::uint32_t pc = 0u;
    std::uint32_t cpsr = 0u;
    std::array<std::uint32_t, 16> regs{};
};

PureSnapshot capture(const Cpu& cpu) {
    PureSnapshot s;
    s.pc = cpu.pc();
    s.cpsr = cpu.cpsr();
    for (std::uint8_t i = 0u; i < 16u; ++i) {
        s.regs[i] = cpu.reg(i);
    }
    return s;
}

void expectPureUnchanged(const Cpu& cpu, const PureSnapshot& s) {
    DUET_CHECK(cpu.pc() == s.pc);
    DUET_CHECK(cpu.cpsr() == s.cpsr);
    for (std::uint8_t i = 0u; i < 16u; ++i) {
        DUET_CHECK(cpu.reg(i) == s.regs[i]);
    }
}

// CPSR after exception entry: mode switched, T cleared, I set, F set for FIQ
// and preserved for every other exception, condition flags preserved.
std::uint32_t entryCpsr(std::uint32_t oldCpsr, ProcessorMode mode) {
    std::uint32_t value = (oldCpsr & ~(kCpsrModeMask | kCpsrT | kCpsrI | kCpsrF)) |
                          static_cast<std::uint32_t>(mode) | kCpsrI;
    if (mode == ProcessorMode::Fiq) {
        value |= kCpsrF;
    } else {
        value |= oldCpsr & kCpsrF;
    }
    return value;
}

// Checks a taken exception entry against the pre-exception snapshot: target
// mode, ARM state, vector, LR_<mode> = returnAddress, SPSR_<mode> = old CPSR,
// CPSR per entryCpsr, and the shared low registers unchanged. For FIQ entry
// only R0-R7 are shared with the interrupted mode; the FIQ bank is checked
// separately by the caller. Interrupting FIQ mode with another exception
// likewise only shares R0-R7, which the caller selects by passing
// sharedRegs = 8 (0 selects the default for the target mode).
void expectEntry(const Cpu& cpu, const PureSnapshot& before, ProcessorMode mode,
                 std::uint32_t vector, std::uint32_t returnAddress,
                 std::uint8_t sharedRegs = 0u) {
    DUET_CHECK(cpu.mode() == mode);
    DUET_CHECK(!cpu.isThumb());
    DUET_CHECK(cpu.pc() == vector);
    DUET_CHECK(cpu.cpsr() == entryCpsr(before.cpsr, mode));
    DUET_CHECK(cpu.reg(14u) == returnAddress);
    DUET_CHECK(cpu.spsr() == before.cpsr);
    const std::uint8_t sharedCount =
        sharedRegs != 0u ? sharedRegs : (mode == ProcessorMode::Fiq ? 8u : 13u);
    for (std::uint8_t i = 0u; i < sharedCount; ++i) {
        DUET_CHECK(cpu.reg(i) == before.regs[i]);
    }
}

// Exception vector address under the reset CP15 state: ARM7TDMI always uses
// the low vectors; ARM946E-S resets with c1.V = 1 and uses the high vectors.
std::uint32_t resetVector(CpuModel model, std::uint32_t offset) {
    return (model == CpuModel::Arm946eS ? 0xFFFF0000u : 0x00000000u) + offset;
}

// CP15 test programs live well above the reset TCM windows (ITCM covers
// 0x00000000-0x00007FFF and DTCM 0x00000000-0x00003FFF at reset), so enabling
// TCMs in these tests never diverts the fetch stream into the TCM arrays.
constexpr std::uint32_t kCp15Code = 0x02000000u;

void runArmInstruction(Cpu& cpu, TestBus& bus, std::uint32_t instruction) {
    bus.write32(cpu.pc(), instruction);
    const std::uint32_t before = cpu.pc();
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    DUET_CHECK(cpu.pc() == before + 4u);
}

std::uint32_t readCp15(Cpu& cpu, TestBus& bus, std::uint32_t rd, std::uint32_t crn,
                       std::uint32_t crm, std::uint32_t opc2) {
    cpu.setReg(static_cast<std::uint8_t>(rd), 0xDEADBEEFu);
    runArmInstruction(cpu, bus, duet::test::mrcP15(rd, crn, crm, opc2));
    return cpu.reg(static_cast<std::uint8_t>(rd));
}

void writeCp15(Cpu& cpu, TestBus& bus, std::uint32_t rd, std::uint32_t crn, std::uint32_t crm,
               std::uint32_t opc2, std::uint32_t value) {
    cpu.setReg(static_cast<std::uint8_t>(rd), value);
    runArmInstruction(cpu, bus, duet::test::mcrP15(rd, crn, crm, opc2));
}

// A refused CP15 encoding (UNPREDICTABLE form or unimplemented register/op)
// returns Unimplemented and leaves every register, CPSR, and the PC unchanged.
void expectCp15Refused(Cpu& cpu, TestBus& bus, std::uint32_t instruction) {
    bus.write32(cpu.pc(), instruction);
    const PureSnapshot before = capture(cpu);
    DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
    expectPureUnchanged(cpu, before);
}

// An encoding that is UNDEFINED takes the Undefined Instruction exception.
void expectCp15Undefined(Cpu& cpu, TestBus& bus, std::uint32_t instruction, CpuModel model) {
    bus.write32(cpu.pc(), instruction);
    const PureSnapshot before = capture(cpu);
    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
    expectEntry(cpu, before, ProcessorMode::Undefined, resetVector(model, 0x04u), before.pc + 4u);
}

void testCp15EncodingGoldens() {
    DUET_CHECK((duet::test::mrcP15(0u, 0u, 0u, 0u) == 0xEE100F10u));
    DUET_CHECK((duet::test::mrcP15(1u, 1u, 0u, 0u) == 0xEE111F10u));
    DUET_CHECK((duet::test::mrcP15(2u, 0u, 0u, 1u) == 0xEE102F30u));
    DUET_CHECK((duet::test::mrcP15(3u, 1u, 0u, 0u) == 0xEE113F10u));
    DUET_CHECK((duet::test::mcrP15(0u, 1u, 0u, 0u) == 0xEE010F10u));
    DUET_CHECK((duet::test::mcrP15(0u, 7u, 5u, 0u) == 0xEE070F15u));
    DUET_CHECK((duet::test::mcrP15(0u, 7u, 6u, 0u) == 0xEE070F16u));
    // L = 0 (MCR), CRm = 6, opcode_2 = 1: invalidate D-cache line by MVA.
    DUET_CHECK((duet::test::mcrP15(0u, 7u, 6u, 1u) == 0xEE070F36u));
    DUET_CHECK((duet::test::mcrP15(0u, 7u, 10u, 4u) == 0xEE070F9Au));
    DUET_CHECK((duet::test::mcrP15(0u, 7u, 0u, 4u) == 0xEE070F90u));
    DUET_CHECK((duet::test::mcrP15(0u, 9u, 1u, 0u) == 0xEE090F11u));
    DUET_CHECK((duet::test::mcrP15(5u, 7u, 10u, 2u) == 0xEE075F5Au));
    // Condition and opcode_1 fields land in bits 31:28 and 23:21.
    DUET_CHECK((duet::test::mrcP15(4u, 0u, 0u, 0u, 0x0u) == 0x0E104F10u));
    DUET_CHECK((duet::test::mrcP15(0u, 0u, 0u, 0u, 0xEu, 3u) == 0xEE700F10u));
    DUET_CHECK((duet::test::coprocessorTransfer(0xEu, true, 0u, 3u, 1u, 10u, 0u, 0u) ==
                0xEE113A10u));
    // c15, c8, 2 legacy Wait For Interrupt encoding.
    DUET_CHECK((duet::test::mcrP15(0u, 15u, 8u, 2u) == 0xEE0F0F58u));
}

void testCp15PrivilegedAccess() {
    const ProcessorMode modes[] = {
        ProcessorMode::Supervisor, ProcessorMode::Irq,       ProcessorMode::Fiq,
        ProcessorMode::Abort,      ProcessorMode::Undefined, ProcessorMode::System,
    };

    std::size_t modeIndex = 0u;
    for (const ProcessorMode mode : modes) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        const std::uint32_t flags = (modeIndex % 2u == 0u) ? allFlags : 0u;
        const std::uint32_t modeCpsr =
            flags | kCpsrI | kCpsrF | modeBits(static_cast<std::uint32_t>(mode));
        cpu.setCpsr(modeCpsr);
        cpu.setPc(kCp15Code);
        if (mode != ProcessorMode::System) {
            cpu.setSpsr(allFlags | modeBits(0x13u));
        }
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            cpu.setReg(i, 0x100u + i);
        }
        cpu.setReg(1u, 0x22222222u);
        cpu.setReg(5u, 0xDEADBEEFu);
        cpu.setReg(6u, 0xDEADBEEFu);
        cpu.setReg(7u, 0xDEADBEEFu);

        // MRC p15,0,R5,c0,c0,0: main ID into R5 only.
        const std::uint32_t spsrBefore = cpu.spsr();
        bus.write32(cpu.pc(), duet::test::mrcP15(5u, 0u, 0u, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kCp15Code + 4u);
        DUET_CHECK(cpu.reg(5u) == 0x41059461u);
        DUET_CHECK(cpu.cpsr() == modeCpsr);
        DUET_CHECK(cpu.spsr() == spsrBefore);
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            if (i != 5u) {
                std::uint32_t expected = 0x100u + i;
                if (i == 1u) {
                    expected = 0x22222222u;
                } else if (i == 6u || i == 7u) {
                    expected = 0xDEADBEEFu;
                }
                DUET_CHECK(cpu.reg(i) == expected);
            }
        }

        // Cache type and TCM size registers.
        DUET_CHECK(readCp15(cpu, bus, 6u, 0u, 0u, 1u) == 0x0F0D2112u);
        DUET_CHECK(readCp15(cpu, bus, 7u, 0u, 0u, 2u) == 0x00140180u);

        // MCR writes the CP15 register and never modifies Rd.
        cpu.setReg(1u, 0x12345678u);
        writeCp15(cpu, bus, 1u, 13u, 0u, 1u, 0x12345678u);
        DUET_CHECK(cpu.reg(1u) == 0x12345678u);
        DUET_CHECK(readCp15(cpu, bus, 2u, 13u, 0u, 1u) == 0x12345678u);
        // MRC reads the CP15 register and never modifies it: reading twice
        // returns the same value, and the source register is unaffected.
        cpu.setReg(3u, 0x33333333u);
        DUET_CHECK(readCp15(cpu, bus, 2u, 13u, 0u, 1u) == 0x12345678u);
        DUET_CHECK(cpu.reg(3u) == 0x33333333u);

        // c2 write then read: Rd keeps its value, flags/mode unchanged.
        cpu.setReg(1u, 0xA5A5A5A5u);
        writeCp15(cpu, bus, 1u, 2u, 0u, 0u, 0xA5u);
        DUET_CHECK(cpu.reg(1u) == 0xA5u);
        DUET_CHECK(readCp15(cpu, bus, 2u, 2u, 0u, 0u) == 0xA5u);
        DUET_CHECK(cpu.cpsr() == modeCpsr);

        ++modeIndex;
    }
}

void testCp15RegisterOperands() {
    // Every general-purpose register R0-R14 is a legal Rd for MRC, with all
    // flags set and all flags clear, writing only that register.
    for (const std::uint32_t flags : {allFlags, std::uint32_t{0u}}) {
        for (std::uint32_t rd = 0u; rd < 15u; ++rd) {
            Cpu cpu(CpuModel::Arm946eS);
            TestBus bus;
            cpu.setCpsr(flags | kCpsrI | modeBits(0x13u));
            cpu.setPc(kCp15Code);
            for (std::uint8_t i = 0u; i < 15u; ++i) {
                cpu.setReg(i, 0x5000u + i);
            }
            bus.write32(kCp15Code, duet::test::mrcP15(rd, 0u, 0u, 1u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kCp15Code + 4u);
            DUET_CHECK(cpu.cpsr() == (flags | kCpsrI | modeBits(0x13u)));
            for (std::uint8_t i = 0u; i < 15u; ++i) {
                if (i == rd) {
                    DUET_CHECK(cpu.reg(i) == 0x0F0D2112u);
                } else {
                    DUET_CHECK(cpu.reg(i) == static_cast<std::uint32_t>(0x5000u + i));
                }
            }
        }
    }

    // MCR: only bit 20 selects read vs write. With L = 0 the CP15 register is
    // written, while Rd and the flags are untouched even for Rd = R14.
    for (const std::uint32_t flags : {allFlags, std::uint32_t{0u}}) {
        for (const std::uint32_t rd : {0u, 7u, 13u, 14u}) {
            Cpu cpu(CpuModel::Arm946eS);
            TestBus bus;
            cpu.setCpsr(flags | kCpsrI | modeBits(0x13u));
            cpu.setPc(kCp15Code);
            for (std::uint8_t i = 0u; i < 15u; ++i) {
                cpu.setReg(i, 0x7000u + i);
            }
            const std::uint32_t value = 0x11110000u + rd;
            cpu.setReg(static_cast<std::uint8_t>(rd), value);
            bus.write32(kCp15Code, duet::test::mcrP15(rd, 13u, 1u, 1u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kCp15Code + 4u);
            DUET_CHECK(cpu.cpsr() == (flags | kCpsrI | modeBits(0x13u)));
            for (std::uint8_t i = 0u; i < 15u; ++i) {
                DUET_CHECK(cpu.reg(i) ==
                           (i == rd ? value : static_cast<std::uint32_t>(0x7000u + i)));
            }
            // Read back the instruction process ID: the MCR wrote it.
            DUET_CHECK(readCp15(cpu, bus, 13u, 13u, 1u, 1u) == value);
        }
    }
}

void testCp15ConditionAndUserMode() {
    // A failed condition makes a CP15 ARM instruction a NOP, privileged or not.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kArmPc);
        setFlags(cpu, false, false, false, false);  // Z clear: EQ fails.
        cpu.setReg(0u, 0xFFFFFFFFu);
        const PureSnapshot before = capture(cpu);
        bus.write32(kArmPc, duet::test::mrcP15(0u, 0u, 0u, 0u, 0x0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.reg(0u) == 0xFFFFFFFFu);
        DUET_CHECK(cpu.cpsr() == before.cpsr);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);

        bus.write32(kArmPc + 4u, duet::test::mcrP15(0u, 1u, 0u, 0u, 0x0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.cpsr() == before.cpsr);

        // EQ with Z set: the condition passes, but a CP15 MRC/MCR is only
        // accepted with condition AL. Every other passing condition is
        // refused as UNPREDICTABLE on both models, before the ARM7TDMI
        // no-CP15 check, leaving all state unchanged.
        setFlags(cpu, false, true, false, false);
        bus.write32(kArmPc + 8u, duet::test::mrcP15(0u, 0u, 0u, 0u, 0x0u));
        const PureSnapshot beforePass = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        expectPureUnchanged(cpu, beforePass);
    }

    // ARM7TDMI with condition AL: the encoding is UNDEFINED (no CP15) and
    // takes the Undefined Instruction exception.
    {
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, duet::test::mrcP15(0u, 0u, 0u, 0u));
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Undefined, 0x00000004u, kArmPc + 4u);
    }

    // ARM946E-S User mode: every CP15 access is UNDEFINED, not Unimplemented
    // and not silently executed. I is clear in the pre-exception User state
    // and F is tested both ways.
    const std::uint32_t cases[] = {
        duet::test::mrcP15(0u, 0u, 0u, 0u),
        duet::test::mrcP15(3u, 1u, 0u, 0u),
        duet::test::mcrP15(0u, 1u, 0u, 0u),
        duet::test::mcrP15(1u, 13u, 0u, 1u),
        duet::test::mcrP15(2u, 7u, 6u, 0u),
        duet::test::mrcP15(4u, 2u, 0u, 0u),
        duet::test::mrcP15(15u, 0u, 0u, 0u),  // rd = 15: UNDEFINED precedes the refusal.
        duet::test::mcrP15(15u, 1u, 0u, 0u),
    };

    for (const bool fiqMasked : {false, true}) {
        for (const std::uint32_t instruction : cases) {
            Cpu cpu(CpuModel::Arm946eS);
            TestBus bus;
            cpu.setCpsr(allFlags | (fiqMasked ? kCpsrF : 0u) | modeBits(0x10u));
            cpu.setPc(kArmPc);
            cpu.setReg(0u, 0xFFFFFFFFu);
            cpu.setReg(1u, 0xFFFFFFFFu);
            cpu.setReg(2u, 0xFFFFFFFFu);
            cpu.setReg(3u, 0xDEADBEEFu);
            cpu.setReg(4u, 0x44444444u);
            cpu.setReg(14u, 0x11111111u);  // User LR.
            bus.write32(kArmPc, instruction);
            const PureSnapshot before = capture(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectEntry(cpu, before, ProcessorMode::Undefined, 0xFFFF0004u, kArmPc + 4u);
            DUET_CHECK(cpu.reg(0u) == 0xFFFFFFFFu);
            DUET_CHECK(cpu.reg(3u) == 0xDEADBEEFu);
            DUET_CHECK((cpu.cpsr() & kCpsrI) != 0u);
            DUET_CHECK(((cpu.cpsr() & kCpsrF) != 0u) == fiqMasked);

            // The pre-exception User bank (SP/LR) is intact.
            setMode(cpu, ProcessorMode::User);
            DUET_CHECK(cpu.reg(14u) == 0x11111111u);
        }
    }

    // Precedence in User mode: a passing non-AL condition on a CP15 MRC/MCR is
    // refused as Unimplemented before the ARM7TDMI check and the privilege
    // check. With condition AL, User-mode CP15 (including rd = 15, covered
    // above) is UNDEFINED.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x10u));  // User, ARM; Z set so EQ passes.
        cpu.setPc(kArmPc);
        bus.write32(kArmPc, duet::test::mrcP15(0u, 0u, 0u, 0u, 0x0u));  // MRCEQ p15
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        expectPureUnchanged(cpu, before);
    }

    // A User-mode CP15 MCR that would be accepted in a privileged mode must
    // leave the CP15 register untouched: run it in User mode, then read c1
    // back from Supervisor mode and see the reset value.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(modeBits(0x10u));  // User, ARM, I clear.
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0xFFFFFFFFu);
        bus.write32(kArmPc, duet::test::mcrP15(0u, 1u, 0u, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(cpu.pc() == 0xFFFF0004u);

        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x00002078u);
        DUET_CHECK(readCp15(cpu, bus, 2u, 2u, 0u, 0u) == 0u);
    }
}

void testCp15Arm7Undefined() {
    // The ARM7TDMI has no CP15: every MRC/MCR p15 is UNDEFINED in every mode,
    // with low vectors and the standard Undefined mode entry state.
    const ProcessorMode modes[] = {
        ProcessorMode::Supervisor, ProcessorMode::System, ProcessorMode::User,
        ProcessorMode::Irq,        ProcessorMode::Fiq,    ProcessorMode::Abort,
        ProcessorMode::Undefined,
    };
    const std::uint32_t encodings[] = {
        duet::test::mrcP15(0u, 0u, 0u, 0u),
        duet::test::mcrP15(0u, 1u, 0u, 0u),
        duet::test::mrcP15(1u, 1u, 0u, 0u),
        duet::test::mcrP15(0u, 7u, 5u, 0u),
        duet::test::mrcP15(2u, 0u, 0u, 1u),
    };

    for (const ProcessorMode mode : modes) {
        for (const std::uint32_t instruction : encodings) {
            for (const bool fiqMasked : {false, true}) {
                Cpu cpu(CpuModel::Arm7Tdmi);
                TestBus bus;
                cpu.setCpsr(allFlags | (fiqMasked ? kCpsrF : 0u) |
                            modeBits(static_cast<std::uint32_t>(mode)));
                cpu.setPc(kArmPc);
                cpu.setReg(0u, 0xFFFFFFFFu);
                cpu.setReg(1u, 0xFFFFFFFFu);
                cpu.setReg(2u, 0x22222222u);
                bus.write32(kArmPc, instruction);
                const PureSnapshot before = capture(cpu);

                DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                expectEntry(cpu, before, ProcessorMode::Undefined, 0x00000004u, kArmPc + 4u);
                DUET_CHECK(cpu.reg(0u) == 0xFFFFFFFFu);
                DUET_CHECK(cpu.reg(2u) == 0x22222222u);
            }
        }
    }
}

void testCp15UndefinedEncodings() {
    // Coprocessors other than CP15 do not exist: MRC/MCR to them is UNDEFINED
    // on both models in privileged modes.
    const std::uint32_t otherCoprocessors[] = {0u, 1u, 8u, 10u, 14u};
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        for (const std::uint32_t cp : otherCoprocessors) {
            for (const bool read : {false, true}) {
                Cpu cpu(model);
                TestBus bus;
                setArmState(cpu, kArmPc);
                cpu.setReg(0u, 0xDEADBEEFu);
                cpu.setReg(3u, 0x33333333u);
                expectCp15Undefined(
                    cpu, bus,
                    duet::test::coprocessorTransfer(0xEu, read, 0u, 0u, 2u, cp, 0u, 0u), model);
                DUET_CHECK(cpu.reg(0u) == 0xDEADBEEFu);
                DUET_CHECK(cpu.reg(3u) == 0x33333333u);
            }
        }

        // CDP, LDC, STC, MCRR, MRRC and coprocessor-space words with bit 4
        // clear are not MRC/MCR and are UNDEFINED even when they name CP15.
        const std::uint32_t undefinedWords[] = {
            0xEE000F00u,  // CDP p15, 0, c0, c0, c0, 0
            0xED900F00u,  // LDC p15, c0, [r0]
            0xED800F00u,  // STC p15, c0, [r0]
            0xEC400F00u,  // MCRR p15, 0, r0, r0, c0
            0xEC500F00u,  // MRRC p15, 0, r0, r0, c0
            0xEE110E00u,  // MRC space with bit 4 clear (unallocated)
            0xEE110E10u,  // MRC with coprocessor number 14 (bit 4 set)
            0xEE000000u,  // all-zero coprocessor-space word
        };
        for (const std::uint32_t instruction : undefinedWords) {
            Cpu cpu(model);
            TestBus bus;
            setArmState(cpu, kArmPc);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(3u, 0x33333333u);
            expectCp15Undefined(cpu, bus, instruction, model);
            DUET_CHECK(cpu.reg(0u) == 0xDEADBEEFu);
            DUET_CHECK(cpu.reg(3u) == 0x33333333u);
        }
    }

    // Sanity: the same space on ARM946E-S SVC executes CP15 as expected.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        DUET_CHECK(readCp15(cpu, bus, 4u, 0u, 0u, 0u) == 0x41059461u);
    }
}

void testCp15RefusedRegisters() {
    // Every unimplemented or UNPREDICTABLE CP15 operand form returns
    // Unimplemented with no architectural state change, on both reads and
    // writes. After all refusals the implemented registers still hold their
    // reset values.
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    cpu.setCpsr(modeBits(0x13u));
    cpu.setPc(kCp15Code);
    cpu.setReg(0u, 0xCAFEBABEu);

    // Passing conditions other than AL are refused, including the
    // unconditional 0xF space.
    setFlags(cpu, true, true, true, true);  // Z set: EQ is true.
    expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 0u, 0u, 0u, 0xAu));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 1u, 0u, 0u, 0xAu));
    expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 0u, 0u, 0u, 0xFu));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 1u, 0u, 0u, 0xFu));

    // Rd = R15 is UNPREDICTABLE for both MRC and MCR, including cache and
    // TCM operations where it would act as an implicit operand.
    expectCp15Refused(cpu, bus, duet::test::mrcP15(15u, 0u, 0u, 0u));
    expectCp15Refused(cpu, bus, duet::test::mrcP15(15u, 1u, 0u, 0u));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(15u, 1u, 0u, 0u));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(15u, 7u, 5u, 0u));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(15u, 7u, 6u, 0u));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(15u, 7u, 10u, 1u));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(15u, 9u, 1u, 0u));
    expectCp15Refused(cpu, bus, duet::test::mcrP15(15u, 13u, 0u, 1u));

    // Only opcode_1 == 0 is implemented.
    for (const std::uint32_t opcode1 : {1u, 3u, 7u}) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 0u, 0u, 0u, 0xEu, opcode1));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 1u, 0u, 0u, 0xEu, opcode1));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 7u, 5u, 0u, 0xEu, opcode1));
    }

    // c0: writes are refused for every opcode_2; reads are refused for every
    // non-zero CRm.
    for (std::uint32_t opcode2 = 0u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 0u, 0u, opcode2));
    }
    for (std::uint32_t crm = 1u; crm < 16u; ++crm) {
        for (std::uint32_t opcode2 = 0u; opcode2 < 4u; ++opcode2) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 0u, crm, opcode2));
        }
    }

    // c1: CRm and opcode_2 must both be zero.
    for (const std::uint32_t crm : {1u, 15u}) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 1u, crm, 0u));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 1u, crm, 0u));
    }
    for (std::uint32_t opcode2 = 1u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 1u, 0u, opcode2));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 1u, 0u, opcode2));
    }

    // c2 / c3: CRm must be zero; opcode_2 is 0/1 for c2 and 0 for c3.
    for (const std::uint32_t crm : {1u, 15u}) {
        for (const std::uint32_t opcode2 : {0u, 1u}) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 2u, crm, opcode2));
            expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 2u, crm, opcode2));
        }
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 3u, crm, 0u));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 3u, crm, 0u));
    }
    for (std::uint32_t opcode2 = 2u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 2u, 0u, opcode2));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 2u, 0u, opcode2));
    }
    for (std::uint32_t opcode2 = 1u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 3u, 0u, opcode2));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 3u, 0u, opcode2));
    }

    // c5: CRm must be zero; opcode_2 is 0..3.
    for (const std::uint32_t crm : {1u, 15u}) {
        for (std::uint32_t opcode2 = 0u; opcode2 < 4u; ++opcode2) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 5u, crm, opcode2));
            expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 5u, crm, opcode2));
        }
    }
    for (std::uint32_t opcode2 = 4u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 5u, 0u, opcode2));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 5u, 0u, opcode2));
    }

    // c6: CRm is 0..7. Reads accept opcode_2 0 and 1; writes accept only 0.
    for (const std::uint32_t crm : {8u, 15u}) {
        for (const std::uint32_t opcode2 : {0u, 1u}) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 6u, crm, opcode2));
            expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 6u, crm, opcode2));
        }
    }
    for (std::uint32_t opcode2 = 2u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 6u, 0u, opcode2));
    }
    for (std::uint32_t opcode2 = 1u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 6u, 0u, opcode2));
    }

    // c9: only CRm == 1 (region register) with opcode_2 0 (DTCM) or 1 (ITCM)
    // exists; lockdown encodings are refused.
    for (const std::uint32_t crm : {0u, 2u, 15u}) {
        for (const std::uint32_t opcode2 : {0u, 1u}) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 9u, crm, opcode2));
            expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 9u, crm, opcode2));
        }
    }
    for (std::uint32_t opcode2 = 2u; opcode2 < 8u; ++opcode2) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 9u, 1u, opcode2));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 9u, 1u, opcode2));
    }

    // c13: opcode_2 must be 1; CRm is 0 (data) or 1 (instruction).
    for (std::uint32_t opcode2 = 0u; opcode2 < 8u; ++opcode2) {
        if (opcode2 == 1u) {
            continue;
        }
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 13u, 0u, opcode2));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 13u, 0u, opcode2));
    }
    for (std::uint32_t crm = 2u; crm < 16u; ++crm) {
        expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 13u, crm, 1u));
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 13u, crm, 1u));
    }

    // Unimplemented CRn values: 4, 8, 10, 11, 12, 14 (c15 is special).
    for (const std::uint32_t crn : {4u, 8u, 10u, 11u, 12u, 14u}) {
        for (std::uint32_t crm = 0u; crm < 16u; crm += 5u) {
            for (std::uint32_t opcode2 = 0u; opcode2 < 8u; opcode2 += 3u) {
                expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, crn, crm, opcode2));
                expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, crn, crm, opcode2));
            }
        }
    }

    // c15: every read is refused, and every write is refused except the one
    // legacy WFI encoding (c15, c8, 2) tested with the cache operations.
    for (std::uint32_t crm = 0u; crm < 16u; ++crm) {
        for (std::uint32_t opcode2 = 0u; opcode2 < 8u; ++opcode2) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 15u, crm, opcode2));
            if (!(crm == 8u && opcode2 == 2u)) {
                expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 15u, crm, opcode2));
            }
        }
    }

    // Nothing leaked into the implemented registers.
    DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x00002078u);
    DUET_CHECK(readCp15(cpu, bus, 2u, 2u, 0u, 0u) == 0u);
    DUET_CHECK(readCp15(cpu, bus, 2u, 2u, 0u, 1u) == 0u);
    DUET_CHECK(readCp15(cpu, bus, 3u, 3u, 0u, 0u) == 0u);
    for (std::uint32_t opcode2 = 0u; opcode2 < 4u; ++opcode2) {
        DUET_CHECK(readCp15(cpu, bus, 4u, 5u, 0u, opcode2) == 0u);
    }
    for (std::uint32_t crm = 0u; crm < 8u; ++crm) {
        DUET_CHECK(readCp15(cpu, bus, 5u, 6u, crm, 0u) == 0u);
        DUET_CHECK(readCp15(cpu, bus, 5u, 6u, crm, 1u) == 0u);
    }
    DUET_CHECK(readCp15(cpu, bus, 6u, 9u, 1u, 0u) == 0x0Au);
    DUET_CHECK(readCp15(cpu, bus, 7u, 9u, 1u, 1u) == 0x0Cu);
    DUET_CHECK(readCp15(cpu, bus, 8u, 13u, 0u, 1u) == 0u);
    DUET_CHECK(readCp15(cpu, bus, 9u, 13u, 1u, 1u) == 0u);
}

void testCp15RefusedCacheOps() {
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    cpu.setCpsr(modeBits(0x13u));
    cpu.setPc(kCp15Code);
    cpu.setReg(0u, 0x02100000u);

    // No c7 read operation exists.
    for (std::uint32_t crm = 0u; crm < 16u; ++crm) {
        for (std::uint32_t opcode2 = 0u; opcode2 < 8u; ++opcode2) {
            expectCp15Refused(cpu, bus, duet::test::mrcP15(0u, 7u, crm, opcode2));
        }
    }

    // Cache-operation encodings that are not implemented are refused.
    const std::pair<std::uint32_t, std::uint32_t> invalidOps[] = {
        {7u, 0u},  {10u, 0u}, {14u, 0u}, {5u, 2u},  {6u, 2u},  {10u, 3u},
        {11u, 0u}, {11u, 1u}, {13u, 0u}, {14u, 3u}, {5u, 4u},  {0u, 0u},
        {13u, 2u}, {15u, 1u}, {0u, 1u},  {5u, 3u},  {6u, 3u},  {13u, 3u},
        {10u, 5u}, {14u, 5u}, {0u, 5u},  {0u, 3u},  {6u, 5u},  {14u, 7u},
    };
    for (const auto& op : invalidOps) {
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 7u, op.first, op.second));
    }

    // Every implemented cache maintenance encoding is accepted; with caches
    // disabled they are inert. A range of operands covers unaligned MVAs,
    // out-of-range set/way selectors, and reserved bits.
    const std::pair<std::uint32_t, std::uint32_t> validOps[] = {
        {5u, 0u},  {5u, 1u},  {13u, 1u}, {6u, 0u},  {6u, 1u},  {10u, 1u},
        {14u, 1u}, {10u, 2u}, {14u, 2u}, {10u, 4u}, {0u, 4u},
    };
    const std::uint32_t operands[] = {0u, 0x02100000u, 0xFFFFFFFFu, 0x0000001Fu};
    for (const auto& op : validOps) {
        for (const std::uint32_t operand : operands) {
            cpu.setReg(0u, operand);
            runArmInstruction(cpu, bus, duet::test::mcrP15(0u, 7u, op.first, op.second));
            DUET_CHECK(cpu.reg(0u) == operand);
        }
    }

    // Legacy WFI (c15, c8, 2) is accepted as a NOP.
    cpu.setReg(0u, 0xDEADBEEFu);
    writeCp15(cpu, bus, 0u, 15u, 8u, 2u, 0u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x00002078u);
    DUET_CHECK(cpu.cpsr() == modeBits(0x13u));
}

void testCp15RegisterMasks() {
    Cpu cpu(CpuModel::Arm946eS);
    TestBus bus;
    cpu.setCpsr(modeBits(0x13u));
    cpu.setPc(kCp15Code);
    cpu.setReg(0u, 0xCAFEBABEu);

    // c1: reset value, write masks, and every writable bit individually.
    // Bits 3..6 read as one (SBO); all other bits outside the mask read zero.
    DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x00002078u);
    writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0xFFFFFFFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x000FF0FDu);
    writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0x00000000u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x00000078u);
    const std::uint32_t controlBits[] = {0u, 2u, 7u, 12u, 13u, 14u, 15u, 16u, 17u, 18u, 19u};
    for (const std::uint32_t bit : controlBits) {
        writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 1u << bit);
        DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == (((1u << bit) & 0x000FF085u) | 0x78u));
    }
    // Non-writable bits alone leave only the SBO bits set.
    writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0xFFFFF000u & ~0x000FF000u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 1u, 0u, 0u) == 0x00000078u);
    writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0x00002078u);  // Restore V = 1.

    // c2: independent 8-bit data / instruction bitmaps.
    writeCp15(cpu, bus, 0u, 2u, 0u, 0u, 0x1A5u);
    writeCp15(cpu, bus, 0u, 2u, 0u, 1u, 0xFFFFFFFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 2u, 0u, 0u) == 0xA5u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 2u, 0u, 1u) == 0xFFu);
    writeCp15(cpu, bus, 0u, 2u, 0u, 1u, 0x55AAu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 2u, 0u, 1u) == 0xAAu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 2u, 0u, 0u) == 0xA5u);

    // c3: 8-bit bufferable bitmap, independent of c2.
    writeCp15(cpu, bus, 0u, 3u, 0u, 0u, 0xFFFFFFFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 3u, 0u, 0u) == 0xFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 2u, 0u, 0u) == 0xA5u);
    writeCp15(cpu, bus, 0u, 3u, 0u, 0u, 0x15A5u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 3u, 0u, 0u) == 0xA5u);

    // c5: opcode_2 0/1 keep 16 bits; 2/3 keep all 32 bits.
    writeCp15(cpu, bus, 0u, 5u, 0u, 0u, 0xAAAA5555u);
    writeCp15(cpu, bus, 0u, 5u, 0u, 1u, 0xBBBB6666u);
    writeCp15(cpu, bus, 0u, 5u, 0u, 2u, 0xCCCC7777u);
    writeCp15(cpu, bus, 0u, 5u, 0u, 3u, 0xDDDD8888u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 5u, 0u, 0u) == 0x00005555u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 5u, 0u, 1u) == 0x00006666u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 5u, 0u, 2u) == 0xCCCC7777u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 5u, 0u, 3u) == 0xDDDD8888u);
    writeCp15(cpu, bus, 0u, 5u, 0u, 0u, 0xFFFFFFFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 5u, 0u, 0u) == 0x0000FFFFu);

    // c6: regions 0..7 store (base bits 31:12, size bits 5:1, enable bit 0);
    // reads with opcode_2 0 and 1 both return the stored value. Regions stay
    // disabled in this test so no access attributes change.
    for (std::uint32_t crm = 0u; crm < 8u; ++crm) {
        const std::uint32_t value = (0x10000000u + (crm << 12)) | (11u << 1) | 0xFC0u;
        writeCp15(cpu, bus, 0u, 6u, crm, 0u, value);
        const std::uint32_t expected = value & 0xFFFFF03Fu;
        DUET_CHECK(readCp15(cpu, bus, 1u, 6u, crm, 0u) == expected);
        DUET_CHECK(readCp15(cpu, bus, 1u, 6u, crm, 1u) == expected);
    }
    writeCp15(cpu, bus, 0u, 6u, 7u, 0u, 0xFFFFFFFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 6u, 7u, 0u) == 0xFFFFF03Fu);
    for (std::uint32_t crm = 0u; crm < 8u; ++crm) {
        writeCp15(cpu, bus, 0u, 6u, crm, 0u, 0u);
        DUET_CHECK(readCp15(cpu, bus, 1u, 6u, crm, 0u) == 0u);
    }

    // c9: TCM region registers. Reset values: DTCM 16 KiB at 0 (N = 5), ITCM
    // 32 KiB at 0 (N = 6), fixed base not stored.
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0x0Au);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == 0x0Cu);

    // DTCM: 1 MiB at 0x02000000 (N = 11, size = 512 << 11); low address bits
    // below bit 12 and other reserved bits are not stored.
    writeCp15(cpu, bus, 0u, 9u, 1u, 0u, 0x02000FD6u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0x02000016u);
    // DTCM: 1 GiB at 0xC0000000 (N = 21) ends exactly at 4 GiB.
    writeCp15(cpu, bus, 0u, 9u, 1u, 0u, 0xC000002Au);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0xC000002Au);
    // DTCM: 4 GiB at 0 (N = 23) is the largest and final legal area.
    writeCp15(cpu, bus, 0u, 9u, 1u, 0u, 0x0000002Eu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0x0000002Eu);
    writeCp15(cpu, bus, 0u, 9u, 1u, 0u, 0x0Au);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0x0Au);

    // ITCM: base is fixed at zero; any base bits in the written value are
    // refused, while ignored low bits are masked away.
    writeCp15(cpu, bus, 0u, 9u, 1u, 1u, 0x00000FD6u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == (11u << 1));
    writeCp15(cpu, bus, 0u, 9u, 1u, 1u, 0x2Eu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == 0x2Eu);
    writeCp15(cpu, bus, 0u, 9u, 1u, 1u, 0x06u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == 0x06u);
    writeCp15(cpu, bus, 0u, 9u, 1u, 1u, 0x0Cu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == 0x0Cu);

    // Refused TCM writes: size below 4 KiB (N = 0..2), size above 4 GiB
    // (N = 24..31), non-zero ITCM base, misaligned DTCM base, and a DTCM
    // area that would wrap the 32-bit address space.
    const std::uint32_t badSizes[] = {0x00u, 0x02u, 0x04u, 0x30u, 0x3Eu};
    for (const std::uint32_t value : badSizes) {
        for (std::uint32_t opcode2 = 0u; opcode2 < 2u; ++opcode2) {
            cpu.setReg(0u, value);
            expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 9u, 1u, opcode2));
        }
    }
    struct TcmBad {
        std::uint32_t opcode2;
        std::uint32_t value;
    };
    const TcmBad badBases[] = {
        {1u, 0x02000016u},  // ITCM with non-zero base.
        {1u, 0x00010016u},  // ITCM base in the low address bits above 0.
        {0u, 0x02001018u},  // DTCM 2 MiB area (N = 12) not aligned to 2 MiB.
        {0u, 0x8000102Au},  // DTCM 1 GiB area not aligned to 1 GiB.
        {0u, 0x0000102Eu},  // DTCM 4 GiB area with non-zero base.
        {0u, 0xC000102Au},  // DTCM 1 GiB at 0xC0001000: misaligned.
    };
    for (const TcmBad& bad : badBases) {
        cpu.setReg(0u, bad.value);
        expectCp15Refused(cpu, bus, duet::test::mcrP15(0u, 9u, 1u, bad.opcode2));
    }
    // The refused writes did not change either region register.
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0x0Au);
    DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == 0x0Cu);

    // c13: independent 32-bit data and instruction process IDs.
    writeCp15(cpu, bus, 0u, 13u, 0u, 1u, 0x11112222u);
    writeCp15(cpu, bus, 0u, 13u, 1u, 1u, 0x33334444u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 13u, 0u, 1u) == 0x11112222u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 13u, 1u, 1u) == 0x33334444u);
    writeCp15(cpu, bus, 0u, 13u, 0u, 1u, 0xFFFFFFFFu);
    writeCp15(cpu, bus, 0u, 13u, 1u, 1u, 0x00000000u);
    DUET_CHECK(readCp15(cpu, bus, 1u, 13u, 0u, 1u) == 0xFFFFFFFFu);
    DUET_CHECK(readCp15(cpu, bus, 1u, 13u, 1u, 1u) == 0u);
}

void testCp15VectorBaseAndReset() {
    // ARM946E-S resets with c1.V = 1: every exception uses the high vectors.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        DUET_CHECK(readCp15(cpu, bus, 0u, 1u, 0u, 0u) == 0x00002078u);
        const std::uint32_t instructionPc = cpu.pc();
        bus.write32(instructionPc, armSwi(0xEu, 0u));
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Supervisor, 0xFFFF0008u, instructionPc + 4u);
    }

    // Setting V = 0 moves the SWI and Undefined Instruction vectors low.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0x00000078u);
        DUET_CHECK(readCp15(cpu, bus, 0u, 1u, 0u, 0u) == 0x00000078u);
        const std::uint32_t instructionPc = cpu.pc();
        bus.write32(instructionPc, armSwi(0xEu, 0x123456u));
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Supervisor, 0x00000008u, instructionPc + 4u);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0x00000078u);
        const std::uint32_t instructionPc = cpu.pc();
        bus.write32(instructionPc, 0xE7F000F0u);  // UDF
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Undefined, 0x00000004u, instructionPc + 4u);
    }

    // Reset restores every CP15 register to its reset value and discards TCM
    // and cache contents.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        // Program non-reset values into every writable register. Control bits
        // enable the TCMs and both caches (load mode stays off); code stays
        // above the TCM windows.
        writeCp15(cpu, bus, 0u, 1u, 0u, 0u, 0x0005F0FDu);
        writeCp15(cpu, bus, 0u, 2u, 0u, 0u, 0xFFu);
        writeCp15(cpu, bus, 0u, 2u, 0u, 1u, 0xFFu);
        writeCp15(cpu, bus, 0u, 3u, 0u, 0u, 0xFFu);
        writeCp15(cpu, bus, 0u, 5u, 0u, 0u, 0x1234u);
        writeCp15(cpu, bus, 0u, 5u, 0u, 1u, 0x5678u);
        writeCp15(cpu, bus, 0u, 5u, 0u, 2u, 0x9ABCDEF0u);
        writeCp15(cpu, bus, 0u, 5u, 0u, 3u, 0x0FEDCBA9u);
        writeCp15(cpu, bus, 0u, 6u, 0u, 0u, 0x3FFFu);  // Region 0: all 4 GiB.
        writeCp15(cpu, bus, 0u, 6u, 3u, 0u, 0x02001017u);
        writeCp15(cpu, bus, 0u, 9u, 1u, 0u, 0x02001016u);
        writeCp15(cpu, bus, 0u, 9u, 1u, 1u, 0x18u);
        writeCp15(cpu, bus, 0u, 13u, 0u, 1u, 0x11112222u);
        writeCp15(cpu, bus, 0u, 13u, 1u, 1u, 0x33334444u);
        // Populate the instruction cache with a line fetched from region 0.
        bus.write32(0x02100000u, 0xE1A00000u);  // MOV R0, R0
        cpu.setPc(0x02100000u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        // Store one word into ITCM at 0x00000100 (ITCM enabled at reset size
        // 32 KiB). The code keeps executing above the TCM windows.
        // Use fresh code addresses: the CP15 setup stream above has already
        // populated the instruction cache line at kCp15Code.
        cpu.setPc(0x02110000u);
        cpu.setReg(1u, 0x55667788u);
        cpu.setReg(2u, 0x00000100u);
        bus.write32(0x02110000u, 0xE5821000u);  // STR R1, [R2]
        bus.write32(0x02110004u, 0xE5934000u);  // LDR R4, [R3]
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        // The store went to ITCM, not to the outer bus.
        std::uint32_t outerWord = 0u;
        DUET_CHECK(bus.read32(CpuModel::Arm946eS, 0x00000100u, outerWord));
        DUET_CHECK(outerWord == 0u);
        cpu.setPc(0x02110004u);
        cpu.setReg(3u, 0x00000100u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 0x55667788u);

        cpu.reset();
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        DUET_CHECK(readCp15(cpu, bus, 0u, 1u, 0u, 0u) == 0x00002078u);
        DUET_CHECK(readCp15(cpu, bus, 0u, 2u, 0u, 0u) == 0u);
        DUET_CHECK(readCp15(cpu, bus, 0u, 2u, 0u, 1u) == 0u);
        DUET_CHECK(readCp15(cpu, bus, 0u, 3u, 0u, 0u) == 0u);
        for (std::uint32_t opcode2 = 0u; opcode2 < 4u; ++opcode2) {
            DUET_CHECK(readCp15(cpu, bus, 1u, 5u, 0u, opcode2) == 0u);
        }
        for (std::uint32_t crm = 0u; crm < 8u; ++crm) {
            DUET_CHECK(readCp15(cpu, bus, 1u, 6u, crm, 0u) == 0u);
        }
        DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 0u) == 0x0Au);
        DUET_CHECK(readCp15(cpu, bus, 1u, 9u, 1u, 1u) == 0x0Cu);
        DUET_CHECK(readCp15(cpu, bus, 1u, 13u, 0u, 1u) == 0u);
        DUET_CHECK(readCp15(cpu, bus, 1u, 13u, 1u, 1u) == 0u);

        // V is back to 1: the SWI vector is high again.
        const std::uint32_t instructionPc = cpu.pc();
        bus.write32(instructionPc, armSwi(0xEu, 0u));
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Supervisor, 0xFFFF0008u, instructionPc + 4u);

        // TCM contents were discarded: the old ITCM word is no longer visible
        // to the CPU, and the outer bus word is 0.
        setMode(cpu, ProcessorMode::Supervisor);
        setArmState(cpu, kCp15Code);
        bus.write32(kCp15Code, 0xE5934000u);  // LDR R4, [R3]
        cpu.setReg(3u, 0x00000100u);
        cpu.setReg(4u, 0xFFFFFFFFu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 0u);

        // Cache contents were discarded: after reset the CPU sees the outer
        // bus word even though region 0 is no longer configured at all.
        bus.write32(0x02100000u, 0x12345678u);
        cpu.setPc(0x02100010u);
        bus.write32(0x02100010u, 0xE5934000u);  // LDR R4, [R3]
        cpu.setReg(3u, 0x02100000u);
        cpu.setReg(4u, 0u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 0x12345678u);
    }
}
void testUndefinedInstructionEntry() {
    // Architecturally UNDEFINED ARM encodings take the Undefined Instruction
    // exception with LR_und = instruction + 4 and SPSR_und = old CPSR. The
    // registers named by the undefined instruction are left untouched.
    const std::uint32_t commonUndefined[] = {
        0xE7F000F0u,  // UDF
        0xE7FFFFFFu,  // UDF with non-zero unallocated fields
        0xEE000F00u,  // CDP p15
        0xED900F00u,  // LDC p15
        0xED800F00u,  // STC p15
        0xEC400F00u,  // MCRR p15
        0xEC500F00u,  // MRRC p15
        0xEE110E10u,  // MRC p14
        0xEE110E00u,  // Coprocessor space with bit 4 clear
    };
    const std::uint32_t arm7Undefined[] = {
        0xFA000000u,  // BLX (immediate)
        0xFA000001u,  // BLX (immediate), H = 1
        0xE12FFF30u,  // BLX Rm
        0xE12FFF3Fu,  // BLX Rm with Rm = R15 (still UNDEFINED on ARM7TDMI)
        0xE16F0F10u,  // CLZ R0, R0
        0xE1200070u,  // BKPT
        0xEE100F10u,  // MRC p15 (no CP15 on ARM7TDMI)
        0xE1000050u,  // Unallocated control-extension encoding
    };

    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        const std::uint32_t* extra = model == CpuModel::Arm7Tdmi ? arm7Undefined : nullptr;
        const std::size_t extraCount = model == CpuModel::Arm7Tdmi ? 8u : 0u;
        for (std::size_t index = 0u; index < 9u + extraCount; ++index) {
            const std::uint32_t instruction =
                index < 9u ? commonUndefined[index] : extra[index - 9u];
            for (const bool fiqMasked : {false, true}) {
                Cpu cpu(model);
                TestBus bus;
                cpu.setCpsr(allFlags | (fiqMasked ? kCpsrF : 0u) | modeBits(0x13u));
                cpu.setPc(kArmPc);
                cpu.setReg(0u, 0xDEADBEEFu);
                cpu.setReg(2u, 0x22222222u);
                cpu.setReg(14u, 0x11111111u);  // Supervisor LR: untouched, not the exception bank.
                bus.write32(kArmPc, instruction);
                const PureSnapshot before = capture(cpu);

                DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                expectEntry(cpu, before, ProcessorMode::Undefined,
                            resetVector(model, 0x04u), kArmPc + 4u);
                DUET_CHECK(cpu.reg(0u) == 0xDEADBEEFu);
                DUET_CHECK(cpu.reg(2u) == 0x22222222u);

                setMode(cpu, ProcessorMode::Supervisor);
                DUET_CHECK(cpu.reg(14u) == 0x11111111u);
            }
        }
    }

    // UDF with a failing condition is a NOP on both models, not an exception.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        cpu.setCpsr(modeBits(0x13u));  // Z clear: EQ fails.
        setArmState(cpu, kArmPc);
        bus.write32(kArmPc, 0x07F000F0u);  // UDF with condition EQ
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.cpsr() == before.cpsr);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
    }

    // ARM946E-S recognises BKPT and unallocated control-extension encodings
    // as valid-but-unimplemented instructions, and refuses cond != AL
    // coprocessor space, leaving all state unchanged.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(modeBits(0x13u));
        setArmState(cpu, kArmPc);
        expectCp15Refused(cpu, bus, 0xE1200070u);  // BKPT
        expectCp15Refused(cpu, bus, 0xE1000050u);  // Unallocated control extension
        expectCp15Refused(cpu, bus, 0xFE100F10u);  // MRC p15 with cond = 0xF
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.pc() == kArmPc);
    }

    // Undefined Instruction taken from Undefined mode overwrites the
    // Undefined bank's LR and SPSR; shared low registers are preserved.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrF | modeBits(0x1Bu));
        cpu.setSpsr(0xAAAA5555u);
        cpu.setReg(14u, 0x11111111u);
        cpu.setReg(4u, 0x44444444u);
        cpu.setPc(kArmPc);
        bus.write32(kArmPc, 0xE7F000F0u);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Undefined, 0xFFFF0004u, kArmPc + 4u);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == before.cpsr);
        DUET_CHECK(cpu.reg(4u) == 0x44444444u);
    }

    // Undefined Instruction taken from FIQ mode leaves the FIQ bank (R8-R12,
    // LR_fiq, SPSR_fiq) untouched and enters Undefined mode with low vectors
    // on ARM7TDMI / high vectors on ARM946E-S.
    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        Cpu cpu(model);
        TestBus bus;
        setMode(cpu, ProcessorMode::Fiq);
        cpu.setCpsr(allFlags | modeBits(0x11u));  // FIQ, F clear.
        for (std::uint8_t i = 8u; i <= 12u; ++i) {
            cpu.setReg(i, 0x80000000u + i);
        }
        cpu.setReg(13u, 0x77770000u);
        cpu.setReg(14u, 0x77770001u);
        cpu.setSpsr(allFlags | modeBits(0x13u));
        const std::uint32_t fiqSpsr = cpu.spsr();
        cpu.setPc(kArmPc);
        bus.write32(kArmPc, 0xE7F000F0u);
        const PureSnapshot before = capture(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        // F was clear before entry and stays clear for Undefined Instruction.
        // R8-R12 belong to the FIQ bank before the exception and to the
        // (UNBANKED) shared registers afterwards, so only R0-R7 are compared.
        expectEntry(cpu, before, ProcessorMode::Undefined, resetVector(model, 0x04u),
                    kArmPc + 4u, 8u);
        for (std::uint8_t i = 8u; i <= 12u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0u);
        }

        setMode(cpu, ProcessorMode::Fiq);
        for (std::uint8_t i = 8u; i <= 12u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0x80000000u + i);
        }
        DUET_CHECK(cpu.reg(13u) == 0x77770000u);
        DUET_CHECK(cpu.reg(14u) == 0x77770001u);
        DUET_CHECK(cpu.spsr() == fiqSpsr);
    }
}

void testThumbUndefinedInstruction() {
    // Permanently undefined 0xDE** and the unallocated Thumb spaces take
    // Undefined Instruction with LR_und = thumb instruction + 2, SPSR_und
    // capturing T = 1, and an ARM-state handler at the Undefined vector.
    const std::uint16_t undefinedHalfwords[] = {
        0xDE00u, 0xDEFFu,  // Permanently undefined
        0xB100u, 0xB1FFu,  // Unallocated
        0xB200u, 0xB300u,  // Unallocated
        0xB600u, 0xB700u,  // Unallocated above PUSH/POP
        0xB900u, 0xBA00u, 0xBBFFu,  // Unallocated
        0xBE00u, 0xBFFFu,  // Unallocated above POP
        0xBF00u,           // Not a NOP in this Thumb version
    };

    for (const CpuModel model : {CpuModel::Arm7Tdmi, CpuModel::Arm946eS}) {
        for (const std::uint16_t instruction : undefinedHalfwords) {
            for (const bool fiqMasked : {false, true}) {
                Cpu cpu(model);
                TestBus bus;
                cpu.setCpsr(allFlags | (fiqMasked ? kCpsrF : 0u) | modeBits(0x13u));
                setThumbState(cpu, kThumbPc);
                cpu.setReg(0u, 0xDEADBEEFu);
                cpu.setReg(14u, 0x11111111u);
                bus.write16(kThumbPc, instruction);
                const PureSnapshot before = capture(cpu);
                DUET_CHECK((before.cpsr & kCpsrT) != 0u);

                DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                expectEntry(cpu, before, ProcessorMode::Undefined,
                            resetVector(model, 0x04u), kThumbPc + 2u);
                DUET_CHECK((cpu.spsr() & kCpsrT) != 0u);
                DUET_CHECK((cpu.cpsr() & kCpsrT) == 0u);
                DUET_CHECK(cpu.reg(0u) == 0xDEADBEEFu);
            }
        }
    }

    // Thumb undefined from User mode: the User bank is untouched.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x10u));  // User, ARM, I clear.
        setThumbState(cpu, kThumbPc);
        cpu.setReg(13u, 0x10101010u);
        cpu.setReg(14u, 0x20202020u);
        bus.write16(kThumbPc, 0xDE00u);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Undefined, 0xFFFF0004u, kThumbPc + 2u);
        setMode(cpu, ProcessorMode::User);
        DUET_CHECK(cpu.reg(13u) == 0x10101010u);
        DUET_CHECK(cpu.reg(14u) == 0x20202020u);
    }

    // Thumb-to-ARM BLX suffix: undefined on ARM7TDMI; on ARM946E-S it is a
    // valid instruction when bit 0 is clear and refused when bit 0 is set.
    for (const std::uint16_t suffix : {0xE800u, 0xE801u, 0xEFFEu}) {
        Cpu arm7(CpuModel::Arm7Tdmi);
        TestBus bus7;
        arm7.setCpsr(allFlags | modeBits(0x13u));
        setThumbState(arm7, kThumbPc);
        arm7.setReg(14u, 0x00003000u);
        bus7.write16(kThumbPc, suffix);
        const PureSnapshot before7 = capture(arm7);
        DUET_CHECK(arm7.step(bus7) == StepResult::Ok);
        expectEntry(arm7, before7, ProcessorMode::Undefined, 0x00000004u, kThumbPc + 2u);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x13u));
        setThumbState(cpu, kThumbPc);
        cpu.setReg(14u, 0x00003000u);
        bus.write16(kThumbPc, 0xE800u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x00003000u);
        DUET_CHECK(cpu.reg(14u) == ((kThumbPc + 2u) | 1u));
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x13u));
        setThumbState(cpu, kThumbPc);
        bus.write16(kThumbPc, 0xE801u);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        expectPureUnchanged(cpu, before);
    }
}

void testIrqFiqEntry() {
    // IRQ entry in ARM state: LR_irq = pc + 4, SPSR_irq = old CPSR, mode IRQ,
    // ARM state, I set, F preserved from the interrupted state. IRQ SP/LR and
    // SPSR live in the IRQ bank; the interrupted bank is untouched.
    for (const bool fiqWasSet : {false, true}) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | (fiqWasSet ? kCpsrF : 0u) | modeBits(0x13u));  // SVC, I clear.
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0xAAAAAAAAu);
        cpu.setReg(13u, 0x13000000u);
        cpu.setReg(14u, 0x13000004u);
        const std::uint32_t svcSpsr = allFlags | kCpsrI | modeBits(0x13u);
        const std::uint32_t irqBankSpsr = allFlags | kCpsrF | modeBits(0x12u);
        cpu.setSpsr(svcSpsr);
        // Preload the IRQ bank to prove SP_irq survives and LR_irq/SPSR_irq
        // are overwritten.
        setMode(cpu, ProcessorMode::Irq);
        cpu.setReg(13u, 0x1A000000u);
        cpu.setReg(14u, 0x1A000004u);
        cpu.setSpsr(irqBankSpsr);
        setMode(cpu, ProcessorMode::Supervisor);
        bus.write32(kArmPc, armDpImm(13u, false, 0u, 0u, 0u, 0x55u));  // MOV R0, #0x55
        bus.write32(resetVector(CpuModel::Arm946eS, 0x18u), 0xE1A00000u);  // MOV R0, R0
        const PureSnapshot before = capture(cpu);

        cpu.setIrqLine(true);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Irq, 0xFFFF0018u, kArmPc + 4u);
        DUET_CHECK((cpu.cpsr() & kCpsrI) != 0u);
        DUET_CHECK(((cpu.cpsr() & kCpsrF) != 0u) == fiqWasSet);
        DUET_CHECK(cpu.reg(13u) == 0x1A000000u);
        DUET_CHECK(cpu.reg(0u) == 0xAAAAAAAAu);  // Interrupted instruction did not run.

        // The line is still asserted, but I is now set: the handler executes
        // the instruction at the IRQ vector instead of re-entering.
        DUET_CHECK(cpu.irqLine());
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(cpu.pc() == 0xFFFF001Cu);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);

        // The interrupted Supervisor bank is intact.
        setMode(cpu, ProcessorMode::Supervisor);
        DUET_CHECK(cpu.reg(13u) == 0x13000000u);
        DUET_CHECK(cpu.reg(14u) == 0x13000004u);
        DUET_CHECK(cpu.spsr() == svcSpsr);
    }

    // FIQ entry: LR_fiq = pc + 4, SPSR_fiq = old CPSR, FIQ R8-R12 bank is
    // switched in, SP_fiq survives, F and I are set in the handler. The
    // IRQ and Supervisor banks are untouched.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        // Preload FIQ bank.
        setMode(cpu, ProcessorMode::Fiq);
        cpu.setCpsr(allFlags | modeBits(0x11u));
        for (std::uint8_t i = 8u; i <= 12u; ++i) {
            cpu.setReg(i, 0xF8000000u + i);
        }
        cpu.setReg(13u, 0x17170000u);
        cpu.setReg(14u, 0x17170004u);
        const std::uint32_t fiqBankSpsr = allFlags | modeBits(0x11u);
        const std::uint32_t irqBankSpsr = allFlags | kCpsrF | modeBits(0x12u);
        const std::uint32_t svcSpsr = allFlags | kCpsrI | kCpsrF | modeBits(0x13u);
        cpu.setSpsr(fiqBankSpsr);
        // Preload IRQ bank.
        setMode(cpu, ProcessorMode::Irq);
        cpu.setReg(13u, 0x1A000000u);
        cpu.setReg(14u, 0x1A000004u);
        cpu.setSpsr(irqBankSpsr);
        // Run in Supervisor mode with F and I clear.
        setMode(cpu, ProcessorMode::Supervisor);
        cpu.setCpsr(allFlags | modeBits(0x13u));
        cpu.setPc(kArmPc);
        for (std::uint8_t i = 0u; i <= 12u; ++i) {
            cpu.setReg(i, 0x13000000u + i);
        }
        cpu.setReg(13u, 0x1300000Du);
        cpu.setReg(14u, 0x1300000Eu);
        cpu.setSpsr(svcSpsr);
        bus.write32(resetVector(CpuModel::Arm946eS, 0x1Cu), 0xE1A00000u);
        const PureSnapshot before = capture(cpu);

        cpu.setFiqLine(true);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Fiq, 0xFFFF001Cu, kArmPc + 4u);
        DUET_CHECK((cpu.cpsr() & (kCpsrI | kCpsrF)) == (kCpsrI | kCpsrF));
        for (std::uint8_t i = 8u; i <= 12u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0xF8000000u + i);
        }
        DUET_CHECK(cpu.reg(13u) == 0x17170000u);
        DUET_CHECK(cpu.reg(0u) == 0x13000000u);  // Shared R0-R7 from the interrupted state.

        // F and I mask the still-asserted FIQ line: vector executes next.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(cpu.pc() == 0xFFFF0020u);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);

        // Supervisor and IRQ banks are intact.
        setMode(cpu, ProcessorMode::Supervisor);
        for (std::uint8_t i = 8u; i <= 12u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0x13000000u + i);
        }
        DUET_CHECK(cpu.reg(13u) == 0x1300000Du);
        DUET_CHECK(cpu.reg(14u) == 0x1300000Eu);
        DUET_CHECK(cpu.spsr() == svcSpsr);
        setMode(cpu, ProcessorMode::Irq);
        DUET_CHECK(cpu.reg(13u) == 0x1A000000u);
        DUET_CHECK(cpu.reg(14u) == 0x1A000004u);
        DUET_CHECK(cpu.spsr() == irqBankSpsr);
        setMode(cpu, ProcessorMode::Fiq);
        DUET_CHECK(cpu.spsr() == before.cpsr);
        DUET_CHECK(cpu.reg(13u) == 0x17170000u);
    }

    // IRQ entry in Thumb state: LR_irq = pc + 4 even in Thumb state, SPSR
    // records T = 1, handler starts in ARM state.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x1Fu));  // System mode, I and F clear.
        setThumbState(cpu, kThumbPc);
        cpu.setReg(0u, 0xAAAAAAAAu);
        bus.write16(kThumbPc, 0x2001u);  // MOV R0, #1 (would run if not interrupted)
        const PureSnapshot before = capture(cpu);

        cpu.setIrqLine(true);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Irq, 0xFFFF0018u, kThumbPc + 4u);
        DUET_CHECK((cpu.spsr() & kCpsrT) != 0u);
        DUET_CHECK((cpu.cpsr() & kCpsrT) == 0u);
        DUET_CHECK(cpu.reg(0u) == 0xAAAAAAAAu);
    }
}

void testInterruptPriorityAndSampling() {
    // FIQ has priority over IRQ when both lines are asserted and both are
    // unmasked. IRQ stays pending and is taken at the next boundary where it
    // is unmasked.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x1Fu));  // System mode, I and F clear.
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0x11111111u);
        bus.write32(resetVector(CpuModel::Arm946eS, 0x1Cu), 0xE1A00000u);
        bus.write32(resetVector(CpuModel::Arm946eS, 0x18u), 0xE1A00000u);
        cpu.setIrqLine(true);
        cpu.setFiqLine(true);
        const PureSnapshot before = capture(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Fiq, 0xFFFF001Cu, kArmPc + 4u);
        DUET_CHECK(cpu.reg(0u) == 0x11111111u);

        // In FIQ mode I and F are both set: the still-pending IRQ line is
        // masked while the FIQ vector instruction runs.
        DUET_CHECK(cpu.irqLine());
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(cpu.pc() == 0xFFFF0020u);

        // Returning to a state with I clear lets the pending IRQ through at
        // the very next boundary, before the instruction at the current PC.
        // Release FIQ first: it is still unmasked and would win priority.
        cpu.setFiqLine(false);
        setMode(cpu, ProcessorMode::Supervisor);
        cpu.setCpsr(allFlags | modeBits(0x13u));  // I and F clear.
        cpu.setPc(0x4000u);
        const PureSnapshot beforeIrq = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, beforeIrq, ProcessorMode::Irq, 0xFFFF0018u, 0x4004u);
    }

    // FIQ is taken even when I is set; IRQ is taken even when F is set.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrI | modeBits(0x13u));  // SVC, I set, F clear.
        cpu.setPc(kArmPc);
        cpu.setFiqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Fiq, 0xFFFF001Cu, kArmPc + 4u);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrF | modeBits(0x13u));  // SVC, F set, I clear.
        cpu.setPc(kArmPc);
        cpu.setIrqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Irq, 0xFFFF0018u, kArmPc + 4u);
        DUET_CHECK((cpu.cpsr() & kCpsrF) != 0u);  // IRQ preserves F.
    }

    // Masked lines are not taken; the instruction at PC executes, and the
    // level stays pending until unmasked.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrI | kCpsrF | modeBits(0x1Fu));  // System, both masked.
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0u);
        bus.write32(kArmPc, armDpImm(13u, false, 0u, 0u, 0u, 1u));  // MOV R0, #1
        cpu.setIrqLine(true);
        cpu.setFiqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.mode() == ProcessorMode::System);
        DUET_CHECK(cpu.cpsr() == before.cpsr);
        DUET_CHECK(cpu.reg(0u) == 1u);
        DUET_CHECK(cpu.irqLine() && cpu.fiqLine());

        // Unmask only F: FIQ runs at the next boundary, IRQ remains pending.
        cpu.setCpsr(cpu.cpsr() & ~kCpsrF);
        const PureSnapshot beforeFiq = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, beforeFiq, ProcessorMode::Fiq, 0xFFFF001Cu, kArmPc + 8u);
    }

    // A line asserted and then deasserted between instruction boundaries is
    // never taken (level-triggered sampling at the boundary only).
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x1Fu));
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0u);
        bus.write32(kArmPc, armDpImm(13u, false, 0u, 0u, 0u, 2u));  // MOV R0, #2
        cpu.setIrqLine(true);
        cpu.setFiqLine(true);
        cpu.setIrqLine(false);
        cpu.setFiqLine(false);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.cpsr() == before.cpsr);
        DUET_CHECK(cpu.reg(0u) == 2u);
    }

    // MSR clearing I in the instruction stream lets a pending IRQ through at
    // the next boundary; setting I keeps it masked.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrI | modeBits(0x13u));  // SVC, IRQ masked.
        cpu.setPc(kArmPc);
        cpu.setReg(0u, modeBits(0x13u));  // Clear I (and F), stay in SVC.
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 0u));  // MSR CPSR_c, R0
        cpu.setIrqLine(true);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK((cpu.cpsr() & kCpsrI) == 0u);
        DUET_CHECK(cpu.irqLine());

        const PureSnapshot beforeIrq = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, beforeIrq, ProcessorMode::Irq, 0xFFFF0018u, kArmPc + 8u);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x13u));  // SVC, I clear, no line pending.
        cpu.setPc(kArmPc);
        cpu.setReg(0u, modeBits(0x13u) | kCpsrI);  // Set I, stay in SVC.
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 0u));  // MSR CPSR_c, R0
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK((cpu.cpsr() & kCpsrI) != 0u);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        // Now assert IRQ: it must stay pending until the mask is cleared.
        cpu.setIrqLine(true);
        const std::uint32_t irqPc = cpu.pc();
        bus.write32(irqPc, armDpImm(13u, false, 5u, 0u, 0u, 9u));  // MOV R5, #9
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.pc() == irqPc + 4u);
        DUET_CHECK(cpu.reg(5u) == 9u);
        // MOV without S left the flags and mode unchanged.
        DUET_CHECK((cpu.cpsr() & ~kCpsrI) == before.cpsr);
    }

    // MSR clearing F while both lines are pending gives FIQ priority at the
    // next boundary.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrI | kCpsrF | modeBits(0x13u));
        cpu.setPc(kArmPc);
        cpu.setReg(0u, modeBits(0x13u));  // Clear I and F.
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 0u));
        cpu.setIrqLine(true);
        cpu.setFiqLine(true);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK((cpu.cpsr() & (kCpsrI | kCpsrF)) == 0u);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Fiq, 0xFFFF001Cu, kArmPc + 8u);
    }

    // An instruction that writes the PC (branch and MOV PC) is followed by
    // an interrupt taken at the new PC: IRQ LR = target + 4.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x1Fu));
        cpu.setPc(kArmPc);
        bus.write32(kArmPc, armBranch(0xEu, false, 0x3FEu));  // B 0x2000
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x2000u);
        cpu.setIrqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Irq, 0xFFFF0018u, 0x2004u);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x1Fu));
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0x3000u);
        bus.write32(kArmPc, armDpReg(13u, false, 15u, 0u, 0u));  // MOV PC, R0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0x3000u);
        cpu.setFiqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Fiq, 0xFFFF001Cu, 0x3004u);
    }

    // A pending interrupt is sampled before the fetch: with I clear an IRQ
    // is taken instead of the SWI at PC. With I set the SWI runs first, and a
    // FIQ asserted in the SWI handler is taken at the next boundary because
    // SWI entry preserves F.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x13u));
        cpu.setPc(kArmPc);
        cpu.setReg(0u, 0x11111111u);
        bus.write32(kArmPc, armSwi(0xEu, 0x1234u));
        cpu.setIrqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Irq, 0xFFFF0018u, kArmPc + 4u);
        DUET_CHECK(cpu.reg(0u) == 0x11111111u);
    }
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | kCpsrI | modeBits(0x13u));  // SVC, IRQ masked, F clear.
        cpu.setPc(kArmPc);
        bus.write32(kArmPc, armSwi(0xEu, 0x1234u));
        cpu.setIrqLine(true);
        const PureSnapshot before = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, before, ProcessorMode::Supervisor, 0xFFFF0008u, kArmPc + 4u);
        DUET_CHECK((cpu.cpsr() & kCpsrI) != 0u);
        DUET_CHECK((cpu.cpsr() & kCpsrF) == 0u);
        DUET_CHECK(cpu.irqLine());

        // Assert FIQ in the SWI handler: F is clear, so FIQ is taken at the
        // handler PC + 4, while the IRQ line stays pending behind I.
        cpu.setFiqLine(true);
        const PureSnapshot beforeFiq = capture(cpu);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectEntry(cpu, beforeFiq, ProcessorMode::Fiq, 0xFFFF001Cu, 0xFFFF000Cu);
        DUET_CHECK(cpu.irqLine());
    }

    // Reset clears both interrupt lines even if they were asserted.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setIrqLine(true);
        cpu.setFiqLine(true);
        cpu.reset();
        DUET_CHECK(!cpu.irqLine());
        DUET_CHECK(!cpu.fiqLine());
        bus.write32(0xFFFF0000u, 0xE1A00000u);
        cpu.setPc(0xFFFF0000u);
        // Reset CPSR has I and F set: the instruction at the reset PC runs.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);

        // With lines still clear, clearing I/F executes the next instruction.
        cpu.setCpsr(allFlags | modeBits(0x13u));
        bus.write32(0xFFFF0004u, 0xE1A00000u);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
    }
}

void testExceptionReturn() {
    // SWI from User mode returns with SUBS PC, LR, #4: CPSR is restored from
    // SPSR (User mode, I clear, F set, ARM state, flags) and PC returns to
    // the SWI instruction.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        const std::uint32_t userCpsr = allFlags | kCpsrF | modeBits(0x10u);
        cpu.setCpsr(userCpsr);
        cpu.setPc(kArmPc);
        cpu.setReg(13u, 0x10101010u);
        cpu.setReg(14u, 0x20202020u);
        bus.write32(kArmPc, armSwi(0xEu, 0u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
        DUET_CHECK(cpu.spsr() == userCpsr);

        const std::uint32_t handler = 0xFFFF0008u;
        bus.write32(handler, armDpImm(2u, true, 15u, 14u, 0u, 4u));  // SUBS PC, LR, #4
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::User);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == userCpsr);
        DUET_CHECK(cpu.reg(13u) == 0x10101010u);
        DUET_CHECK(cpu.reg(14u) == 0x20202020u);
    }

    // IRQ from a Thumb context returns with MOVS PC, LR: CPSR is restored
    // from SPSR_irq (System mode, T = 1, I clear, F clear) and execution
    // resumes in Thumb state. The IRQ line is level-triggered and I is clear
    // again, so the next boundary takes another IRQ with the new LR.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        const std::uint32_t systemCpsr = allFlags | modeBits(0x1Fu);  // I, F clear.
        cpu.setCpsr(systemCpsr);
        setThumbState(cpu, kThumbPc);
        const std::uint32_t thumbCpsr = cpu.cpsr();
        bus.write16(kThumbPc + 4u, 0x2001u);
        cpu.setIrqLine(true);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 4u);
        DUET_CHECK(cpu.spsr() == thumbCpsr);

        const std::uint32_t handler = 0xFFFF0018u;
        bus.write32(handler, armDpReg(13u, true, 15u, 0u, 14u));  // MOVS PC, LR
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::System);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == kThumbPc + 4u);
        DUET_CHECK(cpu.cpsr() == thumbCpsr);

        // Still asserted and now unmasked: a second IRQ is taken before the
        // Thumb instruction at kThumbPc + 4 can run.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(cpu.reg(14u) == kThumbPc + 8u);
    }

    // LDM(3): LDMIA SP!, {PC}^ restores CPSR from SPSR (including T, I, F,
    // mode and flags), loads the PC, and writes back SP_<mode>.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        cpu.setCpsr(allFlags | modeBits(0x1Fu));  // System, I and F clear.
        setThumbState(cpu, kThumbPc);
        const std::uint32_t interruptedCpsr = cpu.cpsr();
        cpu.setIrqLine(true);
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);

        const std::uint32_t handler = 0xFFFF0018u;
        const std::uint32_t irqStack = 0x3000u;
        const std::uint32_t returnTarget = kThumbPc + 4u;
        cpu.setReg(13u, irqStack);
        bus.write32(irqStack, returnTarget | 1u);
        bus.write32(handler, 0xE8FD8000u);  // LDMIA SP!, {PC}^

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::System);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == returnTarget);
        DUET_CHECK(cpu.cpsr() == interruptedCpsr);

        // SP was written back in the IRQ bank, not in System mode.
        DUET_CHECK(cpu.reg(13u) != irqStack + 4u);
        setMode(cpu, ProcessorMode::Irq);
        DUET_CHECK(cpu.reg(13u) == irqStack + 4u);
    }
}
}  // namespace

int main() {
    testResetState();
    testCpsrModesAndSpsr();
    testBankedRegisters();

    testArmDataProcessing();
    testArmTestOpcodes();
    testArmImmediateOperands();
    testArmImmediateShifts();
    testArmRegisterShifts();
    testArmShiftedOperandsAndPcReads();
    testArmConditionCodes();
    testArmBranches();
    testArmBxBlxClz();
    testArmBlxImmediate();
    testArmDataProcessingPcAndSpsr();
    testArmUnsupportedEncodings();
    testArmSwap();
    testArmMultiply();
    testArmPsrTransfer();
    testArmPsrTransferSystemModeContextSwitchRegression();
    testArmPsrTransferBiosClearSpsrRegression();

    testThumbFormat1Shifts();
    testThumbFormat2AddSub();
    testThumbFormat3ImmediateOps();
    testThumbFormat4Alu();
    testThumbFormat5HighRegisters();
    testThumbBxBlx();
    testThumbLoadAddressAndSpAdjust();
    testThumbConditionalBranches();
    testThumbBranchesAndLongCalls();
    testThumbUnsupportedEncodings();
    testThumbMultiply();
    testSwiException();
    testInterworkingProgram();

    testCp15EncodingGoldens();
    testCp15PrivilegedAccess();
    testCp15RegisterOperands();
    testCp15ConditionAndUserMode();
    testCp15Arm7Undefined();
    testCp15UndefinedEncodings();

    testCp15RefusedRegisters();
    testCp15RefusedCacheOps();
    testCp15RegisterMasks();
    testCp15VectorBaseAndReset();

    testUndefinedInstructionEntry();
    testThumbUndefinedInstruction();
    testIrqFiqEntry();
    testInterruptPriorityAndSampling();
    testExceptionReturn();

    std::printf("duet_cpu_tests: %d checks, %d failure(s)\n", duet::test::checks,
                duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
