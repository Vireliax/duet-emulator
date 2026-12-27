#include "duet/cpu/cpu.h"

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
        Cpu cpu(model);
        DUET_CHECK(cpu.model() == model);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | static_cast<std::uint32_t>(ProcessorMode::Supervisor)));
        DUET_CHECK(cpu.pc() == 0u);
        DUET_CHECK(cpu.spsr() == 0u);
        DUET_CHECK(cpu.reg(15u) == 8u);
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            DUET_CHECK(cpu.reg(i) == 0u);
        }

        cpu.setCpsr(kCpsrN | kCpsrZ | fC | fV | kCpsrT | modeBits(0x12u));
        for (std::uint8_t i = 0u; i < 15u; ++i) {
            cpu.setReg(i, 0x1000u + i);
        }
        cpu.setPc(0x1234u);
        cpu.setSpsr(0xFFFFFFFFu);
        DUET_CHECK(cpu.spsr() != 0u);

        cpu.reset();
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | static_cast<std::uint32_t>(ProcessorMode::Supervisor)));
        DUET_CHECK(cpu.pc() == 0u);
        DUET_CHECK(cpu.spsr() == 0u);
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
        // ARM7TDMI does not implement BLX register or CLZ.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(3u, 0x2001u);
        cpu.setReg(4u, 0x12345678u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write32(kArmPc, armBlxReg(0xEu, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);

        bus.write32(kArmPc, armClz(0xEu, 0u, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.reg(0u) == 0u);
        DUET_CHECK(cpu.cpsr() == flags);

        // A failed condition is still a NOP, even for the ARMv5-only forms.
        cpu.setCpsr(cpu.cpsr() & ~allFlags);
        cpu.setReg(2u, 1u);
        bus.write32(kArmPc, armBlxReg(0x0u, 3u));  // BLXEQ with Z=0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);

        bus.write32(cpu.pc(), armClz(0x0u, 0u, 3u));  // CLZEQ with Z=0
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);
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
        // ARM7TDMI: BLX immediate is unavailable and leaves state untouched.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setArmState(cpu, kArmPc);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armBlxImm(false, 0x3FEu));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == before);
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
        {0xEE110F10u, "MRC CP15"},
        {0xE1000090u, "SWP"},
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

    // MRS Rd, SPSR is refused in User and System modes (no SPSR).
    for (const ProcessorMode mode : {ProcessorMode::User, ProcessorMode::System}) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, mode);
        setArmState(cpu, kArmPc);
        cpu.setReg(3u, 0xAAAAAAAAu);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.reg(3u) == 0xAAAAAAAAu);
        DUET_CHECK(cpu.cpsr() == before);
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

    // MSR CPSR_c switches mode. Bits outside the writable mask keep their
    // old values even though they are set in the operand: on ARMv4T/v5TE
    // the control byte only allows the mode field, so I and F are not
    // changed by MSR.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setArmState(cpu, kArmPc);
        setFlags(cpu, false, false, false, false);
        cpu.setReg(1u, 0xF0000012u);  // IRQ with all flags set
        bus.write32(kArmPc, armMsrReg(0xEu, false, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x12u)));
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
        DUET_CHECK(cpu.cpsr() == 0x000000D0u);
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
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x13u)));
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

    // MSR SPSR: from a reset SPSR (0) any write to the mode field would
    // yield an invalid mode and is refused.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, ProcessorMode::Irq);
        setArmState(cpu, kArmPc);
        DUET_CHECK(cpu.spsr() == 0u);
        cpu.setReg(1u, 0x00000013u);
        bus.write32(kArmPc, armMsrReg(0xEu, true, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.spsr() == 0u);
        DUET_CHECK(cpu.pc() == kArmPc);

        // With a valid SPSR mode bit 4 set, the mode field can be written.
        cpu.setSpsr(0x00000010u);  // User
        cpu.setReg(1u, 0xF0000013u);
        bus.write32(kArmPc, armMsrReg(0xEu, true, 0x9u, 1u));  // SPSR_fc
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0xF0000013u);
        DUET_CHECK(cpu.cpsr() == (kCpsrI | kCpsrF | modeBits(0x12u)));
        DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);

        // MRS reads the value just written.
        bus.write32(cpu.pc(), armMrs(0xEu, true, 3u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(3u) == 0xF0000013u);

        // A mode field that would leave an invalid mode is refused.
        const std::uint32_t spsrBefore = cpu.spsr();
        cpu.setReg(1u, 0x00000014u);
        bus.write32(cpu.pc(), armMsrReg(0xEu, true, 0x1u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.spsr() == spsrBefore);
        DUET_CHECK(cpu.pc() == kArmPc + 8u);

        // SPSR writes may set T (unlike CPSR writes in privileged modes),
        // and a combined fsxc write updates flags and T together.
        cpu.setSpsr(0x00000010u);
        cpu.setReg(1u, 0xF000003Fu);
        bus.write32(cpu.pc(), armMsrReg(0xEu, true, 0xFu, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.spsr() == 0xF000003Fu);
        DUET_CHECK((cpu.spsr() & kCpsrT) != 0u);
        DUET_CHECK(!cpu.isThumb());  // The CPSR is unchanged.
        DUET_CHECK(cpu.pc() == kArmPc + 12u);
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

    // SPSR access is refused in User and System modes for MSR as well.
    for (const ProcessorMode mode : {ProcessorMode::User, ProcessorMode::System}) {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setMode(cpu, mode);
        setArmState(cpu, kArmPc);
        cpu.setReg(1u, 0xF0000013u);
        const std::uint32_t before = cpu.cpsr();
        bus.write32(kArmPc, armMsrReg(0xEu, true, 0x9u, 1u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kArmPc);
        DUET_CHECK(cpu.cpsr() == before);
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
        // ARM7TDMI does not implement Thumb BLX register: no state change.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(3u, 0x5001u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbBlxReg(3u, false));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);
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
        // Condition 1110 is permanently undefined. Condition 1111 is the
        // SWI format and is covered by the exception tests.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(kThumbPc, thumbCondBranch(14u, 0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.cpsr() == flags);
        DUET_CHECK(cpu.isThumb());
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
        // ARM7TDMI does not implement BLX: both halves fail independently
        // without changing state.
        Cpu cpu(CpuModel::Arm7Tdmi);
        TestBus bus;
        setThumbState(cpu, 0x1000u);
        cpu.setReg(14u, 0xAAAA5555u);
        const std::uint32_t flags = cpu.cpsr();
        bus.write16(0x1000u, thumbLongSecondBlx(0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == 0x1000u);
        DUET_CHECK(cpu.reg(14u) == 0xAAAA5555u);
        DUET_CHECK(cpu.cpsr() == flags);
        DUET_CHECK(cpu.isThumb());

        // The first half is shared with BL and works on ARM7TDMI.
        bus.write16(0x1000u, thumbLongFirst(0x10u));
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(14u) == 0x1000u + 4u + (0x10u << 12));
        DUET_CHECK(cpu.pc() == 0x1002u);
        DUET_CHECK(cpu.isThumb());
    }
}

void testThumbUnsupportedEncodings() {
    // Undefined encodings and empty register lists must report Unimplemented
    // without touching state.
    static const std::uint16_t cases[] = {
        0xB600u,  // Undefined encoding in the format 14 space
        0xBE00u,  // Undefined encoding in the format 14 space (POP side)
        0xDE00u,  // Permanently undefined (format 16, condition 1110)
        0xB400u,  // PUSH with an empty register list
        0xBC00u,  // POP with an empty register list
        0xC000u,  // STMIA with an empty register list
        0xC800u,  // LDMIA with an empty register list
    };

    for (const std::uint16_t encoding : cases) {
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

    // The Thumb permanently-undefined 0xDE** encoding is not an exception.
    {
        Cpu cpu(CpuModel::Arm946eS);
        TestBus bus;
        setThumbState(cpu, kThumbPc);
        cpu.setReg(14u, 0x44444444u);
        const std::uint32_t before = cpu.cpsr();
        bus.write16(kThumbPc, 0xDE00u);
        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        DUET_CHECK(cpu.pc() == kThumbPc);
        DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(cpu.reg(14u) == 0x44444444u);
        DUET_CHECK(cpu.cpsr() == before);
        DUET_CHECK(cpu.isThumb());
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
    testArmMultiply();
    testArmPsrTransfer();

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

    std::printf("duet_cpu_tests: %d checks, %d failure(s)\n", duet::test::checks,
                duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
