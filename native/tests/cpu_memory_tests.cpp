#include "duet/cpu/cpu.h"

#include <cstdio>

#include "recording_bus.h"
#include "test_support.h"

namespace {

using namespace duet::cpu;
using duet::test::DataAccess;
using duet::test::RecordingBus;

constexpr std::uint32_t fN = kCpsrN;
constexpr std::uint32_t fZ = kCpsrZ;
constexpr std::uint32_t fC = kCpsrC;
constexpr std::uint32_t fV = kCpsrV;
constexpr std::uint32_t allFlags = fN | fZ | fC | fV;

constexpr CpuModel kArm7 = CpuModel::Arm7Tdmi;
constexpr CpuModel kArm9 = CpuModel::Arm946eS;

// Instruction words live at kArmPc / kThumbPc; data lives in a separate
// main-RAM page so code and data never overlap.
constexpr std::uint32_t kArmPc = 0x02000000u;
constexpr std::uint32_t kThumbPc = 0x02001000u;
constexpr std::uint32_t kData = 0x02010000u;

constexpr DataAccess::Kind kRead = DataAccess::Kind::Read;
constexpr DataAccess::Kind kWrite = DataAccess::Kind::Write;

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
    const std::uint32_t bits =
        (n ? fN : 0u) | (z ? fZ : 0u) | (c ? fC : 0u) | (v ? fV : 0u);
    cpu.setCpsr((cpu.cpsr() & ~allFlags) | bits);
}

// Test-local right rotation used to compute expected loaded values. Written
// independently of the CPU implementation.
std::uint32_t rotateRightLocal(std::uint32_t value, unsigned bits) {
    bits &= 31u;
    if (bits == 0u) {
        return value;
    }
    return (value >> bits) | (value << (32u - bits));
}

// ---------------------------------------------------------------------------
// Instruction encoders.
// ---------------------------------------------------------------------------

// ARM single data transfer, immediate offset (bits 27:26 = 01, I = 0).
constexpr std::uint32_t armSdtImm(std::uint32_t cond, bool pre, bool add, bool byte,
                                  bool writeBackBit, bool load, std::uint32_t rn,
                                  std::uint32_t rd, std::uint32_t imm12) {
    return (cond << 28) | (1u << 26) | (pre ? (1u << 24) : 0u) |
           (add ? (1u << 23) : 0u) | (byte ? (1u << 22) : 0u) |
           (writeBackBit ? (1u << 21) : 0u) | (load ? (1u << 20) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) | (imm12 & 0xFFFu);
}

// ARM single data transfer, register offset with immediate shift (I = 1).
// shiftType: 0 = LSL, 1 = LSR, 2 = ASR, 3 = ROR.
constexpr std::uint32_t armSdtReg(std::uint32_t cond, bool pre, bool add, bool byte,
                                  bool writeBackBit, bool load, std::uint32_t rn,
                                  std::uint32_t rd, std::uint32_t rm,
                                  std::uint32_t shiftType, std::uint32_t imm5) {
    const std::uint32_t offset =
        ((imm5 & 0x1Fu) << 7) | ((shiftType & 3u) << 5) | (rm & 0xFu);
    return (cond << 28) | (1u << 26) | (1u << 25) | (pre ? (1u << 24) : 0u) |
           (add ? (1u << 23) : 0u) | (byte ? (1u << 22) : 0u) |
           (writeBackBit ? (1u << 21) : 0u) | (load ? (1u << 20) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) | offset;
}

// ARM halfword/signed transfer, 8-bit immediate split across bits 11:8 and
// 3:0. s/h: 01 = halfword (LDRH/STRH), 10 = signed byte (LDRSB),
// 11 = signed halfword (LDRSH).
constexpr std::uint32_t armHalfImm(std::uint32_t cond, bool pre, bool add,
                                   bool writeBackBit, bool load, std::uint32_t rn,
                                   std::uint32_t rd, bool s, bool h, std::uint32_t imm8) {
    return (cond << 28) | (pre ? (1u << 24) : 0u) | (add ? (1u << 23) : 0u) |
           (writeBackBit ? (1u << 21) : 0u) | (load ? (1u << 20) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) |
           (((imm8 >> 4) & 0xFu) << 8) | (1u << 7) | (s ? (1u << 6) : 0u) |
           (h ? (1u << 5) : 0u) | (1u << 4) | (imm8 & 0xFu);
}

// ARM halfword/signed transfer, register offset (bit 22 = 1, bits 11:8 = 0).
constexpr std::uint32_t armHalfReg(std::uint32_t cond, bool pre, bool add,
                                   bool writeBackBit, bool load, std::uint32_t rn,
                                   std::uint32_t rd, bool s, bool h, std::uint32_t rm) {
    return (cond << 28) | (pre ? (1u << 24) : 0u) | (add ? (1u << 23) : 0u) |
           (1u << 22) | (writeBackBit ? (1u << 21) : 0u) |
           (load ? (1u << 20) : 0u) | ((rn & 0xFu) << 16) |
           ((rd & 0xFu) << 12) | (1u << 7) | (s ? (1u << 6) : 0u) |
           (h ? (1u << 5) : 0u) | (1u << 4) | (rm & 0xFu);
}

// Thumb format 6: PC-relative load.
constexpr std::uint16_t thumbPcLoad(std::uint32_t rd, std::uint32_t word8) {
    return static_cast<std::uint16_t>(0x4800u | ((rd & 7u) << 8) |
                                      (word8 & 0xFFu));
}

// Thumb format 7: register-offset STR/STRB/LDR/LDRB (bit 9 = 0).
constexpr std::uint16_t thumbRegOffset(bool load, bool byte, std::uint32_t rd,
                                       std::uint32_t rb, std::uint32_t ro) {
    return static_cast<std::uint16_t>(0x5000u | (load ? (1u << 11) : 0u) |
                                      (byte ? (1u << 10) : 0u) |
                                      ((ro & 7u) << 6) | ((rb & 7u) << 3) |
                                      (rd & 7u));
}

// Thumb format 8: register-offset STRH/LDRH/LDRSB/LDRSH (bit 9 = 1).
constexpr std::uint16_t thumbRegHalf(bool h, bool s, std::uint32_t rd,
                                     std::uint32_t rb, std::uint32_t ro) {
    return static_cast<std::uint16_t>(0x5200u | (h ? (1u << 11) : 0u) |
                                      (s ? (1u << 10) : 0u) |
                                      ((ro & 7u) << 6) | ((rb & 7u) << 3) |
                                      (rd & 7u));
}

// Thumb format 9: immediate-offset word or byte load/store.
constexpr std::uint16_t thumbImmWordByte(bool byte, bool load, std::uint32_t rd,
                                         std::uint32_t rb, std::uint32_t imm5) {
    return static_cast<std::uint16_t>(0x6000u | (byte ? (1u << 12) : 0u) |
                                      (load ? (1u << 11) : 0u) |
                                      ((imm5 & 0x1Fu) << 6) | ((rb & 7u) << 3) |
                                      (rd & 7u));
}

// Thumb format 10: immediate-offset halfword load/store.
constexpr std::uint16_t thumbImmHalf(bool load, std::uint32_t rd, std::uint32_t rb,
                                     std::uint32_t imm5) {
    return static_cast<std::uint16_t>(0x8000u | (load ? (1u << 11) : 0u) |
                                      ((imm5 & 0x1Fu) << 6) | ((rb & 7u) << 3) |
                                      (rd & 7u));
}

// Thumb format 11: SP-relative word load/store.
constexpr std::uint16_t thumbSpRel(bool load, std::uint32_t rd, std::uint32_t word8) {
    return static_cast<std::uint16_t>(0x9000u | (load ? (1u << 11) : 0u) |
                                      ((rd & 7u) << 8) | (word8 & 0xFFu));
}

// ARM block data transfer (LDM/STM): bits 27:25 = 100.
constexpr std::uint32_t armBlock(std::uint32_t cond, bool pre, bool add,
                                 bool psrAndUser, bool writeBackBit, bool load,
                                 std::uint32_t rn, std::uint32_t regList) {
    return (cond << 28) | (1u << 27) | (pre ? (1u << 24) : 0u) |
           (add ? (1u << 23) : 0u) | (psrAndUser ? (1u << 22) : 0u) |
           (writeBackBit ? (1u << 21) : 0u) | (load ? (1u << 20) : 0u) |
           ((rn & 0xFu) << 16) | (regList & 0xFFFFu);
}

// Thumb format 14: PUSH (load = false) / POP (load = true). extra adds LR to
// a push or PC to a pop.
constexpr std::uint16_t thumbPushPop(bool load, bool extra, std::uint32_t regList) {
    return static_cast<std::uint16_t>(0xB400u | (load ? (1u << 11) : 0u) |
                                      (extra ? (1u << 8) : 0u) | (regList & 0xFFu));
}

// Thumb format 15: LDMIA (load = true) / STMIA on low registers.
constexpr std::uint16_t thumbMultiple(bool load, std::uint32_t rb, std::uint32_t regList) {
    return static_cast<std::uint16_t>(0xC000u | (load ? (1u << 11) : 0u) |
                                      ((rb & 7u) << 8) | (regList & 0xFFu));
}

// Thumb format 3: MOV Rd, #imm8 on low registers.
constexpr std::uint16_t thumbMovImm(std::uint32_t rd, std::uint32_t imm8) {
    return static_cast<std::uint16_t>(0x2000u | ((rd & 7u) << 8) | (imm8 & 0xFFu));
}

// ARM SWI.
constexpr std::uint32_t armSwi(std::uint32_t cond, std::uint32_t imm24) {
    return (cond << 28) | 0x0F000000u | (imm24 & 0x00FFFFFFu);
}

// Thumb format 17: SWI imm8.
constexpr std::uint16_t thumbSwi(std::uint32_t imm8) {
    return static_cast<std::uint16_t>(0xDF00u | (imm8 & 0xFFu));
}

// ---------------------------------------------------------------------------
// Assertion helpers.
// ---------------------------------------------------------------------------

void expectSingleAccess(const RecordingBus& bus, DataAccess::Kind kind,
                        std::uint32_t width, std::uint32_t address,
                        std::uint32_t value) {
    DUET_CHECK(bus.dataAccessCount() == 1u);
    if (bus.dataAccessCount() != 1u) {
        return;
    }
    const DataAccess& access = bus.dataAccesses()[0];
    DUET_CHECK(access.kind == kind);
    DUET_CHECK(access.width == width);
    DUET_CHECK(access.address == address);
    DUET_CHECK(access.value == value);
    DUET_CHECK(access.ok);
    DUET_CHECK(!bus.misalignedDataCall());
    DUET_CHECK(!bus.cpuMismatch());
}

// Like expectSingleAccess, but for an access the bus rejected.
void expectFailedAccess(const RecordingBus& bus, DataAccess::Kind kind,
                        std::uint32_t width, std::uint32_t address,
                        std::uint32_t value) {
    DUET_CHECK(bus.dataAccessCount() == 1u);
    if (bus.dataAccessCount() != 1u) {
        return;
    }
    const DataAccess& access = bus.dataAccesses()[0];
    DUET_CHECK(access.kind == kind);
    DUET_CHECK(access.width == width);
    DUET_CHECK(access.address == address);
    DUET_CHECK(access.value == value);
    DUET_CHECK(!access.ok);
    DUET_CHECK(!bus.misalignedDataCall());
    DUET_CHECK(!bus.cpuMismatch());
}

struct CpuSnapshot {
    std::uint32_t pc = 0u;
    std::uint32_t cpsr = 0u;
    std::array<std::uint32_t, 16> regs{};
};

CpuSnapshot snapshot(const Cpu& cpu) {
    CpuSnapshot s;
    s.pc = cpu.pc();
    s.cpsr = cpu.cpsr();
    for (std::uint8_t i = 0u; i < 16u; ++i) {
        s.regs[i] = cpu.reg(i);
    }
    return s;
}

void expectUnchanged(const Cpu& cpu, const CpuSnapshot& s) {
    DUET_CHECK(cpu.pc() == s.pc);
    DUET_CHECK(cpu.cpsr() == s.cpsr);
    for (std::uint8_t i = 0u; i < 16u; ++i) {
        DUET_CHECK(cpu.reg(i) == s.regs[i]);
    }
}

// Verifies that a rejected encoding performed no data access and left the
// CPU state untouched.
void expectRejected(const RecordingBus& bus, StepResult result) {
    DUET_CHECK(result == StepResult::Unimplemented);
    DUET_CHECK(bus.dataAccessCount() == 0u);
    DUET_CHECK(!bus.misalignedDataCall());
    DUET_CHECK(!bus.cpuMismatch());
}

// True when the bus saw no misaligned call and no wrong-CPU call.
void expectBusClean(const RecordingBus& bus) {
    DUET_CHECK(!bus.misalignedDataCall());
    DUET_CHECK(!bus.misalignedFetchCall());
    DUET_CHECK(!bus.cpuMismatch());
}

// Checks one recorded word access at the given index of the bus log.
void expectAccess(const RecordingBus& bus, std::size_t index, DataAccess::Kind kind,
                  std::uint32_t address, std::uint32_t value, bool ok = true) {
    DUET_CHECK(bus.dataAccessCount() > index);
    if (bus.dataAccessCount() <= index) {
        return;
    }
    const DataAccess& access = bus.dataAccesses()[index];
    DUET_CHECK(access.kind == kind);
    DUET_CHECK(access.width == 4u);
    DUET_CHECK(access.address == address);
    DUET_CHECK(access.value == value);
    DUET_CHECK(access.ok == ok);
}

// Distinct per-word pattern used to detect unintended writes.
std::uint32_t wordAt(std::uint32_t address) {
    return 0xA5A50000u ^ (address << 2);
}

// ---------------------------------------------------------------------------
// ARM single data transfer: immediate offsets.
// ---------------------------------------------------------------------------

void testArmSingleDataTransferImmediate() {
    // Encoder sanity against documented encodings.
    DUET_CHECK(armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 4u) ==
               0xE5910004u);  // LDR R0,[R1,#4]
    DUET_CHECK(armSdtImm(0xEu, false, true, true, false, true, 1u, 0u, 4u) ==
               0xE4D10004u);  // LDRB R0,[R1],#4
    DUET_CHECK(armSdtImm(0xEu, true, true, false, false, false, 1u, 2u, 4u) ==
               0xE5812004u);  // STR R2,[R1,#4]
    DUET_CHECK(armSdtImm(0xEu, true, false, true, true, false, 4u, 3u, 7u) ==
               0xE5643007u);  // STRB R3,[R4,#-7]!
    DUET_CHECK(armSdtImm(0xEu, false, false, false, false, false, 1u, 2u, 4u) ==
               0xE4012004u);  // STR R2,[R1],#-4

    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R0, [R1, #4]: loads the addressed word, no writeback, and the
        // flags keep the N/Z/C/V bits they had before the instruction.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, true, true, false);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(model, kData + 0x100u, 0x11111111u);
            bus.memory().write32(model, kData + 0x104u, 0xCAFEBABEu);
            bus.memory().write32(model, kData + 0x108u, 0x22222222u);
            bus.memory().write32(model, kArmPc, 0xE5910004u);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xCAFEBABEu);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x104u, 0xCAFEBABEu);
        }

        // STR R2, [R1, #4]: stores the word and leaves neighbours alone.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, true, false, false, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(model, kData + 0x100u, 0x11111111u);
            bus.memory().write32(model, kData + 0x104u, 0x22222222u);
            bus.memory().write32(model, kData + 0x108u, 0x33333333u);
            bus.memory().write32(model, kArmPc, 0xE5812004u);
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x55667788u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(2u) == 0x55667788u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x104u, 0x55667788u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0x11111111u);
            DUET_CHECK(bus.memory().read32(model, kData + 0x104u, word));
            DUET_CHECK(word == 0x55667788u);
            DUET_CHECK(bus.memory().read32(model, kData + 0x108u, word));
            DUET_CHECK(word == 0x33333333u);
        }

        // LDRB R0, [R1, #3]: zero-extends the top byte (bit 7 set) into the
        // whole destination register.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(model, kData + 0x100u, 0x80FEBABEu);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, true, false, true, 1u, 0u, 3u));
            cpu.setReg(0u, 0xFFFFFFFFu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x00000080u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kRead, 1u, kData + 0x103u, 0x80u);
        }

        // STRB R0, [R1, #1]: stores only the low byte of the register.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0xCAFEBABEu);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, true, false, false, 1u, 0u, 1u));
            cpu.setReg(0u, 0x123456AAu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x123456AAu);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            expectSingleAccess(bus, kWrite, 1u, kData + 0x101u, 0xAAu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0xCAFEAABEu);  // byte 1 (0xBA) replaced by 0xAA
        }

        // LDR R0, [R1], #4: post-indexed; loads from the old address and then
        // writes the base back.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0xF0u, 0x0BADF00Du);
            bus.memory().write32(model, kData + 0xF4u, 0x11111111u);
            bus.memory().write32(model, kArmPc, 0xE4910004u);
            cpu.setReg(1u, kData + 0xF0u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0BADF00Du);
            DUET_CHECK(cpu.reg(1u) == kData + 0xF4u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            expectSingleAccess(bus, kRead, 4u, kData + 0xF0u, 0x0BADF00Du);
        }

        // LDR R0, [R1, #-4]!: pre-indexed down with writeback; the access is
        // at the decremented address.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x0000C0DEu);
            bus.memory().write32(model, kData + 0x104u, 0x0000BEEFu);
            bus.memory().write32(model, kArmPc, 0xE5310004u);
            cpu.setReg(1u, kData + 0x104u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0000C0DEu);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x100u, 0x0000C0DEu);
        }

        // STR R2, [R1], #-4: post-indexed down; stores at the old address
        // and writes back the decremented base.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, 0xE4012004u);
            cpu.setReg(1u, kData + 0x104u);
            cpu.setReg(2u, 0xFEEDFACEu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x104u, 0xFEEDFACEu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x104u, word));
            DUET_CHECK(word == 0xFEEDFACEu);
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0u);
        }

        // Zero offset: LDR R0, [R1] touches exactly R1 with no writeback.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x180u, 0x1234ABCDu);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
            cpu.setReg(1u, kData + 0x180u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x1234ABCDu);
            DUET_CHECK(cpu.reg(1u) == kData + 0x180u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x180u, 0x1234ABCDu);
        }

        // Maximum immediate offset (0xFFF) with subtract. The base is placed
        // three bytes past a word boundary, so the word load also shows the
        // pre-ARMv6 rotation behavior.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            const std::uint32_t value = 0x77777777u;
            const std::uint32_t base = kData + 0x200u + 0xFFFu + 3u;
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x200u, value);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, false, false, false, true, 1u, 0u, 0xFFFu));
            cpu.setReg(1u, base);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == rotateRightLocal(value, 24u));
            DUET_CHECK(cpu.reg(1u) == base);
            expectSingleAccess(bus, kRead, 4u, kData + 0x200u,
                               rotateRightLocal(value, 24u));
        }
    }
}

// ---------------------------------------------------------------------------
// ARM single data transfer: full addressing-mode matrix.
// ---------------------------------------------------------------------------

void testArmSingleDataTransferMatrix() {
    const std::uint32_t base = kData + 0x400u;
    const std::uint32_t offset = 0x10u;
    const std::uint32_t loadWord = 0x8899AABBu;
    const std::uint32_t loadByteInLane = 0xBBu;
    const std::uint32_t storeValue = 0x55667788u;
    const std::uint32_t storeByte = 0x88u;
    const std::uint32_t storeOld = 0xFFFFFFFFu;

    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        const std::uint32_t cpsrBase = Cpu(model).cpsr();

        for (int preBit = 0; preBit < 2; ++preBit) {
            for (int addBit = 0; addBit < 2; ++addBit) {
                for (int wBit = 0; wBit < 2; ++wBit) {
                    for (int loadBit = 0; loadBit < 2; ++loadBit) {
                        for (int byteBit = 0; byteBit < 2; ++byteBit) {
                            for (int regBit = 0; regBit < 2; ++regBit) {
                                const bool pre = preBit != 0;
                                const bool add = addBit != 0;
                                const bool w = wBit != 0;
                                const bool load = loadBit != 0;
                                const bool byte = byteBit != 0;
                                const bool reg = regBit != 0;
                                // Post-indexed forms write back regardless of
                                // the W bit (P = 0, W = 1 is LDRT/STRT, which
                                // runs like an ordinary post-indexed transfer).
                                const bool writeBack = !pre || w;

                                Cpu cpu(model);
                                setArmState(cpu, kArmPc);
                                bus.clearAccesses();

                                const std::uint32_t instruction =
                                    reg ? armSdtReg(0xEu, pre, add, byte, w, load, 2u, 3u,
                                                    4u, 0u, 0u)
                                        : armSdtImm(0xEu, pre, add, byte, w, load, 2u, 3u,
                                                    offset);
                                bus.memory().write32(model, kArmPc, instruction);
                                cpu.setReg(2u, base);
                                cpu.setReg(3u, load ? 0xDEADBEEFu : storeValue);
                                cpu.setReg(4u, offset);

                                const std::uint32_t index =
                                    add ? (base + offset) : (base - offset);
                                const std::uint32_t address = pre ? index : base;
                                const std::uint32_t aligned = address & ~3u;
                                const unsigned shift = (address & 3u) * 8u;

                                if (load) {
                                    bus.memory().write32(model, aligned, loadWord);
                                } else {
                                    bus.memory().write32(model, aligned, storeOld);
                                }

                                DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                                DUET_CHECK(cpu.pc() == kArmPc + 4u);
                                DUET_CHECK(cpu.cpsr() == cpsrBase);
                                DUET_CHECK(cpu.reg(2u) == (writeBack ? index : base));
                                expectSingleAccess(
                                    bus, load ? kRead : kWrite, byte ? 1u : 4u,
                                    byte ? address : aligned,
                                    load ? (byte ? loadByteInLane : loadWord)
                                         : (byte ? storeByte : storeValue));

                                if (load) {
                                    const std::uint32_t expected =
                                        byte ? loadByteInLane
                                             : rotateRightLocal(loadWord, shift);
                                    DUET_CHECK(cpu.reg(3u) == expected);
                                } else {
                                    DUET_CHECK(cpu.reg(3u) == storeValue);
                                    std::uint32_t word = 0u;
                                    DUET_CHECK(bus.memory().read32(model, aligned, word));
                                    if (byte) {
                                        const std::uint32_t mask = 0xFFu << shift;
                                        DUET_CHECK(word ==
                                                   ((storeOld & ~mask) | (storeByte << shift)));
                                    } else {
                                        DUET_CHECK(word == storeValue);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// ARM single data transfer: register offsets and shifts.
// ---------------------------------------------------------------------------

void testArmShiftedOffsets() {
    // Encoder sanity: LDR R0, [R1, R2, LSL #1] and STR R2, [R1, R3].
    DUET_CHECK(armSdtReg(0xEu, true, true, false, false, true, 1u, 0u, 2u, 0u, 1u) ==
               0xE7910082u);
    DUET_CHECK(armSdtReg(0xEu, true, true, false, false, false, 1u, 2u, 3u, 0u, 0u) ==
               0xE7812003u);

    struct ShiftCase {
        const char* name;
        std::uint32_t rmValue;
        std::uint32_t shiftType;  // 0 LSL, 1 LSR, 2 ASR, 3 ROR
        std::uint32_t imm5;
        bool carryIn;
        bool add;
        std::uint32_t expectedOffset;  // shifted register value, modulo 2^32
    };
    // The carry-in column matters only for ROR #0 (RRX). Offsets are applied
    // modulo 2^32, so wrapping offsets such as 0x80000000 still resolve to a
    // mapped address once the base register is chosen accordingly.
    static const ShiftCase cases[] = {
        {"LSL #0", 0x00000040u, 0u, 0u, false, true, 0x00000040u},
        {"LSL #2", 0x00000010u, 0u, 2u, false, true, 0x00000040u},
        {"LSL #4 of negative value", 0xF0000004u, 0u, 4u, false, true, 0x00000040u},
        {"LSL #31 keeps bit 31", 0x00000003u, 0u, 31u, false, true, 0x80000000u},
        {"LSR #1", 0x00000400u, 1u, 1u, false, true, 0x00000200u},
        {"LSR #32 clears", 0x80000000u, 1u, 0u, false, true, 0x00000000u},
        {"LSR #32 of zero", 0x00000000u, 1u, 0u, false, true, 0x00000000u},
        {"ASR #4 sign fill", 0x80000000u, 2u, 4u, false, true, 0xF8000000u},
        {"ASR #32 positive", 0x7FFFFFFFu, 2u, 0u, false, true, 0x00000000u},
        {"ASR #32 negative", 0x80000000u, 2u, 0u, false, true, 0xFFFFFFFFu},
        {"ROR #4", 0x00000001u, 3u, 4u, false, true, 0x10000000u},
        {"ROR #8", 0x12345678u, 3u, 8u, false, true, 0x78123456u},
        {"RRX carry in 0", 0x00000002u, 3u, 0u, false, true, 0x00000001u},
        {"RRX carry in 1", 0x00000002u, 3u, 0u, true, true, 0x80000001u},
        {"RRX carry in 1, odd, subtract", 0x00000001u, 3u, 0u, true, false, 0x80000000u},
    };

    const std::uint32_t dataWord = 0x44332211u;

    for (const CpuModel model : {kArm7, kArm9}) {
        std::uint32_t caseIndex = 0u;
        for (const ShiftCase& testCase : cases) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, false, testCase.carryIn, false);
            const std::uint32_t cpsr = cpu.cpsr();

            // A mapped byte address that the CPU must reach when the offset
            // is computed correctly.
            const std::uint32_t expectedAddress = kData + 0x100u + caseIndex * 8u;
            ++caseIndex;
            const std::uint32_t aligned = expectedAddress & ~3u;
            const unsigned bitShift = (expectedAddress & 3u) * 8u;
            const std::uint32_t expectedByte = (dataWord >> bitShift) & 0xFFu;

            const std::uint32_t base =
                testCase.add ? (expectedAddress - testCase.expectedOffset)
                             : (expectedAddress + testCase.expectedOffset);

            bus.memory().write32(model, aligned, dataWord);
            bus.memory().write32(
                model, kArmPc,
                armSdtReg(0xEu, true, testCase.add, true, false, true, 2u, 3u, 4u,
                          testCase.shiftType, testCase.imm5));
            cpu.setReg(2u, base);
            cpu.setReg(3u, 0xDEADBEEFu);
            cpu.setReg(4u, testCase.rmValue);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == expectedByte);
            DUET_CHECK(cpu.reg(2u) == base);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kRead, 1u, expectedAddress, expectedByte);
        }
    }

    // LSR #1 with W set: the shifted value is used for the writeback too.
    // LDR R0, [R1, R2, LSR #1]! with R1 = data, R2 = 0x80:
    // address = data + 0x40, R1 becomes data + 0x40.
    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        Cpu cpu(model);
        const std::uint32_t address = kData + 0x40u;
        setArmState(cpu, kArmPc);
        bus.memory().write32(model, address, 0x01020304u);
        bus.memory().write32(
            model, kArmPc,
            armSdtReg(0xEu, true, true, false, true, true, 1u, 0u, 2u, 1u, 1u));
        cpu.setReg(1u, kData);
        cpu.setReg(2u, 0x80u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x01020304u);
        DUET_CHECK(cpu.reg(1u) == address);
        expectSingleAccess(bus, kRead, 4u, address, 0x01020304u);
    }

    // Post-indexed register offset: LDR R0, [R1], R2, LSL #2. Loads from the
    // old base and adds the shifted offset afterwards.
    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        Cpu cpu(model);
        setArmState(cpu, kArmPc);
        bus.memory().write32(model, kData + 0x60u, 0xAABBCCDDu);
        bus.memory().write32(
            model, kArmPc,
            armSdtReg(0xEu, false, true, false, false, true, 1u, 0u, 2u, 0u, 2u));
        cpu.setReg(1u, kData + 0x60u);
        cpu.setReg(2u, 0x10u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0xAABBCCDDu);
        DUET_CHECK(cpu.reg(1u) == kData + 0xA0u);
        expectSingleAccess(bus, kRead, 4u, kData + 0x60u, 0xAABBCCDDu);
    }
}

// ---------------------------------------------------------------------------
// ARM single data transfer: PC as base and store source.
// ---------------------------------------------------------------------------

void testArmPcBaseAndSource() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R0, [R15, #0]: the base is the instruction address plus 8.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc + 8u, 0x13579BDFu);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, true, 15u, 0u, 0u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x13579BDFu);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            expectSingleAccess(bus, kRead, 4u, kArmPc + 8u, 0x13579BDFu);
        }

        // LDR R0, [R15, R2]: register offset is added to PC+8.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc + 8u + 0x10u, 0x2468ACE0u);
            bus.memory().write32(
                model, kArmPc,
                armSdtReg(0xEu, true, true, false, false, true, 15u, 0u, 2u, 0u, 0u));
            cpu.setReg(2u, 0x10u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x2468ACE0u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            expectSingleAccess(bus, kRead, 4u, kArmPc + 8u + 0x10u, 0x2468ACE0u);
        }

        // STR R0, [R15, #-4]: stores at (PC + 8) - 4 = PC + 4.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, false, false, false, false, 15u, 0u, 4u));
            cpu.setReg(0u, 0x01020304u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.reg(15u) == kArmPc + 12u);
            expectSingleAccess(bus, kWrite, 4u, kArmPc + 4u, 0x01020304u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kArmPc + 4u, word));
            DUET_CHECK(word == 0x01020304u);
        }

        // STR R15, [R1]: storing the PC writes the instruction address plus
        // 12 on both models (documented ARM7TDMI choice applied uniformly).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, false, 1u, 15u, 0u));
            cpu.setReg(1u, kData + 0x80u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x80u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x80u, kArmPc + 12u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x80u, word));
            DUET_CHECK(word == kArmPc + 12u);
        }

        // STRB R15, [R1, #1]: byte stores of the PC are UNPREDICTABLE and
        // are refused before any bus access (see testArmRejectedForms).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x80u, 0xFFFFFFFFu);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, true, false, false, 1u, 15u, 1u));
            cpu.setReg(1u, kData + 0x80u);
            const CpuSnapshot before = snapshot(cpu);
            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x80u, word));
            DUET_CHECK(word == 0xFFFFFFFFu);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM single data transfer: unaligned word loads and stores.
// ---------------------------------------------------------------------------

void testArmUnalignedWordLoadRotation() {
    const std::uint32_t raw = 0x11223344u;
    for (const CpuModel model : {kArm7, kArm9}) {
        for (std::uint32_t misalign = 1u; misalign <= 3u; ++misalign) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, raw);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, misalign));
            cpu.setReg(1u, kData + 0x100u);

            const std::uint32_t expected = rotateRightLocal(raw, misalign * 8u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == expected);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            // The bus only ever sees the aligned word address and the raw
            // stored word; the rotation happens in the CPU.
            expectSingleAccess(bus, kRead, 4u, kData + 0x100u, raw);
        }

        // Explicit expected values for the three rotation amounts.
        static const std::uint32_t expectedByMisalign[4] = {
            0x11223344u, 0x44112233u, 0x33441122u, 0x22334411u};
        for (std::uint32_t misalign = 0u; misalign <= 3u; ++misalign) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, raw);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, misalign));
            cpu.setReg(1u, kData + 0x100u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == expectedByMisalign[misalign]);
        }

        // Word stores ignore address bits 1:0 and write the aligned word.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x11111111u);
            bus.memory().write32(model, kData + 0x104u, 0x22222222u);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, false, 1u, 2u, 2u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0xA1B2C3D4u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x100u, 0xA1B2C3D4u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0xA1B2C3D4u);
            DUET_CHECK(bus.memory().read32(model, kData + 0x104u, word));
            DUET_CHECK(word == 0x22222222u);
        }

        // Post-indexed unaligned word store: writeback adds bits 1:0 into
        // the base like any other offset, even though the access is aligned.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, false, true, false, false, false, 1u, 2u, 3u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x55555555u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x103u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x100u, 0x55555555u);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM halfword and signed data transfers.
// ---------------------------------------------------------------------------

void testArmHalfwordTransfers() {
    // Encoder sanity against documented encodings.
    DUET_CHECK(armHalfReg(0xEu, true, true, false, true, 1u, 0u, false, true, 0u) ==
               0xE1D100B0u);  // LDRH R0,[R1,R0]
    DUET_CHECK(armHalfImm(0xEu, true, false, true, true, 1u, 0u, false, true, 2u) ==
               0xE13100B2u);  // LDRH R0,[R1,#-2]!
    DUET_CHECK(armHalfImm(0xEu, true, true, false, true, 1u, 0u, false, true, 0xA5u) ==
               0xE1910AB5u);  // LDRH R0,[R1,#0xA5]

    for (const CpuModel model : {kArm7, kArm9}) {
        // LDRH, LDRSH, LDRSB against the same word. All zero-extend or
        // sign-extend into the full 32-bit destination and preserve flags.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, true, true, true, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(model, kData + 0x100u, 0x80017FFFu);
            cpu.setReg(1u, kData + 0x100u);

            // LDRH R0, [R1, #0] -> 0x00007FFF
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, false, true, 0u));
            cpu.setReg(0u, 0xFFFFFFFFu);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x00007FFFu);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0x7FFFu);

            // LDRSH R0, [R1, #2] -> 0xFFFF8001
            bus.clearAccesses();
            setArmState(cpu, kArmPc + 4u);
            bus.memory().write32(
                model, kArmPc + 4u,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, true, 2u));
            cpu.setReg(0u, 0x12345678u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xFFFF8001u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kArmPc + 8u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kRead, 2u, kData + 0x102u, 0x8001u);

            // LDRSH R0, [R1, #0] with a positive halfword -> 0x00007FFF
            bus.clearAccesses();
            bus.memory().write32(
                model, kArmPc + 8u,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, true, 0u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x00007FFFu);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0x7FFFu);

            // LDRSB R0, [R1, #3] -> 0xFFFFFF80
            bus.clearAccesses();
            setArmState(cpu, kArmPc + 12u);
            bus.memory().write32(
                model, kArmPc + 12u,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, false, 3u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xFFFFFF80u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kRead, 1u, kData + 0x103u, 0x80u);

            // LDRSB R0, [R1, #0] -> 0xFFFFFFFF (byte 0xFF in 0x80017FFF)
            bus.clearAccesses();
            setArmState(cpu, kArmPc + 16u);
            bus.memory().write32(
                model, kArmPc + 16u,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, false, 0u));
            cpu.setReg(0u, 0x12345678u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xFFFFFFFFu);
            expectSingleAccess(bus, kRead, 1u, kData + 0x100u, 0xFFu);

            // LDRSB R0, [R1, #1] -> 0x0000007F (positive byte)
            bus.clearAccesses();
            setArmState(cpu, kArmPc + 20u);
            bus.memory().write32(
                model, kArmPc + 20u,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, false, 1u));
            cpu.setReg(0u, 0xFFFF0000u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0000007Fu);
            expectSingleAccess(bus, kRead, 1u, kData + 0x101u, 0x7Fu);
        }

        // STRH R2, [R1, #2]: stores the low halfword only.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, true, false, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(model, kData + 0x100u, 0x11223344u);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, false, false, 1u, 2u, false, true, 2u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x1234ABCDu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(2u) == 0x1234ABCDu);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x102u, 0xABCDu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0xABCD3344u);
        }

        // Split immediate: 0xF4 has high nibble 0xF (bits 11:8) and low nibble
        // 4 (bits 3:0). Distinct data at +0x04 and +0xF4 proves both halves
        // of the offset are decoded.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write16(model, kData + 0x104u, 0x1111u);
            bus.memory().write16(model, kData + 0x1F4u, 0x5A5Au);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, false, true, 0xF4u));
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x5A5Au);
            expectSingleAccess(bus, kRead, 2u, kData + 0x1F4u, 0x5A5Au);
        }

        // Register offset, down direction, pre-index:
        //   LDRH R0, [R1, -R2]  with R1 = data+0x104, R2 = 4 -> data+0x100
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write16(model, kData + 0x100u, 0xBEEFu);
            bus.memory().write16(model, kData + 0x104u, 0xDEADu);
            bus.memory().write32(
                model, kArmPc,
                armHalfReg(0xEu, true, false, false, true, 1u, 0u, false, true, 2u));
            cpu.setReg(1u, kData + 0x104u);
            cpu.setReg(2u, 4u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xBEEFu);
            DUET_CHECK(cpu.reg(1u) == kData + 0x104u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0xBEEFu);
        }

        // LDRH R0, [R1, #-2]! (encoding 0xE13100B2): pre-indexed down with
        // writeback, access at the decremented address.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x0000BEEFu);
            bus.memory().write16(model, kData + 0x102u, 0xDEADu);
            bus.memory().write32(model, kArmPc, 0xE13100B2u);
            cpu.setReg(1u, kData + 0x102u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xBEEFu);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0xBEEFu);
        }

        // LDRH R0, [R1], #2: post-indexed; loads at the old base, then adds
        // the offset to the base.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write16(model, kData + 0x100u, 0x1234u);
            bus.memory().write16(model, kData + 0x102u, 0x5678u);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, false, true, false, true, 1u, 0u, false, true, 2u));
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x1234u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x102u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0x1234u);
        }

        // STRH R2, [R1], #2: post-indexed store; writes at the old base and
        // adds the offset to the base.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc,
                                 armHalfImm(0xEu, false, true, false, false, 1u, 2u,
                                            false, true, 2u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0xFFFF4321u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x102u);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x100u, 0x4321u);
            std::uint16_t half = 0u;
            DUET_CHECK(bus.memory().read16(model, kData + 0x100u, half));
            DUET_CHECK(half == 0x4321u);
            DUET_CHECK(bus.memory().read16(model, kData + 0x102u, half));
            DUET_CHECK(half == 0u);
        }

        // STRH R2, [R1, R3]: register offset with writeback (W set).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armHalfReg(0xEu, true, true, true, false, 1u, 2u, false, true, 3u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x0000CAFEu);
            cpu.setReg(3u, 0x200u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x300u);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x300u, 0xCAFEu);
            std::uint16_t half = 0u;
            DUET_CHECK(bus.memory().read16(model, kData + 0x300u, half));
            DUET_CHECK(half == 0xCAFEu);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM halfword and signed data transfers: full addressing-mode matrix.
// ---------------------------------------------------------------------------

void testArmHalfwordMatrix() {
    const std::uint32_t base = kData + 0x600u;
    // Fits both the 8-bit immediate field and the register offset.
    const std::uint32_t offset = 0xC0u;

    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        const std::uint32_t cpsrBase = Cpu(model).cpsr();

        // op: 0 = LDRH, 1 = STRH, 2 = LDRSB, 3 = LDRSH
        for (int op = 0; op < 4; ++op) {
            const bool load = op != 1;
            const bool s = op >= 2;
            const bool h = op != 2;
            for (int preBit = 0; preBit < 2; ++preBit) {
                for (int addBit = 0; addBit < 2; ++addBit) {
                    for (int wBit = 0; wBit < 2; ++wBit) {
                        for (int regBit = 0; regBit < 2; ++regBit) {
                            const bool pre = preBit != 0;
                            const bool add = addBit != 0;
                            const bool w = wBit != 0;
                            const bool reg = regBit != 0;
                            const bool writeBack = !pre || w;

                            Cpu cpu(model);
                            setArmState(cpu, kArmPc);
                            bus.clearAccesses();

                            const std::uint32_t instruction =
                                reg ? armHalfReg(0xEu, pre, add, w, load, 2u, 3u, s, h,
                                                 4u)
                                    : armHalfImm(0xEu, pre, add, w, load, 2u, 3u, s, h,
                                                 offset);
                            bus.memory().write32(model, kArmPc, instruction);
                            cpu.setReg(2u, base);
                            cpu.setReg(3u, load ? 0xDEADBEEFu : 0x1234ABCDu);
                            cpu.setReg(4u, offset);

                            const std::uint32_t index =
                                add ? (base + offset) : (base - offset);
                            const std::uint32_t address = pre ? index : base;

                            if (load) {
                                if (s && !h) {
                                    bus.memory().write8(model, address, 0x80u);
                                } else {
                                    bus.memory().write16(model, address, 0x8001u);
                                }
                            } else {
                                bus.memory().write32(model, address & ~3u,
                                                     0xFFFFFFFFu);
                            }

                            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                            DUET_CHECK(cpu.pc() == kArmPc + 4u);
                            DUET_CHECK(cpu.cpsr() == cpsrBase);
                            DUET_CHECK(cpu.reg(2u) == (writeBack ? index : base));

                            if (op == 0) {
                                expectSingleAccess(bus, kRead, 2u, address, 0x8001u);
                                DUET_CHECK(cpu.reg(3u) == 0x00008001u);
                            } else if (op == 1) {
                                expectSingleAccess(bus, kWrite, 2u, address, 0xABCDu);
                                DUET_CHECK(cpu.reg(3u) == 0x1234ABCDu);
                                std::uint16_t half = 0u;
                                DUET_CHECK(bus.memory().read16(model, address, half));
                                DUET_CHECK(half == 0xABCDu);
                            } else if (op == 2) {
                                expectSingleAccess(bus, kRead, 1u, address, 0x80u);
                                DUET_CHECK(cpu.reg(3u) == 0xFFFFFF80u);
                            } else {
                                expectSingleAccess(bus, kRead, 2u, address, 0x8001u);
                                DUET_CHECK(cpu.reg(3u) == 0xFFFF8001u);
                            }
                        }
                    }
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// ARM word loads into the PC: ARM7TDMI vs ARM946E-S behavior.
// ---------------------------------------------------------------------------

void testArmLoadPc() {
    // ARM946E-S (ARMv5T): bit 0 of the loaded value selects Thumb state,
    // and bits[1:0] == 0b10 is not a valid target.
    {
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        setFlags(cpu, false, true, false, true);
        const std::uint32_t flagsBefore = cpu.cpsr() & allFlags;
        bus.memory().write32(kArm9, kData + 0x100u, 0x02001235u);  // bit 0 set, bits 1:0 = 01
        bus.memory().write32(
            kArm9, kArmPc,
            armSdtImm(0xEu, true, true, false, false, true, 1u, 15u, 0u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK((cpu.cpsr() & kCpsrT) != 0u);
        DUET_CHECK(cpu.pc() == 0x02001234u);
        DUET_CHECK((cpu.cpsr() & allFlags) == flagsBefore);
        DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
        expectSingleAccess(bus, kRead, 4u, kData + 0x100u, 0x02001235u);
    }

    {
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm9, kData + 0x100u, 0x02001234u);  // bit 0 clear
        bus.memory().write32(
            kArm9, kArmPc,
            armSdtImm(0xEu, true, true, false, false, true, 1u, 15u, 0u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001234u);
    }

    {
        // bits[1:0] == 0b11: bit 0 selects Thumb and bit 1 is preserved in
        // the target (PC = value & ~1, not & ~3).
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm9, kData + 0x100u, 0x02001237u);  // bits 1:0 = 11
        bus.memory().write32(
            kArm9, kArmPc,
            armSdtImm(0xEu, true, true, false, false, true, 1u, 15u, 0u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001236u);
        expectSingleAccess(bus, kRead, 4u, kData + 0x100u, 0x02001237u);
    }

    {
        // bits[1:0] == 0b10 is an invalid ARMv5T branch target: the load is
        // refused without changing any state. The data read still happens
        // (it is how the value is obtained), but nothing is written back.
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm9, kData + 0x104u, 0x02001232u);
        bus.memory().write32(
            kArm9, kArmPc,
            armSdtImm(0xEu, true, true, false, true, true, 1u, 15u, 4u));
        cpu.setReg(1u, kData + 0x100u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::Unimplemented);
        expectUnchanged(cpu, before);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(bus.dataAccessCount() == 1u);
        if (bus.dataAccessCount() == 1u) {
            const DataAccess& access = bus.dataAccesses()[0];
            DUET_CHECK(access.kind == kRead);
            DUET_CHECK(access.width == 4u);
            DUET_CHECK(access.address == kData + 0x104u);
            DUET_CHECK(access.value == 0x02001232u);
            DUET_CHECK(access.ok);
        }
    }

    // ARM946E-S: writeback is applied even when the load branches.
    {
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm9, kData + 0x104u, 0x02001235u);
        bus.memory().write32(
            kArm9, kArmPc,
            armSdtImm(0xEu, true, true, false, true, true, 1u, 15u, 4u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(1u) == kData + 0x104u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001234u);
        expectSingleAccess(bus, kRead, 4u, kData + 0x104u, 0x02001235u);
    }

    // ARM7TDMI: the loaded value is word-aligned and the instruction-set
    // state is left unchanged (bit 0 does not select Thumb).
    {
        RecordingBus bus(kArm7);
        Cpu cpu(kArm7);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm7, kData + 0x100u, 0x02001235u);
        bus.memory().write32(
            kArm7, kArmPc,
            armSdtImm(0xEu, true, true, false, false, true, 1u, 15u, 0u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001234u);
        DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
    }

    {
        // ARM7TDMI: bits[1:0] == 0b10 still loads; the target is aligned
        // down to a word boundary and stays in ARM state.
        RecordingBus bus(kArm7);
        Cpu cpu(kArm7);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm7, kData + 0x100u, 0x02001232u);
        bus.memory().write32(
            kArm7, kArmPc,
            armSdtImm(0xEu, true, true, false, false, true, 1u, 15u, 0u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001230u);
    }

    {
        // ARM7TDMI: load into PC with pre-index writeback.
        RecordingBus bus(kArm7);
        Cpu cpu(kArm7);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm7, kData + 0x104u, 0x02001235u);
        bus.memory().write32(
            kArm7, kArmPc,
            armSdtImm(0xEu, true, true, false, true, true, 1u, 15u, 4u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(1u) == kData + 0x104u);
        DUET_CHECK(!cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001234u);
    }

    {
        // Post-indexed load into PC on ARM946E-S: the base is written back
        // from the old value, and the loaded value comes from the old base.
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        bus.memory().write32(kArm9, kData + 0x100u, 0x02001301u);
        bus.memory().write32(
            kArm9, kArmPc,
            armSdtImm(0xEu, false, true, false, false, true, 1u, 15u, 4u));
        cpu.setReg(1u, kData + 0x100u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(1u) == kData + 0x104u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == 0x02001300u);
        expectSingleAccess(bus, kRead, 4u, kData + 0x100u, 0x02001301u);
    }
}

// ---------------------------------------------------------------------------
// ARM load/store: architecturally UNPREDICTABLE or unsupported forms.
// ---------------------------------------------------------------------------

void testArmRejectedForms() {
    struct RejectCase {
        std::uint32_t instruction;
        const char* description;
    };
    static const RejectCase cases[] = {
        // Single data transfer: writeback colliding with Rd (loads and stores).
        {armSdtImm(0xEu, false, true, false, false, true, 0u, 0u, 4u), "LDR R0,[R0],#4"},
        {armSdtImm(0xEu, true, true, false, true, true, 0u, 0u, 4u), "LDR R0,[R0,#4]!"},
        {armSdtImm(0xEu, false, true, false, false, false, 0u, 0u, 4u), "STR R0,[R0],#4"},
        {armSdtImm(0xEu, true, true, false, true, false, 0u, 0u, 4u), "STR R0,[R0,#4]!"},
        {armSdtImm(0xEu, false, true, true, false, false, 0u, 0u, 4u), "STRB R0,[R0],#4"},
        {armSdtReg(0xEu, false, true, false, false, true, 0u, 0u, 2u, 0u, 0u),
         "LDR R0,[R0],R2"},
        // Single data transfer: writeback with Rn = PC.
        {armSdtImm(0xEu, false, true, false, false, true, 15u, 1u, 4u), "LDR R1,[R15],#4"},
        {armSdtImm(0xEu, true, true, false, true, true, 15u, 1u, 4u), "LDR R1,[R15,#4]!"},
        {armSdtImm(0xEu, false, true, false, false, false, 15u, 1u, 4u), "STR R1,[R15],#4"},
        // Single data transfer: PC as offset register, or register-shift
        // amount specified in a register (bit 4 set).
        {armSdtReg(0xEu, true, true, false, false, true, 1u, 0u, 15u, 0u, 0u),
         "LDR R0,[R1,R15]"},
        {armSdtReg(0xEu, true, true, false, false, true, 1u, 0u, 2u, 0u, 0u) | 0x10u,
         "LDR R0,[R1,R2,LSL R3]"},
        // Single data transfer: byte transfers into or out of the PC.
        {armSdtImm(0xEu, true, true, true, false, true, 1u, 15u, 0u), "LDRB R15,[R1]"},
        {armSdtImm(0xEu, true, true, true, false, false, 1u, 15u, 0u), "STRB R15,[R1]"},
        // Halfword/signed space: swap encodings, signed stores that do not
        // exist, and ARMv5TE LDRD/STRD encodings.
        {0xE1000090u, "SWP space"},
        {0xE1020090u, "SWPB space"},
        {0xE18100D0u, "signed store space (L = 0, S = 1, H = 0)"},
        {0xE18100F0u, "LDRD/STRD space (L = 0, S = 1, H = 1)"},
        // Byte and halfword loads into the PC, STRH with PC as source.
        {armHalfImm(0xEu, true, true, false, true, 1u, 15u, false, true, 0u),
         "LDRH R15,[R1]"},
        {armHalfImm(0xEu, true, true, false, true, 1u, 15u, true, true, 0u),
         "LDRSH R15,[R1]"},
        {armHalfImm(0xEu, true, true, false, true, 1u, 15u, true, false, 0u),
         "LDRSB R15,[R1]"},
        {armHalfImm(0xEu, true, true, false, false, 1u, 15u, false, true, 0u),
         "STRH R15,[R1]"},
        // Halfword/signed: register offset with non-zero SBZ bits 11:8, or
        // PC as the offset register.
        {armHalfReg(0xEu, true, true, false, true, 1u, 0u, false, true, 2u) | 0x00000100u,
         "LDRH R0,[R1,R2] with bits 11:8 set"},
        {armHalfReg(0xEu, true, true, false, true, 1u, 0u, false, true, 15u),
         "LDRH R0,[R1,R15]"},
        {armHalfReg(0xEu, true, true, false, false, 1u, 0u, false, true, 15u),
         "STRH R0,[R1,R15]"},
        // Halfword/signed: writeback colliding with Rd.
        {armHalfImm(0xEu, true, true, true, true, 0u, 0u, false, true, 2u),
         "LDRH R0,[R0,#2]!"},
        {armHalfImm(0xEu, false, true, false, true, 0u, 0u, false, true, 2u),
         "LDRH R0,[R0],#2"},
        {armHalfImm(0xEu, false, true, false, false, 0u, 0u, false, true, 2u),
         "STRH R0,[R0],#2"},
        {armHalfReg(0xEu, true, false, true, true, 0u, 0u, false, true, 2u),
         "LDRH R0,[R0,-R2]!"},
        {armHalfReg(0xEu, false, true, false, true, 0u, 0u, true, true, 2u),
         "LDRSH R0,[R0],R2"},
        // Halfword/signed: writeback with Rn = PC.
        {armHalfImm(0xEu, true, true, true, true, 15u, 1u, false, true, 2u),
         "LDRH R1,[R15,#2]!"},
        {armHalfImm(0xEu, false, true, false, true, 15u, 1u, false, true, 2u),
         "LDRH R1,[R15],#2"},
        {armHalfImm(0xEu, false, true, false, false, 15u, 1u, false, true, 2u),
         "STRH R1,[R15],#2"},
    };

    for (const CpuModel model : {kArm7, kArm9}) {
        for (const RejectCase& testCase : cases) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, true, false, true, false);
            bus.memory().write32(model, kData + 0x100u, 0xCAFEBABEu);
            bus.memory().write32(model, kArmPc, testCase.instruction);
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x10u);
            for (std::uint8_t r = 3u; r < 15u; ++r) {
                cpu.setReg(r, 0x10000000u + r);
            }
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
            DUET_CHECK(cpu.cpsr() == before.cpsr);
        }

        // Unaligned halfword accesses are UNPREDICTABLE before ARMv6 and are
        // rejected before any bus access, for every halfword operation.
        struct OddCase {
            std::uint32_t instruction;
            const char* description;
        };
        const OddCase oddCases[] = {
            // The base is odd, so an even immediate keeps the address odd.
            {armHalfImm(0xEu, true, true, false, true, 1u, 0u, false, true, 2u),
             "LDRH R0,[R1,#2]"},
            {armHalfImm(0xEu, true, true, false, false, 1u, 0u, false, true, 2u),
             "STRH R0,[R1,#2]"},
            {armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, true, 2u),
             "LDRSH R0,[R1,#2]"},
            {armHalfReg(0xEu, true, true, false, true, 1u, 0u, false, true, 2u),
             "LDRH R0,[R1,R2] with odd sum"},
            {armHalfReg(0xEu, true, true, false, true, 1u, 0u, true, true, 2u),
             "LDRSH R0,[R1,R2] with odd sum"},
            {armHalfReg(0xEu, true, true, false, false, 1u, 0u, false, true, 2u),
             "STRH R0,[R1,R2] with odd sum"},
            {armHalfImm(0xEu, false, true, false, true, 1u, 0u, false, true, 0u),
             "LDRH R0,[R1],#0 with odd base"},
        };
        for (const OddCase& testCase : oddCases) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, testCase.instruction);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kData + 0x100u + 1u);  // odd base
            cpu.setReg(2u, 0u);                   // keeps the register sum odd
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // LDR PC with an unaligned source address is rejected before the
        // access (both models), including with post-index writeback.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, true, 1u, 15u, 1u));
            cpu.setReg(1u, kData + 0x100u);
            const CpuSnapshot before = snapshot(cpu);
            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, false, true, false, false, true, 1u, 15u, 4u));
            cpu.setReg(1u, kData + 0x100u + 2u);
            const CpuSnapshot before = snapshot(cpu);
            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // A failed condition makes even a rejected encoding a plain NOP:
        // EQ with Z clear on "LDR R0,[R0],#4" advances the PC without any
        // data access.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, false, false, false);  // Z clear
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0x0u, false, true, false, false, true, 0u, 0u, 4u));
            cpu.setReg(0u, kData + 0x100u);
            const std::uint32_t cpsr = cpu.cpsr();

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(cpu.reg(0u) == kData + 0x100u);
            DUET_CHECK(bus.dataAccessCount() == 0u);
        }
    }

    // Positive controls: the restrictions above must not over-reject legal
    // forms.
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R0, [R0, R2] (Rd == Rn without writeback) is legal: the base is
        // read before the destination is overwritten.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x110u, 0x0F0F0F0Fu);
            bus.memory().write32(
                model, kArmPc,
                armSdtReg(0xEu, true, true, false, false, true, 0u, 0u, 2u, 0u, 0u));
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(2u, 0x10u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0F0F0F0Fu);
            DUET_CHECK(cpu.reg(2u) == 0x10u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x110u, 0x0F0F0F0Fu);
        }

        // LDRH R0, [R0] (Rd == Rn without writeback) is legal.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write16(model, kData + 0x100u, 0x4321u);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, false, true, 0u, 0u, false, true, 0u));
            cpu.setReg(0u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x4321u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0x4321u);
        }

        // LDRSB accepts any byte address, including odd ones.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write8(model, kData + 0x101u, 0x80u);
            bus.memory().write32(
                model, kArmPc,
                armHalfReg(0xEu, true, true, false, true, 1u, 0u, true, false, 2u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 1u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xFFFFFF80u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x101u, 0x80u);
        }

        // An ordinary STRB with W set and Rd != Rn writes back normally;
        // STRB/STRH with R15 as source are refused (see testArmRejectedForms).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0xFFFFFFFFu);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, true, true, false, 1u, 2u, 1u));
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x11223344u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x101u);
            expectSingleAccess(bus, kWrite, 1u, kData + 0x101u, 0x44u);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM load/store: bus faults are atomic.
// ---------------------------------------------------------------------------

void testArmFaultsAtomic() {
    constexpr std::uint32_t kUnmapped = 0x05000000u;  // palette RAM, unmapped here

    for (const CpuModel model : {kArm7, kArm9}) {
        // Load fault without writeback.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, true, true, false);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
        }

        // Load fault with post-index writeback: the base is not updated and
        // the destination keeps its old value.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, false, true, false, false, true, 1u, 0u, 4u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
        }

        // Load fault with pre-index writeback: the base is not updated.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, false, true, true, 1u, 0u, 4u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped - 4u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
        }

        // Store fault, with and without writeback.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, false, true, false, false, false, 1u, 2u, 4u));
            cpu.setReg(1u, kUnmapped);
            cpu.setReg(2u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 4u, kUnmapped, 0x12345678u);
        }

        // Byte load fault.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, true, false, true, 1u, 0u, 0u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped + 3u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 1u, kUnmapped + 3u, 0u);
        }

        // Byte store fault.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armSdtImm(0xEu, true, true, true, false, false, 1u, 2u, 2u));
            cpu.setReg(1u, kUnmapped);
            cpu.setReg(2u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 1u, kUnmapped + 2u, 0x78u);
        }

        // Halfword load/store and signed-byte faults, including writeback.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, false, true, false, true, 1u, 0u, false, true, 4u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 2u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, true, false, 1u, 2u, false, true, 2u));
            cpu.setReg(1u, kUnmapped - 2u);
            cpu.setReg(2u, 0x1234ABCDu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 2u, kUnmapped, 0xABCDu);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, false, 0u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped + 1u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 1u, kUnmapped + 1u, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc,
                armHalfImm(0xEu, true, true, false, true, 1u, 0u, true, true, 0u));
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kUnmapped);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 2u, kUnmapped, 0u);
        }

        // Fetch fault: no instruction fetch is possible, so no data access
        // happens and the PC stays where it is.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kUnmapped);
            const CpuSnapshot before = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            DUET_CHECK(bus.fetchCount() == 1u);
        }

        // Thumb fetch fault: the halfword fetch fails, so the T bit and PC
        // stay unchanged and no data access happens.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            cpu.setCpsr(cpu.cpsr() | kCpsrT);
            cpu.setPc(kUnmapped);
            DUET_CHECK(cpu.isThumb());
            const CpuSnapshot before = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(bus.dataAccessCount() == 0u);
            DUET_CHECK(bus.fetchCount() == 1u);
        }
    }

    // ARM9 only: an LDR from the shared-WRAM window fails while WRAMCNT = 3
    // has allocated all of it to ARM7, and succeeds again once WRAMCNT = 0.
    {
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setArmState(cpu, kArmPc);
        bus.memory().setWramControl(3u);
        bus.memory().write32(kArm9, kArmPc,
                             armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
        cpu.setReg(0u, 0xDEADBEEFu);
        cpu.setReg(1u, 0x03000000u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        expectFailedAccess(bus, kRead, 4u, 0x03000000u, 0u);

        bus.memory().setWramControl(0u);
        bus.memory().write32(kArm9, 0x03000000u, 0x600DC0DEu);
        bus.clearAccesses();
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0x600DC0DEu);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        expectSingleAccess(bus, kRead, 4u, 0x03000000u, 0x600DC0DEu);
    }
}

// ---------------------------------------------------------------------------
// Thumb instruction encoders: golden encodings.
// ---------------------------------------------------------------------------

void testThumbEncoderGoldens() {
    DUET_CHECK(thumbPcLoad(3u, 0xD3u) == 0x4BD3u);                  // LDR R3,[PC,#0x34C]
    DUET_CHECK(thumbRegOffset(true, false, 3u, 0u, 1u) == 0x5843u);  // LDR R3,[R0,R1]
    DUET_CHECK(thumbRegOffset(true, false, 0u, 1u, 1u) == 0x5848u);  // LDR R0,[R1,R1]
    DUET_CHECK(thumbRegOffset(true, true, 0u, 1u, 1u) == 0x5C48u);   // LDRB R0,[R1,R1]
    DUET_CHECK(thumbRegOffset(false, false, 0u, 1u, 1u) == 0x5048u); // STR R0,[R1,R1]
    DUET_CHECK(thumbRegOffset(true, true, 7u, 6u, 2u) == 0x5CB7u);   // LDRB R7,[R6,R2]
    DUET_CHECK(thumbRegOffset(false, true, 3u, 4u, 5u) == 0x5563u);  // STRB R3,[R4,R5]
    DUET_CHECK(thumbRegHalf(false, false, 3u, 0u, 1u) == 0x5243u);   // STRH R3,[R0,R1]
    DUET_CHECK(thumbRegHalf(true, false, 3u, 0u, 0u) == 0x5A03u);    // LDRH R3,[R0,R0]
    DUET_CHECK(thumbRegHalf(false, true, 2u, 3u, 4u) == 0x571Au);    // LDRSB R2,[R3,R4]
    DUET_CHECK(thumbRegHalf(true, true, 1u, 2u, 0u) == 0x5E11u);     // LDRSH R1,[R2,R0]
    DUET_CHECK(thumbImmWordByte(false, true, 0u, 1u, 1u) == 0x6848u);  // LDR R0,[R1,#4]
    DUET_CHECK(thumbImmWordByte(false, false, 0u, 1u, 1u) == 0x6048u); // STR R0,[R1,#4]
    DUET_CHECK(thumbImmWordByte(true, true, 0u, 1u, 0u) == 0x7808u);   // LDRB R0,[R1,#0]
    DUET_CHECK(thumbImmWordByte(true, false, 0u, 1u, 0u) == 0x7008u);  // STRB R0,[R1,#0]
    DUET_CHECK(thumbImmHalf(true, 3u, 0u, 0u) == 0x8803u);           // LDRH R3,[R0,#0]
    DUET_CHECK(thumbImmHalf(false, 3u, 0u, 1u) == 0x8043u);          // STRH R3,[R0,#2]
    DUET_CHECK(thumbSpRel(true, 4u, 0x7Bu) == 0x9C7Bu);              // LDR R4,[SP,#0x1EC]
    DUET_CHECK(thumbSpRel(false, 5u, 0xFFu) == 0x95FFu);             // STR R5,[SP,#0x3FC]
}

// ---------------------------------------------------------------------------
// Thumb format 6: PC-relative load.
// ---------------------------------------------------------------------------

void testThumbPcRelativeLoad() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R3,[PC,#0x34C] (0x4BD3): base is (PC+4) with bit 1 clear.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, true, false, true, false);
            const std::uint32_t cpsr = cpu.cpsr();
            const std::uint32_t address = kThumbPc + 4u + 0x34Cu;
            bus.memory().write16(model, kThumbPc, 0x4BD3u);
            bus.memory().write32(model, address, 0x13579BDFu);
            cpu.setReg(3u, 0xDEADBEEFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x13579BDFu);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectSingleAccess(bus, kRead, 4u, address, 0x13579BDFu);
        }

        // PC = kThumbPc + 2 (bit 1 set): the base is forced to a word
        // boundary, ((PC+4) & ~3) = kThumbPc + 4. word8 = 1 -> +4.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc + 2u);
            const std::uint32_t address = kThumbPc + 8u;
            bus.memory().write16(model, kThumbPc + 2u, thumbPcLoad(5u, 1u));
            bus.memory().write32(model, address, 0x2468ACE0u);
            cpu.setReg(5u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(5u) == 0x2468ACE0u);
            DUET_CHECK(cpu.pc() == kThumbPc + 4u);
            DUET_CHECK(cpu.isThumb());
            expectSingleAccess(bus, kRead, 4u, address, 0x2468ACE0u);
        }

        // Maximum offset: word8 = 0xFF -> 0x3FC. LDR R7,[PC,#0x3FC].
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            const std::uint32_t address = kThumbPc + 4u + 0x3FCu;
            bus.memory().write16(model, kThumbPc, thumbPcLoad(7u, 0xFFu));
            bus.memory().write32(model, address, 0xCAFEF00Du);
            cpu.setReg(7u, 0x11111111u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(7u) == 0xCAFEF00Du);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            expectSingleAccess(bus, kRead, 4u, address, 0xCAFEF00Du);
        }

        // LDR R0,[PC,#0]: R0 is a legal destination and no other register
        // changes.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            const std::uint32_t address = kThumbPc + 4u;
            bus.memory().write16(model, kThumbPc, thumbPcLoad(0u, 0u));
            bus.memory().write32(model, address, 0x0F1E2D3Cu);
            cpu.setReg(0u, 0xDEADBEEFu);
            for (std::uint8_t r = 1u; r < 13u; ++r) {
                cpu.setReg(r, 0x10000000u + r);
            }

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0F1E2D3Cu);
            for (std::uint8_t r = 1u; r < 13u; ++r) {
                DUET_CHECK(cpu.reg(r) == 0x10000000u + r);
            }
            expectSingleAccess(bus, kRead, 4u, address, 0x0F1E2D3Cu);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb format 7: register-offset STR/STRB/LDR/LDRB.
// ---------------------------------------------------------------------------

void testThumbRegisterOffsetWordByte() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R3,[R0,R1] (0x5843)
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, true, true, false, false);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, 0x5843u);
            bus.memory().write32(model, kData + 0x124u, 0x13579BDFu);
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 0x24u);
            cpu.setReg(3u, 0xDEADBEEFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x13579BDFu);
            DUET_CHECK(cpu.reg(0u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(1u) == 0x24u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x124u, 0x13579BDFu);
        }

        // LDRB R0,[R1,R1] (0x5C48): with R1 = kData/2 the sum is kData, so
        // the base register itself is not the accessed address. LDRB
        // zero-extends the byte into the full destination.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5C48u);
            bus.memory().write8(model, kData, 0xABu);
            cpu.setReg(1u, kData >> 1);
            cpu.setReg(0u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x000000ABu);
            DUET_CHECK(cpu.reg(1u) == (kData >> 1));
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 1u, kData, 0xABu);
        }

        // STR R0,[R1,R1] (0x5048)
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5048u);
            bus.memory().write32(model, kData, 0x11111111u);
            cpu.setReg(1u, kData >> 1);
            cpu.setReg(0u, 0xCAFEBABEu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xCAFEBABEu);
            DUET_CHECK(cpu.reg(1u) == (kData >> 1));
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 4u, kData, 0xCAFEBABEu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData, word));
            DUET_CHECK(word == 0xCAFEBABEu);
        }

        // STRB R3,[R4,R5] (0x5563): only the low byte is stored and the
        // neighbouring bytes keep their values.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5563u);
            bus.memory().write32(model, kData + 0x404u, 0xFFFFFFFFu);
            cpu.setReg(4u, kData + 0x100u);
            cpu.setReg(5u, 0x305u);
            cpu.setReg(3u, 0x123456AAu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x123456AAu);
            DUET_CHECK(cpu.reg(4u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(5u) == 0x305u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 1u, kData + 0x405u, 0xAAu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x404u, word));
            DUET_CHECK(word == 0xFFFFAAFFu);
        }

        // LDRB R7,[R6,R2] (0x5CB7): zero-extends a high-bit byte.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5CB7u);
            bus.memory().write8(model, kData + 0x1334u, 0x80u);
            cpu.setReg(6u, kData + 0x100u);
            cpu.setReg(2u, 0x1234u);
            cpu.setReg(7u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(7u) == 0x00000080u);
            DUET_CHECK(cpu.reg(6u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(2u) == 0x1234u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x1334u, 0x80u);
        }

        // Negative offset register: the sum wraps modulo 2^32 to a mapped
        // address (kData + 0x204 + 0xFFFFFF00 = kData + 0x104).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5843u);
            bus.memory().write32(model, kData + 0x104u, 0x2468ACE0u);
            cpu.setReg(0u, kData + 0x204u);
            cpu.setReg(1u, 0xFFFFFF00u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x2468ACE0u);
            DUET_CHECK(cpu.reg(0u) == kData + 0x204u);
            DUET_CHECK(cpu.reg(1u) == 0xFFFFFF00u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x104u, 0x2468ACE0u);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb format 8: register-offset STRH/LDRH/LDRSB/LDRSH.
// ---------------------------------------------------------------------------

void testThumbRegisterOffsetHalf() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // STRH R3,[R0,R1] (0x5243): stores the low halfword only.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, false, true, false, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, 0x5243u);
            bus.memory().write32(model, kData + 0x144u, 0xFFFFFFFFu);
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 0x44u);
            cpu.setReg(3u, 0x1234ABCDu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x1234ABCDu);
            DUET_CHECK(cpu.reg(0u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(1u) == 0x44u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x144u, 0xABCDu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x144u, word));
            DUET_CHECK(word == 0xFFFFABCDu);
        }

        // LDRH R3,[R0,R0] (0x5A03): zero-extends the halfword.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5A03u);
            bus.memory().write16(model, kData, 0x8001u);
            cpu.setReg(0u, kData >> 1);
            cpu.setReg(3u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x00008001u);
            DUET_CHECK(cpu.reg(0u) == (kData >> 1));
            expectSingleAccess(bus, kRead, 2u, kData, 0x8001u);
        }

        // LDRSB R2,[R3,R4] (0x571A): sign-extends a negative byte.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x571Au);
            bus.memory().write8(model, kData + 0x223u, 0x80u);
            cpu.setReg(3u, kData + 0x100u);
            cpu.setReg(4u, 0x123u);
            cpu.setReg(2u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0xFFFFFF80u);
            DUET_CHECK(cpu.reg(3u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(4u) == 0x123u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x223u, 0x80u);
        }

        // LDRSB accepts odd byte addresses: base + 0x101 is odd, and the
        // positive byte is zero-extended.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x571Au);
            bus.memory().write8(model, kData + 0x201u, 0x7Fu);
            cpu.setReg(3u, kData + 0x100u);
            cpu.setReg(4u, 0x101u);
            cpu.setReg(2u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x0000007Fu);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x201u, 0x7Fu);
        }

        // LDRSH R1,[R2,R0] (0x5E11): sign-extends a negative halfword.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5E11u);
            bus.memory().write16(model, kData + 0x202u, 0x8001u);
            cpu.setReg(2u, kData + 0x100u);
            cpu.setReg(0u, 0x102u);
            cpu.setReg(1u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == 0xFFFF8001u);
            DUET_CHECK(cpu.reg(2u) == kData + 0x100u);
            DUET_CHECK(cpu.reg(0u) == 0x102u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x202u, 0x8001u);
        }

        // LDRSH of a positive halfword zero-fills the upper bits.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5E11u);
            bus.memory().write16(model, kData + 0x200u, 0x7FFEu);
            cpu.setReg(2u, kData + 0x100u);
            cpu.setReg(0u, 0x100u);
            cpu.setReg(1u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == 0x00007FFEu);
            expectSingleAccess(bus, kRead, 2u, kData + 0x200u, 0x7FFEu);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb format 9: immediate-offset word and byte load/store.
// ---------------------------------------------------------------------------

void testThumbImmediateWordByte() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R0,[R1,#4] (0x6848)
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, false, false, true, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, 0x6848u);
            bus.memory().write32(model, kData + 0x104u, 0x11223344u);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x11223344u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x104u, 0x11223344u);
        }

        // STR R0,[R1,#4] (0x6048): writes one word and leaves its
        // neighbours untouched.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6048u);
            bus.memory().write32(model, kData + 0x100u, 0x11111111u);
            bus.memory().write32(model, kData + 0x104u, 0x22222222u);
            bus.memory().write32(model, kData + 0x108u, 0x33333333u);
            cpu.setReg(0u, 0xA5A5A5A5u);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xA5A5A5A5u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x104u, 0xA5A5A5A5u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0x11111111u);
            DUET_CHECK(bus.memory().read32(model, kData + 0x104u, word));
            DUET_CHECK(word == 0xA5A5A5A5u);
            DUET_CHECK(bus.memory().read32(model, kData + 0x108u, word));
            DUET_CHECK(word == 0x33333333u);
        }

        // LDRB R2,[R3,#31] (0x7FDA): maximum byte offset; zero-extends.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x7FDAu);
            bus.memory().write8(model, kData + 0x11Fu, 0x80u);
            cpu.setReg(2u, 0xFFFFFFFFu);
            cpu.setReg(3u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x00000080u);
            DUET_CHECK(cpu.reg(3u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x11Fu, 0x80u);
        }

        // STRB R2,[R3,#31] (0x77DA): stores only the low byte.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x77DAu);
            bus.memory().write32(model, kData + 0x11Cu, 0xFFFFFFFFu);
            cpu.setReg(2u, 0x12345699u);
            cpu.setReg(3u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x12345699u);
            DUET_CHECK(cpu.reg(3u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 1u, kData + 0x11Fu, 0x99u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x11Cu, word));
            DUET_CHECK(word == 0x99FFFFFFu);  // byte 3 (0x11F) holds 0x99
        }

        // LDR R0,[R1,#124] (0x6FC8): maximum word offset, imm5 * 4.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6FC8u);
            bus.memory().write32(model, kData + 0x17Cu, 0xCAFEF00Du);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xCAFEF00Du);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x17Cu, 0xCAFEF00Du);
        }

        // Rd == Rb on a load: LDR R1,[R1,#4] (0x6849). The base is read
        // before the destination is overwritten.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6849u);
            bus.memory().write32(model, kData + 0x104u, 0x87654321u);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == 0x87654321u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x104u, 0x87654321u);
        }

        // Rd == Rb on a store: STR R1,[R1,#4] (0x6049). The base is stored
        // back unchanged and the base address is used for the write.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6049u);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x104u, kData + 0x100u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x104u, word));
            DUET_CHECK(word == kData + 0x100u);
        }

        // LDRB R0,[R1,#0] (0x7808): byte access with an odd base address is
        // allowed; only word and halfword accesses are alignment-checked.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x7808u);
            bus.memory().write32(model, kData + 0x100u, 0xCAFEBABEu);
            cpu.setReg(0u, 0xFFFFFFFFu);
            cpu.setReg(1u, kData + 0x101u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x000000BAu);  // byte 1 of 0xCAFEBABE
            DUET_CHECK(cpu.reg(1u) == kData + 0x101u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x101u, 0xBAu);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb format 10: immediate-offset halfword load/store.
// ---------------------------------------------------------------------------

void testThumbImmediateHalf() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDRH R3,[R0,#0] (0x8803): zero-extends the halfword.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, true, false, true, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, 0x8803u);
            bus.memory().write16(model, kData + 0x100u, 0x8001u);
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(3u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x00008001u);
            DUET_CHECK(cpu.reg(0u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0x8001u);
        }

        // STRH R3,[R0,#2] (0x8043): stores the low halfword only.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8043u);
            bus.memory().write32(model, kData + 0x100u, 0x11111111u);
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(3u, 0x1234ABCDu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(3u) == 0x1234ABCDu);
            DUET_CHECK(cpu.reg(0u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x102u, 0xABCDu);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0xABCD1111u);
        }

        // LDRH R0,[R1,#0x3E] (0x8FC8): maximum immediate offset, imm5 * 2.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8FC8u);
            bus.memory().write16(model, kData + 0x13Eu, 0x5A5Au);
            cpu.setReg(0u, 0xFFFFFFFFu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x00005A5Au);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x13Eu, 0x5A5Au);
        }

        // Rd == Rb on a load: LDRH R1,[R1,#2] (0x8849).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8849u);
            bus.memory().write16(model, kData + 0x102u, 0xBEEFu);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == 0x0000BEEFu);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x102u, 0xBEEFu);
        }

        // Rd == Rb on a store: STRH R1,[R1,#2] (0x8049). The base register
        // is stored as data and keeps its value.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8049u);
            cpu.setReg(1u, kData + 0x100u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x102u, 0x0100u);
            std::uint16_t half = 0u;
            DUET_CHECK(bus.memory().read16(model, kData + 0x102u, half));
            DUET_CHECK(half == 0x0100u);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb format 11: SP-relative word load/store.
// ---------------------------------------------------------------------------

void testThumbSpRelative() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDR R4,[SP,#0x1EC] (0x9C7B): word8 = 0x7B, offset = 0x1EC. SP is
        // not modified and the flags are preserved.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, true, true, false, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, 0x9C7Bu);
            bus.memory().write32(model, kData + 0x3ECu, 0x0BADCAFEu);
            cpu.setReg(13u, kData + 0x200u);
            cpu.setReg(4u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(4u) == 0x0BADCAFEu);
            DUET_CHECK(cpu.reg(13u) == kData + 0x200u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x3ECu, 0x0BADCAFEu);
        }

        // STR R5,[SP,#0x3FC] (0x95FF): maximum offset, word8 = 0xFF.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x95FFu);
            cpu.setReg(13u, kData);
            cpu.setReg(5u, 0x13572468u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == kData);
            DUET_CHECK(cpu.reg(5u) == 0x13572468u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            expectSingleAccess(bus, kWrite, 4u, kData + 0x3FCu, 0x13572468u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x3FCu, word));
            DUET_CHECK(word == 0x13572468u);
        }

        // LDR R0,[SP,#0x44] (thumbSpRel(true, 0, 0x11)): SP is used as
        // the base and keeps its value.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, thumbSpRel(true, 0u, 0x11u));
            bus.memory().write32(model, kData + 0x444u, 0x600DCAFEu);
            cpu.setReg(13u, kData + 0x400u);
            cpu.setReg(0u, 0xFFFFFFFFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x600DCAFEu);
            DUET_CHECK(cpu.reg(13u) == kData + 0x400u);
            expectSingleAccess(bus, kRead, 4u, kData + 0x444u, 0x600DCAFEu);
        }

        // In IRQ mode the instruction uses the banked IRQ stack pointer.
        // Supervisor-mode SP and memory are untouched, and the IRQ SP keeps
        // its value after both instructions.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setMode(cpu, ProcessorMode::Supervisor);
            cpu.setReg(13u, kData + 0x800u);
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(13u, kData + 0x4A0u);
            bus.memory().write32(model, kData + 0x844u, 0xAAAAAAAAu);
            bus.memory().write32(model, kData + 0x4E4u, 0x0000BEEFu);
            bus.memory().write16(model, kThumbPc, thumbSpRel(true, 0u, 0x11u));
            bus.memory().write16(model, kThumbPc + 2u,
                                 thumbSpRel(false, 2u, 0x22u));
            cpu.setReg(2u, 0x5A5A5A5Au);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0000BEEFu);
            DUET_CHECK(cpu.reg(13u) == kData + 0x4A0u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
            expectSingleAccess(bus, kRead, 4u, kData + 0x4E4u, 0x0000BEEFu);

            bus.clearAccesses();
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == kData + 0x4A0u);
            DUET_CHECK(cpu.pc() == kThumbPc + 4u);
            // offset = 0x22 * 4 = 0x88 -> kData + 0x4A0 + 0x88 = kData + 0x528
            expectSingleAccess(bus, kWrite, 4u, kData + 0x528u, 0x5A5A5A5Au);

            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x528u, word));
            DUET_CHECK(word == 0x5A5A5A5Au);
            DUET_CHECK(bus.memory().read32(model, kData + 0x844u, word));
            DUET_CHECK(word == 0xAAAAAAAAu);
            DUET_CHECK(bus.memory().read32(model, kData + 0x4E4u, word));
            DUET_CHECK(word == 0x0000BEEFu);

            setMode(cpu, ProcessorMode::Supervisor);
            DUET_CHECK(cpu.reg(13u) == kData + 0x800u);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb unaligned word and halfword accesses are rejected as UNPREDICTABLE.
// ---------------------------------------------------------------------------

void testThumbUnalignedRejected() {
    for (const CpuModel model : {kArm7, kArm9}) {
        // Format 7, word load with an odd address (kData + 0x101): the sum
        // R0 + R1 is unaligned.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5843u);  // LDR R3,[R0,R1]
            cpu.setReg(0u, kData + 0x101u);
            cpu.setReg(1u, 0u);
            cpu.setReg(3u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 7, word load with an address that is halfword-aligned but
        // not word-aligned (kData + 0x102).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5843u);
            cpu.setReg(0u, kData + 0x102u);
            cpu.setReg(1u, 0u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 7, word store at an unaligned address: STR R3,[R6,R7]
        // (0x51F3) with R6 + R7 = kData + 0x102.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x51F3u);
            cpu.setReg(6u, kData + 0x102u);
            cpu.setReg(7u, 0u);
            cpu.setReg(3u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 8, STRH with an odd sum.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5243u);  // STRH R3,[R0,R1]
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 1u);
            cpu.setReg(3u, 0x1234ABCDu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 8, LDRH R3,[R0,R1] (0x5A43) with an odd sum.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5A43u);
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 1u);
            cpu.setReg(3u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 8, LDRSH R1,[R2,R0] (0x5E11) with an odd sum.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5E11u);
            cpu.setReg(2u, kData + 0x100u);
            cpu.setReg(0u, 1u);
            cpu.setReg(1u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 9, LDR R0,[R1,#4] (0x6848) with base kData + 0x101 gives
        // kData + 0x105 (odd).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6848u);
            cpu.setReg(1u, kData + 0x101u);
            cpu.setReg(0u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 9, LDR R0,[R1,#4] with base kData + 0x102 gives
        // kData + 0x106 (halfword-aligned but not word-aligned).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6848u);
            cpu.setReg(1u, kData + 0x102u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 9, STR R0,[R1,#4] (0x6048) with base kData + 0x101.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6048u);
            cpu.setReg(1u, kData + 0x101u);
            cpu.setReg(0u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 10, LDRH R3,[R0,#0] (0x8803) with an odd base.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8803u);
            cpu.setReg(0u, kData + 0x101u);
            cpu.setReg(3u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 10, STRH R3,[R0,#2] (0x8043) with base kData + 0x101,
        // so the effective address is odd.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8043u);
            cpu.setReg(0u, kData + 0x101u);
            cpu.setReg(3u, 0x1234ABCDu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 11, LDR R4,[SP,#0x1EC] (0x9C7B) with an unaligned SP:
        // effective address kData + 0x201 + 0x1EC = kData + 0x3ED.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x9C7Bu);
            cpu.setReg(13u, kData + 0x201u);
            cpu.setReg(4u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Format 11, STR R5,[SP,#0x3FC] (0x95FF) with SP = kData + 0x102:
        // effective address kData + 0x4FE is not word-aligned. The SP and
        // the store source register keep their values.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x95FFu);
            cpu.setReg(13u, kData + 0x102u);
            cpu.setReg(5u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb load/store: bus faults are atomic.
// ---------------------------------------------------------------------------

void testThumbFaultsAtomic() {
    constexpr std::uint32_t kUnmapped = 0x05000000u;  // palette RAM, unmapped here

    for (const CpuModel model : {kArm7, kArm9}) {
        // Format 7: word load, word store, byte load, byte store.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5843u);  // LDR R3,[R0,R1]
            cpu.setReg(0u, kUnmapped);
            cpu.setReg(1u, 0u);
            cpu.setReg(3u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5043u);  // STR R3,[R0,R1]
            cpu.setReg(0u, kUnmapped);
            cpu.setReg(1u, 0u);
            cpu.setReg(3u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 4u, kUnmapped, 0x12345678u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5D1Au);  // LDRB R2,[R3,R4]
            cpu.setReg(3u, kUnmapped);
            cpu.setReg(4u, 0u);
            cpu.setReg(2u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 1u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5563u);  // STRB R3,[R4,R5]
            cpu.setReg(4u, kUnmapped);
            cpu.setReg(5u, 0u);
            cpu.setReg(3u, 0x123456AAu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 1u, kUnmapped, 0xAAu);
        }

        // Format 8: LDRH, STRH, LDRSB, LDRSH.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5A43u);  // LDRH R3,[R0,R1]
            cpu.setReg(0u, kUnmapped);
            cpu.setReg(1u, 0u);
            cpu.setReg(3u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 2u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5243u);  // STRH R3,[R0,R1]
            cpu.setReg(0u, kUnmapped);
            cpu.setReg(1u, 0u);
            cpu.setReg(3u, 0x1234ABCDu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 2u, kUnmapped, 0xABCDu);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x571Au);  // LDRSB R2,[R3,R4]
            cpu.setReg(3u, kUnmapped);
            cpu.setReg(4u, 0u);
            cpu.setReg(2u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 1u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x5E11u);  // LDRSH R1,[R2,R0]
            cpu.setReg(2u, kUnmapped);
            cpu.setReg(0u, 0u);
            cpu.setReg(1u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 2u, kUnmapped, 0u);
        }

        // Format 9: LDR, STR, LDRB, STRB.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6848u);  // LDR R0,[R1,#4]
            cpu.setReg(1u, kUnmapped - 4u);
            cpu.setReg(0u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x6048u);  // STR R0,[R1,#4]
            cpu.setReg(1u, kUnmapped - 4u);
            cpu.setReg(0u, 0x12345678u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 4u, kUnmapped, 0x12345678u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x7808u);  // LDRB R0,[R1,#0]
            cpu.setReg(1u, kUnmapped);
            cpu.setReg(0u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 1u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x7008u);  // STRB R0,[R1,#0]
            cpu.setReg(1u, kUnmapped);
            cpu.setReg(0u, 0x123456AAu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 1u, kUnmapped, 0xAAu);
        }

        // Format 10: LDRH, STRH.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8803u);  // LDRH R3,[R0,#0]
            cpu.setReg(0u, kUnmapped);
            cpu.setReg(3u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 2u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x8043u);  // STRH R3,[R0,#2]
            cpu.setReg(0u, kUnmapped - 2u);
            cpu.setReg(3u, 0x1234ABCDu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 2u, kUnmapped, 0xABCDu);
        }

        // Format 11: LDR and STR relative to SP.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x9C7Bu);  // LDR R4,[SP,#0x1EC]
            cpu.setReg(13u, kUnmapped - 0x1ECu);
            cpu.setReg(4u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, 0x95FFu);  // STR R5,[SP,#0x3FC]
            cpu.setReg(13u, kUnmapped - 0x3FCu);
            cpu.setReg(5u, 0x13572468u);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, before);
            expectFailedAccess(bus, kWrite, 4u, kUnmapped, 0x13572468u);
        }
    }

    // Format 6 data fault: the fetch succeeds from the top of the main-RAM
    // window, but with WRAMCNT = 3 the ARM9 has no shared WRAM and the
    // loaded target 0x03000000 is unmapped.
    {
        RecordingBus bus(kArm9);
        Cpu cpu(kArm9);
        setThumbState(cpu, 0x02FFFFFCu);
        bus.memory().setWramControl(3u);
        bus.memory().write16(kArm9, 0x02FFFFFCu, thumbPcLoad(3u, 0u));
        cpu.setReg(3u, 0xDEADBEEFu);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.fetchCount() == 1u);
        expectFailedAccess(bus, kRead, 4u, 0x03000000u, 0u);
    }

    // Fetch fault: the halfword fetch fails, so no data access happens and
    // the CPU state is untouched.
    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        Cpu cpu(model);
        setThumbState(cpu, kUnmapped);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 0u);
        DUET_CHECK(bus.fetchCount() == 1u);
    }
}

// ---------------------------------------------------------------------------
// Thumb encodings next to formats 6-11 that stay unimplemented.
// ---------------------------------------------------------------------------

void testThumbNeighboringFormatsUnimplemented() {
    static const std::uint16_t unsupported[] = {
        0xB600u,  // PUSH/POP space, unused form
        0xBE00u,  // PUSH/POP space, unused form (POP side)
        0xDE00u,  // permanently undefined
    };

    for (const CpuModel model : {kArm7, kArm9}) {
        for (const std::uint16_t instruction : unsupported) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, instruction);
            cpu.setReg(0u, kData);
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x12345678u);
            cpu.setReg(13u, kData + 0x200u);
            cpu.setReg(14u, kData + 0x300u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }
    }
}

// ---------------------------------------------------------------------------
// Integration: a word stored by the ARM core executes as a Thumb instruction.
// ---------------------------------------------------------------------------

void testStoredInstructionExecutesFromRam() {
    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        Cpu cpu(model);
        setArmState(cpu, kArmPc);
        bus.memory().write32(model, kArmPc, 0xE5812000u);       // STR R2,[R1]
        bus.memory().write32(model, kArmPc + 4u, 0xE12FFF13u);  // BX R3
        bus.memory().write32(model, kData + 4u, 0xDEADBEEFu);
        cpu.setReg(1u, kData);
        cpu.setReg(2u, 0x6848u);  // Thumb: LDR R0,[R1,#4]
        cpu.setReg(3u, kData | 1u);  // bit 0 selects Thumb state on BX
        cpu.setReg(0u, 0u);

        // 1. ARM store writes the Thumb instruction into RAM.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.pc() == kArmPc + 4u);
        DUET_CHECK(!cpu.isThumb());
        std::uint16_t half = 0u;
        DUET_CHECK(bus.memory().fetch16(model, kData, half));
        DUET_CHECK(half == 0x6848u);
        DUET_CHECK(bus.dataAccessCount() == 1u);
        if (bus.dataAccessCount() == 1u) {
            const DataAccess& access = bus.dataAccesses()[0];
            DUET_CHECK(access.kind == kWrite);
            DUET_CHECK(access.width == 4u);
            DUET_CHECK(access.address == kData);
            DUET_CHECK(access.value == 0x6848u);
            DUET_CHECK(access.ok);
        }

        // 2. ARM BX branches to the freshly written code in Thumb state.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(cpu.pc() == kData);

        // 3. The Thumb instruction is fetched from RAM and loads the data
        // word at kData + 4 through R1 = kData.
        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(0u) == 0xDEADBEEFu);
        DUET_CHECK(cpu.reg(1u) == kData);
        DUET_CHECK(cpu.pc() == kData + 2u);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(bus.fetchCount() == 3u);
        DUET_CHECK(bus.dataAccessCount() == 2u);
        if (bus.dataAccessCount() == 2u) {
            const DataAccess& access = bus.dataAccesses()[1];
            DUET_CHECK(access.kind == kRead);
            DUET_CHECK(access.width == 4u);
            DUET_CHECK(access.address == kData + 4u);
            DUET_CHECK(access.value == 0xDEADBEEFu);
            DUET_CHECK(access.ok);
        }
        DUET_CHECK(!bus.misalignedDataCall());
        DUET_CHECK(!bus.misalignedFetchCall());
        DUET_CHECK(!bus.cpuMismatch());
    }
}

// ---------------------------------------------------------------------------
// ARM block data transfer: addressing modes, write-back, register ordering.
// ---------------------------------------------------------------------------

void testArmBlockTransferMatrix() {
    // Encoder goldens against documented encodings.
    DUET_CHECK(armBlock(0xEu, false, true, false, true, false, 13u, 0x4010u) ==
               0xE8AD4010u);  // STMIA SP!, {R4, LR}
    DUET_CHECK(armBlock(0xEu, false, true, false, false, true, 13u, 0x8010u) ==
               0xE89D8010u);  // LDMIA SP, {R4, PC}
    DUET_CHECK(armBlock(0xEu, false, false, false, true, true, 1u, 0x25u) ==
               0xE8310025u);  // LDMDB R1!, {R0, R2, R5}

    struct Mode {
        bool pre;
        bool add;
        std::int32_t startOffset;   // first address, relative to aligned base
        std::int32_t writeBackOffset;
    };
    static const Mode modes[] = {
        {false, true, 0, 12},     // IA: increment after
        {true, true, 4, 12},      // IB: increment before
        {false, false, -8, -12},  // DA: decrement after
        {true, false, -12, -12},  // DB: decrement before
    };

    for (const CpuModel model : {kArm7, kArm9}) {
        for (const Mode& mode : modes) {
            const std::uint32_t base = kData + 0x100u;
            const std::uint32_t first = base + static_cast<std::uint32_t>(mode.startOffset);
            const std::uint32_t writtenBack =
                base + static_cast<std::uint32_t>(mode.writeBackOffset);
            const std::uint32_t addresses[3] = {first, first + 4u, first + 8u};

            for (const bool writeBackBit : {false, true}) {
                const std::uint32_t expectedBase = writeBackBit ? writtenBack : base;

                // Load multiple: R0, R2, R5 receive the words at ascending
                // addresses (lowest register to lowest address), flags and
                // memory are untouched.
                {
                    RecordingBus bus(model);
                    Cpu cpu(model);
                    setArmState(cpu, kArmPc);
                    setFlags(cpu, false, true, false, true);
                    const std::uint32_t cpsr = cpu.cpsr();
                    for (std::uint32_t a = base - 0x10u; a <= base + 0x10u; a += 4u) {
                        bus.memory().write32(model, a, wordAt(a));
                    }
                    bus.memory().write32(
                        model, kArmPc,
                        armBlock(0xEu, mode.pre, mode.add, false, writeBackBit, true, 1u,
                                 0x25u));
                    cpu.setReg(0u, 0xDEADBEEFu);
                    cpu.setReg(1u, base);
                    cpu.setReg(2u, 0xDEADBEEFu);
                    cpu.setReg(5u, 0xDEADBEEFu);

                    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                    DUET_CHECK(cpu.reg(0u) == wordAt(addresses[0]));
                    DUET_CHECK(cpu.reg(2u) == wordAt(addresses[1]));
                    DUET_CHECK(cpu.reg(5u) == wordAt(addresses[2]));
                    DUET_CHECK(cpu.reg(1u) == expectedBase);
                    DUET_CHECK(cpu.pc() == kArmPc + 4u);
                    DUET_CHECK(cpu.cpsr() == cpsr);
                    DUET_CHECK(!cpu.isThumb());
                    DUET_CHECK(bus.dataAccessCount() == 3u);
                    for (std::size_t i = 0u; i < 3u; ++i) {
                        expectAccess(bus, i, kRead, addresses[i], wordAt(addresses[i]));
                    }
                    expectBusClean(bus);
                    for (std::uint32_t a = base - 0x10u; a <= base + 0x10u; a += 4u) {
                        std::uint32_t word = 0u;
                        DUET_CHECK(bus.memory().read32(model, a, word));
                        DUET_CHECK(word == wordAt(a));
                    }
                }

                // Store multiple: registers are written in ascending register
                // order (lowest register to lowest address), neighbours keep
                // their sentinel, register and flag contents are untouched.
                {
                    RecordingBus bus(model);
                    Cpu cpu(model);
                    setArmState(cpu, kArmPc);
                    setFlags(cpu, true, false, true, false);
                    const std::uint32_t cpsr = cpu.cpsr();
                    for (std::uint32_t a = base - 0x10u; a <= base + 0x10u; a += 4u) {
                        bus.memory().write32(model, a, 0x5A5A5A5Au);
                    }
                    bus.memory().write32(
                        model, kArmPc,
                        armBlock(0xEu, mode.pre, mode.add, false, writeBackBit, false, 1u,
                                 0x25u));
                    cpu.setReg(0u, 0x11110000u);
                    cpu.setReg(1u, base);
                    cpu.setReg(2u, 0x22220000u);
                    cpu.setReg(5u, 0x55550000u);

                    DUET_CHECK(cpu.step(bus) == StepResult::Ok);
                    DUET_CHECK(cpu.reg(0u) == 0x11110000u);
                    DUET_CHECK(cpu.reg(1u) == expectedBase);
                    DUET_CHECK(cpu.reg(2u) == 0x22220000u);
                    DUET_CHECK(cpu.reg(5u) == 0x55550000u);
                    DUET_CHECK(cpu.pc() == kArmPc + 4u);
                    DUET_CHECK(cpu.cpsr() == cpsr);
                    DUET_CHECK(bus.dataAccessCount() == 3u);
                    expectAccess(bus, 0u, kWrite, addresses[0], 0x11110000u);
                    expectAccess(bus, 1u, kWrite, addresses[1], 0x22220000u);
                    expectAccess(bus, 2u, kWrite, addresses[2], 0x55550000u);
                    expectBusClean(bus);
                    for (std::uint32_t a = base - 0x10u; a <= base + 0x10u; a += 4u) {
                        std::uint32_t expected = 0x5A5A5A5Au;
                        if (a == addresses[0]) {
                            expected = 0x11110000u;
                        } else if (a == addresses[1]) {
                            expected = 0x22220000u;
                        } else if (a == addresses[2]) {
                            expected = 0x55550000u;
                        }
                        std::uint32_t word = 0u;
                        DUET_CHECK(bus.memory().read32(model, a, word));
                        DUET_CHECK(word == expected);
                    }
                }
            }
        }
    }

    // An unaligned base is aligned down for the transfer addresses, while
    // write-back keeps the low bits of the raw base (raw base +/- 4N).
    for (const CpuModel model : {kArm7, kArm9}) {
        // LDMIA R1!, {R0, R2, R5} with R1 = kData + 0x102.
        {
            const std::uint32_t rawBase = kData + 0x102u;
            const std::uint32_t aligned = kData + 0x100u;
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            for (std::uint32_t i = 0u; i < 3u; ++i) {
                bus.memory().write32(model, aligned + 4u * i, wordAt(aligned + 4u * i));
            }
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, true, true, 1u, 0x25u));
            cpu.setReg(1u, rawBase);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == wordAt(aligned));
            DUET_CHECK(cpu.reg(2u) == wordAt(aligned + 4u));
            DUET_CHECK(cpu.reg(5u) == wordAt(aligned + 8u));
            DUET_CHECK(cpu.reg(1u) == rawBase + 12u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, aligned, wordAt(aligned));
            expectAccess(bus, 1u, kRead, aligned + 4u, wordAt(aligned + 4u));
            expectAccess(bus, 2u, kRead, aligned + 8u, wordAt(aligned + 8u));
            expectBusClean(bus);
        }

        // STMDB R1!, {R0, R2, R5} with R1 = kData + 0x102: addresses start at
        // aligned - 12 and write-back is rawBase - 12.
        {
            const std::uint32_t rawBase = kData + 0x102u;
            const std::uint32_t first = kData + 0x100u - 12u;
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, true, false, false, true, false, 1u, 0x25u));
            cpu.setReg(0u, 0xAAAA0000u);
            cpu.setReg(1u, rawBase);
            cpu.setReg(2u, 0xBBBB0002u);
            cpu.setReg(5u, 0xCCCC0005u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == rawBase - 12u);
            DUET_CHECK(cpu.reg(1u) == kData + 0xF6u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kWrite, first, 0xAAAA0000u);
            expectAccess(bus, 1u, kWrite, first + 4u, 0xBBBB0002u);
            expectAccess(bus, 2u, kWrite, first + 8u, 0xCCCC0005u);
            expectBusClean(bus);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM block data transfer: base-in-list rules, empty lists, silent NOPs.
// ---------------------------------------------------------------------------

void testArmBlockTransferFormsAndRejections() {
    for (const CpuModel model : {kArm7, kArm9}) {
        const std::uint32_t base = kData + 0x200u;

        // Empty register list: refused before any data access.
        for (const std::uint32_t instruction : {
                 armBlock(0xEu, false, true, false, false, true, 1u, 0u),   // LDMIA r1, {}
                 armBlock(0xEu, false, true, false, true, false, 1u, 0u),   // STMIA r1!, {}
                 armBlock(0xEu, true, false, false, false, true, 1u, 0u),   // LDMDB r1, {}
             }) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, instruction);
            cpu.setReg(1u, base);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Rn == 15 is refused for loads and stores, with or without
        // write-back, and never touches the bus.
        for (const bool load : {false, true}) {
            for (const bool writeBackBit : {false, true}) {
                RecordingBus bus(model);
                Cpu cpu(model);
                setArmState(cpu, kArmPc);
                bus.memory().write32(
                    model, kArmPc,
                    armBlock(0xEu, false, true, false, writeBackBit, load, 15u, 0x0003u));
                const CpuSnapshot before = snapshot(cpu);

                const StepResult result = cpu.step(bus);
                DUET_CHECK(result == StepResult::Unimplemented);
                expectRejected(bus, result);
                expectUnchanged(cpu, before);
            }
        }

        // STM with write-back and the base in the list is allowed when the
        // base is the lowest-numbered register: the original base is stored
        // first, then write-back applies.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            // STMIA R1!, {R1, R3, R5}
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, true, false, 1u, 0x002Au));
            cpu.setReg(1u, base);
            cpu.setReg(3u, 0x33333333u);
            cpu.setReg(5u, 0x55555555u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == base + 12u);
            DUET_CHECK(cpu.reg(3u) == 0x33333333u);
            DUET_CHECK(cpu.reg(5u) == 0x55555555u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kWrite, base, base);  // Original base, not base + 12.
            expectAccess(bus, 1u, kWrite, base + 4u, 0x33333333u);
            expectAccess(bus, 2u, kWrite, base + 8u, 0x55555555u);
            expectBusClean(bus);
        }

        // STM with write-back, the base in the list, and a lower-numbered
        // register also in the list is refused with no data access.
        for (const std::uint32_t list : {0x0003u, 0x0027u, 0x8003u}) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, true, false, 1u, list));
            cpu.setReg(0u, 0xAAAA0000u);
            cpu.setReg(1u, base);
            cpu.setReg(3u, 0xBBBB0003u);
            cpu.setReg(5u, 0xCCCC0005u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // STM without write-back may list the base anywhere: the original
        // base value is stored at the base's slot and the base keeps its
        // value.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            // STMIA R1, {R0, R1, R3}
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, false, false, 1u, 0x000Bu));
            cpu.setReg(0u, 0xAAAA0000u);
            cpu.setReg(1u, base);
            cpu.setReg(3u, 0xBBBB0003u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xAAAA0000u);
            DUET_CHECK(cpu.reg(1u) == base);
            DUET_CHECK(cpu.reg(3u) == 0xBBBB0003u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kWrite, base, 0xAAAA0000u);
            expectAccess(bus, 1u, kWrite, base + 4u, base);
            expectAccess(bus, 2u, kWrite, base + 8u, 0xBBBB0003u);
            expectBusClean(bus);
        }

        // LDM with write-back and the base in the list is refused, even when
        // the base is the lowest-numbered register.
        for (const std::uint32_t list : {0x0002u, 0x002Au, 0x8002u}) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, true, true, 1u, list));
            cpu.setReg(1u, base);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // LDM without write-back may list the base: the loaded value wins.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, base, 0x10101010u);
            bus.memory().write32(model, base + 4u, 0x11111111u);
            bus.memory().write32(model, base + 8u, 0x12121212u);
            // LDMIA R1, {R0, R1, R2}
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, false, true, 1u, 0x0007u));
            cpu.setReg(1u, base);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x10101010u);
            DUET_CHECK(cpu.reg(1u) == 0x11111111u);
            DUET_CHECK(cpu.reg(2u) == 0x12121212u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, base, 0x10101010u);
            expectAccess(bus, 1u, kRead, base + 4u, 0x11111111u);
            expectAccess(bus, 2u, kRead, base + 8u, 0x12121212u);
            expectBusClean(bus);
        }

        // LDMIA R1!, {R0, R2, R5} with a failing condition (EQ with Z clear)
        // is a silent NOP: no data access, registers intact, PC advances.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, false, false, false);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(
                model, kArmPc, armBlock(0x0u, false, true, false, true, true, 1u, 0x25u));
            cpu.setReg(0u, 0xAAAA0000u);
            cpu.setReg(1u, base);
            cpu.setReg(2u, 0xBBBB0002u);
            cpu.setReg(5u, 0xCCCC0005u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xAAAA0000u);
            DUET_CHECK(cpu.reg(1u) == base);
            DUET_CHECK(cpu.reg(2u) == 0xBBBB0002u);
            DUET_CHECK(cpu.reg(5u) == 0xCCCC0005u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            expectBusClean(bus);
        }

        // STM with a failing condition is likewise a silent NOP.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, false, false, false, false);
            // STMIAEQ R1!, {R0, R2, R5}
            bus.memory().write32(
                model, kArmPc, armBlock(0x0u, false, true, false, true, false, 1u, 0x25u));
            cpu.setReg(1u, base);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == base);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            expectBusClean(bus);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM LDM with the PC in the list (S == 0): model-specific interworking.
// ---------------------------------------------------------------------------

void testArmBlockTransferPc() {
    struct PcCase {
        std::uint32_t loadedPc;
        bool ok;
        bool thumb;        // expected T state after the load
        std::uint32_t pc;  // expected PC after the load
    };
    static const PcCase arm7Cases[] = {
        {0x02000100u, true, false, 0x02000100u},
        {0x02000101u, true, false, 0x02000100u},
        {0x02000102u, true, false, 0x02000100u},
        {0x02000103u, true, false, 0x02000100u},
        {0x020003FFu, true, false, 0x020003FCu},
    };
    static const PcCase arm9Cases[] = {
        {0x02000100u, true, false, 0x02000100u},
        {0x02000101u, true, true, 0x02000100u},
        {0x02000102u, false, false, kArmPc},  // bits[1:0] == 0b10: refused
        {0x02000103u, true, true, 0x02000102u},
        {0x020003FEu, false, false, kArmPc},
        {0x020003FFu, true, true, 0x020003FEu},
    };

    for (const CpuModel model : {kArm7, kArm9}) {
        const std::uint32_t base = kData + 0x300u;
        const PcCase* cases = model == kArm7 ? arm7Cases : arm9Cases;
        const std::size_t caseCount = model == kArm7 ? 5u : 6u;

        for (std::size_t c = 0u; c < caseCount; ++c) {
            const PcCase& testCase = cases[c];
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, true, false, true, true);
            const std::uint32_t beforeCpsr = cpu.cpsr();
            bus.memory().write32(model, base, 0x12340000u);
            bus.memory().write32(model, base + 4u, testCase.loadedPc);
            // LDMIA R1!, {R0, PC}
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, true, true, 1u, 0x8001u));
            cpu.setReg(1u, base);
            cpu.setReg(0u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);

            // Both words are read before the target is validated.
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kRead, base, 0x12340000u);
            expectAccess(bus, 1u, kRead, base + 4u, testCase.loadedPc);
            expectBusClean(bus);

            if (testCase.ok) {
                DUET_CHECK(result == StepResult::Ok);
                DUET_CHECK(cpu.reg(0u) == 0x12340000u);
                DUET_CHECK(cpu.reg(1u) == base + 8u);
                DUET_CHECK(cpu.pc() == testCase.pc);
                DUET_CHECK(cpu.isThumb() == testCase.thumb);
                // LDM(1) touches T only on ARM946E-S; the flags are kept.
                const std::uint32_t expectedCpsr =
                    testCase.thumb ? (beforeCpsr | kCpsrT) : (beforeCpsr & ~kCpsrT);
                DUET_CHECK(cpu.cpsr() == expectedCpsr);
            } else {
                // ARM946E-S: bits[1:0] == 0b10 is refused after the reads,
                // with no register, write-back, CPSR, or PC change.
                DUET_CHECK(result == StepResult::Unimplemented);
                expectUnchanged(cpu, before);
            }
        }

        // STM(1) with the PC in the list also stores the instruction address
        // plus 12, matching STR PC; flags and registers are unchanged.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, true, false, true, false);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, false, false, false, 1u, 0x8001u));
            cpu.setReg(1u, base);
            cpu.setReg(0u, 0x0F0F0F0Fu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x0F0F0F0Fu);
            DUET_CHECK(cpu.reg(1u) == base);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kWrite, base, 0x0F0F0F0Fu);
            expectAccess(bus, 1u, kWrite, base + 4u, kArmPc + 12u);
            expectBusClean(bus);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM LDM(3): loading the PC with S == 1 restores CPSR from SPSR.
// ---------------------------------------------------------------------------

void testArmBlockTransferExceptionReturn() {
    const std::uint32_t base = kData + 0x400u;
    const std::uint32_t w0 = 0xCAFEF00Du;
    const std::uint32_t w1 = 0x0BADC0DEu;

    for (const CpuModel model : {kArm7, kArm9}) {
        // Exception return to User ARM state. Write-back goes to the old
        // (IRQ) bank before the CPSR is restored, so the IRQ stack pointer
        // moves while the User bank keeps its registers.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(13u, base);         // IRQ SP
            cpu.setReg(14u, 0x14141414u);  // IRQ LR
            const std::uint32_t target = 0x02000200u;
            bus.memory().write32(model, base, w0);
            bus.memory().write32(model, base + 4u, w1);
            bus.memory().write32(model, base + 8u, target);
            // LDMIA SP!, {R0, R1, PC}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, true, true, 13u, 0x8003u));
            const std::uint32_t savedCpsr = kCpsrZ | kCpsrC | 0x10u;  // Z, C, User, ARM
            cpu.setSpsr(savedCpsr);
            DUET_CHECK(cpu.spsr() == savedCpsr);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.mode() == ProcessorMode::User);
            DUET_CHECK(!cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == savedCpsr);
            DUET_CHECK(cpu.pc() == target);
            DUET_CHECK(cpu.reg(0u) == w0);
            DUET_CHECK(cpu.reg(1u) == w1);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, base, w0);
            expectAccess(bus, 1u, kRead, base + 4u, w1);
            expectAccess(bus, 2u, kRead, base + 8u, target);
            expectBusClean(bus);

            // User SP and LR were never written.
            DUET_CHECK(cpu.reg(13u) == 0u);
            DUET_CHECK(cpu.reg(14u) == 0u);
            cpu.setCpsr((cpu.cpsr() & ~kCpsrModeMask) | 0x12u);
            DUET_CHECK(cpu.mode() == ProcessorMode::Irq);
            DUET_CHECK(cpu.reg(13u) == base + 12u);
            DUET_CHECK(cpu.reg(14u) == 0x14141414u);
        }

        // Exception return to FIQ state: the loaded R8/R9 land in the old
        // (IRQ/shared) bank before CPSR is restored, so the FIQ bank keeps
        // its own values and write-back goes to the IRQ stack pointer.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::Fiq);
            cpu.setReg(8u, 0xF8F8F8F8u);   // FIQ R8
            cpu.setReg(9u, 0xF9F9F9F9u);   // FIQ R9
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(8u, 0x08080808u);   // Shared (IRQ) R8
            cpu.setReg(9u, 0x09090909u);   // Shared (IRQ) R9
            cpu.setReg(13u, base);         // IRQ SP
            const std::uint32_t target = 0x02000300u;
            bus.memory().write32(model, base, w0);
            bus.memory().write32(model, base + 4u, w1);
            bus.memory().write32(model, base + 8u, target);
            // LDMIA SP!, {R8, R9, PC}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, true, true, 13u, 0x8300u));
            const std::uint32_t savedCpsr = kCpsrZ | 0x10u | 0x01u;  // Z, FIQ, ARM
            cpu.setSpsr(savedCpsr);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.mode() == ProcessorMode::Fiq);
            DUET_CHECK(!cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == savedCpsr);
            DUET_CHECK(cpu.pc() == target);
            // FIQ's own registers are untouched by the loads.
            DUET_CHECK(cpu.reg(8u) == 0xF8F8F8F8u);
            DUET_CHECK(cpu.reg(9u) == 0xF9F9F9F9u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, base, w0);
            expectAccess(bus, 1u, kRead, base + 4u, w1);
            expectAccess(bus, 2u, kRead, base + 8u, target);
            expectBusClean(bus);

            // The loads went into the shared R8-R12 bank, and write-back
            // went to IRQ SP in the old mode.
            setMode(cpu, ProcessorMode::System);
            DUET_CHECK(cpu.reg(8u) == w0);
            DUET_CHECK(cpu.reg(9u) == w1);
            setMode(cpu, ProcessorMode::Irq);
            DUET_CHECK(cpu.reg(13u) == base + 12u);
            DUET_CHECK(cpu.reg(8u) == w0);
            DUET_CHECK(cpu.reg(9u) == w1);
        }

        // Exception return matrix: the restored SPSR.T selects ARM or Thumb
        // state; only an ARM-state return rejects a target with bit 1 set,
        // and that rejection happens before any state change.
        struct ReturnCase {
            std::uint32_t savedCpsr;
            std::uint32_t loadedPc;
            bool ok;
        };
        static const ReturnCase returnCases[] = {
            {0x60000010u, 0x02000200u, true},   // User ARM, aligned target
            {0x60000010u, 0x02000201u, true},   // User ARM, bit 0 ignored
            {0x60000010u, 0x02000202u, false},  // ARM target with bit 1 set
            {0x60000010u, 0x02000203u, false},
            {0x8000003Fu, 0x02001101u, true},   // System Thumb, bit 0 ignored
            {0x8000003Fu, 0x02001100u, true},
            {0x8000003Fu, 0x02001102u, true},   // bit 1 legal in Thumb state
            {0x8000003Fu, 0x02001103u, true},
        };
        for (const ReturnCase& testCase : returnCases) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(13u, base);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(1u, 0xDEADBEEFu);
            bus.memory().write32(model, base, w0);
            bus.memory().write32(model, base + 4u, w1);
            bus.memory().write32(model, base + 8u, testCase.loadedPc);
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, true, true, 13u, 0x8003u));
            cpu.setSpsr(testCase.savedCpsr);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, base, w0);
            expectAccess(bus, 1u, kRead, base + 4u, w1);
            expectAccess(bus, 2u, kRead, base + 8u, testCase.loadedPc);
            expectBusClean(bus);

            if (testCase.ok) {
                const bool thumb = (testCase.savedCpsr & kCpsrT) != 0u;
                DUET_CHECK(result == StepResult::Ok);
                DUET_CHECK(cpu.cpsr() == testCase.savedCpsr);
                DUET_CHECK(cpu.mode() ==
                           (thumb ? ProcessorMode::System : ProcessorMode::User));
                DUET_CHECK(cpu.isThumb() == thumb);
                DUET_CHECK(cpu.pc() ==
                           (thumb ? (testCase.loadedPc & ~1u) : (testCase.loadedPc & ~3u)));
                DUET_CHECK(cpu.reg(0u) == w0);
                DUET_CHECK(cpu.reg(1u) == w1);
                DUET_CHECK(cpu.spsr() == 0u);  // No SPSR in User/System.
            } else {
                DUET_CHECK(result == StepResult::Unimplemented);
                expectUnchanged(cpu, before);
            }
        }

        // LDM(3) with write-back and the base in the list is refused with no
        // data access.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(13u, base);
            cpu.setSpsr(0x00000010u);
            // LDMIA SP!, {SP, PC}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, true, true, 13u, 0xA000u));
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // LDM(3) without write-back and the base in the list is allowed: the
        // loaded value becomes the old-mode base register and the PC is
        // restored from SPSR.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(13u, base);
            const std::uint32_t newSp = 0x02000C00u;
            const std::uint32_t target = 0x02000400u;
            bus.memory().write32(model, base, newSp);
            bus.memory().write32(model, base + 4u, target);
            // LDMIA SP, {SP, PC}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, false, true, 13u, 0xA000u));
            const std::uint32_t savedCpsr = 0x00000010u;  // User ARM
            cpu.setSpsr(savedCpsr);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.mode() == ProcessorMode::User);
            DUET_CHECK(cpu.pc() == target);
            DUET_CHECK(cpu.cpsr() == savedCpsr);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kRead, base, newSp);
            expectAccess(bus, 1u, kRead, base + 4u, target);
            expectBusClean(bus);

            // The User SP is still zero; the loaded value went to the IRQ SP.
            DUET_CHECK(cpu.reg(13u) == 0u);
            cpu.setCpsr((cpu.cpsr() & ~kCpsrModeMask) | 0x12u);
            DUET_CHECK(cpu.reg(13u) == newSp);
        }

        // S == 1 forms other than LDM(3) are privileged-only: refused in User
        // and System modes with no data access.
        for (const ProcessorMode mode : {ProcessorMode::User, ProcessorMode::System}) {
            for (const std::uint32_t instruction : {
                     // LDMIA R1, {R0, R2}^  (LDM(2), no PC, no write-back)
                     armBlock(0xEu, false, true, true, false, true, 1u, 0x0005u),
                     // STMIA R1, {R0, R2}^  (STM(2), no write-back)
                     armBlock(0xEu, false, true, true, false, false, 1u, 0x0005u),
                     // LDMIA R1, {R0, PC}^  (LDM(3) is privileged too)
                     armBlock(0xEu, false, true, true, false, true, 1u, 0x8001u),
                     // STMIA R1, {R0, PC}^  (S == 1 store)
                     armBlock(0xEu, false, true, true, false, false, 1u, 0x8001u),
                 }) {
                RecordingBus bus(model);
                Cpu cpu(model);
                setArmState(cpu, kArmPc);
                setMode(cpu, mode);
                cpu.setReg(1u, base);
                cpu.setReg(0u, 0xAAAA0000u);
                bus.memory().write32(model, kArmPc, instruction);
                const CpuSnapshot before = snapshot(cpu);

                const StepResult result = cpu.step(bus);
                DUET_CHECK(result == StepResult::Unimplemented);
                expectRejected(bus, result);
                expectUnchanged(cpu, before);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// ARM LDM(2)/STM(2): user-bank transfers with S == 1 and no PC.
// ---------------------------------------------------------------------------

void testArmBlockTransferUserBank() {
    for (const CpuModel model : {kArm7, kArm9}) {
        const std::uint32_t base = kData + 0x500u;

        // LDM(2) from FIQ mode loads into the User bank (R8-R14 only; R0-R7
        // are shared), leaves the FIQ bank and the CPSR untouched, and does
        // not advance the base's user-bank alias.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::System);  // Shares the User bank.
            cpu.setReg(8u, 0x88880000u);          // User R8
            cpu.setReg(13u, 0x13130000u);         // User SP
            cpu.setReg(14u, 0x14140000u);         // User LR
            setMode(cpu, ProcessorMode::Fiq);
            cpu.setReg(0u, 0xF0F00000u);
            cpu.setReg(8u, 0xF8F80000u);          // FIQ R8
            cpu.setReg(13u, 0xF13F1300u);         // FIQ SP
            cpu.setReg(14u, 0xF14F1400u);         // FIQ LR
            const std::uint32_t cpsr = cpu.cpsr();

            bus.memory().write32(model, base, 0x0A0A0A0Au);
            bus.memory().write32(model, base + 4u, 0x08080808u);
            bus.memory().write32(model, base + 8u, 0x0D0D0D0Du);
            bus.memory().write32(model, base + 12u, 0x0E0E0E0Eu);
            // LDMIA R1, {R0, R8, R13, R14}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, false, true, 1u, 0x6101u));
            cpu.setReg(1u, base);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            // The current (FIQ) view: only the shared R0 changed.
            DUET_CHECK(cpu.reg(0u) == 0x0A0A0A0Au);
            DUET_CHECK(cpu.reg(8u) == 0xF8F80000u);
            DUET_CHECK(cpu.reg(13u) == 0xF13F1300u);
            DUET_CHECK(cpu.reg(14u) == 0xF14F1400u);
            DUET_CHECK(cpu.reg(1u) == base);
            DUET_CHECK(cpu.mode() == ProcessorMode::Fiq);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 4u);
            expectAccess(bus, 0u, kRead, base, 0x0A0A0A0Au);
            expectAccess(bus, 1u, kRead, base + 4u, 0x08080808u);
            expectAccess(bus, 2u, kRead, base + 8u, 0x0D0D0D0Du);
            expectAccess(bus, 3u, kRead, base + 12u, 0x0E0E0E0Eu);
            expectBusClean(bus);

            // The User/System view sees the loaded R8, SP, and LR.
            setMode(cpu, ProcessorMode::System);
            DUET_CHECK(cpu.reg(0u) == 0x0A0A0A0Au);
            DUET_CHECK(cpu.reg(8u) == 0x08080808u);
            DUET_CHECK(cpu.reg(13u) == 0x0D0D0D0Du);
            DUET_CHECK(cpu.reg(14u) == 0x0E0E0E0Eu);
        }

        // STM(2) from FIQ mode stores the User bank, and a listed PC stores
        // the address of the instruction plus 12. The FIQ bank and flags are
        // untouched.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setFlags(cpu, true, true, false, true);
            setMode(cpu, ProcessorMode::System);
            cpu.setReg(8u, 0x88880000u);   // User R8
            cpu.setReg(13u, 0x13130000u);  // User SP
            cpu.setReg(14u, 0x14140000u);  // User LR
            setMode(cpu, ProcessorMode::Fiq);
            cpu.setReg(0u, 0xF0F00000u);
            cpu.setReg(8u, 0xF8F80000u);   // FIQ R8
            cpu.setReg(13u, 0xF13F1300u);  // FIQ SP
            cpu.setReg(14u, 0xF14F1400u);  // FIQ LR
            const std::uint32_t cpsr = cpu.cpsr();
            // STMIA R1, {R0, R8, R13, R14, PC}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, false, true, true, false, false, 1u, 0xE101u));
            cpu.setReg(1u, base);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xF0F00000u);
            DUET_CHECK(cpu.reg(8u) == 0xF8F80000u);
            DUET_CHECK(cpu.reg(13u) == 0xF13F1300u);
            DUET_CHECK(cpu.reg(14u) == 0xF14F1400u);
            DUET_CHECK(cpu.mode() == ProcessorMode::Fiq);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);  // STM(2) never loads the PC.
            DUET_CHECK(bus.dataAccessCount() == 5u);
            expectAccess(bus, 0u, kWrite, base, 0xF0F00000u);
            expectAccess(bus, 1u, kWrite, base + 4u, 0x88880000u);
            expectAccess(bus, 2u, kWrite, base + 8u, 0x13130000u);
            expectAccess(bus, 3u, kWrite, base + 12u, 0x14140000u);
            expectAccess(bus, 4u, kWrite, base + 16u, kArmPc + 12u);
            expectBusClean(bus);
        }

        // LDM(2) and STM(2) require W == 0: write-back forms are refused
        // with no data access.
        for (const std::uint32_t instruction : {
                 // LDMIA R1!, {R0, R2}^
                 armBlock(0xEu, false, true, true, true, true, 1u, 0x0005u),
                 // STMIA R1!, {R0, R2}^
                 armBlock(0xEu, false, true, true, true, false, 1u, 0x0005u),
             }) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::Irq);
            cpu.setReg(1u, base);
            bus.memory().write32(model, kArmPc, instruction);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }
    }
}

// ---------------------------------------------------------------------------
// Thumb format 14: PUSH and POP.
// ---------------------------------------------------------------------------

void testThumbPushPop() {
    // Encoder goldens against documented encodings.
    DUET_CHECK(thumbPushPop(false, true, 0x10u) == 0xB510u);   // PUSH {R4, LR}
    DUET_CHECK(thumbPushPop(true, true, 0x10u) == 0xBD10u);    // POP {R4, PC}
    DUET_CHECK(thumbPushPop(false, false, 0xFFu) == 0xB4FFu);  // PUSH {R0-R7}

    struct PcCase {
        std::uint32_t loadedPc;
        bool ok;
        bool thumb;        // expected T state after the pop
        std::uint32_t pc;  // expected PC after the pop
    };
    static const PcCase arm7Cases[] = {
        {0x02002000u, true, true, 0x02002000u},
        {0x02002001u, true, true, 0x02002000u},
        {0x02002002u, true, true, 0x02002002u},  // Stays Thumb: only bit 0 is cleared.
        {0x02002003u, true, true, 0x02002002u},
    };
    static const PcCase arm9Cases[] = {
        {0x02002000u, true, false, 0x02002000u},  // Bit 0 clear selects ARM state.
        {0x02002001u, true, true, 0x02002000u},
        {0x02002002u, false, true, kThumbPc},     // bits[1:0] == 0b10: refused
        {0x02002003u, true, true, 0x02002002u},
        {0x02002005u, true, true, 0x02002004u},
        {0x02002006u, false, true, kThumbPc},
    };

    for (const CpuModel model : {kArm7, kArm9}) {
        const std::uint32_t sp = kData + 0x100u;

        // PUSH {R0, R3}: R0 is stored first (at the lower address), SP
        // decreases by 8, flags and the Thumb state are untouched.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, true, false, true, false);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, thumbPushPop(false, false, 0x09u));
            cpu.setReg(13u, sp);
            cpu.setReg(0u, 0x11111111u);
            cpu.setReg(3u, 0x33333333u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == sp - 8u);
            DUET_CHECK(cpu.reg(0u) == 0x11111111u);
            DUET_CHECK(cpu.reg(3u) == 0x33333333u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kWrite, sp - 8u, 0x11111111u);
            expectAccess(bus, 1u, kWrite, sp - 4u, 0x33333333u);
            expectBusClean(bus);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, sp - 8u, word));
            DUET_CHECK(word == 0x11111111u);
            DUET_CHECK(bus.memory().read32(model, sp - 4u, word));
            DUET_CHECK(word == 0x33333333u);
        }

        // POP {R0, R3}: loads from ascending addresses, SP increases by 8,
        // flags are untouched.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, false, true, false, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, thumbPushPop(true, false, 0x09u));
            bus.memory().write32(model, sp, 0xAAAA0000u);
            bus.memory().write32(model, sp + 4u, 0xBBBB0003u);
            cpu.setReg(13u, sp);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(3u, 0xDEADBEEFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xAAAA0000u);
            DUET_CHECK(cpu.reg(3u) == 0xBBBB0003u);
            DUET_CHECK(cpu.reg(13u) == sp + 8u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kRead, sp, 0xAAAA0000u);
            expectAccess(bus, 1u, kRead, sp + 4u, 0xBBBB0003u);
            expectBusClean(bus);
        }

        // PUSH {R0-R7, LR}: the full list stores R0-R7 in ascending register
        // order followed by LR (current bank) at the highest address.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            const std::uint32_t top = kData + 0x40u;
            bus.memory().write16(model, kThumbPc, thumbPushPop(false, true, 0xFFu));
            for (std::uint8_t r = 0u; r < 8u; ++r) {
                cpu.setReg(r, 0xD0000000u | (static_cast<std::uint32_t>(r) << 8) | r);
            }
            cpu.setReg(13u, top);
            cpu.setReg(14u, 0xEEE0EEE0u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == top - 36u);
            DUET_CHECK(cpu.reg(14u) == 0xEEE0EEE0u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(bus.dataAccessCount() == 9u);
            for (std::uint32_t r = 0u; r < 8u; ++r) {
                expectAccess(bus, r, kWrite, top - 36u + 4u * r,
                             0xD0000000u | (r << 8) | r);
            }
            expectAccess(bus, 8u, kWrite, top - 4u, 0xEEE0EEE0u);
            expectBusClean(bus);
        }

        // PUSH {LR} (0xB500) and POP {PC} (0xBD00): the low-register mask
        // is empty, so the single extra register is the whole list.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            const std::uint32_t top = kData + 0x680u;
            const std::uint32_t returnAddress = kData + 0x700u;
            setFlags(cpu, false, true, false, true);
            const std::uint32_t cpsr = cpu.cpsr();
            bus.memory().write16(model, kThumbPc, 0xB500u);       // PUSH {LR}
            bus.memory().write16(model, kThumbPc + 2u, 0xBD00u);  // POP {PC}
            cpu.setReg(13u, top);
            cpu.setReg(14u, returnAddress | 1u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == top - 4u);
            DUET_CHECK(cpu.reg(14u) == (returnAddress | 1u));
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.dataAccessCount() == 1u);
            expectAccess(bus, 0u, kWrite, top - 4u, returnAddress | 1u);
            expectBusClean(bus);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == top);
            DUET_CHECK(cpu.pc() == returnAddress);
            DUET_CHECK(cpu.isThumb());  // Bit 0 set selects Thumb on both models.
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 1u, kRead, top - 4u, returnAddress | 1u);
            expectBusClean(bus);
        }

        // PUSH {R1, LR} in FIQ mode uses the FIQ bank for SP and LR; the
        // other banks' SP and LR are untouched.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            cpu.setCpsr((cpu.cpsr() & ~kCpsrModeMask) | 0x11u | kCpsrT);  // FIQ, Thumb
            setThumbState(cpu, kThumbPc);
            const std::uint32_t top = kData + 0x80u;
            bus.memory().write16(model, kThumbPc, thumbPushPop(false, true, 0x02u));
            cpu.setReg(13u, top);          // FIQ SP
            cpu.setReg(14u, 0xF14F1400u);  // FIQ LR
            cpu.setReg(1u, 0x01010101u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == top - 8u);
            DUET_CHECK(cpu.reg(14u) == 0xF14F1400u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kWrite, top - 8u, 0x01010101u);
            expectAccess(bus, 1u, kWrite, top - 4u, 0xF14F1400u);
            expectBusClean(bus);

            // POP {R1} in FIQ mode advances only the FIQ SP, by one word.
            cpu.setPc(kThumbPc);
            bus.clearAccesses();
            bus.memory().write16(model, kThumbPc, thumbPushPop(true, false, 0x02u));
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == 0x01010101u);
            DUET_CHECK(cpu.reg(13u) == top - 4u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(bus.dataAccessCount() == 1u);
            expectAccess(bus, 0u, kRead, top - 8u, 0x01010101u);

            // The IRQ bank's SP and LR were never touched.
            setMode(cpu, ProcessorMode::Irq);
            DUET_CHECK(cpu.reg(13u) == 0u);
            DUET_CHECK(cpu.reg(14u) == 0u);
        }

        // An unaligned SP is aligned down for the addresses, while the SP
        // update keeps the low bits of the raw value: SP = raw -/+ 4N.
        {
            const std::uint32_t rawSp = kData + 0x102u;
            const std::uint32_t aligned = kData + 0x100u;
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, thumbPushPop(false, false, 0x09u));
            cpu.setReg(13u, rawSp);
            cpu.setReg(0u, 0x66666666u);
            cpu.setReg(3u, 0x77777777u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(13u) == rawSp - 8u);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kWrite, aligned - 8u, 0x66666666u);
            expectAccess(bus, 1u, kWrite, aligned - 4u, 0x77777777u);
            expectBusClean(bus);
        }
        {
            const std::uint32_t rawSp = kData + 0x102u;
            const std::uint32_t aligned = kData + 0x100u;
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, thumbPushPop(true, false, 0x09u));
            bus.memory().write32(model, aligned, 0x12121212u);
            bus.memory().write32(model, aligned + 4u, 0x34343434u);
            cpu.setReg(13u, rawSp);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x12121212u);
            DUET_CHECK(cpu.reg(3u) == 0x34343434u);
            DUET_CHECK(cpu.reg(13u) == rawSp + 8u);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kRead, aligned, 0x12121212u);
            expectAccess(bus, 1u, kRead, aligned + 4u, 0x34343434u);
            expectBusClean(bus);
        }

        // POP {R0-R7, PC}: bit 0 of the loaded value selects ARM (ARM946E-S)
        // or is ignored (ARM7TDMI, which stays in Thumb state); bits[1:0] ==
        // 0b10 is refused on ARM946E-S after all reads, with no state change.
        {
            const std::uint32_t top = kData + 0x40u;
            const PcCase* cases = model == kArm7 ? arm7Cases : arm9Cases;
            const std::size_t caseCount = model == kArm7 ? 4u : 6u;
            for (std::size_t c = 0u; c < caseCount; ++c) {
                const PcCase& testCase = cases[c];
                RecordingBus bus(model);
                Cpu cpu(model);
                setThumbState(cpu, kThumbPc);
                setFlags(cpu, false, true, true, true);
                const std::uint32_t beforeCpsr = cpu.cpsr();
                bus.memory().write16(model, kThumbPc, thumbPushPop(true, true, 0xFFu));
                for (std::uint32_t r = 0u; r < 8u; ++r) {
                    bus.memory().write32(model, top + 4u * r, 0xB0000000u | r);
                }
                bus.memory().write32(model, top + 32u, testCase.loadedPc);
                cpu.setReg(13u, top);
                const CpuSnapshot before = snapshot(cpu);

                const StepResult result = cpu.step(bus);
                DUET_CHECK(bus.dataAccessCount() == 9u);
                for (std::uint32_t r = 0u; r < 8u; ++r) {
                    expectAccess(bus, r, kRead, top + 4u * r, 0xB0000000u | r);
                }
                expectAccess(bus, 8u, kRead, top + 32u, testCase.loadedPc);
                expectBusClean(bus);

                if (testCase.ok) {
                    DUET_CHECK(result == StepResult::Ok);
                    for (std::uint32_t r = 0u; r < 8u; ++r) {
                        DUET_CHECK(cpu.reg(r) == (0xB0000000u | r));
                    }
                    DUET_CHECK(cpu.reg(13u) == top + 36u);
                    DUET_CHECK(cpu.pc() == testCase.pc);
                    DUET_CHECK(cpu.isThumb() == testCase.thumb);
                    // Only the T bit may change; the flags are preserved.
                    const std::uint32_t lowFlags = allFlags | kCpsrI | kCpsrF;
                    DUET_CHECK((cpu.cpsr() & lowFlags) == (beforeCpsr & lowFlags));
                    DUET_CHECK(((cpu.cpsr() & kCpsrT) != 0u) == testCase.thumb);
                } else {
                    DUET_CHECK(result == StepResult::Unimplemented);
                    expectUnchanged(cpu, before);
                }
            }
        }

        // Empty register lists without LR or PC: 0xB400 (PUSH {}) and
        // 0xBC00 (POP {}) are refused with no data access.
        for (const std::uint16_t instruction : {0xB400u, 0xBC00u}) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, instruction);
            cpu.setReg(13u, sp);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }
    }

    // A PUSH {R4, LR} / POP {R4, PC} pair returns to the caller's Thumb
    // instruction; the loaded return address keeps bit 0 set.
    for (const CpuModel model : {kArm7, kArm9}) {
        RecordingBus bus(model);
        Cpu cpu(model);
        setThumbState(cpu, kThumbPc);
        const std::uint32_t top = kData + 0x600u;
        const std::uint32_t returnAddress = kData + 0x500u;
        bus.memory().write16(model, kThumbPc, thumbPushPop(false, true, 0x10u));       // PUSH {R4, LR}
        bus.memory().write16(model, kThumbPc + 2u, thumbPushPop(true, true, 0x10u));   // POP {R4, PC}
        bus.memory().write16(model, returnAddress, thumbMovImm(5u, 0x77u));            // MOV R5, #0x77
        cpu.setReg(13u, top);
        cpu.setReg(14u, returnAddress | 1u);
        cpu.setReg(4u, 0x44444444u);
        cpu.setReg(5u, 0u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(13u) == top - 8u);
        DUET_CHECK(cpu.pc() == kThumbPc + 2u);
        DUET_CHECK(cpu.reg(4u) == 0x44444444u);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(4u) == 0x44444444u);
        DUET_CHECK(cpu.reg(13u) == top);
        DUET_CHECK(cpu.pc() == returnAddress);
        DUET_CHECK(cpu.isThumb());
        DUET_CHECK(bus.dataAccessCount() == 4u);
        expectAccess(bus, 0u, kWrite, top - 8u, 0x44444444u);
        expectAccess(bus, 1u, kWrite, top - 4u, returnAddress | 1u);
        expectAccess(bus, 2u, kRead, top - 8u, 0x44444444u);
        expectAccess(bus, 3u, kRead, top - 4u, returnAddress | 1u);
        expectBusClean(bus);

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(cpu.reg(5u) == 0x77u);
        DUET_CHECK(cpu.pc() == returnAddress + 2u);
        DUET_CHECK(cpu.isThumb());
    }
}

// ---------------------------------------------------------------------------
// Thumb format 15: LDMIA and STMIA.
// ---------------------------------------------------------------------------

void testThumbMultipleTransfer() {
    // Encoder goldens against documented encodings.
    DUET_CHECK(thumbMultiple(false, 1u, 0x0Au) == 0xC10Au);  // STMIA R1!, {R1, R3}
    DUET_CHECK(thumbMultiple(true, 0u, 0x0Bu) == 0xC80Bu);   // LDMIA R0!, {R0, R1, R3}

    for (const CpuModel model : {kArm7, kArm9}) {
        const std::uint32_t base = kData + 0x100u;

        // LDMIA R1!, {R0, R2, R5}: words at ascending addresses go to
        // ascending registers, R1 becomes base + 12, flags are untouched.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, true, false, true, false);
            const std::uint32_t cpsr = cpu.cpsr();
            for (std::uint32_t i = 0u; i < 3u; ++i) {
                bus.memory().write32(model, base + 4u * i, wordAt(base + 4u * i));
            }
            bus.memory().write16(model, kThumbPc, thumbMultiple(true, 1u, 0x25u));
            cpu.setReg(1u, base);
            cpu.setReg(0u, 0xDEADBEEFu);
            cpu.setReg(2u, 0xDEADBEEFu);
            cpu.setReg(5u, 0xDEADBEEFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == wordAt(base));
            DUET_CHECK(cpu.reg(2u) == wordAt(base + 4u));
            DUET_CHECK(cpu.reg(5u) == wordAt(base + 8u));
            DUET_CHECK(cpu.reg(1u) == base + 12u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, base, wordAt(base));
            expectAccess(bus, 1u, kRead, base + 4u, wordAt(base + 4u));
            expectAccess(bus, 2u, kRead, base + 8u, wordAt(base + 8u));
            expectBusClean(bus);
            for (std::uint32_t i = 0u; i < 3u; ++i) {
                std::uint32_t word = 0u;
                DUET_CHECK(bus.memory().read32(model, base + 4u * i, word));
                DUET_CHECK(word == wordAt(base + 4u * i));
            }
        }

        // LDMIA R1!, {R0, R1, R2}: the loaded value for R1 wins over the
        // write-back.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write32(model, base, 0x01010101u);
            bus.memory().write32(model, base + 4u, 0x02020202u);
            bus.memory().write32(model, base + 8u, 0x03030303u);
            bus.memory().write16(model, kThumbPc, thumbMultiple(true, 1u, 0x07u));
            cpu.setReg(1u, base);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x01010101u);
            DUET_CHECK(cpu.reg(1u) == 0x02020202u);
            DUET_CHECK(cpu.reg(2u) == 0x03030303u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kRead, base, 0x01010101u);
            expectAccess(bus, 1u, kRead, base + 4u, 0x02020202u);
            expectAccess(bus, 2u, kRead, base + 8u, 0x03030303u);
            expectBusClean(bus);
        }

        // STMIA R1!, {R0, R2, R5}: stores in ascending register order, R1
        // becomes base + 12, neighbours keep their sentinel, flags kept.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            setFlags(cpu, false, false, true, true);
            const std::uint32_t cpsr = cpu.cpsr();
            for (std::uint32_t a = base - 4u; a <= base + 12u; a += 4u) {
                bus.memory().write32(model, a, 0x5A5A5A5Au);
            }
            bus.memory().write16(model, kThumbPc, thumbMultiple(false, 1u, 0x25u));
            cpu.setReg(0u, 0x11110000u);
            cpu.setReg(1u, base);
            cpu.setReg(2u, 0x22220000u);
            cpu.setReg(5u, 0x55550000u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x11110000u);
            DUET_CHECK(cpu.reg(1u) == base + 12u);
            DUET_CHECK(cpu.reg(2u) == 0x22220000u);
            DUET_CHECK(cpu.reg(5u) == 0x55550000u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == cpsr);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kWrite, base, 0x11110000u);
            expectAccess(bus, 1u, kWrite, base + 4u, 0x22220000u);
            expectAccess(bus, 2u, kWrite, base + 8u, 0x55550000u);
            expectBusClean(bus);
            for (std::uint32_t a = base - 4u; a <= base + 12u; a += 4u) {
                std::uint32_t expected = 0x5A5A5A5Au;
                if (a == base) {
                    expected = 0x11110000u;
                } else if (a == base + 4u) {
                    expected = 0x22220000u;
                } else if (a == base + 8u) {
                    expected = 0x55550000u;
                }
                std::uint32_t word = 0u;
                DUET_CHECK(bus.memory().read32(model, a, word));
                DUET_CHECK(word == expected);
            }
        }

        // STMIA R1!, {R1, R3, R5}: the base is the lowest-numbered register
        // in the list, so the original base is stored first.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, thumbMultiple(false, 1u, 0x2Au));
            cpu.setReg(1u, base);
            cpu.setReg(3u, 0x33333333u);
            cpu.setReg(5u, 0x55555555u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == base + 12u);
            DUET_CHECK(cpu.pc() == kThumbPc + 2u);
            DUET_CHECK(bus.dataAccessCount() == 3u);
            expectAccess(bus, 0u, kWrite, base, base);
            expectAccess(bus, 1u, kWrite, base + 4u, 0x33333333u);
            expectAccess(bus, 2u, kWrite, base + 8u, 0x55555555u);
            expectBusClean(bus);
        }

        // STMIA R1!, {R0, R1, R3}: the base is in the list with a
        // lower-numbered register, which is UNPREDICTABLE and refused.
        for (const std::uint32_t list : {0x0003u, 0x000Bu, 0x0023u, 0x0043u}) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, thumbMultiple(false, 1u, list));
            cpu.setReg(0u, 0xAAAA0000u);
            cpu.setReg(1u, base);
            cpu.setReg(3u, 0xBBBB0003u);
            cpu.setReg(5u, 0xCCCC0005u);
            cpu.setReg(6u, 0xDDDD0006u);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }

        // Unaligned base: transfer addresses use the aligned base, while RB
        // advances by 4N from the raw value.
        {
            const std::uint32_t rawBase = kData + 0x102u;
            const std::uint32_t aligned = kData + 0x100u;
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write32(model, aligned, 0xAAAA1111u);
            bus.memory().write32(model, aligned + 4u, 0xBBBB2222u);
            bus.memory().write16(model, kThumbPc, thumbMultiple(true, 1u, 0x05u));
            cpu.setReg(1u, rawBase);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xAAAA1111u);
            DUET_CHECK(cpu.reg(2u) == 0xBBBB2222u);
            DUET_CHECK(cpu.reg(1u) == rawBase + 8u);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kRead, aligned, 0xAAAA1111u);
            expectAccess(bus, 1u, kRead, aligned + 4u, 0xBBBB2222u);
            expectBusClean(bus);
        }
        {
            const std::uint32_t rawBase = kData + 0x102u;
            const std::uint32_t aligned = kData + 0x100u;
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, thumbMultiple(false, 1u, 0x05u));
            cpu.setReg(0u, 0xAAAA1111u);
            cpu.setReg(1u, rawBase);
            cpu.setReg(2u, 0xBBBB2222u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == rawBase + 8u);
            DUET_CHECK(cpu.reg(1u) == kData + 0x10Au);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kWrite, aligned, 0xAAAA1111u);
            expectAccess(bus, 1u, kWrite, aligned + 4u, 0xBBBB2222u);
            expectBusClean(bus);
        }

        // Empty register list: 0xC000 and 0xC800 are refused.
        for (const std::uint16_t instruction : {0xC000u, 0xC800u}) {
            RecordingBus bus(model);
            Cpu cpu(model);
            setThumbState(cpu, kThumbPc);
            bus.memory().write16(model, kThumbPc, instruction);
            cpu.setReg(0u, base);
            const CpuSnapshot before = snapshot(cpu);

            const StepResult result = cpu.step(bus);
            DUET_CHECK(result == StepResult::Unimplemented);
            expectRejected(bus, result);
            expectUnchanged(cpu, before);
        }
    }
}

// ---------------------------------------------------------------------------
// Multi-word transfers across an unmapped boundary, and the SWI vector.
// ---------------------------------------------------------------------------

void testBlockTransferMultiWordFaults() {
    // On ARM946E-S with WRAMCNT = 3 the shared-WRAM window is unmapped, so
    // 0x02FFFFF8 and 0x02FFFFFC are the last two mapped words before the
    // hole at 0x03000000.
    const std::uint32_t first = 0x02FFFFF8u;
    const std::uint32_t second = 0x02FFFFFCu;
    const std::uint32_t hole = 0x03000000u;
    const CpuModel model = kArm9;

    // LDMIA R1, {R2, R3, R4} (and R1! form): the first two reads succeed,
    // the third fails. No register, PC, CPSR, or write-back changes.
    for (const bool writeBackBit : {false, true}) {
        RecordingBus bus(model);
        Cpu cpu(model);
        setArmState(cpu, kArmPc);
        bus.memory().setWramControl(3u);
        bus.memory().write32(model, first, 0xAAAAAAA2u);
        bus.memory().write32(model, second, 0xBBBBBBB3u);
        bus.memory().write32(
            model, kArmPc,
            armBlock(0xEu, false, true, false, writeBackBit, true, 1u, 0x001Cu));
        cpu.setReg(1u, first);
        cpu.setReg(2u, 0xDEAD0002u);
        cpu.setReg(3u, 0xDEAD0003u);
        cpu.setReg(4u, 0xDEAD0004u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.fetchCount() == 1u);
        DUET_CHECK(bus.dataAccessCount() == 3u);
        expectAccess(bus, 0u, kRead, first, 0xAAAAAAA2u);
        expectAccess(bus, 1u, kRead, second, 0xBBBBBBB3u);
        expectAccess(bus, 2u, kRead, hole, 0u, false);
        expectBusClean(bus);
    }

    // STMIA R1!, {R0, R3, R5, R6}: the first two words are written, the
    // third write fails, and the fourth is never attempted. Earlier writes
    // remain in memory; R1, PC, and CPSR are unchanged.
    {
        RecordingBus bus(model);
        Cpu cpu(model);
        setArmState(cpu, kArmPc);
        bus.memory().setWramControl(3u);
        bus.memory().write32(
            model, kArmPc, armBlock(0xEu, false, true, false, true, false, 1u, 0x0069u));
        cpu.setReg(0u, 0x0000AAA0u);
        cpu.setReg(1u, first);
        cpu.setReg(3u, 0x0000BBB3u);
        cpu.setReg(5u, 0x0000CCC5u);
        cpu.setReg(6u, 0x0000DDD6u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 3u);  // The fourth write is not attempted.
        expectAccess(bus, 0u, kWrite, first, 0x0000AAA0u);
        expectAccess(bus, 1u, kWrite, second, 0x0000BBB3u);
        expectAccess(bus, 2u, kWrite, hole, 0x0000CCC5u, false);
        expectBusClean(bus);
        std::uint32_t word = 0u;
        DUET_CHECK(bus.memory().read32(model, first, word));
        DUET_CHECK(word == 0x0000AAA0u);
        DUET_CHECK(bus.memory().read32(model, second, word));
        DUET_CHECK(word == 0x0000BBB3u);
    }

    // Thumb LDMIA R1!, {R2, R3, R4}: fully atomic on fault.
    {
        RecordingBus bus(model);
        Cpu cpu(model);
        setThumbState(cpu, kThumbPc);
        bus.memory().setWramControl(3u);
        bus.memory().write32(model, first, 0xAAAAAAA2u);
        bus.memory().write32(model, second, 0xBBBBBBB3u);
        bus.memory().write16(model, kThumbPc, thumbMultiple(true, 1u, 0x1Cu));
        cpu.setReg(1u, first);
        cpu.setReg(2u, 0xDEAD0002u);
        cpu.setReg(3u, 0xDEAD0003u);
        cpu.setReg(4u, 0xDEAD0004u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 3u);
        expectAccess(bus, 0u, kRead, first, 0xAAAAAAA2u);
        expectAccess(bus, 1u, kRead, second, 0xBBBBBBB3u);
        expectAccess(bus, 2u, kRead, hole, 0u, false);
        expectBusClean(bus);
    }

    // Thumb POP {R0, R1, R2}: fully atomic on fault, SP and PC untouched.
    {
        RecordingBus bus(model);
        Cpu cpu(model);
        setThumbState(cpu, kThumbPc);
        bus.memory().setWramControl(3u);
        bus.memory().write32(model, first, 0x11110000u);
        bus.memory().write32(model, second, 0x22220001u);
        bus.memory().write16(model, kThumbPc, thumbPushPop(true, false, 0x07u));
        cpu.setReg(13u, first);
        cpu.setReg(0u, 0xDEAD0000u);
        cpu.setReg(1u, 0xDEAD0001u);
        cpu.setReg(2u, 0xDEAD0002u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 3u);
        expectAccess(bus, 0u, kRead, first, 0x11110000u);
        expectAccess(bus, 1u, kRead, second, 0x22220001u);
        expectAccess(bus, 2u, kRead, hole, 0u, false);
        expectBusClean(bus);
    }

    // Thumb STMIA R1!, {R0, R3, R5, R6}: partial writes, later words not
    // attempted, R1/PC/CPSR unchanged.
    {
        RecordingBus bus(model);
        Cpu cpu(model);
        setThumbState(cpu, kThumbPc);
        bus.memory().setWramControl(3u);
        bus.memory().write16(model, kThumbPc, thumbMultiple(false, 1u, 0x69u));
        cpu.setReg(0u, 0x0000AAA0u);
        cpu.setReg(1u, first);
        cpu.setReg(3u, 0x0000BBB3u);
        cpu.setReg(5u, 0x0000CCC5u);
        cpu.setReg(6u, 0x0000DDD6u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 3u);
        expectAccess(bus, 0u, kWrite, first, 0x0000AAA0u);
        expectAccess(bus, 1u, kWrite, second, 0x0000BBB3u);
        expectAccess(bus, 2u, kWrite, hole, 0x0000CCC5u, false);
        expectBusClean(bus);
        std::uint32_t word = 0u;
        DUET_CHECK(bus.memory().read32(model, first, word));
        DUET_CHECK(word == 0x0000AAA0u);
        DUET_CHECK(bus.memory().read32(model, second, word));
        DUET_CHECK(word == 0x0000BBB3u);
    }

    // Thumb PUSH {R0, R3, R5, R6} with SP just past the boundary: the two
    // words below 0x03000000 are written, the next write fails, and the
    // fourth word is not attempted. SP and PC are unchanged.
    {
        RecordingBus bus(model);
        Cpu cpu(model);
        setThumbState(cpu, kThumbPc);
        bus.memory().setWramControl(3u);
        bus.memory().write16(model, kThumbPc, thumbPushPop(false, false, 0x69u));
        cpu.setReg(13u, 0x03000008u);
        cpu.setReg(0u, 0x0000AAA0u);
        cpu.setReg(3u, 0x0000BBB3u);
        cpu.setReg(5u, 0x0000CCC5u);
        cpu.setReg(6u, 0x0000DDD6u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 3u);
        expectAccess(bus, 0u, kWrite, first, 0x0000AAA0u);
        expectAccess(bus, 1u, kWrite, second, 0x0000BBB3u);
        expectAccess(bus, 2u, kWrite, hole, 0x0000CCC5u, false);
        expectBusClean(bus);
        std::uint32_t word = 0u;
        DUET_CHECK(bus.memory().read32(model, first, word));
        DUET_CHECK(word == 0x0000AAA0u);
        DUET_CHECK(bus.memory().read32(model, second, word));
        DUET_CHECK(word == 0x0000BBB3u);
    }

    // LDM(2) from IRQ mode across the same boundary: atomic as well.
    {
        RecordingBus bus(model);
        Cpu cpu(model);
        setArmState(cpu, kArmPc);
        setMode(cpu, ProcessorMode::Irq);
        bus.memory().setWramControl(3u);
        bus.memory().write32(model, first, 0xAAAAAAA2u);
        // LDMIA R3, {R0, R2, R5}^: reads first, second, then the hole.
        bus.memory().write32(
            model, kArmPc, armBlock(0xEu, false, true, true, false, true, 3u, 0x0025u));
        cpu.setReg(3u, first);
        cpu.setReg(0u, 0xDEAD0000u);
        cpu.setReg(2u, 0xDEAD0002u);
        cpu.setReg(5u, 0xDEAD0005u);
        const CpuSnapshot before = snapshot(cpu);

        DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
        expectUnchanged(cpu, before);
        DUET_CHECK(bus.dataAccessCount() == 3u);
        expectAccess(bus, 0u, kRead, first, 0xAAAAAAA2u);
        expectAccess(bus, 1u, kRead, second, 0u);  // Zeroed RAM, read succeeds.
        expectAccess(bus, 2u, kRead, hole, 0u, false);
        expectBusClean(bus);
    }

    // SWI vectors are outside the modelled memory on both CPUs, so the SWI
    // step succeeds and the vector fetch faults on the following step.
    for (const CpuModel vectorModel : {kArm7, kArm9}) {
        const std::uint32_t vector =
            vectorModel == CpuModel::Arm946eS ? 0xFFFF0008u : 0x00000008u;

        // ARM SWI from User mode.
        {
            RecordingBus bus(vectorModel);
            Cpu cpu(vectorModel);
            cpu.setCpsr(allFlags | kCpsrF | 0x10u);  // User, ARM, F set, I clear
            cpu.setPc(kArmPc);
            cpu.setReg(14u, 0x11111111u);
            bus.memory().write32(vectorModel, kArmPc, armSwi(0xEu, 0x00ABCDu));

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == vector);
            DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
            DUET_CHECK(!cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == (allFlags | kCpsrI | kCpsrF | 0x13u));
            DUET_CHECK(cpu.reg(14u) == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            DUET_CHECK(bus.fetchCount() == 1u);
            expectBusClean(bus);

            const CpuSnapshot afterSwi = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, afterSwi);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            DUET_CHECK(bus.fetchCount() == 2u);
            expectBusClean(bus);
        }

        // Thumb SWI from User mode: LR = pc + 2 (even), SPSR captures the
        // Thumb state bit, and the high vector still faults on fetch.
        {
            RecordingBus bus(vectorModel);
            Cpu cpu(vectorModel);
            cpu.setCpsr(kCpsrZ | kCpsrT | kCpsrF | 0x10u);
            cpu.setPc(kThumbPc);
            cpu.setReg(14u, 0x22222222u);
            bus.memory().write16(vectorModel, kThumbPc, thumbSwi(0x5Au));

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == vector);
            DUET_CHECK(cpu.mode() == ProcessorMode::Supervisor);
            DUET_CHECK(!cpu.isThumb());
            DUET_CHECK(cpu.cpsr() == (kCpsrZ | kCpsrI | kCpsrF | 0x13u));
            DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
            DUET_CHECK(cpu.spsr() == (kCpsrZ | kCpsrT | kCpsrF | 0x10u));
            DUET_CHECK(bus.dataAccessCount() == 0u);
            expectBusClean(bus);

            const CpuSnapshot afterSwi = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::DataFault);
            expectUnchanged(cpu, afterSwi);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            expectBusClean(bus);
        }
    }
}

}  // namespace

int main() {
    testArmSingleDataTransferImmediate();
    testArmSingleDataTransferMatrix();
    testArmShiftedOffsets();
    testArmPcBaseAndSource();
    testArmUnalignedWordLoadRotation();
    testArmHalfwordTransfers();
    testArmHalfwordMatrix();
    testArmLoadPc();
    testArmRejectedForms();
    testArmFaultsAtomic();
    testArmBlockTransferMatrix();
    testArmBlockTransferFormsAndRejections();
    testArmBlockTransferPc();
    testArmBlockTransferExceptionReturn();
    testArmBlockTransferUserBank();
    testThumbEncoderGoldens();
    testThumbPcRelativeLoad();
    testThumbRegisterOffsetWordByte();
    testThumbRegisterOffsetHalf();
    testThumbImmediateWordByte();
    testThumbImmediateHalf();
    testThumbSpRelative();
    testThumbUnalignedRejected();
    testThumbFaultsAtomic();
    testThumbNeighboringFormatsUnimplemented();
    testThumbPushPop();
    testThumbMultipleTransfer();
    testBlockTransferMultiWordFaults();
    testStoredInstructionExecutesFromRam();

    std::printf("duet_cpu_memory_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}





