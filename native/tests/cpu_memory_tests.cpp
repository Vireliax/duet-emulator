#include "duet/cpu/cpu.h"

#include <cstdio>

#include "cp15_encoding.h"
#include "recording_bus.h"
#include "spy_bus.h"
#include "test_support.h"

namespace {

using namespace duet::cpu;
using duet::test::DataAccess;
using duet::test::RecordingBus;
using duet::test::SpyAccess;
using duet::test::SpyBus;
using duet::test::mcrP15;
using duet::test::mrcP15;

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
// 3:0. Bit 22 = 1 selects the immediate form. s/h: 01 = halfword
// (LDRH/STRH), 10 = signed byte (LDRSB), 11 = signed halfword (LDRSH).
constexpr std::uint32_t armHalfImm(std::uint32_t cond, bool pre, bool add,
                                   bool writeBackBit, bool load, std::uint32_t rn,
                                   std::uint32_t rd, bool s, bool h, std::uint32_t imm8) {
    return (cond << 28) | (pre ? (1u << 24) : 0u) | (add ? (1u << 23) : 0u) |
           (1u << 22) | (writeBackBit ? (1u << 21) : 0u) |
           (load ? (1u << 20) : 0u) | ((rn & 0xFu) << 16) |
           ((rd & 0xFu) << 12) | (((imm8 >> 4) & 0xFu) << 8) | (1u << 7) |
           (s ? (1u << 6) : 0u) | (h ? (1u << 5) : 0u) | (1u << 4) |
           (imm8 & 0xFu);
}

// ARM halfword/signed transfer, register offset (bit 22 = 0, bits 11:8 = 0).
constexpr std::uint32_t armHalfReg(std::uint32_t cond, bool pre, bool add,
                                   bool writeBackBit, bool load, std::uint32_t rn,
                                   std::uint32_t rd, bool s, bool h, std::uint32_t rm) {
    return (cond << 28) | (pre ? (1u << 24) : 0u) | (add ? (1u << 23) : 0u) |
           (writeBackBit ? (1u << 21) : 0u) | (load ? (1u << 20) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) | (1u << 7) |
           (s ? (1u << 6) : 0u) | (h ? (1u << 5) : 0u) | (1u << 4) |
           (rm & 0xFu);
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

// ARM SWP/SWPB: bits 27:23 = 00010, B = byte, bits 11:4 = 00001001.
constexpr std::uint32_t armSwap(std::uint32_t cond, bool byte, std::uint32_t rd,
                                 std::uint32_t rm, std::uint32_t rn) {
    return (cond << 28) | 0x01000000u | (byte ? (1u << 22) : 0u) |
           ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) |
           0x90u | (rm & 0xFu);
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

// Abort-mode vector address for a model whose reset vector base is in effect
// (ARM7TDMI at 0x00000000, ARM946E-S at 0xFFFF0000 because reset sets c1.V).
std::uint32_t abortVector(CpuModel model, std::uint32_t offset) {
    return (model == kArm9 ? 0xFFFF0000u : 0x00000000u) + offset;
}

// Shared register state expected after a data abort: Abort mode, data abort
// vector, LR_abt = faulting instruction + 8, SPSR_abt = pre-abort CPSR, T
// cleared, I set, F preserved, and R0-R12 untouched. R13/R14 are the Abort
// mode bank, so the pre-abort banked copies are not compared here.
void expectDataAbort(const Cpu& cpu, const CpuSnapshot& before, CpuModel model) {
    DUET_CHECK(cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(cpu.pc() == abortVector(model, 0x10u));
    DUET_CHECK(!cpu.isThumb());
    DUET_CHECK(cpu.cpsr() == ((before.cpsr & ~(kCpsrModeMask | kCpsrT)) |
                              static_cast<std::uint32_t>(ProcessorMode::Abort) | kCpsrI));
    DUET_CHECK(cpu.reg(14u) == before.pc + 8u);
    DUET_CHECK(cpu.spsr() == before.cpsr);
    for (std::uint8_t i = 0u; i < 13u; ++i) {
        DUET_CHECK(cpu.reg(i) == before.regs[i]);
    }
}

// Counterpart for a failed instruction fetch: prefetch abort vector,
// LR_abt = faulting instruction + 4, SPSR_abt = pre-abort CPSR.
void expectPrefetchAbort(const Cpu& cpu, const CpuSnapshot& before, CpuModel model) {
    DUET_CHECK(cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(cpu.pc() == abortVector(model, 0x0Cu));
    DUET_CHECK(!cpu.isThumb());
    DUET_CHECK(cpu.cpsr() == ((before.cpsr & ~(kCpsrModeMask | kCpsrT)) |
                              static_cast<std::uint32_t>(ProcessorMode::Abort) | kCpsrI));
    DUET_CHECK(cpu.reg(14u) == before.pc + 4u);
    DUET_CHECK(cpu.spsr() == before.cpsr);
    for (std::uint8_t i = 0u; i < 13u; ++i) {
        DUET_CHECK(cpu.reg(i) == before.regs[i]);
    }
}

// Returns the CPU to an earlier logical state after an exception entry:
// mode and flags come back from the snapshot and execution resumes at the
// snapshot's PC. R0-R12 were already checked to match the snapshot.
void restoreState(Cpu& cpu, const CpuSnapshot& s) {
    cpu.setCpsr(s.cpsr);
    cpu.setPc(s.pc);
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
               0xE19100B0u);  // LDRH R0,[R1,R0]
    DUET_CHECK(armHalfImm(0xEu, true, false, true, true, 1u, 0u, false, true, 2u) ==
               0xE17100B2u);  // LDRH R0,[R1,#-2]!
    DUET_CHECK(armHalfImm(0xEu, true, true, false, true, 1u, 0u, false, true, 0xA5u) ==
               0xE1D10AB5u);  // LDRH R0,[R1,#0xA5]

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

        // LDRH R0, [R1, #-2]! (encoding 0xE17100B2): pre-indexed down with
        // writeback, access at the decremented address.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x0000BEEFu);
            bus.memory().write16(model, kData + 0x102u, 0xDEADu);
            bus.memory().write32(model, kArmPc, 0xE17100B2u);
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

// Regression for the HeartGold abort: in ARM halfword/signed transfers bit 22
// = 1 selects the split 8-bit immediate, so bits 3:0 are offset bits and
// must never be read as an offset register; bit 22 = 0 selects register
// offset. The old decoder had the polarity inverted.
void testArmHalfwordOffsetModeRegression() {
    for (const CpuModel model : {kArm7, kArm9}) {
        {
            // STRH r2,[r1] : 0xE1C120B0. With r0 = 0x00040000 the old decoder
            // added r0 and targeted r1 + 0x00040000 instead.
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, 0xE1C120B0u);
            bus.memory().write32(model, kData + 0x100u, 0x11223344u);
            cpu.setReg(0u, kData + 0x1000u);
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 0x0000C408u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(1u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            expectSingleAccess(bus, kWrite, 2u, kData + 0x100u, 0xC408u);
            std::uint32_t word = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, word));
            DUET_CHECK(word == 0x1122C408u);
        }
        {
            // LDRH r0,[r1] : 0xE1D100B0. r0 is both the destination and the
            // value the old decoder used as the offset register.
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, 0xE1D100B0u);
            bus.memory().write16(model, kData + 0x100u, 0x7FFFu);
            bus.memory().write16(model, kData + 0x1000u, 0xAAAAu);
            cpu.setReg(0u, kData + 0x1000u);
            cpu.setReg(1u, kData + 0x100u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0x00007FFFu);
            expectSingleAccess(bus, kRead, 2u, kData + 0x100u, 0x7FFFu);
        }
        {
            // LDRSB r0,[r1,#1] : 0xE1D100D1. A register-offset decode would
            // use r1 (the base itself) as the offset.
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, 0xE1D100D1u);
            bus.memory().write8(model, kData + 0x101u, 0x80u);
            bus.memory().write8(model, kData + 0x201u, 0x11u);
            cpu.setReg(1u, kData + 0x100u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xFFFFFF80u);
            expectSingleAccess(bus, kRead, 1u, kData + 0x101u, 0x80u);
        }
        {
            // LDRSH r0,[r1,#2] : 0xE1D100F2. r2 holds a valid-looking but
            // wrong offset; the low nibble (2) must stay immediate bits.
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, 0xE1D100F2u);
            bus.memory().write16(model, kData + 0x102u, 0x8001u);
            bus.memory().write16(model, kData + 0x108u, 0x1234u);
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 8u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xFFFF8001u);
            expectSingleAccess(bus, kRead, 2u, kData + 0x102u, 0x8001u);
        }
        {
            // LDRH r0,[r1,r2] : 0xE19100B2 (bit 22 = 0, Rm = r2). A decoder
            // that treated 0xB2 as an immediate would read elsewhere.
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, 0xE19100B2u);
            bus.memory().write16(model, kData + 0x102u, 0xBEEFu);
            bus.memory().write16(model, kData + 0x1B2u, 0x1111u);
            cpu.setReg(1u, kData + 0x100u);
            cpu.setReg(2u, 2u);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(0u) == 0xBEEFu);
            expectSingleAccess(bus, kRead, 2u, kData + 0x102u, 0xBEEFu);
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
        // Halfword/signed space: signed stores that do not exist, and
        // ARMv5TE LDRD/STRD encodings.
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
// ARM SWP and SWPB.
// ---------------------------------------------------------------------------

void testArmSwap() {
    constexpr std::uint32_t kUnmapped = 0x05000000u;  // unmapped here

    for (const CpuModel model : {kArm7, kArm9}) {
        // Word swap: aligned read first, then aligned write, Rd gets the old
        // word, flags are untouched and PC advances by one instruction.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x11223344u);
            bus.memory().write32(model, kArmPc, armSwap(0xEu, false, 2u, 1u, 0u));
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 0xCAFEBABEu);
            cpu.setReg(2u, 0xDEADBEEFu);
            setFlags(cpu, true, false, true, false);
            const std::uint32_t flags = cpu.cpsr();

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x11223344u);
            DUET_CHECK(cpu.reg(1u) == 0xCAFEBABEu);
            DUET_CHECK(cpu.reg(0u) == kData + 0x100u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == flags);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            if (bus.dataAccessCount() == 2u) {
                expectAccess(bus, 0u, kRead, kData + 0x100u, 0x11223344u);
                expectAccess(bus, 1u, kWrite, kData + 0x100u, 0xCAFEBABEu);
            }
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, memory));
            DUET_CHECK(memory == 0xCAFEBABEu);
            expectBusClean(bus);
        }

        // Unaligned word address: the word access uses the aligned address and
        // the loaded word is rotated right by the address offset before it is
        // placed in Rd; the stored value is not rotated.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0xAABBCCDDu);
            bus.memory().write32(model, kArmPc, armSwap(0xEu, false, 2u, 1u, 0u));
            cpu.setReg(0u, kData + 0x102u);
            cpu.setReg(1u, 0x01020304u);
            cpu.setReg(2u, 0xDEADBEEFu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == rotateRightLocal(0xAABBCCDDu, 16u));
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            if (bus.dataAccessCount() == 2u) {
                expectAccess(bus, 0u, kRead, kData + 0x100u, 0xAABBCCDDu);
                expectAccess(bus, 1u, kWrite, kData + 0x100u, 0x01020304u);
            }
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, memory));
            DUET_CHECK(memory == 0x01020304u);
            expectBusClean(bus);
        }

        // SWPB touches only the addressed byte. The loaded byte is
        // zero-extended even when the source register holds a negative value.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x11223344u);
            bus.memory().write32(model, kArmPc, armSwap(0xEu, true, 2u, 1u, 0u));
            cpu.setReg(0u, kData + 0x101u);
            cpu.setReg(1u, 0xFFFFFFABu);
            cpu.setReg(2u, 0xDEADBEEFu);
            setFlags(cpu, false, true, false, true);
            const std::uint32_t flags = cpu.cpsr();

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0x33u);
            DUET_CHECK(cpu.reg(1u) == 0xFFFFFFABu);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.cpsr() == flags);
            DUET_CHECK(bus.dataAccessCount() == 2u);
            if (bus.dataAccessCount() == 2u) {
                const DataAccess& read = bus.dataAccesses()[0];
                DUET_CHECK(read.kind == kRead);
                DUET_CHECK(read.width == 1u);
                DUET_CHECK(read.address == kData + 0x101u);
                DUET_CHECK(read.value == 0x33u);
                DUET_CHECK(read.ok);
                const DataAccess& write = bus.dataAccesses()[1];
                DUET_CHECK(write.kind == kWrite);
                DUET_CHECK(write.width == 1u);
                DUET_CHECK(write.address == kData + 0x101u);
                DUET_CHECK(write.value == 0xABu);
                DUET_CHECK(write.ok);
            }
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, memory));
            DUET_CHECK(memory == 0x1122AB44u);
            expectBusClean(bus);
        }

        // A failed condition executes nothing: no data access and only PC
        // advances.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0x11223344u);
            bus.memory().write32(model, kArmPc, armSwap(0x0u, false, 2u, 1u, 0u));
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 0xCAFEBABEu);
            cpu.setReg(2u, 0xDEADBEEFu);
            setFlags(cpu, false, false, false, false);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.reg(2u) == 0xDEADBEEFu);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, memory));
            DUET_CHECK(memory == 0x11223344u);
            expectBusClean(bus);
        }

        // User mode may execute SWP (it is not privileged) and stays in User
        // mode after the instruction.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            cpu.setCpsr((cpu.cpsr() & ~kCpsrModeMask) |
                        static_cast<std::uint32_t>(ProcessorMode::User));
            bus.memory().write32(model, kData + 0x100u, 0xA1B2C3D4u);
            bus.memory().write32(model, kArmPc, armSwap(0xEu, false, 2u, 1u, 0u));
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 0x01020304u);
            cpu.setReg(2u, 0u);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.mode() == ProcessorMode::User);
            DUET_CHECK(cpu.reg(2u) == 0xA1B2C3D4u);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, memory));
            DUET_CHECK(memory == 0x01020304u);
            expectBusClean(bus);
        }

        // Read fault: the swap performs no write and enters the data abort;
        // Rd keeps its old value because the read never completed.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kArmPc, armSwap(0xEu, false, 2u, 1u, 0u));
            cpu.setReg(0u, kUnmapped);
            cpu.setReg(1u, 0xCAFEBABEu);
            cpu.setReg(2u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
            DUET_CHECK(bus.dataAccessCount() == 1u);
            if (bus.dataAccessCount() == 1u) {
                expectFailedAccess(bus, kRead, 4u, kUnmapped, 0u);
            }
            expectBusClean(bus);
        }

        // Write fault: the read completed, the write failed, and the CPU
        // enters the data abort with Rd still unchanged.
        {
            SpyBus bus;
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            bus.memory().write32(model, kData + 0x100u, 0xA1B2C3D4u);
            bus.memory().write32(model, kArmPc, armSwap(0xEu, false, 2u, 1u, 0u));
            bus.failWriteAt(kData + 0x100u);
            bus.clear();
            cpu.setReg(0u, kData + 0x100u);
            cpu.setReg(1u, 0xCAFEBABEu);
            cpu.setReg(2u, 0xDEADBEEFu);
            const CpuSnapshot before = snapshot(cpu);

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
            DUET_CHECK(bus.dataCount() == 2u);
            std::vector<SpyAccess> data;
            for (const SpyAccess& access : bus.accesses()) {
                if (!SpyBus::isFetch(access.kind)) {
                    data.push_back(access);
                }
            }
            if (data.size() == 2u) {
                DUET_CHECK(data[0].kind == SpyAccess::Kind::Read32);
                DUET_CHECK(data[0].address == kData + 0x100u);
                DUET_CHECK(data[0].value == 0xA1B2C3D4u);
                DUET_CHECK(data[0].ok);
                DUET_CHECK(data[1].kind == SpyAccess::Kind::Write32);
                DUET_CHECK(data[1].address == kData + 0x100u);
                DUET_CHECK(data[1].value == 0xCAFEBABEu);
                DUET_CHECK(!data[1].ok);
            }
            std::uint32_t memory = 0u;
            DUET_CHECK(bus.memory().read32(model, kData + 0x100u, memory));
            DUET_CHECK(memory == 0xA1B2C3D4u);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
            expectFailedAccess(bus, kRead, 2u, kUnmapped, 0u);
        }

        // Fetch fault: no instruction fetch is possible, so no data access
        // happens and the CPU takes a Prefetch Abort (LR_abt = address + 4).
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kUnmapped);
            const CpuSnapshot before = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectPrefetchAbort(cpu, before, model);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            DUET_CHECK(bus.fetchCount() == 1u);
        }

        // Thumb fetch fault: the halfword fetch fails, so no data access
        // happens and the CPU takes a Prefetch Abort with the same LR offset.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            cpu.setCpsr(cpu.cpsr() | kCpsrT);
            cpu.setPc(kUnmapped);
            DUET_CHECK(cpu.isThumb());
            const CpuSnapshot before = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectPrefetchAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, kArm9);
        expectFailedAccess(bus, kRead, 4u, 0x03000000u, 0u);

        // Return to the faulting instruction and retry once the WRAM window
        // is mapped again.
        restoreState(cpu, before);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, kArm9);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectPrefetchAbort(cpu, before, model);
        DUET_CHECK(bus.dataAccessCount() == 0u);
        DUET_CHECK(bus.fetchCount() == 1u);
    }
}

// ---------------------------------------------------------------------------
// Thumb encodings next to formats 6-11 that stay unimplemented.
// ---------------------------------------------------------------------------

void testThumbNeighboringFormatsUndefined() {
    // Encodings adjacent to the implemented Thumb formats that the
    // architecture leaves UNDEFINED take the Undefined Instruction trap on
    // both CPU models: Undefined mode, LR_und = instruction + 2, SPSR_und
    // captures the Thumb CPSR, T is cleared, I is set, and no data access
    // happens. The generic banked registers keep their values.
    static const std::uint16_t undefinedCases[] = {
        0xB100u,  // unallocated space between format 13 and format 14
        0xB600u,  // PUSH/POP space, unused form
        0xB900u,  // unallocated space above the POP half of format 14
        0xBE00u,  // PUSH/POP space, unused form (POP side)
        0xDE00u,  // permanently undefined
    };

    for (const CpuModel model : {kArm7, kArm9}) {
        for (const std::uint16_t instruction : undefinedCases) {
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

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            DUET_CHECK(!bus.misalignedDataCall());
            DUET_CHECK(!bus.cpuMismatch());
            DUET_CHECK(cpu.mode() == ProcessorMode::Undefined);
            DUET_CHECK(cpu.pc() == (model == kArm9 ? 0xFFFF0004u : 0x00000004u));
            DUET_CHECK(!cpu.isThumb());
            DUET_CHECK(cpu.reg(14u) == kThumbPc + 2u);
            DUET_CHECK(cpu.spsr() == before.cpsr);
            DUET_CHECK(cpu.cpsr() ==
                       ((before.cpsr & ~(kCpsrModeMask | kCpsrT)) |
                        static_cast<std::uint32_t>(ProcessorMode::Undefined) | kCpsrI));
            for (std::uint8_t i = 0u; i < 13u; ++i) {
                DUET_CHECK(cpu.reg(i) == before.regs[i]);
            }

            // The pre-trap banked SP/LR survive in the user bank.
            cpu.setCpsr(before.cpsr);
            DUET_CHECK(cpu.reg(13u) == kData + 0x200u);
            DUET_CHECK(cpu.reg(14u) == kData + 0x300u);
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

        // Write-back on LDM(2)/STM(2): the ARM ARM marks W == 1
        // UNPREDICTABLE, but ARM7TDMI performs the write-back on the
        // current-mode base register. HeartGold's ARM7 IRQ handler starts
        // with STMIB r0!, {r2-r14}^, so Duet accepts this form.
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::System);
            cpu.setReg(8u, 0x88880000u);   // User R8
            cpu.setReg(9u, 0x99990000u);   // User R9
            cpu.setReg(13u, 0x13130000u);  // User SP
            cpu.setReg(14u, 0x14140000u);  // User LR
            setMode(cpu, ProcessorMode::Fiq);
            cpu.setReg(0u, 0xF0F00000u);   // Shared R0
            cpu.setReg(8u, 0xF8F80000u);   // FIQ R8
            cpu.setReg(9u, base);          // FIQ R9 as the base register
            cpu.setReg(13u, 0xF13F1300u);  // FIQ SP
            cpu.setReg(14u, 0xF14F1400u);  // FIQ LR
            // STMIB R9!, {R0, R8, R13, R14}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, true, true, true, true, false, 9u, 0x6101u));

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.reg(9u) == base + 16u);  // FIQ base written back
            DUET_CHECK(cpu.reg(0u) == 0xF0F00000u);
            DUET_CHECK(cpu.reg(8u) == 0xF8F80000u);
            DUET_CHECK(cpu.reg(13u) == 0xF13F1300u);
            DUET_CHECK(cpu.reg(14u) == 0xF14F1400u);
            DUET_CHECK(bus.dataAccessCount() == 4u);
            expectAccess(bus, 0u, kWrite, base + 4u, 0xF0F00000u);
            expectAccess(bus, 1u, kWrite, base + 8u, 0x88880000u);
            expectAccess(bus, 2u, kWrite, base + 12u, 0x13130000u);
            expectAccess(bus, 3u, kWrite, base + 16u, 0x14140000u);
            expectBusClean(bus);
            setMode(cpu, ProcessorMode::System);
            DUET_CHECK(cpu.reg(9u) == 0x99990000u);  // User R9 not written back
        }
        {
            RecordingBus bus(model);
            Cpu cpu(model);
            setArmState(cpu, kArmPc);
            setMode(cpu, ProcessorMode::System);
            cpu.setReg(8u, 0x11111111u);  // User R8
            cpu.setReg(9u, 0x22222222u);  // User R9
            setMode(cpu, ProcessorMode::Fiq);
            cpu.setReg(8u, 0xF8F80000u);  // FIQ R8
            cpu.setReg(9u, base);         // FIQ R9 as the base register
            bus.memory().write32(model, base + 4u, 0x0A0A0A0Au);
            bus.memory().write32(model, base + 8u, 0x08080808u);
            // LDMIB R9!, {R0, R8}^
            bus.memory().write32(
                model, kArmPc, armBlock(0xEu, true, true, true, true, true, 9u, 0x0101u));

            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            DUET_CHECK(cpu.pc() == kArmPc + 4u);
            DUET_CHECK(cpu.reg(9u) == base + 8u);     // FIQ base written back
            DUET_CHECK(cpu.reg(0u) == 0x0A0A0A0Au);
            DUET_CHECK(cpu.reg(8u) == 0xF8F80000u);   // FIQ bank untouched
            DUET_CHECK(bus.dataAccessCount() == 2u);
            expectAccess(bus, 0u, kRead, base + 4u, 0x0A0A0A0Au);
            expectAccess(bus, 1u, kRead, base + 8u, 0x08080808u);
            expectBusClean(bus);
            setMode(cpu, ProcessorMode::System);
            DUET_CHECK(cpu.reg(8u) == 0x08080808u);   // User R8 loaded
            DUET_CHECK(cpu.reg(9u) == 0x22222222u);   // User R9 not written back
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

        DUET_CHECK(cpu.step(bus) == StepResult::Ok);
        expectDataAbort(cpu, before, model);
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

            // The vector itself is outside modelled memory on ARM7TDMI,
            // and on ARM946E-S the high vector is unmapped unless a BIOS
            // image was loaded. The fetch fails, so the next step takes a
            // Prefetch Abort whose LR points just past the vector.
            const CpuSnapshot afterSwi = snapshot(cpu);
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectPrefetchAbort(cpu, afterSwi, vectorModel);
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
            DUET_CHECK(cpu.step(bus) == StepResult::Ok);
            expectPrefetchAbort(cpu, afterSwi, vectorModel);
            DUET_CHECK(bus.dataAccessCount() == 0u);
            expectBusClean(bus);
        }
    }
}

// ---------------------------------------------------------------------------
// ARM946E-S system control: TCM, caches, BIOS and exceptions through the
// real memory path.
//
// SystemHarness pairs an ARM946E-S Cpu with a SpyBus wrapping a MemoryBus.
// CP15 instructions run through the real decoder: the harness places the
// instruction in a driver arena in main RAM (0x02004000-0x0207FFFF), loads
// R12 with the operand and steps that one instruction. The harness owns R12
// while driving CP15, and XP15 operations must not be issued while an
// unmasked interrupt line is pending. Driver fetches are removed from the
// observed log; tests keep their own code and data outside the arena.
// ---------------------------------------------------------------------------

constexpr std::uint32_t kCp = 12u;  // Driver operand/result register (R12).

constexpr std::uint32_t kDriverBase = 0x02004000u;
constexpr std::uint32_t kDriverEnd = 0x02080000u;

// Control register (c1) bits used by the tests.
constexpr std::uint32_t kC1M = 1u << 0;    // Protection unit enable.
constexpr std::uint32_t kC1C = 1u << 2;    // Data cache enable.
constexpr std::uint32_t kC1I = 1u << 12;   // Instruction cache enable.
constexpr std::uint32_t kC1V = 1u << 13;   // High vectors.
constexpr std::uint32_t kC1RR = 1u << 14;  // Round-robin replacement.
constexpr std::uint32_t kC1DtcmEn = 1u << 16;
constexpr std::uint32_t kC1DtcmLoad = 1u << 17;
constexpr std::uint32_t kC1ItcmEn = 1u << 18;
constexpr std::uint32_t kC1ItcmLoad = 1u << 19;

// TCM region encodings (c9): the area size is 512 << n bytes.
constexpr std::uint32_t tcmRegion(std::uint32_t n, std::uint32_t base = 0u) {
    return (base & 0xFFFFF000u) | ((n & 0x1Fu) << 1u);
}
constexpr std::uint32_t kTcm4K = 3u;
constexpr std::uint32_t kTcm8K = 4u;
constexpr std::uint32_t kTcm16K = 5u;
constexpr std::uint32_t kTcm32K = 6u;
constexpr std::uint32_t kTcm64K = 7u;
constexpr std::uint32_t kTcm32M = 16u;
constexpr std::uint32_t kTcm4G = 23u;

// ARM encoders used by the tests below.
constexpr std::uint32_t armMovImm(std::uint32_t rd, std::uint32_t imm8,
                                  std::uint32_t cond = 0xEu) {
    return (cond << 28) | 0x03A00000u | ((rd & 0xFu) << 12) | (imm8 & 0xFFu);
}

constexpr std::uint32_t armMovReg(std::uint32_t rd, std::uint32_t rm,
                                  std::uint32_t cond = 0xEu) {
    return (cond << 28) | 0x01A00000u | ((rd & 0xFu) << 12) | (rm & 0xFu);
}

constexpr std::uint32_t armAddImm(std::uint32_t rd, std::uint32_t rn, std::uint32_t imm8,
                                  std::uint32_t cond = 0xEu) {
    return (cond << 28) | 0x02800000u | ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) |
           (imm8 & 0xFFu);
}

constexpr std::uint32_t armBranch(std::uint32_t cond, bool link, std::uint32_t imm24) {
    return (cond << 28) | (5u << 25) | (link ? (1u << 24) : 0u) | (imm24 & 0xFFFFFFu);
}

constexpr std::uint32_t armBx(std::uint32_t cond, std::uint32_t rm) {
    return (cond << 28) | 0x012FFF10u | (rm & 0xFu);
}

constexpr std::uint32_t armMsrReg(std::uint32_t cond, bool useSpsr, std::uint32_t fieldMask,
                                  std::uint32_t rm) {
    return (cond << 28) | 0x0120F000u | (useSpsr ? (1u << 22) : 0u) |
           ((fieldMask & 0xFu) << 16) | (rm & 0xFu);
}

// Main-RAM scratch used by tests that execute small data-transfer probes
// instead of the CP15 driver. Every probe kind owns its own 32-byte cache
// line so that, with the instruction cache enabled, installing one probe
// can never leave a stale probe instruction cached in another line.
constexpr std::uint32_t kTcmCode = 0x02000300u;
constexpr std::uint32_t kProbeLoadWord = kTcmCode + 0x00u;
constexpr std::uint32_t kProbeStoreWord = kTcmCode + 0x20u;
constexpr std::uint32_t kProbeLoadByte = kTcmCode + 0x40u;
constexpr std::uint32_t kProbeStoreByte = kTcmCode + 0x60u;
constexpr std::uint32_t kProbeLoadHalf = kTcmCode + 0x80u;
constexpr std::uint32_t kProbeStoreHalf = kTcmCode + 0xA0u;
// Free scratch line for tests that put their own instruction into main RAM
// and execute it (undef/SWI probes and similar).
constexpr std::uint32_t kProbeScratch = kTcmCode + 0xC0u;

struct SystemHarness {
    Cpu cpu;
    SpyBus bus;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> driverSlots;
    std::uint32_t driverNext = kDriverBase;
    std::array<std::uint8_t, 0x1000> bios9{};
    std::array<std::uint8_t, 0x4000> bios7{};

    // Invalidate I-cache line by MVA (c7, c5, 1), placed in slot 0 of the
    // driver arena.
    static constexpr std::uint32_t kDriverInvalidate = duet::test::mcrP15(kCp, 7u, 5u, 1u);

    explicit SystemHarness(CpuModel model = kArm9) : cpu(model) {
        // Slot 0 holds the instruction-cache line invalidate that the
        // harness runs through the real CPU before first executing any
        // other driver instruction. That way a freshly written driver word
        // can never be hidden by an older cached copy of its line.
        DUET_CHECK(memory().write32(kArm9, kDriverBase, kDriverInvalidate));
        driverSlots.push_back({kDriverInvalidate, kDriverBase});
        driverNext = kDriverBase + 4u;

        // The single data-transfer probes (LDR/STR word/byte/halfword with
        // R1 as base, R0/R2 as data). They are stored instructions executed
        // with stepArm() below, fetched through the real instruction path.
        DUET_CHECK(memory().write32(kArm9, kProbeLoadWord,
                                    armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u)));
        DUET_CHECK(memory().write32(kArm9, kProbeStoreWord,
                                    armSdtImm(0xEu, true, true, false, false, false, 1u, 2u, 0u)));
        DUET_CHECK(memory().write32(kArm9, kProbeLoadByte,
                                    armSdtImm(0xEu, true, true, true, false, true, 1u, 0u, 0u)));
        DUET_CHECK(memory().write32(
            kArm9, kProbeStoreByte,
            armSdtImm(0xEu, true, true, true, false, false, 1u, 2u, 0u)));
        DUET_CHECK(memory().write32(
            kArm9, kProbeLoadHalf,
            armHalfImm(0xEu, true, true, false, true, 1u, 0u, false, true, 0u)));
        DUET_CHECK(memory().write32(
            kArm9, kProbeStoreHalf,
            armHalfImm(0xEu, true, true, false, false, 1u, 2u, false, true, 0u)));
    }

    duet::memory::MemoryBus& memory() noexcept { return bus.memory(); }
    const duet::memory::MemoryBus& memory() const noexcept { return bus.memory(); }

    // Host view of main RAM. These calls go straight to the MemoryBus, so
    // they bypass ARM9 TCMs, caches and the spy log.
    void poke32(std::uint32_t address, std::uint32_t value) {
        DUET_CHECK(memory().write32(kArm9, address, value));
    }
    void poke16(std::uint32_t address, std::uint16_t value) {
        DUET_CHECK(memory().write16(kArm9, address, value));
    }
    void poke8(std::uint32_t address, std::uint8_t value) {
        DUET_CHECK(memory().write8(kArm9, address, value));
    }
    std::uint32_t peek32(std::uint32_t address) const {
        std::uint32_t value = 0u;
        DUET_CHECK(memory().read32(kArm9, address, value));
        return value;
    }
    std::uint16_t peek16(std::uint32_t address) const {
        std::uint16_t value = 0u;
        DUET_CHECK(memory().read16(kArm9, address, value));
        return value;
    }
    std::uint8_t peek8(std::uint32_t address) const {
        std::uint8_t value = 0u;
        DUET_CHECK(memory().read8(kArm9, address, value));
        return value;
    }
    // Non-asserting host reads for addresses expected to be unmapped.
    bool tryPeek32(std::uint32_t address, std::uint32_t& value) const {
        return memory().read32(kArm9, address, value);
    }
    bool tryPeek8(std::uint32_t address, std::uint8_t& value) const {
        return memory().read8(kArm9, address, value);
    }

    // ARM7's view of the same MemoryBus. ARM7 has no TCMs or caches, so
    // these show what actually reached main RAM.
    std::uint32_t arm7Read32(std::uint32_t address) const {
        std::uint32_t value = 0u;
        DUET_CHECK(memory().read32(kArm7, address, value));
        return value;
    }
    std::uint16_t arm7Read16(std::uint32_t address) const {
        std::uint16_t value = 0u;
        DUET_CHECK(memory().read16(kArm7, address, value));
        return value;
    }
    std::uint8_t arm7Read8(std::uint32_t address) const {
        std::uint8_t value = 0u;
        DUET_CHECK(memory().read8(kArm7, address, value));
        return value;
    }
    void arm7Write32(std::uint32_t address, std::uint32_t value) {
        DUET_CHECK(memory().write32(kArm7, address, value));
    }
    void arm7Write8(std::uint32_t address, std::uint8_t value) {
        DUET_CHECK(memory().write8(kArm7, address, value));
    }

    // Synthetic BIOS images (host-supplied; nothing is bundled).
    void bios9Word(std::uint32_t offset, std::uint32_t value) {
        for (std::uint32_t i = 0u; i < 4u; ++i) {
            bios9[(offset + i) & 0xFFFu] = static_cast<std::uint8_t>(value >> (8u * i));
        }
    }
    void bios7Word(std::uint32_t offset, std::uint32_t value) {
        for (std::uint32_t i = 0u; i < 4u; ++i) {
            bios7[(offset + i) & 0x3FFFu] = static_cast<std::uint8_t>(value >> (8u * i));
        }
    }
    bool loadBios9() { return memory().loadArm9Bios(bios9.data(), bios9.size()); }
    bool loadBios7() { return memory().loadArm7Bios(bios7.data(), bios7.size()); }

    // Steps the instruction at an address in ARM or Thumb state.
    StepResult stepArm(std::uint32_t address) {
        cpu.setCpsr(cpu.cpsr() & ~kCpsrT);
        cpu.setPc(address);
        return cpu.step(bus);
    }
    StepResult stepThumb(std::uint32_t address) {
        cpu.setCpsr(cpu.cpsr() | kCpsrT);
        cpu.setPc(address);
        return cpu.step(bus);
    }

    // Executes one driver instruction with R12 as its operand and returns
    // the step result. A distinct instruction word is written once; the
    // first execution of a fresh word invalidates its driver line first.
    StepResult cp(std::uint32_t instruction, std::uint32_t operand = 0u) {
        std::uint32_t address = 0u;
        bool found = false;
        for (const auto& slot : driverSlots) {
            if (slot.first == instruction) {
                address = slot.second;
                found = true;
                break;
            }
        }
        bool fresh = false;
        if (!found) {
            address = driverNext;
            driverNext += 4u;
            DUET_CHECK(driverNext <= kDriverEnd);
            DUET_CHECK(memory().write32(kArm9, address, instruction));
            driverSlots.push_back({instruction, address});
            fresh = true;
        }
        cpu.setCpsr(cpu.cpsr() & ~kCpsrT);
        if (fresh) {
            cpu.setReg(kCp, address & ~31u);
            DUET_CHECK(stepArm(kDriverBase) == StepResult::Ok);
        }
        cpu.setReg(kCp, operand);
        return stepArm(address);
    }

    bool mcr(std::uint32_t crn, std::uint32_t crm, std::uint32_t opcode2, std::uint32_t value) {
        return cp(duet::test::mcrP15(kCp, crn, crm, opcode2), value) == StepResult::Ok;
    }
    bool mrc(std::uint32_t crn, std::uint32_t crm, std::uint32_t opcode2, std::uint32_t& value) {
        const StepResult result = cp(duet::test::mrcP15(kCp, crn, crm, opcode2), 0u);
        value = cpu.reg(kCp);
        return result == StepResult::Ok;
    }
    std::uint32_t readCp15(std::uint32_t crn, std::uint32_t crm, std::uint32_t opcode2) {
        std::uint32_t value = 0u;
        DUET_CHECK(mrc(crn, crm, opcode2, value));
        return value;
    }

    // c6 region 0: the whole 4 GiB address space (n = 31), enabled.
    void fullRegion0() { DUET_CHECK(mcr(6u, 0u, 0u, (31u << 1) | 1u)); }

    void setC2(std::uint32_t dataBits, std::uint32_t instructionBits) {
        DUET_CHECK(mcr(2u, 0u, 0u, dataBits));
        DUET_CHECK(mcr(2u, 0u, 1u, instructionBits));
    }
    void setC3(std::uint32_t bufferableBits) { DUET_CHECK(mcr(3u, 0u, 0u, bufferableBits)); }
    void setC1(std::uint32_t value) { DUET_CHECK(mcr(1u, 0u, 0u, value)); }
    std::uint32_t readC1() { return readCp15(1u, 0u, 0u); }
    void addC1(std::uint32_t bits) { setC1(readC1() | bits); }
    void removeC1(std::uint32_t bits) { setC1(readC1() & ~bits); }

    // Programs region 0 as the full 4 GiB region, the c2 cacheable and c3
    // bufferable bitmaps, and c1 = M | RR | V | C/I | c1Extra. The C and I
    // enable bits are added when the matching c2 bitmap is non-zero.
    void enableCaches(std::uint32_t dataBits, std::uint32_t instructionBits,
                      std::uint32_t bufferableBits, std::uint32_t c1Extra = 0u) {
        fullRegion0();
        setC2(dataBits, instructionBits);
        setC3(bufferableBits);
        std::uint32_t c1 = kC1M | kC1RR | kC1V | c1Extra;
        if (dataBits != 0u) {
            c1 |= kC1C;
        }
        if (instructionBits != 0u) {
            c1 |= kC1I;
        }
        setC1(c1);
    }

    void setDtcm(std::uint32_t n, std::uint32_t base) {
        DUET_CHECK(mcr(9u, 1u, 0u, tcmRegion(n, base)));
    }
    void setItcm(std::uint32_t n) { DUET_CHECK(mcr(9u, 1u, 1u, tcmRegion(n, 0u))); }

    bool isDriverFetch(const SpyAccess& access) const {
        return SpyBus::isFetch(access.kind) && access.address >= kDriverBase &&
               access.address < kDriverEnd;
    }

    // Bus accesses in order, without the harness's own driver fetches.
    std::vector<SpyAccess> observed() const {
        std::vector<SpyAccess> result;
        for (const SpyAccess& access : bus.accesses()) {
            if (!isDriverFetch(access)) {
                result.push_back(access);
            }
        }
        return result;
    }

    bool observedEmpty() const {
        for (const SpyAccess& access : bus.accesses()) {
            if (!isDriverFetch(access)) {
                return false;
            }
        }
        return true;
    }

    // Number of observed fetch/data transfers at an exact address.
    std::size_t observedCallsAt(std::uint32_t address) const {
        std::size_t count = 0u;
        for (const SpyAccess& access : bus.accesses()) {
            if (!isDriverFetch(access) && access.address == address) {
                ++count;
            }
        }
        return count;
    }
    std::size_t observedWrites() const {
        std::size_t count = 0u;
        for (const SpyAccess& access : bus.accesses()) {
            if (!isDriverFetch(access) && SpyBus::isWrite(access.kind)) {
                ++count;
            }
        }
        return count;
    }
    std::size_t observedFetches() const {
        std::size_t count = 0u;
        for (const SpyAccess& access : bus.accesses()) {
            if (!isDriverFetch(access) && SpyBus::isFetch(access.kind)) {
                ++count;
            }
        }
        return count;
    }
};

// ---------------------------------------------------------------------------
// CP15 timing and side effects through the real memory path (A-8, A-28, A-31).
// ---------------------------------------------------------------------------

void testCp15TimingAndRefusals() {
    // Driver sanity: reset CP15 state is read through real fetched MRCs.
    {
        SystemHarness h;
        DUET_CHECK(h.readCp15(0u, 0u, 0u) == 0x41059461u);
        DUET_CHECK(h.readCp15(1u, 0u, 0u) == 0x00002078u);
        DUET_CHECK(h.readCp15(9u, 1u, 0u) == 0x0000000Au);
        DUET_CHECK(h.readCp15(9u, 1u, 1u) == 0x0000000Cu);
    }

    // A-31: an MCR that enables the caches affects the next instruction, not
    // the fetch of the MCR itself. The enabling MCR is fetched uncached; the
    // following fetch fills one 32-byte I-cache line (8 words, all inside the
    // line); the next fetch in the same line hits the cache.
    {
        SystemHarness h;
        h.fullRegion0();
        h.setC2(0x01u, 0x01u);
        h.setC3(0x00u);
        h.setC1(kC1M | kC1V | kC1RR);  // Region and bitmaps ready, caches off.

        constexpr std::uint32_t kICode = 0x02000200u;  // I-cache set 16, line 0.
        h.poke32(kICode + 0u, mcrP15(kCp, 1u, 0u, 0u));
        h.poke32(kICode + 4u, armMovImm(0u, 1u));
        h.poke32(kICode + 8u, armMovImm(0u, 2u));
        h.cpu.setReg(kCp, kC1M | kC1C | kC1I | kC1V | kC1RR);

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == kICode + 4u);
        std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 1u);
        if (log.size() == 1u) {
            DUET_CHECK(log[0].kind == SpyAccess::Kind::Fetch32);
            DUET_CHECK(log[0].address == kICode);
            DUET_CHECK(log[0].ok);
        }
        DUET_CHECK((h.readC1() & (kC1C | kC1I)) == (kC1C | kC1I));

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 4u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        log = h.observed();
        DUET_CHECK(log.size() == 8u);
        if (log.size() == 8u) {
            for (std::uint32_t word = 0u; word < 8u; ++word) {
                DUET_CHECK(log[word].kind == SpyAccess::Kind::Fetch32);
                DUET_CHECK(log[word].address == kICode + word * 4u);
                DUET_CHECK(log[word].value == h.peek32(kICode + word * 4u));
                DUET_CHECK(log[word].ok);
            }
        }

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 8u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedEmpty());
    }

    // A-31: clearing c1.I takes effect for the very next fetch: the MCR that
    // disables the cache is itself served from the cached line, and the
    // instruction after it is fetched uncached.
    {
        SystemHarness h;
        h.enableCaches(0x00u, 0x01u, 0x00u);  // I-cache only.

        constexpr std::uint32_t kICode = 0x02000200u;
        h.poke32(kICode + 0x00u, armMovImm(0u, 1u));
        h.poke32(kICode + 0x04u, armMovImm(0u, 2u));
        h.poke32(kICode + 0x08u, armMovImm(0u, 3u));
        h.poke32(kICode + 0x0Cu, armMovImm(0u, 4u));
        h.poke32(kICode + 0x10u, mcrP15(kCp, 1u, 0u, 0u));
        h.poke32(kICode + 0x14u, armMovImm(1u, 7u));
        h.poke32(kICode + 0x18u, armMovImm(1u, 8u));

        DUET_CHECK(h.stepArm(kICode + 0x00u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kICode + 0x04u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kICode + 0x08u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kICode + 0x0Cu) == StepResult::Ok);
        h.cpu.setReg(kCp, kC1M | kC1V | kC1RR);  // C and I clear.
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 0x10u) == StepResult::Ok);
        DUET_CHECK(h.observedEmpty());  // The disabling MCR was a cache hit.
        DUET_CHECK((h.readC1() & (kC1C | kC1I)) == 0u);

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 0x14u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 7u);
        std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 1u);
        if (log.size() == 1u) {
            DUET_CHECK(log[0].kind == SpyAccess::Kind::Fetch32);
            DUET_CHECK(log[0].address == kICode + 0x14u);
        }
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 0x18u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 8u);
        DUET_CHECK(h.observed().size() == 1u);
    }

    // A-31: a c9 write followed by the c1 enable takes effect immediately;
    // the very next store and load already use the new DTCM base.
    {
        SystemHarness h;
        h.arm7Write32(0x027C0000u, 0x55555555u);
        h.setDtcm(kTcm16K, 0x027C0000u);

        constexpr std::uint32_t kCode = 0x02000400u;
        h.poke32(kCode + 0u, mcrP15(kCp, 1u, 0u, 0u));       // MCR c1, R12
        h.poke32(kCode + 4u, armSdtImm(0xEu, true, true, false, false, false, 1u, 2u, 0u));
        h.poke32(kCode + 8u, armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
        h.cpu.setReg(kCp, kC1M | kC1V | kC1RR | kC1DtcmEn);
        h.cpu.setReg(1u, 0x027C0000u);
        h.cpu.setReg(2u, 0xCAFEBABEu);
        h.cpu.setReg(0u, 0u);

        h.bus.clear();
        DUET_CHECK(h.stepArm(kCode + 0u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kCode + 4u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kCode + 8u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 0xCAFEBABEu);
        const std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 3u);
        for (const SpyAccess& access : log) {
            DUET_CHECK(SpyBus::isFetch(access.kind));
            DUET_CHECK(access.address >= kCode && access.address < kCode + 12u);
        }
        DUET_CHECK(h.arm7Read32(0x027C0000u) == 0x55555555u);
    }

    // A-31: invalidating the line that holds the next instruction makes the
    // next fetch see code written behind the cache's back.
    {
        SystemHarness h;
        h.enableCaches(0x00u, 0x01u, 0x00u);  // I-cache only.

        constexpr std::uint32_t kICode = 0x02000200u;
        h.poke32(kICode + 0x00u, armMovImm(0u, 1u));
        h.poke32(kICode + 0x04u, armMovImm(0u, 2u));
        h.poke32(kICode + 0x08u, armMovImm(0u, 3u));
        h.poke32(kICode + 0x0Cu, armMovImm(0u, 4u));
        h.poke32(kICode + 0x10u, mcrP15(kCp, 7u, 5u, 1u));  // Invalidate line at R12.
        h.poke32(kICode + 0x14u, armMovImm(1u, 5u));
        h.poke32(kICode + 0x18u, armMovImm(1u, 6u));
        h.poke32(kICode + 0x1Cu, armMovImm(1u, 7u));

        DUET_CHECK(h.stepArm(kICode + 0x00u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kICode + 0x04u) == StepResult::Ok);
        h.cpu.setReg(kCp, kICode);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 0x10u) == StepResult::Ok);
        DUET_CHECK(h.observedEmpty());  // The MCR fetch hit the cached line.
        h.poke32(kICode + 0x14u, armMovImm(1u, 9u));  // New instruction.

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICode + 0x14u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 9u);  // The new instruction ran.
        const std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < log.size(); ++word) {
            DUET_CHECK(log[word].kind == SpyAccess::Kind::Fetch32);
            DUET_CHECK(log[word].address == kICode + word * 4u);
        }
    }

    // A-8: MRC/MCR with Rd = PC is refused before any CP15 side effect. An
    // MCR c7, c10, 1 (clean by MVA) with Rd = 15 must not write anything
    // back and must leave the dirty line in the cache.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x00u, 0x01u);  // D-cache write-back, I off.

        constexpr std::uint32_t kCode = 0x02000400u;
        constexpr std::uint32_t kLine = 0x021000A0u;  // D-cache set 5.
        h.poke32(kLine, 0x11111111u);
        h.poke32(kLine + 4u, 0x33333333u);
        h.poke32(kCode + 0u, armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
        h.poke32(kCode + 4u, armSdtImm(0xEu, true, true, false, false, false, 1u, 2u, 0u));
        h.poke32(kCode + 8u, armMovImm(3u, 0x55u));
        h.cpu.setReg(1u, kLine);
        h.cpu.setReg(2u, 0x22222222u);
        DUET_CHECK(h.stepArm(kCode + 0u) == StepResult::Ok);  // Fill the line.
        DUET_CHECK(h.stepArm(kCode + 4u) == StepResult::Ok);  // Dirty it.

        h.bus.clear();
        DUET_CHECK(h.cp(mcrP15(15u, 7u, 10u, 1u), kLine) == StepResult::Unimplemented);
        DUET_CHECK(h.observedEmpty());  // No write-back was attempted.
        DUET_CHECK(h.arm7Read32(kLine) == 0x11111111u);
        DUET_CHECK(h.arm7Read32(kLine + 4u) == 0x33333333u);

        // The line is still cached and still dirty: a read hits the cache...
        h.cpu.setReg(1u, kLine);
        DUET_CHECK(h.stepArm(kCode + 0u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 0x22222222u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kCode + 4u) == StepResult::Ok);  // (code fetch only)
        // ...and a proper clean by MVA now writes the dirty data back.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kLine));
        const std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < log.size(); ++word) {
            DUET_CHECK(log[word].kind == SpyAccess::Kind::Write32);
            DUET_CHECK(log[word].address == kLine + word * 4u);
            DUET_CHECK(log[word].ok);
        }
        DUET_CHECK(h.arm7Read32(kLine) == 0x22222222u);
    }

    // A-28: CP15 instructions leave CPSR (flags, mode, state) and every
    // other general register untouched; MCR never writes Rd.
    {
        SystemHarness h;
        h.cpu.setCpsr(allFlags | kCpsrI | static_cast<std::uint32_t>(ProcessorMode::Supervisor));
        const std::uint32_t cpsrBefore = h.cpu.cpsr();
        for (std::uint8_t i = 0u; i < 16u; ++i) {
            h.cpu.setReg(i, 0x10000000u + i);
        }
        h.cpu.setReg(kCp, 0xA5A5A5A5u);
        std::uint32_t id = 0u;
        DUET_CHECK(h.mrc(0u, 0u, 0u, id));
        DUET_CHECK(id == 0x41059461u);
        DUET_CHECK(h.cpu.reg(kCp) == 0x41059461u);
        DUET_CHECK(h.cpu.cpsr() == cpsrBefore);
        for (std::uint8_t i = 0u; i < 16u; ++i) {
            if (i == kCp || i == 15u) {
                continue;  // R12 is the operand; PC advances past the driver instruction.
            }
            DUET_CHECK(h.cpu.reg(i) == 0x10000000u + i);
        }

        h.cpu.setReg(kCp, 0x00000005u);
        DUET_CHECK(h.mcr(2u, 0u, 0u, h.cpu.reg(kCp)));
        DUET_CHECK(h.cpu.reg(kCp) == 0x00000005u);  // MCR does not modify Rd.
        DUET_CHECK(h.cpu.cpsr() == cpsrBefore);
        DUET_CHECK(h.readCp15(2u, 0u, 0u) == 0x00000005u);
    }
}

// ---------------------------------------------------------------------------
// Area B: ARM9 TCM configuration and mapping.
// ---------------------------------------------------------------------------

// Bus accesses without instruction fetches (the TCM tests place their
// probe instruction in ordinary main RAM and only care about data traffic).
std::vector<SpyAccess> observedData(const SystemHarness& h) {
    std::vector<SpyAccess> result;
    for (const SpyAccess& access : h.observed()) {
        if (!SpyBus::isFetch(access.kind)) {
            result.push_back(access);
        }
    }
    return result;
}

// Single ARM data-transfer probes executed from main-RAM scratch code.
// R0/R2 is the data register and R1 the base address. The probes are
// installed by the harness constructor; each helper just runs its probe.
StepResult armLoadWord(SystemHarness& h, std::uint32_t address, std::uint32_t& value) {
    h.cpu.setReg(1u, address);
    const StepResult result = h.stepArm(kProbeLoadWord);
    value = h.cpu.reg(0u);
    return result;
}

StepResult armStoreWord(SystemHarness& h, std::uint32_t address, std::uint32_t value) {
    h.cpu.setReg(1u, address);
    h.cpu.setReg(2u, value);
    return h.stepArm(kProbeStoreWord);
}

StepResult armStoreByte(SystemHarness& h, std::uint32_t address, std::uint32_t value) {
    h.cpu.setReg(1u, address);
    h.cpu.setReg(2u, value);
    return h.stepArm(kProbeStoreByte);
}

StepResult armLoadHalf(SystemHarness& h, std::uint32_t address, std::uint32_t& value) {
    h.cpu.setReg(1u, address);
    const StepResult result = h.stepArm(kProbeLoadHalf);
    value = h.cpu.reg(0u);
    return result;
}

StepResult armStoreHalf(SystemHarness& h, std::uint32_t address, std::uint32_t value) {
    h.cpu.setReg(1u, address);
    h.cpu.setReg(2u, value);
    return h.stepArm(kProbeStoreHalf);
}

// Returns the CPU to Supervisor mode after a test provoked an exception.
void backToSupervisor(SystemHarness& h) {
    setMode(h.cpu, ProcessorMode::Supervisor);
}

void testTcmDisabledAtReset() {
    // B-1: reset leaves every TCM disabled; nothing is decoded as TCM and
    // the accesses reach the bus instead.
    SystemHarness h;
    DUET_CHECK((h.readC1() & (kC1DtcmEn | kC1DtcmLoad | kC1ItcmEn | kC1ItcmLoad)) == 0u);
    DUET_CHECK(h.readCp15(9u, 1u, 0u) == 0x0000000Au);  // D: 16 KiB at base 0
    DUET_CHECK(h.readCp15(9u, 1u, 1u) == 0x0000000Cu);  // I: 32 KiB at base 0

    h.cpu.setReg(0u, 0xDEADBEEFu);
    h.bus.clear();
    std::uint32_t value = 0u;
    DUET_CHECK(armLoadWord(h, 0x00000000u, value) == StepResult::Ok);  // data abort taken
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
    DUET_CHECK(h.cpu.reg(0u) == 0xDEADBEEFu);
    std::vector<SpyAccess> data = observedData(h);
    DUET_CHECK(data.size() == 1u);
    if (data.size() == 1u) {
        DUET_CHECK(data[0].kind == SpyAccess::Kind::Read32);
        DUET_CHECK(data[0].address == 0x00000000u);
        DUET_CHECK(!data[0].ok);
    }
    backToSupervisor(h);

    // Loading an ARM7 BIOS does not make address 0 readable to the ARM9, and
    // writes there (ITCM disabled) fail the same way.
    h.bios7Word(0x0000u, 0xE3A00007u);
    DUET_CHECK(h.loadBios7());
    h.cpu.setReg(0u, 0xFEEDFACEu);
    DUET_CHECK(armStoreWord(h, 0x00000080u, 0x12345678u) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
    backToSupervisor(h);
    DUET_CHECK(h.arm7Read32(0x00000080u) == 0u);  // ARM7 BIOS was not written

    // A fetch at 0x0 reaches the bus (ARM9 cannot see the ARM7 BIOS) and
    // fails, raising a prefetch abort.
    h.bus.clear();
    DUET_CHECK(h.stepArm(0x00000000u) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
    DUET_CHECK(h.observedCallsAt(0x00000000u) == 1u);
    DUET_CHECK(h.observedFetches() == 1u);
}

void testItcmBasics() {
    // B-2/B-10/B-11: ITCM enabled alone covers 0x00000000-0x00007FFF for data
    // reads, writes and fetches; the underlying bus and the ARM7 never see it.
    SystemHarness h;
    h.bios7Word(0x0000u, armMovImm(0u, 7u));  // ARM7 BIOS: MOV R0, #7
    h.bios7Word(0x0080u, 0x44444444u);
    DUET_CHECK(h.loadBios7());

    h.setC1(kC1M | kC1V | kC1RR | kC1ItcmEn);
    DUET_CHECK((h.readC1() & kC1ItcmEn) != 0u);

    // Data store/load at 0x80 (which is ARM7 BIOS on the ARM7 side) hits
    // the ITCM: no data access reaches the bus.
    h.bus.clear();
    DUET_CHECK(armStoreWord(h, 0x00000080u, 0xCAFEBABEu) == StepResult::Ok);
    std::uint32_t value = 0u;
    DUET_CHECK(armLoadWord(h, 0x00000080u, value) == StepResult::Ok);
    DUET_CHECK(value == 0xCAFEBABEu);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(observedData(h).empty());

    // The ARM7 still reads its own BIOS at 0x80 and executes it at 0x0.
    DUET_CHECK(h.arm7Read32(0x00000080u) == 0x44444444u);
    Cpu arm7(kArm7);
    DUET_CHECK(arm7.pc() == 0x00000000u);
    DUET_CHECK(arm7.step(h.bus) == StepResult::Ok);
    DUET_CHECK(arm7.reg(0u) == 7u);
    DUET_CHECK(arm7.pc() == 0x00000004u);

    // Narrow accesses at the last bytes of the 32 KiB store.
    h.bus.clear();
    DUET_CHECK(armStoreHalf(h, 0x00007FFEu, 0xABCDu) == StepResult::Ok);
    DUET_CHECK(armStoreByte(h, 0x00007FFCu, 0x11u) == StepResult::Ok);
    DUET_CHECK(armLoadHalf(h, 0x00007FFEu, value) == StepResult::Ok);
    DUET_CHECK(value == 0xABCDu);
    DUET_CHECK(armLoadWord(h, 0x00007FFCu, value) == StepResult::Ok);
    DUET_CHECK(value == 0xABCD0011u);
    DUET_CHECK(observedData(h).empty());

    // Fetches from ITCM run the instruction stored there without a bus fetch.
    DUET_CHECK(armStoreWord(h, 0x00000000u, armMovImm(0u, 42u)) == StepResult::Ok);
    h.cpu.setReg(0u, 0u);
    h.bus.clear();
    DUET_CHECK(h.stepArm(0x00000000u) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(0u) == 42u);
    DUET_CHECK(h.observedEmpty());

    // 0x8000 is the first address outside the 32 KiB ITCM area: data reads
    // and fetches reach the bus, which has nothing mapped there for the
    // ARM9 (the ARM7 BIOS is not visible to it).
    h.cpu.setReg(0u, 0xFEEDFACEu);
    h.bus.clear();
    DUET_CHECK(armLoadWord(h, 0x00008000u, value) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.reg(0u) == 0xFEEDFACEu);
    std::vector<SpyAccess> data = observedData(h);
    DUET_CHECK(data.size() == 1u);
    if (data.size() == 1u) {
        DUET_CHECK(data[0].kind == SpyAccess::Kind::Read32);
        DUET_CHECK(data[0].address == 0x00008000u);
        DUET_CHECK(!data[0].ok);
    }
    backToSupervisor(h);
    h.bus.clear();
    DUET_CHECK(h.stepArm(0x00008000u) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
    DUET_CHECK(h.observedCallsAt(0x00008000u) == 1u);
    DUET_CHECK(h.observedFetches() == 1u);
    backToSupervisor(h);

    // Disabling the ITCM takes effect for the very next access: the data
    // store and the fetch go back to the bus.
    h.removeC1(kC1ItcmEn);
    h.cpu.setReg(0u, 0xFEEDFACEu);
    h.bus.clear();
    DUET_CHECK(armLoadWord(h, 0x00000080u, value) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.reg(0u) == 0xFEEDFACEu);
    DUET_CHECK(observedData(h).size() == 1u);
    backToSupervisor(h);
    h.bus.clear();
    DUET_CHECK(h.stepArm(0x00000000u) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
    DUET_CHECK(h.observedFetches() == 1u);
    DUET_CHECK(h.observedCallsAt(0x00000000u) == 1u);
    backToSupervisor(h);

    // Re-enabling finds the previous contents intact, including code.
    h.addC1(kC1ItcmEn);
    h.bus.clear();
    DUET_CHECK(armLoadWord(h, 0x00000080u, value) == StepResult::Ok);
    DUET_CHECK(value == 0xCAFEBABEu);
    DUET_CHECK(observedData(h).empty());
    h.cpu.setReg(0u, 0u);
    h.bus.clear();
    DUET_CHECK(h.stepArm(0x00000000u) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(0u) == 42u);
    DUET_CHECK(h.observedEmpty());
}

void testDtcmMappingAndBases() {
    // B-3/B-6: DTCM at 0x027C0000 shadows main RAM for ARM9 data accesses;
    // the RAM underneath is untouched and stays visible to the ARM7.
    {
        SystemHarness h;
        h.arm7Write32(0x027C0000u, 0x11111111u);
        h.arm7Write32(0x027C3FFCu, 0x22222222u);
        h.arm7Write32(0x027C4000u, 0x44444444u);
        h.arm7Write32(0x027BFFFCu, 0x55555555u);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x027C0000u, 0xAAAAAAAAu) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C3FFCu, 0xBBBBBBBBu) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAAAAAAu);
        DUET_CHECK(armLoadWord(h, 0x027C3FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xBBBBBBBBu);
        DUET_CHECK(observedData(h).empty());

        // ARM7 (and the host) still see the original RAM under the DTCM,
        // including through main-RAM mirrors.
        DUET_CHECK(h.arm7Read32(0x027C0000u) == 0x11111111u);
        DUET_CHECK(h.arm7Read32(0x027C3FFCu) == 0x22222222u);
        DUET_CHECK(h.arm7Read32(0x023C0000u) == 0x11111111u);  // mirror of 0x027C0000
        DUET_CHECK(h.peek32(0x027C0000u) == 0x11111111u);
        // An ARM7 write to the RAM under the DTCM does not change the DTCM.
        h.arm7Write32(0x023C0000u, 0x99999999u);
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAAAAAAu);
        // The RAM just below and just above the DTCM stays ordinary RAM for
        // the ARM9, reached through the bus.
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027BFFFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0x55555555u);
        DUET_CHECK(armLoadWord(h, 0x027C4000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x44444444u);
        DUET_CHECK(observedData(h).size() == 2u);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x027BFFFCu, 0x66666666u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C4000u, 0x77777777u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(0x027BFFFCu) == 0x66666666u);
        DUET_CHECK(h.arm7Read32(0x027C4000u) == 0x77777777u);

        // Disabling the DTCM exposes main RAM at 0x027C0000 again (the
        // earlier ARM7 write is still there), and the DTCM contents survive
        // inside the CPU for when it is re-enabled.
        h.removeC1(kC1DtcmEn);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x99999999u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.addC1(kC1DtcmEn);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAAAAAAu);
        DUET_CHECK(armLoadWord(h, 0x027C3FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xBBBBBBBBu);
        DUET_CHECK(observedData(h).empty());
    }

    // B-4: DTCM bases are honoured at any 4 KiB alignment, including around
    // main RAM, shared WRAM and the BIOS window.
    struct BaseCase {
        std::uint32_t base;
        std::uint32_t n;
        std::uint32_t size;
    };
    const BaseCase bases[] = {
        {0x00000000u, kTcm16K, 0x00004000u}, {0x02000000u, kTcm4K, 0x00001000u},
        {0x03000000u, kTcm16K, 0x00004000u}, {0x027C0000u, kTcm16K, 0x00004000u},
        {0x027C1000u, kTcm4K, 0x00001000u},  {0x03FFC000u, kTcm4K, 0x00001000u},
        {0x03FFF000u, kTcm4K, 0x00001000u},  {0xFFFF0000u, kTcm16K, 0x00004000u},
    };
    for (const BaseCase& c : bases) {
        SystemHarness h;
        const std::uint32_t base = c.base;
        const std::uint32_t outsideAddr = base + c.size;
        const std::uint32_t outsideMarker = 0x3C3C0000u | (base >> 12);
        const bool outsideMapped = h.memory().write32(kArm9, outsideAddr, outsideMarker);
        const std::uint32_t belowAddr = base - 4u;
        const std::uint32_t belowMarker = 0x4B4B0000u | (base >> 12);
        const bool belowMapped = h.memory().write32(kArm9, belowAddr, belowMarker);

        h.setDtcm(c.n, base);
        h.addC1(kC1DtcmEn);
        DUET_CHECK((h.readC1() & kC1DtcmEn) != 0u);

        const std::uint32_t first = 0x51510000u | (base >> 12);
        const std::uint32_t last = 0x26260000u | (base >> 12);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, base, first) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, base + c.size - 4u, last) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, base, value) == StepResult::Ok);
        DUET_CHECK(value == first);
        DUET_CHECK(armLoadWord(h, base + c.size - 4u, value) == StepResult::Ok);
        DUET_CHECK(value == last);
        DUET_CHECK(observedData(h).empty());

        // The word just below the area and the first word above it are not
        // DTCM: they reach the bus and return whatever lies underneath.
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, outsideAddr, value) == StepResult::Ok);
        if (outsideMapped) {
            DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
            DUET_CHECK(value == outsideMarker);
        } else {
            DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
            DUET_CHECK(h.cpu.reg(0u) != outsideMarker);
            backToSupervisor(h);
        }
        DUET_CHECK(observedData(h).size() == 1u);

        h.bus.clear();
        DUET_CHECK(armLoadWord(h, belowAddr, value) == StepResult::Ok);
        if (belowMapped) {
            DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
            DUET_CHECK(value == belowMarker);
        } else {
            DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
            backToSupervisor(h);
        }
        DUET_CHECK(observedData(h).size() == 1u);

        // With the DTCM disabled the base is plain memory again and the
        // earlier store is not visible there.
        h.removeC1(kC1DtcmEn);
        std::uint32_t outside = 0u;
        const bool readable = h.tryPeek32(base, outside);
        if (readable) {
            DUET_CHECK(outside != first);
        }
    }

    // B-4/B-22: a 4 KiB DTCM at a 4 KiB-aligned base that is not a multiple
    // of 16 KiB is decoded byte-exactly.
    {
        SystemHarness h;
        h.arm7Write32(0x027C0FFCu, 0xAAAA0FFCu);
        h.arm7Write32(0x027C1000u, 0x11111111u);
        h.arm7Write32(0x027C1FFCu, 0x22222222u);
        h.arm7Write32(0x027C2000u, 0xBBBB2000u);
        h.setDtcm(kTcm4K, 0x027C1000u);
        h.addC1(kC1DtcmEn);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x027C1000u, 0x33333333u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C1FFCu, 0x44444444u) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C1000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x33333333u);
        DUET_CHECK(armLoadWord(h, 0x027C1FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0x44444444u);
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.arm7Read32(0x027C1000u) == 0x11111111u);
        DUET_CHECK(h.arm7Read32(0x027C1FFCu) == 0x22222222u);
        DUET_CHECK(h.arm7Read32(0x027C0FFCu) == 0xAAAA0FFCu);
        DUET_CHECK(h.arm7Read32(0x027C2000u) == 0xBBBB2000u);

        // Both neighbours belong to main RAM for the ARM9 too.
        DUET_CHECK(armLoadWord(h, 0x027C0FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAA0FFCu);
        DUET_CHECK(armLoadWord(h, 0x027C2000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xBBBB2000u);

        // The last DTCM byte and the first byte outside it.
        h.bus.clear();
        DUET_CHECK(armStoreByte(h, 0x027C1FFFu, 0xEEu) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(0x027C1FFCu) == 0x22222222u);
        DUET_CHECK(armLoadWord(h, 0x027C1FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xEE444444u);
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(armStoreByte(h, 0x027C2000u, 0x77u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(0x027C2000u) == 0xBBBB2077u);
    }

    // B-17: moving the DTCM base moves the window but keeps the contents;
    // the old base shows main RAM again.
    {
        SystemHarness h;
        h.arm7Write32(0x027C0010u, 0x0BADF00Du);
        h.arm7Write32(0x027D0010u, 0x0DDBA110u);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);
        DUET_CHECK(armStoreWord(h, 0x027C0010u, 0x12345678u) == StepResult::Ok);

        h.setDtcm(kTcm16K, 0x027D0000u);
        std::uint32_t value = 0u;
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027D0010u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x12345678u);  // The TCM store followed the base.
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(armLoadWord(h, 0x027C0010u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x0BADF00Du);  // The old base is main RAM again.
        DUET_CHECK(observedData(h).size() == 1u);
        DUET_CHECK(armLoadWord(h, 0x027D0010u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x12345678u);

        h.setDtcm(kTcm16K, 0x027C0000u);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0010u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x12345678u);
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(armLoadWord(h, 0x027D0010u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x0DDBA110u);  // Underlying RAM was never touched.
    }
}

void testTcmOverlapAndPriority() {
    // B-5/B-19: DTCM and ITCM in the same window at 0. In normal mode the
    // ITCM takes both loads and stores. With the ITCM in load mode, a load
    // comes from the DTCM (when it covers the address and is not itself in
    // load mode) while a store still goes to the ITCM.
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        DUET_CHECK(armStoreWord(h, 0x00000100u, 0x11111111u) == StepResult::Ok);  // -> ITCM
        h.setDtcm(kTcm16K, 0x00000000u);
        h.addC1(kC1DtcmEn);

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11111111u);  // ITCM wins in normal mode.
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(armStoreWord(h, 0x00000104u, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());

        // ITCM load mode: loads inside the ITCM area read the DTCM.
        h.addC1(kC1ItcmLoad);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00000000u);  // The DTCM was never written.
        DUET_CHECK(armLoadWord(h, 0x00000104u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00000000u);
        DUET_CHECK(observedData(h).empty());
        // Stores still go to the ITCM while in ITCM load mode.
        DUET_CHECK(armStoreWord(h, 0x00000100u, 0x33333333u) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());
        h.removeC1(kC1ItcmLoad);
        DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x33333333u);

        // DTCM in load mode as well: an ITCM-load-mode load has no TCM source
        // and falls through to the bus, which fails at 0x100.
        h.addC1(kC1ItcmLoad | kC1DtcmLoad);
        h.cpu.setReg(0u, 0xFEEDFACEu);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.reg(0u) == 0xFEEDFACEu);
        const std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 1u);
        if (data.size() == 1u) {
            DUET_CHECK(data[0].kind == SpyAccess::Kind::Read32);
            DUET_CHECK(data[0].address == 0x00000100u);
            DUET_CHECK(!data[0].ok);
        }
        backToSupervisor(h);
        h.removeC1(kC1ItcmLoad | kC1DtcmLoad);
    }

    // B-7/B-20: DTCM over the ARM9 BIOS window. Data accesses hit the DTCM
    // (writes never reach the write-protected BIOS); fetches still come
    // from BIOS because the DTCM is not on the fetch path.
    {
        SystemHarness h;
        h.bios9Word(0x0000u, armMovImm(0u, 5u));  // MOV R0, #5 at 0xFFFF0000
        h.bios9Word(0x0004u, 0x55555555u);
        DUET_CHECK(h.loadBios9());
        h.setDtcm(kTcm16K, 0xFFFF0000u);
        h.addC1(kC1DtcmEn);

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0xFFFF0004u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00000000u);  // DTCM is empty; the BIOS word is shadowed.
        DUET_CHECK(armStoreWord(h, 0xFFFF0004u, 0x99999999u) == StepResult::Ok);
        DUET_CHECK(armLoadWord(h, 0xFFFF0004u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x99999999u);
        DUET_CHECK(observedData(h).empty());  // No BIOS write was attempted.
        std::uint32_t biosWord = 0u;
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0004u, biosWord));
        DUET_CHECK(biosWord == 0x55555555u);  // The BIOS is unchanged.

        // A fetch at the overlapped address still executes the BIOS.
        h.cpu.setReg(0u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0000u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0000u) == 1u);
        DUET_CHECK(h.observedFetches() == 1u);  // I-cache off: one plain fetch.
    }

    // B-8: DTCM over the shared-WRAM window is independent of WRAMCNT and
    // of the ARM7's view.
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x03000000u);
        h.addC1(kC1DtcmEn);
        DUET_CHECK(armStoreWord(h, 0x03000000u, 0xABCD1234u) == StepResult::Ok);
        for (const std::uint8_t wramcnt : {0u, 1u, 2u, 3u}) {
            DUET_CHECK(h.memory().write8(kArm9, 0x04000247u, wramcnt));
            h.bus.clear();
            std::uint32_t value = 0u;
            DUET_CHECK(armLoadWord(h, 0x03000000u, value) == StepResult::Ok);
            DUET_CHECK(value == 0xABCD1234u);
            DUET_CHECK(observedData(h).empty());
        }
        // The DTCM store never entered shared WRAM: with WRAMCNT=3 the ARM7
        // owns both banks and reads zeros at 0x03000000.
        DUET_CHECK(h.memory().write8(kArm9, 0x04000247u, 3u));
        std::uint32_t shared = 0xFFFFFFFFu;
        DUET_CHECK(h.memory().read32(kArm7, 0x03000000u, shared));
        DUET_CHECK(shared == 0u);
        // The ARM9's own shared-WRAM window still obeys WRAMCNT: with
        // WRAMCNT=3 it is empty, and a part of the window outside the DTCM
        // gains ARM9 access again when WRAMCNT=0 returns both banks.
        h.setDtcm(kTcm4K, 0x03000000u);  // Leave 0x03004000 outside the DTCM.
        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x03004000u, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);  // WRAMCNT=3: ARM9 owns no bank.
        backToSupervisor(h);
        DUET_CHECK(h.memory().write8(kArm9, 0x04000247u, 0u));
        std::uint32_t wram = 0xFFFFFFFFu;
        DUET_CHECK(h.memory().read32(kArm9, 0x03004000u, wram));
        DUET_CHECK(wram == 0u);
        DUET_CHECK(h.memory().write32(kArm9, 0x03004000u, 0x12121212u));
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x03004000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x12121212u);
        DUET_CHECK(observedData(h).size() == 1u);
        DUET_CHECK(armLoadWord(h, 0x03000000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xABCD1234u);  // The first 4 KiB are still DTCM.
    }

    // B-9: a fetch from a DTCM-only range never executes the DTCM. The
    // instruction comes from main RAM underneath, while data reads of the
    // same address see the DTCM.
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);
        // Main RAM at 0x027C0000: MOV R3, #7. DTCM at the same address: MOV R3, #42.
        h.arm7Write32(0x027C0000u, armMovImm(3u, 7u));
        DUET_CHECK(armStoreWord(h, 0x027C0000u, armMovImm(3u, 42u)) == StepResult::Ok);
        h.cpu.setReg(3u, 0u);
        DUET_CHECK(h.stepArm(0x027C0000u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(3u) == 7u);  // Fetched from RAM, not from DTCM.
        // A data load of the same word returns the DTCM copy, which holds
        // the other instruction.
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == armMovImm(3u, 42u));
    }
}

void testTcmAliasingAndSizes() {
    // B-12: an ITCM area (64 KiB) larger than the 32 KiB store aliases the
    // physical store; the last word and the wrapped first word agree.
    {
        SystemHarness h;
        h.setItcm(kTcm64K);
        h.addC1(kC1ItcmEn);
        DUET_CHECK(h.readCp15(9u, 1u, 1u) == tcmRegion(kTcm64K, 0u));

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x00000000u, 0x11111111u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00003FFCu, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00007FFCu, 0x33333333u) == StepResult::Ok);
        std::uint32_t value = 0u;
        // 0x8000 wraps to physical offset 0, 0xBFFC to 0x3FFC.
        DUET_CHECK(armLoadWord(h, 0x00008000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11111111u);
        DUET_CHECK(armLoadWord(h, 0x0000BFFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0x22222222u);
        DUET_CHECK(armLoadWord(h, 0x00007FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0x33333333u);
        DUET_CHECK(armLoadWord(h, 0x00003FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0x22222222u);
        // A store through the alias updates the same physical bytes.
        DUET_CHECK(armStoreWord(h, 0x00008000u, 0x44444444u) == StepResult::Ok);
        DUET_CHECK(armLoadWord(h, 0x00000000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x44444444u);
        DUET_CHECK(observedData(h).empty());

        // A fetch through the alias runs the same code as at offset 0.
        DUET_CHECK(armStoreWord(h, 0x00000000u, armMovImm(0u, 21u)) == StepResult::Ok);
        h.cpu.setReg(0u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x00008000u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 21u);
        DUET_CHECK(h.observedEmpty());
    }

    // B-12/B-14: a 64 KiB DTCM area aliases the 16 KiB physical store four
    // times; the main RAM underneath is shadowed and untouched.
    {
        SystemHarness h;
        for (std::uint32_t k = 0u; k < 4u; ++k) {
            h.arm7Write32(0x02700000u + k * 0x4000u, 0xAAAA0000u | k);
        }
        h.setDtcm(kTcm64K, 0x02700000u);
        h.addC1(kC1DtcmEn);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x02700000u, 0x11111111u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x02703FFCu, 0x22222222u) == StepResult::Ok);
        std::uint32_t value = 0u;
        for (std::uint32_t k = 0u; k < 4u; ++k) {
            DUET_CHECK(armLoadWord(h, 0x02700000u + k * 0x4000u, value) == StepResult::Ok);
            DUET_CHECK(value == 0x11111111u);
            DUET_CHECK(armLoadWord(h, 0x02703FFCu + k * 0x4000u, value) == StepResult::Ok);
            DUET_CHECK(value == 0x22222222u);
        }
        // Store through the fourth alias and read through the first.
        DUET_CHECK(armStoreWord(h, 0x0270C000u, 0x55555555u) == StepResult::Ok);
        DUET_CHECK(armLoadWord(h, 0x02700000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x55555555u);
        DUET_CHECK(observedData(h).empty());
        for (std::uint32_t k = 0u; k < 4u; ++k) {
            DUET_CHECK(h.arm7Read32(0x02700000u + k * 0x4000u) == (0xAAAA0000u | k));
        }
    }

    // B-13: the firmware's 32 MiB ITCM area aliases the 32 KiB store across
    // 0x00000000-0x01FFFFFF; 0x02000000 is main RAM again.
    {
        SystemHarness h;
        h.setItcm(kTcm32M);
        h.addC1(kC1ItcmEn);
        h.arm7Write32(0x02000100u, 0x77777777u);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x00000000u, 0xDEADBEEFu) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000100u, 0x11223344u) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x01000000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xDEADBEEFu);
        DUET_CHECK(armLoadWord(h, 0x01FF8000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xDEADBEEFu);
        DUET_CHECK(armLoadWord(h, 0x01FF8100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11223344u);
        DUET_CHECK(observedData(h).empty());

        // 0x02000000 is outside the 32 MiB area: main RAM shows through.
        DUET_CHECK(armLoadWord(h, 0x02000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x77777777u);
        DUET_CHECK(observedData(h).size() == 1u);

        // Executing through an alias runs the ITCM instruction with no bus
        // fetch. Store MOV R0, #77 at ITCM offset 0x40.
        DUET_CHECK(armStoreWord(h, 0x00000040u, armMovImm(0u, 77u)) == StepResult::Ok);
        h.cpu.setReg(0u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x01000040u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 77u);
        DUET_CHECK(h.observedEmpty());
    }

    // B-15: a 4 GiB ITCM area covers every address; data accesses and
    // fetches alias the 32 KiB store everywhere, and nothing reaches main
    // RAM. Code itself runs from the ITCM once the area is programmed (the
    // programming MCR is the last instruction fetched from RAM).
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        DUET_CHECK(armStoreWord(h, 0x00000000u, armMovImm(0u, 99u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000004u,
                                armSdtImm(0xEu, true, true, false, false, false, 1u, 0u, 0u)) ==
                   StepResult::Ok);  // STR R0, [R1]
        DUET_CHECK(armStoreWord(h, 0x00000008u,
                                armSdtImm(0xEu, true, true, false, false, true, 3u, 2u, 0u)) ==
                   StepResult::Ok);  // LDR R2, [R3]
        h.poke32(0x02000040u, 0x11112222u);
        // Last driver instruction: from here on the driver arena fetches
        // from the ITCM, so no CP15 read-back is possible any more.
        h.setItcm(kTcm4G);

        h.bus.clear();
        h.cpu.setReg(1u, 0x10000040u);  // Alias of ITCM offset 0x40.
        h.cpu.setReg(3u, 0x02000040u);  // Main-RAM address, also ITCM offset 0x40.
        h.cpu.setReg(0u, 0u);
        h.cpu.setReg(2u, 0u);
        DUET_CHECK(h.stepArm(0x02000000u) == StepResult::Ok);  // Fetch aliases ITCM 0.
        DUET_CHECK(h.cpu.reg(0u) == 99u);
        DUET_CHECK(h.cpu.pc() == 0x02000004u);
        DUET_CHECK(h.stepArm(h.cpu.pc()) == StepResult::Ok);  // STR -> ITCM 0x40.
        DUET_CHECK(h.stepArm(h.cpu.pc()) == StepResult::Ok);  // LDR from 0x02000040.
        DUET_CHECK(h.cpu.reg(2u) == 99u);  // Came from the ITCM, not from RAM.
        DUET_CHECK(h.observedEmpty());
        std::uint32_t ram = 0u;
        DUET_CHECK(h.memory().read32(kArm9, 0x02000040u, ram));
        DUET_CHECK(ram == 0x11112222u);  // Main RAM untouched.
    }

    // B-15: a 4 GiB DTCM at base 0 accepts every data address (aliasing the
    // 16 KiB store); fetches are unaffected and still come from main RAM.
    {
        SystemHarness h;
        h.arm7Write32(0x02000100u, 0x11111111u);
        h.setDtcm(kTcm4G, 0x00000000u);
        h.addC1(kC1DtcmEn);
        DUET_CHECK(h.readCp15(9u, 1u, 0u) == tcmRegion(kTcm4G, 0u));

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x02000100u, 0x55667788u) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x02000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x55667788u);
        // 0x10000100 has the same offset in the 16 KiB store (0x100).
        DUET_CHECK(armLoadWord(h, 0x10000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x55667788u);
        DUET_CHECK(observedData(h).empty());
        std::uint32_t ram = 0u;
        DUET_CHECK(h.memory().read32(kArm9, 0x02000100u, ram));
        DUET_CHECK(ram == 0x11111111u);
    }

    // B-23: a DTCM base whose area would wrap past 4 GiB is refused with no
    // change; an area that ends exactly at 4 GiB is accepted. A nonzero
    // ITCM base is refused.
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x027C0000u);
        const std::uint32_t before = h.readCp15(9u, 1u, 0u);
        // 8 KiB at 0xFFFFF000 would end at 0x100001000.
        DUET_CHECK(h.cp(mcrP15(kCp, 9u, 1u, 0u), tcmRegion(kTcm8K, 0xFFFFF000u)) ==
                   StepResult::Unimplemented);
        DUET_CHECK(h.readCp15(9u, 1u, 0u) == before);
        // Size fields below 3 and above 23 are refused, as is an unaligned
        // base for the requested size.
        DUET_CHECK(h.cp(mcrP15(kCp, 9u, 1u, 0u), tcmRegion(2u, 0x027C0000u)) ==
                   StepResult::Unimplemented);
        DUET_CHECK(h.cp(mcrP15(kCp, 9u, 1u, 0u), tcmRegion(24u, 0x027C0000u)) ==
                   StepResult::Unimplemented);
        DUET_CHECK(h.cp(mcrP15(kCp, 9u, 1u, 0u), tcmRegion(kTcm32K, 0x027C4000u)) ==
                   StepResult::Unimplemented);  // 32 KiB needs a 32 KiB-aligned base.
        DUET_CHECK(h.cp(mcrP15(kCp, 9u, 1u, 1u), tcmRegion(kTcm32K, 0x00001000u)) ==
                   StepResult::Unimplemented);
        DUET_CHECK(h.readCp15(9u, 1u, 0u) == before);
        DUET_CHECK(h.readCp15(9u, 1u, 1u) == 0x0000000Cu);

        // The mapping is still the old one: 0x027C0000 is DTCM.
        h.addC1(kC1DtcmEn);
        DUET_CHECK(armStoreWord(h, 0x027C0000u, 0xABCD0123u) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xABCD0123u);

        // 8 KiB at 0xFFFFE000 ends exactly at 0x100000000 and is accepted.
        DUET_CHECK(h.mcr(9u, 1u, 0u, tcmRegion(kTcm8K, 0xFFFFE000u)));
        DUET_CHECK(h.readCp15(9u, 1u, 0u) == tcmRegion(kTcm8K, 0xFFFFE000u));
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0xFFFFE000u, 0x0F0F0F0Fu) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0xFFFFFFFCu, 0xF0F0F0F0u) == StepResult::Ok);
        DUET_CHECK(armLoadWord(h, 0xFFFFE000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x0F0F0F0Fu);
        DUET_CHECK(armLoadWord(h, 0xFFFFFFFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xF0F0F0F0u);
        DUET_CHECK(observedData(h).empty());
        h.cpu.setReg(0u, 0xFEEDFACEu);
        DUET_CHECK(armLoadWord(h, 0xFFFFDFFCu, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);  // First word below the DTCM.
    }

    // B-16: shrinking and regrowing an area changes which addresses hit the
    // TCM; the store contents remain, including the part temporarily outside
    // the area.
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        DUET_CHECK(armStoreWord(h, 0x00000000u, 0xAAAA0001u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00001000u, 0xBBBB0002u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00007FFCu, 0xCCCC0003u) == StepResult::Ok);

        h.setItcm(kTcm4K);
        std::uint32_t value = 0u;
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x00000000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAA0001u);
        DUET_CHECK(observedData(h).empty());
        h.cpu.setReg(0u, 0xFEEDFACEu);
        DUET_CHECK(armLoadWord(h, 0x00001000u, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);  // No longer ITCM.
        DUET_CHECK(observedData(h).size() == 1u);
        backToSupervisor(h);
        h.cpu.setReg(0u, 0xFEEDFACEu);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x00007FFCu, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(observedData(h).size() == 1u);
        backToSupervisor(h);

        h.setItcm(kTcm32K);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x00001000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xBBBB0002u);
        DUET_CHECK(armLoadWord(h, 0x00007FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xCCCC0003u);
        DUET_CHECK(observedData(h).empty());
    }
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);
        h.arm7Write32(0x027C1000u, 0x44444444u);
        h.arm7Write32(0x027C3FFCu, 0x55555555u);
        DUET_CHECK(armStoreWord(h, 0x027C0000u, 0xAAAA0001u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C1000u, 0xBBBB0002u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C3FFCu, 0xCCCC0003u) == StepResult::Ok);

        h.setDtcm(kTcm4K, 0x027C0000u);
        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAA0001u);
        DUET_CHECK(armLoadWord(h, 0x027BFFFCu, value) == StepResult::Ok);  // bus (may abort)
        backToSupervisor(h);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C1000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x44444444u);  // Main RAM is visible again.
        DUET_CHECK(observedData(h).size() == 1u);

        h.setDtcm(kTcm16K, 0x027C0000u);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C1000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xBBBB0002u);
        DUET_CHECK(armLoadWord(h, 0x027C3FFCu, value) == StepResult::Ok);
        DUET_CHECK(value == 0xCCCC0003u);
        DUET_CHECK(observedData(h).empty());
    }
}

void testTcmLoadMode() {
    // B-18: DTCM load mode redirects loads to the underlying memory while
    // stores still fill the DTCM.
    {
        SystemHarness h;
        h.arm7Write32(0x027C0000u, 0x11111111u);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn | kC1DtcmLoad);

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11111111u);  // RAM, not the empty DTCM.
        DUET_CHECK(observedData(h).size() == 1u);
        DUET_CHECK(armStoreWord(h, 0x027C0000u, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(0x027C0000u) == 0x11111111u);  // RAM unchanged.
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11111111u);  // Still reads the underlying RAM.
        DUET_CHECK(observedData(h).size() == 1u);
        // A load from an address the DTCM covers but main RAM does not
        // fails on the bus while in load mode.
        h.cpu.setReg(0u, 0xFEEDFACEu);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0000u & 0x01FFFFFCu, value) == StepResult::Ok);  // 0x01FC0000
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        backToSupervisor(h);
        DUET_CHECK(h.cpu.reg(0u) == 0xFEEDFACEu);

        // Leaving load mode (DTCM still enabled) exposes the stored value.
        h.removeC1(kC1DtcmLoad);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x22222222u);
        DUET_CHECK(observedData(h).empty());
    }

    // B-18: ITCM load mode redirects loads and leaves stores and fetches
    // with the ITCM. A 64 MiB area (n = 17) covers main RAM, so the
    // ITCM-load-mode read path reaches main RAM underneath. The routine
    // below lives in the ITCM, starts in load mode, stores to the ITCM,
    // turns load mode off itself and then reads the stored value back
    // through two aliases.
    {
        SystemHarness h;
        h.setItcm(kTcm32M);
        h.addC1(kC1ItcmEn | kC1ItcmLoad);
        h.poke32(0x02000100u, 0x77777777u);

        // Routine at ITCM offset 0x300 (aliased by main-RAM address 0x02000300).
        DUET_CHECK(armStoreWord(h, 0x00000300u,
                                armSdtImm(0xEu, true, true, false, false, true, 1u, 2u, 0u)) ==
                   StepResult::Ok);  // LDR R2, [R1]
        DUET_CHECK(armStoreWord(h, 0x00000304u,
                                armSdtImm(0xEu, true, true, false, false, false, 1u, 0u, 0u)) ==
                   StepResult::Ok);  // STR R0, [R1]
        DUET_CHECK(armStoreWord(h, 0x00000308u, mcrP15(kCp, 1u, 0u, 0u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x0000030Cu,
                                armSdtImm(0xEu, true, true, false, false, true, 1u, 3u, 0u)) ==
                   StepResult::Ok);  // LDR R3, [R1]
        DUET_CHECK(armStoreWord(h, 0x00000310u,
                                armSdtImm(0xEu, true, true, false, false, true, 5u, 4u, 0u)) ==
                   StepResult::Ok);  // LDR R4, [R5]

        // The 64 MiB area is the last driver instruction; from here on the
        // driver arena itself fetches from the ITCM.
        h.setItcm(17u);
        h.cpu.setReg(1u, 0x02000100u);  // Main-RAM address inside the ITCM area.
        h.cpu.setReg(5u, 0x00000100u);  // First alias of ITCM offset 0x100.
        h.cpu.setReg(0u, 0x99999999u);
        h.cpu.setReg(kCp, kC1M | kC1V | kC1RR | kC1ItcmEn);  // Load mode off.
        h.cpu.setReg(2u, 0u);
        h.cpu.setReg(3u, 0u);
        h.cpu.setReg(4u, 0u);

        h.bus.clear();
        h.cpu.setPc(0x02000300u);
        for (int i = 0; i < 5; ++i) {
            DUET_CHECK(h.stepArm(h.cpu.pc()) == StepResult::Ok);
        }
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.reg(2u) == 0x77777777u);  // Load mode: underlying main RAM.
        DUET_CHECK(h.cpu.reg(3u) == 0x99999999u);  // Load mode off: the ITCM store.
        DUET_CHECK(h.cpu.reg(4u) == 0x99999999u);  // Same physical word via alias 0x100.
        DUET_CHECK(h.peek32(0x02000100u) == 0x77777777u);  // RAM untouched by the store.

        // Only the load-mode read reached the bus; every fetch came from
        // the ITCM, including the ones issued while load mode was set.
        const std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 1u);
        if (log.size() == 1u) {
            DUET_CHECK(log[0].kind == SpyAccess::Kind::Read32);
            DUET_CHECK(log[0].address == 0x02000100u);
            DUET_CHECK(log[0].value == 0x77777777u);
            DUET_CHECK(log[0].ok);
        }
        DUET_CHECK(h.observedFetches() == 0u);
    }

    // B-18: load-mode bits are inert while the matching TCM is disabled.
    {
        SystemHarness h;
        h.arm7Write32(0x027C0000u, 0xAAAA5555u);
        h.addC1(kC1DtcmLoad | kC1ItcmLoad);
        DUET_CHECK((h.readC1() & (kC1DtcmEn | kC1ItcmEn)) == 0u);
        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xAAAA5555u);
        DUET_CHECK(armStoreWord(h, 0x027C0000u, 0x12345678u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(0x027C0000u) == 0x12345678u);
        DUET_CHECK(observedData(h).size() == 2u);
    }

    // B-18/B-22: a Thumb unaligned LDRH inside the DTCM range is still
    // rejected before any TCM decode (Unimplemented, no state change).
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);
        constexpr std::uint32_t kThumbCode = 0x02000400u;
        h.poke16(kThumbCode, thumbImmHalf(true, 0u, 1u, 0u));
        h.cpu.setReg(1u, 0x027C0001u);
        h.cpu.setReg(0u, 0x12345678u);
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kThumbCode) == StepResult::Unimplemented);
        DUET_CHECK(h.cpu.reg(0u) == 0x12345678u);
        DUET_CHECK(h.cpu.isThumb());
        DUET_CHECK(h.cpu.pc() == kThumbCode);
        DUET_CHECK(observedData(h).empty());
    }
}

void testTcmVectors() {
    // B-21: with V=0 and the ITCM enabled, exception vectors can live in
    // the ITCM and are fetched from there without a bus access.
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        h.removeC1(kC1V);
        // Undefined-instruction vector at 0x00000004: MOV R0, #66.
        DUET_CHECK(armStoreWord(h, 0x00000004u, armMovImm(0u, 66u)) == StepResult::Ok);
        // SWI vector at 0x00000008: MOV R1, #88.
        DUET_CHECK(armStoreWord(h, 0x00000008u, armMovImm(1u, 88u)) == StepResult::Ok);
        // IRQ vector at 0x00000018: MOV R2, #24.
        DUET_CHECK(armStoreWord(h, 0x00000018u, armMovImm(2u, 24u)) == StepResult::Ok);

        // Undefined instruction at kProbeScratch (0xE7F000F0 is the UDF pattern).
        h.poke32(kProbeScratch, 0xE7F000F0u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.pc() == 0x00000004u);

        h.cpu.setReg(0u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x00000004u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 66u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
        DUET_CHECK(h.observedEmpty());  // No bus fetch for the vector.

        // SWI with V=0 vectors to 0x00000008 in ITCM.
        h.poke32(kProbeScratch, armSwi(0xEu, 0x1234u));
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
        h.cpu.setReg(1u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x00000008u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 88u);
        DUET_CHECK(h.observedEmpty());

        // IRQ with V=0 vectors to 0x00000018 in ITCM. Unmask IRQ (FIQ stays
        // masked), assert the line, and step.
        h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrI);
        h.cpu.setIrqLine(true);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x00000008u) == StepResult::Ok);  // Taken before the fetch.
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0x00000018u);
        DUET_CHECK(h.observedEmpty());
        h.cpu.setReg(2u, 0u);
        DUET_CHECK(h.stepArm(0x00000018u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(2u) == 24u);
        DUET_CHECK(h.observedEmpty());
    }

    // B-21: a DTCM at 0 covers data addresses only. Vectors with V=0 come
    // from the bus and fail when nothing is mapped there, even though the
    // DTCM holds words at the vector addresses.
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x00000000u);
        h.addC1(kC1DtcmEn);
        h.removeC1(kC1V);
        DUET_CHECK(armStoreWord(h, 0x00000004u, armMovImm(0u, 66u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000008u, armMovImm(0u, 67u)) == StepResult::Ok);

        h.poke32(kProbeScratch, 0xE7F000F0u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.pc() == 0x00000004u);
        // Fetching the vector fails on the bus: prefetch abort at 0x0000000C.
        h.cpu.setReg(0u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x00000004u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 0u);  // The DTCM instruction never ran.
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.observedCallsAt(0x00000004u) == 1u);
        DUET_CHECK(h.observedFetches() == 1u);
        backToSupervisor(h);

        // A data read of the same vector address still sees the DTCM.
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x00000004u, value) == StepResult::Ok);
        DUET_CHECK(value == armMovImm(0u, 66u));
    }
}

// ---------------------------------------------------------------------------
// Area C: ARM9 instruction and data caches.
//
// Geometry from c0/c1: 4-way, 32-byte lines. D-cache 4 KiB = 32 sets
// (tag = addr >> 10, same-set lines 0x400 apart); I-cache 8 KiB = 64 sets
// (tag = addr >> 11, same-set lines 0x800 apart). 0x021000A0 is D-set 5;
// 0x02000200 is I-set 16, kept away from the driver arena's I-set 0.
// ---------------------------------------------------------------------------

constexpr std::uint32_t kDCacheA = 0x021000A0u;
constexpr std::uint32_t kDCacheStride = 0x400u;
constexpr std::uint32_t kICacheA = 0x02000200u;
constexpr std::uint32_t kICacheStride = 0x800u;

// Data cache only (write-through unless bufferableBits sets c3).
void enableDataCache(SystemHarness& h, std::uint32_t bufferableBits) {
    h.enableCaches(0x01u, 0x00u, bufferableBits);
}

// Instruction cache only.
void enableInstructionCache(SystemHarness& h, std::uint32_t c1Extra = 0u) {
    h.enableCaches(0x00u, 0x01u, 0x00u, c1Extra);
}

// Pokes the eight words of the 32-byte line at `line` with base + i.
void fillLinePattern(SystemHarness& h, std::uint32_t line, std::uint32_t base) {
    for (std::uint32_t word = 0u; word < 8u; ++word) {
        h.poke32(line + word * 4u, base + word);
    }
}

// Reads one aligned word through the ARM9 data path.
std::uint32_t cachedLoad(SystemHarness& h, std::uint32_t address) {
    std::uint32_t value = 0u;
    DUET_CHECK(armLoadWord(h, address, value) == StepResult::Ok);
    return value;
}

void testCacheResetAndGranularity() {
    // C-1: at reset the caches are off regardless of c2/c3. With c1 still
    // at its reset value the bitmaps have no effect.
    {
        SystemHarness h;
        h.fullRegion0();
        h.setC2(0x01u, 0x01u);
        h.setC3(0x01u);
        DUET_CHECK((h.readC1() & (kC1M | kC1C | kC1I)) == 0u);
        h.poke32(kDCacheA, 0x12345678u);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        h.poke32(kICacheA + 4u, armMovImm(0u, 2u));

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(value == 0x12345678u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(observedData(h).size() == 1u);  // Every access reaches the bus.

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 1u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 4u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 1u);

        // Enabling the caches afterwards does not conjure lines from
        // accesses made while they were off: the first cached access is a
        // miss with a full line fill.
        h.addC1(kC1M | kC1C | kC1I);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(observedData(h).size() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-2: a miss fills one 32-byte line with eight word reads inside the
    // line; accesses to the rest of the line hit, the next line misses.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);  // Write-through.
        for (std::uint32_t word = 0u; word < 8u; ++word) {
            h.poke32(kDCacheA + word * 4u, 0x90000000u + word);
        }
        h.poke32(kDCacheA + 0x20u, 0x20202020u);

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, kDCacheA + 8u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x90000002u);
        std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < data.size(); ++word) {
            DUET_CHECK(data[word].kind == SpyAccess::Kind::Read32);
            DUET_CHECK(data[word].address == kDCacheA + word * 4u);
            DUET_CHECK(data[word].value == 0x90000000u + word);
            DUET_CHECK(data[word].ok);
        }

        h.bus.clear();
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(value == 0x90000000u);
        DUET_CHECK(armLoadWord(h, kDCacheA + 4u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x90000001u);
        DUET_CHECK(armLoadWord(h, kDCacheA + 0x1Cu, value) == StepResult::Ok);
        DUET_CHECK(value == 0x90000007u);
        DUET_CHECK(observedData(h).empty());

        h.bus.clear();
        DUET_CHECK(armLoadWord(h, kDCacheA + 0x20u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x20202020u);
        data = observedData(h);
        DUET_CHECK(data.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < data.size(); ++word) {
            DUET_CHECK(data[word].kind == SpyAccess::Kind::Read32);
            DUET_CHECK(data[word].address == kDCacheA + 0x20u + word * 4u);
        }
    }

    // C-2: instruction-side fill granularity.
    {
        SystemHarness h;
        enableInstructionCache(h);
        h.poke32(kICacheA + 0x00u, armMovImm(0u, 1u));
        h.poke32(kICacheA + 0x04u, armMovImm(0u, 2u));
        h.poke32(kICacheA + 0x1Cu, armMovImm(0u, 3u));
        h.poke32(kICacheA + 0x20u, armMovImm(0u, 4u));

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.cpu.pc() == kICacheA + 4u);
        std::vector<SpyAccess> fetches = h.observed();
        DUET_CHECK(fetches.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < fetches.size(); ++word) {
            DUET_CHECK(fetches[word].kind == SpyAccess::Kind::Fetch32);
            DUET_CHECK(fetches[word].address == kICacheA + word * 4u);
            DUET_CHECK(fetches[word].value == h.peek32(kICacheA + word * 4u));
            DUET_CHECK(fetches[word].ok);
        }

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 4u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x1Cu) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 3u);
        DUET_CHECK(h.observedFetches() == 0u);

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x20u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 4u);
        fetches = h.observed();
        DUET_CHECK(fetches.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < fetches.size(); ++word) {
            DUET_CHECK(fetches[word].kind == SpyAccess::Kind::Fetch32);
            DUET_CHECK(fetches[word].address == kICacheA + 0x20u + word * 4u);
        }
    }
}

void testCacheIndependenceAndAttributes() {
    // C-3: I-cache only. Fetches cache; every data access still reaches the
    // bus, and stores are never absorbed.
    {
        SystemHarness h;
        enableInstructionCache(h);
        h.poke32(kDCacheA, 0x11111111u);
        h.poke32(kICacheA, armMovImm(0u, 5u));

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11111111u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA + 4u, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(observedData(h).size() == 1u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0x22222222u);

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 0u);
    }

    // C-3: D-cache only. Data caches; every fetch reaches the bus.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        h.poke32(kICacheA, armMovImm(0u, 6u));
        h.poke32(kDCacheA, 0x33333333u);

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 6u);
        DUET_CHECK(h.observedFetches() == 1u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 1u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 1u);

        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(value == 0x33333333u);
        DUET_CHECK(observedData(h).size() == 8u);  // Fill.
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());  // Hit.
    }

    // C-7: the bufferable bitmap (c3) is data-side only; fetch caching is
    // unaffected by it.
    {
        SystemHarness h;
        h.enableCaches(0x00u, 0x01u, 0xFFu);  // I cacheable/enabled, C off, c3 all set.
        h.poke32(kICacheA, armMovImm(0u, 7u));

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 0u);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x55555555u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x55555555u);
        DUET_CHECK(observedData(h).size() == 1u);  // c3 alone does not cache data.
        h.bus.clear();
        const std::uint32_t value = cachedLoad(h, kDCacheA);
        DUET_CHECK(value == 0x55555555u);
        DUET_CHECK(observedData(h).size() == 1u);
    }

    // C-4: c2/c3 bits are indexed by the protection region that matches the
    // address (the highest-numbered enabled region wins), not by a fixed
    // address area. Region 0 covers 4 GiB; region 7 shadows the ARM9 BIOS.
    {
        SystemHarness h;
        h.bios9Word(0x0000u, armMovImm(0u, 11u));  // 0xFFFF0000: MOV R0, #11
        h.bios9Word(0x0004u, armMovImm(0u, 12u));  // 0xFFFF0004: MOV R0, #12
        h.bios9Word(0x0100u, 0xCAFE0001u);
        h.bios9Word(0x0104u, 0xCAFE0002u);
        DUET_CHECK(h.loadBios9());

        // Region 7 = 0xFFFF0000, 64 KiB (n = 15); region 0 = full 4 GiB.
        DUET_CHECK(h.mcr(6u, 7u, 0u, 0xFFFF0000u | (15u << 1u) | 1u));
        h.fullRegion0();
        h.setC2(0x01u, 0x01u);  // Only bit 0 (region 0) is cacheable.
        h.setC3(0x00u);
        h.setC1(kC1M | kC1C | kC1I | kC1V | kC1RR);

        // Main RAM matches region 0: cacheable.
        h.poke32(kDCacheA, 0x10101010u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x10101010u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x10101010u);
        DUET_CHECK(observedData(h).empty());

        // BIOS addresses match region 7, whose c2 bit (bit 7) is clear, so
        // neither fetches nor data accesses cache despite region 0's bit.
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0000u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 11u);
        DUET_CHECK(h.observedFetches() == 1u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0004u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 12u);
        DUET_CHECK(h.observedFetches() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0xFFFF0100u) == 0xCAFE0001u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0xFFFF0104u) == 0xCAFE0002u);
        DUET_CHECK(observedData(h).size() == 1u);

        // Set bit 7 (region 7) and clear bit 0 (region 0): the BIOS window
        // becomes cacheable and main RAM stops being cacheable.
        h.setC2(0x80u, 0x80u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0000u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 11u);
        DUET_CHECK(h.observedFetches() == 8u);  // I-side line fill from the BIOS.
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0004u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 12u);
        DUET_CHECK(h.observedFetches() == 0u);
        // The data side uses the same region bit and caches the BIOS reads.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0xFFFF0100u) == 0xCAFE0001u);
        DUET_CHECK(observedData(h).size() == 8u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0xFFFF0104u) == 0xCAFE0002u);
        DUET_CHECK(observedData(h).empty());
        // Main RAM is now uncached.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x10101010u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x10101010u);
        DUET_CHECK(observedData(h).size() == 1u);
        // Clearing bit 7 makes BIOS accesses reach the bus again.
        h.setC2(0x00u, 0x00u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0000u) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 1u);
    }

    // C-4: a higher-numbered region shadows a lower one. Region 6 covers
    // 0x02100000-0x02107FFF (32 KiB, n = 14) and shadows region 0 there.
    {
        SystemHarness h;
        DUET_CHECK(h.mcr(6u, 6u, 0u, 0x02100000u | (14u << 1u) | 1u));
        h.fullRegion0();
        h.setC2(0x01u, 0x00u);  // Only region 0's bit: region 6 addresses are uncached.
        h.setC3(0x00u);
        h.setC1(kC1M | kC1C | kC1V | kC1RR);
        h.poke32(kDCacheA, 0xAAAA0001u);
        h.poke32(0x02110000u, 0xAAAA0002u);

        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0xAAAA0001u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0xAAAA0001u);
        DUET_CHECK(observedData(h).size() == 1u);  // Region 6: still uncached.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0x02110000u) == 0xAAAA0002u);
        DUET_CHECK(observedData(h).size() == 8u);  // Region 0: cached.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0x02110000u) == 0xAAAA0002u);
        DUET_CHECK(observedData(h).empty());

        // Give region 6 the cacheable bit instead: now only its range caches.
        h.setC2(0x40u, 0x00u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0xAAAA0001u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0xAAAA0001u);
        DUET_CHECK(observedData(h).empty());
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, 0x02110000u) == 0xAAAA0002u);
        DUET_CHECK(observedData(h).size() == 1u);  // Region 0 bit clear: uncached.
    }

    // C-5: clearing the region's cacheable bit sends the next access to the
    // bus even though a line is resident; while uncached nothing hits or is
    // allocated. Restoring the bit exposes the still-resident line.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        h.poke32(kDCacheA, 0x77777777u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x77777777u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x77777777u);
        DUET_CHECK(observedData(h).empty());
        h.setC2(0x00u, 0x00u);  // Not cacheable any more.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x77777777u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x77777777u);
        DUET_CHECK(observedData(h).size() == 1u);
        // A store while uncached goes straight to memory.
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x88888888u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x88888888u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.setC2(0x01u, 0x00u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x77777777u);  // Resident stale line.
        DUET_CHECK(observedData(h).empty());
    }

    // C-18: cache lines belong to the ARM9. ARM7 reads, writes and fetches
    // always go to memory and never hit or allocate ARM9 lines.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);  // Write-back.
        h.arm7Write32(kDCacheA, 0x11111111u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        h.arm7Write32(kDCacheA, 0x22222222u);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x22222222u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // ARM9 hit: stale value.
        DUET_CHECK(observedData(h).empty());

        h.arm7Write32(0x02200000u, armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
        Cpu arm7(kArm7);
        arm7.setPc(0x02200000u);
        arm7.setReg(1u, kDCacheA);
        arm7.setReg(0u, 0u);
        DUET_CHECK(arm7.step(h.bus) == StepResult::Ok);
        DUET_CHECK(arm7.reg(0u) == 0x22222222u);  // ARM7 sees memory, not the cache.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(observedData(h).empty());  // The ARM7 run did not disturb the line.
    }
}

void testCacheWritePolicy() {
    // C-6: the (c2.C, c3.B) pair selects uncached, write-through and
    // write-back behaviour for data accesses.
    // (C=0, B=0) and (C=0, B=1): uncached.
    for (const std::uint32_t bufferable : {0x00u, 0x01u}) {
        SystemHarness h;
        h.enableCaches(0x00u, 0x00u, bufferable);  // c1.C not set.
        h.poke32(kDCacheA, 0x11111111u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x22222222u);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x22222222u);
        DUET_CHECK(observedData(h).size() == 1u);
    }

    // (C=1, B=0): write-through. Loads allocate; stores update the cache
    // line and memory together; lines never become dirty, so a clean by MVA
    // writes nothing.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        h.poke32(kDCacheA, 0x11111111u);
        h.poke32(kDCacheA + 4u, 0x44444444u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Fill.
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);
        const std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 1u);
        if (data.size() == 1u) {
            DUET_CHECK(data[0].kind == SpyAccess::Kind::Write32);
            DUET_CHECK(data[0].address == kDCacheA);
            DUET_CHECK(data[0].value == 0x22222222u);
        }
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x22222222u);  // Memory updated now.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x22222222u);  // Hit, updated word.
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u) == 0x44444444u);
        DUET_CHECK(observedData(h).empty());
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA));  // Clean by MVA: nothing dirty.
        DUET_CHECK(observedData(h).empty());
    }

    // (C=1, B=1): write-back. Stores update only the cached line; memory
    // keeps the old value until a clean or eviction writes the line back.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        h.poke32(kDCacheA, 0x11111111u);
        h.poke32(kDCacheA + 4u, 0x44444444u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Fill.
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());  // No bus write.
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);  // Memory still old.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x22222222u);  // Hit: new value.
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u) == 0x44444444u);
        DUET_CHECK(observedData(h).empty());
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA));
        const std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < data.size(); ++word) {
            DUET_CHECK(data[word].kind == SpyAccess::Kind::Write32);
            DUET_CHECK(data[word].address == kDCacheA + word * 4u);
            DUET_CHECK(data[word].ok);
        }
        if (data.size() == 8u) {
            DUET_CHECK(data[0].value == 0x22222222u);
            DUET_CHECK(data[1].value == 0x44444444u);
        }
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x22222222u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0x44444444u);
    }

    // C-8: a store miss in write-back mode does not allocate. The store
    // goes to memory directly and the next load is still a miss (fill).
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        h.poke32(kDCacheA, 0x11111111u);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x33333333u) == StepResult::Ok);
        const std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 1u);
        if (data.size() == 1u) {
            DUET_CHECK(data[0].kind == SpyAccess::Kind::Write32);
            DUET_CHECK(data[0].address == kDCacheA);
            DUET_CHECK(data[0].value == 0x33333333u);
        }
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x33333333u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x33333333u);
        DUET_CHECK(observedData(h).size() == 8u);  // Still a miss: 8-read fill.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x33333333u);
        DUET_CHECK(observedData(h).empty());
    }
}

void testCacheReplacementAndTags() {
    // C-9/C-10/C-11/C-14: four ways per set, round-robin victim pointer
    // that advances only on allocation. Five distinct tags in one set evict
    // exactly the oldest line; other sets are untouched.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);  // Write-through; RR is set by the harness.
        for (std::uint32_t tag = 0u; tag < 5u; ++tag) {
            fillLinePattern(h, kDCacheA + tag * kDCacheStride, 0x10000000u * tag);
        }
        h.poke32(kDCacheA, 0xDEAD0001u);  // Tag 0: word 0 differs.
        h.poke32(kDCacheA + 8u, 0xDEAD0002u);

        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            h.bus.clear();
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride) ==
                       (tag == 0u ? 0xDEAD0001u : 0x10000000u * tag));
            DUET_CHECK(observedData(h).size() == 8u);  // Each tag fills its own line.
        }
        // All four resident lines hit, including the untouched words.
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            h.bus.clear();
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride + 8u) ==
                       (tag == 0u ? 0xDEAD0002u : 0x10000000u * tag + 2u));
            DUET_CHECK(observedData(h).empty());
        }

        // A fifth tag in the same set evicts tag 0 (the oldest allocation).
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u * kDCacheStride) == 0x40000000u);
        DUET_CHECK(observedData(h).size() == 8u);
        for (std::uint32_t tag = 1u; tag < 5u; ++tag) {
            h.bus.clear();
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride) == 0x10000000u * tag);
            DUET_CHECK(observedData(h).empty());
        }
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0xDEAD0001u);  // Tag 0 misses: 8 reads.
        DUET_CHECK(observedData(h).size() == 8u);

        // C-10: lines with the same tag in different sets (consecutive
        // lines at +0x00, +0x20, +0x40, +0x60) do not evict each other.
        SystemHarness h2;
        enableDataCache(h2, 0x00u);
        for (std::uint32_t line = 0u; line < 6u; ++line) {
            h2.poke32(0x02200000u + line * 0x20u, 0x60000000u + line);
        }
        for (std::uint32_t line = 0u; line < 6u; ++line) {
            h2.bus.clear();
            DUET_CHECK(cachedLoad(h2, 0x02200000u + line * 0x20u) == 0x60000000u + line);
            DUET_CHECK(observedData(h2).size() == 8u);
        }
        for (std::uint32_t line = 0u; line < 6u; ++line) {
            h2.bus.clear();
            DUET_CHECK(cachedLoad(h2, 0x02200000u + line * 0x20u) == 0x60000000u + line);
            DUET_CHECK(observedData(h2).empty());
        }
    }

    // C-9: the same conflict behaviour on the I-cache (64 sets, 8 KiB store).
    // Also C-15: eviction happens without any c7 operation, so a
    // behind-the-back modification of the evicted line becomes visible.
    {
        SystemHarness h;
        enableInstructionCache(h);
        for (std::uint32_t tag = 0u; tag < 5u; ++tag) {
            h.poke32(kICacheA + tag * kICacheStride, armMovImm(0u, tag + 1u));
        }
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            h.bus.clear();
            DUET_CHECK(h.stepArm(kICacheA + tag * kICacheStride) == StepResult::Ok);
            DUET_CHECK(h.cpu.reg(0u) == tag + 1u);
            DUET_CHECK(h.observedFetches() == 8u);
        }
        // Patch the oldest line in memory while it is still cached.
        h.poke32(kICacheA, armMovImm(0u, 99u));
        for (std::uint32_t tag = 1u; tag < 4u; ++tag) {
            h.bus.clear();
            DUET_CHECK(h.stepArm(kICacheA + tag * kICacheStride) == StepResult::Ok);
            DUET_CHECK(h.cpu.reg(0u) == tag + 1u);
            DUET_CHECK(h.observedFetches() == 0u);  // Hits.
        }
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);  // Still the old cached instruction.
        DUET_CHECK(h.observedFetches() == 0u);

        // A fifth tag in the set evicts tag 0.
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 4u * kICacheStride) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.observedFetches() == 8u);
        for (std::uint32_t tag = 1u; tag < 5u; ++tag) {
            h.bus.clear();
            DUET_CHECK(h.stepArm(kICacheA + tag * kICacheStride) == StepResult::Ok);
            DUET_CHECK(h.observedFetches() == 0u);
        }
        // Tag 0 is gone: the next fetch fills again and runs the patched word.
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 99u);
        DUET_CHECK(h.observedFetches() == 8u);

        // The last I-set (63) behaves the same: 0x020007E0 is I-set 63.
        constexpr std::uint32_t kLastSet = 0x020007E0u;
        SystemHarness h2;
        enableInstructionCache(h2);
        for (std::uint32_t tag = 0u; tag < 5u; ++tag) {
            h2.poke32(kLastSet + tag * kICacheStride, armMovImm(0u, 20u + tag));
        }
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            DUET_CHECK(h2.stepArm(kLastSet + tag * kICacheStride) == StepResult::Ok);
        }
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            h2.bus.clear();
            DUET_CHECK(h2.stepArm(kLastSet + tag * kICacheStride) == StepResult::Ok);
            DUET_CHECK(h2.cpu.reg(0u) == 20u + tag);
            DUET_CHECK(h2.observedFetches() == 0u);
        }
        // The fifth tag evicts tag 0; tags 1..4 stay resident, so tag 1
        // still hits before tag 0 has to be refilled.
        h2.bus.clear();
        DUET_CHECK(h2.stepArm(kLastSet + 4u * kICacheStride) == StepResult::Ok);
        DUET_CHECK(h2.observedFetches() == 8u);
        h2.bus.clear();
        DUET_CHECK(h2.stepArm(kLastSet + kICacheStride) == StepResult::Ok);  // Tag 1 hits.
        DUET_CHECK(h2.observedFetches() == 0u);
        h2.bus.clear();
        DUET_CHECK(h2.stepArm(kLastSet) == StepResult::Ok);  // Tag 0 misses.
        DUET_CHECK(h2.observedFetches() == 8u);
    }

    // C-13: evicting a dirty write-back line writes the whole line back to
    // its own address; clean victims cost no bus writes; a dirty line in a
    // different set is not touched.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);  // Write-back.
        for (std::uint32_t tag = 0u; tag < 5u; ++tag) {
            fillLinePattern(h, kDCacheA + tag * kDCacheStride, 0x30000000u + tag * 0x100u);
        }
        constexpr std::uint32_t kOtherSet = 0x021000C0u;  // D-set 6, tag 0x8400.
        h.poke32(kOtherSet, 0x0D0D0D0Du);

        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride) ==
                       0x30000000u + tag * 0x100u);
        }
        // Dirty tag 0 (word at +8) and the other-set line (word at +0).
        DUET_CHECK(armStoreWord(h, kDCacheA + 8u, 0xDEAD0001u) == StepResult::Ok);
        DUET_CHECK(cachedLoad(h, kOtherSet) == 0x0D0D0D0Du);
        DUET_CHECK(armStoreWord(h, kOtherSet, 0x0E0E0E0Eu) == StepResult::Ok);

        // Fill tag 4: tag 0 is evicted and written back.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u * kDCacheStride) == 0x30000400u);
        std::vector<SpyAccess> log = observedData(h);
        DUET_CHECK(log.size() == 16u);
        if (log.size() == 16u) {
            for (std::uint32_t word = 0u; word < 8u; ++word) {
                DUET_CHECK(log[word].kind == SpyAccess::Kind::Read32);
                DUET_CHECK(log[word].address == kDCacheA + 4u * kDCacheStride + word * 4u);
                DUET_CHECK(log[8u + word].kind == SpyAccess::Kind::Write32);
                DUET_CHECK(log[8u + word].address == kDCacheA + word * 4u);
                DUET_CHECK(log[8u + word].ok);
                const std::uint32_t expected = (word == 2u) ? 0xDEAD0001u : (0x30000000u + word);
                DUET_CHECK(log[8u + word].value == expected);
            }
        }
        // ARM7 sees the written-back line and the untouched tag 4 in memory.
        for (std::uint32_t word = 0u; word < 8u; ++word) {
            const std::uint32_t expected = (word == 2u) ? 0xDEAD0001u : (0x30000000u + word);
            DUET_CHECK(h.arm7Read32(kDCacheA + word * 4u) == expected);
        }
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u * kDCacheStride) == 0x30000400u);

        // Tags 1..4 are still resident; the other-set dirty line was not
        // written back (ARM7 still sees its old memory value).
        for (std::uint32_t tag = 1u; tag < 5u; ++tag) {
            h.bus.clear();
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride) ==
                       0x30000000u + tag * 0x100u);
            DUET_CHECK(observedData(h).empty());
        }
        DUET_CHECK(h.arm7Read32(kOtherSet) == 0x0D0D0D0Du);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kOtherSet) == 0x0E0E0E0Eu);  // Still cached & dirty.
        DUET_CHECK(observedData(h).empty());

        // Refilling tag 0 (a miss) evicts the clean tag 1: the fill is 8
        // reads and no write-back happens.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 8u) == 0xDEAD0001u);
        log = observedData(h);
        DUET_CHECK(log.size() == 8u);
        for (const SpyAccess& access : log) {
            DUET_CHECK(access.kind == SpyAccess::Kind::Read32);
        }
        DUET_CHECK(h.arm7Read32(kDCacheA + kDCacheStride) == 0x30000100u);
    }

    // C-12: main-RAM mirrors are distinct MVAs. A dirty line at one mirror
    // does not make another mirror coherent.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);  // Write-back.
        constexpr std::uint32_t kMirror = 0x025000A0u;  // Mirror of kDCacheA.
        h.arm7Write32(kDCacheA, 0x11111111u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Fill at kDCacheA.
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x99999999u) == StepResult::Ok);  // Dirty.
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);

        // The mirror is a different tag: it misses and reads stale memory.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kMirror) == 0x11111111u);
        DUET_CHECK(observedData(h).size() == 8u);

        // Cleaning the first line updates memory; the mirror's own cached
        // line is still stale until it is invalidated.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA));
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x99999999u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kMirror) == 0x11111111u);
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.mcr(7u, 6u, 1u, kMirror));  // Invalidate the mirror line only.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kMirror) == 0x99999999u);
        DUET_CHECK(observedData(h).size() == 8u);
    }
}

// ---------------------------------------------------------------------------
// Area C, part 2: narrow stores, unaligned hits, and c7 maintenance.
// ---------------------------------------------------------------------------

void testCacheNarrowStoresAndRotation() {
    // C-16: write-through. A byte store into a cached line merges into the
    // word and memory immediately; a halfword store at the very end of the
    // line updates that line, not the next one.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        fillLinePattern(h, kDCacheA, 0x90000000u);
        h.poke32(kDCacheA + 0x20u, 0x21212121u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);

        h.bus.clear();
        DUET_CHECK(armStoreByte(h, kDCacheA + 5u, 0xABu) == StepResult::Ok);
        std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 1u);
        if (data.size() == 1u) {
            DUET_CHECK(data[0].kind == SpyAccess::Kind::Write8);
            DUET_CHECK(data[0].address == kDCacheA + 5u);
            DUET_CHECK(data[0].value == 0xABu);
        }
        DUET_CHECK(h.peek32(kDCacheA + 4u) == 0x9000AB01u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u) == 0x9000AB01u);
        DUET_CHECK(observedData(h).empty());

        h.bus.clear();
        DUET_CHECK(armStoreHalf(h, kDCacheA + 0x1Eu, 0xCDEFu) == StepResult::Ok);
        data = observedData(h);
        DUET_CHECK(data.size() == 1u);
        if (data.size() == 1u) {
            DUET_CHECK(data[0].kind == SpyAccess::Kind::Write16);
            DUET_CHECK(data[0].address == kDCacheA + 0x1Eu);
            DUET_CHECK(data[0].value == 0xCDEFu);
        }
        DUET_CHECK(h.peek32(kDCacheA + 0x1Cu) == 0xCDEF0007u);
        DUET_CHECK(h.peek32(kDCacheA + 0x20u) == 0x21212121u);  // Next line untouched.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 0x1Cu) == 0xCDEF0007u);
        DUET_CHECK(observedData(h).empty());  // Still the same line.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 0x20u) == 0x21212121u);  // Other line misses.
        DUET_CHECK(observedData(h).size() == 8u);
    }

    // C-16: write-back. Narrow stores update only the cached line; memory
    // keeps the old words until the line is cleaned, then shows merged bytes.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        fillLinePattern(h, kDCacheA, 0x90000000u);
        h.poke32(kDCacheA + 0x20u, 0x21212121u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);

        h.bus.clear();
        DUET_CHECK(armStoreByte(h, kDCacheA + 5u, 0xABu) == StepResult::Ok);
        DUET_CHECK(armStoreHalf(h, kDCacheA + 0x1Eu, 0xCDEFu) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());  // No bus traffic at all.
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0x90000001u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 0x1Cu) == 0x90000007u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 0x20u) == 0x21212121u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u) == 0x9000AB01u);
        DUET_CHECK(cachedLoad(h, kDCacheA + 0x1Cu) == 0xCDEF0007u);
        DUET_CHECK(observedData(h).empty());  // Hits see the merged words.

        // Cleaning by any offset within the line writes the merged words back.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA + 0x1Eu));
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0x9000AB01u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 0x1Cu) == 0xCDEF0007u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 0x20u) == 0x21212121u);  // Next line never written.
    }

    // C-17: an unaligned ARM word load that hits a cached line rotates the
    // cached word with the same rule as an uncached load.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        fillLinePattern(h, kDCacheA, 0x90000000u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);
        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, kDCacheA + 1u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00900000u);
        DUET_CHECK(armLoadWord(h, kDCacheA + 2u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00009000u);
        DUET_CHECK(armLoadWord(h, kDCacheA + 3u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00000090u);
        DUET_CHECK(armLoadWord(h, kDCacheA + 5u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x01900000u);  // Word 1 (0x90000001) rotated right by 8.
        DUET_CHECK(observedData(h).empty());

        // Same values with the cache off (plain memory path).
        SystemHarness uncached;
        fillLinePattern(uncached, kDCacheA, 0x90000000u);
        DUET_CHECK(armLoadWord(uncached, kDCacheA + 1u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x00900000u);
        DUET_CHECK(armLoadWord(uncached, kDCacheA + 5u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x01900000u);
        DUET_CHECK(observedData(uncached).size() == 2u);
    }
}

void testCacheMaintenanceInvalidate() {
    // C-19: I invalidation by MVA hits the whole line for any offset inside
    // it and leaves other tags in the same set alone.
    {
        SystemHarness h;
        enableInstructionCache(h);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        h.poke32(kICacheA + kICacheStride, armMovImm(0u, 2u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);                  // Fill tag 0.
        DUET_CHECK(h.stepArm(kICacheA + kICacheStride) == StepResult::Ok);  // Fill tag 1.
        for (const std::uint32_t offset : {0u, 4u, 28u}) {
            h.bus.clear();
            DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
            DUET_CHECK(h.observedFetches() == 0u);  // Still cached.
            DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA + offset));
            h.poke32(kICacheA, armMovImm(0u, 100u + offset));
            h.bus.clear();
            DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
            DUET_CHECK(h.cpu.reg(0u) == 100u + offset);
            DUET_CHECK(h.observedFetches() == 8u);  // Miss: refilled from memory.
            h.bus.clear();
            DUET_CHECK(h.stepArm(kICacheA + kICacheStride) == StepResult::Ok);  // Tag 1 still cached.
            DUET_CHECK(h.cpu.reg(0u) == 2u);
            DUET_CHECK(h.observedFetches() == 0u);
        }
    }

    // C-20: I invalidate all drops every I line (several sets and ways) and
    // leaves the D cache, including a dirty line, untouched.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x01u);  // Both caches, write-back.
        h.poke32(kICacheA + 0x000u, armMovImm(0u, 1u));  // Set 16, tag 0.
        h.poke32(kICacheA + 0x020u, armMovImm(0u, 2u));  // Set 17.
        h.poke32(kICacheA + kICacheStride, armMovImm(0u, 3u));  // Set 16, tag 1.
        h.poke32(kDCacheA, 0x11111111u);
        DUET_CHECK(h.stepArm(kICacheA + 0x000u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kICacheA + 0x020u) == StepResult::Ok);
        DUET_CHECK(h.stepArm(kICacheA + kICacheStride) == StepResult::Ok);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // D line filled.
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);  // Dirty.

        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 5u, 0u, 0u));  // I invalidate all.
        DUET_CHECK(observedData(h).empty());  // No D write-back.
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);  // D line still dirty.
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x000u) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x020u) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + kICacheStride) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 3u);
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x22222222u);  // D hit: still cached.
        DUET_CHECK(observedData(h).empty());
    }

    // C-21: I prefetch line (c7, c13, 1) fills the line from memory without
    // executing it; a later fetch hits and sees the prefetched content.
    {
        SystemHarness h;
        enableInstructionCache(h);
        h.poke32(kICacheA + 0u, armMovImm(0u, 5u));
        h.poke32(kICacheA + 4u, armMovImm(0u, 6u));
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 13u, 1u, kICacheA + 0x1Cu));  // Any offset in the line.
        std::vector<SpyAccess> log = h.observed();
        DUET_CHECK(log.size() == 8u);
        for (std::uint32_t word = 0u; word < 8u && word < log.size(); ++word) {
            DUET_CHECK(log[word].kind == SpyAccess::Kind::Fetch32);
            DUET_CHECK(log[word].address == kICacheA + word * 4u);
            DUET_CHECK(log[word].value == h.peek32(kICacheA + word * 4u));
            DUET_CHECK(log[word].ok);
        }
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.observedFetches() == 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 4u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 6u);
        DUET_CHECK(h.observedFetches() == 0u);

        // Prefetching a line that is already present does nothing.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 13u, 1u, kICacheA));
        DUET_CHECK(h.observed().empty());

        // The prefetch reads current memory, including ARM7-side patches.
        constexpr std::uint32_t kPrefetchLine = kICacheA + 0x20u;  // Set 17.
        h.arm7Write32(kPrefetchLine, armMovImm(0u, 77u));
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 13u, 1u, kPrefetchLine));
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kPrefetchLine) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 77u);
        DUET_CHECK(h.observedFetches() == 0u);

        // Non-cacheable address: the prefetch is a no-op (no bus access).
        h.setC2(0x00u, 0x00u);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 13u, 1u, kICacheA + 0x40u));
        DUET_CHECK(h.observed().empty());
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x40u) == StepResult::Ok);  // Uncached: 1 fetch.
        DUET_CHECK(h.observedFetches() == 1u);

        // Disabled I-cache: the prefetch is a no-op even for a cacheable address.
        h.setC2(0x00u, 0x01u);
        h.removeC1(kC1I);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 13u, 1u, kICacheA + 0x60u));
        DUET_CHECK(h.observed().empty());
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x60u) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 1u);
    }

    // C-22: D clean line by MVA writes a dirty line back but keeps it cached;
    // cleaning a clean line causes no bus writes.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);  // Write-back.
        fillLinePattern(h, kDCacheA, 0x90000000u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);
        DUET_CHECK(armStoreWord(h, kDCacheA + 8u, 0xDEAD0001u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kDCacheA + 8u) == 0x90000002u);  // Memory still old.

        for (const std::uint32_t offset : {0u, 4u, 28u}) {
            h.bus.clear();
            DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA + offset));  // Clean by MVA.
            const std::vector<SpyAccess> data = observedData(h);
            if (offset == 0u) {
                DUET_CHECK(data.size() == 8u);
                for (std::uint32_t word = 0u; word < 8u && word < data.size(); ++word) {
                    DUET_CHECK(data[word].kind == SpyAccess::Kind::Write32);
                    DUET_CHECK(data[word].address == kDCacheA + word * 4u);
                    DUET_CHECK(data[word].ok);
                    const std::uint32_t expected =
                        (word == 2u) ? 0xDEAD0001u : (0x90000000u + word);
                    DUET_CHECK(data[word].value == expected);
                }
            } else {
                DUET_CHECK(data.empty());  // Already clean: nothing to write.
            }
            DUET_CHECK(h.arm7Read32(kDCacheA + 8u) == 0xDEAD0001u);
            if (offset == 0u) {
                DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0x90000001u);  // Neighbours intact.
            }
        }

        // The line is still cached: a behind-the-back memory change is not
        // seen, and the read hits without bus traffic.
        h.arm7Write32(kDCacheA + 8u, 0x55555555u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 8u) == 0xDEAD0001u);
        DUET_CHECK(observedData(h).empty());
    }

    // C-23: D clean+invalidate by MVA writes the line back and removes it.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        fillLinePattern(h, kDCacheA, 0x90000000u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);
        DUET_CHECK(armStoreWord(h, kDCacheA + 8u, 0xDEAD0001u) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 14u, 1u, kDCacheA + 12u));
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 8u) == 0xDEAD0001u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0x90000001u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 8u) == 0xDEAD0001u);
        DUET_CHECK(observedData(h).size() == 8u);  // Miss: refilled.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 4u) == 0x90000001u);
        DUET_CHECK(observedData(h).empty());  // Refilled line hits.
    }

    // C-24: D invalidate line on a dirty line discards the data: no write-back,
    // next read misses and returns the old memory value.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        fillLinePattern(h, kDCacheA, 0x90000000u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x90000000u);
        DUET_CHECK(armStoreWord(h, kDCacheA + 8u, 0xDEAD0001u) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 6u, 1u, kDCacheA + 0x1Cu));
        DUET_CHECK(observedData(h).empty());  // No bus write.
        DUET_CHECK(h.arm7Read32(kDCacheA + 8u) == 0x90000002u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + 8u) == 0x90000002u);
        DUET_CHECK(observedData(h).size() == 8u);
    }

    // C-25: D invalidate all on dirty lines (different sets) writes nothing.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        constexpr std::uint32_t kSecond = 0x021000C0u;  // Set 6.
        h.poke32(kDCacheA, 0x11111111u);
        h.poke32(kSecond, 0x22222222u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(cachedLoad(h, kSecond) == 0x22222222u);
        DUET_CHECK(armStoreWord(h, kDCacheA, 0xAAAAAAAAu) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, kDCacheA + 4u, 0xBBBBBBBBu) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 6u, 0u, 0u));
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);
        DUET_CHECK(h.arm7Read32(kDCacheA + 4u) == 0u);  // Never written to memory.
        DUET_CHECK(h.arm7Read32(kSecond) == 0x22222222u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(observedData(h).size() == 8u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kSecond) == 0x22222222u);
        DUET_CHECK(observedData(h).size() == 8u);
    }

    // C-26: invalidating a clean line removes it; another tag in the same set
    // and a line in another set stay resident.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        constexpr std::uint32_t kSameSetOtherTag = kDCacheA + kDCacheStride;  // Set 5, tag 1.
        constexpr std::uint32_t kOtherSet = 0x021000C0u;                      // Set 6.
        h.poke32(kDCacheA, 0x11111111u);
        h.poke32(kSameSetOtherTag, 0x22222222u);
        h.poke32(kOtherSet, 0x33333333u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(cachedLoad(h, kSameSetOtherTag) == 0x22222222u);
        DUET_CHECK(cachedLoad(h, kOtherSet) == 0x33333333u);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 6u, 1u, kDCacheA));
        DUET_CHECK(observedData(h).empty());
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Miss.
        DUET_CHECK(observedData(h).size() == 8u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kSameSetOtherTag) == 0x22222222u);  // Hit.
        DUET_CHECK(cachedLoad(h, kOtherSet) == 0x33333333u);         // Hit.
        DUET_CHECK(observedData(h).empty());
    }

    // C-27: clean/invalidate on an address whose line is not present touches
    // no bus state and leaves resident lines alone.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        constexpr std::uint32_t kAbsentSameSet = kDCacheA + kDCacheStride;  // Set 5, tag 1.
        h.poke32(kDCacheA, 0x11111111u);
        h.poke32(kAbsentSameSet, 0x22222222u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kAbsentSameSet));  // Clean absent line.
        DUET_CHECK(h.mcr(7u, 14u, 1u, kAbsentSameSet));  // Clean+inv absent line.
        DUET_CHECK(h.mcr(7u, 6u, 1u, kAbsentSameSet));   // Inv absent line (same set).
        DUET_CHECK(h.mcr(7u, 10u, 2u, 0u));              // Clean set 0 way 0 (empty).
        DUET_CHECK(h.mcr(7u, 14u, 2u, 0u));              // Clean+inv set/way (empty).
        DUET_CHECK(h.mcr(7u, 6u, 0u, 0u));               // Inv all (clean cache).
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);
        DUET_CHECK(h.arm7Read32(kAbsentSameSet) == 0x22222222u);
    }

    // C-30: unsupported c7 operations are refused with no state change, and a
    // pending dirty line is neither written back nor invalidated.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        h.poke32(kDCacheA, 0x11111111u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);
        const std::uint32_t refused[][3] = {
            {7u, 7u, 0u},  {10u, 10u, 0u}, {14u, 14u, 0u}, {5u, 5u, 2u}, {6u, 6u, 2u},
            {10u, 10u, 3u}, {11u, 11u, 0u}, {13u, 13u, 0u}, {14u, 14u, 3u}, {5u, 5u, 4u},
        };
        for (const auto& op : refused) {
            h.bus.clear();
            DUET_CHECK(h.cp(mcrP15(kCp, op[0], op[1], op[2]), kDCacheA) ==
                       StepResult::Unimplemented);
            DUET_CHECK(observedData(h).empty());
        }
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);  // Still dirty.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x22222222u);  // Still cached.
        DUET_CHECK(observedData(h).empty());

        // The documented no-op operations are accepted.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 4u, 0u));  // Drain write buffer.
        DUET_CHECK(h.mcr(7u, 0u, 4u, 0u));   // Wait for interrupt.
        DUET_CHECK(h.mcr(15u, 8u, 2u, 0u));  // Legacy WFI alias.
        DUET_CHECK(observedData(h).empty());
    }
}

void testCacheMaintenanceSetWay() {
    // C-28/C-29: D-cache clean and clean+invalidate by set/way. Ways are
    // allocated round-robin per set, so the four tags of set 5 occupy ways
    // 0..3 in fill order. The operand is (way << 30) | (set << 5); other bits
    // (e.g. bit 10 for the D side, bit 13) are ignored.
    for (std::uint32_t way = 0u; way < 4u; ++way) {
        constexpr std::uint32_t kSet = 5u;
        const std::uint32_t operand = (way << 30) | (kSet << 5);
        const std::uint32_t otherWay = (way + 1u) & 3u;

        // A wrong way selects another dirty line of the same set and cleans
        // only that line; the intended line stays dirty.
        {
            SystemHarness hw;
            enableDataCache(hw, 0x01u);
            for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
                hw.arm7Write32(kDCacheA + tag * kDCacheStride, 0x50000000u + tag);
            }
            for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
                DUET_CHECK(cachedLoad(hw, kDCacheA + tag * kDCacheStride) ==
                           0x50000000u + tag);
                DUET_CHECK(armStoreWord(hw, kDCacheA + tag * kDCacheStride + 4u,
                                        0xD0000000u + tag) == StepResult::Ok);
            }
            hw.bus.clear();
            DUET_CHECK(hw.mcr(7u, 10u, 2u, (otherWay << 30) | (kSet << 5)));
            const std::vector<SpyAccess> data = observedData(hw);
            DUET_CHECK(data.size() == 8u);
            if (data.size() == 8u) {
                for (std::uint32_t word = 0u; word < 8u; ++word) {
                    DUET_CHECK(data[word].kind == SpyAccess::Kind::Write32);
                    DUET_CHECK(data[word].address ==
                               kDCacheA + otherWay * kDCacheStride + word * 4u);
                }
                DUET_CHECK(data[1u].value == 0xD0000000u + otherWay);
            }
            DUET_CHECK(hw.arm7Read32(kDCacheA + otherWay * kDCacheStride + 4u) ==
                       0xD0000000u + otherWay);
            DUET_CHECK(hw.arm7Read32(kDCacheA + way * kDCacheStride + 4u) == 0u);  // Still dirty.
        }

        SystemHarness h;
        enableDataCache(h, 0x01u);
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            fillLinePattern(h, kDCacheA + tag * kDCacheStride, 0x30000000u + tag * 0x100u);
        }
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride) ==
                       0x30000000u + tag * 0x100u);
            DUET_CHECK(armStoreWord(h, kDCacheA + tag * kDCacheStride + 4u,
                                    0xD0000000u + tag) == StepResult::Ok);
        }

        // A wrong set (6) has no such line: nothing happens.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 2u, (way << 30) | ((kSet + 1u) << 5)));
        DUET_CHECK(observedData(h).empty());
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            DUET_CHECK(h.arm7Read32(kDCacheA + tag * kDCacheStride + 4u) ==
                       0x30000001u + tag * 0x100u);
        }

        // Correct operand with extra out-of-range bits set still selects the
        // same way/set: clean writes back exactly that line and keeps it cached.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 2u, operand | (1u << 13) | (1u << 10) | 0x1Fu));
        std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 8u);
        if (data.size() == 8u) {
            for (std::uint32_t word = 0u; word < 8u; ++word) {
                DUET_CHECK(data[word].kind == SpyAccess::Kind::Write32);
                DUET_CHECK(data[word].address == kDCacheA + way * kDCacheStride + word * 4u);
                DUET_CHECK(data[word].ok);
            }
            DUET_CHECK(data[1u].value == 0xD0000000u + way);
        }
        DUET_CHECK(h.arm7Read32(kDCacheA + way * kDCacheStride + 4u) == 0xD0000000u + way);
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            if (tag != way) {
                DUET_CHECK(h.arm7Read32(kDCacheA + tag * kDCacheStride + 4u) ==
                           0x30000001u + tag * 0x100u);
            }
        }
        // The cleaned line is still cached.
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + way * kDCacheStride + 4u) == 0xD0000000u + way);
        DUET_CHECK(observedData(h).empty());

        // Clean+invalidate by set/way: memory updated, then the line misses.
        DUET_CHECK(armStoreWord(h, kDCacheA + way * kDCacheStride + 8u,
                                0xE0000000u + way) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 14u, 2u, operand));
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kDCacheA + way * kDCacheStride + 8u) == 0xE0000000u + way);

        // The other three lines are still resident (checked before the
        // invalidated line is touched again).
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            if (tag == way) {
                continue;
            }
            h.bus.clear();
            DUET_CHECK(cachedLoad(h, kDCacheA + tag * kDCacheStride + 4u) ==
                       0xD0000000u + tag);
            DUET_CHECK(observedData(h).empty());
        }

        // Touching the invalidated line misses and refills it. The per-set
        // victim pointer is back at way 0; for way 0 that slot is the
        // invalid line itself (8 fill reads), for the other ways it still
        // holds the dirty tag-0 line (8 clean writes, then 8 fill reads).
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA + way * kDCacheStride + 8u) == 0xE0000000u + way);
        const std::vector<SpyAccess> refill = observedData(h);
        if (way == 0u) {
            DUET_CHECK(refill.size() == 8u);
            for (const SpyAccess& access : refill) {
                DUET_CHECK(access.kind == SpyAccess::Kind::Read32);
            }
        } else {
            DUET_CHECK(refill.size() == 16u);  // Evicted dirty line cleaned, then filled.
        }
    }

    // C-28: the last D set (31). 0x021003E0 is set 31, tag 0 of 0x02100000.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        constexpr std::uint32_t kLastSet = 0x021003E0u;
        constexpr std::uint32_t kSecondTag = kLastSet + kDCacheStride;  // Set 31, tag 1.
        h.poke32(kLastSet, 0x11111111u);
        h.arm7Write32(kSecondTag, 0x22222222u);
        DUET_CHECK(cachedLoad(h, kLastSet) == 0x11111111u);      // Way 0.
        DUET_CHECK(cachedLoad(h, kSecondTag) == 0x22222222u);    // Way 1.
        DUET_CHECK(armStoreWord(h, kLastSet + 4u, 0xAAAAAAA0u) == StepResult::Ok);  // Way 0 dirty.
        DUET_CHECK(armStoreWord(h, kSecondTag + 4u, 0xBBBBBBB1u) == StepResult::Ok);  // Way 1 dirty.

        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 2u, (0u << 30) | (30u << 5)));  // Wrong set (30).
        DUET_CHECK(h.mcr(7u, 10u, 2u, (1u << 30) | (31u << 5)));  // Way 1 of set 31.
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kSecondTag + 4u) == 0xBBBBBBB1u);
        DUET_CHECK(h.arm7Read32(kLastSet + 4u) == 0u);  // Way 0 still dirty, memory never written.

        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 14u, 2u, (0u << 30) | (31u << 5)));  // Way 0 of set 31.
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kLastSet + 4u) == 0xAAAAAAA0u);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kLastSet + 4u) == 0xAAAAAAA0u);
        DUET_CHECK(observedData(h).size() == 8u);  // Invalidated.
    }

    // C-28: the last D set with way 3 (0x02100FE0 is set 31, tag 3).
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        constexpr std::uint32_t kSet31 = 0x021003E0u;
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            h.arm7Write32(kSet31 + tag * kDCacheStride, 0x40000000u + tag);
        }
        for (std::uint32_t tag = 0u; tag < 4u; ++tag) {
            DUET_CHECK(cachedLoad(h, kSet31 + tag * kDCacheStride) == 0x40000000u + tag);
        }
        DUET_CHECK(armStoreWord(h, kSet31 + 3u * kDCacheStride + 0x1Cu, 0x3333FFFFu) ==
                   StepResult::Ok);  // Way 3 dirty.
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 2u, (3u << 30) | (31u << 5)));
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kSet31 + 3u * kDCacheStride + 0x1Cu) == 0x3333FFFFu);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kSet31 + 3u * kDCacheStride + 0x1Cu) == 0x3333FFFFu);
        DUET_CHECK(observedData(h).empty());  // Cleaned, still cached.
    }
}

void testCacheMaintenanceDisabledAndTcm() {
    // C-31: with the caches disabled all c7 operations are accepted as
    // no-ops (zero bus writes/reads).
    {
        SystemHarness h;  // Reset state: caches off, bitmaps clear.
        DUET_CHECK(h.mcr(7u, 5u, 0u, 0u));
        DUET_CHECK(h.mcr(7u, 5u, 1u, kDCacheA));
        DUET_CHECK(h.mcr(7u, 13u, 1u, kDCacheA));
        DUET_CHECK(h.mcr(7u, 6u, 0u, 0u));
        DUET_CHECK(h.mcr(7u, 6u, 1u, kDCacheA));
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA));
        DUET_CHECK(h.mcr(7u, 14u, 1u, kDCacheA));
        DUET_CHECK(h.mcr(7u, 10u, 2u, 0u));
        DUET_CHECK(h.mcr(7u, 14u, 2u, 0u));
        DUET_CHECK(h.mcr(7u, 10u, 4u, 0u));
        DUET_CHECK(h.mcr(7u, 0u, 4u, 0u));
        DUET_CHECK(h.mcr(15u, 8u, 2u, 0u));
        DUET_CHECK(observedData(h).empty());
    }

    // C-31: a dirty write-back line left behind when the D cache is disabled
    // is still cleaned by MVA while disabled.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        h.poke32(kDCacheA, 0x11111111u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x11111111u);

        h.removeC1(kC1C);  // Disable the D cache (c2/c3 bitmaps stay).
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Uncached: reads memory.
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA));  // Still writes the dirty line back.
        DUET_CHECK(observedData(h).size() == 8u);
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x22222222u);
    }

    // C-32: cache maintenance never reads or writes TCM, and TCM contents are
    // unchanged by every c7 operation.
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.enableCaches(0x01u, 0x01u, 0x01u);
        h.addC1(kC1ItcmEn | kC1DtcmEn);
        DUET_CHECK(armStoreWord(h, 0x00000100u, 0xA5A5A5A5u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C0100u, 0x5A5A5A5Au) == StepResult::Ok);

        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 5u, 0u, 0u));
        DUET_CHECK(h.mcr(7u, 6u, 0u, 0u));
        DUET_CHECK(h.mcr(7u, 5u, 1u, 0x00000100u));
        DUET_CHECK(h.mcr(7u, 6u, 1u, 0x027C0100u));  // Invalidates a D line.
        DUET_CHECK(h.mcr(7u, 10u, 1u, 0x00000100u));
        DUET_CHECK(h.mcr(7u, 14u, 1u, 0x027C0100u));
        DUET_CHECK(h.mcr(7u, 10u, 2u, 0u));
        DUET_CHECK(h.mcr(7u, 14u, 2u, 0u));
        DUET_CHECK(h.mcr(7u, 13u, 1u, 0x00000100u));
        DUET_CHECK(observedData(h).empty());

        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xA5A5A5A5u);
        DUET_CHECK(armLoadWord(h, 0x027C0100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x5A5A5A5Au);
        DUET_CHECK(observedData(h).empty());
    }
}

void testCacheDisableRetains() {
    // C-33: disabling a cache does not flush it. With the I cache off, fetches
    // go to memory; re-enabling it exposes the old cached instructions again.
    {
        SystemHarness h;
        enableInstructionCache(h);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 8u);

        h.poke32(kICacheA, armMovImm(0u, 2u));  // Behind-the-back patch.
        h.removeC1(kC1I);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 1u);  // Uncached fetch.

        h.addC1(kC1I);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);  // Old cached line is back.
        DUET_CHECK(h.observedFetches() == 0u);
        // Invalidate + refetch now picks up the patch.
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-33: the same for the D cache in write-back mode. While disabled, loads
    // and stores go to memory; after re-enabling, the old dirty line is
    // visible again until it is cleaned.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        h.poke32(kDCacheA, 0x11111111u);
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Fill.
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x22222222u) == StepResult::Ok);  // Dirty.

        h.removeC1(kC1C);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);  // Memory view.
        DUET_CHECK(observedData(h).size() == 1u);
        DUET_CHECK(armStoreWord(h, kDCacheA, 0x33333333u) == StepResult::Ok);  // Memory updated.
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x33333333u);
        DUET_CHECK(observedData(h).size() == 2u);

        h.addC1(kC1C);
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x22222222u);  // The retained dirty line.
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x33333333u);  // Memory still has the newer store.
        DUET_CHECK(h.mcr(7u, 10u, 1u, kDCacheA));  // Clean overwrites memory with the dirty line.
        DUET_CHECK(h.arm7Read32(kDCacheA) == 0x22222222u);
    }
}

// ---------------------------------------------------------------------------
// Area C, part 3: self-modifying code and cached interworking.
// ---------------------------------------------------------------------------

constexpr std::uint32_t armBlxImm(std::uint32_t imm24, std::uint32_t h = 0u) {
    return 0xFA000000u | ((h & 1u) << 24) | (imm24 & 0x00FFFFFFu);
}

void testCacheSelfModifyingCode() {
    // C-34: ARM code modified with both caches enabled and D write-through.
    // The store reaches memory immediately, but the cached I line still runs
    // the old instruction until it is invalidated by MVA.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x00u);  // I + D, write-through.
        h.poke32(kICacheA, armMovImm(0u, 1u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 8u);

        DUET_CHECK(armStoreWord(h, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));  // Write-through reached memory.

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);  // Stale cached instruction.
        DUET_CHECK(h.observedFetches() == 0u);

        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);  // New instruction fetched.
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-34: the same for Thumb code.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x00u);
        constexpr std::uint32_t kThumbLine = kICacheA + 0x40u;  // I-set 18.
        h.poke16(kThumbLine, thumbMovImm(0u, 3u));
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kThumbLine) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 3u);
        DUET_CHECK(h.observedFetches() == 8u);

        DUET_CHECK(armStoreHalf(h, kThumbLine, thumbMovImm(0u, 4u)) == StepResult::Ok);
        DUET_CHECK(h.arm7Read16(kThumbLine) == thumbMovImm(0u, 4u));
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kThumbLine) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 3u);
        DUET_CHECK(h.observedFetches() == 0u);

        DUET_CHECK(h.mcr(7u, 5u, 1u, kThumbLine));
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kThumbLine) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 4u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-35: D write-back, D line not resident yet. A store miss does not
    // allocate a D line; it writes through to memory, so invalidating the
    // I line is enough.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x01u);  // I + D, write-back.
        h.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);
        const std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 1u);  // Write miss: direct outer write, no fill.
        if (data.size() == 1u) {
            DUET_CHECK(data[0].kind == SpyAccess::Kind::Write32);
            DUET_CHECK(data[0].address == kICacheA);
        }
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));

        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-35: D write-back with the D line resident (filled first). The patch
    // stays in the D cache, so memory still holds the old instruction.
    // Invalidating the I line alone refetches the old instruction from
    // memory; cleaning the D line and invalidating I then exposes the patch.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x01u);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);

        // Fill the D line for the code address, then patch on a hit.
        DUET_CHECK(cachedLoad(h, kICacheA) == armMovImm(0u, 1u));
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());            // Dirty in D only.
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 1u));  // Memory still old.

        // Invalidate I only: refetch comes from memory and is still old.
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 0u);  // Refilled I line still holds the old word.

        // Clean the D line, then invalidate I: now the new instruction runs.
        DUET_CHECK(h.mcr(7u, 10u, 1u, kICacheA));
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);  // I line not invalidated yet.
        DUET_CHECK(h.observedFetches() == 0u);
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-36: clean+invalidate in one step (D) followed by I invalidate works;
    // the reverse order (I first, which refills the old instruction, then D
    // clean with no second I invalidate) leaves the old instruction cached.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x01u);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);  // I line filled.
        DUET_CHECK(cachedLoad(h, kICacheA) == armMovImm(0u, 1u));  // D line filled.
        DUET_CHECK(armStoreWord(h, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);  // Dirty.
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 1u));

        // Order A: clean+invalidate D, then invalidate I.
        DUET_CHECK(h.mcr(7u, 14u, 1u, kICacheA));
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);

        // Reverse order, fresh harness. Patch is dirty in D and I holds old.
        SystemHarness r;
        r.enableCaches(0x01u, 0x01u, 0x01u);
        r.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(r.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(cachedLoad(r, kICacheA) == armMovImm(0u, 1u));
        DUET_CHECK(armStoreWord(r, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);

        DUET_CHECK(r.mcr(7u, 5u, 1u, kICacheA));  // Invalidate I first.
        DUET_CHECK(r.stepArm(kICacheA) == StepResult::Ok);  // Refills old from memory.
        DUET_CHECK(r.cpu.reg(0u) == 1u);
        DUET_CHECK(r.mcr(7u, 10u, 1u, kICacheA));  // Clean D, no second I invalidate.
        DUET_CHECK(r.arm7Read32(kICacheA) == armMovImm(0u, 2u));
        r.bus.clear();
        DUET_CHECK(r.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(r.cpu.reg(0u) == 1u);  // I line still holds the old word.
        DUET_CHECK(r.observedFetches() == 0u);
    }

    // C-37: a Thumb halfword patched inside a line is picked up when I is
    // invalidated by any offset in that line; a patch in the next line is not
    // picked up by invalidating the first line.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x00u);
        constexpr std::uint32_t kLine0 = kICacheA;
        constexpr std::uint32_t kLine1 = kICacheA + 0x20u;
        h.poke16(kLine0 + 6u, thumbMovImm(0u, 5u));
        h.poke16(kLine1, thumbMovImm(0u, 6u));

        h.bus.clear();
        DUET_CHECK(h.stepThumb(kLine0 + 6u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.observedFetches() == 8u);
        DUET_CHECK(h.stepThumb(kLine1) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 6u);
        DUET_CHECK(h.observedFetches() == 16u);

        // Patch the halfword at +6 (same line); invalidate via offset 0.
        DUET_CHECK(armStoreHalf(h, kLine0 + 6u, thumbMovImm(0u, 7u)) == StepResult::Ok);
        DUET_CHECK(armStoreHalf(h, kLine1, thumbMovImm(0u, 8u)) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kLine0 + 6u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.stepThumb(kLine1) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 6u);
        DUET_CHECK(h.observedFetches() == 0u);

        DUET_CHECK(h.mcr(7u, 5u, 1u, kLine0));  // Invalidate line 0 by its base.
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kLine0 + 6u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 7u);  // New halfword.
        DUET_CHECK(h.observedFetches() == 8u);
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kLine1) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 6u);  // Line 1 was not invalidated.
        DUET_CHECK(h.observedFetches() == 0u);

        DUET_CHECK(h.mcr(7u, 5u, 1u, kLine1));
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kLine1) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 8u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-38: patching through a main-RAM mirror. The cached I line follows the
    // fetch address; maintenance must name the fetch address's line, not the
    // address used for the store.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x00u);  // Write-through.
        constexpr std::uint32_t kMirror = kICacheA + 0x00400000u;  // Main-RAM mirror.
        DUET_CHECK(kMirror == 0x02400200u);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);

        // Store through the mirror reaches the shared RAM word.
        DUET_CHECK(armStoreWord(h, kMirror, armMovImm(0u, 2u)) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));

        // Invalidating by the mirror MVA does not touch the fetch line.
        DUET_CHECK(h.mcr(7u, 5u, 1u, kMirror));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 0u);

        // Invalidating by the fetch MVA does.
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-38: write-back with the dirty line at the mirror address. The D line
    // belongs to the mirror MVA; cleaning the fetch address's D line does
    // nothing, cleaning the mirror's line updates memory.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x01u);
        constexpr std::uint32_t kMirror = kICacheA + 0x00400000u;
        h.poke32(kICacheA, armMovImm(0u, 1u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(cachedLoad(h, kMirror) == armMovImm(0u, 1u));  // Fill mirror D line.
        DUET_CHECK(armStoreWord(h, kMirror, armMovImm(0u, 2u)) == StepResult::Ok);  // Dirty.
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 1u));

        // Invalidate I, refetch old; cleaning the fetch address's D line finds
        // no line there and does not update memory.
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, kICacheA));
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 1u));

        // Clean the mirror line, invalidate I at the fetch MVA: new code runs.
        DUET_CHECK(h.mcr(7u, 14u, 1u, kMirror));
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // C-39: caches off (reset CP15 state): a store followed by execution sees
    // the new code with no maintenance operations.
    {
        SystemHarness h;
        h.poke32(kICacheA, armMovImm(0u, 1u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 1u);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);
        DUET_CHECK(observedData(h).size() == 1u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 1u);
    }

    // C-40: D cache only (I off, write-through). Stores reach memory directly
    // and every fetch reaches the bus, so a patch is visible immediately.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        h.poke32(kICacheA + 0x20u, armMovImm(0u, 3u));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(cachedLoad(h, kICacheA) == armMovImm(0u, 1u));  // D line resident.

        // Hit in D (write-through) updates both the line and memory.
        DUET_CHECK(armStoreWord(h, kICacheA, armMovImm(0u, 2u)) == StepResult::Ok);
        DUET_CHECK(h.arm7Read32(kICacheA) == armMovImm(0u, 2u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 1u);  // Uncached fetch sees the new word.

        // Write miss (no D line) reaches memory too.
        h.poke32(kICacheA + 0x20u, armMovImm(0u, 3u));
        DUET_CHECK(armStoreWord(h, kICacheA + 0x20u, armMovImm(0u, 4u)) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x20u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 4u);
        DUET_CHECK(h.observedFetches() == 1u);
    }

    // C-41: ARM/Thumb interworking inside one cached line. ARM BLX enters
    // Thumb, Thumb BX returns to ARM; all fetches after the single line fill
    // hit. Patching the Thumb halfword needs an I invalidate; the ARM half of
    // the line then still executes correctly from the refilled line.
    {
        SystemHarness h;
        h.enableCaches(0x01u, 0x01u, 0x00u);
        // Line layout: +0x00 ARM BLX to +0x10; +0x04 ARM MOV R1,#12;
        // +0x10 Thumb MOV R0,#7; +0x12 Thumb BX LR.
        h.poke32(kICacheA + 0x00u, armBlxImm(2u));  // target = pc+8 + 8 = +0x10.
        h.poke32(kICacheA + 0x04u, armMovImm(1u, 12u));
        h.poke16(kICacheA + 0x10u, thumbMovImm(0u, 7u));
        h.poke16(kICacheA + 0x12u, 0x4770u);  // Thumb BX LR (high register 14).

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.isThumb());
        DUET_CHECK(h.cpu.pc() == kICacheA + 0x10u);
        DUET_CHECK(h.cpu.reg(14u) == kICacheA + 4u);
        DUET_CHECK(h.observedFetches() == 8u);  // Whole line filled by the ARM fetch.

        h.cpu.setReg(1u, 0u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // Thumb at +0x10.
        DUET_CHECK(h.cpu.reg(0u) == 7u);
        DUET_CHECK(h.cpu.pc() == kICacheA + 0x12u);
        DUET_CHECK(h.cpu.isThumb());
        DUET_CHECK(h.observedFetches() == 8u);  // Thumb fetch hit the same line.

        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // Thumb BX LR at +0x12.
        DUET_CHECK(!h.cpu.isThumb());
        DUET_CHECK(h.cpu.pc() == kICacheA + 0x04u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // ARM at +0x04.
        DUET_CHECK(h.cpu.reg(1u) == 12u);
        DUET_CHECK(h.observedFetches() == 8u);  // ARM fetch hit too.

        // Patch the Thumb halfword in memory.
        DUET_CHECK(armStoreHalf(h, kICacheA + 0x10u, thumbMovImm(0u, 9u)) == StepResult::Ok);
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kICacheA + 0x10u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 7u);  // Old halfword still cached.
        DUET_CHECK(h.observedFetches() == 0u);

        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA + 0x12u));  // Any offset in the line.
        h.bus.clear();
        DUET_CHECK(h.stepThumb(kICacheA + 0x10u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 9u);
        DUET_CHECK(h.observedFetches() == 8u);  // One refill covers ARM and Thumb.

        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA + 0x04u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 12u);
        DUET_CHECK(h.observedFetches() == 0u);
        DUET_CHECK(h.stepThumb(kICacheA + 0x10u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 9u);
        DUET_CHECK(h.observedFetches() == 0u);
    }
}

// ---------------------------------------------------------------------------
// Area D, remaining: faults vs caches/TCM/BIOS, interrupt boundaries.
// ---------------------------------------------------------------------------

void testCachedFetchFaults() {
    // D-14: an I-cache hit does not consult the bus, so a bus fault at the
    // cached address stays invisible until the line is invalidated.
    {
        SystemHarness h;
        enableInstructionCache(h);
        h.poke32(kICacheA, armMovImm(0u, 1u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 8u);

        const ProcessorMode modeBefore = h.cpu.mode();
        h.bus.failFetchAt(kICacheA);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.cpu.mode() == modeBefore);
        DUET_CHECK(h.observedFetches() == 0u);  // Cache hit: no bus access at all.

        // Invalidate the line: the next fetch goes to the bus and faults as
        // a prefetch abort at the high vector (V=1 at reset).
        DUET_CHECK(h.mcr(7u, 5u, 1u, kICacheA));
        const std::uint32_t before = h.cpu.cpsr();
        h.bus.clear();
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == kICacheA + 4u);
        DUET_CHECK(h.cpu.spsr() == before);
        DUET_CHECK(h.observedFetches() == 1u);  // First word of the fill failed.
        h.bus.clearFaults();
    }

    // A D-cache line at the same address does not hide a fetch fault.
    {
        SystemHarness h;
        enableDataCache(h, 0x00u);
        h.poke32(kICacheA, armMovImm(0u, 9u));
        DUET_CHECK(cachedLoad(h, kICacheA) == armMovImm(0u, 9u));  // D line filled.
        h.bus.failFetchAt(kICacheA);
        h.cpu.setReg(0u, 0u);
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 0u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == kICacheA + 4u);
        h.bus.clearFaults();
    }
}

void testTcmAccessesAndAborts() {
    // D-26: TCM accesses are served inside the CPU and never abort, even
    // when the bus would reject the same addresses.
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn | kC1ItcmEn);
        h.bus.failReadLineAt(0x00000000u);
        h.bus.failWriteLineAt(0x00000000u);
        h.bus.failReadLineAt(0x027C0000u);
        h.bus.failWriteLineAt(0x027C0000u);

        h.bus.clear();
        DUET_CHECK(armStoreWord(h, 0x00000100u, 0x11112222u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C0100u, 0x33334444u) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11112222u);
        DUET_CHECK(armLoadWord(h, 0x027C0100u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x33334444u);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);
        DUET_CHECK(observedData(h).empty());

        // A fetch from ITCM is also served without the bus.
        DUET_CHECK(armStoreWord(h, 0x00000200u, armMovImm(3u, 7u)) == StepResult::Ok);
        h.cpu.setReg(3u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x00000200u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(3u) == 7u);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);
        DUET_CHECK(h.observedEmpty());
        h.bus.clearFaults();
    }

    // DTCM load mode: reads fall through to the underlying bus, so a failing
    // read there is a data abort. Writes still land in the DTCM.
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);
        DUET_CHECK(armStoreWord(h, 0x027C0040u, 0x11111111u) == StepResult::Ok);
        h.poke32(0x027C0040u, 0xCAFEBABEu);  // Underlying memory, different value.

        h.addC1(kC1DtcmLoad);
        std::uint32_t value = 0u;
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0040u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xCAFEBABEu);  // Load-mode read of underlying memory.
        DUET_CHECK(observedData(h).size() == 1u);

        // Writes still go to the DTCM in load mode; the bus sees nothing.
        DUET_CHECK(armStoreWord(h, 0x027C0040u, 0x22222222u) == StepResult::Ok);
        DUET_CHECK(observedData(h).size() == 1u);
        DUET_CHECK(h.peek32(0x027C0040u) == 0xCAFEBABEu);

        // Underlying read fails: data abort, destination and base unchanged.
        h.bus.failReadAt(0x027C0040u);
        h.cpu.setReg(0u, 0xDEADBEEFu);
        h.cpu.setReg(1u, 0x027C0040u);
        h.bus.clear();
        const std::uint32_t oldCpsr = h.cpu.cpsr();
        DUET_CHECK(h.stepArm(kProbeLoadWord) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeLoadWord + 8u);
        DUET_CHECK(h.cpu.spsr() == oldCpsr);
        DUET_CHECK(h.cpu.reg(0u) == 0xDEADBEEFu);
        DUET_CHECK(h.cpu.reg(1u) == 0x027C0040u);
        h.bus.clearFaults();
        backToSupervisor(h);
        h.removeC1(kC1DtcmLoad);

        // With load mode off the DTCM serves the read again (data retained).
        h.bus.clear();
        DUET_CHECK(armLoadWord(h, 0x027C0040u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x22222222u);
        DUET_CHECK(observedData(h).empty());
    }
}

void testBiosWritesIgnored() {
    // D-27: writes to a loaded BIOS return success and are ignored, for both
    // CPUs, ARM and Thumb state and every store width (guest and host).
    {
        SystemHarness h;
        for (std::uint32_t i = 0u; i < h.bios9.size(); ++i) {
            h.bios9[i] = static_cast<std::uint8_t>((i * 7u + 3u) & 0xFFu);
        }
        h.bios9Word(0x0008u, 0x11223344u);
        h.bios9Word(0x0010u, 0x55667788u);
        DUET_CHECK(h.loadBios9());

        // ARM stores of every width and an STM pair.
        DUET_CHECK(armStoreWord(h, 0xFFFF0008u, 0xAABBCCDDu) == StepResult::Ok);
        DUET_CHECK(armStoreHalf(h, 0xFFFF0008u, 0xEEFFu) == StepResult::Ok);
        DUET_CHECK(armStoreByte(h, 0xFFFF0008u, 0x99u) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);
        h.poke32(kProbeScratch, armBlock(0xEu, false, true, false, false, false, 0u,
                                         (1u << 1) | (1u << 2)));  // STMIA R0, {R1,R2}
        h.cpu.setReg(0u, 0xFFFF0010u);
        h.cpu.setReg(1u, 0x11112222u);
        h.cpu.setReg(2u, 0x33334444u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);

        // Thumb stores of every width. First prove the encoders against RAM:
        // the same three instruction words are then run against the BIOS.
        h.poke32(0x02000100u, 0u);
        h.poke16(kProbeScratch, thumbImmWordByte(false, false, 0u, 1u, 0u));
        h.poke16(kProbeScratch + 0x20u, thumbImmHalf(false, 0u, 1u, 0u));
        h.poke16(kProbeScratch + 0x40u, thumbImmWordByte(true, false, 0u, 1u, 0u));
        h.cpu.setReg(0u, 0xCAFEBABEu);
        h.cpu.setReg(1u, 0x02000100u);
        DUET_CHECK(h.stepThumb(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.peek32(0x02000100u) == 0xCAFEBABEu);
        h.poke32(0x02000100u, 0xFFFFFFFFu);
        h.cpu.setReg(0u, 0x0000CDEFu);
        DUET_CHECK(h.stepThumb(kProbeScratch + 0x20u) == StepResult::Ok);
        DUET_CHECK(h.peek32(0x02000100u) == 0xFFFFCDEFu);
        h.poke32(0x02000100u, 0xFFFFFFFFu);
        h.cpu.setReg(0u, 0x000000ABu);
        DUET_CHECK(h.stepThumb(kProbeScratch + 0x40u) == StepResult::Ok);
        DUET_CHECK(h.peek32(0x02000100u) == 0xFFFFFFABu);

        // Now the same stores against the BIOS: all return Ok and change nothing.
        h.cpu.setReg(0u, 0xCAFEBABEu);
        h.cpu.setReg(1u, 0xFFFF0008u);
        DUET_CHECK(h.stepThumb(kProbeScratch) == StepResult::Ok);
        h.cpu.setReg(0u, 0x0000CDEFu);
        DUET_CHECK(h.stepThumb(kProbeScratch + 0x20u) == StepResult::Ok);
        h.cpu.setReg(0u, 0x000000ABu);
        DUET_CHECK(h.stepThumb(kProbeScratch + 0x40u) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);

        // Host-level writes are accepted and ignored too.
        DUET_CHECK(h.memory().write32(kArm9, 0xFFFF0008u, 0x01020304u));
        DUET_CHECK(h.memory().write16(kArm9, 0xFFFF0008u, 0x0102u));
        DUET_CHECK(h.memory().write8(kArm9, 0xFFFF0008u, 0x01u));

        std::uint32_t word = 0u;
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0008u, word));
        DUET_CHECK(word == 0x11223344u);
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0010u, word));
        DUET_CHECK(word == 0x55667788u);
        std::uint16_t half = 0u;
        DUET_CHECK(h.memory().read16(kArm9, 0xFFFF0010u, half));
        DUET_CHECK(half == 0x7788u);
        std::uint8_t byte = 0u;
        DUET_CHECK(h.memory().read8(kArm9, 0xFFFF0010u, byte));
        DUET_CHECK(byte == 0x88u);
    }

    // ARM7 BIOS at 0x0 on the ARM7TDMI.
    {
        SystemHarness h(kArm7);
        for (std::uint32_t i = 0u; i < h.bios7.size(); ++i) {
            h.bios7[i] = static_cast<std::uint8_t>((i * 5u + 1u) & 0xFFu);
        }
        h.bios7Word(0x0008u, 0x0A0B0C0Du);
        DUET_CHECK(h.loadBios7());

        DUET_CHECK(armStoreWord(h, 0x00000008u, 0xFFFFFFFFu) == StepResult::Ok);
        DUET_CHECK(armStoreHalf(h, 0x00000008u, 0x1234u) == StepResult::Ok);
        DUET_CHECK(armStoreByte(h, 0x00000008u, 0x55u) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);

        h.cpu.setReg(0u, 0xCAFEBABEu);
        h.cpu.setReg(1u, 0x00000008u);
        h.poke16(kProbeScratch, thumbImmWordByte(false, false, 0u, 1u, 0u));
        DUET_CHECK(h.stepThumb(kProbeScratch) == StepResult::Ok);
        h.poke16(kProbeScratch + 0x20u, thumbImmHalf(false, 0u, 1u, 0u));
        DUET_CHECK(h.stepThumb(kProbeScratch + 0x20u) == StepResult::Ok);
        h.poke16(kProbeScratch + 0x40u, thumbImmWordByte(true, false, 0u, 1u, 0u));
        DUET_CHECK(h.stepThumb(kProbeScratch + 0x40u) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() != ProcessorMode::Abort);

        DUET_CHECK(h.memory().write32(kArm7, 0x00000008u, 0x01020304u));
        DUET_CHECK(h.memory().write16(kArm7, 0x00000008u, 0x0102u));
        DUET_CHECK(h.memory().write8(kArm7, 0x00000008u, 0x01u));
        std::uint32_t word = 0u;
        DUET_CHECK(h.memory().read32(kArm7, 0x00000008u, word));
        DUET_CHECK(word == 0x0A0B0C0Du);
        std::uint8_t byte = 0u;
        DUET_CHECK(h.memory().read8(kArm7, 0x00000008u, byte));
        DUET_CHECK(byte == 0x0Du);
    }
}

void testInterruptBoundariesWithSystem() {
    // D-31: the boundary after a multi-word STM/LDM sees the whole
    // instruction complete (all words written, base write-back done); the
    // IRQ is taken before the next fetch with LR_irq = next instruction + 4.
    {
        SystemHarness h;
        constexpr std::uint32_t kCode = kICacheA;
        constexpr std::uint32_t kScratch = 0x02002000u;
        h.poke32(kCode, armBlock(0xEu, false, true, false, true, false, 0u,
                                 (1u << 1) | (1u << 2) | (1u << 3)));  // STMIA R0!, {R1-R3}
        h.poke32(kCode + 4u, armBlock(0xEu, false, true, false, true, true, 0u,
                                      (1u << 4) | (1u << 5) | (1u << 6)));  // LDMIA R0!, {R4-R6}
        h.cpu.setReg(0u, kScratch);
        h.cpu.setReg(1u, 0x11u);
        h.cpu.setReg(2u, 0x22u);
        h.cpu.setReg(3u, 0x33u);
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));  // Unmask IRQ.

        h.bus.clear();
        DUET_CHECK(h.stepArm(kCode) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == kScratch + 12u);
        DUET_CHECK(h.peek32(kScratch + 0u) == 0x11u);
        DUET_CHECK(h.peek32(kScratch + 4u) == 0x22u);
        DUET_CHECK(h.peek32(kScratch + 8u) == 0x33u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);

        // Line now high: the next boundary takes the IRQ before the LDM fetch.
        const std::uint32_t preIrq = h.cpu.cpsr();
        h.cpu.setIrqLine(true);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kCode + 8u);  // LDM address + 4.
        DUET_CHECK(h.cpu.spsr() == preIrq);
        DUET_CHECK((h.cpu.cpsr() & (kCpsrI | kCpsrT)) == kCpsrI);
        DUET_CHECK(h.observedFetches() == 0u);

        // Handler return: SUBS PC, LR, #4 resumes the LDM in Supervisor mode.
        h.cpu.setIrqLine(false);
        h.poke32(kProbeScratch, 0xE25EF004u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kCode + 4u);
        DUET_CHECK(h.cpu.cpsr() == preIrq);

        h.cpu.setReg(0u, kScratch);
        h.cpu.setReg(4u, 0u);
        h.cpu.setReg(5u, 0u);
        h.cpu.setReg(6u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(kCode + 4u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(4u) == 0x11u);
        DUET_CHECK(h.cpu.reg(5u) == 0x22u);
        DUET_CHECK(h.cpu.reg(6u) == 0x33u);
        DUET_CHECK(h.cpu.reg(0u) == kScratch + 12u);
    }

    // Thumb PUSH: LR_irq = next Thumb instruction address + 4, SPSR_irq.T=1;
    // returning with SUBS PC, LR, #4 restores Thumb state and resumes at the
    // following halfword.
    {
        SystemHarness h;
        constexpr std::uint32_t kStack = 0x02002100u;
        h.poke16(kICacheA, thumbPushPop(false, false, (1u << 1) | (1u << 2)));  // PUSH {R1,R2}
        h.poke16(kICacheA + 2u, thumbMovImm(7u, 1u));
        h.cpu.setReg(13u, kStack);
        h.cpu.setReg(1u, 0xAAu);
        h.cpu.setReg(2u, 0xBBu);
        h.cpu.setReg(7u, 0u);
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));
        DUET_CHECK(h.stepThumb(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(13u) == kStack - 8u);
        DUET_CHECK(h.peek32(kStack - 8u) == 0xAAu);
        DUET_CHECK(h.peek32(kStack - 4u) == 0xBBu);
        const std::uint32_t preIrq = h.cpu.cpsr();

        h.cpu.setIrqLine(true);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kICacheA + 2u + 4u);
        DUET_CHECK(h.cpu.spsr() == preIrq);
        DUET_CHECK(!h.cpu.isThumb());
        DUET_CHECK(h.observedFetches() == 0u);

        h.cpu.setIrqLine(false);
        h.poke32(kProbeScratch, 0xE25EF004u);  // SUBS PC, LR, #4
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kICacheA + 2u);
        DUET_CHECK(h.cpu.isThumb());
        DUET_CHECK(h.cpu.cpsr() == preIrq);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(7u) == 1u);
    }
}

void testInterruptWithCachesAndTcm() {
    // D-40: IRQ taken while executing from a cached I line; the handler runs
    // from ITCM with a stack in DTCM; return resumes the cached line with no
    // I-cache invalidation and no bus fetch.
    SystemHarness h;
    h.bios9Word(0x0018u, 0xE51FF004u);  // IRQ vector: LDR PC, [PC, #-4]
    h.bios9Word(0x001Cu, 0x00000040u);  // -> ITCM handler at 0x40.
    DUET_CHECK(h.loadBios9());

    h.setItcm(kTcm32K);
    h.setDtcm(kTcm16K, 0x027C0000u);
    h.enableCaches(0x01u, 0x01u, 0x00u, kC1DtcmEn | kC1ItcmEn);

    // Handler in ITCM, written through the ARM9 data path (which hits ITCM).
    const std::uint32_t kStorePreDec =
        armSdtImm(0xEu, true, false, false, true, false, 13u, 0u, 4u);  // STR R0,[SP,#-4]!
    const std::uint32_t kLoadPostInc =
        armSdtImm(0xEu, false, true, false, true, true, 13u, 0u, 4u);  // LDR R0,[SP],#4
    DUET_CHECK(armStoreWord(h, 0x00000040u, kStorePreDec) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000044u, armMovImm(0u, 42u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000048u, kStorePreDec) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x0000004Cu, kLoadPostInc | (1u << 12)) == StepResult::Ok);  // LDR R1,[SP],#4
    DUET_CHECK(armStoreWord(h, 0x00000050u, kLoadPostInc) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000054u, 0xE25EF004u) == StepResult::Ok);  // SUBS PC, LR, #4

    // Interrupted code: MOV R2,#1; ADD R2,R2,#2; MOV R3,#99.
    h.poke32(kICacheA, armMovImm(2u, 1u));
    h.poke32(kICacheA + 4u, 0xE2822002u);
    h.poke32(kICacheA + 8u, armMovImm(3u, 99u));

    // Set the IRQ-mode stack pointer while briefly in IRQ mode.
    h.cpu.setCpsr((h.cpu.cpsr() & ~kCpsrModeMask) |
                  static_cast<std::uint32_t>(ProcessorMode::Irq));
    h.cpu.setReg(13u, 0x027C0100u);
    h.cpu.setCpsr((h.cpu.cpsr() & ~kCpsrModeMask) |
                  static_cast<std::uint32_t>(ProcessorMode::System));
    h.cpu.setReg(0u, 0x12345678u);
    h.cpu.setReg(1u, 0u);
    h.cpu.setReg(2u, 0u);
    h.cpu.setReg(3u, 0u);
    h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));

    // First instruction executes and fills the I line for the code.
    h.bus.clear();
    DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(2u) == 1u);
    DUET_CHECK(h.cpu.pc() == kICacheA + 4u);
    DUET_CHECK(h.observedFetches() == 8u);

    // Assert IRQ at the next boundary: taken before fetching kICacheA+4.
    const std::uint32_t preIrq = h.cpu.cpsr();
    h.cpu.setIrqLine(true);
    h.bus.clear();
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    h.cpu.setIrqLine(false);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
    DUET_CHECK(h.cpu.reg(14u) == kICacheA + 8u);
    DUET_CHECK(h.cpu.spsr() == preIrq);
    DUET_CHECK(h.observedEmpty());  // IRQ entry itself fetches nothing.

    // Vector in BIOS loads the ITCM handler address from its literal pool.
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.pc() == 0x00000040u);
    DUET_CHECK(!h.cpu.isThumb());

    // Handler: push R0 to the DTCM stack, load 42, push/pop it via DTCM,
    // restore R0, return.
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // 0x40 STR R0,[SP,#-4]!
    DUET_CHECK(h.cpu.pc() == 0x00000044u);
    DUET_CHECK(h.cpu.reg(13u) == 0x027C00FCu);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // 0x44 MOV R0,#42
    DUET_CHECK(h.cpu.reg(0u) == 42u);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // 0x48 STR R0,[SP,#-4]!
    DUET_CHECK(h.cpu.reg(13u) == 0x027C00F8u);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // 0x4C LDR R1,[SP],#4
    DUET_CHECK(h.cpu.reg(1u) == 42u);
    DUET_CHECK(h.cpu.reg(13u) == 0x027C00FCu);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // 0x50 LDR R0,[SP],#4
    DUET_CHECK(h.cpu.reg(0u) == 0x12345678u);
    DUET_CHECK(h.cpu.reg(13u) == 0x027C0100u);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // 0x54 SUBS PC,LR,#4
    DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
    DUET_CHECK(h.cpu.pc() == kICacheA + 4u);
    DUET_CHECK(h.cpu.cpsr() == preIrq);

    // Resumed cached code: the ADD hits the I line (no refetch) and so does
    // the following instruction.
    h.bus.clear();
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(2u) == 3u);
    DUET_CHECK(h.cpu.pc() == kICacheA + 8u);
    DUET_CHECK(h.observedFetches() == 0u);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(3u) == 99u);
    DUET_CHECK(h.observedFetches() == 0u);
}

void testInterruptMaskedAtReset() {
    // D-42: lines high at reset are masked (I=F=1); SWI still works; each
    // line is taken only once software clears its mask bit.
    SystemHarness h;
    DUET_CHECK((h.cpu.cpsr() & (kCpsrI | kCpsrF)) == (kCpsrI | kCpsrF));
    h.cpu.setIrqLine(true);
    h.cpu.setFiqLine(true);

    h.poke32(kProbeScratch, armMovImm(0u, 1u));
    DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(0u) == 1u);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);

    // SWI is unaffected and vectors to the high SWI vector.
    h.poke32(kProbeScratch, armSwi(0xEu, 1u));
    DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
    DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);

    // Clear I only: FIQ stays masked, IRQ is taken with LR = PC + 4.
    h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrI);
    const std::uint32_t preIrq = h.cpu.cpsr();
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
    DUET_CHECK(h.cpu.reg(14u) == 0xFFFF0008u + 4u);
    DUET_CHECK(h.cpu.spsr() == preIrq);

    // Return to Supervisor and clear F: FIQ is taken next (I is set by the
    // IRQ entry, so IRQ stays masked even though its line is still high).
    h.cpu.setIrqLine(false);
    backToSupervisor(h);
    h.cpu.setPc(0xFFFF0008u);
    h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrF);
    DUET_CHECK((h.cpu.cpsr() & kCpsrI) != 0u);
    const std::uint32_t preFiq = h.cpu.cpsr();
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Fiq);
    DUET_CHECK(h.cpu.pc() == 0xFFFF001Cu);
    DUET_CHECK(h.cpu.reg(14u) == 0xFFFF0008u + 4u);
    DUET_CHECK(h.cpu.spsr() == preFiq);
    DUET_CHECK((h.cpu.cpsr() & (kCpsrI | kCpsrF)) == (kCpsrI | kCpsrF));
}

void testIrqReturnAddressAfterPcWrite() {
    // D-43: when the interrupted instruction writes the PC, LR_irq names the
    // instruction at the branch target (the next instruction to execute) + 4,
    // not the address of the branch itself.
    constexpr std::uint32_t kTarget = 0x02000240u;

    // B
    {
        SystemHarness h;
        const std::uint32_t imm24 = ((kTarget - (kICacheA + 8u)) >> 2) & 0x00FFFFFFu;
        h.poke32(kICacheA, 0xEA000000u | imm24);
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == kTarget);
        const std::uint32_t pre = h.cpu.cpsr();
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kTarget + 4u);
        DUET_CHECK(h.cpu.spsr() == pre);
    }

    // BX R0 to a Thumb target.
    {
        SystemHarness h;
        h.poke32(kICacheA, 0xE12FFF10u);  // BX R0
        h.cpu.setReg(0u, kTarget | 1u);
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == kTarget);
        DUET_CHECK(h.cpu.isThumb());
        const std::uint32_t pre = h.cpu.cpsr();
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kTarget + 4u);
        DUET_CHECK(h.cpu.spsr() == pre);
    }

    // MOV PC, LR
    {
        SystemHarness h;
        h.poke32(kICacheA, armMovReg(15u, 14u));
        h.cpu.setReg(14u, kTarget);
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == kTarget);
        const std::uint32_t pre = h.cpu.cpsr();
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kTarget + 4u);
        DUET_CHECK(h.cpu.spsr() == pre);
    }

    // LDR PC, [R0]
    {
        SystemHarness h;
        h.poke32(kICacheA, armSdtImm(0xEu, true, true, false, false, true, 0u, 15u, 0u));
        h.poke32(0x02002200u, kTarget);
        h.cpu.setReg(0u, 0x02002200u);
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));
        DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == kTarget);
        const std::uint32_t pre = h.cpu.cpsr();
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kTarget + 4u);
        DUET_CHECK(h.cpu.spsr() == pre);
    }
}

// ---------------------------------------------------------------------------
// Area E: BIOS and vector memory regions through the real CPU path.
// ---------------------------------------------------------------------------

void testBiosMapAndExecution() {
    // E-1: no BIOS loaded. The ARM9 reset fetch at 0xFFFF0000 fails and
    // raises a prefetch abort at the high vector (V=1), LR = 0xFFFF0004.
    // The vector fetch fails too, so the next step aborts again at the same
    // vector with LR = 0xFFFF0010.
    {
        SystemHarness h;
        DUET_CHECK(h.cpu.pc() == 0xFFFF0000u);
        const std::uint32_t resetCpsr = h.cpu.cpsr();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0xFFFF0004u);
        DUET_CHECK(h.cpu.spsr() == resetCpsr);
        DUET_CHECK(!h.cpu.isThumb());
        const std::uint32_t abortCpsr = h.cpu.cpsr();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0xFFFF0010u);
        DUET_CHECK(h.cpu.spsr() == abortCpsr);

        // A data read of the unmapped BIOS raises a data abort at the high
        // data-abort vector, leaving the destination register untouched.
        h.cpu.setCpsr(resetCpsr);
        h.cpu.setReg(0u, 0xDEADBEEFu);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0xFFFF0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0xDEADBEEFu);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeLoadWord + 8u);
        DUET_CHECK(h.cpu.reg(1u) == 0xFFFF0000u);
        DUET_CHECK(h.cpu.spsr() == resetCpsr);
    }

    // E-1: the ARM7 reset fetch at 0x0 fails and raises a prefetch abort at
    // the low vector 0x0000000C, LR = 0x00000004.
    {
        SystemHarness h(kArm7);
        DUET_CHECK(h.cpu.pc() == 0u);
        const std::uint32_t resetCpsr = h.cpu.cpsr();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x00000004u);
        DUET_CHECK(h.cpu.spsr() == resetCpsr);
        const std::uint32_t abortCpsr = h.cpu.cpsr();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x00000010u);
        DUET_CHECK(h.cpu.spsr() == abortCpsr);
    }

    // E-6: the ARM9 executes from a synthetic BIOS at reset (PC = 0xFFFF0000,
    // V=1), receiving each fetched word straight from the image.
    {
        SystemHarness h;
        h.bios9Word(0x0000u, armMovImm(0u, 5u));
        h.bios9Word(0x0004u, armMovImm(1u, 9u));
        DUET_CHECK(h.loadBios9());
        DUET_CHECK((h.cpu.cpsr() & (kCpsrI | kCpsrF | kCpsrT)) == (kCpsrI | kCpsrF));
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 5u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.observedFetches() == 1u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0000u) == 1u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 9u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
    }

    // E-6: the ARM7 executes from its BIOS at reset (PC = 0x0).
    {
        SystemHarness h(kArm7);
        h.bios7Word(0x0000u, armMovImm(2u, 6u));
        h.bios7Word(0x0004u, armMovImm(3u, 12u));
        DUET_CHECK(h.loadBios7());
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(2u) == 6u);
        DUET_CHECK(h.cpu.pc() == 0x00000004u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.observedFetches() == 1u);
        DUET_CHECK(h.observedCallsAt(0x00000000u) == 1u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(3u) == 12u);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
    }

    // E-7/E-9: every ARM9 exception vector (V=1) fetches and executes the
    // first BIOS handler instruction: undef, SWI, prefetch abort, data
    // abort, IRQ and FIQ.
    {
        SystemHarness h;
        h.bios9Word(0x0004u, armMovImm(0u, 4u));    // Undefined.
        h.bios9Word(0x0008u, armMovImm(1u, 8u));    // SWI.
        h.bios9Word(0x000Cu, armMovImm(2u, 12u));   // Prefetch abort.
        h.bios9Word(0x0010u, armMovImm(3u, 16u));   // Data abort.
        h.bios9Word(0x0018u, armMovImm(4u, 24u));   // IRQ.
        h.bios9Word(0x001Cu, armMovImm(5u, 28u));   // FIQ.
        DUET_CHECK(h.loadBios9());

        // Undefined instruction.
        h.poke32(kProbeScratch, 0xE7F000F0u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        h.cpu.setReg(0u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 4u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0004u) == 1u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        backToSupervisor(h);

        // SWI (from reset Supervisor state).
        h.poke32(kProbeScratch, armSwi(0xEu, 0x000123u));
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        h.cpu.setReg(1u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 8u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0008u) == 1u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);

        // Prefetch abort: fetch from unmapped address 0x05000000.
        h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrT);
        h.cpu.setPc(0x05000000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x05000004u);
        h.cpu.setReg(2u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(2u) == 12u);
        DUET_CHECK(h.observedCallsAt(0xFFFF000Cu) == 1u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        backToSupervisor(h);
    }
}

void testBiosVectorsAndRemap() {
    // E-7/E-8/E-9/E-10 continuation with fresh harnesses: data abort, IRQ
    // and FIQ vectors, SWI at reset with BIOS loaded on both CPUs, BIOS
    // mirrors and misaligned fetches, and V toggling.
    {
        SystemHarness h;
        h.bios9Word(0x0010u, armMovImm(3u, 16u));   // Data abort.
        h.bios9Word(0x0018u, armMovImm(4u, 24u));   // IRQ.
        h.bios9Word(0x001Cu, armMovImm(5u, 28u));   // FIQ.
        DUET_CHECK(h.loadBios9());

        // Data abort.
        const std::uint32_t resetCpsr = h.cpu.cpsr();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x05000000u, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeLoadWord + 8u);
        DUET_CHECK(h.cpu.spsr() == resetCpsr);
        h.cpu.setReg(3u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(3u) == 16u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0010u) == 1u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0014u);
        backToSupervisor(h);

        // IRQ: unmask I, assert the line, take it at the next boundary.
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrT));
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        h.cpu.setReg(4u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(4u) == 24u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0018u) == 1u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF001Cu);

        // FIQ from IRQ mode: clear F (I stays set by the IRQ entry).
        h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrF);
        h.cpu.setFiqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setFiqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF001Cu);
        h.cpu.setReg(5u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(5u) == 28u);
        DUET_CHECK(h.observedCallsAt(0xFFFF001Cu) == 1u);
    }

    // E-9: SWI at reset with BIOS loaded, ARM9 high vector and ARM7 low
    // vector. The step after the SWI fetches from the BIOS image.
    {
        SystemHarness h;
        h.bios9Word(0x0008u, armMovImm(4u, 21u));
        h.bios9Word(0x000Cu, armMovImm(5u, 22u));
        DUET_CHECK(h.loadBios9());
        h.poke32(kProbeScratch, armSwi(0xEu, 0x123456u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(4u) == 21u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.observedFetches() == 1u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0008u) == 1u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(5u) == 22u);
    }
    {
        SystemHarness h(kArm7);
        h.bios7Word(0x0008u, armMovImm(6u, 33u));
        h.bios7Word(0x0010u, armMovImm(7u, 77u));  // Data abort vector.
        DUET_CHECK(h.loadBios7());
        h.poke32(kProbeScratch, armSwi(0xEu, 0u));
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(6u) == 33u);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.observedCallsAt(0x00000008u) == 1u);

        // ARM7 data abort handler fetched from the low BIOS vector.
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x05000000u, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x00000010u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeLoadWord + 8u);
        h.cpu.setReg(7u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(7u) == 77u);
        DUET_CHECK(h.observedCallsAt(0x00000010u) == 1u);
    }

    // E-10: BIOS mirrors at the CPU level. The same word executes when
    // fetched through any 4 KiB mirror in the top 64 KiB window, and a
    // misaligned fetch raises a prefetch abort even though the image is
    // loaded.
    {
        SystemHarness h;
        h.bios9Word(0x0000u, armMovImm(0u, 1u));
        h.bios9Word(0x0004u, armMovImm(2u, 3u));
        h.bios9Word(0x0FFCu, armMovImm(1u, 2u));
        DUET_CHECK(h.loadBios9());

        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF1000u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedCallsAt(0xFFFF1000u) == 1u);
        DUET_CHECK(h.stepArm(0xFFFF7FFCu) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 2u);
        DUET_CHECK(h.stepArm(0xFFFFFFFCu) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 2u);
        DUET_CHECK(h.stepArm(0xFFFF8004u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(2u) == 3u);

        // The CPU keeps its fetch address aligned: setting an ARM PC with
        // low bits set still fetches the word at 0xFFFF0000, and a Thumb PC
        // with bit 0 set fetches the halfword there. (Bus-level alignment
        // rejection is covered directly in memory_tests.)
        h.cpu.setReg(0u, 0u);
        h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrT);
        h.cpu.setPc(0xFFFF0002u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        h.cpu.setReg(1u, 0u);
        h.cpu.setCpsr(h.cpu.cpsr() | kCpsrT);
        h.cpu.setPc(0xFFFF0001u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        // First Thumb halfword of 0xE3A00001 is 0x0001: LSL R1, R0, #0.
        DUET_CHECK(h.cpu.reg(1u) == 1u);
        DUET_CHECK((h.cpu.pc() & ~1u) == 0xFFFF0002u);
    }

    // E-8: toggling V on the ARM9 moves the vectors between the high BIOS
    // window and address 0. With V=0 and no ITCM there, the SWI vector fetch
    // fails and raises a prefetch abort at 0x0000000C; the following fetch
    // there fails too. Setting V again restores the high vector.
    {
        SystemHarness h;
        h.bios9Word(0x0008u, armMovImm(0u, 8u));
        DUET_CHECK(h.loadBios9());
        h.poke32(kProbeScratch, armSwi(0xEu, 1u));

        // Reset: V=1 -> high vector.
        DUET_CHECK((h.readC1() & kC1V) != 0u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);

        // Clear V: SWI vectors to 0x00000008.
        h.removeC1(kC1V);
        DUET_CHECK((h.readC1() & kC1V) == 0u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        const std::uint32_t svcCpsr = h.cpu.cpsr();

        // Fetch at 0x8 fails -> prefetch abort at the low vector 0xC,
        // LR = 0x8 + 4.
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x0000000Cu);
        DUET_CHECK(h.cpu.spsr() == svcCpsr);
        const std::uint32_t abortCpsr = h.cpu.cpsr();
        // The low prefetch vector is unmapped too: another prefetch abort.
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x00000010u);
        DUET_CHECK(h.cpu.spsr() == abortCpsr);

        // Set V again: SWI vectors to 0xFFFF0008 and the BIOS handler runs.
        backToSupervisor(h);
        h.addC1(kC1V);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        h.cpu.setReg(0u, 0u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 8u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
    }

    // E-8: with V=0 and the ITCM enabled, a handler placed in the ITCM at
    // 0x8 serves the SWI vector with no bus access; the loaded BIOS is not
    // consulted at the high address.
    {
        SystemHarness h;
        h.bios9Word(0x0008u, armMovImm(0u, 99u));
        DUET_CHECK(h.loadBios9());
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        h.removeC1(kC1V);
        DUET_CHECK(armStoreWord(h, 0x00000008u, armMovImm(1u, 55u)) == StepResult::Ok);
        h.poke32(kProbeScratch, armSwi(0xEu, 2u));
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
        h.cpu.setReg(0u, 0u);
        h.cpu.setReg(1u, 0u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 55u);
        DUET_CHECK(h.cpu.reg(0u) == 0u);
        DUET_CHECK(h.observedEmpty());
    }
}

void testBiosVectorCacheAndReset() {
    // E-7: with the instruction cache enabled and c2 set only for region 1
    // (the top 64 KiB), the SWI vector fetch fills one I-cache line from the
    // BIOS image. Re-uploading a different image does not change the cached
    // instruction; invalidating the line by MVA exposes the new word.
    {
        SystemHarness h;
        h.bios9Word(0x0008u, armMovImm(0u, 1u));
        h.bios9Word(0x000Cu, armMovImm(1u, 1u));
        DUET_CHECK(h.loadBios9());

        // Region 1: base 0xFFFF0000, size 64 KiB (n = 15), enabled.
        // Region 0: full 4 GiB (n = 31), enabled; region 1 wins in the window.
        DUET_CHECK(h.mcr(6u, 1u, 0u, 0xFFFF0000u | (15u << 1) | 1u));
        h.fullRegion0();
        h.setC2(0x00u, 0x02u);  // Only region 1 is instruction-cacheable.
        h.setC3(0x00u);
        h.setC1(kC1M | kC1I | kC1V | kC1RR);

        h.poke32(kProbeScratch, armSwi(0xEu, 1u));
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);

        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        const std::vector<SpyAccess> fill = h.observed();
        DUET_CHECK(fill.size() == 8u);  // One 32-byte line at 0xFFFF0000.
        if (fill.size() == 8u) {
            for (std::uint32_t word = 0u; word < 8u; ++word) {
                DUET_CHECK(fill[word].kind == SpyAccess::Kind::Fetch32);
                DUET_CHECK(fill[word].address == 0xFFFF0000u + word * 4u);
                DUET_CHECK(fill[word].ok);
            }
        }

        // The following vector instruction hits the line.
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 1u);
        DUET_CHECK(h.observedFetches() == 0u);

        // Main-RAM code in region 0 is not instruction-cacheable: every
        // fetch reaches the bus.
        h.bus.clear();
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.observedFetches() == 1u);

        // Re-upload a changed BIOS image. The cached line still holds the
        // old instruction.
        h.bios9Word(0x0008u, armMovImm(0u, 2u));
        DUET_CHECK(h.loadBios9());
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0008u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 1u);
        DUET_CHECK(h.observedFetches() == 0u);

        // Invalidate the line by MVA: the new instruction executes.
        DUET_CHECK(h.mcr(7u, 5u, 1u, 0xFFFF0008u));
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0008u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 2u);
        DUET_CHECK(h.observedFetches() == 8u);
    }

    // E-5: BIOS, main RAM and TCMs are independent. Writing main RAM does
    // not change the BIOS; re-uploading the BIOS does not disturb ITCM
    // contents; a DTCM placed at 0xFFFF0000 shadows BIOS data accesses
    // while fetches still execute from the BIOS image.
    {
        SystemHarness h;
        h.bios9Word(0x0008u, armMovImm(0u, 42u));
        h.bios9Word(0x000Cu, armMovImm(1u, 43u));
        DUET_CHECK(h.loadBios9());
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        DUET_CHECK(armStoreWord(h, 0x00000040u, 0x11112222u) == StepResult::Ok);
        h.poke32(0x02000000u, 0xCAFEBABEu);

        // Re-upload the same BIOS: ITCM content survives, main RAM survives.
        DUET_CHECK(h.loadBios9());
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x00000040u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11112222u);
        DUET_CHECK(h.peek32(0x02000000u) == 0xCAFEBABEu);
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0008u, value));
        DUET_CHECK(value == armMovImm(0u, 42u));

        // DTCM at 0xFFFF0000 (16 KiB) with the ITCM disabled: data accesses
        // to the vector region come from the DTCM.
        h.removeC1(kC1ItcmEn);
        h.setDtcm(kTcm16K, 0xFFFF0000u);
        h.addC1(kC1DtcmEn);
        DUET_CHECK(armStoreWord(h, 0xFFFF0008u, armMovImm(2u, 99u)) == StepResult::Ok);
        DUET_CHECK(armLoadWord(h, 0xFFFF0008u, value) == StepResult::Ok);
        DUET_CHECK(value == armMovImm(2u, 99u));
        // The BIOS image itself was not written.
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0008u, value));
        DUET_CHECK(value == armMovImm(0u, 42u));

        // Fetches never use the DTCM: executing at 0xFFFF0008 runs the BIOS
        // instruction, not the DTCM word.
        h.cpu.setReg(0u, 0u);
        h.cpu.setReg(2u, 0u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0xFFFF0008u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 42u);
        DUET_CHECK(h.cpu.reg(2u) == 0u);
        DUET_CHECK(h.observedCallsAt(0xFFFF0008u) == 1u);
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0008u, value));
        DUET_CHECK(value == armMovImm(0u, 42u));
    }

    // E-12: cpu.reset() keeps the host-uploaded BIOS and WRAMCNT, restores
    // CP15 reset state and drops TCM contents and cached lines.
    {
        SystemHarness h;
        h.bios9Word(0x0000u, armMovImm(0u, 7u));
        DUET_CHECK(h.loadBios9());
        h.setItcm(kTcm32K);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.enableCaches(0x01u, 0x01u, 0x01u, kC1DtcmEn | kC1ItcmEn);
        h.memory().setWramControl(1u);

        DUET_CHECK(armStoreWord(h, 0x00000040u, 0x11112222u) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x027C0040u, 0x33334444u) == StepResult::Ok);
        h.poke32(0x02000500u, armMovImm(1u, 5u));
        DUET_CHECK(h.stepArm(0x02000500u) == StepResult::Ok);  // I line filled.
        DUET_CHECK(h.cpu.reg(1u) == 5u);
        h.poke32(0x02000500u, armMovImm(1u, 6u));  // Change memory behind the line.

        h.cpu.reset();

        // CPU architectural reset state.
        DUET_CHECK(h.cpu.pc() == 0xFFFF0000u);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | kCpsrF | 0x13u));
        DUET_CHECK(!h.cpu.isThumb());
        DUET_CHECK(h.cpu.reg(0u) == 0u);
        DUET_CHECK(h.cpu.reg(1u) == 0u);

        // Bus state survives the CPU reset: BIOS loaded and readable, WRAMCNT
        // as configured.
        DUET_CHECK(h.memory().hasArm9Bios());
        DUET_CHECK(h.memory().wramControl() == 1u);
        std::uint32_t value = 0u;
        DUET_CHECK(h.memory().read32(kArm9, 0xFFFF0000u, value));
        DUET_CHECK(value == armMovImm(0u, 7u));

        // The reset fetch is uncached and executes the BIOS word.
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(0u) == 7u);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(h.observedFetches() == 1u);

        // CP15 is back at its reset values.
        DUET_CHECK(h.readC1() == 0x00002078u);
        DUET_CHECK(h.readCp15(9u, 1u, 0u) == 0x0000000Au);
        DUET_CHECK(h.readCp15(9u, 1u, 1u) == 0x0000000Cu);
        DUET_CHECK(h.readCp15(2u, 0u, 0u) == 0u);
        DUET_CHECK(h.readCp15(2u, 0u, 1u) == 0u);
        DUET_CHECK(h.readCp15(3u, 0u, 0u) == 0u);
        DUET_CHECK(h.readCp15(6u, 0u, 0u) == 0u);
        DUET_CHECK(h.readCp15(6u, 7u, 1u) == 0u);

        // TCM contents were cleared by reset.
        h.setItcm(kTcm32K);
        h.addC1(kC1ItcmEn);
        DUET_CHECK(armLoadWord(h, 0x00000040u, value) == StepResult::Ok);
        DUET_CHECK(value == 0u);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1DtcmEn);
        DUET_CHECK(armLoadWord(h, 0x027C0040u, value) == StepResult::Ok);
        DUET_CHECK(value == 0u);

        // No stale cached line survives reset: enabling the caches again
        // fetches the modified instruction from memory.
        h.enableCaches(0x01u, 0x01u, 0x00u);
        h.bus.clear();
        DUET_CHECK(h.stepArm(0x02000500u) == StepResult::Ok);
        DUET_CHECK(h.cpu.reg(1u) == 6u);
        DUET_CHECK(h.observedFetches() == 8u);
    }
}

// ---------------------------------------------------------------------------
// Area X: cross-cutting integration tests.
// ---------------------------------------------------------------------------

// BLX Rm (ARMv5T only; the ARM7TDMI takes an undefined instruction).
constexpr std::uint32_t armBlxReg(std::uint32_t rm) { return 0xE12FFF30u | (rm & 0xFu); }

// SUBS PC, LR, #imm (exception return restoring CPSR from SPSR).
constexpr std::uint32_t armSubsPcLr(std::uint32_t imm8) {
    return 0xE25EF000u | (imm8 & 0xFFu);
}

// LDR Rd, [PC, #imm] where imm is the byte offset from instr + 8.
constexpr std::uint32_t armLdrLiteral(std::uint32_t rd, std::uint32_t imm12) {
    return armSdtImm(0xEu, true, true, false, false, true, 15u, rd, imm12);
}

// MOVS PC, LR: exception return that restores CPSR from SPSR.
constexpr std::uint32_t armMovsPcLr() { return 0xE1B0F00Eu; }

// X-1: DS-like boot sequence. A synthetic high-vector BIOS9 runs a boot stub
// that configures CP15 (region 0 full access, DTCM 16 KiB at 0x027C0000,
// ITCM 32 KiB at 0, caches on, protection unit), publishes two small ITCM
// routines (the second reads a word from the DTCM), takes an SWI, unmasks
// IRQs, takes an IRQ whose handler uses a DTCM stack, calls the routines and
// finally settles on `B .`. (The DTCM is data-only: nothing executes from it.)
void testBootSequence() {
    SystemHarness h;

    // Vector table.
    h.bios9Word(0x0000u, armBranch(0xEu, false, 0x3Eu));  // 0xFFFF0000 -> 0xFFFF0100
    h.bios9Word(0x0008u, armBranch(0xEu, false, 0x7Cu));  // 0xFFFF0008 -> 0xFFFF0200
    h.bios9Word(0x0018u, armBranch(0xEu, false, 0x80u));  // 0xFFFF0018 -> 0xFFFF0220
    for (std::uint32_t vector = 0x04u; vector <= 0x1Cu; vector += 4u) {
        if (vector == 0x08u || vector == 0x18u || vector == 0x00u) {
            continue;
        }
        h.bios9Word(vector, 0xEAFFFFFEu);  // B .
    }

    // Boot stub at 0xFFFF0100.
    h.bios9Word(0x0100u, duet::test::mcrP15(0u, 6u, 0u, 0u));   // c6 region 0 <- R0
    h.bios9Word(0x0104u, duet::test::mcrP15(1u, 9u, 1u, 0u));   // c9 DTCM <- R1
    h.bios9Word(0x0108u, duet::test::mcrP15(2u, 9u, 1u, 1u));   // c9 ITCM <- R2
    h.bios9Word(0x010Cu, duet::test::mcrP15(3u, 2u, 0u, 0u));   // c2 data <- R3
    h.bios9Word(0x0110u, duet::test::mcrP15(3u, 2u, 0u, 1u));   // c2 instr <- R3
    h.bios9Word(0x0114u, duet::test::mcrP15(3u, 3u, 0u, 0u));   // c3 <- R3
    h.bios9Word(0x0118u, duet::test::mcrP15(4u, 1u, 0u, 0u));   // c1 <- R4
    h.bios9Word(0x011Cu, armLdrLiteral(4u, 0x1ECu));             // R4 = [0x310] = 0
    h.bios9Word(0x0120u, armLdrLiteral(5u, 0x1ECu));             // R5 = [0x314] = 0x027C0000
    h.bios9Word(0x0124u, armLdrLiteral(0u, 0x1D4u));             // R0 = [0x300]
    h.bios9Word(0x0128u, armSdtImm(0xEu, true, true, false, false, false, 4u, 0u, 0u));
    h.bios9Word(0x012Cu, armLdrLiteral(0u, 0x1D0u));             // R0 = [0x304]
    h.bios9Word(0x0130u, armSdtImm(0xEu, true, true, false, false, false, 4u, 0u, 4u));
    h.bios9Word(0x0134u, armLdrLiteral(7u, 0x1E4u));             // R7 = [0x320] = 0x41
    h.bios9Word(0x0138u, armSdtImm(0xEu, true, true, false, false, false, 5u, 7u, 0u));
    h.bios9Word(0x013Cu, armLdrLiteral(0u, 0x1C4u));             // R0 = [0x308]
    h.bios9Word(0x0140u, armSdtImm(0xEu, true, true, false, false, false, 4u, 0u, 8u));
    h.bios9Word(0x0144u, armLdrLiteral(0u, 0x1C0u));             // R0 = [0x30C]
    h.bios9Word(0x0148u, armSdtImm(0xEu, true, true, false, false, false, 4u, 0u, 0xCu));
    h.bios9Word(0x014Cu, armLdrLiteral(6u, 0x1C4u));             // R6 = [0x318] = 0x027C0200
    h.bios9Word(0x0150u, armAddImm(13u, 6u, 8u));                // SP = 0x027C0208
    h.bios9Word(0x0154u, duet::test::mrcP15(kCp, 13u, 0u, 1u));  // R12 = data PID
    h.bios9Word(0x0158u, armBlxReg(4u));                         // call ITCM routine at 0
    h.bios9Word(0x015Cu, armSwi(0xEu, 1u));                      // SWI #1
    h.bios9Word(0x0160u, armLdrLiteral(8u, 0x1B4u));             // R8 = [0x31C] = 0x53
    h.bios9Word(0x0164u, armMsrReg(0xEu, false, 0x1u, 8u));      // CPSR_c = I clear
    h.bios9Word(0x0168u, armBlxReg(4u));                         // call ITCM routine
    h.bios9Word(0x016Cu, armAddImm(6u, 4u, 8u));                 // R6 = 8
    h.bios9Word(0x0170u, armBlxReg(6u));                         // call ITCM routine at 8
    h.bios9Word(0x0174u, 0xEAFFFFFEu);                           // B .

    // SWI handler at 0xFFFF0200.
    h.bios9Word(0x0200u, armAddImm(11u, 11u, 1u));  // ADD R11, R11, #1
    h.bios9Word(0x0204u, armMovsPcLr());            // MOVS PC, LR

    // IRQ handler at 0xFFFF0220: push R0 on the DTCM stack, count, pop, return.
    h.bios9Word(0x0220u, armSdtImm(0xEu, true, false, false, true, false, 13u, 0u, 4u));
    h.bios9Word(0x0224u, armAddImm(11u, 11u, 1u));
    h.bios9Word(0x0228u, armSdtImm(0xEu, false, true, false, true, true, 13u, 0u, 4u));
    h.bios9Word(0x022Cu, armSubsPcLr(4u));

    // Literal pool at 0xFFFF0300.
    h.bios9Word(0x0300u, armAddImm(9u, 9u, 1u));  // ITCM routine 0: ADD R9, R9, #1
    h.bios9Word(0x0304u, armBx(0xEu, 14u));       //                  BX LR
    h.bios9Word(0x0308u, armSdtImm(0xEu, true, true, false, false, true, 5u, 10u, 0u));
    h.bios9Word(0x030Cu, armBx(0xEu, 14u));  // ITCM routine 8: LDR R10, [R5] ; BX LR
    h.bios9Word(0x0310u, 0u);                // ITCM base
    h.bios9Word(0x0314u, 0x027C0000u);       // DTCM base
    h.bios9Word(0x0318u, 0x027C0200u);       // DTCM stack top
    h.bios9Word(0x031Cu, 0x00000053u);       // Supervisor | F, I clear
    h.bios9Word(0x0320u, 0x00000041u);       // Word stored in the DTCM
    DUET_CHECK(h.loadBios9());

    // Host-side initial register values (the processor is at its reset state:
    // Supervisor, I and F set, PC = 0xFFFF0000).
    h.cpu.setReg(0u, 0x0000003Fu);  // c6 region 0: full 4 GiB, enabled
    h.cpu.setReg(1u, 0x027C000Au);  // DTCM 16 KiB at 0x027C0000
    h.cpu.setReg(2u, 0x0000000Cu);  // ITCM 32 KiB at 0
    h.cpu.setReg(3u, 0x00000001u);  // c2/c3 bitmap bit 0
    h.cpu.setReg(4u, 0x00057005u);  // c1: M | C | I | V | RR | DTCM | ITCM
    h.cpu.setReg(8u, 0u);
    h.cpu.setReg(9u, 0u);
    h.cpu.setReg(10u, 0u);
    h.cpu.setReg(11u, 0u);
    // The IRQ bank owns its own SP; point it into the DTCM.
    setMode(h.cpu, ProcessorMode::Irq);
    h.cpu.setReg(13u, 0x027C0200u);
    setMode(h.cpu, ProcessorMode::Supervisor);

    // Run the stub from the reset fetch of the high vector.
    int steps = 0;
    bool irqTaken = false;
    bool irqInjected = false;
    while (h.cpu.pc() != 0xFFFF0174u && steps < 200) {
        if (h.cpu.pc() == 0xFFFF0168u && !irqInjected) {
            // The MSR cleared I; the line is raised at the BLX so the IRQ is
            // taken at this instruction boundary instead of the BLX.
            h.cpu.setReg(0u, 0x12345678u);
            h.cpu.setIrqLine(true);
            irqInjected = true;
        }
        if (irqInjected && !irqTaken && h.cpu.mode() == ProcessorMode::Irq) {
            irqTaken = true;
            DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
            DUET_CHECK(h.cpu.reg(14u) == 0xFFFF016Cu);
            DUET_CHECK(h.cpu.spsr() == 0x00000053u);
            DUET_CHECK(h.cpu.cpsr() == (kCpsrF | kCpsrI | 0x12u));
            h.cpu.setIrqLine(false);
        }
        if (h.cpu.mode() != ProcessorMode::Irq && h.cpu.pc() != 0xFFFF0168u) {
            // Any other exception would be a bug: the stub is expected to
            // stay in Supervisor mode.
            DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        }
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        ++steps;
    }
    DUET_CHECK(steps < 200);
    DUET_CHECK(irqTaken);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0174u);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(h.cpu.cpsr() == 0x00000053u);
    DUET_CHECK(h.cpu.reg(9u) == 2u);
    DUET_CHECK(h.cpu.reg(10u) == 0x41u);
    DUET_CHECK(h.cpu.reg(11u) == 2u);
    DUET_CHECK(h.cpu.reg(0u) == 0x12345678u);
    DUET_CHECK(h.cpu.reg(12u) == 0u);
    DUET_CHECK(h.cpu.reg(13u) == 0x027C0208u);

    // CP15 state as programmed by the stub.
    const std::uint32_t c1 = h.readC1();
    DUET_CHECK((c1 & (kC1M | kC1C | kC1I | kC1V | kC1RR | kC1DtcmEn | kC1ItcmEn)) ==
               (kC1M | kC1C | kC1I | kC1V | kC1RR | kC1DtcmEn | kC1ItcmEn));

    // The IRQ handler's push landed on the DTCM stack word (DTCM content is
    // not in main RAM and is reachable through the CPU data path).
    std::uint32_t pushed = 0u;
    DUET_CHECK(armLoadWord(h, 0x027C01FCu, pushed) == StepResult::Ok);
    DUET_CHECK(pushed == 0x12345678u);

    // Memory outside the CPU was never touched by the ITCM/DTCM stores:
    // address 0 is still unmapped on the bus, and main RAM under the DTCM
    // base still reads zero.
    std::uint32_t hostWord = 0xAAAAAAAAu;
    DUET_CHECK(!h.tryPeek32(0x00000000u, hostWord));
    DUET_CHECK(hostWord == 0xAAAAAAAAu);
    DUET_CHECK(h.peek32(0x027C0000u) == 0u);
    DUET_CHECK(h.peek32(0x027C0100u) == 0u);
    DUET_CHECK(h.peek32(0x027C01FCu) == 0u);
}

// X-2: exceptions with the instruction and data caches and both TCMs enabled.
// Code lives in a cached main-RAM region, the stack lives in the DTCM, the
// FIQ handler lives in the ITCM, and an IRQ preempts an SWI handler after it
// unmasks interrupts.
void testInterruptsWithCachedCodeAndTcmStack() {
    SystemHarness h;
    constexpr std::uint32_t kCode = kICacheA;  // 0x02000200, cached code line
    constexpr std::uint32_t kItcmHandler = 0x00000040u;

    // Configure: region 0 full (cached), ITCM 32 KiB @0, DTCM 16 KiB at
    // 0x027C0000, write-back cache.
    h.setItcm(kTcm32K);
    h.setDtcm(kTcm16K, 0x027C0000u);
    h.enableCaches(0x01u, 0x01u, 0x01u, kC1DtcmEn | kC1ItcmEn | kC1V);
    // c1 now has V=1 from enableCaches; clear V so vectors are low and live
    // in the ITCM.
    h.removeC1(kC1V);

    // ITCM vector table and handlers (written through the CPU data path).
    // V=0, so the vectors at 0x0..0x1C are served by the ITCM, not BIOS.
    //   FIQ vector 0x1C: LDR PC,[PC,#-4] reads the handler pointer at 0x20.
    //   IRQ vector 0x18: B 0x00000060 (imm = (0x60 - 0x20) / 4 = 0x10)
    //   SWI vector 0x08: B 0x00000080 (imm = (0x80 - 0x10) / 4 = 0x1C)
    DUET_CHECK(armStoreWord(h, 0x0000001Cu,
                            armSdtImm(0xEu, true, false, false, false, true, 15u, 15u, 4u)) ==
               StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000020u, kItcmHandler) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000018u, armBranch(0xEu, false, 0x10u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000008u, armBranch(0xEu, false, 0x1Cu)) == StepResult::Ok);

    // IRQ handler at 0x60: STR R0,[SP,#-4]! ; ADD R11,R11,#1 ; LDR R0,[SP],#4 ;
    // SUBS PC,LR,#4
    DUET_CHECK(armStoreWord(h, 0x00000060u,
                            armSdtImm(0xEu, true, false, false, true, false, 13u, 0u, 4u)) ==
               StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000064u, armAddImm(11u, 11u, 1u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000068u,
                            armSdtImm(0xEu, false, true, false, true, true, 13u, 0u, 4u)) ==
               StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x0000006Cu, armSubsPcLr(4u)) == StepResult::Ok);

    // SWI shim at 0x80: MOV R8, #0x53 (LDR literal from 0x98? use MOV with
    // rotate: 0x53 is directly encodable) ; MSR CPSR_c, R8 ; ADD R11,R11,#1 ;
    // MOVS PC, LR.
    DUET_CHECK(armStoreWord(h, 0x00000080u, armMovImm(8u, 0x53u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000084u, armMsrReg(0xEu, false, 0x1u, 8u)) == StepResult::Ok);
    // Mark a flag at ITCM 0x90 so the test can tell the handler got past the
    // unmasking MSR before the IRQ preempted it: STR R0,[R9].
    DUET_CHECK(armStoreWord(h, 0x00000088u, armSdtImm(0xEu, true, true, false, false, false,
                                                      9u, 0u, 0u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x0000008Cu, armAddImm(11u, 11u, 1u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000090u, armMovsPcLr()) == StepResult::Ok);

    // FIQ handler at 0x40: ADD R10,R10,#1 ; SUBS PC,LR,#4.
    DUET_CHECK(armStoreWord(h, 0x00000040u, armAddImm(10u, 10u, 1u)) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x00000044u, armSubsPcLr(4u)) == StepResult::Ok);

    // Cached code at 0x02000200: SWI #0 ; MOV R7,#1 ; B .
    h.poke32(kCode + 0u, armSwi(0xEu, 0u));
    h.poke32(kCode + 4u, armMovImm(7u, 1u));
    h.poke32(kCode + 8u, 0xEAFFFFFEu);

    // Supervisor stack in DTCM; R9 points at a DTCM flag word.
    h.cpu.setReg(13u, 0x027C0200u);
    h.cpu.setReg(9u, 0x027C0100u);
    h.cpu.setReg(10u, 0u);
    h.cpu.setReg(11u, 0u);
    h.cpu.setReg(0u, 0xCAFEBABEu);

    // System mode (I and F clear) runs the cached code; a pending IRQ is
    // raised right after the SWI handler clears I.
    const std::uint32_t systemCpsr = static_cast<std::uint32_t>(ProcessorMode::System);
    h.cpu.setCpsr(systemCpsr);
    h.cpu.setReg(7u, 0u);

    // Execute from cached main RAM. First fetch fills the I-cache line.
    DUET_CHECK(h.stepArm(kCode) == StepResult::Ok);  // SWI #0
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(h.cpu.pc() == 0x00000008u);
    DUET_CHECK(h.cpu.reg(14u) == kCode + 4u);
    DUET_CHECK(h.cpu.spsr() == systemCpsr);

    // IRQ pending while the handler starts (I set on entry, so it waits).
    h.cpu.setIrqLine(true);
    // 0x08: B 0x80
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.pc() == 0x00000080u);
    // 0x80: MOV R8, #0x53
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(8u) == 0x53u);
    // 0x84: MSR CPSR_c, R8 -> I clear (F stays set)
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.cpsr() == 0x00000053u);
    DUET_CHECK(h.cpu.pc() == 0x00000088u);

    // Next boundary: the pending IRQ preempts the SWI handler. The IRQ
    // handler runs from the ITCM with its stack in the DTCM.
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
    DUET_CHECK(h.cpu.pc() == 0x00000018u);
    DUET_CHECK(h.cpu.reg(14u) == 0x00000088u + 4u);
    DUET_CHECK(h.cpu.spsr() == 0x00000053u);
    // IRQ bank SP: point it into the DTCM stack area before the handler
    // executes. (Real code initialises it in boot; the test sets it here.)
    h.cpu.setReg(13u, 0x027C0300u);
    h.cpu.setIrqLine(false);

    // 0x18: B 0x60
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.pc() == 0x00000060u);
    // 0x60: STR R0,[SP,#-4]!
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(13u) == 0x027C02FCu);
    // 0x64: ADD R11,R11,#1
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(11u) == 1u);
    // 0x68: LDR R0,[SP],#4
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(13u) == 0x027C0300u);
    DUET_CHECK(h.cpu.reg(0u) == 0xCAFEBABEu);
    // 0x6C: SUBS PC,LR,#4 -> back to 0x88 with CPSR 0x53
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(h.cpu.pc() == 0x00000088u);
    DUET_CHECK(h.cpu.cpsr() == 0x00000053u);

    // 0x88: STR R0,[R9] -> flag word in DTCM; 0x8C: ADD R11,R11,#1 (R11 = 2)
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(11u) == 2u);
    // 0x90: MOVS PC,LR -> return to cached code with System CPSR restored.
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
    DUET_CHECK(h.cpu.pc() == kCode + 4u);
    DUET_CHECK(h.cpu.cpsr() == systemCpsr);

    // The flag written by the SWI handler after the IRQ return is in DTCM.
    // (The probe overwrites PC with its own address, so restore PC below.)
    std::uint32_t flag = 0u;
    DUET_CHECK(armLoadWord(h, 0x027C0100u, flag) == StepResult::Ok);
    DUET_CHECK(flag == 0xCAFEBABEu);

    // Resume in the cached line: the next instruction executes from the
    // I-cache without a bus fetch.
    h.cpu.setPc(kCode + 4u);
    h.bus.clear();
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(7u) == 1u);
    DUET_CHECK(h.cpu.pc() == kCode + 8u);
    DUET_CHECK(h.observedFetches() == 0u);

    // The IRQ handler's push left the value on the DTCM stack.
    DUET_CHECK(armLoadWord(h, 0x027C02FCu, flag) == StepResult::Ok);
    DUET_CHECK(flag == 0xCAFEBABEu);

    // FIQ from the same cached code: take it at a boundary, run the ITCM
    // handler (selected through the low-vector LDR PC,[PC,#-4] with the
    // handler in the ITCM), and return via SUBS PC,LR,#4.
    h.cpu.setCpsr(systemCpsr & ~kCpsrF);
    h.cpu.setPc(kCode);
    h.cpu.setFiqLine(true);
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Fiq);
    DUET_CHECK(h.cpu.pc() == 0x0000001Cu);
    DUET_CHECK(h.cpu.reg(14u) == kCode + 4u);
    DUET_CHECK(h.cpu.spsr() == (systemCpsr & ~kCpsrF));
    h.cpu.setFiqLine(false);
    // 0x1C: LDR PC,[PC,#-4] -> address 0x1C+8-4 = 0x20 -> handler 0x40.
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.pc() == kItcmHandler);
    // 0x40: ADD R10,R10,#1
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(10u) == 1u);
    // 0x44: SUBS PC,LR,#4 -> back to kCode in System mode with flags.
    DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
    DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
    DUET_CHECK(h.cpu.pc() == kCode);
    DUET_CHECK(h.cpu.cpsr() == (systemCpsr & ~kCpsrF));
}

// X-3: write-back data cache faults.
void testWriteBackCacheFaults() {
    // (a) Store miss on a failing address: the store goes straight to the
    // bus, aborts, leaves registers unchanged and installs no line.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);  // Write-back on region 0.
        h.poke32(kDCacheA, 0x11223344u);
        h.bus.clear();
        h.bus.failWriteAt(kDCacheA);
        h.cpu.setReg(2u, 0xDEADBEEFu);
        h.cpu.setReg(1u, kDCacheA);
        const std::uint32_t before = h.cpu.cpsr();
        DUET_CHECK(h.stepArm(kProbeStoreWord) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeStoreWord + 8u);
        DUET_CHECK(h.cpu.reg(1u) == kDCacheA);
        DUET_CHECK(h.cpu.reg(2u) == 0xDEADBEEFu);
        DUET_CHECK(h.cpu.spsr() == before);
        DUET_CHECK(h.peek32(kDCacheA) == 0x11223344u);

        // No line was installed: a subsequent load fills from memory and
        // returns the old value (one read32 per word of the line, including
        // the faulting address, now without the injected failure).
        backToSupervisor(h);
        h.cpu.setCpsr(before | 0u);
        h.bus.clearFaults();
        h.bus.clear();
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
        DUET_CHECK(value == 0x11223344u);
        std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 8u);
        if (data.size() == 8u) {
            for (std::uint32_t word = 0u; word < 8u; ++word) {
                DUET_CHECK(data[word].kind == SpyAccess::Kind::Read32);
                DUET_CHECK(data[word].address == kDCacheA + word * 4u);
            }
        }
    }

    // (b) A dirty resident line evicted by a later fill whose write-back
    // fails: the fill itself does not fault (no abort), the dirty data is
    // lost, and the new line replaces it.
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        h.poke32(kDCacheA, 0x01020304u);
        // Load through the cache: fills the line, then write hits the line
        // and marks it dirty (no bus write).
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x01020304u);
        h.bus.clear();
        DUET_CHECK(armStoreWord(h, kDCacheA, 0xAABBCCDDu) == StepResult::Ok);
        DUET_CHECK(observedData(h).empty());
        DUET_CHECK(h.peek32(kDCacheA) == 0x01020304u);  // memory still old

        // Three more lines in the same set fill the other ways; the fourth
        // makes kDCacheA the victim (round robin).
        for (std::uint32_t i = 1u; i <= 3u; ++i) {
            const std::uint32_t line = kDCacheA + i * kDCacheStride;
            h.poke32(line, 0x1000u + i);
            DUET_CHECK(cachedLoad(h, line) == 0x1000u + i);
        }
        // Fifth line in the same set: the victim is kDCacheA (dirty). Make
        // its write-back fail.
        const std::uint32_t newLine = kDCacheA + 4u * kDCacheStride;
        h.poke32(newLine, 0x55555555u);
        h.bus.clear();
        h.bus.failWriteLineAt(kDCacheA);
        DUET_CHECK(cachedLoad(h, newLine) == 0x55555555u);  // No abort.
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        // The dirty value never reached memory.
        DUET_CHECK(h.peek32(kDCacheA) == 0x01020304u);
        // kDCacheA now misses and refetches the old memory value.
        h.bus.clearFaults();
        h.bus.clear();
        DUET_CHECK(cachedLoad(h, kDCacheA) == 0x01020304u);
    }

    // (c) Fill fault mid-line: a data read whose second word fails aborts and
    // installs no partial line; a dirty victim in the chosen way is left
    // untouched (its data survives a later clean).
    {
        SystemHarness h;
        enableDataCache(h, 0x01u);
        const std::uint32_t dirtyLine = kDCacheA;  // First line of set 5.
        h.poke32(dirtyLine, 0x77777777u);
        DUET_CHECK(cachedLoad(h, dirtyLine) == 0x77777777u);
        DUET_CHECK(armStoreWord(h, dirtyLine, 0x88888888u) == StepResult::Ok);
        DUET_CHECK(h.peek32(dirtyLine) == 0x77777777u);

        // A second line in the same set; its second word read fails. The
        // replacement pointer is on way 1, so the dirty line (way 0) is not
        // even the victim; even so nothing may change on the abort.
        const std::uint32_t victimLine = kDCacheA + kDCacheStride;
        h.poke32(victimLine, 0x99999999u);
        h.poke32(victimLine + 4u, 0x99999999u);
        h.bus.clear();
        h.bus.failReadAt(victimLine + 4u);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, victimLine, value) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeLoadWord + 8u);
        backToSupervisor(h);

        // The dirty line still holds its dirty value; a clean writes it.
        h.bus.clearFaults();
        h.bus.clear();
        DUET_CHECK(h.mcr(7u, 10u, 1u, dirtyLine));
        DUET_CHECK(h.peek32(dirtyLine) == 0x88888888u);

        // And the failed line is not resident: reading it now refills the
        // whole line from memory.
        h.bus.clear();
        h.poke32(victimLine, 0x42424242u);
        DUET_CHECK(cachedLoad(h, victimLine) == 0x42424242u);
        std::vector<SpyAccess> data = observedData(h);
        DUET_CHECK(data.size() == 8u);
    }
}

// X-4: low vectors served from the ITCM while the DTCM sits elsewhere, and
// the DTCM at address 0 never providing vectors.
void testItcmLowVectorsWithDtcm() {
    // V=0, ITCM at 0 with handlers; DTCM at 0x027C0000.
    {
        SystemHarness h;
        h.setItcm(kTcm32K);
        h.setDtcm(kTcm16K, 0x027C0000u);
        h.addC1(kC1ItcmEn | kC1DtcmEn);
        h.removeC1(kC1V);

        // Vectors branch to handlers placed above the vector table:
        //   0x04 -> 0x30 (undefined), 0x18 -> 0x40 (IRQ), 0x1C -> 0x48 (FIQ).
        // Each handler is ADD R7,R7,#1 ; SUBS PC,LR,#4. (R7 is not banked in
        // any mode, so the shared counter works in Undef, IRQ and FIQ alike.)
        DUET_CHECK(armStoreWord(h, 0x00000004u, armBranch(0xEu, false, 9u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000018u, armBranch(0xEu, false, 8u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x0000001Cu, armBranch(0xEu, false, 9u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000030u, armAddImm(7u, 7u, 1u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000034u, armSubsPcLr(4u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000040u, armAddImm(7u, 7u, 1u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000044u, armSubsPcLr(4u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x00000048u, armAddImm(7u, 7u, 1u)) == StepResult::Ok);
        DUET_CHECK(armStoreWord(h, 0x0000004Cu, armSubsPcLr(4u)) == StepResult::Ok);

        h.cpu.setReg(7u, 0u);

        // Undef.
        h.poke32(kProbeScratch, 0xE7F000F0u);
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.pc() == 0x00000004u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // B 0x30
        DUET_CHECK(h.cpu.pc() == 0x00000030u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // ADD R7
        DUET_CHECK(h.cpu.reg(7u) == 1u);
        DUET_CHECK(h.observedEmpty());
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // SUBS PC,LR,#4
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kProbeScratch);
        DUET_CHECK(h.observedEmpty());

        // IRQ.
        h.cpu.setCpsr(h.cpu.cpsr() & ~(kCpsrI | kCpsrF));
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0x00000018u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // B 0x40
        DUET_CHECK(h.cpu.pc() == 0x00000040u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // ADD R7
        DUET_CHECK(h.cpu.reg(7u) == 2u);
        DUET_CHECK(h.observedEmpty());
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // SUBS PC,LR,#4
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.observedEmpty());

        // FIQ.
        h.cpu.setCpsr(h.cpu.cpsr() & ~kCpsrF);
        h.cpu.setFiqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setFiqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(h.cpu.pc() == 0x0000001Cu);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // B 0x48
        DUET_CHECK(h.cpu.pc() == 0x00000048u);
        h.bus.clear();
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // ADD R7
        DUET_CHECK(h.cpu.reg(7u) == 3u);
        DUET_CHECK(h.observedEmpty());
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // SUBS PC,LR,#4
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.observedEmpty());

        // DTCM content at 0x027C0000 is separate from the ITCM.
        DUET_CHECK(armStoreWord(h, 0x027C0000u, 0x12344321u) == StepResult::Ok);
        std::uint32_t value = 0u;
        DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
        DUET_CHECK(value == 0x12344321u);
        // Address 0x30 still holds the ITCM handler code (ADD R7,R7,#1).
        DUET_CHECK(armLoadWord(h, 0x00000030u, value) == StepResult::Ok);
        DUET_CHECK(value == armAddImm(7u, 7u, 1u));
    }

    // DTCM at address 0 does not provide vectors. With the ITCM disabled and
    // V=0, an SWI vectors to 0x8 which is unmapped: the vector fetch raises
    // a prefetch abort at 0x0C, which is also unmapped, and so on.
    {
        SystemHarness h;
        h.setDtcm(kTcm16K, 0x00000000u);
        h.addC1(kC1DtcmEn);
        h.removeC1(kC1V);
        // Put a handler-looking word in the DTCM at the vector address.
        DUET_CHECK(armStoreWord(h, 0x00000008u, armAddImm(8u, 8u, 1u)) == StepResult::Ok);
        h.poke32(kProbeScratch, armSwi(0xEu, 1u));
        DUET_CHECK(h.stepArm(kProbeScratch) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0x00000008u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        h.cpu.setReg(8u, 0u);

        // Vector fetch at 0x8 goes to the bus (DTCM never serves fetches)
        // where ARM9 has nothing mapped: prefetch abort at 0x0C.
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.cpu.reg(8u) == 0u);
        // Next fetch at 0x0C fails too.
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0x0000000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x00000010u);
    }
}

// Forwards every access to a SpyBus, but asserts the CPU's IRQ line on the
// first write to `address`. Used to model an interrupt arriving while a
// multi-word store is already in progress.
struct IrqAssertBus final : public duet::cpu::Bus {
    SpyBus& inner;
    Cpu* cpu = nullptr;
    std::uint32_t address = 0u;
    bool fired = false;

    explicit IrqAssertBus(SpyBus& bus) : inner(bus) {}

    bool fetch16(CpuModel c, std::uint32_t a, std::uint16_t& v) const override {
        return inner.fetch16(c, a, v);
    }
    bool fetch32(CpuModel c, std::uint32_t a, std::uint32_t& v) const override {
        return inner.fetch32(c, a, v);
    }
    bool read8(CpuModel c, std::uint32_t a, std::uint8_t& v) const override {
        return inner.read8(c, a, v);
    }
    bool read16(CpuModel c, std::uint32_t a, std::uint16_t& v) const override {
        return inner.read16(c, a, v);
    }
    bool read32(CpuModel c, std::uint32_t a, std::uint32_t& v) const override {
        return inner.read32(c, a, v);
    }
    bool write8(CpuModel c, std::uint32_t a, std::uint8_t v) override {
        return inner.write8(c, a, v);
    }
    bool write16(CpuModel c, std::uint32_t a, std::uint16_t v) override {
        return inner.write16(c, a, v);
    }
    bool write32(CpuModel c, std::uint32_t a, std::uint32_t v) override {
        if (!fired && a == address && cpu != nullptr) {
            fired = true;
            cpu->setIrqLine(true);
        }
        return inner.write32(c, a, v);
    }
};

// X-5: multi-word store partial abort with a pending IRQ. When the interrupt
// arrives during a failing STM, the data abort wins (LR_abt = instr + 8,
// earlier words remain, no write-back) and the IRQ stays deferred until the
// abort handler returns with I clear. A pre-existing pending IRQ instead
// preempts the STM at the boundary with LR_irq = STM address + 4.
void testMultiWordStorePartialAbortWithPendingIrq() {
    auto setupBios = [](SystemHarness& h) {
        h.bios9Word(0x0010u, armSubsPcLr(8u));            // abort: SUBS PC,LR,#8
        h.bios9Word(0x0018u, armBranch(0xEu, false, 8u)); // B 0xFFFF0040
        h.bios9Word(0x0040u, armAddImm(10u, 10u, 1u));    // ADD R10,R10,#1
        h.bios9Word(0x0044u, armSubsPcLr(4u));            // SUBS PC,LR,#4
        DUET_CHECK(h.loadBios9());
    };

    // Variant 1: the IRQ line rises during the STM.
    {
        SystemHarness h;
        setupBios(h);
        constexpr std::uint32_t kStm = kProbeScratch;
        constexpr std::uint32_t kBase = 0x02001000u;
        h.poke32(kStm, armBlock(0xEu, false, true, false, true, false, 0u, 0x001Eu));
        h.cpu.setCpsr(0x00000053u);  // Supervisor, I clear, F set
        h.cpu.setReg(0u, kBase);
        h.cpu.setReg(1u, 0x11111111u);
        h.cpu.setReg(2u, 0x22222222u);
        h.cpu.setReg(3u, 0x33333333u);
        h.cpu.setReg(4u, 0x44444444u);
        h.cpu.setReg(10u, 0u);
        h.cpu.setPc(kStm);
        IrqAssertBus bus(h.bus);
        bus.cpu = &h.cpu;
        bus.address = kBase + 4u;
        h.bus.failWriteAt(kBase + 4u);

        DUET_CHECK(h.cpu.step(bus) == StepResult::Ok);
        DUET_CHECK(bus.fired);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kStm + 8u);
        DUET_CHECK(h.cpu.spsr() == 0x00000053u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | kCpsrF | 0x17u));
        DUET_CHECK(h.cpu.reg(0u) == kBase);  // No write-back on the abort.
        DUET_CHECK(h.cpu.reg(10u) == 0u);
        DUET_CHECK(h.cpu.irqLine());
        // The first word reached memory; the failing word and every later
        // word did not.
        DUET_CHECK(h.peek32(kBase) == 0x11111111u);
        DUET_CHECK(h.peek32(kBase + 4u) == 0u);
        DUET_CHECK(h.peek32(kBase + 8u) == 0u);
        DUET_CHECK(h.peek32(kBase + 0xCu) == 0u);

        // Abort handler returns to the STM with I clear; the still-pending
        // IRQ is taken at that boundary, before the STM re-executes.
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // SUBS PC,LR,#8
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kStm);
        DUET_CHECK(h.cpu.cpsr() == 0x00000053u);
        DUET_CHECK(h.cpu.reg(10u) == 0u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // IRQ
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kStm + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x00000053u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | kCpsrF | 0x12u));
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // B 0xFFFF0040
        DUET_CHECK(h.cpu.pc() == 0xFFFF0040u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // ADD R10
        DUET_CHECK(h.cpu.reg(10u) == 1u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // SUBS PC,LR,#4
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kStm);
        DUET_CHECK(h.cpu.cpsr() == 0x00000053u);
        // The STM was not re-executed after the abort return.
        DUET_CHECK(h.peek32(kBase) == 0x11111111u);
        DUET_CHECK(h.peek32(kBase + 4u) == 0u);
    }

    // Variant 2: IRQ is already pending at the boundary before the STM.
    {
        SystemHarness h;
        setupBios(h);
        constexpr std::uint32_t kStm = kProbeScratch;
        constexpr std::uint32_t kBase = 0x02001000u;
        h.poke32(kStm, armBlock(0xEu, false, true, false, true, false, 0u, 0x001Eu));
        h.bus.failWriteAt(kBase + 4u);
        h.cpu.setCpsr(0x00000053u);
        h.cpu.setReg(0u, kBase);
        h.cpu.setReg(1u, 0x11111111u);
        h.cpu.setReg(2u, 0x22222222u);
        h.cpu.setReg(3u, 0x33333333u);
        h.cpu.setReg(4u, 0x44444444u);
        h.cpu.setPc(kStm);
        h.cpu.setIrqLine(true);

        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kStm + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x00000053u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | kCpsrF | 0x12u));
        DUET_CHECK(h.cpu.reg(0u) == kBase);
        DUET_CHECK(h.peek32(kBase) == 0u);
        DUET_CHECK(h.peek32(kBase + 4u) == 0u);
    }
}

// Installs a standard high-vector BIOS9 table whose vectors return directly:
// undef/SWI via MOVS PC,LR and aborts/IRQ/FIQ via SUBS PC,LR,#4 or #8.
void installReturnVectors(SystemHarness& h) {
    h.bios9Word(0x0004u, armMovsPcLr());
    h.bios9Word(0x0008u, armMovsPcLr());
    h.bios9Word(0x000Cu, armSubsPcLr(4u));
    h.bios9Word(0x0010u, armSubsPcLr(8u));
    h.bios9Word(0x0018u, armSubsPcLr(4u));
    h.bios9Word(0x001Cu, armSubsPcLr(4u));
}

// X-6: exception return matrix. Every exception is taken from ARM and from
// Thumb source state, returned from with the matching privileged return
// instruction, and checked for exact LR/SPSR/CPSR restoration (including the
// T bit) as well as mode-banked register restoration. LDM(3) restores the
// CPSR from the SPSR; plain LDM {PC} on ARM9 interworks on bit 0 without
// touching CPSR, while ARM7 stays in ARM state and word-aligns the target.
void testExceptionReturnMatrix() {
    // ARM source state.
    {
        SystemHarness h;
        installReturnVectors(h);
        DUET_CHECK(h.loadBios9());
        constexpr std::uint32_t kSrc = kProbeScratch;

        // Banked registers for the IRQ, FIQ and Supervisor modes.
        setMode(h.cpu, ProcessorMode::Irq);
        h.cpu.setReg(13u, 0x33330000u);
        h.cpu.setReg(14u, 0x44440000u);
        setMode(h.cpu, ProcessorMode::Fiq);
        h.cpu.setReg(13u, 0x55550000u);
        h.cpu.setReg(14u, 0x66660000u);
        h.cpu.setReg(8u, 0x77770000u);
        setMode(h.cpu, ProcessorMode::Supervisor);
        h.cpu.setReg(13u, 0x11110000u);
        h.cpu.setReg(14u, 0x22220000u);
        h.cpu.setReg(8u, 0x88880000u);

        // Undefined (ARM): UDF, return MOVS PC,LR.
        h.poke32(kSrc, 0xE7F000F0u);
        h.cpu.setCpsr(0x00000013u);  // Supervisor, I/F clear, ARM
        DUET_CHECK(h.stepArm(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x00000013u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x1Bu));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kSrc + 4u);
        DUET_CHECK(h.cpu.cpsr() == 0x00000013u);

        // SWI (ARM): return MOVS PC,LR to System mode.
        h.poke32(kSrc, armSwi(0xEu, 5u));
        h.cpu.setCpsr(0x0000001Fu);  // System, I/F clear
        DUET_CHECK(h.stepArm(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x0000001Fu);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x13u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
        DUET_CHECK(h.cpu.pc() == kSrc + 4u);
        DUET_CHECK(h.cpu.cpsr() == 0x0000001Fu);

        // Prefetch abort (ARM): return SUBS PC,LR,#4.
        h.cpu.setCpsr(0x00000013u);
        h.cpu.setPc(0x05000000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x05000004u);
        DUET_CHECK(h.cpu.spsr() == 0x00000013u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x17u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == 0x05000000u);
        DUET_CHECK(h.cpu.cpsr() == 0x00000013u);

        // Data abort (ARM): return SUBS PC,LR,#8 re-enters the LDR.
        h.poke32(kSrc, armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u));
        h.cpu.setCpsr(0x0000001Fu);
        h.cpu.setReg(1u, 0x05000000u);
        h.cpu.setReg(0u, 0xAAAAAAAAu);
        DUET_CHECK(h.stepArm(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 8u);
        DUET_CHECK(h.cpu.spsr() == 0x0000001Fu);
        DUET_CHECK(h.cpu.reg(0u) == 0xAAAAAAAAu);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x17u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
        DUET_CHECK(h.cpu.pc() == kSrc);
        DUET_CHECK(h.cpu.cpsr() == 0x0000001Fu);

        // IRQ (ARM): return SUBS PC,LR,#4; IRQ-banked SP and restored
        // Supervisor banked SP/LR. (The SWI above overwrote LR_svc, so
        // restore the Supervisor sentinel first, in Supervisor mode.)
        h.cpu.setCpsr(0x00000013u);
        h.cpu.setReg(14u, 0x22220000u);
        h.cpu.setPc(kSrc);
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x00000013u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x12u));
        DUET_CHECK(h.cpu.reg(13u) == 0x33330000u);
        DUET_CHECK(h.cpu.reg(8u) == 0x88880000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kSrc);
        DUET_CHECK(h.cpu.cpsr() == 0x00000013u);
        DUET_CHECK(h.cpu.reg(13u) == 0x11110000u);
        DUET_CHECK(h.cpu.reg(14u) == 0x22220000u);
        DUET_CHECK(h.cpu.reg(8u) == 0x88880000u);

        // FIQ (ARM): return SUBS PC,LR,#4; FIQ-banked SP and R8, restored
        // Supervisor banked SP/LR/R8.
        h.cpu.setCpsr(0x00000013u);
        h.cpu.setPc(kSrc);
        h.cpu.setFiqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setFiqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF001Cu);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x00000013u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | kCpsrF | 0x11u));
        DUET_CHECK(h.cpu.reg(13u) == 0x55550000u);
        DUET_CHECK(h.cpu.reg(8u) == 0x77770000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.pc() == kSrc);
        DUET_CHECK(h.cpu.cpsr() == 0x00000013u);
        DUET_CHECK(h.cpu.reg(13u) == 0x11110000u);
        DUET_CHECK(h.cpu.reg(14u) == 0x22220000u);
        DUET_CHECK(h.cpu.reg(8u) == 0x88880000u);
    }

    // Thumb source state.
    {
        SystemHarness h;
        installReturnVectors(h);
        DUET_CHECK(h.loadBios9());
        constexpr std::uint32_t kSrc = kProbeScratch;

        // Undefined (Thumb): return MOVS PC,LR restores T and the PC.
        h.poke16(kSrc, 0xDE00u);
        h.cpu.setCpsr(0x00000033u);  // Thumb, Supervisor, I/F clear
        DUET_CHECK(h.stepThumb(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Undefined);
        DUET_CHECK(h.cpu.isThumb() == false);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0004u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 2u);
        DUET_CHECK(h.cpu.spsr() == 0x00000033u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x1Bu));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == kSrc + 2u);
        DUET_CHECK(h.cpu.cpsr() == 0x00000033u);

        // SWI (Thumb): return MOVS PC,LR to System mode, T set.
        h.poke16(kSrc, thumbSwi(3u));
        h.cpu.setCpsr(0x0000003Fu);  // Thumb, System, I/F clear
        DUET_CHECK(h.stepThumb(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.isThumb() == false);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0008u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 2u);
        DUET_CHECK(h.cpu.spsr() == 0x0000003Fu);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x13u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == kSrc + 2u);
        DUET_CHECK(h.cpu.cpsr() == 0x0000003Fu);

        // Prefetch abort (Thumb): return SUBS PC,LR,#4 restores T.
        h.cpu.setCpsr(0x00000033u);
        h.cpu.setPc(0x05000000u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF000Cu);
        DUET_CHECK(h.cpu.reg(14u) == 0x05000004u);
        DUET_CHECK(h.cpu.spsr() == 0x00000033u);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x17u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == 0x05000000u);
        DUET_CHECK(h.cpu.cpsr() == 0x00000033u);

        // Data abort (Thumb): return SUBS PC,LR,#8 re-enters the LDR.
        h.poke16(kSrc, thumbImmWordByte(false, true, 0u, 1u, 0u));
        h.cpu.setCpsr(0x0000003Fu);
        h.cpu.setReg(1u, 0x05000000u);
        h.cpu.setReg(0u, 0xAAAAAAAAu);
        DUET_CHECK(h.stepThumb(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0010u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 8u);
        DUET_CHECK(h.cpu.spsr() == 0x0000003Fu);
        DUET_CHECK(h.cpu.reg(0u) == 0xAAAAAAAAu);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x17u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == kSrc);
        DUET_CHECK(h.cpu.cpsr() == 0x0000003Fu);

        // IRQ (Thumb): taken at the boundary before the instruction runs and
        // returned with SUBS PC,LR,#4 restoring T.
        h.poke16(kSrc, thumbMovImm(0u, 1u));
        h.cpu.setCpsr(0x0000003Fu);
        h.cpu.setPc(kSrc);
        h.cpu.setReg(0u, 0u);
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.isThumb() == false);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x0000003Fu);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | 0x12u));
        DUET_CHECK(h.cpu.reg(0u) == 0u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == kSrc);
        DUET_CHECK(h.cpu.cpsr() == 0x0000003Fu);

        // FIQ (Thumb): F set on entry, T and mode restored on return.
        h.cpu.setCpsr(0x0000003Fu);
        h.cpu.setPc(kSrc);
        h.cpu.setFiqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setFiqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Fiq);
        DUET_CHECK(h.cpu.isThumb() == false);
        DUET_CHECK(h.cpu.pc() == 0xFFFF001Cu);
        DUET_CHECK(h.cpu.reg(14u) == kSrc + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x0000003Fu);
        DUET_CHECK(h.cpu.cpsr() == (kCpsrI | kCpsrF | 0x11u));
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::System);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == kSrc);
        DUET_CHECK(h.cpu.cpsr() == 0x0000003Fu);
    }

    // LDM(3) return: LDMIA R0,{R1,PC}^ restores the CPSR from the SPSR,
    // including T, and resumes at the loaded address.
    {
        SystemHarness h;
        h.bios9Word(0x0018u, armBranch(0xEu, false, 8u));  // IRQ -> 0xFFFF0040
        h.bios9Word(0x0040u, armBlock(0xEu, false, true, true, false, true, 0u, 0x8002u));
        DUET_CHECK(h.loadBios9());
        constexpr std::uint32_t kFrame = 0x02000640u;
        constexpr std::uint32_t kTarget = 0x020003D0u;
        h.poke32(kFrame, 0x12345678u);  // loaded into R1
        h.poke32(kFrame + 4u, kTarget); // loaded into PC
        h.poke16(kTarget, thumbMovImm(6u, 0x77u));
        h.poke16(kProbeScratch, thumbMovImm(0u, 0x11u));
        h.cpu.setCpsr(0x00000033u);  // Thumb, Supervisor, I/F clear
        h.cpu.setPc(kProbeScratch);
        h.cpu.setReg(0u, kFrame);
        h.cpu.setReg(1u, 0u);
        h.cpu.setReg(6u, 0u);
        h.cpu.setIrqLine(true);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);
        h.cpu.setIrqLine(false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Irq);
        DUET_CHECK(h.cpu.pc() == 0xFFFF0018u);
        DUET_CHECK(h.cpu.reg(14u) == kProbeScratch + 4u);
        DUET_CHECK(h.cpu.spsr() == 0x00000033u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // B 0xFFFF0040
        DUET_CHECK(h.cpu.pc() == 0xFFFF0040u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // LDM(3)
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.pc() == kTarget);
        DUET_CHECK(h.cpu.cpsr() == 0x00000033u);
        DUET_CHECK(h.cpu.reg(1u) == 0x12345678u);
        DUET_CHECK(h.cpu.reg(6u) == 0u);
        // Back in Supervisor mode: its banked SP/LR/SPSR are the reset
        // values, not the IRQ handler's.
        DUET_CHECK(h.cpu.reg(13u) == 0u);
        DUET_CHECK(h.cpu.reg(14u) == 0u);
        DUET_CHECK(h.cpu.spsr() == 0u);
        DUET_CHECK(h.cpu.step(h.bus) == StepResult::Ok);  // Thumb MOV R6,#0x77
        DUET_CHECK(h.cpu.reg(6u) == 0x77u);
        DUET_CHECK(h.cpu.pc() == kTarget + 2u);
    }

    // Plain LDM {PC} without S: ARM9 interworks on bit 0 and leaves the CPSR
    // alone; ARM7 always stays in ARM state and word-aligns the target.
    {
        SystemHarness h(kArm9);
        constexpr std::uint32_t kSrc = kProbeScratch;
        constexpr std::uint32_t kLit = 0x02000600u;
        h.poke32(kSrc, armBlock(0xEu, false, true, false, false, true, 0u, 0x8000u));
        h.poke32(kLit, 0x02000801u);
        h.cpu.setCpsr(0x00000053u);  // Supervisor, F set, ARM
        h.cpu.setReg(0u, kLit);
        DUET_CHECK(h.stepArm(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0x02000800u);
        DUET_CHECK(h.cpu.isThumb() == true);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.cpsr() == 0x00000073u);  // T set, I/F unchanged

        // Bit 0 clear: stays ARM, CPSR unchanged.
        h.poke32(kLit, 0x02000800u);
        h.cpu.setCpsr(0x00000053u);
        h.cpu.setReg(0u, kLit);
        DUET_CHECK(h.stepArm(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0x02000800u);
        DUET_CHECK(h.cpu.isThumb() == false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.cpsr() == 0x00000053u);
    }
    {
        SystemHarness h(kArm7);
        constexpr std::uint32_t kSrc = kProbeScratch;
        constexpr std::uint32_t kLit = 0x02000600u;
        h.poke32(kSrc, armBlock(0xEu, false, true, false, false, true, 0u, 0x8000u));
        h.poke32(kLit, 0x02000801u);
        h.cpu.setCpsr(0x00000053u);  // Supervisor, F set, ARM
        h.cpu.setReg(0u, kLit);
        DUET_CHECK(h.stepArm(kSrc) == StepResult::Ok);
        DUET_CHECK(h.cpu.pc() == 0x02000800u);
        DUET_CHECK(h.cpu.isThumb() == false);
        DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
        DUET_CHECK(h.cpu.cpsr() == 0x00000053u);
    }
}

// X-7: CPU reset clears CP15 state, TCMs and caches. Dirty cached data is
// discarded rather than written back, and stale cached instructions are not
// served after reset.
void testResetClearsCp15TcmAndCaches() {
    SystemHarness h;
    h.loadBios9();
    h.setItcm(kTcm32K);
    h.setDtcm(kTcm16K, 0x027C0000u);
    h.enableCaches(0x01u, 0x01u, 0x01u, kC1DtcmEn | kC1ItcmEn | kC1V);
    h.fullRegion0();

    // Dirty a D-cache line: load first so the line is resident (write misses
    // do not allocate), then store through the cache.
    h.poke32(kDCacheA, 0x11111111u);
    DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
    DUET_CHECK(armStoreWord(h, kDCacheA, 0xABCD1234u) == StepResult::Ok);
    DUET_CHECK(cachedLoad(h, kDCacheA) == 0xABCD1234u);
    DUET_CHECK(h.peek32(kDCacheA) == 0x11111111u);  // Memory still old.

    // TCM contents.
    DUET_CHECK(armStoreWord(h, 0x00000100u, 0xCAFEBABEu) == StepResult::Ok);
    DUET_CHECK(armStoreWord(h, 0x027C0000u, 0xDEADBEEFu) == StepResult::Ok);
    std::uint32_t value = 0u;
    DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
    DUET_CHECK(value == 0xCAFEBABEu);
    DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
    DUET_CHECK(value == 0xDEADBEEFu);

    // Cached instruction line: execute MOV R0,#5 (fills the line), then
    // change memory behind the cache to MOV R0,#7.
    h.poke32(kICacheA, armMovImm(0u, 5u));
    h.cpu.setReg(0u, 0u);
    DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(0u) == 5u);
    h.poke32(kICacheA, armMovImm(0u, 7u));

    // Reset the CPU only (no bus reset); pending lines are cleared.
    h.cpu.setIrqLine(true);
    h.cpu.setFiqLine(true);
    h.cpu.reset();

    DUET_CHECK(h.cpu.cpsr() == 0x000000D3u);  // Supervisor, I and F set.
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(h.cpu.pc() == 0xFFFF0000u);
    DUET_CHECK(h.cpu.irqLine() == false);
    DUET_CHECK(h.cpu.fiqLine() == false);
    DUET_CHECK(h.readC1() == 0x00002078u);
    DUET_CHECK(h.readCp15(2u, 0u, 0u) == 0u);
    DUET_CHECK(h.readCp15(2u, 0u, 1u) == 0u);
    DUET_CHECK(h.readCp15(3u, 0u, 0u) == 0u);
    DUET_CHECK(h.readCp15(6u, 0u, 0u) == 0u);
    DUET_CHECK(h.readCp15(9u, 1u, 0u) == 0x0000000Au);
    DUET_CHECK(h.readCp15(9u, 1u, 1u) == 0x0000000Cu);
    DUET_CHECK(h.readCp15(13u, 0u, 1u) == 0u);
    DUET_CHECK(h.readCp15(13u, 1u, 1u) == 0u);

    // The dirty D-cache line was discarded, not written back: memory keeps
    // the old value and the CPU now reads it uncached.
    DUET_CHECK(h.peek32(kDCacheA) == 0x11111111u);
    DUET_CHECK(armLoadWord(h, kDCacheA, value) == StepResult::Ok);
    DUET_CHECK(value == 0x11111111u);

    // TCMs are off and empty: ITCM address 0 is now unmapped on the bus, and
    // the DTCM address reads main RAM rather than the old TCM word.
    DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);  // data abort
    DUET_CHECK(h.cpu.mode() == ProcessorMode::Abort);
    backToSupervisor(h);
    h.cpu.setCpsr(0x000000D3u);
    DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
    DUET_CHECK(value == 0u);

    // The I-cache was cleared: the instruction executed is the new memory
    // value (MOV R0,#7), and the CPU is not using the old cached MOV R0,#5.
    h.cpu.setReg(0u, 0u);
    DUET_CHECK(h.stepArm(kICacheA) == StepResult::Ok);
    DUET_CHECK(h.cpu.reg(0u) == 7u);

    // CP15 is usable again after reset.
    h.enableCaches(0x01u, 0x01u, 0x01u, kC1V);
    DUET_CHECK((h.readC1() & (kC1M | kC1C | kC1I)) == (kC1M | kC1C | kC1I));
}

// Forwards every access to a shared MemoryBus with the caller's CPU model.
struct SharedBus final : public duet::cpu::Bus {
    duet::memory::MemoryBus& memory;
    explicit SharedBus(duet::memory::MemoryBus& m) : memory(m) {}

    bool fetch16(CpuModel c, std::uint32_t a, std::uint16_t& v) const override {
        return memory.fetch16(c, a, v);
    }
    bool fetch32(CpuModel c, std::uint32_t a, std::uint32_t& v) const override {
        return memory.fetch32(c, a, v);
    }
    bool read8(CpuModel c, std::uint32_t a, std::uint8_t& v) const override {
        return memory.read8(c, a, v);
    }
    bool read16(CpuModel c, std::uint32_t a, std::uint16_t& v) const override {
        return memory.read16(c, a, v);
    }
    bool read32(CpuModel c, std::uint32_t a, std::uint32_t& v) const override {
        return memory.read32(c, a, v);
    }
    bool write8(CpuModel c, std::uint32_t a, std::uint8_t v) override {
        return memory.write8(c, a, v);
    }
    bool write16(CpuModel c, std::uint32_t a, std::uint16_t v) override {
        return memory.write16(c, a, v);
    }
    bool write32(CpuModel c, std::uint32_t a, std::uint32_t v) override {
        return memory.write32(c, a, v);
    }
};

// X-8: ARM7 and ARM9 share one MemoryBus with independent CPU state. ARM7
// runs from its low-vector BIOS and private WRAM; ARM9 uses caches, TCMs and
// high-vector BIOS. ARM7 stores to main RAM do not snoop ARM9's D-cache, and
// ARM7 never sees ARM9's TCMs or CP15.
void testArm7AlongsideArm9() {
    duet::memory::MemoryBus mem;
    std::array<std::uint8_t, 0x1000> bios9{};
    std::array<std::uint8_t, 0x4000> bios7{};
    const auto setWord = [](auto& image, std::uint32_t offset, std::uint32_t value) {
        for (std::uint32_t i = 0u; i < 4u; ++i) {
            image[offset + i] = static_cast<std::uint8_t>(value >> (8u * i));
        }
    };
    // ARM9: high-vector reset -> boot stub at 0xFFFF0100.
    setWord(bios9, 0x0000u, armBranch(0xEu, false, 0x3Eu));
    setWord(bios9, 0x0100u, armMovImm(0u, 0x42u));
    setWord(bios9, 0x0104u, 0xEAFFFFFEu);
    // ARM7: low-vector reset -> sub at 0x40; 0x04/0x08 are the low undefined
    // and SWI vectors.
    setWord(bios7, 0x0000u, armBranch(0xEu, false, 0x0Eu));
    setWord(bios7, 0x0004u, armMovImm(6u, 0x77u));
    setWord(bios7, 0x0008u, armMovImm(6u, 0x88u));
    setWord(bios7, 0x0040u, armSdtImm(0xEu, true, true, false, false, false, 2u, 1u, 0u));
    setWord(bios7, 0x0044u, armSdtImm(0xEu, true, true, false, false, false, 3u, 1u, 0u));
    setWord(bios7, 0x0048u, armSwi(0xEu, 1u));
    DUET_CHECK(mem.loadArm9Bios(bios9.data(), bios9.size()));
    DUET_CHECK(mem.loadArm7Bios(bios7.data(), bios7.size()));
    SharedBus shared(mem);
    Cpu arm9(kArm9);
    Cpu arm7(kArm7);
    arm9.reset();
    arm7.reset();

    // ARM9 starts at 0xFFFF0000 and runs its high-vector BIOS stub.
    DUET_CHECK(arm9.pc() == 0xFFFF0000u);
    DUET_CHECK(arm9.step(shared) == StepResult::Ok);
    DUET_CHECK(arm9.pc() == 0xFFFF0100u);
    DUET_CHECK(arm9.step(shared) == StepResult::Ok);
    DUET_CHECK(arm9.reg(0u) == 0x42u);
    DUET_CHECK(arm9.step(shared) == StepResult::Ok);
    DUET_CHECK(arm9.pc() == 0xFFFF0104u);

    // Configure ARM9 CP15: region 0 full, D-cache write-back, I-cache off.
    // Instruction probes live at kStep; with the I-cache off they always
    // fetch the freshly written word from main RAM.
    constexpr std::uint32_t kStep = kProbeScratch;
    const auto step9Mc = [&](std::uint32_t instruction, std::uint32_t operand) {
        DUET_CHECK(mem.write32(kArm9, kStep, instruction));
        arm9.setCpsr(arm9.cpsr() & ~kCpsrT);
        arm9.setReg(12u, operand);
        arm9.setPc(kStep);
        DUET_CHECK(arm9.step(shared) == StepResult::Ok);
    };
    step9Mc(mcrP15(12u, 6u, 0u, 0u), 0x0000003Fu);  // Region 0: full, enabled
    step9Mc(mcrP15(12u, 2u, 0u, 0u), 0x00000001u);  // Data cacheable bitmap
    step9Mc(mcrP15(12u, 2u, 0u, 1u), 0x00000000u);  // Instruction bitmap
    step9Mc(mcrP15(12u, 3u, 0u, 0u), 0x00000001u);  // Bufferable bitmap
    step9Mc(mcrP15(12u, 1u, 0u, 0u), 0x0000207Du);  // M | C, V preserved

    // ARM9 data probes at 0x02000200 (load) and 0x02000220 (store).
    constexpr std::uint32_t kLoadAddr = 0x02000200u;
    constexpr std::uint32_t kStoreAddr = 0x02000220u;
    DUET_CHECK(mem.write32(kArm9, kLoadAddr,
                           armSdtImm(0xEu, true, true, false, false, true, 1u, 0u, 0u)));
    DUET_CHECK(mem.write32(kArm9, kStoreAddr,
                           armSdtImm(0xEu, true, true, false, false, false, 1u, 0u, 0u)));
    const auto arm9Load = [&](std::uint32_t address) {
        arm9.setCpsr(arm9.cpsr() & ~kCpsrT);
        arm9.setReg(0u, 0xAAAAAAAAu);
        arm9.setReg(1u, address);
        arm9.setPc(kLoadAddr);
        DUET_CHECK(arm9.step(shared) == StepResult::Ok);
        return arm9.reg(0u);
    };
    const auto arm9Store = [&](std::uint32_t address, std::uint32_t value) {
        arm9.setCpsr(arm9.cpsr() & ~kCpsrT);
        arm9.setReg(0u, value);
        arm9.setReg(1u, address);
        arm9.setPc(kStoreAddr);
        DUET_CHECK(arm9.step(shared) == StepResult::Ok);
    };

    // ARM9 fills a clean D-cache line for 0x02000000 (main RAM is zero).
    DUET_CHECK(arm9Load(0x02000000u) == 0u);

    // ARM7 runs from its low-vector BIOS: stores 0x55 to private WRAM at
    // 0x03800000 and to main RAM 0x02000000, then takes its low SWI vector.
    arm7.setReg(1u, 0x00000055u);
    arm7.setReg(2u, 0x03800000u);
    arm7.setReg(3u, 0x02000000u);
    DUET_CHECK(arm7.step(shared) == StepResult::Ok);  // B 0x40
    DUET_CHECK(arm7.pc() == 0x00000040u);
    DUET_CHECK(arm7.step(shared) == StepResult::Ok);  // STR R1,[R2] private WRAM
    DUET_CHECK(arm7.step(shared) == StepResult::Ok);  // STR R1,[R3] main RAM
    std::uint32_t v = 0u;
    DUET_CHECK(mem.read32(kArm7, 0x03800000u, v));
    DUET_CHECK(v == 0x00000055u);
    DUET_CHECK(mem.read32(kArm9, 0x02000000u, v));
    DUET_CHECK(v == 0x00000055u);
    // WRAMCNT=0: ARM7's private WRAM is not ARM9's shared WRAM.
    DUET_CHECK(mem.read32(kArm9, 0x03800000u, v));
    DUET_CHECK(v == 0u);
    DUET_CHECK(arm7.step(shared) == StepResult::Ok);  // SWI -> low vector 0x08
    DUET_CHECK(arm7.mode() == ProcessorMode::Supervisor);
    DUET_CHECK(arm7.pc() == 0x00000008u);
    DUET_CHECK(arm7.reg(14u) == 0x0000004Cu);
    DUET_CHECK(arm7.step(shared) == StepResult::Ok);  // MOV R6,#0x88
    DUET_CHECK(arm7.reg(6u) == 0x00000088u);

    // ARM7's main-RAM store did not snoop ARM9's D-cache: ARM9 still reads
    // its stale zero line until it invalidates by MVA.
    DUET_CHECK(arm9Load(0x02000000u) == 0u);
    step9Mc(mcrP15(12u, 7u, 6u, 1u), 0x02000000u);  // D-cache invalidate line
    DUET_CHECK(arm9Load(0x02000000u) == 0x00000055u);

    // ARM9 dirty write-back line is invisible to ARM7 (and direct bus reads)
    // until ARM9 cleans by MVA.
    DUET_CHECK(arm9Load(0x02000040u) == 0u);
    arm9Store(0x02000040u, 0xDEADBEEFu);
    DUET_CHECK(arm9Load(0x02000040u) == 0xDEADBEEFu);
    DUET_CHECK(mem.read32(kArm7, 0x02000040u, v));
    DUET_CHECK(v == 0u);
    DUET_CHECK(mem.read32(kArm9, 0x02000040u, v));
    DUET_CHECK(v == 0u);
    step9Mc(mcrP15(12u, 7u, 10u, 1u), 0x02000040u);  // D-cache clean line
    DUET_CHECK(mem.read32(kArm7, 0x02000040u, v));
    DUET_CHECK(v == 0xDEADBEEFu);

    // ARM9 ITCM and DTCM are CPU-internal: ARM7 and direct bus reads see
    // main RAM (or BIOS7) instead, and ARM9 still sees its TCM contents.
    step9Mc(mcrP15(12u, 9u, 1u, 0u), tcmRegion(kTcm16K, 0x027C0000u));
    step9Mc(mcrP15(12u, 9u, 1u, 1u), tcmRegion(kTcm32K, 0u));
    step9Mc(mcrP15(12u, 1u, 0u, 0u), 0x0005207Du);  // + DTCM/ITCM enables
    arm9Store(0x00000100u, 0xCAFEBABEu);
    arm9Store(0x027C0000u, 0x11223344u);
    DUET_CHECK(arm9Load(0x00000100u) == 0xCAFEBABEu);
    DUET_CHECK(arm9Load(0x027C0000u) == 0x11223344u);
    DUET_CHECK(!mem.read32(kArm9, 0x00000100u, v));  // ITCM not on ARM9 bus
    DUET_CHECK(mem.read32(kArm7, 0x027C0000u, v));
    DUET_CHECK(v == 0u);  // DTCM shadowed main RAM 0x027C0000 is still zero
    DUET_CHECK(mem.read32(kArm9, 0x027C0000u, v));
    DUET_CHECK(v == 0u);

    // ARM7 has no CP15: an MRC p15 on ARM7 raises Undefined Instruction at
    // its low vector, while ARM9's CP15/TCM/cache state is untouched.
    DUET_CHECK(mem.write32(kArm9, 0x02000100u, mrcP15(0u, 0u, 0u, 0u)));
    arm7.setPc(0x02000100u);
    DUET_CHECK(arm7.step(shared) == StepResult::Ok);
    DUET_CHECK(arm7.mode() == ProcessorMode::Undefined);
    DUET_CHECK(arm7.pc() == 0x00000004u);
    DUET_CHECK(arm7.reg(14u) == 0x02000104u);
    DUET_CHECK(arm9Load(0x00000100u) == 0xCAFEBABEu);
    DUET_CHECK(arm9Load(0x027C0000u) == 0x11223344u);
}

// X-9: direct MemoryBus API calls with the ARM9 model bypass the CPU's TCMs
// and caches. They see only what is physically in main RAM (or BIOS).
void testDirectMemoryBusBypass() {
    SystemHarness h;
    h.setItcm(kTcm32K);
    h.setDtcm(kTcm16K, 0x027C0000u);
    h.enableCaches(0x01u, 0x01u, 0x01u, kC1DtcmEn | kC1ItcmEn | kC1V);

    std::uint32_t value = 0u;
    // ITCM: CPU sees the stored word, the MemoryBus sees nothing mapped at
    // the ITCM address (address 0 is unmapped on the ARM9 bus).
    DUET_CHECK(armStoreWord(h, 0x00000100u, 0xCAFEBABEu) == StepResult::Ok);
    DUET_CHECK(armLoadWord(h, 0x00000100u, value) == StepResult::Ok);
    DUET_CHECK(value == 0xCAFEBABEu);
    value = 0x55555555u;
    DUET_CHECK(!h.memory().read32(kArm9, 0x00000100u, value));
    DUET_CHECK(value == 0x55555555u);
    DUET_CHECK(!h.memory().write32(kArm9, 0x00000100u, 0x12345678u));

    // DTCM: CPU sees the DTCM word; direct bus access sees main RAM (zero),
    // and a host write there does not change the DTCM.
    DUET_CHECK(armStoreWord(h, 0x027C0000u, 0x11223344u) == StepResult::Ok);
    DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
    DUET_CHECK(value == 0x11223344u);
    DUET_CHECK(h.memory().read32(kArm9, 0x027C0000u, value));
    DUET_CHECK(value == 0u);
    DUET_CHECK(h.memory().write32(kArm9, 0x027C0000u, 0x99999999u));
    DUET_CHECK(armLoadWord(h, 0x027C0000u, value) == StepResult::Ok);
    DUET_CHECK(value == 0x11223344u);

    // Dirty D-cache line: CPU reads its own dirty word; the direct bus read
    // still returns the old main-RAM word.
    h.poke32(kDCacheA, 0x11111111u);
    DUET_CHECK(cachedLoad(h, kDCacheA) == 0x11111111u);
    DUET_CHECK(armStoreWord(h, kDCacheA, 0xABCD1234u) == StepResult::Ok);
    DUET_CHECK(cachedLoad(h, kDCacheA) == 0xABCD1234u);
    DUET_CHECK(h.memory().read32(kArm9, kDCacheA, value));
    DUET_CHECK(value == 0x11111111u);
    DUET_CHECK(h.peek32(kDCacheA) == 0x11111111u);
    // A host store to main RAM behind the dirty line is not visible to the
    // CPU until the line is invalidated.
    DUET_CHECK(h.memory().write32(kArm9, kDCacheA, 0x55555555u));
    DUET_CHECK(cachedLoad(h, kDCacheA) == 0xABCD1234u);
    // Chip reset drops the dirty line (no write-back) and then the CPU sees
    // the host-written main-RAM word.
    h.cpu.reset();
    DUET_CHECK(cachedLoad(h, kDCacheA) == 0x55555555u);
}

}  // namespace

int main() {
    testArmSingleDataTransferImmediate();
    testArmSingleDataTransferMatrix();
    testArmShiftedOffsets();
    testArmPcBaseAndSource();
    testArmUnalignedWordLoadRotation();
    testArmHalfwordTransfers();
    testArmHalfwordOffsetModeRegression();
    testArmHalfwordMatrix();
    testArmLoadPc();
    testArmRejectedForms();
    testArmSwap();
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
    testThumbNeighboringFormatsUndefined();
    testThumbPushPop();
    testThumbMultipleTransfer();
    testBlockTransferMultiWordFaults();
    testStoredInstructionExecutesFromRam();
    testCp15TimingAndRefusals();
    testTcmDisabledAtReset();
    testItcmBasics();
    testDtcmMappingAndBases();
    testTcmOverlapAndPriority();
    testTcmAliasingAndSizes();
    testTcmLoadMode();
    testTcmVectors();
    testCacheResetAndGranularity();
    testCacheIndependenceAndAttributes();
    testCacheWritePolicy();
    testCacheReplacementAndTags();
    testCacheNarrowStoresAndRotation();
    testCacheMaintenanceInvalidate();
    testCacheMaintenanceSetWay();
    testCacheMaintenanceDisabledAndTcm();
    testCacheDisableRetains();
    testCacheSelfModifyingCode();
    testCachedFetchFaults();
    testTcmAccessesAndAborts();
    testBiosWritesIgnored();
    testInterruptBoundariesWithSystem();
    testInterruptWithCachesAndTcm();
    testInterruptMaskedAtReset();
    testIrqReturnAddressAfterPcWrite();
    testBiosMapAndExecution();
    testBiosVectorsAndRemap();
    testBiosVectorCacheAndReset();
    testBootSequence();
    testInterruptsWithCachedCodeAndTcmStack();
    testWriteBackCacheFaults();
    testItcmLowVectorsWithDtcm();
    testMultiWordStorePartialAbortWithPendingIrq();
    testExceptionReturnMatrix();
    testResetClearsCp15TcmAndCaches();
    testArm7AlongsideArm9();
    testDirectMemoryBusBypass();

    std::printf("duet_cpu_memory_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}





