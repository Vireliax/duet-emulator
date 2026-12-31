#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace duet::cpu {

enum class CpuModel {
    Arm7Tdmi,
    Arm946eS,
};

enum class ProcessorMode : std::uint32_t {
    User = 0x10,
    Fiq = 0x11,
    Irq = 0x12,
    Supervisor = 0x13,
    Abort = 0x17,
    Undefined = 0x1B,
    System = 0x1F,
};

enum class StepResult {
    // The instruction at the current PC executed (including a condition-failed
    // instruction acting as a NOP) or an exception was taken. Taking an
    // exception means the processor entered the exception mode (LR/SPSR in
    // that bank, CPSR masks, PC at the vector) and the exception is complete;
    // the vector fetch happens on the next call to step().
    Ok,
    // The encoding is not implemented by this interpreter, or it is an
    // architecturally UNPREDICTABLE form that the interpreter refuses to
    // execute. No architectural state changes, including the PC. Architecturally
    // UNDEFINED encodings (with a passing condition) do not return this value:
    // they take the Undefined Instruction exception and return Ok.
    Unimplemented,
};

inline constexpr std::uint32_t kCpsrN = 1u << 31;
inline constexpr std::uint32_t kCpsrZ = 1u << 30;
inline constexpr std::uint32_t kCpsrC = 1u << 29;
inline constexpr std::uint32_t kCpsrV = 1u << 28;
inline constexpr std::uint32_t kCpsrQ = 1u << 27;
inline constexpr std::uint32_t kCpsrI = 1u << 7;
inline constexpr std::uint32_t kCpsrF = 1u << 6;
inline constexpr std::uint32_t kCpsrT = 1u << 5;
inline constexpr std::uint32_t kCpsrModeMask = 0x1Fu;

// Shared bus seen by both processors. Every access names the processor that
// initiates it because the DS memory map is CPU-dependent: the same address
// can decode to shared WRAM on ARM9 and to private WRAM on ARM7, for example.
//
// fetch16/fetch32 read instruction halfwords/words. read8/read16/read32 and
// write8/write16/write32 are data accesses. A method returns false when the
// access is unmapped or otherwise rejected; callers must not assume that a
// read returned zero on failure. Bus primitives require natural alignment
// (halfword accesses need bit 0 clear, word accesses need bits 1:0 clear).
// Each successful call transfers the full width or changes nothing.
class Bus {
public:
    virtual ~Bus() = default;

    virtual bool fetch16(CpuModel cpu, std::uint32_t address, std::uint16_t& value) const = 0;
    virtual bool fetch32(CpuModel cpu, std::uint32_t address, std::uint32_t& value) const = 0;

    virtual bool read8(CpuModel cpu, std::uint32_t address, std::uint8_t& value) const = 0;
    virtual bool read16(CpuModel cpu, std::uint32_t address, std::uint16_t& value) const = 0;
    virtual bool read32(CpuModel cpu, std::uint32_t address, std::uint32_t& value) const = 0;

    virtual bool write8(CpuModel cpu, std::uint32_t address, std::uint8_t value) = 0;
    virtual bool write16(CpuModel cpu, std::uint32_t address, std::uint16_t value) = 0;
    virtual bool write32(CpuModel cpu, std::uint32_t address, std::uint32_t value) = 0;

    // Advisory hook used by Cpu::step() to publish the address of the
    // instruction currently executing for this CPU. Buses that model
    // BIOS read-protection use it; other buses inherit this no-op. After a
    // step completes (or when no instruction is executing) the address is
    // reported as 0xFFFFFFFF.
    virtual void setExecutionPc(CpuModel cpu, std::uint32_t address) {
        (void)cpu;
        (void)address;
    }
};

class Arm9System;

class Cpu {
public:
    explicit Cpu(CpuModel model);

    Cpu(const Cpu&) = delete;
    Cpu& operator=(const Cpu&) = delete;
    Cpu(Cpu&& other) noexcept;
    Cpu& operator=(Cpu&& other) noexcept;
    ~Cpu();

    CpuModel model() const noexcept { return model_; }

    // Resets to Supervisor mode, ARM state, IRQ/FIQ masked, and all
    // general-purpose and saved status registers cleared. ARM7TDMI starts at
    // PC 0x00000000 with low vectors. ARM946E-S starts at PC 0xFFFF0000 with
    // its CP15 control register at the DS reset value (high vectors, V=1),
    // caches invalidated and TCM empty and disabled. Real silicon leaves the
    // general-purpose and saved status registers undefined. Interrupt lines
    // are cleared.
    void reset() noexcept;

    // Fetches and executes one ARM or Thumb instruction at the current PC.
    //
    // Exceptions are taken inside step() and return Ok: Undefined Instruction
    // and SWI when executed, Data Abort when a data access is rejected, and
    // Prefetch Abort when the instruction fetch is rejected. IRQ and FIQ are
    // sampled at the start of step() (level-triggered) when unmasked; FIQ has
    // priority over IRQ. At most one exception is taken per call, and no
    // exception is nested inside another inside a single call: a failing
    // vector fetch raises a Prefetch Abort on the next step() instead.
    //
    // Unimplemented encodings and UNPREDICTABLE forms leave all CPU state
    // unchanged. A faulting instruction leaves the general-purpose registers,
    // flags and writeback unchanged on both models, with one exception: a
    // multi-word store (STM, Thumb PUSH, Thumb STMIA) that faults partway
    // through leaves the words it already stored in memory and does not
    // attempt later words. (ARM7TDMI silicon updates the base register even on
    // a data abort; this interpreter deliberately does not.) Unaligned
    // word/byte ARM data transfers use the pre-ARMv6 rotation/alignment
    // behavior described in docs/architecture.md; unaligned halfword and
    // Thumb word/halfword transfers, and LDR PC from an unaligned source
    // address, are rejected as UNPREDICTABLE.
    StepResult step(Bus& bus);

    // Level-triggered interrupt inputs, sampled at the start of step() after
    // the previous instruction has fully completed. IRQ is taken when the
    // line is high and CPSR.I is clear; FIQ when its line is high and CPSR.F
    // is clear. FIQ is checked first when both are pending.
    void setIrqLine(bool level) noexcept { irqLine_ = level; }
    void setFiqLine(bool level) noexcept { fiqLine_ = level; }
    bool irqLine() const noexcept { return irqLine_; }
    bool fiqLine() const noexcept { return fiqLine_; }

    // Architectural register access, including R15 operand-read semantics
    // (+8 in ARM state, +4 with bit 0 clear in Thumb state).
    std::uint32_t reg(std::uint8_t index) const noexcept;
    void setReg(std::uint8_t index, std::uint32_t value) noexcept;

    // Address of the next instruction to execute.
    std::uint32_t pc() const noexcept { return pc_; }
    void setPc(std::uint32_t address) noexcept;

    // Host-side ARM946E-S CP15 access for boot configuration. Both return
    // false on an ARM7TDMI, an unimplemented encoding, or a rejected access;
    // writeArm9Cp15() performs the same register updates a privileged guest
    // MCR would, without an instruction fetch.
    bool writeArm9Cp15(std::uint32_t crn, std::uint32_t crm,
                       std::uint32_t opcode1, std::uint32_t opcode2,
                       std::uint32_t value) noexcept;
    bool readArm9Cp15(std::uint32_t crn, std::uint32_t crm,
                      std::uint32_t opcode1, std::uint32_t opcode2,
                      std::uint32_t& value) noexcept;

    std::uint32_t cpsr() const noexcept { return cpsr_; }
    // Reserved bits read as zero. An invalid mode field leaves the previous
    // mode in place while updating the other implemented bits.
    void setCpsr(std::uint32_t value) noexcept;

    ProcessorMode mode() const noexcept { return mode_; }
    bool isThumb() const noexcept { return (cpsr_ & kCpsrT) != 0; }

    // SPSR of the active mode. User and System modes have no architectural
    // SPSR; this accessor returns zero and setSpsr() ignores writes there.
    // MRS/MSR SPSR executed in User or System mode are UNPREDICTABLE on ARM
    // hardware but still complete; the instruction decoder gives them
    // deterministic private storage instead of trapping.
    std::uint32_t spsr() const noexcept;
    void setSpsr(std::uint32_t value) noexcept;

private:
    static constexpr std::size_t kNumModeSlots = 6;

    enum class ExceptionKind : std::uint8_t {
        UndefinedInstruction,
        SoftwareInterrupt,
        PrefetchAbort,
        DataAbort,
        Irq,
        Fiq,
    };

    // Returns the caller's bus underneath the ARM946E-S TCM/cache adapter,
    // so CP15 cache-maintenance operations reach physical memory directly.
    Bus& outerBus(Bus& bus) noexcept;

    StepResult executeArm(Bus& bus, std::uint32_t instruction);
    StepResult executeArmCoprocessor(Bus& bus, std::uint32_t instruction);
    StepResult executeArmDataProcessing(std::uint32_t instruction);
    StepResult executeArmSingleDataTransfer(Bus& bus, std::uint32_t instruction);
    StepResult executeArmHalfwordTransfer(Bus& bus, std::uint32_t instruction);
    StepResult executeArmMultiply(std::uint32_t instruction);
    StepResult executeArmSwap(Bus& bus, std::uint32_t instruction);
    StepResult executeArmBlockTransfer(Bus& bus, std::uint32_t instruction);
    StepResult executeArmPsrTransfer(std::uint32_t instruction);
    StepResult executeThumb(Bus& bus, std::uint16_t instruction);
    StepResult executeThumbPushPop(Bus& bus, std::uint32_t instruction);
    StepResult executeThumbMultiple(Bus& bus, std::uint32_t instruction);

    std::uint32_t readReg(std::uint8_t index) const noexcept;
    void writeReg(std::uint8_t index, std::uint32_t value) noexcept;
    void branchTo(std::uint32_t target) noexcept;

    std::uint32_t& bankedReg(std::uint8_t index) noexcept;
    const std::uint32_t& bankedReg(std::uint8_t index) const noexcept;

    // User-mode register bank, used by LDM(2), STM(2), and Thumb code that
    // accesses registers while the current mode is privileged.
    std::uint32_t readUserReg(std::uint8_t index) const noexcept;
    void writeUserReg(std::uint8_t index, std::uint32_t value) noexcept;

    // Exception entry: SPSR_<mode> = old CPSR, CPSR.T = 0, CPSR.I = 1, CPSR.F
    // set only for FIQ (preserved otherwise), mode switched, PC loaded from
    // the vector table selected by the ARM946E-S V bit (ARM7TDMI: low
    // vectors). Nothing else changes.
    void takeException(ExceptionKind kind, std::uint32_t returnAddress) noexcept;
    // Data abort with LR_abt = instruction address + 8; returns Ok.
    StepResult raiseDataAbort() noexcept;
    // Undefined Instruction with LR_und = instruction address + 4 (ARM) or
    // + 2 (Thumb); returns Ok.
    StepResult raiseUndefinedInstruction() noexcept;
    std::uint32_t vectorBase() const noexcept;

    int modeSlot(ProcessorMode mode) const noexcept;
    std::uint32_t cpsrMask() const noexcept;
    static bool isValidModeField(std::uint32_t bits) noexcept;
    void restoreCpsrFromSpsr() noexcept;

    void setLogicFlags(std::uint32_t result, bool carry) noexcept;
    void setArithmeticFlags(std::uint32_t result, bool carry, bool overflow) noexcept;
    void setNzFlags(bool negative, bool zero) noexcept;

    CpuModel model_;
    ProcessorMode mode_ = ProcessorMode::Supervisor;
    std::uint32_t cpsr_ = 0;
    std::uint32_t pc_ = 0;

    std::array<std::uint32_t, 8> r0_r7_{};
    std::array<std::uint32_t, 5> r8_r12_{};
    std::array<std::uint32_t, 5> fiqR8R12_{};
    // Slot 0: User/System, 1: FIQ, 2: IRQ, 3: Supervisor, 4: Abort, 5: Undefined.
    std::array<std::array<std::uint32_t, 2>, kNumModeSlots> r13R14_{};
    std::array<std::uint32_t, kNumModeSlots> spsr_{};

    // ARM946E-S system control, TCM and caches. Null on ARM7TDMI.
    std::unique_ptr<Arm9System> arm9_;

    bool irqLine_ = false;
    bool fiqLine_ = false;
};

}  // namespace duet::cpu