#include "duet/cpu/cpu.h"

#include <memory>

#include "arm9.h"
#include "internal.h"

namespace duet::cpu {
namespace {

constexpr std::uint32_t kArm7CpsrMask = 0xF00000FFu;
constexpr std::uint32_t kArm9CpsrMask = 0xF80000FFu;

bool decodeMode(std::uint32_t bits, ProcessorMode& mode) noexcept {
    switch (bits & kCpsrModeMask) {
    case 0x10u:
        mode = ProcessorMode::User;
        return true;
    case 0x11u:
        mode = ProcessorMode::Fiq;
        return true;
    case 0x12u:
        mode = ProcessorMode::Irq;
        return true;
    case 0x13u:
        mode = ProcessorMode::Supervisor;
        return true;
    case 0x17u:
        mode = ProcessorMode::Abort;
        return true;
    case 0x1Bu:
        mode = ProcessorMode::Undefined;
        return true;
    case 0x1Fu:
        mode = ProcessorMode::System;
        return true;
    default:
        return false;
    }
}

// Bus adapter handed to the shared ARM/Thumb decoders for an ARM946E-S.
// Every fetch and data access goes through the system control block first so
// that TCM and caches are consulted ahead of the caller's bus. CP15
// cache-maintenance operations bypass this adapter through Cpu::outerBus().
class Arm9Bus final : public Bus {
public:
    Arm9Bus(Arm9System& system, Bus& outer) noexcept : system_(system), outer_(outer) {}

    Bus& outer() noexcept { return outer_; }

    bool fetch16(CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override {
        (void)cpu;
        return system_.fetch16(outer_, address, value);
    }
    bool fetch32(CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override {
        (void)cpu;
        return system_.fetch32(outer_, address, value);
    }

    bool read8(CpuModel cpu, std::uint32_t address, std::uint8_t& value) const override {
        (void)cpu;
        return system_.read8(outer_, address, value);
    }
    bool read16(CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override {
        (void)cpu;
        return system_.read16(outer_, address, value);
    }
    bool read32(CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override {
        (void)cpu;
        return system_.read32(outer_, address, value);
    }

    bool write8(CpuModel cpu, std::uint32_t address, std::uint8_t value) override {
        (void)cpu;
        return system_.write8(outer_, address, value);
    }
    bool write16(CpuModel cpu, std::uint32_t address, std::uint16_t value) override {
        (void)cpu;
        return system_.write16(outer_, address, value);
    }
    bool write32(CpuModel cpu, std::uint32_t address, std::uint32_t value) override {
        (void)cpu;
        return system_.write32(outer_, address, value);
    }

    void setExecutionPc(CpuModel cpu, std::uint32_t address) override {
        outer_.setExecutionPc(cpu, address);
    }

private:
    Arm9System& system_;
    Bus& outer_;
};

// Bus used only for host-side CP15 register writes during boot setup. Cache
// maintenance operations that need memory access are rejected.
class RejectingBus final : public Bus {
public:
    bool fetch16(CpuModel, std::uint32_t, std::uint16_t&) const override { return false; }
    bool fetch32(CpuModel, std::uint32_t, std::uint32_t&) const override { return false; }
    bool read8(CpuModel, std::uint32_t, std::uint8_t&) const override { return false; }
    bool read16(CpuModel, std::uint32_t, std::uint16_t&) const override { return false; }
    bool read32(CpuModel, std::uint32_t, std::uint32_t&) const override { return false; }
    bool write8(CpuModel, std::uint32_t, std::uint8_t) override { return false; }
    bool write16(CpuModel, std::uint32_t, std::uint16_t) override { return false; }
    bool write32(CpuModel, std::uint32_t, std::uint32_t) override { return false; }
};

class ExecutionPcGuard {
public:
    ExecutionPcGuard(Bus& bus, CpuModel model, std::uint32_t pc) noexcept
        : bus_(bus), model_(model) {
        bus_.setExecutionPc(model_, pc);
    }
    ~ExecutionPcGuard() {
        bus_.setExecutionPc(model_, 0xFFFFFFFFu);
    }
    ExecutionPcGuard(const ExecutionPcGuard&) = delete;
    ExecutionPcGuard& operator=(const ExecutionPcGuard&) = delete;

private:
    Bus& bus_;
    CpuModel model_;
};

}  // namespace

Cpu::Cpu(CpuModel model) : model_(model) {
    if (model_ == CpuModel::Arm946eS) {
        arm9_ = std::make_unique<Arm9System>();
    }
    reset();
}

Cpu::~Cpu() = default;
Cpu::Cpu(Cpu&& other) noexcept = default;
Cpu& Cpu::operator=(Cpu&& other) noexcept = default;

void Cpu::reset() noexcept {
    r0_r7_.fill(0u);
    r8_r12_.fill(0u);
    fiqR8R12_.fill(0u);
    for (auto& bank : r13R14_) {
        bank.fill(0u);
    }
    spsr_.fill(0u);
    // Slot 0 is otherwise unused by SPSR: User and System modes have no
    // architectural SPSR, but MRS/MSR SPSR still execute there (the result
    // is UNPREDICTABLE on hardware). Seed the hidden storage with a valid
    // mode so those accesses are deterministic and never write an invalid
    // mode field.
    spsr_[0] = static_cast<std::uint32_t>(ProcessorMode::System);

    if (arm9_ != nullptr) {
        arm9_->reset();
    }
    irqLine_ = false;
    fiqLine_ = false;

    mode_ = ProcessorMode::Supervisor;
    cpsr_ = kCpsrI | kCpsrF | static_cast<std::uint32_t>(ProcessorMode::Supervisor);
    pc_ = model_ == CpuModel::Arm946eS ? 0xFFFF0000u : 0u;
}

int Cpu::modeSlot(ProcessorMode mode) const noexcept {
    switch (mode) {
    case ProcessorMode::User:
    case ProcessorMode::System:
        return 0;
    case ProcessorMode::Fiq:
        return 1;
    case ProcessorMode::Irq:
        return 2;
    case ProcessorMode::Supervisor:
        return 3;
    case ProcessorMode::Abort:
        return 4;
    case ProcessorMode::Undefined:
        return 5;
    }
    return 0;
}

std::uint32_t Cpu::cpsrMask() const noexcept {
    return model_ == CpuModel::Arm946eS ? kArm9CpsrMask : kArm7CpsrMask;
}

bool Cpu::isValidModeField(std::uint32_t bits) noexcept {
    ProcessorMode ignored = ProcessorMode::User;
    return decodeMode(bits, ignored);
}

std::uint32_t& Cpu::bankedReg(std::uint8_t index) noexcept {
    if (index < 8u) {
        return r0_r7_[index];
    }
    if (index < 13u) {
        if (mode_ == ProcessorMode::Fiq) {
            return fiqR8R12_[index - 8u];
        }
        return r8_r12_[index - 8u];
    }

    const int slot = modeSlot(mode_);
    return index == 13u ? r13R14_[slot][0] : r13R14_[slot][1];
}

const std::uint32_t& Cpu::bankedReg(std::uint8_t index) const noexcept {
    if (index < 8u) {
        return r0_r7_[index];
    }
    if (index < 13u) {
        if (mode_ == ProcessorMode::Fiq) {
            return fiqR8R12_[index - 8u];
        }
        return r8_r12_[index - 8u];
    }

    const int slot = modeSlot(mode_);
    return index == 13u ? r13R14_[slot][0] : r13R14_[slot][1];
}

std::uint32_t Cpu::readUserReg(std::uint8_t index) const noexcept {
    if (index < 8u) {
        return r0_r7_[index];
    }
    if (index < 13u) {
        // User registers share the non-FIQ bank for R8-R12.
        return r8_r12_[index - 8u];
    }
    if (index == 13u) {
        return r13R14_[0][0];
    }
    if (index == 14u) {
        return r13R14_[0][1];
    }
    return readReg(15u);
}

void Cpu::writeUserReg(std::uint8_t index, std::uint32_t value) noexcept {
    if (index < 8u) {
        r0_r7_[index] = value;
        return;
    }
    if (index < 13u) {
        r8_r12_[index - 8u] = value;
        return;
    }
    if (index == 13u) {
        r13R14_[0][0] = value;
        return;
    }
    if (index == 14u) {
        r13R14_[0][1] = value;
    }
}

std::uint32_t Cpu::readReg(std::uint8_t index) const noexcept {
    if (index < 15u) {
        return bankedReg(index);
    }
    if (isThumb()) {
        return (pc_ + 4u) & ~1u;
    }
    return pc_ + 8u;
}

std::uint32_t Cpu::reg(std::uint8_t index) const noexcept {
    return index < 16u ? readReg(index) : 0u;
}

void Cpu::writeReg(std::uint8_t index, std::uint32_t value) noexcept {
    if (index < 15u) {
        bankedReg(index) = value;
        return;
    }
    branchTo(value);
}

void Cpu::setReg(std::uint8_t index, std::uint32_t value) noexcept {
    if (index < 16u) {
        writeReg(index, value);
    }
}

void Cpu::branchTo(std::uint32_t target) noexcept {
    pc_ = isThumb() ? (target & ~1u) : (target & ~3u);
}

void Cpu::setPc(std::uint32_t address) noexcept {
    branchTo(address);
}

void Cpu::setCpsr(std::uint32_t value) noexcept {
    std::uint32_t masked = value & cpsrMask();
    ProcessorMode nextMode = mode_;
    if (decodeMode(masked, nextMode)) {
        mode_ = nextMode;
    } else {
        masked = (masked & ~kCpsrModeMask) | static_cast<std::uint32_t>(mode_);
    }
    cpsr_ = masked;
}

std::uint32_t Cpu::spsr() const noexcept {
    const int slot = modeSlot(mode_);
    return slot == 0 ? 0u : spsr_[static_cast<std::size_t>(slot)];
}

void Cpu::setSpsr(std::uint32_t value) noexcept {
    const int slot = modeSlot(mode_);
    if (slot == 0) {
        return;
    }

    const std::size_t index = static_cast<std::size_t>(slot);
    std::uint32_t masked = value & cpsrMask();
    ProcessorMode ignored = ProcessorMode::User;
    if (!decodeMode(masked, ignored)) {
        masked = (masked & ~kCpsrModeMask) | (spsr_[index] & kCpsrModeMask);
    }
    spsr_[index] = masked;
}

void Cpu::restoreCpsrFromSpsr() noexcept {
    const int slot = modeSlot(mode_);
    if (slot != 0) {
        setCpsr(spsr_[static_cast<std::size_t>(slot)]);
    }
}

std::uint32_t Cpu::vectorBase() const noexcept {
    if (model_ == CpuModel::Arm946eS && arm9_ != nullptr && arm9_->vectorsHigh()) {
        return 0xFFFF0000u;
    }
    return 0u;
}

void Cpu::takeException(ExceptionKind kind, std::uint32_t returnAddress) noexcept {
    ProcessorMode targetMode = ProcessorMode::Supervisor;
    std::uint32_t vectorOffset = 0u;
    bool setFiqMask = false;
    switch (kind) {
    case ExceptionKind::UndefinedInstruction:
        targetMode = ProcessorMode::Undefined;
        vectorOffset = 0x04u;
        break;
    case ExceptionKind::SoftwareInterrupt:
        targetMode = ProcessorMode::Supervisor;
        vectorOffset = 0x08u;
        break;
    case ExceptionKind::PrefetchAbort:
        targetMode = ProcessorMode::Abort;
        vectorOffset = 0x0Cu;
        break;
    case ExceptionKind::DataAbort:
        targetMode = ProcessorMode::Abort;
        vectorOffset = 0x10u;
        break;
    case ExceptionKind::Irq:
        targetMode = ProcessorMode::Irq;
        vectorOffset = 0x18u;
        break;
    case ExceptionKind::Fiq:
        targetMode = ProcessorMode::Fiq;
        vectorOffset = 0x1Cu;
        setFiqMask = true;
        break;
    }

    const int slot = modeSlot(targetMode);
    const std::size_t bank = static_cast<std::size_t>(slot);
    // Entering the banked mode makes its R13/R14 the active ones and swaps in
    // the FIQ R8-R12 bank when that is the target.
    r13R14_[bank][1] = returnAddress;
    spsr_[bank] = cpsr_;

    std::uint32_t next = (cpsr_ & ~(kCpsrModeMask | kCpsrT)) |
                         static_cast<std::uint32_t>(targetMode) | kCpsrI;
    if (setFiqMask) {
        next |= kCpsrF;
    }
    mode_ = targetMode;
    cpsr_ = next;
    pc_ = vectorBase() + vectorOffset;
}

Bus& Cpu::outerBus(Bus& bus) noexcept {
    if (arm9_ != nullptr) {
        return static_cast<Arm9Bus&>(bus).outer();
    }
    return bus;
}

StepResult Cpu::raiseDataAbort() noexcept {
    takeException(ExceptionKind::DataAbort, pc_ + 8u);
    return StepResult::Ok;
}

StepResult Cpu::raiseUndefinedInstruction() noexcept {
    takeException(ExceptionKind::UndefinedInstruction, pc_ + (isThumb() ? 2u : 4u));
    return StepResult::Ok;
}

void Cpu::setLogicFlags(std::uint32_t result, bool carry) noexcept {
    std::uint32_t value = cpsr_ & ~(kCpsrN | kCpsrZ | kCpsrC);
    if ((result & 0x80000000u) != 0u) {
        value |= kCpsrN;
    }
    if (result == 0u) {
        value |= kCpsrZ;
    }
    if (carry) {
        value |= kCpsrC;
    }
    cpsr_ = value;
}

void Cpu::setArithmeticFlags(std::uint32_t result, bool carry, bool overflow) noexcept {
    std::uint32_t value = cpsr_ & ~(kCpsrN | kCpsrZ | kCpsrC | kCpsrV);
    if ((result & 0x80000000u) != 0u) {
        value |= kCpsrN;
    }
    if (result == 0u) {
        value |= kCpsrZ;
    }
    if (carry) {
        value |= kCpsrC;
    }
    if (overflow) {
        value |= kCpsrV;
    }
    cpsr_ = value;
}

void Cpu::setNzFlags(bool negative, bool zero) noexcept {
    // MUL/MLA and their Thumb counterparts only update N and Z; C and V are
    // left unchanged on both CPU models (see docs/architecture.md).
    std::uint32_t value = cpsr_ & ~(kCpsrN | kCpsrZ);
    if (negative) {
        value |= kCpsrN;
    }
    if (zero) {
        value |= kCpsrZ;
    }
    cpsr_ = value;
}

bool Cpu::writeArm9Cp15(std::uint32_t crn, std::uint32_t crm,
                        std::uint32_t opcode1, std::uint32_t opcode2,
                        std::uint32_t value) noexcept {
    if (arm9_ == nullptr) {
        return false;
    }
    RejectingBus bus;
    return arm9_->cp15Write(crn, crm, opcode1, opcode2, true, value, bus) ==
           Arm9System::Cp15Result::Ok;
}

bool Cpu::readArm9Cp15(std::uint32_t crn, std::uint32_t crm,
                       std::uint32_t opcode1, std::uint32_t opcode2,
                       std::uint32_t& value) noexcept {
    if (arm9_ == nullptr) {
        return false;
    }
    return arm9_->cp15Read(crn, crm, opcode1, opcode2, true, value) ==
           Arm9System::Cp15Result::Ok;
}

StepResult Cpu::step(Bus& bus) {
    ExecutionPcGuard executionPc(bus, model_, pc_);
    // Interrupt lines are level-triggered and sampled at the instruction
    // boundary before the next fetch. FIQ has priority over IRQ; a masked
    // line stays pending until software clears the mask.
    if (fiqLine_ && (cpsr_ & kCpsrF) == 0u) {
        takeException(ExceptionKind::Fiq, pc_ + 4u);
        return StepResult::Ok;
    }
    if (irqLine_ && (cpsr_ & kCpsrI) == 0u) {
        takeException(ExceptionKind::Irq, pc_ + 4u);
        return StepResult::Ok;
    }

    if (arm9_ != nullptr) {
        Arm9Bus systemBus(*arm9_, bus);
        if (isThumb()) {
            std::uint16_t instruction = 0u;
            if (!systemBus.fetch16(model_, pc_, instruction)) {
                takeException(ExceptionKind::PrefetchAbort, pc_ + 4u);
                return StepResult::Ok;
            }
            return executeThumb(systemBus, instruction);
        }

        std::uint32_t instruction = 0u;
        if (!systemBus.fetch32(model_, pc_, instruction)) {
            takeException(ExceptionKind::PrefetchAbort, pc_ + 4u);
            return StepResult::Ok;
        }
        return executeArm(systemBus, instruction);
    }

    if (isThumb()) {
        std::uint16_t instruction = 0u;
        if (!bus.fetch16(model_, pc_, instruction)) {
            takeException(ExceptionKind::PrefetchAbort, pc_ + 4u);
            return StepResult::Ok;
        }
        return executeThumb(bus, instruction);
    }

    std::uint32_t instruction = 0u;
    if (!bus.fetch32(model_, pc_, instruction)) {
        takeException(ExceptionKind::PrefetchAbort, pc_ + 4u);
        return StepResult::Ok;
    }
    return executeArm(bus, instruction);
}

}  // namespace duet::cpu
