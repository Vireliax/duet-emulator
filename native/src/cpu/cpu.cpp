#include "duet/cpu/cpu.h"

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

}  // namespace

Cpu::Cpu(CpuModel model) noexcept : model_(model) {
    reset();
}

void Cpu::reset() noexcept {
    r0_r7_.fill(0u);
    r8_r12_.fill(0u);
    fiqR8R12_.fill(0u);
    for (auto& bank : r13R14_) {
        bank.fill(0u);
    }
    spsr_.fill(0u);

    mode_ = ProcessorMode::Supervisor;
    cpsr_ = kCpsrI | kCpsrF | static_cast<std::uint32_t>(ProcessorMode::Supervisor);
    pc_ = 0u;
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

StepResult Cpu::step(Bus& bus) {
    if (isThumb()) {
        std::uint16_t instruction = 0u;
        if (!bus.fetch16(model_, pc_, instruction)) {
            return StepResult::DataFault;
        }
        return executeThumb(bus, instruction);
    }

    std::uint32_t instruction = 0u;
    if (!bus.fetch32(model_, pc_, instruction)) {
        return StepResult::DataFault;
    }
    return executeArm(bus, instruction);
}

}  // namespace duet::cpu
