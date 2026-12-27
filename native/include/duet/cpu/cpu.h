#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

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
    Ok,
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

// Instruction fetch bus for the CPU foundation. Data accesses will be added
// in a later milestone.
class Bus {
public:
    virtual ~Bus() = default;

    virtual std::uint16_t read16(std::uint32_t address) const = 0;
    virtual std::uint32_t read32(std::uint32_t address) const = 0;
};

class Cpu {
public:
    explicit Cpu(CpuModel model) noexcept;

    CpuModel model() const noexcept { return model_; }

    // Resets to Supervisor mode, ARM state, IRQ/FIQ masked, PC at zero, and
    // all general-purpose and saved status registers cleared. Real silicon
    // leaves the general-purpose and saved status registers undefined.
    void reset() noexcept;

    // Fetches and executes one ARM or Thumb instruction at the current PC.
    // Unimplemented encodings leave the PC unchanged.
    StepResult step(const Bus& bus);

    // Architectural register access, including R15 operand-read semantics
    // (+8 in ARM state, +4 with bit 0 clear in Thumb state).
    std::uint32_t reg(std::uint8_t index) const noexcept;
    void setReg(std::uint8_t index, std::uint32_t value) noexcept;

    // Address of the next instruction to execute.
    std::uint32_t pc() const noexcept { return pc_; }
    void setPc(std::uint32_t address) noexcept;

    std::uint32_t cpsr() const noexcept { return cpsr_; }
    // Reserved bits read as zero. An invalid mode field leaves the previous
    // mode in place while updating the other implemented bits.
    void setCpsr(std::uint32_t value) noexcept;

    ProcessorMode mode() const noexcept { return mode_; }
    bool isThumb() const noexcept { return (cpsr_ & kCpsrT) != 0; }

    // SPSR of the active mode. User and System modes have no SPSR; reads
    // return zero and writes are ignored.
    std::uint32_t spsr() const noexcept;
    void setSpsr(std::uint32_t value) noexcept;

private:
    static constexpr std::size_t kNumModeSlots = 6;

    StepResult executeArm(std::uint32_t instruction);
    StepResult executeArmDataProcessing(std::uint32_t instruction);
    StepResult executeThumb(std::uint16_t instruction);

    std::uint32_t readReg(std::uint8_t index) const noexcept;
    void writeReg(std::uint8_t index, std::uint32_t value) noexcept;
    void branchTo(std::uint32_t target) noexcept;

    std::uint32_t& bankedReg(std::uint8_t index) noexcept;
    const std::uint32_t& bankedReg(std::uint8_t index) const noexcept;

    int modeSlot(ProcessorMode mode) const noexcept;
    std::uint32_t cpsrMask() const noexcept;
    void restoreCpsrFromSpsr() noexcept;

    void setLogicFlags(std::uint32_t result, bool carry) noexcept;
    void setArithmeticFlags(std::uint32_t result, bool carry, bool overflow) noexcept;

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
};

}  // namespace duet::cpu
