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
    // The encoding is not implemented, or it is an architecturally
    // UNPREDICTABLE form that this interpreter refuses to execute. No
    // architectural state changes.
    Unimplemented,
    // The bus rejected an instruction fetch or data access (for example an
    // unmapped address or a misaligned bus primitive). No architectural CPU
    // state changes, so a fault is atomic from the CPU's point of view. One
    // exception crosses this boundary: a fault during a multi-word store
    // (LDM/STM, Thumb PUSH/POP, Thumb LDMIA/STMIA) stops at the failing word,
    // so words stored earlier by that same instruction remain in memory.
    DataFault,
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
    // Unimplemented encodings and bus faults leave all CPU state, including
    // the PC, unchanged. A multi-word store (STM, Thumb PUSH, Thumb STMIA)
    // that faults partway through leaves the words it already stored in
    // memory, does not attempt later words, and leaves CPU state unchanged.
    // Unaligned word/byte ARM data transfers use the pre-ARMv6
    // rotation/alignment behavior described in docs/architecture.md;
    // unaligned halfword and Thumb word/halfword transfers, and LDR PC from
    // an unaligned source address, are rejected as UNPREDICTABLE.
    StepResult step(Bus& bus);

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

    StepResult executeArm(Bus& bus, std::uint32_t instruction);
    StepResult executeArmDataProcessing(std::uint32_t instruction);
    StepResult executeArmSingleDataTransfer(Bus& bus, std::uint32_t instruction);
    StepResult executeArmHalfwordTransfer(Bus& bus, std::uint32_t instruction);
    StepResult executeArmMultiply(std::uint32_t instruction);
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

    // Enters Supervisor mode through the SWI vector: LR_svc and SPSR_svc
    // capture the return address and old CPSR, T is cleared, I is set, F is
    // preserved, and the PC is loaded with the model's SWI vector.
    void enterSwiException(std::uint32_t returnAddress) noexcept;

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
};

}  // namespace duet::cpu
