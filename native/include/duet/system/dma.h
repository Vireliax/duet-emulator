#pragma once

#include <array>
#include <cstdint>

#include "duet/cpu/cpu.h"

namespace duet::system {

class InterruptController;
class SystemBus;

// One CPU's four DMA channels (DMA0-DMA3 at 0x040000B0-0x040000DF).
//
// Each channel has a 32-bit SAD, 32-bit DAD and a 32-bit CNT register that is
// also exposed as 16-bit CNT_L (+0) and CNT_H (+2) lanes. All registers are
// read/write on the original DS and keep the software-programmed values;
// transfers use separate internal source/destination pointers and a remaining
// counter. CNT layout:
//
//   bits 0-20  word count (ARM9, all channels; 0 means 0x200000)
//              ARM7 DMA0-2 use 14 bits (0 means 0x4000)
//              ARM7 DMA3 uses 16 bits (0 means 0x10000)
//   bits 21-22 destination address control: inc, dec, fixed, inc/reload
//   bits 23-24 source address control: inc, dec, fixed, prohibited (treated
//              as inc/reload at pass start as a documented emulator choice)
//   bit  25    repeat
//   bit  26    transfer unit: 0 = 16-bit, 1 = 32-bit
//   ARM9 bits 27-29 trigger: immediate, VBlank, HBlank, display-start,
//              main-memory display, DS cartridge, GBA cartridge, geometry
//   ARM7 bit 27 unused; bits 28-29 trigger: immediate, VBlank, DS cartridge,
//              then wireless (DMA0/2) or GBA cartridge (DMA1/3)
//   bit  30    IRQ on completion of each pass (IF bits 8-11)
//   bit  31    enable
//
// ARM9 additionally has DMA0FILL-DMA3FILL at 0x040000E0-0x040000EF, four
// 32-bit general-purpose words intended as fixed DMA sources.
//
// Timing model: an immediate enable copies SAD, DAD and the count at once,
// waits kImmediateStartDelay master cycles, then moves one unit per
// kCyclesPerUnit master cycles. Each unit is one bus read and one bus write
// through SystemBus under this CPU's permissions; rejected bus accesses read
// as zero / ignore the write and do not stop the channel. Display, timer and
// IPC side effects on those accesses therefore happen normally. ARM9 DMA
// never sees TCMs or caches because they live inside the CPU, not on this bus.
//
// Higher-priority channels (lower index) hold lower channels paused for the
// whole of a pass. Repeat passes keep enable set, reload the count and reload
// DAD only for destination mode 3; SAD continues for normal incrementing
// modes. Immediate + repeat performs one pass per 0 -> 1 enable (the hardware
// behavior is not documented; this matches common emulator practice and avoids
// an unbounded loop). VBlank/HBlank/display-start triggers are supplied by
// Machine; other triggers remain armed and idle because their devices are not
// modeled yet. Disabling a channel cancels a pending or active pass without
// raising an IRQ.
class DmaController {
public:
    static constexpr unsigned kChannelCount = 4u;
    static constexpr std::uint32_t kBaseAddress = 0x040000B0u;
    static constexpr std::uint32_t kChannelStride = 0x0Cu;
    static constexpr std::uint32_t kFillAddress = 0x040000E0u;
    static constexpr std::uint32_t kImmediateStartDelay = 2u;
    static constexpr std::uint32_t kCyclesPerUnit = 2u;
    static constexpr unsigned kIrqBaseBit = 8u;

    static constexpr std::uint32_t kDestControlShift = 21u;
    static constexpr std::uint32_t kSourceControlShift = 23u;
    static constexpr std::uint32_t kRepeatBit = 1u << 25;
    static constexpr std::uint32_t kUnit32Bit = 1u << 26;
    static constexpr std::uint32_t kIrqBit = 1u << 30;
    static constexpr std::uint32_t kEnableBit = 1u << 31;

    enum class Trigger : std::uint8_t {
        Immediate = 0,
        VBlank = 1,
        HBlank = 2,
        DisplayStart = 3,
        MainMemoryDisplay = 4,
        DsCartridge = 5,
        GbaCartridge = 6,
        GeometryFifo = 7,
        Wireless = 8,
    };

    explicit DmaController(cpu::CpuModel cpu) noexcept;

    void attach(InterruptController* interrupts) noexcept { interrupts_ = interrupts; }
    void attachBus(SystemBus* bus) noexcept { bus_ = bus; }
    void reset() noexcept;

    cpu::CpuModel cpu() const noexcept { return cpu_; }
    bool isArm9() const noexcept { return cpu_ == cpu::CpuModel::Arm946eS; }

    // Software-visible registers. Invalid channel indices read as zero and
    // ignore writes.
    std::uint32_t readSad(unsigned channel) const noexcept;
    std::uint32_t readDad(unsigned channel) const noexcept;
    std::uint32_t readCount(unsigned channel) const noexcept;
    std::uint32_t readControl(unsigned channel) const noexcept;
    std::uint32_t readCnt(unsigned channel) const noexcept;
    std::uint32_t readFill(unsigned channel) const noexcept;

    void writeSad(unsigned channel, std::uint32_t value) noexcept;
    void writeDad(unsigned channel, std::uint32_t value) noexcept;
    void writeCount(unsigned channel, std::uint16_t value) noexcept;
    void writeControl(unsigned channel, std::uint16_t value) noexcept;
    void writeCnt(unsigned channel, std::uint32_t value) noexcept;
    void writeFill(unsigned channel, std::uint32_t value) noexcept;

    bool enabled(unsigned channel) const noexcept;
    bool channelActive(unsigned channel) const noexcept;
    // True while any channel has a pending start or an in-progress pass. The
    // scheduler pauses this CPU while busy() is true.
    bool busy() const noexcept;
    Trigger triggerMode(unsigned channel) const noexcept;

    // Advances the controller to master cycle `cycle`. Machine calls this
    // once per master tick before running CPU slots. At most one transfer
    // unit per controller is executed per tick, for the highest-priority
    // active channel.
    void tick(std::uint64_t cycle) noexcept;

    // Signals an edge trigger at master cycle `cycle`. Immediate triggers are
    // driven by enable 0 -> 1 instead and are ignored here. Channels already
    // pending or active are not restarted.
    void trigger(Trigger trigger, std::uint64_t cycle) noexcept;

private:
    struct Channel {
        std::uint32_t sad = 0u;
        std::uint32_t dad = 0u;
        std::uint32_t cnt = 0u;
        std::uint32_t curSrc = 0u;
        std::uint32_t curDst = 0u;
        std::uint32_t remaining = 0u;
        std::uint64_t startDue = 0u;
        std::uint64_t nextUnitCycle = 0u;
        bool startPending = false;
        bool active = false;
    };

    unsigned countBits(unsigned channel) const noexcept;
    std::uint32_t countMask(unsigned channel) const noexcept;
    std::uint32_t countControlMask(unsigned channel) const noexcept;
    std::uint32_t sourceAddressMask(unsigned channel) const noexcept;
    std::uint32_t destinationAddressMask(unsigned channel) const noexcept;
    std::uint32_t effectiveCount(unsigned channel) const noexcept;

    void writeCntValue(unsigned channel, std::uint32_t value) noexcept;
    void armChannel(unsigned channel) noexcept;
    void disarmChannel(unsigned channel) noexcept;
    void beginPass(unsigned channel, std::uint64_t cycle) noexcept;
    void runUnit(unsigned channel, std::uint64_t cycle) noexcept;
    void finishPass(unsigned channel) noexcept;

    static std::uint32_t advanceAddress(std::uint32_t pointer, unsigned mode,
                                        std::uint32_t unitSize,
                                        std::uint32_t mask) noexcept;

    cpu::CpuModel cpu_;
    InterruptController* interrupts_ = nullptr;
    SystemBus* bus_ = nullptr;
    std::array<Channel, kChannelCount> channels_{};
    std::array<std::uint32_t, kChannelCount> fill_{};
    std::uint64_t currentCycle_ = 0u;
};

}  // namespace duet::system
