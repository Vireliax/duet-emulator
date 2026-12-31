#include "duet/system/machine.h"

namespace duet::system {

namespace {

void raiseDisplayIrq(void* context, std::uint16_t irqBits) noexcept {
    static_cast<InterruptController*>(context)->raise(irqBits);
}

// Game Card IRQ routing: slot 0 is ARM9, slot 1 is ARM7. The controller has
// already decided whether the event applies to a slot; this forwards the
// single interrupt bit to that CPU's interrupt controller.
void raiseGameCardIrq(void* context, unsigned slot, unsigned bit) noexcept {
    Machine* machine = static_cast<Machine*>(context);
    if (slot == 0u) {
        machine->arm9Interrupts().raise(1u << bit);
    } else if (slot == 1u) {
        machine->arm7Interrupts().raise(1u << bit);
    }
}

// Internal sound-DMA fetch path: reads ARM7-addressable memory through the
// same system bus used by ARM7, so permissions and memory regions stay
// consistent. The SoundUnit enforces the ARM7 BIOS restriction itself.
bool readArm7SoundMemory(void* context, std::uint32_t address,
                         std::uint32_t& value) noexcept {
    return static_cast<SystemBus*>(context)->read32(cpu::CpuModel::Arm7Tdmi,
                                                     address, value);
}

void raiseSpiIrq(void* context) noexcept {
    static_cast<InterruptController*>(context)->raise(1u << 23);
}

}  // namespace

Machine::Machine()
    : arm9_(cpu::CpuModel::Arm946eS),
      arm7_(cpu::CpuModel::Arm7Tdmi),
      arm9Interrupts_(cpu::CpuModel::Arm946eS),
      arm7Interrupts_(cpu::CpuModel::Arm7Tdmi),
      arm9Dma_(cpu::CpuModel::Arm946eS),
      arm7Dma_(cpu::CpuModel::Arm7Tdmi),
      gameCard_(),
      firmware_(),
      touchscreen_(),
      powerman_(),
      spi_(),
      boot_(),
      bus_(memory_, videoMemory_, display_, arm9Interrupts_, arm7Interrupts_,
           arm9Timers_, arm7Timers_, keypad_, arm9Dma_, arm7Dma_, ipc_, audio_,
           gameCard_, spi_, boot_, touchscreen_, arm9Math_, rtc_, arm7Halt_) {
    display_.attachIrqSinks(&raiseDisplayIrq, &arm9Interrupts_, &raiseDisplayIrq,
                            &arm7Interrupts_);
    arm9Interrupts_.attach(&arm9_);
    arm7Interrupts_.attach(&arm7_);
    arm9Timers_.attach(&arm9Interrupts_);
    arm7Timers_.attach(&arm7Interrupts_);
    arm9Dma_.attach(&arm9Interrupts_);
    arm7Dma_.attach(&arm7Interrupts_);
    arm9Dma_.attachBus(&bus_);
    arm7Dma_.attachBus(&bus_);
    ipc_.attach(cpu::CpuModel::Arm946eS, &arm9Interrupts_);
    ipc_.attach(cpu::CpuModel::Arm7Tdmi, &arm7Interrupts_);
    keypad_.attach(cpu::CpuModel::Arm946eS, &arm9Interrupts_);
    keypad_.attach(cpu::CpuModel::Arm7Tdmi, &arm7Interrupts_);
    audio_.attachMemory(&readArm7SoundMemory, &bus_);
    gameCard_.attachIrq(&raiseGameCardIrq, this);
    spi_.attachPowerman(&powerman_);
    spi_.attachFirmware(&firmware_);
    spi_.attachTouchscreen(&touchscreen_);
    spi_.attachIrq(&raiseSpiIrq, &arm7Interrupts_);
    reset();
}

void Machine::reset() {
    arm9_.reset();
    arm7_.reset();
    arm9Interrupts_.reset();
    arm7Interrupts_.reset();
    arm9Timers_.reset();
    arm7Timers_.reset();
    arm9Dma_.reset();
    arm7Dma_.reset();
    ipc_.reset();
    keypad_.reset();
    arm9Math_.reset();
    rtc_.reset();
    arm7Halt_.reset();
    memory_.reset();
    display_.reset();
    videoMemory_.reset();
    audio_.reset();
    gameCard_.reset();
    touchscreen_.reset();
    powerman_.reset();
    spi_.reset();
    boot_.reset();
    masterCycles_ = 0u;
    rtcInterruptPrevious_ = false;
}

void Machine::serviceDisplayTriggers(std::uint64_t cycle) noexcept {
    const std::uint32_t frameCycle =
        static_cast<std::uint32_t>(cycle % kDisplayFrameCycles);
    const std::uint32_t line = frameCycle / kDisplayCyclesPerLine;
    const std::uint32_t lineCycle = frameCycle % kDisplayCyclesPerLine;

    if (line >= kDisplayStartFirstLine && line < kDisplayStartEndLine &&
        lineCycle == 0u) {
        arm9Dma_.trigger(DmaController::Trigger::DisplayStart, cycle);
        arm7Dma_.trigger(DmaController::Trigger::DisplayStart, cycle);
    }
    if (line < kDisplayVisibleLines) {
        if (lineCycle == kDisplayVisibleCycles) {
            arm9Dma_.trigger(DmaController::Trigger::HBlank, cycle);
            arm7Dma_.trigger(DmaController::Trigger::HBlank, cycle);
        }
    } else if (line == kDisplayVisibleLines && lineCycle == 0u) {
        arm9Dma_.trigger(DmaController::Trigger::VBlank, cycle);
        arm7Dma_.trigger(DmaController::Trigger::VBlank, cycle);
    }

    // Display state: line-start events (VCOUNT, VBlank/VCount flags and IRQs)
    // on cycle 0 of every physical line, HBlank flag/IRQ at cycle 1606 of
    // every line. Frame rendering/delivery happens at the VBlank edge after
    // the M6 DMA triggers and line-start update so the frame reflects the
    // completed visible period.
    if (lineCycle == 0u) {
        display_.lineStart(line);
        if (line == kDisplayVisibleLines) {
            renderer_.render(videoMemory_, display_, frameBuffer_);
            renderer_.renderEngine(videoMemory_, display_,
                                   video::Renderer::kEngineB,
                                   engineBFrameBuffer_);
            if (frameSink_ != nullptr) {
                frameSink_->onFrame(frameBuffer_);
            }
        }
    } else if (lineCycle == video::DisplayController::kHBlankFlagCycle) {
        display_.hblankStart();
    }
}

void Machine::stepMasterCycle() {
    const std::uint64_t cycle = masterCycles_;

    // Audio advances on the master timeline before CPU slots: channel timers
    // run at half this clock and a stereo sample is mixed every 1024 cycles.
    // Register writes made by a CPU slot on this tick take effect from the
    // next tick, matching the other peripherals.
    audio_.tickMasterCycle();
    arm9Math_.tick();
    rtc_.tickMasterCycle();
    // RTC /INT is wired to the SIO SI input. With RCNT in general-purpose
    // mode (bit 15 set, bit 14 clear) and the SI interrupt enabled (bit 8),
    // a high-to-low transition of /INT raises ARM7 IRQ 7. Enabling the
    // interrupt while /INT is already low does not create an edge.
    if (rtc_.interruptAsserted() && !rtcInterruptPrevious_) {
        const std::uint16_t rcnt = keypad_.rcnt();
        if ((rcnt & 0xC000u) == 0x8000u && (rcnt & 0x0100u) != 0u) {
            arm7Interrupts_.raise(1u << InterruptController::kRtcBit);
        }
    }
    rtcInterruptPrevious_ = rtc_.interruptAsserted();

    // Timers advance first so an overflow on this tick is visible in IF when
    // the CPUs are sampled for interrupts on the same tick.
    arm9Timers_.tick(1u);
    arm7Timers_.tick(1u);

    // Game Card advances before DMA so cartridges whose data word is due on
    // this tick can request a transfer immediately. DRQ is level-like: while
    // data is ready, repeat-mode cartridge DMA channels are (re)started; the
    // existing DMA controller still owns all priorities and scheduling.
    gameCard_.tick(cycle);
    spi_.tick(cycle);
    if (gameCard_.dataReady(cart::GameCardController::kArm9Slot)) {
        arm9Dma_.trigger(DmaController::Trigger::DsCartridge, cycle);
    }
    if (gameCard_.dataReady(cart::GameCardController::kArm7Slot)) {
        arm7Dma_.trigger(DmaController::Trigger::DsCartridge, cycle);
    }

    // Display edges and DMA run before CPU slots. A DMA write performed in a
    // CPU slot schedules its work for a later tick, and the CPU is skipped
    // while its controller reports a pending or active pass.
    serviceDisplayTriggers(cycle);
    arm9Dma_.tick(cycle);
    arm7Dma_.tick(cycle);

    // Fixed 2:1 interleave: ARM9, ARM7, ARM9 slots within each master tick.
    if (!arm9Dma_.busy()) {
        (void)arm9_.step(bus_);
    }
    // ARM7 HALT: while halted the ARM7 receives no instruction slots. It
    // wakes as soon as an enabled ARM7 interrupt is pending (IE & IF),
    // regardless of IME or CPSR.I; the normal IRQ sample then decides whether
    // the IRQ is taken. Checked after the preceding ARM9 slot so an IRQ
    // raised by ARM9 is visible on this tick.
    if (arm7Halt_.halted() && arm7Interrupts_.anyEnabledPending()) {
        arm7Halt_.wake();
    }
    if (!arm7Dma_.busy() && !arm7Halt_.halted()) {
        (void)arm7_.step(bus_);
    }
    if (!arm9Dma_.busy()) {
        (void)arm9_.step(bus_);
    }

    ++masterCycles_;
}

void Machine::runMasterCycles(std::uint64_t cycles) {
    for (std::uint64_t i = 0u; i < cycles; ++i) {
        stepMasterCycle();
    }
}

}  // namespace duet::system
