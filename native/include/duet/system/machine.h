#pragma once

#include <cstdint>

#include "duet/audio/sound.h"
#include "duet/cpu/cpu.h"
#include "duet/firmware/firmware.h"
#include "duet/memory/memory_bus.h"
#include "duet/system/arm7_halt.h"
#include "duet/system/arm9_math.h"
#include "duet/system/boot.h"
#include "duet/system/dma.h"
#include "duet/system/interrupt_controller.h"
#include "duet/system/ipc.h"
#include "duet/system/keypad.h"
#include "duet/system/rtc.h"
#include "duet/system/spi.h"
#include "duet/system/system_bus.h"
#include "duet/system/touchscreen.h"
#include "duet/system/timers.h"
#include "duet/video/display.h"
#include "duet/video/frame_buffer.h"
#include "duet/video/renderer.h"
#include "duet/video/video_memory.h"

namespace duet::system {

// The original DS system so far: two CPUs, the memory/MMIO bus, both
// interrupt controllers, both timer banks, both DMA controllers, the shared
// IPC block, the keypad, and a deterministic shared master clock.
//
// Clock model: one master tick is one 33.513982 MHz cycle (the bus clock and
// the timer clock for both CPUs). On every tick the ARM9 math coprocessor
// advances by one cycle, both timer banks advance by one cycle, the Game Card
// controller advances (completing due SPI bytes,
// producing due FIFO words and zero-length completions), cartridge DMA
// requests are raised when card data is ready, display-derived DMA trigger
// edges are evaluated, both DMA controllers advance, then the CPUs receive
// instruction slots in the fixed order ARM9, ARM7, ARM9: two ARM9 slots and one ARM7 slot per master tick,
// which matches the 2:1 ARM9:ARM7 core clock ratio when each instruction is
// given one core-clock slot. A CPU with a pending/active DMA pass is skipped
// in that tick. This is a deterministic interleaving, not a cycle-accurate
// timing model: instructions do not consume memory wait states or multi-cycle
// latencies.
//
// The display counter is 355 dots per line at 6 master cycles per dot (2130
// cycles/line), 192 visible lines followed by 71 blank lines (263 lines,
// 560190 cycles per frame). It drives both the M6 display-derived DMA trigger
// edges and the M7 DisplayController/VCOUNT/DISPSTAT state, and at the start
// of VBlank (line 192, dot 0) the platform-neutral Renderer draws one
// completed 256x192 frame for each 2D engine into two reused FrameBuffers
// (Engine A into frameBuffer(), Engine B into engineBFrameBuffer()) and, if
// set, delivers the primary Engine A frame synchronously to the registered
// FrameSink. HBlank DMA triggers
// at dot 256 of visible lines (cycle 1536); the DISPSTAT HBlank flag/IRQ edge
// is at cycle 1606 of every line. Display-start DMA triggers at dot 0 of
// scanlines 2-193 inclusive, and VBlank DMA triggers at the start of line
// 192. These are edges, so a channel armed just after an edge waits for the
// next one.
//
// Audio: every master tick advances the platform-neutral SoundUnit by one
// 33.513982 MHz cycle. It clocks the 16 DS sound channels at half the master
// clock and mixes one stereo sample every 1024 master cycles (32,728.498 Hz
// effective), delivering it to the registered AudioSink on the emulator
// thread. No separate audio scheduler or host resampling lives in Machine.
class Machine {
public:
    static constexpr std::uint32_t kMasterClockHz = 33513982u;

    static constexpr std::uint32_t kDisplayDotsPerLine = 355u;
    static constexpr std::uint32_t kDisplayVisibleDots = 256u;
    static constexpr std::uint32_t kMasterCyclesPerDot = 6u;
    static constexpr std::uint32_t kDisplayCyclesPerLine =
        kDisplayDotsPerLine * kMasterCyclesPerDot;
    static constexpr std::uint32_t kDisplayVisibleCycles =
        kDisplayVisibleDots * kMasterCyclesPerDot;
    static constexpr std::uint32_t kDisplayVisibleLines = 192u;
    static constexpr std::uint32_t kDisplayStartFirstLine = 2u;
    static constexpr std::uint32_t kDisplayStartEndLine = 194u;
    static constexpr std::uint32_t kDisplayTotalLines = 263u;
    static constexpr std::uint32_t kDisplayFrameCycles =
        kDisplayCyclesPerLine * kDisplayTotalLines;

    Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;
    Machine(Machine&&) = delete;
    Machine& operator=(Machine&&) = delete;

    // Resets both CPUs, interrupt controllers, timer banks, DMA controllers,
    // IPC state, keypad input and KEYCNT, WRAMCNT, BIOSPROT, the Game Card
    // controller registers/protocol state, the SPI host and flash protocol
    // state, POSTFLG and boot diagnostics, and the master clock. Main RAM,
    // WRAM backing contents, host-uploaded BIOS images, the loaded firmware
    // image (including guest flash writes), attachments, the mounted
    // cartridge and a loaded user key table are retained.
    void reset();

    cpu::Cpu& arm9() noexcept { return arm9_; }
    cpu::Cpu& arm7() noexcept { return arm7_; }
    const cpu::Cpu& arm9() const noexcept { return arm9_; }
    const cpu::Cpu& arm7() const noexcept { return arm7_; }

    InterruptController& arm9Interrupts() noexcept { return arm9Interrupts_; }
    InterruptController& arm7Interrupts() noexcept { return arm7Interrupts_; }
    const InterruptController& arm9Interrupts() const noexcept { return arm9Interrupts_; }
    const InterruptController& arm7Interrupts() const noexcept { return arm7Interrupts_; }

    TimerBank& arm9Timers() noexcept { return arm9Timers_; }
    TimerBank& arm7Timers() noexcept { return arm7Timers_; }
    const TimerBank& arm9Timers() const noexcept { return arm9Timers_; }
    const TimerBank& arm7Timers() const noexcept { return arm7Timers_; }

    DmaController& arm9Dma() noexcept { return arm9Dma_; }
    DmaController& arm7Dma() noexcept { return arm7Dma_; }
    const DmaController& arm9Dma() const noexcept { return arm9Dma_; }
    const DmaController& arm7Dma() const noexcept { return arm7Dma_; }

    Ipc& ipc() noexcept { return ipc_; }
    const Ipc& ipc() const noexcept { return ipc_; }

    Keypad& keypad() noexcept { return keypad_; }
    const Keypad& keypad() const noexcept { return keypad_; }

    Arm9Math& arm9Math() noexcept { return arm9Math_; }
    const Arm9Math& arm9Math() const noexcept { return arm9Math_; }

    Rtc& rtc() noexcept { return rtc_; }
    const Rtc& rtc() const noexcept { return rtc_; }

    Arm7Halt& arm7Halt() noexcept { return arm7Halt_; }
    const Arm7Halt& arm7Halt() const noexcept { return arm7Halt_; }

    memory::MemoryBus& memory() noexcept { return memory_; }
    const memory::MemoryBus& memory() const noexcept { return memory_; }

    SystemBus& bus() noexcept { return bus_; }
    const SystemBus& bus() const noexcept { return bus_; }

    video::VideoMemory& videoMemory() noexcept { return videoMemory_; }
    const video::VideoMemory& videoMemory() const noexcept { return videoMemory_; }

    video::DisplayController& display() noexcept { return display_; }
    const video::DisplayController& display() const noexcept { return display_; }

    video::Renderer& renderer() noexcept { return renderer_; }
    const video::Renderer& renderer() const noexcept { return renderer_; }

    // Primary (Engine A) rendered frame.
    video::FrameBuffer& frameBuffer() noexcept { return frameBuffer_; }
    const video::FrameBuffer& frameBuffer() const noexcept { return frameBuffer_; }

    // Secondary (Engine B) rendered frame.
    video::FrameBuffer& engineBFrameBuffer() noexcept { return engineBFrameBuffer_; }
    const video::FrameBuffer& engineBFrameBuffer() const noexcept {
        return engineBFrameBuffer_;
    }

    // Registers a non-owning frame sink. Passing nullptr disables delivery.
    // The sink is retained across reset().
    void setFrameSink(video::FrameSink* sink) noexcept { frameSink_ = sink; }
    video::FrameSink* frameSink() const noexcept { return frameSink_; }

    audio::SoundUnit& audio() noexcept { return audio_; }
    const audio::SoundUnit& audio() const noexcept { return audio_; }

    cart::GameCardController& gameCard() noexcept { return gameCard_; }
    const cart::GameCardController& gameCard() const noexcept { return gameCard_; }

    firmware::Firmware& firmware() noexcept { return firmware_; }
    const firmware::Firmware& firmware() const noexcept { return firmware_; }

    Powerman& powerman() noexcept { return powerman_; }
    const Powerman& powerman() const noexcept { return powerman_; }

    SpiController& spi() noexcept { return spi_; }
    const SpiController& spi() const noexcept { return spi_; }

    Touchscreen& touchscreen() noexcept { return touchscreen_; }
    const Touchscreen& touchscreen() const noexcept { return touchscreen_; }

    BootController& boot() noexcept { return boot_; }
    const BootController& boot() const noexcept { return boot_; }

    // Boot controller convenience wrappers.
    bool bootFirmware() { return boot_.bootFirmware(*this); }
    bool bootDirect() { return boot_.bootDirect(*this); }

    // Registers a non-owning audio sink. Passing nullptr disables delivery.
    // The sink is retained across reset().
    void setAudioSink(audio::AudioSink* sink) noexcept { audio_.setSink(sink); }
    audio::AudioSink* audioSink() const noexcept { return audio_.sink(); }

    // Number of master ticks executed since construction or the last reset().
    std::uint64_t masterCycles() const noexcept { return masterCycles_; }

    // Advances the machine by exactly one master tick: timers tick once,
    // display DMA trigger edges are evaluated, both DMA controllers advance,
    // then ARM9, ARM7, ARM9 each execute one instruction slot (or take a
    // sampled exception) through the system bus unless that CPU is halted by
    // an active/pending DMA pass.
    void stepMasterCycle();

    // Repeats stepMasterCycle() `cycles` times.
    void runMasterCycles(std::uint64_t cycles);

private:
    void serviceDisplayTriggers(std::uint64_t cycle) noexcept;

    cpu::Cpu arm9_;
    cpu::Cpu arm7_;
    memory::MemoryBus memory_;
    video::VideoMemory videoMemory_;
    video::DisplayController display_;
    video::Renderer renderer_;
    video::FrameBuffer frameBuffer_;
    video::FrameBuffer engineBFrameBuffer_;
    video::FrameSink* frameSink_ = nullptr;
    InterruptController arm9Interrupts_;
    InterruptController arm7Interrupts_;
    TimerBank arm9Timers_;
    TimerBank arm7Timers_;
    DmaController arm9Dma_;
    DmaController arm7Dma_;
    Ipc ipc_;
    Keypad keypad_;
    Arm9Math arm9Math_;
    Rtc rtc_;
    Arm7Halt arm7Halt_;
    audio::SoundUnit audio_;
    cart::GameCardController gameCard_;
    firmware::Firmware firmware_;
    Touchscreen touchscreen_;
    Powerman powerman_;
    SpiController spi_;
    BootController boot_;
    SystemBus bus_;
    std::uint64_t masterCycles_ = 0u;
    bool rtcInterruptPrevious_ = false;
};

}  // namespace duet::system
