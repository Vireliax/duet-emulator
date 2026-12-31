#pragma once

#include <array>
#include <cstdint>

#include "duet/cpu/cpu.h"

namespace duet::video {

// Display controller registers for both 2D engines: DISPCNT (Engine A at
// 0x04000000, Engine B at 0x04001000), BG0CNT-BG3CNT, BG0HOFS-BG3HOFS and
// BG0VOFS-BG3VOFS, plus the shared display timing state used by DISPSTAT
// (0x04000004) and VCOUNT (0x04000006).
//
// DISPSTAT is per CPU (ARM9 and ARM7 each have their own enable bits, LYC,
// and status view) while VCOUNT and the physical line counter are shared.
// Writable DISPSTAT bits are 0xFFB8: bits 3-5 IRQ enables, bit 7 LYC bit 8,
// bits 8-15 LYC bits 7-0. Bits 0-2 are read-only status:
//
//   bit 0  VBlank flag    set on lines 192..261, clear on 262 and 0..191
//   bit 1  HBlank flag    set from cycle 1606 of every line to line end
//   bit 2  VCount match   set while VCOUNT == LYC
//
// VBlank IRQ (IF bit 0) fires on the 0->1 edge of the VBlank flag at line
// 192; HBlank IRQ (IF bit 1) on the 0->1 edge of the HBlank flag at cycle
// 1606 of every line 0..262; VCount IRQ (IF bit 2) on the 0->1 edge of the
// match flag at a scanline update. Only an enable bit that is set when the
// edge occurs latches IF, and rewriting DISPSTAT while a flag stays set does
// not create another edge.
//
// VCOUNT is 9 bits (0..262) and is shared by both CPUs. Writes are latched
// and applied at the next scanline update, and only when both the current and
// written line are in the documented link-synchronization window 202..212;
// writes outside that window are ignored. LYC = dispstat[8..15] | dispstat[7]<<8.
//
// POWCNT1 (0x04000304, ARM9) is the 16-bit Graphics Power Control register;
// only bits 0, 1, 2, 3, 9 and 15 are implemented (mask 0x820F). POWCNT2
// (0x04000304, ARM7) is the 16-bit Sound/Wi-Fi Power Control register; bits
// 0-1 are implemented (mask 0x0003). Both registers are stored and read back;
// reset clears them, and direct boot loads the documented 0x820F / 0x0001.
//
// GXSTAT (0x04000600, ARM9, 32-bit) is a minimal geometry-status stub:
// because no 3D command FIFO, matrix stacks, or geometry engine are modeled,
// it reports an always-empty, non-busy FIFO (bits 25-26 set) and zero stack
// pointers. Bits 30-31 (FIFO IRQ mode) are stored; writing 1 to bit 15
// clears the stack-error flag and resets the projection stack pointer. The
// geometry command ports, GXFIFO, matrix stacks, and 3D rendering remain
// unimplemented, so games that require 3D output are not supported.
//
// DISP3DCNT (0x04000060, ARM9-only, 16-bit) is a minimal 3D display-control
// stub. Bits 0-11 (texture/shading/alpha/AA/edge/fog controls) and bit 14
// (rear-plane mode) are stored and read back; the status bits 12-13
// (RDLINES underflow and polygon/vertex RAM overflow) always read zero and
// writing 1 to them is accepted as a no-op acknowledge because no geometry
// engine is modeled. Bit 15 is unused and reads zero. Writing DISP3DCNT does
// not enable any 3D rendering by itself; 3D output remains unsupported.
//
// BGxCNT is 16 bits; BGxHOFS/BGxVOFS store the written 16-bit value and the
// renderer uses bits 0-8 as an unsigned 9-bit offset. HBlank timing here is
// cycle 1606 after line start (GBATEK's documented NDS9 HBlank assertion,
// also matching DS Lite measurements). The M6 DMA HBlank trigger remains at
// cycle 1536 for backwards compatibility; the two are independent edges.
class DisplayController {
public:
    static constexpr unsigned kEngineA = 0u;
    static constexpr unsigned kEngineB = 1u;

    static constexpr std::uint32_t kDispCntAddress[2] = {0x04000000u, 0x04001000u};
    static constexpr std::uint32_t kDispStatAddress = 0x04000004u;
    static constexpr std::uint32_t kVCountAddress = 0x04000006u;
    static constexpr std::uint32_t kPowerCntAddress = 0x04000304u;
    static constexpr std::uint32_t kDisp3dCntAddress = 0x04000060u;
    static constexpr std::uint32_t kGxStatAddress = 0x04000600u;
    static constexpr std::uint16_t kDisp3dCntMask = 0x4FFFu;
    static constexpr std::uint16_t kDisp3dCntStatusMask = 0x3000u;
    static constexpr std::uint32_t kGxStatFifoLessThanHalf = 1u << 25;
    static constexpr std::uint32_t kGxStatFifoEmpty = 1u << 26;
    static constexpr std::uint32_t kGxStatIrqMask = 0xC0000000u;
    static constexpr std::uint32_t kGxStatStackError = 1u << 15;
    static constexpr std::uint16_t kPowerCnt1Mask = 0x820Fu;
    static constexpr std::uint16_t kPowerCnt2Mask = 0x0003u;
    static constexpr std::uint16_t kDirectPowerCnt1 = 0x820Fu;
    static constexpr std::uint16_t kDirectPowerCnt2 = 0x0001u;
    static constexpr std::uint32_t kBgCntBase[2] = {0x04000008u, 0x04001008u};
    static constexpr std::uint32_t kBgOffsetBase[2] = {0x04000010u, 0x04001010u};
    // Register offsets relative to each engine's base (0x04000000 / 0x04001000).
    static constexpr std::uint32_t kBgPAOffset = 0x020u;  // BG2 PA..PD, then BG3 PA..PD
    static constexpr std::uint32_t kWinHOffset = 0x040u;  // WIN0H, WIN1H
    static constexpr std::uint32_t kWinVOffset = 0x044u;  // WIN0V, WIN1V
    static constexpr std::uint32_t kWinInOffset = 0x048u;
    static constexpr std::uint32_t kWinOutOffset = 0x04Au;
    static constexpr std::uint32_t kMosaicOffset = 0x04Cu;
    static constexpr std::uint32_t kBldCntOffset = 0x050u;
    static constexpr std::uint32_t kBldAlphaOffset = 0x052u;
    static constexpr std::uint32_t kBldYOffset = 0x054u;
    static constexpr std::uint32_t kMasterBrightOffset = 0x06Cu;

    static constexpr std::uint32_t kDispStatWritableMask = 0xFFB8u;
    static constexpr std::uint32_t kEngineBControlMask = 0xC0B1FFF7u;
    static constexpr std::uint16_t kWinInOutMask = 0x3F3Fu;
    static constexpr std::uint16_t kBldAlphaMask = 0x1F1Fu;
    static constexpr std::uint16_t kBldYMask = 0x001Fu;
    static constexpr std::uint16_t kMasterBrightMask = 0xC01Fu;

    static constexpr std::uint32_t kHBlankFlagCycle = 1606u;
    static constexpr std::uint32_t kVBlankFirstLine = 192u;
    static constexpr std::uint32_t kVBlankLastFlagLine = 261u;
    static constexpr std::uint32_t kTotalLines = 263u;
    static constexpr std::uint32_t kSyncFirstLine = 202u;
    static constexpr std::uint32_t kSyncLastLine = 212u;

    static constexpr std::uint16_t kIrqVBlank = 1u << 0;
    static constexpr std::uint16_t kIrqHBlank = 1u << 1;
    static constexpr std::uint16_t kIrqVCount = 1u << 2;

    // Optional notification callback invoked when a display IRQ edge latches.
    // The context is supplied by the host (for example an interrupt
    // controller); the video library does not depend on the system layer.
    using IrqCallback = void (*)(void* context, std::uint16_t irqBits);

    DisplayController() noexcept;

    // Non-owning registration of the two CPUs' IRQ sinks. Until attached,
    // status flags still update but no IRQ notifications are emitted.
    void attachIrqSinks(IrqCallback arm9Callback, void* arm9Context,
                        IrqCallback arm7Callback, void* arm7Context) noexcept;

    // Clears DISPCNT, BGxCNT, BG offsets, DISPSTAT, pending VCOUNT writes, and
    // display timing state. Backing video memory is owned elsewhere and is not
    // touched here.
    void reset() noexcept;

    // Timing events driven by Machine's shared 355x263 counter.
    // lineStart() runs at cycle 0 of every physical line 0..262; it updates
    // VCOUNT, VBlank/HBlank/VCount flags and IRQs. hblankStart() runs at
    // cycle 1606 of every physical line and sets the HBlank flag/IRQ.
    void lineStart(std::uint32_t physicalLine) noexcept;
    void hblankStart() noexcept;

    std::uint16_t vcount() const noexcept { return vcount_; }

    // CPU register access helpers.
    std::uint32_t readDispCnt(unsigned engine) const noexcept;
    void writeDispCnt(unsigned engine, std::uint32_t value) noexcept;

    // POWCNT1 (ARM9 graphics power) and POWCNT2 (ARM7 sound/Wi-Fi power).
    // Writes are masked to the implemented bits; reads return the stored
    // value zero-extended to the requested width by the bus layer.
    std::uint16_t readPowerCnt1() const noexcept { return powerCnt1_; }
    void writePowerCnt1(std::uint16_t value) noexcept {
        powerCnt1_ = static_cast<std::uint16_t>(value & kPowerCnt1Mask);
    }
    std::uint16_t readPowerCnt2() const noexcept { return powerCnt2_; }
    void writePowerCnt2(std::uint16_t value) noexcept {
        powerCnt2_ = static_cast<std::uint16_t>(value & kPowerCnt2Mask);
    }

    // Minimal DISP3DCNT stub (see the file header): stores the 3D control
    // bits, reports zero underflow/overflow status, and models no 3D output.
    std::uint16_t readDisp3dCnt() const noexcept { return disp3dCnt_; }
    void writeDisp3dCnt(std::uint16_t value) noexcept {
        // Bits 12-13 are write-1-to-clear status flags that always read zero;
        // bit 15 is unused. Store only the control bits.
        disp3dCnt_ = static_cast<std::uint16_t>(value & kDisp3dCntMask);
    }

    // Minimal GXSTAT stub (see the file header): always-empty FIFO, no busy
    // flags or stack activity, stored FIFO IRQ mode, write-1-to-clear stack
    // error.
    std::uint32_t readGxStat() const noexcept {
        return kGxStatFifoLessThanHalf | kGxStatFifoEmpty |
               (gxStatStackError_ ? kGxStatStackError : 0u) |
               ((gxStatIrqMode_ << 30) & kGxStatIrqMask);
    }
    void writeGxStat(std::uint32_t value) noexcept {
        gxStatIrqMode_ = static_cast<std::uint8_t>((value >> 30) & 3u);
        if ((value & kGxStatStackError) != 0u) {
            gxStatStackError_ = false;
        }
    }
    std::uint16_t readBgCnt(unsigned engine, unsigned bg) const noexcept;
    void writeBgCnt(unsigned engine, unsigned bg, std::uint16_t value) noexcept;
    std::uint16_t readBgHOffset(unsigned engine, unsigned bg) const noexcept;
    void writeBgHOffset(unsigned engine, unsigned bg, std::uint16_t value) noexcept;
    std::uint16_t readBgVOffset(unsigned engine, unsigned bg) const noexcept;
    void writeBgVOffset(unsigned engine, unsigned bg, std::uint16_t value) noexcept;

    // Affine BG parameters (affineIndex 0 = BG2, 1 = BG3). PA-PD are signed
    // 16-bit values stored raw; reference points are stored as raw 32-bit
    // values (the renderer sign-extends the low 28 bits).
    std::uint16_t readBgParam(unsigned engine, unsigned affineIndex,
                              unsigned param) const noexcept;
    void writeBgParam(unsigned engine, unsigned affineIndex, unsigned param,
                      std::uint16_t value) noexcept;
    std::uint32_t readBgRefX(unsigned engine, unsigned affineIndex) const noexcept;
    void writeBgRefX(unsigned engine, unsigned affineIndex, std::uint32_t value) noexcept;
    std::uint32_t readBgRefY(unsigned engine, unsigned affineIndex) const noexcept;
    void writeBgRefY(unsigned engine, unsigned affineIndex, std::uint32_t value) noexcept;

    // Window, mosaic, colour-effect and master-brightness registers.
    std::uint16_t readWinH(unsigned engine, unsigned window) const noexcept;
    void writeWinH(unsigned engine, unsigned window, std::uint16_t value) noexcept;
    std::uint16_t readWinV(unsigned engine, unsigned window) const noexcept;
    void writeWinV(unsigned engine, unsigned window, std::uint16_t value) noexcept;
    std::uint16_t readWinIn(unsigned engine) const noexcept;
    void writeWinIn(unsigned engine, std::uint16_t value) noexcept;
    std::uint16_t readWinOut(unsigned engine) const noexcept;
    void writeWinOut(unsigned engine, std::uint16_t value) noexcept;
    std::uint16_t readMosaic(unsigned engine) const noexcept;
    void writeMosaic(unsigned engine, std::uint16_t value) noexcept;
    std::uint16_t readBldCnt(unsigned engine) const noexcept;
    void writeBldCnt(unsigned engine, std::uint16_t value) noexcept;
    std::uint16_t readBldAlpha(unsigned engine) const noexcept;
    void writeBldAlpha(unsigned engine, std::uint16_t value) noexcept;
    std::uint16_t readBldY(unsigned engine) const noexcept;
    void writeBldY(unsigned engine, std::uint16_t value) noexcept;
    std::uint16_t readMasterBright(unsigned engine) const noexcept;
    void writeMasterBright(unsigned engine, std::uint16_t value) noexcept;

    // Per-CPU DISPSTAT view (ARM9 = cpuIndex 0, ARM7 = 1).
    std::uint16_t readDispStat(cpu::CpuModel cpu) const noexcept;
    void writeDispStat(cpu::CpuModel cpu, std::uint16_t value) noexcept;

    // Shared VCOUNT register. Writes are latched subject to the 202..212
    // synchronization window.
    std::uint16_t readVCount() const noexcept { return vcount_; }
    void writeVCount(std::uint16_t value) noexcept;

private:
    static std::size_t slot(cpu::CpuModel cpu) noexcept {
        return cpu == cpu::CpuModel::Arm946eS ? 0u : 1u;
    }
    void raiseFor(std::size_t cpuSlot, std::uint16_t irqBit) noexcept;
    void updateMatch(std::size_t cpuSlot, bool applyEdge) noexcept;

    std::uint16_t powerCnt1_ = 0u;
    std::uint16_t powerCnt2_ = 0u;
    std::uint16_t disp3dCnt_ = 0u;
    std::uint8_t gxStatIrqMode_ = 0u;
    bool gxStatStackError_ = false;
    std::array<std::uint32_t, 2> dispCnt_{};
    std::array<std::array<std::uint16_t, 4>, 2> bgCnt_{};
    std::array<std::array<std::uint16_t, 4>, 2> bgHOffset_{};
    std::array<std::array<std::uint16_t, 4>, 2> bgVOffset_{};
    std::array<std::array<std::array<std::uint16_t, 4>, 2>, 2> bgParam_{};
    std::array<std::array<std::uint32_t, 2>, 2> bgRefX_{};
    std::array<std::array<std::uint32_t, 2>, 2> bgRefY_{};
    std::array<std::array<std::uint16_t, 2>, 2> winH_{};
    std::array<std::array<std::uint16_t, 2>, 2> winV_{};
    std::array<std::uint16_t, 2> winIn_{};
    std::array<std::uint16_t, 2> winOut_{};
    std::array<std::uint16_t, 2> mosaic_{};
    std::array<std::uint16_t, 2> bldCnt_{};
    std::array<std::uint16_t, 2> bldAlpha_{};
    std::array<std::uint16_t, 2> bldY_{};
    std::array<std::uint16_t, 2> masterBright_{};
    std::array<std::uint16_t, 2> dispStat_{};
    std::array<IrqCallback, 2> irqCallbacks_{};
    std::array<void*, 2> irqContexts_{};
    std::uint16_t vcount_ = 0u;
    std::uint16_t vcountPending_ = 0u;
    bool vcountWritePending_ = false;
};

}  // namespace duet::video
