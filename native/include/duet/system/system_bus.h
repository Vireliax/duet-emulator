#pragma once

#include <cstdint>

#include "duet/audio/sound.h"
#include "duet/cart/game_card.h"
#include "duet/system/arm7_halt.h"
#include "duet/system/arm9_math.h"
#include "duet/cpu/cpu.h"
#include "duet/memory/memory_bus.h"
#include "duet/system/boot.h"
#include "duet/system/dma.h"
#include "duet/system/interrupt_controller.h"
#include "duet/system/ipc.h"
#include "duet/system/keypad.h"
#include "duet/system/mmio_bus.h"
#include "duet/system/rtc.h"
#include "duet/system/spi.h"
#include "duet/system/timers.h"
#include "duet/system/touchscreen.h"
#include "duet/video/display.h"
#include "duet/video/video_memory.h"

namespace duet::system {

// CPU bus for the implemented machine: MMIO registers first, then the
// existing memory bus (main RAM, shared/private WRAM, BIOS, WRAMCNT).
//
// The implemented register set is:
//
//   0x04000000             DISPCNT Engine A, ARM9, 32-bit read/write
//   0x04001000             DISPCNT Engine B, ARM9, 32-bit read/write
//   0x04000004             DISPSTAT, per-CPU 16-bit view (status IRQs)
//   0x04000006             VCOUNT, shared 16-bit read/write (sync window)
//   0x04000008-0x0400000F  BG0CNT-BG3CNT Engine A, ARM9, 16-bit
//   0x04000010-0x0400001F  BG0HOFS/BG0VOFS..BG3HOFS/BG3VOFS Engine A, ARM9
//   0x04000020-0x0400003F  BG2/BG3 affine PA/PB/PC/PD and ref X/Y, ARM9
//   0x04000040-0x04000054  WIN0H/1H, WIN0V/1V, WININ, WINOUT, MOSAIC,
//                           BLDCNT, BLDALPHA, BLDY, ARM9, 16-bit
//   0x0400006C             MASTER_BRIGHT Engine A, ARM9, 16-bit
//   0x04000600             GXSTAT, ARM9, 32-bit read/write (minimal geometry
//                          status stub: FIFO always empty, IRQ-mode bits
//                          stored, bit 15 write-1-to-clear accepted; no 3D)
//   0x04001008-0x0400101F  Engine B BGxCNT and BGxHOFS/BGxVOFS, ARM9
//   0x04001020-0x0400103F  Engine B BG2/BG3 affine registers, ARM9
//   0x04001040-0x04001054  Engine B window/mosaic/blend registers, ARM9
//   0x0400106C             MASTER_BRIGHT Engine B, ARM9, 16-bit
//   0x04000240-0x04000246  VRAMCNT A-G, ARM9, 8-bit read/write; aligned
//                          16/32-bit accesses decompose across these bytes
//                          (and WRAMCNT at 0x04000247 when covered)
//   0x04000248-0x04000249  VRAMCNT H-I, ARM9, 8-bit read/write; halfword or
//                          word accesses at 0x04000248 also accepted
//   0x04000240             VRAMSTAT, ARM7, 8-bit read-only (writes ignored)
//   0x040000B0-0x040000DF  DMA0-DMA3, per CPU, SAD/DAD/CNT word and
//                           CNT_L/CNT_H halfword lanes
//   0x040000E0-0x040000EF  DMA0FILL-DMA3FILL, ARM9 only, 32-bit
//   0x04000100-0x0400010F  TM0-TM3, per CPU, 16-bit lanes and 32-bit word
//   0x04000130             KEYINPUT, both CPUs, 16-bit read (writes ignored)
//   0x04000132             KEYCNT, per CPU, 16-bit read/write
//   0x04000134             RCNT, ARM7 only, 8/16-bit read/write debug serial latch
//   0x04000136             EXTKEYIN, ARM7 only, 16-bit read (writes ignored;
//                           bit 6 is pen-down, 0 while touched)
//   0x04000138             RTC, ARM7 only, 16-bit read/write with byte lanes
//                          at +0/+1 (writes merge into the 16-bit port latch);
//                          Seiko S-35180-class bit-banged clock, no IRQ output
//   0x04000180             IPCSYNC, both CPUs, 16-bit per-CPU view
//   0x04000184             IPCFIFOCNT, both CPUs, 16-bit per-CPU copy
//   0x04000188             IPCFIFOSEND, both CPUs, 32-bit write-only
//   0x040001A0             AUXSPICNT, per CPU, 16-bit read/write; byte
//                          lanes at +0/+1 read/write one byte of the 16-bit
//                          register (writes merge and reapply its mask and
//                          SPI side effects); 32-bit accesses rejected
//   0x040001A2             AUXSPIDATA, per CPU, 8-bit read/write
//   0x040001A4             ROMCTRL, per CPU, 32-bit read/write
//   0x040001A8-0x040001AF  CARD_COMMAND, per CPU, 8-bit write-only (reads zero)
//   0x040001B0/0x040001B4  KEY2 seed low, per CPU, 32-bit read/write
//   0x040001B8/0x040001BA  KEY2 seed high, per CPU, 16-bit read/write
//   0x040001C0             SPICNT, ARM7 only, 16-bit read/write
//   0x040001C2             SPIDATA, ARM7 only, 8/16-bit read/write (the low
//                          byte transfers; upper bits are ignored)
//   0x04000280-0x040002BF  ARM9 math coprocessor: DIVCNT, 64-bit DIV_NUMER/
//                          DENOM/RESULT/DIVREM_RESULT, SQRTCNT, SQRT_RESULT,
//                          SQRT_PARAM; ARM9 only, 8/16/32-bit reads, writes
//                          at documented register lanes (results read-only)
//   0x04000300             POSTFLG, both CPUs 8/16/32-bit read/write (ARM7
//                          exposes bit 0 zero-extended in the wider views)
//   0x04000301             ARM7 HALT control, ARM7 only, 8-bit read/write
//                          (reads 0; masked writes of 0x80 halt the ARM7 until
//                          an enabled IRQ is pending; 0x40/0xC0 are accepted
//                          but GBA mode and sleep are not implemented)
//   0x04000304             POWCNT1, ARM9 only, 16/32-bit read/write
//                          (graphics power, mask 0x820F; upper half ignored)
//   0x04000304             POWCNT2, ARM7 only, 16/32-bit read/write
//                          (sound/Wi-Fi power, mask 0x0003; upper half ignored)
//   0x04000308             BIOSPROT, ARM7 only, 32-bit read/write
//   0x04000204             EXMEMCNT, both CPUs, 16-bit read/write
//   0x04100010             Game Card data port, per CPU, 32-bit read/write
//   0x04000208             IME, per CPU, 16-bit and 32-bit read/write
//   0x04000210             IE, per CPU, 32-bit read/write
//   0x04000214             IF, per CPU, 32-bit read/write (write-1-to-clear)
//   0x04000400-0x040004FF  SOUND0-15CNT/SAD/TMR/PNT/LEN, ARM7 only;
//                          ARM9 reads in 0x04000400-0x04000507 return zero
//                          and ARM9 writes are ignored (no sound access)
//   0x04000500             SOUNDCNT, ARM7 only, 8/16/32-bit read/write
//   0x04000504             SOUNDBIAS, ARM7 only, 16/32-bit read/write
//   0x04100000             IPCFIFORECV, both CPUs, 32-bit read-only
//   0x08000000-0x09FFFFFF  GBA Slot ROM, both CPUs, read-only open bus when no
//                          GBA cartridge is present: the CPU selected by
//                          EXMEMCNT bit 7 reads 0xFFFF with 18-cycle timing or
//                          an address-derived halfword otherwise; the
//                          deselected CPU reads 0x00. Writes are ignored.
//   0x0A000000-0x0AFFFFFF  GBA Slot RAM, both CPUs: 0xFF when selected, 0x00
//                          when deselected; writes are ignored.
//
// Interrupt controller, timer, KEYCNT, DMA, and IPC FIFO control registers are
// private copies/views: an access is dispatched to the backing object of the
// initiating CPU. An access with an unsupported width, an unsupported CPU, or
// an unmapped address is rejected (false) and changes nothing. Fetch calls go
// straight to memory.
class SystemBus final : public cpu::Bus {
public:
    SystemBus(memory::MemoryBus& memory,
              video::VideoMemory& videoMemory,
              video::DisplayController& display,
              InterruptController& arm9Interrupts,
              InterruptController& arm7Interrupts,
              TimerBank& arm9Timers,
              TimerBank& arm7Timers,
              Keypad& keypad,
              DmaController& arm9Dma,
              DmaController& arm7Dma,
              Ipc& ipc,
              audio::SoundUnit& sound,
              cart::GameCardController& gameCard,
              SpiController& spi,
              BootController& boot,
              Touchscreen& touchscreen,
              Arm9Math& arm9Math,
              Rtc& rtc,
              Arm7Halt& arm7Halt);
    SystemBus(const SystemBus&) = delete;
    SystemBus& operator=(const SystemBus&) = delete;
    SystemBus(SystemBus&&) = delete;
    SystemBus& operator=(SystemBus&&) = delete;

    const MmioBus& mmio() const noexcept { return mmio_; }
    memory::MemoryBus& memory() noexcept { return memory_; }
    const memory::MemoryBus& memory() const noexcept { return memory_; }
    video::VideoMemory& videoMemory() noexcept { return videoMemory_; }
    const video::VideoMemory& videoMemory() const noexcept { return videoMemory_; }

    static constexpr std::uint32_t kGbaSlotRomBase = 0x08000000u;
    static constexpr std::uint32_t kGbaSlotRomEnd = 0x0A000000u;
    static constexpr std::uint32_t kGbaSlotRamBase = 0x0A000000u;
    static constexpr std::uint32_t kGbaSlotRamEnd = 0x0B000000u;

    bool fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override;
    bool fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override;

    bool read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const override;
    bool read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override;
    bool read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override;

    bool write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) override;
    bool write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) override;
    bool write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) override;

    // Forwards the executing instruction address used by ARM7 BIOSPROT and
    // POSTFLG write restrictions to the memory bus.
    void setExecutionPc(cpu::CpuModel cpu, std::uint32_t address) override;

private:
    struct TimerSlot {
        TimerBank* bank = nullptr;
        unsigned index = 0u;
    };

    struct KeyCntSlot {
        Keypad* keypad = nullptr;
        cpu::CpuModel cpu = cpu::CpuModel::Arm7Tdmi;
    };

    struct RcntByteSlot {
        Keypad* keypad = nullptr;
        unsigned shift = 0u;
    };

    struct RtcByteSlot {
        Rtc* rtc = nullptr;
        unsigned offset = 0u;
    };

    struct MathSlot {
        Arm9Math* math = nullptr;
        std::uint8_t offset = 0u;
        std::uint8_t width = 0u;
    };

    struct DmaSlot {
        DmaController* controller = nullptr;
        unsigned channel = 0u;
    };

    struct IpcSlot {
        Ipc* ipc = nullptr;
        cpu::CpuModel cpu = cpu::CpuModel::Arm7Tdmi;
    };

    struct DisplayEngineSlot {
        video::DisplayController* display = nullptr;
        unsigned engine = 0u;
        unsigned half = 0u;
    };

    struct DisplayBgSlot {
        video::DisplayController* display = nullptr;
        unsigned engine = 0u;
        unsigned bg = 0u;
    };

    struct DisplayStatSlot {
        video::DisplayController* display = nullptr;
        cpu::CpuModel cpu = cpu::CpuModel::Arm7Tdmi;
    };

    struct DisplayAffineSlot {
        video::DisplayController* display = nullptr;
        unsigned engine = 0u;
        unsigned affine = 0u;
        unsigned param = 0u;
    };

    struct DisplayRefSlot {
        video::DisplayController* display = nullptr;
        unsigned engine = 0u;
        unsigned affine = 0u;
        bool isY = false;
        unsigned half = 0u;
    };

    struct DisplayWindowSlot {
        video::DisplayController* display = nullptr;
        unsigned engine = 0u;
        unsigned window = 0u;
    };

    struct DisplayRegSlot {
        video::DisplayController* display = nullptr;
        unsigned engine = 0u;
    };

    struct VramControlSlot {
        video::VideoMemory* memory = nullptr;
        unsigned bank = 0u;
    };

    struct VramWideSlot {
        video::VideoMemory* videoMemory = nullptr;
        memory::MemoryBus* memory = nullptr;
        std::uint32_t offset = 0u;
        std::uint8_t width = 0u;
    };

    struct GameCardSlot {
        cart::GameCardController* controller = nullptr;
        unsigned slot = 0u;
    };

    struct GameCardSlotByte {
        cart::GameCardController* controller = nullptr;
        unsigned slot = 0u;
        unsigned byte = 0u;  // 0 = low byte at +0, 1 = high byte at +1
    };

    struct GameCardCommandSlot {
        cart::GameCardController* controller = nullptr;
        unsigned slot = 0u;
        unsigned index = 0u;
    };

    struct GameCardSeedSlot {
        cart::GameCardController* controller = nullptr;
        unsigned slot = 0u;
        unsigned seedIndex = 0u;
    };

    struct BootSlot {
        BootController* boot = nullptr;
        const memory::MemoryBus* memory = nullptr;
        cpu::CpuModel cpu = cpu::CpuModel::Arm7Tdmi;
    };

    struct SoundChannelSlot {
        audio::SoundUnit* sound = nullptr;
        unsigned channel = 0u;
    };

    struct SoundChannelCntSlot {
        audio::SoundUnit* sound = nullptr;
        unsigned channel = 0u;
        unsigned shift = 0u;
        std::uint32_t fieldMask = 0u;
    };

    struct SoundGlobalSlot {
        audio::SoundUnit* sound = nullptr;
        unsigned shift = 0u;
        std::uint32_t fieldMask = 0u;
    };

    struct SoundBiasSlot {
        audio::SoundUnit* sound = nullptr;
    };

    // Reads the GBA slot windows (0x08000000-0x0AFFFFFF) with no cartridge
    // inserted. Returns false when the address is outside those windows or
    // when a halfword/word access is misaligned.
    bool readGbaSlot(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t width,
                     std::uint32_t& value) const noexcept;
    bool isGbaSlotAddress(std::uint32_t address) const noexcept {
        return (address >= kGbaSlotRomBase && address < kGbaSlotRamEnd);
    }

    void addInterruptRegisters(InterruptController& controller, cpu::CpuModel cpu);
    void addGameCardRegisters(cart::GameCardController& gameCard);
    void addSpiAndBootRegisters(SpiController& spi, BootController& boot);
    void addArm7HaltRegister(Arm7Halt& halt);
    void addRtcRegisters(Rtc& rtc);
    void addMathRegisters(Arm9Math& math);
    void addTimerRegisters(TimerBank& bank, cpu::CpuModel cpu);
    void addDmaRegisters(DmaController& controller, cpu::CpuModel cpu);
    void addIpcRegisters(Ipc& ipc);
    void addDisplayRegisters(video::DisplayController& display);
    void addVramControlRegisters(video::VideoMemory& videoMemory);
    void addSoundRegisters(audio::SoundUnit& sound);

    // MMIO handlers. Register handlers never fail.
    static void readExmemCnt(const void* context, std::uint32_t& value);
    static void writeExmemCnt(void* context, std::uint32_t value);
    static void readAuxSpiCnt(const void* context, std::uint32_t& value);
    static void writeAuxSpiCnt(void* context, std::uint32_t value);
    static void readAuxSpiCntByte(const void* context, std::uint32_t& value);
    static void writeAuxSpiCntByte(void* context, std::uint32_t value);
    static void readAuxSpiData(const void* context, std::uint32_t& value);
    static void writeAuxSpiData(void* context, std::uint32_t value);
    static void readRomCtrl(const void* context, std::uint32_t& value);
    static void writeRomCtrl(void* context, std::uint32_t value);
    static void readCardCommand(const void* context, std::uint32_t& value);
    static void writeCardCommand(void* context, std::uint32_t value);
    static void readSeedLow(const void* context, std::uint32_t& value);
    static void writeSeedLow(void* context, std::uint32_t value);
    static void readSeedHigh(const void* context, std::uint32_t& value);
    static void writeSeedHigh(void* context, std::uint32_t value);
    static void readCardData(const void* context, std::uint32_t& value);
    static void writeCardData(void* context, std::uint32_t value);

    static void readSpiCnt(const void* context, std::uint32_t& value);
    static void writeSpiCnt(void* context, std::uint32_t value);
    static void readSpiData(const void* context, std::uint32_t& value);
    static void writeSpiData(void* context, std::uint32_t value);
    static void readPostflg(const void* context, std::uint32_t& value);
    static void writePostflg(void* context, std::uint32_t value);
    static void readBiosProt(const void* context, std::uint32_t& value);
    static void writeBiosProt(void* context, std::uint32_t value);
    static void readArm7Halt(const void* context, std::uint32_t& value);
    static void writeArm7Halt(void* context, std::uint32_t value);

    static void readIme(const void* context, std::uint32_t& value);
    static void writeIme(void* context, std::uint32_t value);
    static void readIe(const void* context, std::uint32_t& value);
    static void writeIe(void* context, std::uint32_t value);
    static void readIf(const void* context, std::uint32_t& value);
    static void writeIf(void* context, std::uint32_t value);

    static void readTimerReload(const void* context, std::uint32_t& value);
    static void writeTimerReload(void* context, std::uint32_t value);
    static void readTimerControl(const void* context, std::uint32_t& value);
    static void writeTimerControl(void* context, std::uint32_t value);
    static void readTimerWord(const void* context, std::uint32_t& value);
    static void writeTimerWord(void* context, std::uint32_t value);

    static void readKeyInput(const void* context, std::uint32_t& value);
    static void readExtKeyIn(const void* context, std::uint32_t& value);
    static void ignoreWrite(void* context, std::uint32_t value);
    static void readKeyCnt(const void* context, std::uint32_t& value);
    static void writeKeyCnt(void* context, std::uint32_t value);
    static void readRcnt(const void* context, std::uint32_t& value);
    static void writeRcnt(void* context, std::uint32_t value);
    static void readRcntByte(const void* context, std::uint32_t& value);
    static void writeRcntByte(void* context, std::uint32_t value);
    static void readRtc(const void* context, std::uint32_t& value);
    static void writeRtc(void* context, std::uint32_t value);
    static void readRtcByte(const void* context, std::uint32_t& value);
    static void writeRtcByte(void* context, std::uint32_t value);
    static void readMath(const void* context, std::uint32_t& value);
    static void writeMath(void* context, std::uint32_t value);

    static void readDmaSad(const void* context, std::uint32_t& value);
    static void writeDmaSad(void* context, std::uint32_t value);
    static void readDmaDad(const void* context, std::uint32_t& value);
    static void writeDmaDad(void* context, std::uint32_t value);
    static void readDmaCount(const void* context, std::uint32_t& value);
    static void writeDmaCount(void* context, std::uint32_t value);
    static void readDmaControl(const void* context, std::uint32_t& value);
    static void writeDmaControl(void* context, std::uint32_t value);
    static void readDmaCnt(const void* context, std::uint32_t& value);
    static void writeDmaCnt(void* context, std::uint32_t value);
    static void readDmaFill(const void* context, std::uint32_t& value);
    static void writeDmaFill(void* context, std::uint32_t value);

    static void readIpcSync(const void* context, std::uint32_t& value);
    static void writeIpcSync(void* context, std::uint32_t value);
    static void readIpcFifoControl(const void* context, std::uint32_t& value);
    static void writeIpcFifoControl(void* context, std::uint32_t value);
    static void writeIpcFifoSend(void* context, std::uint32_t value);
    static void readIpcFifoRecv(const void* context, std::uint32_t& value);

    static void readDispCnt(const void* context, std::uint32_t& value);
    static void writeDispCnt(void* context, std::uint32_t value);
    static void readDispCntHalf(const void* context, std::uint32_t& value);
    static void writeDispCntHalf(void* context, std::uint32_t value);
    static void readBgCnt(const void* context, std::uint32_t& value);
    static void writeBgCnt(void* context, std::uint32_t value);
    static void readBgHofs(const void* context, std::uint32_t& value);
    static void writeBgHofs(void* context, std::uint32_t value);
    static void readBgVofs(const void* context, std::uint32_t& value);
    static void writeBgVofs(void* context, std::uint32_t value);
    static void readBgParam(const void* context, std::uint32_t& value);
    static void writeBgParam(void* context, std::uint32_t value);
    static void readBgRefWord(const void* context, std::uint32_t& value);
    static void writeBgRefWord(void* context, std::uint32_t value);
    static void readBgRefHalf(const void* context, std::uint32_t& value);
    static void writeBgRefHalf(void* context, std::uint32_t value);
    static void readWinH(const void* context, std::uint32_t& value);
    static void writeWinH(void* context, std::uint32_t value);
    static void readWinV(const void* context, std::uint32_t& value);
    static void writeWinV(void* context, std::uint32_t value);
    static void readWinIn(const void* context, std::uint32_t& value);
    static void writeWinIn(void* context, std::uint32_t value);
    static void readWinOut(const void* context, std::uint32_t& value);
    static void writeWinOut(void* context, std::uint32_t value);
    static void readBgCntPair(const void* context, std::uint32_t& value);
    static void writeBgCntPair(void* context, std::uint32_t value);
    static void readBgOffsetPair(const void* context, std::uint32_t& value);
    static void writeBgOffsetPair(void* context, std::uint32_t value);
    static void readBgParamPair(const void* context, std::uint32_t& value);
    static void writeBgParamPair(void* context, std::uint32_t value);
    static void readWinHPair(const void* context, std::uint32_t& value);
    static void writeWinHPair(void* context, std::uint32_t value);
    static void readWinVPair(const void* context, std::uint32_t& value);
    static void writeWinVPair(void* context, std::uint32_t value);
    static void readWinInOutPair(const void* context, std::uint32_t& value);
    static void writeWinInOutPair(void* context, std::uint32_t value);
    static void readBldCntAlphaPair(const void* context, std::uint32_t& value);
    static void writeBldCntAlphaPair(void* context, std::uint32_t value);
    static void readMosaic(const void* context, std::uint32_t& value);
    static void writeMosaic(void* context, std::uint32_t value);
    static void readBldCnt(const void* context, std::uint32_t& value);
    static void writeBldCnt(void* context, std::uint32_t value);
    static void readBldAlpha(const void* context, std::uint32_t& value);
    static void writeBldAlpha(void* context, std::uint32_t value);
    static void readBldY(const void* context, std::uint32_t& value);
    static void writeBldY(void* context, std::uint32_t value);
    static void readMasterBright(const void* context, std::uint32_t& value);
    static void writeMasterBright(void* context, std::uint32_t value);
    static void readDispStat(const void* context, std::uint32_t& value);
    static void writeDispStat(void* context, std::uint32_t value);
    static void readVCount(const void* context, std::uint32_t& value);
    static void writeVCount(void* context, std::uint32_t value);
    static void readPowerCnt1(const void* context, std::uint32_t& value);
    static void writePowerCnt1(void* context, std::uint32_t value);
    static void readPowerCnt2(const void* context, std::uint32_t& value);
    static void writePowerCnt2(void* context, std::uint32_t value);
    static void readDisp3dCnt(const void* context, std::uint32_t& value);
    static void writeDisp3dCnt(void* context, std::uint32_t value);
    static void readGxStat(const void* context, std::uint32_t& value);
    static void writeGxStat(void* context, std::uint32_t value);
    static void readVramCnt(const void* context, std::uint32_t& value);
    static void writeVramCnt(void* context, std::uint32_t value);
    static void readVramStat(const void* context, std::uint32_t& value);
    static void readVramWide(const void* context, std::uint32_t& value);
    static void writeVramWide(void* context, std::uint32_t value);

    static void readSoundChannelCnt(const void* context, std::uint32_t& value);
    static void writeSoundChannelCnt(void* context, std::uint32_t value);
    static void writeSoundChannelSad(void* context, std::uint32_t value);
    static void writeSoundChannelTimer(void* context, std::uint32_t value);
    static void writeSoundChannelLoop(void* context, std::uint32_t value);
    static void writeSoundChannelLength(void* context, std::uint32_t value);
    static void readSoundCntField(const void* context, std::uint32_t& value);
    static void writeSoundCntField(void* context, std::uint32_t value);
    static void readSoundBias(const void* context, std::uint32_t& value);
    static void writeSoundBias(void* context, std::uint32_t value);

    memory::MemoryBus& memory_;
    video::VideoMemory& videoMemory_;
    MmioBus mmio_;
    GameCardSlot gameCardSlots_[2]{};
    GameCardSlotByte gameCardSlotBytes_[2][2]{};
    GameCardCommandSlot gameCardCommandSlots_[2][8]{};
    GameCardSeedSlot gameCardSeedSlots_[2][2]{};
    BootSlot postflgSlots_[2]{};
    TimerSlot timerSlots_[2][TimerBank::kTimerCount]{};
    KeyCntSlot keyCntSlots_[2]{};
    RcntByteSlot rcntByteSlots_[2]{};
    RtcByteSlot rtcByteSlots_[2]{};
    MathSlot mathSlots_[128]{};
    std::size_t mathSlotCount_ = 0u;
    DmaSlot dmaSlots_[2][DmaController::kChannelCount]{};
    IpcSlot ipcSlots_[2]{};
    DisplayEngineSlot dispCntSlots_[2]{};
    DisplayEngineSlot dispCntHalfSlots_[2][2]{};
    DisplayBgSlot bgCntSlots_[2][4]{};
    DisplayBgSlot bgHofsSlots_[2][4]{};
    DisplayBgSlot bgVofsSlots_[2][4]{};
    DisplayAffineSlot bgParamSlots_[2][2][4]{};
    DisplayRefSlot bgRefSlots_[2][2][2][2]{};  // [engine][affine][isY][half]
    DisplayRefSlot bgRefWordSlots_[2][2][2]{};  // [engine][affine][isY]
    DisplayWindowSlot winHSlots_[2][2]{};
    DisplayWindowSlot winVSlots_[2][2]{};
    DisplayRegSlot winInSlots_[2]{};
    DisplayRegSlot winOutSlots_[2]{};
    DisplayRegSlot mosaicSlots_[2]{};
    DisplayRegSlot bldCntSlots_[2]{};
    DisplayRegSlot bldAlphaSlots_[2]{};
    DisplayRegSlot bldYSlots_[2]{};
    DisplayRegSlot masterBrightSlots_[2]{};
    DisplayStatSlot dispStatSlots_[2]{};
    VramControlSlot vramCntSlots_[video::VideoMemory::kBankCount]{};
    VramWideSlot vramWideSlots_[8]{};
    SoundChannelSlot soundChannelSlots_[audio::SoundUnit::kChannelCount]{};
    SoundChannelCntSlot soundChannelCntSlots_[audio::SoundUnit::kChannelCount][7]{};
    SoundGlobalSlot soundCntFieldSlots_[4]{};
    SoundBiasSlot soundBiasSlot_{};
};

}  // namespace duet::system
