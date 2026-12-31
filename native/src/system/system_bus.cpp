#include "duet/system/system_bus.h"

namespace duet::system {

namespace {

constexpr std::uint32_t kSoundRegisterWindowBase = 0x04000400u;
constexpr std::uint32_t kSoundRegisterWindowLast = 0x04000507u;

bool isIgnoredArm9SoundAccess(cpu::CpuModel cpu, std::uint32_t address,
                              std::uint32_t width) noexcept {
    if (cpu != cpu::CpuModel::Arm946eS) {
        return false;
    }
    if (address < kSoundRegisterWindowBase ||
        address > kSoundRegisterWindowLast) {
        return false;
    }
    if ((address & (width - 1u)) != 0u) {
        return false;
    }
    return width <= kSoundRegisterWindowLast - address + 1u;
}

}  // namespace

SystemBus::SystemBus(memory::MemoryBus& memory,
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
                     Arm7Halt& arm7Halt)
    : memory_(memory), videoMemory_(videoMemory) {
    addInterruptRegisters(arm9Interrupts, cpu::CpuModel::Arm946eS);
    addInterruptRegisters(arm7Interrupts, cpu::CpuModel::Arm7Tdmi);
    addTimerRegisters(arm9Timers, cpu::CpuModel::Arm946eS);
    addTimerRegisters(arm7Timers, cpu::CpuModel::Arm7Tdmi);
    addDmaRegisters(arm9Dma, cpu::CpuModel::Arm946eS);
    addDmaRegisters(arm7Dma, cpu::CpuModel::Arm7Tdmi);
    addIpcRegisters(ipc);
    addDisplayRegisters(display);
    addVramControlRegisters(videoMemory);
    addSoundRegisters(sound);
    addGameCardRegisters(gameCard);
    addSpiAndBootRegisters(spi, boot);
    addArm7HaltRegister(arm7Halt);
    addRtcRegisters(rtc);
    addMathRegisters(arm9Math);

    MmioRegister keyInput;
    keyInput.address = Keypad::kKeyInputAddress;
    keyInput.width = MmioWidth::Halfword;
    keyInput.cpus = kCpuBoth;
    keyInput.readable = true;
    keyInput.writable = true;  // Writes are accepted and ignored (read-only register).
    keyInput.read = &readKeyInput;
    keyInput.write = &ignoreWrite;
    keyInput.context = &keypad;
    mmio_.add(keyInput);

    MmioRegister extKeyIn;
    extKeyIn.address = Touchscreen::kExtKeyInAddress;
    extKeyIn.width = MmioWidth::Halfword;
    extKeyIn.cpus = kCpuArm7;
    extKeyIn.readable = true;
    extKeyIn.writable = true;  // Writes are accepted and ignored (read-only register).
    extKeyIn.read = &readExtKeyIn;
    extKeyIn.write = &ignoreWrite;
    extKeyIn.context = &touchscreen;
    mmio_.add(extKeyIn);

    const cpu::CpuModel models[2] = {cpu::CpuModel::Arm946eS, cpu::CpuModel::Arm7Tdmi};
    for (std::size_t slot = 0u; slot < 2u; ++slot) {
        keyCntSlots_[slot].keypad = &keypad;
        keyCntSlots_[slot].cpu = models[slot];

        MmioRegister keyCnt;
        keyCnt.address = Keypad::kKeyCntAddress;
        keyCnt.width = MmioWidth::Halfword;
        keyCnt.cpus = cpuBit(models[slot]);
        keyCnt.readable = true;
        keyCnt.writable = true;
        keyCnt.read = &readKeyCnt;
        keyCnt.write = &writeKeyCnt;
        keyCnt.context = &keyCntSlots_[slot];
        mmio_.add(keyCnt);
    }

    // RCNT (0x04000134) is ARM7-only and is a plain 16-bit latch on DS. It
    // accepts byte and halfword accesses; Pokemon HeartGold's early ARM7 code
    // reads and rewrites it during keypad/serial setup, and a missing entry
    // turned that LDRH into a data abort.
    MmioRegister rcnt;
    rcnt.address = Keypad::kRcntAddress;
    rcnt.width = MmioWidth::Halfword;
    rcnt.cpus = kCpuArm7;
    rcnt.readable = true;
    rcnt.writable = true;
    rcnt.read = &readRcnt;
    rcnt.write = &writeRcnt;
    rcnt.context = &keypad;
    mmio_.add(rcnt);
    for (unsigned shift = 0u; shift < 2u; ++shift) {
        rcntByteSlots_[shift].keypad = &keypad;
        rcntByteSlots_[shift].shift = shift * 8u;
        MmioRegister rcntByte;
        rcntByte.address = Keypad::kRcntAddress + shift;
        rcntByte.width = MmioWidth::Byte;
        rcntByte.cpus = kCpuArm7;
        rcntByte.readable = true;
        rcntByte.writable = true;
        rcntByte.read = &readRcntByte;
        rcntByte.write = &writeRcntByte;
        rcntByte.context = &rcntByteSlots_[shift];
        mmio_.add(rcntByte);
    }
}

void SystemBus::addInterruptRegisters(InterruptController& controller, cpu::CpuModel cpu) {
    // IME is documented as 16-bit on the ARM9 I/O map and 32-bit on the ARM7
    // map; software uses both. Accept both widths on both CPUs; only bit 0 is
    // implemented and the upper bits read zero.
    for (const MmioWidth width : {MmioWidth::Halfword, MmioWidth::Word}) {
        MmioRegister ime;
        ime.address = InterruptController::kImeAddress;
        ime.width = width;
        ime.cpus = cpuBit(cpu);
        ime.readable = true;
        ime.writable = true;
        ime.read = &readIme;
        ime.write = &writeIme;
        ime.context = &controller;
        mmio_.add(ime);
    }

    MmioRegister ie;
    ie.address = InterruptController::kIeAddress;
    ie.width = MmioWidth::Word;
    ie.cpus = cpuBit(cpu);
    ie.readable = true;
    ie.writable = true;
    ie.read = &readIe;
    ie.write = &writeIe;
    ie.context = &controller;
    mmio_.add(ie);

    MmioRegister pending;
    pending.address = InterruptController::kIfAddress;
    pending.width = MmioWidth::Word;
    pending.cpus = cpuBit(cpu);
    pending.readable = true;
    pending.writable = true;
    pending.read = &readIf;
    pending.write = &writeIf;
    pending.context = &controller;
    mmio_.add(pending);
}

void SystemBus::addGameCardRegisters(cart::GameCardController& gameCard) {
    const cpu::CpuModel models[2] = {cpu::CpuModel::Arm946eS, cpu::CpuModel::Arm7Tdmi};
    auto add = [this](std::uint32_t address, MmioWidth width, std::uint8_t cpus,
                      bool readable, bool writable, MmioReadHandler read,
                      MmioWriteHandler write, void* context) {
        MmioRegister reg;
        reg.address = address;
        reg.width = width;
        reg.cpus = cpus;
        reg.readable = readable;
        reg.writable = writable;
        reg.read = read;
        reg.write = write;
        reg.context = context;
        mmio_.add(reg);
    };

    for (std::size_t slotIndex = 0u; slotIndex < 2u; ++slotIndex) {
        GameCardSlot& slot = gameCardSlots_[slotIndex];
        slot.controller = &gameCard;
        slot.slot = static_cast<unsigned>(slotIndex);
        const std::uint8_t owner = cpuBit(models[slotIndex]);

        add(cart::GameCardController::kAuxSpiCntAddress, MmioWidth::Halfword,
            owner, true, true, &readAuxSpiCnt, &writeAuxSpiCnt, &slot);
        // AUXSPICNT also accepts byte lanes at +0 and +1 (HeartGold writes
        // the high byte with STRB during card setup). Each byte write merges
        // into the 16-bit register so the stored mask and SPI-mode side
        // effects still apply to the combined value.
        for (unsigned byte = 0u; byte < 2u; ++byte) {
            GameCardSlotByte& byteSlot = gameCardSlotBytes_[slotIndex][byte];
            byteSlot.controller = &gameCard;
            byteSlot.slot = static_cast<unsigned>(slotIndex);
            byteSlot.byte = byte;
            add(cart::GameCardController::kAuxSpiCntAddress + byte,
                MmioWidth::Byte, owner, true, true, &readAuxSpiCntByte,
                &writeAuxSpiCntByte, &byteSlot);
        }
        add(cart::GameCardController::kAuxSpiDataAddress, MmioWidth::Byte,
            owner, true, true, &readAuxSpiData, &writeAuxSpiData, &slot);
        // AUXSPIDATA is an 8-bit register, but code may issue a 16-bit STRH
        // to 0x040001A2 (the upper byte belongs to the unused 0x040001A3).
        // Accept the halfword access so the low-byte transfer occurs and the
        // write does not turn into an ARM7 data abort (seen in HeartGold's
        // ARM7 code under FreeBIOS).
        add(cart::GameCardController::kAuxSpiDataAddress, MmioWidth::Halfword,
            owner, true, true, &readAuxSpiData, &writeAuxSpiData, &slot);
        add(cart::GameCardController::kRomCtrlAddress, MmioWidth::Word,
            owner, true, true, &readRomCtrl, &writeRomCtrl, &slot);

        for (unsigned index = 0u; index < 8u; ++index) {
            GameCardCommandSlot& commandSlot = gameCardCommandSlots_[slotIndex][index];
            commandSlot.controller = &gameCard;
            commandSlot.slot = static_cast<unsigned>(slotIndex);
            commandSlot.index = index;
            add(cart::GameCardController::kCommandAddress + index, MmioWidth::Byte,
                owner, true, true, &readCardCommand, &writeCardCommand, &commandSlot);
        }

        for (unsigned seedIndex = 0u; seedIndex < 2u; ++seedIndex) {
            GameCardSeedSlot& seedSlot = gameCardSeedSlots_[slotIndex][seedIndex];
            seedSlot.controller = &gameCard;
            seedSlot.slot = static_cast<unsigned>(slotIndex);
            seedSlot.seedIndex = seedIndex;
            add(cart::GameCardController::kSeed0LowAddress + seedIndex * 4u,
                MmioWidth::Word, owner, true, true, &readSeedLow, &writeSeedLow, &seedSlot);
            add(cart::GameCardController::kSeed0HighAddress + seedIndex * 2u,
                MmioWidth::Halfword, owner, true, true, &readSeedHigh, &writeSeedHigh,
                &seedSlot);
        }

        add(cart::GameCardController::kDataAddress, MmioWidth::Word,
            owner, true, true, &readCardData, &writeCardData, &slot);
        add(cart::GameCardController::kExmemCntAddress, MmioWidth::Halfword,
            owner, true, true, &readExmemCnt, &writeExmemCnt, &slot);
    }
}

void SystemBus::addSpiAndBootRegisters(SpiController& spi, BootController& boot) {
    auto add = [this](std::uint32_t address, MmioWidth width, std::uint8_t cpus,
                      bool readable, bool writable, MmioReadHandler read,
                      MmioWriteHandler write, void* context) {
        MmioRegister reg;
        reg.address = address;
        reg.width = width;
        reg.cpus = cpus;
        reg.readable = readable;
        reg.writable = writable;
        reg.read = read;
        reg.write = write;
        reg.context = context;
        mmio_.add(reg);
    };

    add(SpiController::kSpiCntAddress, MmioWidth::Halfword, kCpuArm7,
        true, true, &readSpiCnt, &writeSpiCnt, &spi);
    add(SpiController::kSpiDataAddress, MmioWidth::Byte, kCpuArm7,
        true, true, &readSpiData, &writeSpiData, &spi);
    // ARM7 code (including Pokemon HeartGold's SPI flash driver) stores
    // SPIDATA with a 16-bit STRH at 0x040001C2. The low byte is the transfer
    // byte; the upper byte belongs to the unused address 0x040001C3 and is
    // ignored. Reads return the received byte zero-extended.
    add(SpiController::kSpiDataAddress, MmioWidth::Halfword, kCpuArm7,
        true, true, &readSpiData, &writeSpiData, &spi);

    const cpu::CpuModel models[2] = {cpu::CpuModel::Arm946eS, cpu::CpuModel::Arm7Tdmi};
    for (std::size_t slotIndex = 0u; slotIndex < 2u; ++slotIndex) {
        BootSlot& slot = postflgSlots_[slotIndex];
        slot.boot = &boot;
        slot.memory = &memory_;
        slot.cpu = models[slotIndex];
        add(BootController::kPostflgAddress, MmioWidth::Byte,
            cpuBit(models[slotIndex]), true, true, &readPostflg, &writePostflg,
            &slot);
        // POSTFLG at 0x04000300 is an undocumented 32-bit register. Both CPUs
        // accept halfword/word accesses here: Pokemon HeartGold reads it with
        // LDRH from ARM9 early on and from ARM7 just after handoff, and a
        // missing width would turn that into a data abort. ARM9 exposes bits
        // 0-1; the ARM7 view has only bit 0 in the low byte, so wider ARM7
        // reads return that bit zero-extended and ignore the upper bits.
        add(BootController::kPostflgAddress, MmioWidth::Halfword,
            cpuBit(models[slotIndex]), true, true, &readPostflg, &writePostflg,
            &slot);
        add(BootController::kPostflgAddress, MmioWidth::Word,
            cpuBit(models[slotIndex]), true, true, &readPostflg, &writePostflg,
            &slot);
    }

    add(BootController::kBiosProtAddress, MmioWidth::Word, kCpuArm7,
        true, true, &readBiosProt, &writeBiosProt, &memory_);
}

void SystemBus::addArm7HaltRegister(Arm7Halt& halt) {
    // ARM7-only HALT command byte at 0x04000301. Reading returns 0; only the
    // 0x80 command latches halt. Byte accesses at 0x04000300 remain POSTFLG.
    MmioRegister reg;
    reg.address = Arm7Halt::kAddress;
    reg.width = MmioWidth::Byte;
    reg.cpus = kCpuArm7;
    reg.readable = true;
    reg.writable = true;
    reg.read = &readArm7Halt;
    reg.write = &writeArm7Halt;
    reg.context = &halt;
    mmio_.add(reg);
}

void SystemBus::readArm7Halt(const void* /*context*/, std::uint32_t& value) {
    value = 0u;
}

void SystemBus::writeArm7Halt(void* context, std::uint32_t value) {
    static_cast<Arm7Halt*>(context)->write(static_cast<std::uint8_t>(value));
}

void SystemBus::addRtcRegisters(Rtc& rtc) {
    // RTC (0x04000138) is an ARM7-only 16-bit port. The game writes it with
    // STRH and byte lanes; byte writes merge into the 16-bit latch before the
    // RTC applies edge side effects. 32-bit accesses are rejected.
    MmioRegister reg;
    reg.address = Rtc::kRtcAddress;
    reg.width = MmioWidth::Halfword;
    reg.cpus = kCpuArm7;
    reg.readable = true;
    reg.writable = true;
    reg.read = &readRtc;
    reg.write = &writeRtc;
    reg.context = &rtc;
    mmio_.add(reg);
    for (unsigned offset = 0u; offset < 2u; ++offset) {
        rtcByteSlots_[offset].rtc = &rtc;
        rtcByteSlots_[offset].offset = offset;
        MmioRegister byteReg;
        byteReg.address = Rtc::kRtcAddress + offset;
        byteReg.width = MmioWidth::Byte;
        byteReg.cpus = kCpuArm7;
        byteReg.readable = true;
        byteReg.writable = true;
        byteReg.read = &readRtcByte;
        byteReg.write = &writeRtcByte;
        byteReg.context = &rtcByteSlots_[offset];
        mmio_.add(byteReg);
    }
}

void SystemBus::readRtc(const void* context, std::uint32_t& value) {
    value = static_cast<const Rtc*>(context)->readPort();
}

void SystemBus::writeRtc(void* context, std::uint32_t value) {
    static_cast<Rtc*>(context)->writePort(static_cast<std::uint16_t>(value));
}

void SystemBus::readRtcByte(const void* context, std::uint32_t& value) {
    const RtcByteSlot* slot = static_cast<const RtcByteSlot*>(context);
    value = slot->rtc->readByte(slot->offset);
}

void SystemBus::writeRtcByte(void* context, std::uint32_t value) {
    RtcByteSlot* slot = static_cast<RtcByteSlot*>(context);
    slot->rtc->writeByte(slot->offset, static_cast<std::uint8_t>(value));
}

void SystemBus::readSpiCnt(const void* context, std::uint32_t& value) {
    value = static_cast<const SpiController*>(context)->readSpiCnt();
}

void SystemBus::writeSpiCnt(void* context, std::uint32_t value) {
    static_cast<SpiController*>(context)->writeSpiCnt(
        static_cast<std::uint16_t>(value));
}

void SystemBus::readSpiData(const void* context, std::uint32_t& value) {
    value = static_cast<const SpiController*>(context)->readSpiData();
}

void SystemBus::writeSpiData(void* context, std::uint32_t value) {
    static_cast<SpiController*>(context)->writeSpiData(
        static_cast<std::uint8_t>(value));
}

void SystemBus::readPostflg(const void* context, std::uint32_t& value) {
    const BootSlot* slot = static_cast<const BootSlot*>(context);
    value = slot->boot->readPostflg(slot->cpu);
}

void SystemBus::writePostflg(void* context, std::uint32_t value) {
    const BootSlot* slot = static_cast<const BootSlot*>(context);
    slot->boot->writePostflg(slot->cpu, static_cast<std::uint8_t>(value),
                             slot->memory->executionPc(slot->cpu));
}

void SystemBus::readBiosProt(const void* context, std::uint32_t& value) {
    value = static_cast<const memory::MemoryBus*>(context)->arm7BiosProt();
}

void SystemBus::writeBiosProt(void* context, std::uint32_t value) {
    static_cast<memory::MemoryBus*>(context)->writeArm7BiosProt(value);
}

void SystemBus::readExmemCnt(const void* context, std::uint32_t& value) {
    const GameCardSlot* slot = static_cast<const GameCardSlot*>(context);
    value = slot->controller->readExmemCnt(slot->slot);
}

void SystemBus::writeExmemCnt(void* context, std::uint32_t value) {
    GameCardSlot* slot = static_cast<GameCardSlot*>(context);
    slot->controller->writeExmemCnt(slot->slot, static_cast<std::uint16_t>(value));
}

void SystemBus::readAuxSpiCnt(const void* context, std::uint32_t& value) {
    const GameCardSlot* slot = static_cast<const GameCardSlot*>(context);
    value = slot->controller->readAuxSpiCnt(slot->slot);
}

void SystemBus::writeAuxSpiCnt(void* context, std::uint32_t value) {
    GameCardSlot* slot = static_cast<GameCardSlot*>(context);
    slot->controller->writeAuxSpiCnt(slot->slot, static_cast<std::uint16_t>(value));
}

void SystemBus::readAuxSpiCntByte(const void* context, std::uint32_t& value) {
    const GameCardSlotByte* slot =
        static_cast<const GameCardSlotByte*>(context);
    const std::uint16_t current = slot->controller->readAuxSpiCnt(slot->slot);
    value = (current >> (slot->byte * 8u)) & 0xFFu;
}

void SystemBus::writeAuxSpiCntByte(void* context, std::uint32_t value) {
    GameCardSlotByte* slot = static_cast<GameCardSlotByte*>(context);
    const std::uint16_t current = slot->controller->readAuxSpiCnt(slot->slot);
    std::uint16_t merged = current;
    if (slot->byte == 0u) {
        merged = static_cast<std::uint16_t>((current & 0xFF00u) |
                                            (value & 0x00FFu));
    } else {
        merged = static_cast<std::uint16_t>((current & 0x00FFu) |
                                            ((value & 0x00FFu) << 8u));
    }
    slot->controller->writeAuxSpiCnt(slot->slot, merged);
}

void SystemBus::readAuxSpiData(const void* context, std::uint32_t& value) {
    const GameCardSlot* slot = static_cast<const GameCardSlot*>(context);
    value = slot->controller->readAuxSpiData(slot->slot);
}

void SystemBus::writeAuxSpiData(void* context, std::uint32_t value) {
    GameCardSlot* slot = static_cast<GameCardSlot*>(context);
    slot->controller->writeAuxSpiData(slot->slot, static_cast<std::uint8_t>(value));
}

void SystemBus::readRomCtrl(const void* context, std::uint32_t& value) {
    const GameCardSlot* slot = static_cast<const GameCardSlot*>(context);
    value = slot->controller->readRomCtrl(slot->slot);
}

void SystemBus::writeRomCtrl(void* context, std::uint32_t value) {
    GameCardSlot* slot = static_cast<GameCardSlot*>(context);
    slot->controller->writeRomCtrl(slot->slot, value);
}

void SystemBus::readCardCommand(const void* context, std::uint32_t& value) {
    const GameCardCommandSlot* slot =
        static_cast<const GameCardCommandSlot*>(context);
    value = slot->controller->readCommand(slot->slot, slot->index);
}

void SystemBus::writeCardCommand(void* context, std::uint32_t value) {
    GameCardCommandSlot* slot = static_cast<GameCardCommandSlot*>(context);
    slot->controller->writeCommand(slot->slot, slot->index,
                                   static_cast<std::uint8_t>(value));
}

void SystemBus::readSeedLow(const void* context, std::uint32_t& value) {
    const GameCardSeedSlot* slot = static_cast<const GameCardSeedSlot*>(context);
    value = slot->controller->readSeedLow(slot->slot, slot->seedIndex);
}

void SystemBus::writeSeedLow(void* context, std::uint32_t value) {
    GameCardSeedSlot* slot = static_cast<GameCardSeedSlot*>(context);
    slot->controller->writeSeedLow(slot->slot, slot->seedIndex, value);
}

void SystemBus::readSeedHigh(const void* context, std::uint32_t& value) {
    const GameCardSeedSlot* slot = static_cast<const GameCardSeedSlot*>(context);
    value = slot->controller->readSeedHigh(slot->slot, slot->seedIndex);
}

void SystemBus::writeSeedHigh(void* context, std::uint32_t value) {
    GameCardSeedSlot* slot = static_cast<GameCardSeedSlot*>(context);
    slot->controller->writeSeedHigh(slot->slot, slot->seedIndex,
                                    static_cast<std::uint16_t>(value));
}

void SystemBus::readCardData(const void* context, std::uint32_t& value) {
    const GameCardSlot* slot = static_cast<const GameCardSlot*>(context);
    value = slot->controller->readData(slot->slot);
}

void SystemBus::writeCardData(void* context, std::uint32_t value) {
    GameCardSlot* slot = static_cast<GameCardSlot*>(context);
    slot->controller->writeData(slot->slot, value);
}

void SystemBus::addMathRegisters(Arm9Math& math) {
    for (std::uint32_t offset = 0u; offset < Arm9Math::kSize; ++offset) {
        for (const MmioWidth width : {MmioWidth::Byte, MmioWidth::Halfword,
                                      MmioWidth::Word}) {
            const unsigned bytes = static_cast<unsigned>(width);
            if (!Arm9Math::validAccess(offset, bytes, false)) {
                continue;
            }
            const bool writable = Arm9Math::validAccess(offset, bytes, true);
            MathSlot& slot = mathSlots_[mathSlotCount_++];
            slot.math = &math;
            slot.offset = static_cast<std::uint8_t>(offset);
            slot.width = static_cast<std::uint8_t>(bytes);

            MmioRegister reg;
            reg.address = Arm9Math::kBaseAddress + offset;
            reg.width = width;
            reg.cpus = kCpuArm9;
            reg.readable = true;
            reg.writable = writable;
            reg.read = &readMath;
            reg.write = writable ? &writeMath : nullptr;
            reg.context = &slot;
            mmio_.add(reg);
        }
    }
}

void SystemBus::readMath(const void* context, std::uint32_t& value) {
    const MathSlot* slot = static_cast<const MathSlot*>(context);
    slot->math->read(slot->offset, slot->width, value);
}

void SystemBus::writeMath(void* context, std::uint32_t value) {
    const MathSlot* slot = static_cast<const MathSlot*>(context);
    slot->math->write(slot->offset, slot->width, value);
}

void SystemBus::addTimerRegisters(TimerBank& bank, cpu::CpuModel cpu) {
    const std::size_t cpuSlot = cpuIndex(cpu);
    for (unsigned index = 0u; index < TimerBank::kTimerCount; ++index) {
        TimerSlot& slot = timerSlots_[cpuSlot][index];
        slot.bank = &bank;
        slot.index = index;

        const std::uint32_t base = TimerBank::kBaseAddress + index * 4u;

        MmioRegister reload;
        reload.address = base;
        reload.width = MmioWidth::Halfword;
        reload.cpus = cpuBit(cpu);
        reload.readable = true;
        reload.writable = true;
        reload.read = &readTimerReload;
        reload.write = &writeTimerReload;
        reload.context = &slot;
        mmio_.add(reload);

        MmioRegister control;
        control.address = base + 2u;
        control.width = MmioWidth::Halfword;
        control.cpus = cpuBit(cpu);
        control.readable = true;
        control.writable = true;
        control.read = &readTimerControl;
        control.write = &writeTimerControl;
        control.context = &slot;
        mmio_.add(control);

        MmioRegister word;
        word.address = base;
        word.width = MmioWidth::Word;
        word.cpus = cpuBit(cpu);
        word.readable = true;
        word.writable = true;
        word.read = &readTimerWord;
        word.write = &writeTimerWord;
        word.context = &slot;
        mmio_.add(word);
    }
}

void SystemBus::addDmaRegisters(DmaController& controller, cpu::CpuModel cpu) {
    const std::size_t cpuSlot = cpuIndex(cpu);
    const std::uint8_t owner = cpuBit(cpu);
    auto add = [this, owner](std::uint32_t address, MmioWidth width, bool readable,
                             bool writable, MmioReadHandler read,
                             MmioWriteHandler write, void* context) {
        MmioRegister reg;
        reg.address = address;
        reg.width = width;
        reg.cpus = owner;
        reg.readable = readable;
        reg.writable = writable;
        reg.read = read;
        reg.write = write;
        reg.context = context;
        mmio_.add(reg);
    };

    for (unsigned channel = 0u; channel < DmaController::kChannelCount; ++channel) {
        DmaSlot& slot = dmaSlots_[cpuSlot][channel];
        slot.controller = &controller;
        slot.channel = channel;

        const std::uint32_t base =
            DmaController::kBaseAddress + channel * DmaController::kChannelStride;
        add(base, MmioWidth::Word, true, true, &readDmaSad, &writeDmaSad, &slot);
        add(base + 4u, MmioWidth::Word, true, true, &readDmaDad, &writeDmaDad, &slot);
        add(base + 8u, MmioWidth::Halfword, true, true, &readDmaCount, &writeDmaCount, &slot);
        add(base + 10u, MmioWidth::Halfword, true, true, &readDmaControl, &writeDmaControl, &slot);
        add(base + 8u, MmioWidth::Word, true, true, &readDmaCnt, &writeDmaCnt, &slot);

        if (cpu == cpu::CpuModel::Arm946eS) {
            add(DmaController::kFillAddress + channel * 4u, MmioWidth::Word, true, true,
                &readDmaFill, &writeDmaFill, &slot);
        }
    }
}

void SystemBus::addIpcRegisters(Ipc& ipc) {
    const cpu::CpuModel models[2] = {cpu::CpuModel::Arm946eS, cpu::CpuModel::Arm7Tdmi};
    for (std::size_t slotIndex = 0u; slotIndex < 2u; ++slotIndex) {
        IpcSlot& slot = ipcSlots_[slotIndex];
        slot.ipc = &ipc;
        slot.cpu = models[slotIndex];
        const std::uint8_t owner = cpuBit(models[slotIndex]);

        auto add = [this, owner, &slot](std::uint32_t address, MmioWidth width,
                                        bool readable, bool writable,
                                        MmioReadHandler read, MmioWriteHandler write) {
            MmioRegister reg;
            reg.address = address;
            reg.width = width;
            reg.cpus = owner;
            reg.readable = readable;
            reg.writable = writable;
            reg.read = read;
            reg.write = write;
            reg.context = &slot;
            mmio_.add(reg);
        };

        add(Ipc::kSyncAddress, MmioWidth::Halfword, true, true,
            &readIpcSync, &writeIpcSync);
        add(Ipc::kFifoControlAddress, MmioWidth::Halfword, true, true,
            &readIpcFifoControl, &writeIpcFifoControl);
        add(Ipc::kFifoSendAddress, MmioWidth::Word, false, true,
            nullptr, &writeIpcFifoSend);
        add(Ipc::kFifoRecvAddress, MmioWidth::Word, true, false,
            &readIpcFifoRecv, nullptr);
    }
}

void SystemBus::addDisplayRegisters(video::DisplayController& display) {
    auto add = [this](std::uint32_t address, MmioWidth width, std::uint8_t cpus,
                      bool readable, bool writable, MmioReadHandler read,
                      MmioWriteHandler write, void* context) {
        MmioRegister reg;
        reg.address = address;
        reg.width = width;
        reg.cpus = cpus;
        reg.readable = readable;
        reg.writable = writable;
        reg.read = read;
        reg.write = write;
        reg.context = context;
        mmio_.add(reg);
    };

    for (unsigned engine = 0u; engine < 2u; ++engine) {
        dispCntSlots_[engine].display = &display;
        dispCntSlots_[engine].engine = engine;
        add(video::DisplayController::kDispCntAddress[engine], MmioWidth::Word,
            kCpuArm9, true, true, &readDispCnt, &writeDispCnt,
            &dispCntSlots_[engine]);
        for (unsigned half = 0u; half < 2u; ++half) {
            dispCntHalfSlots_[engine][half] = {&display, engine, half};
            add(video::DisplayController::kDispCntAddress[engine] + half * 2u,
                MmioWidth::Halfword, kCpuArm9, true, true, &readDispCntHalf,
                &writeDispCntHalf, &dispCntHalfSlots_[engine][half]);
        }

        for (unsigned bg = 0u; bg < 4u; ++bg) {
            const std::uint32_t cntAddress =
                video::DisplayController::kBgCntBase[engine] + bg * 2u;
            bgCntSlots_[engine][bg] = {&display, engine, bg};
            add(cntAddress, MmioWidth::Halfword, kCpuArm9, true, true,
                &readBgCnt, &writeBgCnt, &bgCntSlots_[engine][bg]);
            // BG0CNT/BG1CNT and BG2CNT/BG3CNT form adjacent 16-bit pairs.
            if (bg == 0u || bg == 2u) {
                add(cntAddress, MmioWidth::Word, kCpuArm9, true, true,
                    &readBgCntPair, &writeBgCntPair, &bgCntSlots_[engine][bg]);
            }

            const std::uint32_t hofsAddress =
                video::DisplayController::kBgOffsetBase[engine] + bg * 4u;
            bgHofsSlots_[engine][bg] = {&display, engine, bg};
            add(hofsAddress, MmioWidth::Halfword, kCpuArm9, true, true,
                &readBgHofs, &writeBgHofs, &bgHofsSlots_[engine][bg]);

            const std::uint32_t vofsAddress = hofsAddress + 2u;
            bgVofsSlots_[engine][bg] = {&display, engine, bg};
            add(vofsAddress, MmioWidth::Halfword, kCpuArm9, true, true,
                &readBgVofs, &writeBgVofs, &bgVofsSlots_[engine][bg]);

            // A word at BGxHOFS covers BGxHOFS (low half) and BGxVOFS (high).
            add(hofsAddress, MmioWidth::Word, kCpuArm9, true, true,
                &readBgOffsetPair, &writeBgOffsetPair, &bgHofsSlots_[engine][bg]);
        }

        const std::uint32_t base = video::DisplayController::kDispCntAddress[engine];
        for (unsigned affine = 0u; affine < 2u; ++affine) {
            for (unsigned param = 0u; param < 4u; ++param) {
                DisplayAffineSlot& slot = bgParamSlots_[engine][affine][param];
                slot = {&display, engine, affine, param};
                const std::uint32_t paramAddress =
                    base + video::DisplayController::kBgPAOffset + affine * 0x10u +
                    param * 2u;
                add(paramAddress, MmioWidth::Halfword, kCpuArm9, true, true,
                    &readBgParam, &writeBgParam, &slot);
                // PA/PB and PC/PD form adjacent 16-bit pairs.
                if (param == 0u || param == 2u) {
                    add(paramAddress, MmioWidth::Word, kCpuArm9, true, true,
                        &readBgParamPair, &writeBgParamPair, &slot);
                }
            }
            for (unsigned isY = 0u; isY < 2u; ++isY) {
                const std::uint32_t refAddress =
                    base + video::DisplayController::kBgPAOffset + 8u +
                    affine * 0x10u + isY * 4u;
                DisplayRefSlot& wordSlot = bgRefWordSlots_[engine][affine][isY];
                wordSlot = {&display, engine, affine, isY != 0u, 0u};
                add(refAddress, MmioWidth::Word, kCpuArm9, true, true,
                    &readBgRefWord, &writeBgRefWord, &wordSlot);
                for (unsigned half = 0u; half < 2u; ++half) {
                    DisplayRefSlot& halfSlot = bgRefSlots_[engine][affine][isY][half];
                    halfSlot = {&display, engine, affine, isY != 0u, half};
                    add(refAddress + half * 2u, MmioWidth::Halfword, kCpuArm9,
                        true, true, &readBgRefHalf, &writeBgRefHalf, &halfSlot);
                }
            }
        }

        for (unsigned window = 0u; window < 2u; ++window) {
            winHSlots_[engine][window] = {&display, engine, window};
            add(base + video::DisplayController::kWinHOffset + window * 2u,
                MmioWidth::Halfword, kCpuArm9, true, true, &readWinH, &writeWinH,
                &winHSlots_[engine][window]);
            winVSlots_[engine][window] = {&display, engine, window};
            add(base + video::DisplayController::kWinVOffset + window * 2u,
                MmioWidth::Halfword, kCpuArm9, true, true, &readWinV, &writeWinV,
                &winVSlots_[engine][window]);
        }

        // Adjacent 16-bit window registers also accept 32-bit accesses.
        add(base + video::DisplayController::kWinHOffset, MmioWidth::Word,
            kCpuArm9, true, true, &readWinHPair, &writeWinHPair,
            &winHSlots_[engine][0]);
        add(base + video::DisplayController::kWinVOffset, MmioWidth::Word,
            kCpuArm9, true, true, &readWinVPair, &writeWinVPair,
            &winVSlots_[engine][0]);

        auto addEngineReg = [&](std::uint32_t offset, DisplayRegSlot& slot,
                                MmioReadHandler read, MmioWriteHandler write) {
            slot = {&display, engine};
            add(base + offset, MmioWidth::Halfword, kCpuArm9, true, true, read,
                write, &slot);
        };
        addEngineReg(video::DisplayController::kWinInOffset, winInSlots_[engine],
                     &readWinIn, &writeWinIn);
        addEngineReg(video::DisplayController::kWinOutOffset, winOutSlots_[engine],
                     &readWinOut, &writeWinOut);
        addEngineReg(video::DisplayController::kMosaicOffset, mosaicSlots_[engine],
                     &readMosaic, &writeMosaic);
        addEngineReg(video::DisplayController::kBldCntOffset, bldCntSlots_[engine],
                     &readBldCnt, &writeBldCnt);
        addEngineReg(video::DisplayController::kBldAlphaOffset, bldAlphaSlots_[engine],
                     &readBldAlpha, &writeBldAlpha);
        addEngineReg(video::DisplayController::kBldYOffset, bldYSlots_[engine],
                     &readBldY, &writeBldY);
        addEngineReg(video::DisplayController::kMasterBrightOffset,
                     masterBrightSlots_[engine], &readMasterBright,
                     &writeMasterBright);

        // WININ/WINOUT and BLDCNT/BLDALPHA form adjacent 16-bit pairs.
        add(base + video::DisplayController::kWinInOffset, MmioWidth::Word,
            kCpuArm9, true, true, &readWinInOutPair, &writeWinInOutPair,
            &winInSlots_[engine]);
        add(base + video::DisplayController::kBldCntOffset, MmioWidth::Word,
            kCpuArm9, true, true, &readBldCntAlphaPair, &writeBldCntAlphaPair,
            &bldCntSlots_[engine]);
    }

    const cpu::CpuModel models[2] = {cpu::CpuModel::Arm946eS, cpu::CpuModel::Arm7Tdmi};
    for (std::size_t slotIndex = 0u; slotIndex < 2u; ++slotIndex) {
        dispStatSlots_[slotIndex].display = &display;
        dispStatSlots_[slotIndex].cpu = models[slotIndex];
        add(video::DisplayController::kDispStatAddress, MmioWidth::Halfword,
            cpuBit(models[slotIndex]), true, true, &readDispStat, &writeDispStat,
            &dispStatSlots_[slotIndex]);
    }

    add(video::DisplayController::kVCountAddress, MmioWidth::Halfword, kCpuBoth,
        true, true, &readVCount, &writeVCount, &display);

    // POWCNT1 (ARM9 graphics power) and POWCNT2 (ARM7 sound/Wi-Fi power)
    // share address 0x04000304 but are CPU-specific views. Both expose the
    // documented 16-bit register and accept a word access whose upper half
    // is ignored and reads zero (bits 16-31 are unused).
    add(video::DisplayController::kPowerCntAddress, MmioWidth::Halfword,
        kCpuArm9, true, true, &readPowerCnt1, &writePowerCnt1, &display);
    add(video::DisplayController::kPowerCntAddress, MmioWidth::Word, kCpuArm9,
        true, true, &readPowerCnt1, &writePowerCnt1, &display);
    add(video::DisplayController::kPowerCntAddress, MmioWidth::Halfword,
        kCpuArm7, true, true, &readPowerCnt2, &writePowerCnt2, &display);
    add(video::DisplayController::kPowerCntAddress, MmioWidth::Word, kCpuArm7,
        true, true, &readPowerCnt2, &writePowerCnt2, &display);

    // Minimal DISP3DCNT stub. This is the documented 16-bit ARM9-only 3D
    // display-control register. Its control bits are stored, underflow and
    // overflow status always read zero, and no 3D rendering is modeled.
    add(video::DisplayController::kDisp3dCntAddress, MmioWidth::Halfword,
        kCpuArm9, true, true, &readDisp3dCnt, &writeDisp3dCnt, &display);

    // Minimal GXSTAT stub. The 3D geometry engine, its FIFO, and matrix
    // stacks are not modeled yet, so this reports an always-empty, non-busy
    // FIFO and accepts the documented control writes. It is ARM9-only and a
    // 32-bit register.
    add(video::DisplayController::kGxStatAddress, MmioWidth::Word, kCpuArm9,
        true, true, &readGxStat, &writeGxStat, &display);
}

void SystemBus::addVramControlRegisters(video::VideoMemory& videoMemory) {
    auto add = [this](std::uint32_t address, MmioWidth width, std::uint8_t cpus,
                      bool readable, bool writable, MmioReadHandler read,
                      MmioWriteHandler write, void* context) {
        MmioRegister reg;
        reg.address = address;
        reg.width = width;
        reg.cpus = cpus;
        reg.readable = readable;
        reg.writable = writable;
        reg.read = read;
        reg.write = write;
        reg.context = context;
        mmio_.add(reg);
    };

    for (unsigned bank = 0u; bank < video::VideoMemory::kBankCount; ++bank) {
        vramCntSlots_[bank].memory = &videoMemory;
        vramCntSlots_[bank].bank = bank;
        add(video::VideoMemory::kBankControlAddresses[bank], MmioWidth::Byte,
            kCpuArm9, true, true, &readVramCnt, &writeVramCnt,
            &vramCntSlots_[bank]);
    }

    // ARM7's VRAMSTAT shares address 0x04000240 with ARM9's VRAMCNT_A but is
    // read-only; writes are accepted and ignored.
    add(video::VideoMemory::kVramStatAddress, MmioWidth::Byte, kCpuArm7, true,
        true, &readVramStat, &ignoreWrite, &videoMemory);

    // ARM9 code (including Pokemon HeartGold's startup) writes VRAMCNT in
    // aligned halfword/word chunks. Each wide access decomposes into the
    // addressed byte lanes; a word at 0x04000244 also reaches WRAMCNT at
    // 0x04000247, and the unused high bytes of a word at 0x04000248 read as
    // zero and ignore writes.
    auto addWide = [&](std::size_t index, std::uint32_t offset,
                       MmioWidth width) {
        VramWideSlot& slot = vramWideSlots_[index];
        slot.videoMemory = &videoMemory;
        slot.memory = &memory_;
        slot.offset = offset;
        slot.width = static_cast<std::uint8_t>(width);
        add(video::VideoMemory::kVramControlBase + offset, width, kCpuArm9,
            true, true, &readVramWide, &writeVramWide, &slot);
    };
    addWide(0u, 0x00u, MmioWidth::Halfword);  // VRAMCNT_A-B
    addWide(1u, 0x02u, MmioWidth::Halfword);  // VRAMCNT_C-D
    addWide(2u, 0x04u, MmioWidth::Halfword);  // VRAMCNT_E-F
    addWide(3u, 0x06u, MmioWidth::Halfword);  // VRAMCNT_G + WRAMCNT
    addWide(4u, 0x08u, MmioWidth::Halfword);  // VRAMCNT_H-I
    addWide(5u, 0x00u, MmioWidth::Word);      // VRAMCNT_A-D
    addWide(6u, 0x04u, MmioWidth::Word);      // VRAMCNT_E-G + WRAMCNT
    addWide(7u, 0x08u, MmioWidth::Word);      // VRAMCNT_H-I, high half unused
}

void SystemBus::readDispCnt(const void* context, std::uint32_t& value) {
    const DisplayEngineSlot* slot = static_cast<const DisplayEngineSlot*>(context);
    value = slot->display->readDispCnt(slot->engine);
}

void SystemBus::writeDispCnt(void* context, std::uint32_t value) {
    DisplayEngineSlot* slot = static_cast<DisplayEngineSlot*>(context);
    slot->display->writeDispCnt(slot->engine, value);
}

void SystemBus::readDispCntHalf(const void* context, std::uint32_t& value) {
    const DisplayEngineSlot* slot = static_cast<const DisplayEngineSlot*>(context);
    value = (slot->display->readDispCnt(slot->engine) >> (slot->half * 16u)) & 0xFFFFu;
}

void SystemBus::writeDispCntHalf(void* context, std::uint32_t value) {
    DisplayEngineSlot* slot = static_cast<DisplayEngineSlot*>(context);
    const unsigned shift = slot->half * 16u;
    const std::uint32_t mask = 0xFFFFu << shift;
    std::uint32_t word = slot->display->readDispCnt(slot->engine);
    word = (word & ~mask) | ((value & 0xFFFFu) << shift);
    slot->display->writeDispCnt(slot->engine, word);
}

void SystemBus::readBgCnt(const void* context, std::uint32_t& value) {
    const DisplayBgSlot* slot = static_cast<const DisplayBgSlot*>(context);
    value = slot->display->readBgCnt(slot->engine, slot->bg);
}

void SystemBus::writeBgCnt(void* context, std::uint32_t value) {
    DisplayBgSlot* slot = static_cast<DisplayBgSlot*>(context);
    slot->display->writeBgCnt(slot->engine, slot->bg,
                              static_cast<std::uint16_t>(value));
}

void SystemBus::readBgCntPair(const void* context, std::uint32_t& value) {
    const DisplayBgSlot* slot = static_cast<const DisplayBgSlot*>(context);
    const std::uint32_t low = slot->display->readBgCnt(slot->engine, slot->bg);
    const std::uint32_t high =
        slot->display->readBgCnt(slot->engine, slot->bg + 1u);
    value = low | (high << 16);
}

void SystemBus::writeBgCntPair(void* context, std::uint32_t value) {
    DisplayBgSlot* slot = static_cast<DisplayBgSlot*>(context);
    slot->display->writeBgCnt(slot->engine, slot->bg,
                              static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeBgCnt(slot->engine, slot->bg + 1u,
                              static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readBgOffsetPair(const void* context, std::uint32_t& value) {
    const DisplayBgSlot* slot = static_cast<const DisplayBgSlot*>(context);
    const std::uint32_t low =
        slot->display->readBgHOffset(slot->engine, slot->bg);
    const std::uint32_t high =
        slot->display->readBgVOffset(slot->engine, slot->bg);
    value = low | (high << 16);
}

void SystemBus::writeBgOffsetPair(void* context, std::uint32_t value) {
    DisplayBgSlot* slot = static_cast<DisplayBgSlot*>(context);
    slot->display->writeBgHOffset(slot->engine, slot->bg,
                                  static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeBgVOffset(slot->engine, slot->bg,
                                  static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readBgHofs(const void* context, std::uint32_t& value) {
    const DisplayBgSlot* slot = static_cast<const DisplayBgSlot*>(context);
    value = slot->display->readBgHOffset(slot->engine, slot->bg);
}

void SystemBus::writeBgHofs(void* context, std::uint32_t value) {
    DisplayBgSlot* slot = static_cast<DisplayBgSlot*>(context);
    slot->display->writeBgHOffset(slot->engine, slot->bg,
                                  static_cast<std::uint16_t>(value));
}

void SystemBus::readBgVofs(const void* context, std::uint32_t& value) {
    const DisplayBgSlot* slot = static_cast<const DisplayBgSlot*>(context);
    value = slot->display->readBgVOffset(slot->engine, slot->bg);
}

void SystemBus::writeBgVofs(void* context, std::uint32_t value) {
    DisplayBgSlot* slot = static_cast<DisplayBgSlot*>(context);
    slot->display->writeBgVOffset(slot->engine, slot->bg,
                                  static_cast<std::uint16_t>(value));
}

void SystemBus::readBgParam(const void* context, std::uint32_t& value) {
    const DisplayAffineSlot* slot = static_cast<const DisplayAffineSlot*>(context);
    value = slot->display->readBgParam(slot->engine, slot->affine, slot->param);
}

void SystemBus::writeBgParam(void* context, std::uint32_t value) {
    DisplayAffineSlot* slot = static_cast<DisplayAffineSlot*>(context);
    slot->display->writeBgParam(slot->engine, slot->affine, slot->param,
                                static_cast<std::uint16_t>(value));
}

void SystemBus::readBgParamPair(const void* context, std::uint32_t& value) {
    const DisplayAffineSlot* slot = static_cast<const DisplayAffineSlot*>(context);
    const std::uint32_t low =
        slot->display->readBgParam(slot->engine, slot->affine, slot->param);
    const std::uint32_t high =
        slot->display->readBgParam(slot->engine, slot->affine, slot->param + 1u);
    value = low | (high << 16);
}

void SystemBus::writeBgParamPair(void* context, std::uint32_t value) {
    DisplayAffineSlot* slot = static_cast<DisplayAffineSlot*>(context);
    slot->display->writeBgParam(slot->engine, slot->affine, slot->param,
                                static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeBgParam(slot->engine, slot->affine, slot->param + 1u,
                                static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readBgRefWord(const void* context, std::uint32_t& value) {
    const DisplayRefSlot* slot = static_cast<const DisplayRefSlot*>(context);
    value = slot->isY ? slot->display->readBgRefY(slot->engine, slot->affine)
                      : slot->display->readBgRefX(slot->engine, slot->affine);
}

void SystemBus::writeBgRefWord(void* context, std::uint32_t value) {
    DisplayRefSlot* slot = static_cast<DisplayRefSlot*>(context);
    if (slot->isY) {
        slot->display->writeBgRefY(slot->engine, slot->affine, value);
    } else {
        slot->display->writeBgRefX(slot->engine, slot->affine, value);
    }
}

void SystemBus::readBgRefHalf(const void* context, std::uint32_t& value) {
    const DisplayRefSlot* slot = static_cast<const DisplayRefSlot*>(context);
    const std::uint32_t word =
        slot->isY ? slot->display->readBgRefY(slot->engine, slot->affine)
                  : slot->display->readBgRefX(slot->engine, slot->affine);
    value = (word >> (slot->half * 16u)) & 0xFFFFu;
}

void SystemBus::writeBgRefHalf(void* context, std::uint32_t value) {
    DisplayRefSlot* slot = static_cast<DisplayRefSlot*>(context);
    const unsigned shift = slot->half * 16u;
    const std::uint32_t laneMask = 0xFFFFu << shift;
    std::uint32_t word =
        slot->isY ? slot->display->readBgRefY(slot->engine, slot->affine)
                  : slot->display->readBgRefX(slot->engine, slot->affine);
    word = (word & ~laneMask) | ((value & 0xFFFFu) << shift);
    if (slot->isY) {
        slot->display->writeBgRefY(slot->engine, slot->affine, word);
    } else {
        slot->display->writeBgRefX(slot->engine, slot->affine, word);
    }
}

void SystemBus::readWinH(const void* context, std::uint32_t& value) {
    const DisplayWindowSlot* slot = static_cast<const DisplayWindowSlot*>(context);
    value = slot->display->readWinH(slot->engine, slot->window);
}

void SystemBus::writeWinH(void* context, std::uint32_t value) {
    DisplayWindowSlot* slot = static_cast<DisplayWindowSlot*>(context);
    slot->display->writeWinH(slot->engine, slot->window,
                             static_cast<std::uint16_t>(value));
}

void SystemBus::readWinV(const void* context, std::uint32_t& value) {
    const DisplayWindowSlot* slot = static_cast<const DisplayWindowSlot*>(context);
    value = slot->display->readWinV(slot->engine, slot->window);
}

void SystemBus::writeWinV(void* context, std::uint32_t value) {
    DisplayWindowSlot* slot = static_cast<DisplayWindowSlot*>(context);
    slot->display->writeWinV(slot->engine, slot->window,
                             static_cast<std::uint16_t>(value));
}

void SystemBus::readWinHPair(const void* context, std::uint32_t& value) {
    const DisplayWindowSlot* slot = static_cast<const DisplayWindowSlot*>(context);
    const std::uint32_t low = slot->display->readWinH(slot->engine, 0u);
    const std::uint32_t high = slot->display->readWinH(slot->engine, 1u);
    value = low | (high << 16);
}

void SystemBus::writeWinHPair(void* context, std::uint32_t value) {
    DisplayWindowSlot* slot = static_cast<DisplayWindowSlot*>(context);
    slot->display->writeWinH(slot->engine, 0u,
                             static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeWinH(slot->engine, 1u,
                             static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readWinVPair(const void* context, std::uint32_t& value) {
    const DisplayWindowSlot* slot = static_cast<const DisplayWindowSlot*>(context);
    const std::uint32_t low = slot->display->readWinV(slot->engine, 0u);
    const std::uint32_t high = slot->display->readWinV(slot->engine, 1u);
    value = low | (high << 16);
}

void SystemBus::writeWinVPair(void* context, std::uint32_t value) {
    DisplayWindowSlot* slot = static_cast<DisplayWindowSlot*>(context);
    slot->display->writeWinV(slot->engine, 0u,
                             static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeWinV(slot->engine, 1u,
                             static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readWinIn(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readWinIn(slot->engine);
}

void SystemBus::writeWinIn(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeWinIn(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readWinOut(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readWinOut(slot->engine);
}

void SystemBus::writeWinOut(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeWinOut(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readWinInOutPair(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    const std::uint32_t low = slot->display->readWinIn(slot->engine);
    const std::uint32_t high = slot->display->readWinOut(slot->engine);
    value = low | (high << 16);
}

void SystemBus::writeWinInOutPair(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeWinIn(slot->engine,
                              static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeWinOut(slot->engine,
                               static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readMosaic(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readMosaic(slot->engine);
}

void SystemBus::writeMosaic(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeMosaic(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readBldCnt(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readBldCnt(slot->engine);
}

void SystemBus::writeBldCnt(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeBldCnt(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readBldAlpha(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readBldAlpha(slot->engine);
}

void SystemBus::writeBldAlpha(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeBldAlpha(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readBldCntAlphaPair(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    const std::uint32_t low = slot->display->readBldCnt(slot->engine);
    const std::uint32_t high = slot->display->readBldAlpha(slot->engine);
    value = low | (high << 16);
}

void SystemBus::writeBldCntAlphaPair(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeBldCnt(slot->engine,
                               static_cast<std::uint16_t>(value & 0xFFFFu));
    slot->display->writeBldAlpha(slot->engine,
                                 static_cast<std::uint16_t>(value >> 16));
}

void SystemBus::readBldY(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readBldY(slot->engine);
}

void SystemBus::writeBldY(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeBldY(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readMasterBright(const void* context, std::uint32_t& value) {
    const DisplayRegSlot* slot = static_cast<const DisplayRegSlot*>(context);
    value = slot->display->readMasterBright(slot->engine);
}

void SystemBus::writeMasterBright(void* context, std::uint32_t value) {
    DisplayRegSlot* slot = static_cast<DisplayRegSlot*>(context);
    slot->display->writeMasterBright(slot->engine, static_cast<std::uint16_t>(value));
}

void SystemBus::readDispStat(const void* context, std::uint32_t& value) {
    const DisplayStatSlot* slot = static_cast<const DisplayStatSlot*>(context);
    value = slot->display->readDispStat(slot->cpu);
}

void SystemBus::writeDispStat(void* context, std::uint32_t value) {
    DisplayStatSlot* slot = static_cast<DisplayStatSlot*>(context);
    slot->display->writeDispStat(slot->cpu, static_cast<std::uint16_t>(value));
}

void SystemBus::readVCount(const void* context, std::uint32_t& value) {
    const video::DisplayController* display =
        static_cast<const video::DisplayController*>(context);
    value = display->readVCount();
}

void SystemBus::writeVCount(void* context, std::uint32_t value) {
    video::DisplayController* display =
        static_cast<video::DisplayController*>(context);
    display->writeVCount(static_cast<std::uint16_t>(value));
}

void SystemBus::readPowerCnt1(const void* context, std::uint32_t& value) {
    const video::DisplayController* display =
        static_cast<const video::DisplayController*>(context);
    value = display->readPowerCnt1();
}

void SystemBus::writePowerCnt1(void* context, std::uint32_t value) {
    video::DisplayController* display =
        static_cast<video::DisplayController*>(context);
    display->writePowerCnt1(static_cast<std::uint16_t>(value));
}

void SystemBus::readPowerCnt2(const void* context, std::uint32_t& value) {
    const video::DisplayController* display =
        static_cast<const video::DisplayController*>(context);
    value = display->readPowerCnt2();
}

void SystemBus::writePowerCnt2(void* context, std::uint32_t value) {
    video::DisplayController* display =
        static_cast<video::DisplayController*>(context);
    display->writePowerCnt2(static_cast<std::uint16_t>(value));
}

void SystemBus::readDisp3dCnt(const void* context, std::uint32_t& value) {
    const auto* display = static_cast<const video::DisplayController*>(context);
    value = display->readDisp3dCnt();
}

void SystemBus::writeDisp3dCnt(void* context, std::uint32_t value) {
    auto* display = static_cast<video::DisplayController*>(context);
    display->writeDisp3dCnt(static_cast<std::uint16_t>(value));
}

void SystemBus::readGxStat(const void* context, std::uint32_t& value) {
    const video::DisplayController* display =
        static_cast<const video::DisplayController*>(context);
    value = display->readGxStat();
}

void SystemBus::writeGxStat(void* context, std::uint32_t value) {
    video::DisplayController* display =
        static_cast<video::DisplayController*>(context);
    display->writeGxStat(value);
}

void SystemBus::readVramCnt(const void* context, std::uint32_t& value) {
    const VramControlSlot* slot = static_cast<const VramControlSlot*>(context);
    value = slot->memory->readBankControl(slot->bank);
}

void SystemBus::writeVramCnt(void* context, std::uint32_t value) {
    VramControlSlot* slot = static_cast<VramControlSlot*>(context);
    slot->memory->writeBankControl(slot->bank,
                                   static_cast<std::uint8_t>(value));
}

void SystemBus::readVramStat(const void* context, std::uint32_t& value) {
    const video::VideoMemory* memory =
        static_cast<const video::VideoMemory*>(context);
    value = memory->vramStat();
}

void SystemBus::readVramWide(const void* context, std::uint32_t& value) {
    const VramWideSlot* slot = static_cast<const VramWideSlot*>(context);
    std::uint32_t result = 0u;
    for (unsigned i = 0u; i < slot->width; ++i) {
        const std::uint32_t address =
            video::VideoMemory::kVramControlBase + slot->offset + i;
        std::uint8_t byte = 0u;
        const unsigned bank = video::VideoMemory::bankForControlAddress(address);
        if (bank < video::VideoMemory::kBankCount) {
            byte = slot->videoMemory->readBankControl(bank);
        } else if (address == memory::MemoryBus::kWramControlAddress) {
            (void)slot->memory->read8(cpu::CpuModel::Arm946eS, address, byte);
        }
        result |= static_cast<std::uint32_t>(byte) << (i * 8u);
    }
    value = result;
}

void SystemBus::writeVramWide(void* context, std::uint32_t value) {
    VramWideSlot* slot = static_cast<VramWideSlot*>(context);
    for (unsigned i = 0u; i < slot->width; ++i) {
        const std::uint32_t address =
            video::VideoMemory::kVramControlBase + slot->offset + i;
        const std::uint8_t byte = static_cast<std::uint8_t>(value >> (i * 8u));
        const unsigned bank = video::VideoMemory::bankForControlAddress(address);
        if (bank < video::VideoMemory::kBankCount) {
            slot->videoMemory->writeBankControl(bank, byte);
        } else if (address == memory::MemoryBus::kWramControlAddress) {
            (void)slot->memory->write8(cpu::CpuModel::Arm946eS, address, byte);
        }
    }
}

void SystemBus::readIme(const void* context, std::uint32_t& value) {
    value = static_cast<const InterruptController*>(context)->readIme();
}

void SystemBus::writeIme(void* context, std::uint32_t value) {
    static_cast<InterruptController*>(context)->writeIme(value);
}

void SystemBus::readIe(const void* context, std::uint32_t& value) {
    value = static_cast<const InterruptController*>(context)->readIe();
}

void SystemBus::writeIe(void* context, std::uint32_t value) {
    static_cast<InterruptController*>(context)->writeIe(value);
}

void SystemBus::readIf(const void* context, std::uint32_t& value) {
    value = static_cast<const InterruptController*>(context)->readIf();
}

void SystemBus::writeIf(void* context, std::uint32_t value) {
    static_cast<InterruptController*>(context)->writeIf(value);
}

void SystemBus::readTimerReload(const void* context, std::uint32_t& value) {
    const TimerSlot* slot = static_cast<const TimerSlot*>(context);
    value = slot->bank->counter(slot->index);
}

void SystemBus::writeTimerReload(void* context, std::uint32_t value) {
    const TimerSlot* slot = static_cast<const TimerSlot*>(context);
    slot->bank->writeReload(slot->index, static_cast<std::uint16_t>(value));
}

void SystemBus::readTimerControl(const void* context, std::uint32_t& value) {
    const TimerSlot* slot = static_cast<const TimerSlot*>(context);
    value = slot->bank->control(slot->index);
}

void SystemBus::writeTimerControl(void* context, std::uint32_t value) {
    const TimerSlot* slot = static_cast<const TimerSlot*>(context);
    slot->bank->writeControl(slot->index, static_cast<std::uint16_t>(value));
}

void SystemBus::readTimerWord(const void* context, std::uint32_t& value) {
    const TimerSlot* slot = static_cast<const TimerSlot*>(context);
    value = slot->bank->readWord(slot->index);
}

void SystemBus::writeTimerWord(void* context, std::uint32_t value) {
    const TimerSlot* slot = static_cast<const TimerSlot*>(context);
    slot->bank->writeWord(slot->index, value);
}

void SystemBus::readKeyInput(const void* context, std::uint32_t& value) {
    value = static_cast<const Keypad*>(context)->keyInput();
}

void SystemBus::readExtKeyIn(const void* context, std::uint32_t& value) {
    value = static_cast<const Touchscreen*>(context)->extKeyIn();
}

void SystemBus::ignoreWrite(void* context, std::uint32_t value) {
    (void)context;
    (void)value;
}

void SystemBus::readKeyCnt(const void* context, std::uint32_t& value) {
    const KeyCntSlot* slot = static_cast<const KeyCntSlot*>(context);
    value = slot->keypad->keyCnt(slot->cpu);
}

void SystemBus::writeKeyCnt(void* context, std::uint32_t value) {
    KeyCntSlot* slot = static_cast<KeyCntSlot*>(context);
    slot->keypad->writeKeyCnt(slot->cpu, static_cast<std::uint16_t>(value));
}

void SystemBus::readRcnt(const void* context, std::uint32_t& value) {
    value = static_cast<const Keypad*>(context)->rcnt();
}

void SystemBus::writeRcnt(void* context, std::uint32_t value) {
    static_cast<Keypad*>(context)->writeRcnt(static_cast<std::uint16_t>(value));
}

void SystemBus::readRcntByte(const void* context, std::uint32_t& value) {
    const RcntByteSlot* slot = static_cast<const RcntByteSlot*>(context);
    value = (slot->keypad->rcnt() >> slot->shift) & 0xFFu;
}

void SystemBus::writeRcntByte(void* context, std::uint32_t value) {
    const RcntByteSlot* slot = static_cast<const RcntByteSlot*>(context);
    const std::uint16_t current = slot->keypad->rcnt();
    const std::uint16_t mask = static_cast<std::uint16_t>(0xFFu << slot->shift);
    slot->keypad->writeRcnt(static_cast<std::uint16_t>(
        (current & ~mask) |
        (static_cast<std::uint16_t>(value & 0xFFu) << slot->shift)));
}

void SystemBus::readDmaSad(const void* context, std::uint32_t& value) {
    const DmaSlot* slot = static_cast<const DmaSlot*>(context);
    value = slot->controller->readSad(slot->channel);
}

void SystemBus::writeDmaSad(void* context, std::uint32_t value) {
    DmaSlot* slot = static_cast<DmaSlot*>(context);
    slot->controller->writeSad(slot->channel, value);
}

void SystemBus::readDmaDad(const void* context, std::uint32_t& value) {
    const DmaSlot* slot = static_cast<const DmaSlot*>(context);
    value = slot->controller->readDad(slot->channel);
}

void SystemBus::writeDmaDad(void* context, std::uint32_t value) {
    DmaSlot* slot = static_cast<DmaSlot*>(context);
    slot->controller->writeDad(slot->channel, value);
}

void SystemBus::readDmaCount(const void* context, std::uint32_t& value) {
    const DmaSlot* slot = static_cast<const DmaSlot*>(context);
    value = slot->controller->readCount(slot->channel);
}

void SystemBus::writeDmaCount(void* context, std::uint32_t value) {
    DmaSlot* slot = static_cast<DmaSlot*>(context);
    slot->controller->writeCount(slot->channel, static_cast<std::uint16_t>(value));
}

void SystemBus::readDmaControl(const void* context, std::uint32_t& value) {
    const DmaSlot* slot = static_cast<const DmaSlot*>(context);
    value = slot->controller->readControl(slot->channel);
}

void SystemBus::writeDmaControl(void* context, std::uint32_t value) {
    DmaSlot* slot = static_cast<DmaSlot*>(context);
    slot->controller->writeControl(slot->channel, static_cast<std::uint16_t>(value));
}

void SystemBus::readDmaCnt(const void* context, std::uint32_t& value) {
    const DmaSlot* slot = static_cast<const DmaSlot*>(context);
    value = slot->controller->readCnt(slot->channel);
}

void SystemBus::writeDmaCnt(void* context, std::uint32_t value) {
    DmaSlot* slot = static_cast<DmaSlot*>(context);
    slot->controller->writeCnt(slot->channel, value);
}

void SystemBus::readDmaFill(const void* context, std::uint32_t& value) {
    const DmaSlot* slot = static_cast<const DmaSlot*>(context);
    value = slot->controller->readFill(slot->channel);
}

void SystemBus::writeDmaFill(void* context, std::uint32_t value) {
    DmaSlot* slot = static_cast<DmaSlot*>(context);
    slot->controller->writeFill(slot->channel, value);
}

void SystemBus::readIpcSync(const void* context, std::uint32_t& value) {
    const IpcSlot* slot = static_cast<const IpcSlot*>(context);
    value = slot->ipc->readSync(slot->cpu);
}

void SystemBus::writeIpcSync(void* context, std::uint32_t value) {
    IpcSlot* slot = static_cast<IpcSlot*>(context);
    slot->ipc->writeSync(slot->cpu, static_cast<std::uint16_t>(value));
}

void SystemBus::readIpcFifoControl(const void* context, std::uint32_t& value) {
    const IpcSlot* slot = static_cast<const IpcSlot*>(context);
    value = slot->ipc->readFifoControl(slot->cpu);
}

void SystemBus::writeIpcFifoControl(void* context, std::uint32_t value) {
    IpcSlot* slot = static_cast<IpcSlot*>(context);
    slot->ipc->writeFifoControl(slot->cpu, static_cast<std::uint16_t>(value));
}

void SystemBus::writeIpcFifoSend(void* context, std::uint32_t value) {
    IpcSlot* slot = static_cast<IpcSlot*>(context);
    slot->ipc->writeFifoSend(slot->cpu, value);
}

void SystemBus::readIpcFifoRecv(const void* context, std::uint32_t& value) {
    const IpcSlot* slot = static_cast<const IpcSlot*>(context);
    value = slot->ipc->readFifoRecv(slot->cpu);
}

void SystemBus::addSoundRegisters(audio::SoundUnit& sound) {
    constexpr std::uint8_t owner = kCpuArm7;
    auto add = [this](std::uint32_t address, MmioWidth width,
                             bool readable, bool writable,
                             MmioReadHandler read, MmioWriteHandler write,
                             void* context) {
        MmioRegister reg;
        reg.address = address;
        reg.width = width;
        reg.cpus = owner;
        reg.readable = readable;
        reg.writable = writable;
        reg.read = read;
        reg.write = write;
        reg.context = context;
        mmio_.add(reg);
    };

    for (unsigned channel = 0u; channel < audio::SoundUnit::kChannelCount; ++channel) {
        SoundChannelSlot& channelSlot = soundChannelSlots_[channel];
        channelSlot.sound = &sound;
        channelSlot.channel = channel;

        const std::uint32_t base = audio::SoundUnit::kChannelBaseAddress +
                                   channel * audio::SoundUnit::kChannelStride;

        // SOUNDxCNT supports 32-bit accesses plus byte/halfword partial
        // accesses that merge with the preserved fields.
        struct PartialSpec {
            std::uint32_t offset;
            MmioWidth width;
            unsigned shift;
            std::uint32_t fieldMask;
        };
        const PartialSpec partials[7] = {
            {0u, MmioWidth::Word, 0u, 0xFFFFFFFFu},
            {0u, MmioWidth::Halfword, 0u, 0xFFFFu},
            {2u, MmioWidth::Halfword, 16u, 0xFFFFu},
            {0u, MmioWidth::Byte, 0u, 0xFFu},
            {1u, MmioWidth::Byte, 8u, 0xFFu},
            {2u, MmioWidth::Byte, 16u, 0xFFu},
            {3u, MmioWidth::Byte, 24u, 0xFFu},
        };
        for (unsigned i = 0u; i < 7u; ++i) {
            SoundChannelCntSlot& slot = soundChannelCntSlots_[channel][i];
            slot.sound = &sound;
            slot.channel = channel;
            slot.shift = partials[i].shift;
            slot.fieldMask = partials[i].fieldMask;
            add(base + partials[i].offset, partials[i].width, true, true,
                &readSoundChannelCnt, &writeSoundChannelCnt, &slot);
        }

        add(base + 0x4u, MmioWidth::Word, false, true, nullptr,
            &writeSoundChannelSad, &channelSlot);
        add(base + 0x8u, MmioWidth::Halfword, false, true, nullptr,
            &writeSoundChannelTimer, &channelSlot);
        add(base + 0xAu, MmioWidth::Halfword, false, true, nullptr,
            &writeSoundChannelLoop, &channelSlot);
        add(base + 0xCu, MmioWidth::Word, false, true, nullptr,
            &writeSoundChannelLength, &channelSlot);
    }

    // SOUNDCNT: 8-bit at +0/+1, 16-bit, and 32-bit (low half) accesses.
    struct SoundCntSpec {
        std::uint32_t offset;
        MmioWidth width;
        unsigned shift;
        std::uint32_t fieldMask;
    };
    const SoundCntSpec cntSpecs[4] = {
        {0x0u, MmioWidth::Halfword, 0u, 0xFFFFu},
        {0x0u, MmioWidth::Word, 0u, 0xFFFFu},
        {0x0u, MmioWidth::Byte, 0u, 0xFFu},
        {0x1u, MmioWidth::Byte, 8u, 0xFFu},
    };
    for (unsigned i = 0u; i < 4u; ++i) {
        SoundGlobalSlot& slot = soundCntFieldSlots_[i];
        slot.sound = &sound;
        slot.shift = cntSpecs[i].shift;
        slot.fieldMask = cntSpecs[i].fieldMask;
        add(audio::SoundUnit::kSoundCntAddress + cntSpecs[i].offset,
            cntSpecs[i].width, true, true,
            &readSoundCntField, &writeSoundCntField, &slot);
    }

    // SOUNDBIAS: documented 16-bit register, 32-bit low half also accepted.
    soundBiasSlot_.sound = &sound;
    add(audio::SoundUnit::kSoundBiasAddress, MmioWidth::Halfword, true, true,
        &readSoundBias, &writeSoundBias, &soundBiasSlot_);
    add(audio::SoundUnit::kSoundBiasAddress, MmioWidth::Word, true, true,
        &readSoundBias, &writeSoundBias, &soundBiasSlot_);
}

void SystemBus::readSoundChannelCnt(const void* context, std::uint32_t& value) {
    const SoundChannelCntSlot* slot =
        static_cast<const SoundChannelCntSlot*>(context);
    const std::uint32_t full = slot->sound->readChannelCnt(slot->channel);
    value = (full >> slot->shift) & slot->fieldMask;
}

void SystemBus::writeSoundChannelCnt(void* context, std::uint32_t value) {
    const SoundChannelCntSlot* slot =
        static_cast<const SoundChannelCntSlot*>(context);
    std::uint32_t full = slot->sound->readChannelCnt(slot->channel);
    const std::uint32_t mask = slot->fieldMask << slot->shift;
    full = (full & ~mask) | ((value & slot->fieldMask) << slot->shift);
    slot->sound->writeChannelCnt(slot->channel, full);
}

void SystemBus::writeSoundChannelSad(void* context, std::uint32_t value) {
    const SoundChannelSlot* slot = static_cast<const SoundChannelSlot*>(context);
    slot->sound->writeChannelSad(slot->channel, value);
}

void SystemBus::writeSoundChannelTimer(void* context, std::uint32_t value) {
    const SoundChannelSlot* slot = static_cast<const SoundChannelSlot*>(context);
    slot->sound->writeChannelTimer(slot->channel,
                                   static_cast<std::uint16_t>(value));
}

void SystemBus::writeSoundChannelLoop(void* context, std::uint32_t value) {
    const SoundChannelSlot* slot = static_cast<const SoundChannelSlot*>(context);
    slot->sound->writeChannelLoop(slot->channel,
                                  static_cast<std::uint16_t>(value));
}

void SystemBus::writeSoundChannelLength(void* context, std::uint32_t value) {
    const SoundChannelSlot* slot = static_cast<const SoundChannelSlot*>(context);
    slot->sound->writeChannelLength(slot->channel, value);
}

void SystemBus::readSoundCntField(const void* context, std::uint32_t& value) {
    const SoundGlobalSlot* slot = static_cast<const SoundGlobalSlot*>(context);
    const std::uint32_t full = slot->sound->readSoundCnt();
    value = (full >> slot->shift) & slot->fieldMask;
}

void SystemBus::writeSoundCntField(void* context, std::uint32_t value) {
    const SoundGlobalSlot* slot = static_cast<const SoundGlobalSlot*>(context);
    std::uint32_t full = slot->sound->readSoundCnt();
    const std::uint32_t mask = slot->fieldMask << slot->shift;
    full = (full & ~mask) | ((value & slot->fieldMask) << slot->shift);
    slot->sound->writeSoundCnt(static_cast<std::uint16_t>(full));
}

void SystemBus::readSoundBias(const void* context, std::uint32_t& value) {
    const SoundBiasSlot* slot = static_cast<const SoundBiasSlot*>(context);
    value = slot->sound->readSoundBias();
}

void SystemBus::writeSoundBias(void* context, std::uint32_t value) {
    const SoundBiasSlot* slot = static_cast<const SoundBiasSlot*>(context);
    slot->sound->writeSoundBias(static_cast<std::uint16_t>(value));
}

void SystemBus::setExecutionPc(cpu::CpuModel cpu, std::uint32_t address) {
    memory_.setExecutionPc(cpu, address);
}

bool SystemBus::readGbaSlot(cpu::CpuModel cpu, std::uint32_t address,
                           std::uint32_t width, std::uint32_t& value) const noexcept {
    if (!isGbaSlotAddress(address)) {
        return false;
    }
    const cart::GameCardController* controller = gameCardSlots_[0].controller;
    if (controller == nullptr) {
        return false;
    }
    // EXMEMCNT bit 7 is shared and selects which CPU owns the GBA slot
    // (0 = ARM9, 1 = ARM7). GBATEK: with no GBA cartridge inserted, the
    // selected CPU reads open-bus data from the 32 MiB ROM window and 0xFF
    // from SRAM; the deselected CPU reads 0x00 from both windows.
    const bool arm7Owns = (controller->readExmemCnt(0u) & 0x0080u) != 0u;
    const bool selected = (cpu == cpu::CpuModel::Arm7Tdmi) == arm7Owns;
    if (address >= kGbaSlotRamBase) {
        value = selected ? 0xFFFFFFFFu : 0u;
        return true;
    }
    if (width == 2u && (address & 1u) != 0u) {
        return false;
    }
    if (width == 4u && (address & 3u) != 0u) {
        return false;
    }
    if (!selected) {
        value = 0u;
        return true;
    }
    // Open-bus ROM pattern depends on the reading CPU's local GBA ROM access
    // time (EXMEMCNT bits 2-3: 0 = 10, 1 = 8, 2 = 6, 3 = 18 cycles). 18-cycle
    // timing yields 0xFFFF; 6/8-cycle timing yields address/2; 10-cycle timing
    // yields address/2 ORed with garbage (GBATEK gives 0xFE08 as an example).
    const std::uint16_t exmem =
        controller->readExmemCnt(static_cast<unsigned>(cpuIndex(cpu)));
    const std::uint32_t timing = (exmem >> 2) & 0x3u;
    const auto halfword = [timing](std::uint32_t a) -> std::uint16_t {
        if (timing == 3u) {
            return 0xFFFFu;
        }
        std::uint16_t h = static_cast<std::uint16_t>((a >> 1) & 0xFFFFu);
        if (timing == 0u) {
            h = static_cast<std::uint16_t>(h | 0xFE08u);
        }
        return h;
    };
    if (width == 1u) {
        const std::uint16_t h = halfword(address & ~1u);
        value = (address & 1u) != 0u
                    ? static_cast<std::uint32_t>((h >> 8) & 0xFFu)
                    : static_cast<std::uint32_t>(h & 0xFFu);
    } else if (width == 2u) {
        value = static_cast<std::uint32_t>(halfword(address));
    } else {
        value = static_cast<std::uint32_t>(halfword(address)) |
                (static_cast<std::uint32_t>(halfword(address + 2u)) << 16);
    }
    return true;
}

bool SystemBus::fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const {
    if (videoMemory_.read16(cpu, address, value)) {
        return true;
    }
    return memory_.fetch16(cpu, address, value);
}

bool SystemBus::fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const {
    if (videoMemory_.read32(cpu, address, value)) {
        return true;
    }
    return memory_.fetch32(cpu, address, value);
}

bool SystemBus::read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const {
    std::uint32_t result = 0u;
    if (mmio_.read(address, MmioWidth::Byte, cpu, result)) {
        value = static_cast<std::uint8_t>(result);
        return true;
    }
    if (isIgnoredArm9SoundAccess(cpu, address, 1u)) {
        value = 0u;
        return true;
    }
    if (videoMemory_.read8(cpu, address, value)) {
        return true;
    }
    if (isGbaSlotAddress(address)) {
        std::uint32_t gba = 0u;
        if (!readGbaSlot(cpu, address, 1u, gba)) {
            return false;
        }
        value = static_cast<std::uint8_t>(gba);
        return true;
    }
    return memory_.read8(cpu, address, value);
}

bool SystemBus::read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const {
    std::uint32_t result = 0u;
    if (mmio_.read(address, MmioWidth::Halfword, cpu, result)) {
        value = static_cast<std::uint16_t>(result);
        return true;
    }
    if (isIgnoredArm9SoundAccess(cpu, address, 2u)) {
        value = 0u;
        return true;
    }
    if (videoMemory_.read16(cpu, address, value)) {
        return true;
    }
    if (isGbaSlotAddress(address)) {
        std::uint32_t gba = 0u;
        if (!readGbaSlot(cpu, address, 2u, gba)) {
            return false;
        }
        value = static_cast<std::uint16_t>(gba);
        return true;
    }
    return memory_.read16(cpu, address, value);
}

bool SystemBus::read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const {
    std::uint32_t result = 0u;
    if (mmio_.read(address, MmioWidth::Word, cpu, result)) {
        value = result;
        return true;
    }
    if (isIgnoredArm9SoundAccess(cpu, address, 4u)) {
        value = 0u;
        return true;
    }
    if (videoMemory_.read32(cpu, address, value)) {
        return true;
    }
    if (isGbaSlotAddress(address)) {
        std::uint32_t gba = 0u;
        if (!readGbaSlot(cpu, address, 4u, gba)) {
            return false;
        }
        value = gba;
        return true;
    }
    return memory_.read32(cpu, address, value);
}

bool SystemBus::write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) {
    if (mmio_.write(address, MmioWidth::Byte, cpu, value)) {
        return true;
    }
    if (isIgnoredArm9SoundAccess(cpu, address, 1u)) {
        return true;
    }
    if (videoMemory_.write8(cpu, address, value)) {
        return true;
    }
    if (isGbaSlotAddress(address)) {
        return true;  // ROM/SRAM window writes are ignored with no cartridge.
    }
    return memory_.write8(cpu, address, value);
}

bool SystemBus::write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) {
    if (mmio_.write(address, MmioWidth::Halfword, cpu, value)) {
        return true;
    }
    if (isIgnoredArm9SoundAccess(cpu, address, 2u)) {
        return true;
    }
    if (videoMemory_.write16(cpu, address, value)) {
        return true;
    }
    if (isGbaSlotAddress(address)) {
        return true;
    }
    return memory_.write16(cpu, address, value);
}

bool SystemBus::write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) {
    if (mmio_.write(address, MmioWidth::Word, cpu, value)) {
        return true;
    }
    if (isIgnoredArm9SoundAccess(cpu, address, 4u)) {
        return true;
    }
    if (videoMemory_.write32(cpu, address, value)) {
        return true;
    }
    if (isGbaSlotAddress(address)) {
        return true;
    }
    return memory_.write32(cpu, address, value);
}

}  // namespace duet::system
