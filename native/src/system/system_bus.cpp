#include "duet/system/system_bus.h"

namespace duet::system {

SystemBus::SystemBus(memory::MemoryBus& memory,
                     InterruptController& arm9Interrupts,
                     InterruptController& arm7Interrupts,
                     TimerBank& arm9Timers,
                     TimerBank& arm7Timers,
                     Keypad& keypad,
                     DmaController& arm9Dma,
                     DmaController& arm7Dma,
                     Ipc& ipc)
    : memory_(memory) {
    addInterruptRegisters(arm9Interrupts, cpu::CpuModel::Arm946eS);
    addInterruptRegisters(arm7Interrupts, cpu::CpuModel::Arm7Tdmi);
    addTimerRegisters(arm9Timers, cpu::CpuModel::Arm946eS);
    addTimerRegisters(arm7Timers, cpu::CpuModel::Arm7Tdmi);
    addDmaRegisters(arm9Dma, cpu::CpuModel::Arm946eS);
    addDmaRegisters(arm7Dma, cpu::CpuModel::Arm7Tdmi);
    addIpcRegisters(ipc);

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

bool SystemBus::fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const {
    return memory_.fetch16(cpu, address, value);
}

bool SystemBus::fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const {
    return memory_.fetch32(cpu, address, value);
}

bool SystemBus::read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const {
    std::uint32_t result = 0u;
    if (mmio_.read(address, MmioWidth::Byte, cpu, result)) {
        value = static_cast<std::uint8_t>(result);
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
    return memory_.read16(cpu, address, value);
}

bool SystemBus::read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const {
    std::uint32_t result = 0u;
    if (mmio_.read(address, MmioWidth::Word, cpu, result)) {
        value = result;
        return true;
    }
    return memory_.read32(cpu, address, value);
}

bool SystemBus::write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) {
    if (mmio_.write(address, MmioWidth::Byte, cpu, value)) {
        return true;
    }
    return memory_.write8(cpu, address, value);
}

bool SystemBus::write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) {
    if (mmio_.write(address, MmioWidth::Halfword, cpu, value)) {
        return true;
    }
    return memory_.write16(cpu, address, value);
}

bool SystemBus::write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) {
    if (mmio_.write(address, MmioWidth::Word, cpu, value)) {
        return true;
    }
    return memory_.write32(cpu, address, value);
}

}  // namespace duet::system
