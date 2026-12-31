#include "duet/cart/game_card.h"

#include <cstring>

namespace duet::cart {

namespace {

constexpr std::uint64_t kKey2Mask = 0x0000007FFFFFFFFFull;
constexpr std::uint64_t kKey2ResetSeed0 = 0x00000058C56DE0E8ull;
constexpr std::uint64_t kKey2ResetSeed1 = 0x0000005C879B9B05ull;
constexpr std::uint8_t kSeedBytes[8] = {0xE8u, 0x4Du, 0x5Au, 0xB1u,
                                        0x17u, 0x8Fu, 0x99u, 0xD5u};

constexpr std::uint32_t byteSwap32(std::uint32_t value) noexcept {
    return ((value & 0x000000FFu) << 24) | ((value & 0x0000FF00u) << 8) |
           ((value & 0x00FF0000u) >> 8) | ((value & 0xFF000000u) >> 24);
}

constexpr std::uint32_t loadLe32(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint32_t>(bytes[0]) |
           (static_cast<std::uint32_t>(bytes[1]) << 8) |
           (static_cast<std::uint32_t>(bytes[2]) << 16) |
           (static_cast<std::uint32_t>(bytes[3]) << 24);
}

constexpr void storeLe32(std::uint8_t* bytes, std::uint32_t value) noexcept {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    bytes[2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
    bytes[3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
}

constexpr bool isPowerOfTwo(std::uint32_t value) noexcept {
    return value != 0u && (value & (value - 1u)) == 0u;
}

}  // namespace

GameCardController::GameCardController() noexcept {
    reset();
}

bool GameCardController::validSlot(unsigned slot) noexcept {
    return slot < kSlotCount;
}

bool GameCardController::usesKey2Response(ResponseKind kind) noexcept {
    switch (kind) {
    case ResponseKind::Key1ChipId:
    case ResponseKind::Key1SecureBlock:
    case ResponseKind::Key1Key2Init:
    case ResponseKind::Key1Key2Zeros:
    case ResponseKind::Key2Data:
    case ResponseKind::Key2ChipId:
    case ResponseKind::Key2Zeros:
        return true;
    default:
        return false;
    }
}

std::uint64_t GameCardController::reverseBits39(std::uint64_t value) noexcept {
    std::uint64_t out = 0u;
    for (unsigned i = 0u; i < 39u; ++i) {
        if (((value >> i) & 1u) != 0u) {
            out |= (static_cast<std::uint64_t>(1u) << (38u - i));
        }
    }
    return out;
}

void GameCardController::resetSlotRegisters(Slot& slot) noexcept {
    slot = Slot{};
}

void GameCardController::resetKey2State() noexcept {
    applyKey2Seeds(kKey2ResetSeed0, kKey2ResetSeed1);
}

void GameCardController::applyKey2Seeds(std::uint64_t seed0,
                                        std::uint64_t seed1) noexcept {
    key2X_ = reverseBits39(seed0 & kKey2Mask);
    key2Y_ = reverseBits39(seed1 & kKey2Mask);
}

void GameCardController::applyKey2SeedFromSlot(unsigned slot) noexcept {
    if (!validSlot(slot)) {
        return;
    }
    const Slot& s = slots_[slot];
    const std::uint64_t seed0 =
        (static_cast<std::uint64_t>(s.seedHigh[0] & 0x7Fu) << 32) |
        static_cast<std::uint64_t>(s.seedLow[0]);
    const std::uint64_t seed1 =
        (static_cast<std::uint64_t>(s.seedHigh[1] & 0x7Fu) << 32) |
        static_cast<std::uint64_t>(s.seedLow[1]);
    applyKey2Seeds(seed0, seed1);
}

std::uint8_t GameCardController::key2Step() noexcept {
    key2X_ = (((key2X_ >> 5) ^ (key2X_ >> 17) ^ (key2X_ >> 18) ^
               (key2X_ >> 31)) & 0xFFull) + (key2X_ << 8);
    key2Y_ = (((key2Y_ >> 5) ^ (key2Y_ >> 23) ^ (key2Y_ >> 18) ^
               (key2Y_ >> 31)) & 0xFFull) + (key2Y_ << 8);
    key2X_ &= kKey2Mask;
    key2Y_ &= kKey2Mask;
    return static_cast<std::uint8_t>((key2X_ ^ key2Y_) & 0xFFu);
}

void GameCardController::resetCartridgeState() noexcept {
    cancelActiveTransfer();
    deselectBackup();
    spiSelected_ = false;
    phase_ = Phase::Unencrypted;
    key1Available_ = false;
    resetKey2State();
    if (cartridge_ != nullptr) {
        cartridge_->reset();
        if (BackupMemory* backup = cartridge_->backupMemory()) {
            backup->reset();
        }
    }
}

void GameCardController::reset() noexcept {
    for (unsigned slot = 0u; slot < kSlotCount; ++slot) {
        resetSlotRegisters(slots_[slot]);
    }
    transfer_ = Transfer{};
    exmemCntArm9_ = kExmemCntResetValue;
    exmemCntArm7_ = kExmemCntResetValue;
    currentCycle_ = 0u;
    resetCartridgeState();
}

void GameCardController::setupDirectBoot() noexcept {
    cancelActiveTransfer();
    key1Available_ = false;
    resetKey2State();
    phase_ = Phase::Key2;
}

void GameCardController::attachIrq(IrqCallback callback, void* context) noexcept {
    irqCallback_ = callback;
    irqContext_ = context;
}

void GameCardController::raiseIrq(unsigned slot, unsigned bit) noexcept {
    if (irqCallback_ != nullptr) {
        irqCallback_(irqContext_, slot, bit);
    }
}

bool GameCardController::loadKeyTable(const std::uint8_t* data,
                                      std::size_t size) noexcept {
    if (data == nullptr || size != kKeyTableSize) {
        return false;
    }
    for (std::size_t i = 0u; i < keyTable_.size(); ++i) {
        keyTable_[i] = loadLe32(data + i * 4u);
    }
    keyTableLoaded_ = true;
    return true;
}

void GameCardController::clearKeyTable() noexcept {
    for (std::size_t i = 0u; i < keyTable_.size(); ++i) {
        keyTable_[i] = 0u;
        key1Schedule_[i] = 0u;
    }
    keyTableLoaded_ = false;
    key1Available_ = false;
}

bool GameCardController::decryptSecureArea(std::uint8_t* secureArea,
                                         std::size_t size,
                                         std::uint32_t gameCode) noexcept {
    constexpr std::size_t kEncryptedSize = 0x800u;
    if (secureArea == nullptr || size < kEncryptedSize) {
        return false;
    }
    static constexpr std::uint8_t kPlainId[8] = {
        'e', 'n', 'c', 'r', 'y', 'O', 'b', 'j'};
    static constexpr std::uint8_t kDestroyedId[8] = {
        0xFFu, 0xDEu, 0xFFu, 0xE7u, 0xFFu, 0xDEu, 0xFFu, 0xE7u};
    if (std::memcmp(secureArea, kPlainId, sizeof(kPlainId)) == 0 ||
        std::memcmp(secureArea, kDestroyedId, sizeof(kDestroyedId)) == 0) {
        return true;
    }
    bool allZero = true;
    for (std::size_t i = 0u; i < 8u; ++i) {
        if (secureArea[i] != 0u) {
            allZero = false;
            break;
        }
    }
    if (allZero) {
        // Homebrew/devkit cartridges commonly leave the encrypted area zeroed.
        return true;
    }
    if (!keyTableLoaded_) {
        return false;
    }

    // Work on a copy so a failed ID check leaves the caller's bytes intact.
    std::array<std::uint8_t, kEncryptedSize> work{};
    std::memcpy(work.data(), secureArea, kEncryptedSize);

    // Save the live KEY1 command schedule; the direct-boot schedule is
    // independent of an active KEY1 transfer.
    const std::array<std::uint32_t, 0x412> savedSchedule = key1Schedule_;

    // Level 2 schedule: decrypt the first 8-byte block and verify the ID.
    key1Schedule_ = keyTable_;
    std::uint32_t keycode[3] = {gameCode, gameCode / 2u, gameCode * 2u};
    key1ApplyKeycode(keycode, 2u);
    key1ApplyKeycode(keycode, 2u);
    {
        std::uint32_t words[2] = {loadLe32(work.data()),
                                  loadLe32(work.data() + 4u)};
        key1DecryptBlock(words);
        storeLe32(work.data(), words[0]);
        storeLe32(work.data() + 4u, words[1]);
    }
    if (std::memcmp(work.data(), kPlainId, sizeof(kPlainId)) != 0) {
        key1Schedule_ = savedSchedule;
        return false;
    }

    // Level 3 schedule: third ApplyKeycode after swapping the shifted
    // keycode words, then decrypt the remaining 0x7F8 bytes.
    keycode[1] *= 2u;
    keycode[2] /= 2u;
    key1ApplyKeycode(keycode, 2u);
    for (std::size_t offset = 8u; offset < kEncryptedSize; offset += 8u) {
        std::uint32_t words[2] = {loadLe32(work.data() + offset),
                                  loadLe32(work.data() + offset + 4u)};
        key1DecryptBlock(words);
        storeLe32(work.data() + offset, words[0]);
        storeLe32(work.data() + offset + 4u, words[1]);
    }

    // BIOS overwrites only the verified ID with E7FFDEFFh twice.
    storeLe32(work.data(), 0xE7FFDEFFu);
    storeLe32(work.data() + 4u, 0xE7FFDEFFu);
    std::memcpy(secureArea, work.data(), kEncryptedSize);
    key1Schedule_ = savedSchedule;
    return true;
}

void GameCardController::mount(Cartridge* cartridge) noexcept {
    if (cartridge == nullptr) {
        unmount();
        return;
    }
    for (unsigned slot = 0u; slot < kSlotCount; ++slot) {
        cancelSpi(slot);
    }
    // Reset and deselect whatever was previously mounted before replacing it,
    // then reset the new cartridge's protocol state and backup chip.
    resetCartridgeState();
    cartridge_ = cartridge;
    resetCartridgeState();
    raiseIrq(kArm9Slot, kIreqMcIrqBit);
    raiseIrq(kArm7Slot, kIreqMcIrqBit);
}

bool GameCardController::mountRom(const std::uint8_t* data,
                                  std::size_t size) noexcept {
    if (data == nullptr || size == 0u ||
        size > 0xFFFFFFFFu) {
        return false;
    }
    romView_.setImage(data, size);
    mount(&romView_);
    return true;
}

void GameCardController::unmount() noexcept {
    for (unsigned slot = 0u; slot < kSlotCount; ++slot) {
        cancelSpi(slot);
    }
    resetCartridgeState();
    cartridge_ = nullptr;
    romView_.clear();
    raiseIrq(kArm9Slot, kIreqMcIrqBit);
    raiseIrq(kArm7Slot, kIreqMcIrqBit);
}

void GameCardController::cancelActiveTransfer() noexcept {
    if (transfer_.active) {
        const unsigned owner = transfer_.owner;
        if (validSlot(owner)) {
            slots_[owner].fifoCount = 0u;
            slots_[owner].fifoHead = 0u;
        }
    }
    transfer_ = Transfer{};
}

void GameCardController::deselectBackup() noexcept {
    if (spiSelected_ && cartridge_ != nullptr) {
        if (BackupMemory* backup = cartridge_->backupMemory()) {
            backup->setChipSelect(false);
        }
    }
    spiSelected_ = false;
}

void GameCardController::cancelSpi(unsigned slot) noexcept {
    if (!validSlot(slot)) {
        return;
    }
    Slot& s = slots_[slot];
    if (s.spiBusy) {
        s.spiBusy = false;
        if (spiSelected_) {
            deselectBackup();
        }
    }
}

void GameCardController::tick(std::uint64_t cycle) noexcept {
    currentCycle_ = cycle;

    if (cartridge_ != nullptr) {
        if (BackupMemory* backup = cartridge_->backupMemory()) {
            backup->tick(cycle);
        }
    }

    for (unsigned slot = 0u; slot < kSlotCount; ++slot) {
        Slot& s = slots_[slot];
        if (s.spiBusy && cycle >= s.spiBusyUntil) {
            finishSpi(slot);
        }
    }

    tickTransfer(cycle);
}

void GameCardController::finishSpi(unsigned slot) noexcept {
    Slot& s = slots_[slot];
    s.spiBusy = false;
    std::uint8_t received = 0xFFu;
    if (cartridge_ != nullptr) {
        if (BackupMemory* backup = cartridge_->backupMemory()) {
            if (!spiSelected_) {
                backup->setChipSelect(true);
                spiSelected_ = true;
            }
            received = backup->transfer(s.spiData);
            if ((s.auxSpiCnt & 0x0040u) == 0u) {
                backup->setChipSelect(false);
                spiSelected_ = false;
            }
        }
    }
    s.spiData = received;
}

std::uint16_t GameCardController::readExmemCnt(unsigned slot) const noexcept {
    if (slot == kArm9Slot) {
        return exmemCntArm9_;
    }
    if (slot == kArm7Slot) {
        return exmemCntArm7_;
    }
    return 0u;
}

bool GameCardController::slotOwnsCard(unsigned slot) const noexcept {
    if (!validSlot(slot)) {
        return false;
    }
    const bool arm7Owns = (exmemCntArm9_ & 0x0800u) != 0u;
    return slot == kArm9Slot ? !arm7Owns : arm7Owns;
}

void GameCardController::writeExmemCnt(unsigned slot,
                                       std::uint16_t value) noexcept {
    if (slot == kArm9Slot) {
        const std::uint16_t oldValue = exmemCntArm9_;
        const std::uint16_t shared = static_cast<std::uint16_t>(
            (value & kExmemCntArm9WriteMask) | kExmemCntResetValue);
        exmemCntArm9_ = static_cast<std::uint16_t>(
            (shared & kExmemCntSharedMask) |
            (shared & kExmemCntLocalMask));
        exmemCntArm7_ = static_cast<std::uint16_t>(
            (exmemCntArm7_ & kExmemCntLocalMask) |
            (exmemCntArm9_ & kExmemCntSharedMask));
        if (((oldValue ^ exmemCntArm9_) & 0x0800u) != 0u) {
            onOwnerChanged();
        }
    } else if (slot == kArm7Slot) {
        exmemCntArm7_ = static_cast<std::uint16_t>(
            (exmemCntArm7_ & kExmemCntSharedMask) | (value & kExmemCntLocalMask));
    }
}

void GameCardController::onOwnerChanged() noexcept {
    cancelActiveTransfer();
    for (unsigned slot = 0u; slot < kSlotCount; ++slot) {
        cancelSpi(slot);
    }
    // Release any chip select held between bytes as well as any selection
    // tied to a cancelled in-progress byte.
    deselectBackup();
}

std::uint16_t GameCardController::readAuxSpiCnt(unsigned slot) const noexcept {
    if (!validSlot(slot)) {
        return 0u;
    }
    return static_cast<std::uint16_t>(slots_[slot].auxSpiCnt |
                                      (slots_[slot].spiBusy ? 0x0080u : 0u));
}

void GameCardController::writeAuxSpiCnt(unsigned slot,
                                        std::uint16_t value) noexcept {
    if (!validSlot(slot)) {
        return;
    }
    Slot& s = slots_[slot];
    const std::uint16_t stored =
        static_cast<std::uint16_t>(value & kAuxSpiCntWriteMask);
    s.auxSpiCnt = stored;
    // Disabling the slot or leaving SPI mode cancels an SPI transfer and
    // releases a chip select held from an earlier transfer. Only the CPU
    // that currently owns the card can affect the shared bus.
    if (slotOwnsCard(slot)) {
        if ((stored & 0x8000u) == 0u || (stored & 0x2000u) == 0u) {
            s.spiBusy = false;
            if (spiSelected_) {
                deselectBackup();
            }
        } else if (!s.spiBusy && (stored & 0x0040u) == 0u &&
                   spiSelected_) {
            // Clearing CS hold while no byte is in progress releases the
            // device immediately; an in-progress byte releases it on
            // completion in finishSpi().
            deselectBackup();
        }
    }
}

std::uint8_t GameCardController::readAuxSpiData(unsigned slot) const noexcept {
    if (!validSlot(slot)) {
        return 0u;
    }
    return slots_[slot].spiData;
}

void GameCardController::writeAuxSpiData(unsigned slot,
                                         std::uint8_t value) noexcept {
    if (!validSlot(slot)) {
        return;
    }
    if (!slotOwnsCard(slot)) {
        return;
    }
    Slot& s = slots_[slot];
    const bool enabled = (s.auxSpiCnt & 0x8000u) != 0u;
    const bool spiMode = (s.auxSpiCnt & 0x2000u) != 0u;
    if (!enabled || !spiMode || s.spiBusy) {
        return;
    }
    s.spiData = value;
    s.spiBusy = true;
    const std::uint64_t duration =
        static_cast<std::uint64_t>(64u) << (s.auxSpiCnt & 3u);
    s.spiBusyUntil = currentCycle_ + duration;
}

std::uint32_t GameCardController::readRomCtrl(unsigned slot) const noexcept {
    if (!validSlot(slot)) {
        return 0u;
    }
    const Slot& s = slots_[slot];
    std::uint32_t value = s.romCtrl;
    if (transfer_.active && transfer_.owner == slot && slotOwnsCard(slot)) {
        value |= (1u << 31);
        if (!transfer_.writeTransfer && transfer_.totalWords != 0u &&
            s.fifoCount != 0u) {
            value |= (1u << 23);
        }
    }
    return value;
}

void GameCardController::writeRomCtrl(unsigned slot,
                                      std::uint32_t value) noexcept {
    if (!validSlot(slot)) {
        return;
    }
    Slot& s = slots_[slot];
    const std::uint32_t masked = value & kRomCtrlWriteMask;
    s.romCtrl = (s.romCtrl & ~kRomCtrlWriteMask) | masked;

    // Bit 29 (RESB release) is sticky once set until a controller reset.
    if ((value & (1u << 29)) != 0u) {
        s.resetReleased = true;
    }
    if (s.resetReleased) {
        s.romCtrl |= (1u << 29);
    }

    // Bit 15 applies this CPU's seed registers to the shared KEY2 state; it
    // is write-only and is never stored in ROMCTRL.
    if ((value & (1u << 15)) != 0u && slotOwnsCard(slot)) {
        applyKey2SeedFromSlot(slot);
    }

    if ((value & (1u << 31)) != 0u && !transfer_.active) {
        tryStartTransfer(slot);
    }
}

std::uint8_t GameCardController::readCommand(unsigned slot,
                                             unsigned index) const noexcept {
    (void)slot;
    (void)index;
    return 0u;
}

void GameCardController::writeCommand(unsigned slot, unsigned index,
                                      std::uint8_t value) noexcept {
    if (!validSlot(slot) || index >= 8u) {
        return;
    }
    slots_[slot].command[index] = value;
}

std::uint32_t GameCardController::readSeedLow(unsigned slot,
                                              unsigned seedIndex) const noexcept {
    if (!validSlot(slot) || seedIndex >= 2u) {
        return 0u;
    }
    return slots_[slot].seedLow[seedIndex];
}

void GameCardController::writeSeedLow(unsigned slot, unsigned seedIndex,
                                      std::uint32_t value) noexcept {
    if (!validSlot(slot) || seedIndex >= 2u) {
        return;
    }
    slots_[slot].seedLow[seedIndex] = value;
}

std::uint16_t GameCardController::readSeedHigh(unsigned slot,
                                               unsigned seedIndex) const noexcept {
    if (!validSlot(slot) || seedIndex >= 2u) {
        return 0u;
    }
    return static_cast<std::uint16_t>(slots_[slot].seedHigh[seedIndex] & 0x7Fu);
}

void GameCardController::writeSeedHigh(unsigned slot, unsigned seedIndex,
                                       std::uint16_t value) noexcept {
    if (!validSlot(slot) || seedIndex >= 2u) {
        return;
    }
    slots_[slot].seedHigh[seedIndex] =
        static_cast<std::uint16_t>(value & 0x7Fu);
}

std::uint32_t GameCardController::readData(unsigned slot) noexcept {
    if (!validSlot(slot) || !slotOwnsCard(slot)) {
        return 0xFFFFFFFFu;
    }
    Slot& s = slots_[slot];
    if (!transfer_.active || transfer_.owner != slot ||
        transfer_.writeTransfer || s.fifoCount == 0u) {
        return 0xFFFFFFFFu;
    }
    const std::uint32_t value = s.fifo[s.fifoHead];
    s.fifoHead = (s.fifoHead + 1u) % 2u;
    --s.fifoCount;
    if (transfer_.totalWords != 0u &&
        transfer_.wordsProduced >= transfer_.totalWords &&
        s.fifoCount == 0u) {
        completeTransfer();
    }
    return value;
}

void GameCardController::writeData(unsigned slot, std::uint32_t value) noexcept {
    (void)slot;
    (void)value;
}

bool GameCardController::dataReady(unsigned slot) const noexcept {
    if (!validSlot(slot) || !slotOwnsCard(slot)) {
        return false;
    }
    return transfer_.active && transfer_.owner == slot &&
           !transfer_.writeTransfer && transfer_.totalWords != 0u &&
           slots_[slot].fifoCount != 0u;
}

bool GameCardController::spiBusy(unsigned slot) const noexcept {
    if (!validSlot(slot)) {
        return false;
    }
    return slots_[slot].spiBusy;
}

void GameCardController::tryStartTransfer(unsigned slot) noexcept {
    if (!validSlot(slot) || transfer_.active || !slotOwnsCard(slot)) {
        return;
    }
    Slot& s = slots_[slot];
    const bool enabled = (s.auxSpiCnt & 0x8000u) != 0u;
    const bool spiMode = (s.auxSpiCnt & 0x2000u) != 0u;
    if (!enabled || spiMode || !s.resetReleased) {
        return;
    }

    const std::uint32_t romCtrl = s.romCtrl;
    const bool writeTransfer = (romCtrl & (1u << 30)) != 0u;
    const std::uint32_t blockSize = (romCtrl >> 24) & 7u;
    std::uint32_t length = 0u;
    if (blockSize >= 1u && blockSize <= 6u) {
        length = 0x100u << blockSize;
    } else if (blockSize == 7u) {
        length = 4u;
    }

    Transfer t{};
    t.active = true;
    t.owner = slot;
    t.writeTransfer = writeTransfer;
    t.byteClock = ((romCtrl & (1u << 27)) != 0u) ? 8u : 5u;
    const std::uint32_t gap1 = romCtrl & 0x1FFFu;
    t.gap2 = (romCtrl >> 16) & 0x3Fu;
    t.cmdDelay = 8u + gap1 + (length != 0u ? t.gap2 : 0u);
    t.startCycle = currentCycle_;
    t.totalWords = writeTransfer ? 0u : (length / 4u);
    t.wordsProduced = 0u;
    t.payloadPos = 0u;
    t.endCycle = t.startCycle +
                 static_cast<std::uint64_t>(t.byteClock) * t.cmdDelay;
    if (t.totalWords != 0u) {
        t.nextWordCycle =
            t.startCycle +
            static_cast<std::uint64_t>(t.byteClock) * (t.cmdDelay + 4u);
    }

    s.fifoCount = 0u;
    s.fifoHead = 0u;
    transfer_ = t;

    if (writeTransfer) {
        // WR=1 (FLASH/NAND writes) is not supported. Complete
        // deterministically with no data and no command-side effect.
        transfer_.kind = ResponseKind::RawZeros;
        return;
    }

    decodeCommand(slot);
}

void GameCardController::decodeCommand(unsigned slot) noexcept {
    Transfer& t = transfer_;
    const Slot& s = slots_[slot];

    if (cartridge_ == nullptr) {
        t.kind = ResponseKind::HighZ;
        return;
    }

    // Copy the 8 command bytes into local variables; key2/key1 decoding never
    // mutates the CPU-visible command registers.
    std::array<std::uint8_t, 8> cmd = s.command;
    t.kind = ResponseKind::HighZ;

    switch (phase_) {
    case Phase::Unencrypted: {
        const std::uint8_t op = cmd[0];
        if (op == 0x9Fu) {
            t.kind = ResponseKind::HighZ;
        } else if (op == 0x00u) {
            t.kind = ResponseKind::Header;
            t.headerAddr = (static_cast<std::uint32_t>(cmd[1]) << 24) |
                           (static_cast<std::uint32_t>(cmd[2]) << 16) |
                           (static_cast<std::uint32_t>(cmd[3]) << 8) |
                           static_cast<std::uint32_t>(cmd[4]);
        } else if (op == 0x90u) {
            t.kind = ResponseKind::ChipIdRaw;
        } else if (op == 0x3Cu) {
            if (keyTableLoaded_) {
                const std::uint32_t idcode =
                    static_cast<std::uint32_t>(cartridge_->readByte(0x0Cu)) |
                    (static_cast<std::uint32_t>(cartridge_->readByte(0x0Du)) << 8) |
                    (static_cast<std::uint32_t>(cartridge_->readByte(0x0Eu)) << 16) |
                    (static_cast<std::uint32_t>(cartridge_->readByte(0x0Fu)) << 24);
                buildKey1Schedule(idcode);
                key1Available_ = true;
            } else {
                key1Available_ = false;
            }
            phase_ = Phase::Key1;
            t.kind = ResponseKind::HighZ;
        } else {
            // 3D (DSi unlock), 3E (3DS 16-byte commands), A0 (3DS encryption
            // type), debug reads and unknown opcodes are unsupported.
            t.kind = ResponseKind::HighZ;
        }
        return;
    }
    case Phase::Key1: {
        // All KEY1 encrypted commands begin with a 0x910-byte dummy stream
        // that is generated using the current KEY2 stream state.
        t.dummyTotal = kKey1DummyBytes;
        t.dummyProduced = 0u;
        t.kind = ResponseKind::Key1Key2Zeros;
        if (!key1Available_) {
            return;
        }
        const std::array<std::uint8_t, 8> plain = key1DecryptCommand(cmd);
        const std::uint8_t op = plain[0] & 0xF0u;
        if (op == 0x40u) {
            t.kind = ResponseKind::Key1Key2Init;
            t.applyPhaseAfterDummy = true;
            t.pendingPhase = Phase::Key2;
            t.applySeedAfterDummy = true;
            const std::uint32_t mmm =
                (static_cast<std::uint32_t>(plain[2] & 0x0Fu) << 8) |
                static_cast<std::uint32_t>(plain[3]);
            const std::uint32_t nnn =
                (static_cast<std::uint32_t>(plain[4]) << 4) |
                (static_cast<std::uint32_t>(plain[5]) >> 4);
            const std::uint32_t mmmnnn = (mmm << 12) | nnn;
            const std::uint8_t seedByte = static_cast<std::uint8_t>(
                kSeedBytes[cartridge_->readByte(0x13u) & 0x07u]);
            const std::uint64_t seed0 =
                (static_cast<std::uint64_t>(mmmnnn) << 15) + 0x6000ull + seedByte;
            t.pendingSeed0 = seed0 & kKey2Mask;
            t.pendingSeed1 = kKey2ResetSeed1;
        } else if (op == 0x10u) {
            t.kind = ResponseKind::Key1ChipId;
        } else if (op == 0x20u) {
            t.kind = ResponseKind::Key1SecureBlock;
            t.secureBlock = ((static_cast<std::uint32_t>(plain[0] & 0x0Fu) << 12) |
                             (static_cast<std::uint32_t>(plain[1]) << 4) |
                             (static_cast<std::uint32_t>(plain[2]) >> 4)) &
                            0xFFFFu;
        } else if (op == 0x60u) {
            t.kind = ResponseKind::Key1RawZeros;
            t.applyPhaseAfterDummy = true;
            t.pendingPhase = Phase::Key2Disabled;
        } else if (op == 0xA0u) {
            t.kind = ResponseKind::Key1Key2Zeros;
            t.applyPhaseAfterDummy = true;
            t.pendingPhase = Phase::Key2;
        } else {
            // Any other KEY1 opcode returns the dummy stream followed by an
            // endless KEY2-encrypted zero stream and stays in KEY1 mode.
            t.kind = ResponseKind::Key1Key2Zeros;
        }
        return;
    }
    case Phase::Key2:
    case Phase::Key2Stuck: {
        // In KEY2 command mode the command bytes themselves consume 8 bytes
        // of the KEY2 stream. With bit22 set the CPU writes plaintext and the
        // hardware encrypts it; with bit22 clear the CPU must write the
        // already-encrypted bytes, which are XORed here to decode.
        const bool encryptCmd = (s.romCtrl & (1u << 22)) != 0u;
        std::array<std::uint8_t, 8> decoded = cmd;
        if (phase_ == Phase::Key2) {
            for (unsigned i = 0u; i < 8u; ++i) {
                const std::uint8_t keyByte = key2Step();
                if (!encryptCmd) {
                    decoded[i] = static_cast<std::uint8_t>(decoded[i] ^ keyByte);
                }
            }
        }
        if (phase_ == Phase::Key2Stuck) {
            t.kind = ResponseKind::Key2Zeros;
            return;
        }
        if (decoded[0] == 0xB7u) {
            t.kind = ResponseKind::Key2Data;
            t.dataAddr = (static_cast<std::uint32_t>(decoded[1]) << 24) |
                         (static_cast<std::uint32_t>(decoded[2]) << 16) |
                         (static_cast<std::uint32_t>(decoded[3]) << 8) |
                         static_cast<std::uint32_t>(decoded[4]);
        } else if (decoded[0] == 0xB8u) {
            t.kind = ResponseKind::Key2ChipId;
        } else {
            // Invalid KEY2 command: return an endless KEY2-encrypted zero
            // stream and stop accepting normal KEY2 commands.
            t.kind = ResponseKind::Key2Zeros;
            phase_ = Phase::Key2Stuck;
        }
        return;
    }
    case Phase::Key2Disabled:
        t.kind = ResponseKind::RawZeros;
        return;
    }
    t.kind = ResponseKind::HighZ;
}

std::uint8_t GameCardController::emitKey2(std::uint8_t plain) noexcept {
    const std::uint8_t keyByte = key2Step();
    const unsigned owner =
        validSlot(transfer_.owner) ? transfer_.owner : kArm9Slot;
    const bool decryptData =
        (slots_[owner].romCtrl & (1u << 13)) != 0u;
    if (decryptData) {
        return plain;
    }
    return static_cast<std::uint8_t>(plain ^ keyByte);
}

std::uint8_t GameCardController::romByte(std::uint32_t address) const noexcept {
    if (cartridge_ == nullptr || address >= cartridge_->size()) {
        return 0xFFu;
    }
    return cartridge_->readByte(address);
}

std::uint32_t GameCardController::chipId() const noexcept {
    if (cartridge_ == nullptr) {
        return 0xFFFFFFFFu;
    }
    return cartridge_->chipId();
}

std::uint32_t GameCardController::mappedDataAddress(
    std::uint32_t rawAddress) const noexcept {
    std::uint32_t address = rawAddress;
    if (address < 0x8000u) {
        address = 0x8000u + (address & 0x1FFu);
    }
    if (cartridge_ != nullptr) {
        const std::uint32_t size = cartridge_->size();
        if (isPowerOfTwo(size)) {
            address &= (size - 1u);
        }
    }
    return address;
}

std::uint8_t GameCardController::nextResponseByte() noexcept {
    Transfer& t = transfer_;

    if (t.dummyProduced < t.dummyTotal) {
        std::uint8_t out = 0u;
        if (t.dummyProduced == 0u) {
            (void)key2Step();  // The HIGH-Z byte still clocks the KEY2 stream.
            out = 0xFFu;
        } else {
            out = key2Step();
        }
        ++t.dummyProduced;
        if (t.dummyProduced == t.dummyTotal) {
            if (t.applyPhaseAfterDummy) {
                phase_ = t.pendingPhase;
            }
            if (t.applySeedAfterDummy) {
                applyKey2Seeds(t.pendingSeed0, t.pendingSeed1);
                t.applySeedAfterDummy = false;
            }
            t.applyPhaseAfterDummy = false;
        }
        return out;
    }

    const std::uint32_t pos = t.payloadPos++;
    switch (t.kind) {
    case ResponseKind::HighZ:
        return 0xFFu;
    case ResponseKind::Header: {
        const std::uint32_t index = (t.headerAddr + pos) & 0xFFFu;
        return romByte(index);
    }
    case ResponseKind::ChipIdRaw: {
        const std::uint32_t id = chipId();
        return static_cast<std::uint8_t>((id >> ((pos & 3u) * 8u)) & 0xFFu);
    }
    case ResponseKind::Key1ChipId:
    case ResponseKind::Key2ChipId: {
        const std::uint32_t id = chipId();
        const std::uint8_t plain =
            static_cast<std::uint8_t>((id >> ((pos & 3u) * 8u)) & 0xFFu);
        return emitKey2(plain);
    }
    case ResponseKind::Key1SecureBlock: {
        const std::uint32_t id = chipId();
        std::uint8_t plain = 0u;
        if ((id & 0x80000000u) != 0u) {
            const std::uint32_t period = 0x200u + 0x18u;
            const std::uint32_t total = period * 8u;
            const std::uint32_t p = pos % total;
            const std::uint32_t chunk = p / period;
            const std::uint32_t offset = p % period;
            if (offset < 0x200u) {
                plain = romByte((t.secureBlock << 12) + chunk * 0x200u + offset);
            }
        } else {
            const std::uint32_t total = 0x1000u + 0x18u;
            const std::uint32_t p = pos % total;
            if (p < 0x1000u) {
                plain = romByte((t.secureBlock << 12) + p);
            }
        }
        return emitKey2(plain);
    }
    case ResponseKind::Key1Key2Init:
    case ResponseKind::Key1Key2Zeros:
    case ResponseKind::Key2Zeros:
        return emitKey2(0u);
    case ResponseKind::Key1RawZeros:
    case ResponseKind::RawZeros:
        return 0u;
    case ResponseKind::Key2Data: {
        const std::uint32_t mapped = mappedDataAddress(t.dataAddr);
        const std::uint32_t blockBase = mapped & ~0xFFFu;
        const std::uint32_t offset = (mapped + pos) & 0xFFFu;
        std::uint32_t address = blockBase | offset;
        if (cartridge_ != nullptr) {
            const std::uint32_t size = cartridge_->size();
            if (isPowerOfTwo(size)) {
                address &= (size - 1u);
            }
        }
        return emitKey2(romByte(address));
    }
    }
    return 0xFFu;
}

void GameCardController::tickTransfer(std::uint64_t cycle) noexcept {
    Transfer& t = transfer_;
    if (!t.active) {
        return;
    }
    if (t.totalWords == 0u) {
        if (cycle >= t.endCycle) {
            completeTransfer();
        }
        return;
    }

    Slot& s = slots_[t.owner];
    while (t.wordsProduced < t.totalWords && s.fifoCount < 2u &&
           cycle >= t.nextWordCycle) {
        std::uint32_t word = 0u;
        for (unsigned b = 0u; b < 4u; ++b) {
            word |= static_cast<std::uint32_t>(nextResponseByte()) << (b * 8u);
        }
        const unsigned tail = (s.fifoHead + s.fifoCount) % 2u;
        s.fifo[tail] = word;
        ++s.fifoCount;
        ++t.wordsProduced;
        if (t.wordsProduced < t.totalWords) {
            const std::uint32_t nextBytePos = t.wordsProduced * 4u;
            const std::uint32_t extra =
                ((nextBytePos & 0x1FFu) == 0u) ? t.gap2 : 0u;
            t.nextWordCycle +=
                static_cast<std::uint64_t>(t.byteClock) * (4u + extra);
        }
    }
}

void GameCardController::completeTransfer() noexcept {
    if (!transfer_.active) {
        return;
    }
    const unsigned owner = transfer_.owner;
    transfer_ = Transfer{};
    if (validSlot(owner)) {
        slots_[owner].fifoCount = 0u;
        slots_[owner].fifoHead = 0u;
        if ((slots_[owner].auxSpiCnt & 0x4000u) != 0u) {
            raiseIrq(owner, kTransferIrqBit);
        }
    }
}

void GameCardController::buildKey1Schedule(std::uint32_t idcode) noexcept {
    key1Schedule_ = keyTable_;
    std::uint32_t keycode[3] = {idcode, idcode / 2u, idcode * 2u};
    key1ApplyKeycode(keycode, 2u);
    key1ApplyKeycode(keycode, 2u);
}

void GameCardController::key1EncryptBlock(std::uint32_t words[2]) const noexcept {
    std::uint32_t y = words[0];
    std::uint32_t x = words[1];
    for (unsigned i = 0u; i <= 0xFu; ++i) {
        const std::uint32_t z = key1Schedule_[i] ^ x;
        std::uint32_t nx =
            key1Schedule_[0x012u + ((z >> 24) & 0xFFu)];
        nx += key1Schedule_[0x112u + ((z >> 16) & 0xFFu)];
        nx ^= key1Schedule_[0x212u + ((z >> 8) & 0xFFu)];
        nx += key1Schedule_[0x312u + (z & 0xFFu)];
        nx ^= y;
        y = z;
        x = nx;
    }
    words[0] = x ^ key1Schedule_[0x10u];
    words[1] = y ^ key1Schedule_[0x11u];
}

void GameCardController::key1DecryptBlock(std::uint32_t words[2]) const noexcept {
    std::uint32_t y = words[0];
    std::uint32_t x = words[1];
    for (int i = 0x11; i >= 0x2; --i) {
        const std::uint32_t z = key1Schedule_[static_cast<unsigned>(i)] ^ x;
        std::uint32_t nx =
            key1Schedule_[0x012u + ((z >> 24) & 0xFFu)];
        nx += key1Schedule_[0x112u + ((z >> 16) & 0xFFu)];
        nx ^= key1Schedule_[0x212u + ((z >> 8) & 0xFFu)];
        nx += key1Schedule_[0x312u + (z & 0xFFu)];
        nx ^= y;
        y = z;
        x = nx;
    }
    words[0] = x ^ key1Schedule_[0x1u];
    words[1] = y ^ key1Schedule_[0x0u];
}

void GameCardController::key1ApplyKeycode(std::uint32_t keycode[3],
                                          unsigned moduloWords) noexcept {
    key1EncryptBlock(&keycode[1]);
    key1EncryptBlock(&keycode[0]);
    for (unsigned i = 0u; i < 0x12u; ++i) {
        key1Schedule_[i] ^= byteSwap32(keycode[i % moduloWords]);
    }
    std::uint32_t scratch[2] = {0u, 0u};
    for (unsigned block = 0u; block < (0x1048u / 8u); ++block) {
        key1EncryptBlock(scratch);
        key1Schedule_[block * 2u] = scratch[1];
        key1Schedule_[block * 2u + 1u] = scratch[0];
    }
}

std::array<std::uint8_t, 8> GameCardController::key1DecryptCommand(
    const std::array<std::uint8_t, 8>& command) const noexcept {
    // Command byte 0 is transmitted first and is the most significant byte
    // of the 64-bit block expected by decrypt_64bit (little-endian words in
    // memory: words[0] = low 32 bits, words[1] = high 32 bits).
    std::uint32_t words[2];
    words[0] = static_cast<std::uint32_t>(command[7]) |
               (static_cast<std::uint32_t>(command[6]) << 8) |
               (static_cast<std::uint32_t>(command[5]) << 16) |
               (static_cast<std::uint32_t>(command[4]) << 24);
    words[1] = static_cast<std::uint32_t>(command[3]) |
               (static_cast<std::uint32_t>(command[2]) << 8) |
               (static_cast<std::uint32_t>(command[1]) << 16) |
               (static_cast<std::uint32_t>(command[0]) << 24);
    key1DecryptBlock(words);
    std::array<std::uint8_t, 8> plain{};
    plain[0] = static_cast<std::uint8_t>((words[1] >> 24) & 0xFFu);
    plain[1] = static_cast<std::uint8_t>((words[1] >> 16) & 0xFFu);
    plain[2] = static_cast<std::uint8_t>((words[1] >> 8) & 0xFFu);
    plain[3] = static_cast<std::uint8_t>(words[1] & 0xFFu);
    plain[4] = static_cast<std::uint8_t>((words[0] >> 24) & 0xFFu);
    plain[5] = static_cast<std::uint8_t>((words[0] >> 16) & 0xFFu);
    plain[6] = static_cast<std::uint8_t>((words[0] >> 8) & 0xFFu);
    plain[7] = static_cast<std::uint8_t>(words[0] & 0xFFu);
    return plain;
}

}  // namespace duet::cart
