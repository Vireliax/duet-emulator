#include "duet/cart/backup_chip.h"

namespace duet::cart {

namespace {

constexpr std::uint32_t kMaxSaveSize = 16u * 1024u * 1024u;

bool isPowerOfTwo(std::uint32_t value) noexcept {
    return value != 0u && (value & (value - 1u)) == 0u;
}

std::uint32_t clampSaveSize(std::uint32_t requested) noexcept {
    if (requested == 0u) {
        return 1u;
    }
    return requested > kMaxSaveSize ? kMaxSaveSize : requested;
}

}  // namespace

SaveChipBase::SaveChipBase(std::uint32_t sizeBytes,
                           std::uint8_t powerOnFill) noexcept
    : data_(clampSaveSize(sizeBytes), powerOnFill) {}

void SaveChipBase::reset() noexcept {
    selected_ = false;
    haveTick_ = false;
    lastTickCycle_ = 0u;
    busyCycles_ = 0u;
    resetState();
}

void SaveChipBase::setChipSelect(bool selected) noexcept {
    if (selected == selected_) {
        return;
    }
    if (selected) {
        selected_ = true;
        onSelect();
    } else {
        onDeselect();
        selected_ = false;
    }
}

std::uint8_t SaveChipBase::transfer(std::uint8_t out) noexcept {
    if (!selected_) {
        return 0xFFu;
    }
    return onTransfer(out);
}

void SaveChipBase::tick(std::uint64_t masterCycle) noexcept {
    if (!haveTick_) {
        lastTickCycle_ = masterCycle;
        haveTick_ = true;
        return;
    }
    if (masterCycle <= lastTickCycle_) {
        if (masterCycle < lastTickCycle_) {
            lastTickCycle_ = masterCycle;
        }
        return;
    }
    const std::uint64_t elapsed = masterCycle - lastTickCycle_;
    lastTickCycle_ = masterCycle;
    if (busyCycles_ <= elapsed) {
        busyCycles_ = 0u;
    } else {
        busyCycles_ -= elapsed;
    }
}

bool SaveChipBase::attachStorage(BackupStorage* storage,
                                 bool loadExisting) noexcept {
    if (storage == nullptr || !loadExisting) {
        storage_ = storage;
        lastStorageWriteOk_ = true;
        return true;
    }
    std::vector<std::uint8_t> candidate(data_.size(), 0xFFu);
    if (!storage->read(candidate.data(), candidate.size())) {
        // Failed loads are transactional: keep the previous storage and data
        // rather than leaving a failing storage attached.
        return false;
    }
    data_.swap(candidate);
    storage_ = storage;
    lastStorageWriteOk_ = true;
    return true;
}

bool SaveChipBase::loadData(const std::uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size != data_.size()) {
        return false;
    }
    for (std::size_t i = 0u; i < size; ++i) {
        data_[i] = data[i];
    }
    return true;
}

bool SaveChipBase::snapshot(std::uint8_t* destination, std::size_t size) const noexcept {
    if (destination == nullptr || size != data_.size()) {
        return false;
    }
    for (std::size_t i = 0u; i < data_.size(); ++i) {
        destination[i] = data_[i];
    }
    return true;
}

void SaveChipBase::finishSave(bool changed) noexcept {
    if (!changed) {
        return;
    }
    if (storage_ == nullptr) {
        lastStorageWriteOk_ = true;
        return;
    }
    lastStorageWriteOk_ = storage_->write(data_.data(), data_.size());
}

// --- EEPROM ---------------------------------------------------------------

EepromBackupMemory::EepromBackupMemory(std::uint32_t sizeBytes,
                                       std::uint32_t pageSize) noexcept
    : SaveChipBase(sizeBytes, 0xFFu) {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    if (size == 512u) {
        addressBytes_ = 0u;
        pageSize_ = pageSize == 0u ? 16u : pageSize;
    } else if (size <= 0x10000u) {
        addressBytes_ = 2u;
        const std::uint32_t defaultPage =
            size <= 8192u ? 32u : (size <= 32768u ? 64u : 128u);
        pageSize_ = pageSize == 0u ? defaultPage : pageSize;
    } else {
        addressBytes_ = 3u;
        pageSize_ = pageSize == 0u ? 128u : pageSize;
    }
    if (pageSize_ == 0u) {
        pageSize_ = 1u;
    }
    if (pageSize_ > size) {
        pageSize_ = size;
    }
}

void EepromBackupMemory::resetState() noexcept {
    finishSave(dirty_);
    dirty_ = false;
    state_ = State::Command;
    addressIndex_ = 0u;
    addressLength_ = 0u;
    address_ = 0u;
    writeBase_ = 0u;
    writeCount_ = 0u;
    wel_ = false;
    writeCommand_ = false;
    writePermitted_ = false;
    writePulse_ = false;
}

void EepromBackupMemory::onSelect() noexcept {
    state_ = State::Command;
    addressIndex_ = 0u;
    addressLength_ = 0u;
    address_ = 0u;
    writeBase_ = 0u;
    writeCount_ = 0u;
    writeCommand_ = false;
    writePermitted_ = false;
    writePulse_ = false;
}

void EepromBackupMemory::onDeselect() noexcept {
    if (writePulse_) {
        wel_ = false;
        beginBusy(kWriteCycleMasterCycles);
    }
    finishSave(dirty_);
    dirty_ = false;
    state_ = State::Command;
    addressIndex_ = 0u;
    writeCommand_ = false;
    writePermitted_ = false;
    writePulse_ = false;
    writeCount_ = 0u;
}

std::uint32_t EepromBackupMemory::mapAddress(std::uint32_t address) const noexcept {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    if (isPowerOfTwo(size)) {
        return address & (size - 1u);
    }
    return address < size ? address : size;
}

bool EepromBackupMemory::isProtected(std::uint32_t address) const noexcept {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    switch (wp_ & 3u) {
    case 1u: return address >= size - size / 4u;
    case 2u: return address >= size - size / 2u;
    case 3u: return true;
    default: return false;
    }
}

std::uint8_t EepromBackupMemory::status() const noexcept {
    std::uint8_t value = 0u;
    if (busy()) value |= 0x01u;
    if (wel_) value |= 0x02u;
    value |= static_cast<std::uint8_t>((wp_ & 3u) << 2);
    if (usesNineBitAddress()) {
        value |= 0xF0u;
    } else if (srwd_) {
        value |= 0x80u;
    }
    return value;
}

void EepromBackupMemory::startRead(std::uint32_t address) noexcept {
    address_ = address;
    state_ = State::ReadData;
}

void EepromBackupMemory::startWrite(std::uint32_t address) noexcept {
    writeCount_ = 0u;
    writeCommand_ = true;
    writePermitted_ = wel_ && address < data_.size();
    writeBase_ = address < data_.size() ? address - (address % pageSize_) : address;
    state_ = State::WriteData;
}

std::uint8_t EepromBackupMemory::onTransfer(std::uint8_t out) noexcept {
    switch (state_) {
    case State::Command: {
        if (busy()) {
            state_ = out == 0x05u ? State::StatusRead : State::Ignore;
            return 0xFFu;
        }
        switch (out) {
        case 0x06u:  // WREN
            wel_ = true;
            state_ = State::Ignore;
            break;
        case 0x04u:  // WRDI
            wel_ = false;
            state_ = State::Ignore;
            break;
        case 0x05u:  // RDSR
            state_ = State::StatusRead;
            break;
        case 0x01u:  // WRSR
            state_ = State::WriteStatus;
            break;
        case 0x9Fu:  // RDID (unsupported: FF bytes)
            state_ = State::IdRead;
            break;
        case 0x03u:
        case 0x0Bu:
            if (usesNineBitAddress()) {
                address_ = out == 0x0Bu ? 0x100u : 0x000u;
                addressLength_ = 1u;
                addressIndex_ = 0u;
                state_ = State::Address;
                writeCommand_ = false;
                return 0xFFu;
            }
            if (out == 0x03u) {
                address_ = 0u;
                addressLength_ = addressBytes_;
                addressIndex_ = 0u;
                writeCommand_ = false;
                state_ = State::Address;
                return 0xFFu;
            }
            state_ = State::Ignore;
            break;
        case 0x02u:
        case 0x0Au:
            if (usesNineBitAddress()) {
                address_ = out == 0x0Au ? 0x100u : 0x000u;
                addressLength_ = 1u;
                addressIndex_ = 0u;
                state_ = State::Address;
                writeCommand_ = true;
                return 0xFFu;
            }
            if (out == 0x02u) {
                address_ = 0u;
                addressLength_ = addressBytes_;
                addressIndex_ = 0u;
                state_ = State::Address;
                writeCommand_ = true;
                return 0xFFu;
            }
            state_ = State::Ignore;
            break;
        default:
            state_ = State::Ignore;
            break;
        }
        return 0xFFu;
    }
    case State::Address: {
        if (addressLength_ == 0u) {
            state_ = State::Ignore;
            return 0xFFu;
        }
        if (usesNineBitAddress()) {
            address_ |= static_cast<std::uint32_t>(out & 0xFFu);
        } else {
            address_ = (address_ << 8) | out;
        }
        ++addressIndex_;
        if (addressIndex_ < addressLength_) {
            return 0xFFu;
        }
        const std::uint32_t mapped = mapAddress(address_);
        if (writeCommand_) {
            startWrite(mapped);
        } else {
            startRead(mapped);
        }
        return 0xFFu;
    }
    case State::WriteStatus: {
        if (wel_) {
            wp_ = static_cast<std::uint8_t>((out >> 2) & 3u);
            if (!usesNineBitAddress()) {
                srwd_ = (out & 0x80u) != 0u;
            } else {
                srwd_ = false;
            }
            wel_ = false;
            writePulse_ = true;
            dirty_ = true;
        }
        state_ = State::Ignore;
        return 0xFFu;
    }
    case State::ReadData: {
        const std::uint32_t mapped = mapAddress(address_);
        std::uint8_t result = 0xFFu;
        if (mapped < data_.size()) {
            result = data_[mapped];
            ++address_;
        }
        return result;
    }
    case State::WriteData: {
        if (writePermitted_ && wel_) {
            writePulse_ = true;
            const std::uint32_t raw =
                writeBase_ + (((address_ - writeBase_) + writeCount_) % pageSize_);
            const std::uint32_t mapped = mapAddress(raw);
            if (mapped < data_.size() && !isProtected(mapped)) {
                data_[mapped] = out;
                dirty_ = true;
            }
        }
        if (writeCount_ != 0xFFFFFFFFu) {
            ++writeCount_;
        }
        return 0xFFu;
    }
    case State::StatusRead:
        return status();
    case State::IdRead:
        return 0xFFu;
    case State::Ignore:
    default:
        return 0xFFu;
    }
}

// --- FRAM -----------------------------------------------------------------

FramBackupMemory::FramBackupMemory(std::uint32_t sizeBytes) noexcept
    : SaveChipBase(sizeBytes, 0xFFu) {
    addressBytes_ = data_.size() <= 0x10000u ? 2u : 3u;
}

void FramBackupMemory::resetState() noexcept {
    finishSave(dirty_);
    dirty_ = false;
    state_ = State::Command;
    addressIndex_ = 0u;
    addressLength_ = 0u;
    address_ = 0u;
    wel_ = false;
    writeCommand_ = false;
    writePermitted_ = false;
}

void FramBackupMemory::onSelect() noexcept {
    state_ = State::Command;
    addressIndex_ = 0u;
    addressLength_ = 0u;
    address_ = 0u;
    writeCommand_ = false;
    writePermitted_ = false;
}

void FramBackupMemory::onDeselect() noexcept {
    if (writeCommand_) {
        wel_ = false;
    }
    finishSave(dirty_);
    dirty_ = false;
    state_ = State::Command;
    addressIndex_ = 0u;
    writeCommand_ = false;
    writePermitted_ = false;
}

std::uint32_t FramBackupMemory::mapAddress(std::uint32_t address) const noexcept {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    if (isPowerOfTwo(size)) {
        return address & (size - 1u);
    }
    return address < size ? address : size;
}

bool FramBackupMemory::isProtected(std::uint32_t address) const noexcept {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    switch (wp_ & 3u) {
    case 1u: return address >= size - size / 4u;
    case 2u: return address >= size - size / 2u;
    case 3u: return true;
    default: return false;
    }
}

std::uint8_t FramBackupMemory::status() const noexcept {
    std::uint8_t value = 0u;
    if (wel_) value |= 0x02u;
    value |= static_cast<std::uint8_t>((wp_ & 3u) << 2);
    if (srwd_) value |= 0x80u;
    return value;
}

std::uint8_t FramBackupMemory::onTransfer(std::uint8_t out) noexcept {
    switch (state_) {
    case State::Command:
        switch (out) {
        case 0x06u:
            wel_ = true;
            state_ = State::Ignore;
            break;
        case 0x04u:
            wel_ = false;
            state_ = State::Ignore;
            break;
        case 0x05u:
            state_ = State::StatusRead;
            break;
        case 0x01u:
            state_ = State::WriteStatus;
            break;
        case 0x9Fu:
            state_ = State::IdRead;
            break;
        case 0x03u:
        case 0x02u:
            address_ = 0u;
            addressLength_ = addressBytes_;
            addressIndex_ = 0u;
            writeCommand_ = out == 0x02u;
            state_ = State::Address;
            break;
        default:
            state_ = State::Ignore;
            break;
        }
        return 0xFFu;
    case State::Address: {
        address_ = (address_ << 8) | out;
        ++addressIndex_;
        if (addressIndex_ < addressLength_) {
            return 0xFFu;
        }
        address_ = mapAddress(address_);
        if (writeCommand_) {
            writePermitted_ = wel_ && address_ < data_.size();
            state_ = State::WriteData;
        } else {
            state_ = State::ReadData;
        }
        return 0xFFu;
    }
    case State::WriteStatus:
        if (wel_) {
            wp_ = static_cast<std::uint8_t>((out >> 2) & 3u);
            srwd_ = (out & 0x80u) != 0u;
            wel_ = false;
            dirty_ = true;
        }
        state_ = State::Ignore;
        return 0xFFu;
    case State::ReadData: {
        const std::uint32_t mapped = mapAddress(address_);
        std::uint8_t result = 0xFFu;
        if (mapped < data_.size()) {
            result = data_[mapped];
            ++address_;
        }
        return result;
    }
    case State::WriteData: {
        const std::uint32_t mapped = mapAddress(address_);
        if (writePermitted_ && wel_ && mapped < data_.size() &&
            !isProtected(mapped)) {
            data_[mapped] = out;
            dirty_ = true;
        }
        ++address_;
        return 0xFFu;
    }
    case State::StatusRead:
        return status();
    case State::IdRead:
        return 0xFFu;
    case State::Ignore:
    default:
        return 0xFFu;
    }
}

// --- FLASH ----------------------------------------------------------------

FlashBackupMemory::FlashBackupMemory(std::uint32_t sizeBytes,
                                     std::array<std::uint8_t, 3> jedecId,
                                     bool acceptZeroPrefix) noexcept
    : SaveChipBase(sizeBytes, 0xFFu),
      jedecId_(jedecId),
      acceptZeroPrefix_(acceptZeroPrefix) {}

void FlashBackupMemory::resetState() noexcept {
    finishSave(dirty_);
    dirty_ = false;
    state_ = State::Command;
    pendingDataState_ = State::Ignore;
    addressIndex_ = 0u;
    address_ = 0u;
    pageOffset_ = 0u;
    wel_ = false;
    deepPowerDown_ = false;
    writeActive_ = false;
    operationPerformed_ = false;
    writeBytes_ = 0u;
    pendingBusyCycles_ = 0u;
}

void FlashBackupMemory::onSelect() noexcept {
    state_ = State::Command;
    pendingDataState_ = State::Ignore;
    addressIndex_ = 0u;
    writeActive_ = false;
    operationPerformed_ = false;
    writeBytes_ = 0u;
    pendingBusyCycles_ = 0u;
}

void FlashBackupMemory::onDeselect() noexcept {
    if (writeActive_ && operationPerformed_) {
        wel_ = false;
        if (pendingBusyCycles_ != 0u) {
            beginBusy(pendingBusyCycles_);
        }
    }
    finishSave(dirty_);
    dirty_ = false;
    state_ = State::Command;
    pendingDataState_ = State::Ignore;
    addressIndex_ = 0u;
    writeActive_ = false;
    operationPerformed_ = false;
    writeBytes_ = 0u;
    pendingBusyCycles_ = 0u;
}

std::uint32_t FlashBackupMemory::mapAddress(std::uint32_t address) const noexcept {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    if (isPowerOfTwo(size)) {
        return address & (size - 1u);
    }
    return address < size ? address : size;
}

std::uint32_t FlashBackupMemory::pageAligned(std::uint32_t address) const noexcept {
    return address - (address % 0x100u);
}

std::uint8_t FlashBackupMemory::status() const noexcept {
    std::uint8_t value = 0u;
    if (busy()) value |= 0x01u;
    if (wel_) value |= 0x02u;
    return value;
}

void FlashBackupMemory::eraseStart(std::uint32_t address, bool sector) noexcept {
    const std::uint32_t size = static_cast<std::uint32_t>(data_.size());
    const std::uint32_t span = sector ? 0x10000u : 0x100u;
    if (address >= size) {
        return;
    }
    const std::uint32_t base = address - (address % span);
    const std::uint32_t remaining = size - base;
    const std::uint32_t count = span < remaining ? span : remaining;
    for (std::uint32_t i = 0u; i < count; ++i) {
        data_[base + i] = 0xFFu;
    }
    dirty_ = true;
    operationPerformed_ = true;
}

std::uint8_t FlashBackupMemory::onTransfer(std::uint8_t out) noexcept {
    if (state_ == State::PrefixCommand) {
        if (out == 0x00u) {
            return 0xFFu;
        }
        state_ = State::Command;
    }

    switch (state_) {
    case State::Command:
        if (deepPowerDown_) {
            if (out == 0xABu) {
                deepPowerDown_ = false;
                state_ = State::Ignore;
            } else {
                state_ = State::Ignore;
            }
            return 0xFFu;
        }
        if (busy()) {
            state_ = out == 0x05u ? State::StatusRead : State::Ignore;
            return 0xFFu;
        }
        switch (out) {
        case 0x00u:
            if (acceptZeroPrefix_) {
                state_ = State::PrefixCommand;
            } else {
                state_ = State::Ignore;
            }
            break;
        case 0x06u:
            wel_ = true;
            state_ = State::Ignore;
            break;
        case 0x04u:
            wel_ = false;
            state_ = State::Ignore;
            break;
        case 0x05u:
            state_ = State::StatusRead;
            break;
        case 0x9Fu:
            addressIndex_ = 0u;
            state_ = State::IdRead;
            break;
        case 0x03u:
        case 0x0Bu:
            address_ = 0u;
            addressIndex_ = 0u;
            pendingDataState_ = out == 0x0Bu ? State::FastDummy : State::ReadData;
            state_ = State::Address;
            break;
        case 0x0Au:
        case 0x02u:
        case 0xDBu:
        case 0xD8u: {
            address_ = 0u;
            addressIndex_ = 0u;
            writeActive_ = true;
            operationPerformed_ = false;
            writeBytes_ = 0u;
            if (out == 0x0Au) {
                pendingDataState_ = State::WritePageData;
                pendingBusyCycles_ = kPageWriteCycles;
            } else if (out == 0x02u) {
                pendingDataState_ = State::ProgramData;
                pendingBusyCycles_ = kPageProgramCycles;
            } else if (out == 0xDBu) {
                pendingDataState_ = State::ErasePage;
                pendingBusyCycles_ = kPageEraseCycles;
            } else {
                pendingDataState_ = State::EraseSector;
                pendingBusyCycles_ = kSectorEraseCycles;
            }
            state_ = State::Address;
            break;
        }
        case 0xB9u:
            deepPowerDown_ = true;
            state_ = State::Ignore;
            break;
        case 0xABu:
            state_ = State::Ignore;
            break;
        default:
            state_ = State::Ignore;
            break;
        }
        return 0xFFu;
    case State::Address: {
        address_ = (address_ << 8) | out;
        ++addressIndex_;
        if (addressIndex_ < 3u) {
            return 0xFFu;
        }
        address_ = mapAddress(address_);
        if (pendingDataState_ == State::ReadData ||
            pendingDataState_ == State::FastDummy) {
            state_ = pendingDataState_;
            return 0xFFu;
        }
        if (pendingDataState_ == State::ErasePage ||
            pendingDataState_ == State::EraseSector) {
            if (wel_ && address_ < data_.size()) {
                eraseStart(address_, pendingDataState_ == State::EraseSector);
            } else {
                writeActive_ = false;
            }
            state_ = State::Ignore;
            return 0xFFu;
        }
        if (pendingDataState_ == State::ProgramData ||
            pendingDataState_ == State::WritePageData) {
            if (wel_ && address_ < data_.size()) {
                pageOffset_ = address_ - pageAligned(address_);
                state_ = pendingDataState_;
            } else {
                writeActive_ = false;
                state_ = State::Ignore;
            }
            return 0xFFu;
        }
        state_ = State::Ignore;
        return 0xFFu;
    }
    case State::FastDummy:
        state_ = State::ReadData;
        return 0xFFu;
    case State::ReadData: {
        const std::uint32_t mapped = mapAddress(address_);
        std::uint8_t result = 0xFFu;
        if (mapped < data_.size()) {
            result = data_[mapped];
            ++address_;
        }
        return result;
    }
    case State::ProgramData:
    case State::WritePageData: {
        if (wel_ && writeActive_) {
            const std::uint32_t base = pageAligned(address_);
            const std::uint32_t actual = base + ((pageOffset_ + writeBytes_) % 0x100u);
            if (state_ == State::WritePageData && writeBytes_ == 0u) {
                // 0A erases the whole addressed page before writing the
                // first supplied byte, so unprogrammed bytes become 0xFF.
                const std::uint32_t remaining = static_cast<std::uint32_t>(data_.size()) - base;
                const std::uint32_t count = remaining < 0x100u ? remaining : 0x100u;
                for (std::uint32_t i = 0u; i < count; ++i) {
                    data_[base + i] = 0xFFu;
                }
                // The erase itself is a performed operation and must be
                // committed/busy even if this byte later wraps out of range.
                dirty_ = true;
                operationPerformed_ = true;
            }
            if (actual < data_.size()) {
                if (state_ == State::ProgramData) {
                    data_[actual] = static_cast<std::uint8_t>(data_[actual] & out);
                } else {
                    data_[actual] = out;
                }
                dirty_ = true;
                operationPerformed_ = true;
            }
            if (writeBytes_ != 0xFFFFFFFFu) {
                ++writeBytes_;
            }
        }
        return 0xFFu;
    }
    case State::StatusRead:
        return status();
    case State::IdRead: {
        const std::uint8_t result =
            addressIndex_ < jedecId_.size() ? jedecId_[addressIndex_] : 0xFFu;
        if (addressIndex_ < 0xFFu) {
            ++addressIndex_;
        }
        return result;
    }
    case State::PrefixCommand:
    case State::Ignore:
    default:
        return 0xFFu;
    }
}

}  // namespace duet::cart
