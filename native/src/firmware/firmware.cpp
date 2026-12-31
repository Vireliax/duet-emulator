#include "duet/firmware/firmware.h"

#include <cstring>

namespace duet::firmware {
namespace {

std::uint16_t loadLe16(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(bytes[0]) |
        (static_cast<std::uint32_t>(bytes[1]) << 8));
}

std::uint32_t loadLe32(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint32_t>(bytes[0]) |
           (static_cast<std::uint32_t>(bytes[1]) << 8) |
           (static_cast<std::uint32_t>(bytes[2]) << 16) |
           (static_cast<std::uint32_t>(bytes[3]) << 24);
}

void storeLe16(std::uint8_t* bytes, std::uint16_t value) noexcept {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
}

}  // namespace

const char* firmwareErrorName(FirmwareError error) noexcept {
    switch (error) {
    case FirmwareError::None:
        return "none";
    case FirmwareError::MissingImage:
        return "missing-firmware-image";
    case FirmwareError::InvalidSize:
        return "invalid-firmware-size";
    case FirmwareError::InvalidIdentifier:
        return "invalid-firmware-identifier";
    case FirmwareError::UnsupportedConsole:
        return "unsupported-console-type";
    case FirmwareError::InvalidChipSize:
        return "invalid-firmware-chip-size";
    case FirmwareError::InvalidBootAddress:
        return "invalid-firmware-boot-address";
    case FirmwareError::InvalidSettingsOffset:
        return "invalid-user-settings-offset";
    case FirmwareError::InvalidWifiConfig:
        return "invalid-wifi-config-crc";
    case FirmwareError::InvalidUserSettings:
        return "invalid-user-settings";
    }
    return "unknown-firmware-error";
}

std::uint16_t crc16(const std::uint8_t* data, std::size_t size,
                    std::uint16_t seed) noexcept {
    std::uint16_t crc = seed;
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t i = 0u; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 1u) != 0u) {
                crc = static_cast<std::uint16_t>((crc >> 1) ^ 0xA001u);
            } else {
                crc = static_cast<std::uint16_t>(crc >> 1);
            }
        }
    }
    return crc;
}

FirmwareError Firmware::validateImage(const std::uint8_t* data,
                                      std::size_t size) noexcept {
    if (data == nullptr || size == 0u) {
        return FirmwareError::MissingImage;
    }
    if (size != kImageSize) {
        return FirmwareError::InvalidSize;
    }

    const bool macIdentifier = data[0x08] == 'M' && data[0x09] == 'A' &&
                               data[0x0A] == 'C';
    const bool xbooIdentifier = data[0x08] == 'X' && data[0x09] == 'B' &&
                                data[0x0A] == 'O' && data[0x0B] == 'O';
    if (!macIdentifier && !xbooIdentifier) {
        return FirmwareError::InvalidIdentifier;
    }

    const std::uint8_t console = data[0x1D];
    if (console != 0xFFu && console != 0x00u && console != 0x20u) {
        return FirmwareError::UnsupportedConsole;
    }

    const std::uint16_t shiftField = loadLe16(data + 0x14);
    const std::uint32_t chipSizeCode = (shiftField >> 12) & 0x0Fu;
    if (chipSizeCode != 2u) {  // 2 * 128 KiB = 256 KiB.
        return FirmwareError::InvalidChipSize;
    }

    const auto bootAddress = [data, shiftField](std::uint32_t offset,
                                                std::uint32_t shiftIndex) {
        const std::uint32_t shift =
            2u + ((shiftField >> shiftIndex) & 0x07u);
        return static_cast<std::uint32_t>(loadLe16(data + offset)) << shift;
    };
    const std::uint32_t part1 = bootAddress(0x0Cu, 0u);
    const std::uint32_t part2 = bootAddress(0x10u, 6u);
    const std::uint32_t part3 =
        static_cast<std::uint32_t>(loadLe16(data + 0x00u)) << 3;
    const std::uint32_t part4 =
        static_cast<std::uint32_t>(loadLe16(data + 0x02u)) << 3;
    const std::uint32_t part5 =
        static_cast<std::uint32_t>(loadLe16(data + 0x16u)) << 3;
    if (part1 == 0u || part1 >= kImageSize || part2 == 0u ||
        part2 >= kImageSize || part3 == 0u || part3 >= kImageSize ||
        part4 == 0u || part4 >= kImageSize || part5 == 0u ||
        part5 >= kImageSize) {
        return FirmwareError::InvalidBootAddress;
    }

    const std::uint32_t settingsOffset =
        static_cast<std::uint32_t>(loadLe16(data + 0x20u)) << 3;
    if (settingsOffset != kUserSettingsArea0) {
        return FirmwareError::InvalidSettingsOffset;
    }

    const std::uint32_t wifiLength = loadLe16(data + 0x2Cu);
    if (wifiLength == 0u || 0x2Cu + wifiLength > 0x200u) {
        return FirmwareError::InvalidWifiConfig;
    }
    const std::uint16_t wifiCrc = loadLe16(data + 0x2Au);
    if (wifiCrc != crc16(data + 0x2Cu, wifiLength, 0x0000u)) {
        return FirmwareError::InvalidWifiConfig;
    }

    const auto settingsAreaValid = [data](std::uint32_t area) {
        const std::uint8_t* bytes = data + area;
        if (loadLe16(bytes + 0x00u) != 5u) {
            return false;
        }
        if (loadLe16(bytes + 0x70u) > 0x007Fu) {
            return false;
        }
        return loadLe16(bytes + 0x72u) ==
               crc16(bytes, kUserSettingsChecksumLength, 0xFFFFu);
    };
    if (!settingsAreaValid(kUserSettingsArea0) &&
        !settingsAreaValid(kUserSettingsArea1)) {
        return FirmwareError::InvalidUserSettings;
    }
    return FirmwareError::None;
}

FirmwareError Firmware::generateDefaultImage(std::uint8_t* out) noexcept {
    if (out == nullptr) {
        return FirmwareError::MissingImage;
    }
    std::memset(out, 0, kImageSize);

    // Header identifier and boot-part address fields. The values are internally
    // consistent placeholders that satisfy the documented header layout; the
    // image contains no Nintendo boot code, so it is only a settings/defaults
    // carrier for direct boot.
    out[0x08] = 'M';
    out[0x09] = 'A';
    out[0x0A] = 'C';
    out[0x0B] = 0u;
    storeLe16(out + 0x00u, 0x0020u);  // part3 field -> 0x00000100
    storeLe16(out + 0x02u, 0x0020u);  // part4 field -> 0x00000100
    storeLe16(out + 0x04u, 0u);       // part3/4 CRC placeholder (unused)
    storeLe16(out + 0x0Cu, 0x0100u);  // part1 field -> 0x00000400
    storeLe16(out + 0x10u, 0x0100u);  // part2 field -> 0x00000400
    storeLe16(out + 0x14u, 0x2000u);  // chip-size code 2, both shifts 2
    storeLe16(out + 0x16u, 0x0020u);  // part5 field -> 0x00000100
    out[0x1Du] = 0xFFu;               // original DS console type
    storeLe16(out + 0x20u, 0x7FC0u);  // user settings at 0x0003FE00
    storeLe16(out + 0x26u, 0u);       // part5 CRC placeholder (unused)

    // Zeroed Wi-Fi configuration block with a valid length/CRC pair. The MAC
    // address and other fields stay zero (no identity or Nintendo data).
    constexpr std::uint16_t kWifiLength = 0x00E0u;
    storeLe16(out + 0x2Cu, kWifiLength);
    storeLe16(out + 0x2Au,
              crc16(out + 0x2Cu, kWifiLength, 0x0000u));

    // Both user-settings areas are valid; area 1 is the newest (count 1
    // follows area 0's count 0). Version is 5 and CRC covers the first 0x70
    // bytes with seed 0xFFFF, matching Firmware::validateImage().
    const std::uint32_t areas[2] = {kUserSettingsArea0, kUserSettingsArea1};
    for (std::uint32_t i = 0u; i < 2u; ++i) {
        std::uint8_t* area = out + areas[i];
        storeLe16(area + 0x00u, 5u);
        storeLe16(area + 0x70u, static_cast<std::uint16_t>(i));
        storeLe16(area + 0x72u,
                  crc16(area, kUserSettingsChecksumLength, 0xFFFFu));
    }

    return validateImage(out, kImageSize);
}

FirmwareError Firmware::load(const std::uint8_t* data,
                             std::size_t size) noexcept {
    const FirmwareError error = validateImage(data, size);
    validationError_ = error;
    if (error != FirmwareError::None) {
        return error;
    }
    image_.assign(data, data + size);
    loaded_ = true;
    origin_ = FirmwareOrigin::User;
    resetProtocolState();
    return FirmwareError::None;
}

FirmwareError Firmware::loadDefault() noexcept {
    std::vector<std::uint8_t> generated(kImageSize, 0u);
    const FirmwareError error = generateDefaultImage(generated.data());
    if (error != FirmwareError::None) {
        validationError_ = error;
        return error;
    }
    image_ = static_cast<std::vector<std::uint8_t>&&>(generated);
    loaded_ = true;
    origin_ = FirmwareOrigin::BuiltIn;
    validationError_ = FirmwareError::None;
    resetProtocolState();
    return FirmwareError::None;
}

void Firmware::clear() noexcept {
    image_.clear();
    loaded_ = false;
    origin_ = FirmwareOrigin::None;
    validationError_ = FirmwareError::MissingImage;
    resetProtocolState();
}

std::uint8_t Firmware::readByte(std::uint32_t address) const noexcept {
    if (!loaded_ || image_.size() != kImageSize) {
        return 0xFFu;
    }
    return image_[address & (kImageSize - 1u)];
}

std::uint16_t Firmware::headerU16(std::uint32_t offset) const noexcept {
    if (offset > kImageSize - 2u) {
        return 0xFFFFu;
    }
    const std::uint8_t* base = loaded_ ? image_.data() : nullptr;
    if (base == nullptr) {
        return 0xFFFFu;
    }
    return loadLe16(base + offset);
}

std::uint32_t Firmware::headerU32(std::uint32_t offset) const noexcept {
    if (offset > kImageSize - 4u) {
        return 0xFFFFFFFFu;
    }
    const std::uint8_t* base = loaded_ ? image_.data() : nullptr;
    if (base == nullptr) {
        return 0xFFFFFFFFu;
    }
    return loadLe32(base + offset);
}

std::uint8_t Firmware::consoleType() const noexcept {
    if (!loaded_) {
        return 0xFFu;
    }
    return image_[0x1Du];
}

std::uint32_t Firmware::userSettingsOffset() const noexcept {
    return static_cast<std::uint32_t>(headerU16(0x20u)) << 3;
}

std::uint16_t Firmware::part3Crc() const noexcept {
    return headerU16(0x04u);
}

std::uint16_t Firmware::part5Crc() const noexcept {
    return headerU16(0x26u);
}

bool Firmware::isValidUserSettingsArea(std::uint32_t flashOffset) const noexcept {
    if (!loaded_ || image_.size() != kImageSize) {
        return false;
    }
    if (flashOffset != kUserSettingsArea0 && flashOffset != kUserSettingsArea1) {
        return false;
    }
    const std::uint8_t* bytes = image_.data() + flashOffset;
    if (loadLe16(bytes + 0x00u) != 5u) {
        return false;
    }
    if (loadLe16(bytes + 0x70u) > 0x007Fu) {
        return false;
    }
    return loadLe16(bytes + 0x72u) ==
           crc16(bytes, kUserSettingsChecksumLength, 0xFFFFu);
}

bool Firmware::newestUserSettingsOffset(std::uint32_t& flashOffset) const noexcept {
    const bool valid0 = isValidUserSettingsArea(kUserSettingsArea0);
    const bool valid1 = isValidUserSettingsArea(kUserSettingsArea1);
    if (!valid0 && !valid1) {
        return false;
    }
    if (valid0 && valid1) {
        const std::uint16_t count0 =
            loadLe16(image_.data() + kUserSettingsArea0 + 0x70u);
        const std::uint16_t count1 =
            loadLe16(image_.data() + kUserSettingsArea1 + 0x70u);
        flashOffset = (count1 == ((count0 + 1u) & 0x7Fu))
                          ? kUserSettingsArea1
                          : kUserSettingsArea0;
    } else {
        flashOffset = valid0 ? kUserSettingsArea0 : kUserSettingsArea1;
    }
    return true;
}

bool Firmware::copyUserSettings(
    std::uint8_t out[kUserSettingsChecksumLength]) const noexcept {
    if (out == nullptr) {
        return false;
    }
    std::uint32_t offset = 0u;
    if (!newestUserSettingsOffset(offset)) {
        return false;
    }
    std::memcpy(out, image_.data() + offset, kUserSettingsChecksumLength);
    return true;
}

void Firmware::resetProtocolState() noexcept {
    command_ = Command::Idle;
    selected_ = false;
    writeEnable_ = false;
    deepPowerDown_ = false;
    pageProgram_ = false;
    address_ = 0u;
    addressBytesLeft_ = 0u;
    dummyBytesLeft_ = 0u;
    readIndex_ = 0u;
    pageBuffer_.fill(0u);
    pageLength_ = 0u;
    pageAddress_ = 0u;
}

void Firmware::resetFlashDevice() noexcept {
    resetProtocolState();
}

void Firmware::beginCommand(std::uint8_t opcode) noexcept {
    command_ = Command::Idle;
    address_ = 0u;
    addressBytesLeft_ = 0u;
    dummyBytesLeft_ = 0u;
    readIndex_ = 0u;
    pageLength_ = 0u;
    pageAddress_ = 0u;
    pageProgram_ = false;

    switch (opcode) {
    case 0x06u:  // WREN
        writeEnable_ = true;
        break;
    case 0x04u:  // WRDI
        writeEnable_ = false;
        break;
    case 0x9Fu:  // RDID
        command_ = Command::ReadId;
        break;
    case 0x05u:  // RDSR
        command_ = Command::ReadStatus;
        break;
    case 0x03u:  // READ
        command_ = Command::Read;
        addressBytesLeft_ = 3u;
        break;
    case 0x0Bu:  // FAST READ
        command_ = Command::FastRead;
        addressBytesLeft_ = 3u;
        break;
    case 0x02u:  // PP
    case 0x0Au:  // PW
        command_ = Command::Write;
        pageProgram_ = opcode == 0x02u;
        addressBytesLeft_ = 3u;
        break;
    case 0xDBu:  // Page erase
        command_ = Command::PageErase;
        addressBytesLeft_ = 3u;
        break;
    case 0xD8u:  // Sector erase
        command_ = Command::SectorErase;
        addressBytesLeft_ = 3u;
        break;
    case 0xB9u:  // Deep power-down
        deepPowerDown_ = true;
        writeEnable_ = false;
        break;
    case 0xABu:  // Release is relevant in deep power-down; otherwise no-op.
    default:
        break;
    }
}

void Firmware::commitPendingOperation() noexcept {
    if (!loaded_ || image_.size() != kImageSize || !writeEnable_) {
        return;
    }
    switch (command_) {
    case Command::PageErase: {
        const std::uint32_t base = address_ & ~0xFFu;
        const std::uint32_t offset = base & (kImageSize - 1u);
        std::memset(image_.data() + offset, 0xFF, 0x100u);
        writeEnable_ = false;
        break;
    }
    case Command::SectorErase: {
        const std::uint32_t base = address_ & ~0xFFFFu;
        const std::uint32_t offset = base & (kImageSize - 1u);
        std::memset(image_.data() + offset, 0xFF, 0x10000u);
        writeEnable_ = false;
        break;
    }
    case Command::Write: {
        if (pageLength_ == 0u) {
            break;
        }
        const std::uint32_t base = pageAddress_ & ~0xFFu;
        const std::uint32_t offset = base & (kImageSize - 1u);
        const std::uint32_t start = pageAddress_ & 0xFFu;
        if (pageProgram_) {
            for (std::uint32_t i = 0u; i < pageLength_; ++i) {
                const std::uint32_t withinPage = (start + i) & 0xFFu;
                image_[offset + withinPage] &= pageBuffer_[i];
            }
        } else {
            std::array<std::uint8_t, 256> page{};
            page.fill(0xFFu);
            for (std::uint32_t i = 0u; i < pageLength_; ++i) {
                const std::uint32_t withinPage = (start + i) & 0xFFu;
                page[withinPage] = pageBuffer_[i];
            }
            std::memcpy(image_.data() + offset, page.data(), page.size());
        }
        writeEnable_ = false;
        break;
    }
    default:
        break;
    }
}

void Firmware::setChipSelect(bool selected) noexcept {
    if (!selected) {
        if (selected_) {
            commitPendingOperation();
        }
        selected_ = false;
        command_ = Command::Idle;
        address_ = 0u;
        addressBytesLeft_ = 0u;
        dummyBytesLeft_ = 0u;
        readIndex_ = 0u;
        pageLength_ = 0u;
        pageProgram_ = false;
        return;
    }
    if (!selected_) {
        selected_ = true;
        command_ = Command::Idle;
        address_ = 0u;
        addressBytesLeft_ = 0u;
        dummyBytesLeft_ = 0u;
        readIndex_ = 0u;
        pageLength_ = 0u;
        pageProgram_ = false;
    }
}

std::uint8_t Firmware::transfer(std::uint8_t mosi) noexcept {
    if (!selected_ || !loaded_ || image_.size() != kImageSize) {
        return 0xFFu;
    }

    if (deepPowerDown_) {
        // Only the release command is recognized; it exits power-down.
        if (command_ == Command::Idle && mosi == 0xABu) {
            deepPowerDown_ = false;
        }
        return 0xFFu;
    }

    switch (command_) {
    case Command::Idle:
        beginCommand(mosi);
        return 0xFFu;

    case Command::ReadId:
        if (readIndex_ < kChipId.size()) {
            return kChipId[readIndex_++];
        }
        return 0xFFu;

    case Command::ReadStatus:
        return statusRegister();

    case Command::Read:
    case Command::FastRead:
        if (addressBytesLeft_ > 0u) {
            address_ = ((address_ << 8) | mosi) & 0xFFFFFFu;
            --addressBytesLeft_;
            if (addressBytesLeft_ == 0u) {
                address_ &= (kImageSize - 1u);
                if (command_ == Command::FastRead) {
                    dummyBytesLeft_ = 1u;
                }
            }
            return 0xFFu;
        }
        if (dummyBytesLeft_ > 0u) {
            --dummyBytesLeft_;
            return 0xFFu;
        }
        {
            const std::uint8_t value = image_[address_];
            address_ = (address_ + 1u) & (kImageSize - 1u);
            return value;
        }

    case Command::Write:
        if (addressBytesLeft_ > 0u) {
            address_ = ((address_ << 8) | mosi) & 0xFFFFFFu;
            --addressBytesLeft_;
            if (addressBytesLeft_ == 0u) {
                pageAddress_ = address_ & (kImageSize - 1u);
            }
            return 0xFFu;
        }
        if (pageLength_ < pageBuffer_.size()) {
            pageBuffer_[pageLength_++] = mosi;
        }
        return 0xFFu;

    case Command::PageErase:
    case Command::SectorErase:
        if (addressBytesLeft_ > 0u) {
            address_ = ((address_ << 8) | mosi) & 0xFFFFFFu;
            --addressBytesLeft_;
        }
        return 0xFFu;
    }
    return 0xFFu;
}

}  // namespace duet::firmware
