#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace duet::firmware {

// Original Nintendo DS firmware flash is a 256 KiB SPI flash chip. Duet
// accepts complete user-supplied images of this size and can also generate an
// original, non-Nintendo default image (header + default user settings only)
// for ROM-only direct boot. It never ships Nintendo firmware, BIOS, ROMs or
// keys.
inline constexpr std::uint32_t kImageSize = 0x00040000u;
inline constexpr std::uint32_t kUserSettingsAreaSize = 0x00000100u;
inline constexpr std::uint32_t kUserSettingsArea0 = 0x0003FE00u;
inline constexpr std::uint32_t kUserSettingsArea1 = 0x0003FF00u;
inline constexpr std::uint32_t kUserSettingsChecksumLength = 0x00000070u;

enum class FirmwareError : std::uint8_t {
    None,
    MissingImage,
    InvalidSize,
    InvalidIdentifier,
    UnsupportedConsole,
    InvalidChipSize,
    InvalidBootAddress,
    InvalidSettingsOffset,
    InvalidWifiConfig,
    InvalidUserSettings,
};

const char* firmwareErrorName(FirmwareError error) noexcept;

// Where the currently loaded flash image came from. Built-in images are
// generated locally by Duet and contain no Nintendo data; they are suitable
// for direct-boot settings/defaults but are not a complete bootable firmware.
enum class FirmwareOrigin : std::uint8_t {
    None,
    User,
    BuiltIn,
};

// Reflected CRC-16 used by the DS BIOS (SWI 0Eh) and firmware structures.
// Seed 0xFFFF is used by user settings and cartridge header checksums, seed
// 0x0000 by the Wi-Fi configuration block in the firmware header.
std::uint16_t crc16(const std::uint8_t* data, std::size_t size,
                    std::uint16_t seed = 0u) noexcept;

// A validated user-supplied firmware image plus the state of the SPI flash
// device that exposes it to the guest. Header and user-settings accessors are
// read-only with respect to the image; SPI program/erase commands mutate the
// in-memory flash bytes just as the hardware would. No host file I/O lives in
// this platform-neutral class: callers read their own image and pass bytes to
// load().
class Firmware {
public:
    static constexpr std::uint8_t kStatusBusy = 0x01u;
    static constexpr std::uint8_t kStatusWriteEnable = 0x02u;
    inline static constexpr std::array<std::uint8_t, 3> kChipId = {
        0x20u, 0x40u, 0x12u};

    Firmware() = default;
    Firmware(const Firmware&) = delete;
    Firmware& operator=(const Firmware&) = delete;

    // Validates and copies a complete flash image. On failure the previous
    // image (if any) is left unchanged and the error is recorded in
    // validationError().
    FirmwareError load(const std::uint8_t* data, std::size_t size) noexcept;
    // Generates and installs Duet's original default image (valid header,
    // default Wi-Fi block and user-settings areas). Marks the origin BuiltIn.
    FirmwareError loadDefault() noexcept;
    void clear() noexcept;

    bool loaded() const noexcept { return loaded_; }
    FirmwareOrigin origin() const noexcept { return origin_; }
    bool isBuiltIn() const noexcept { return loaded_ && origin_ == FirmwareOrigin::BuiltIn; }
    FirmwareError validationError() const noexcept { return validationError_; }
    const std::uint8_t* data() const noexcept { return image_.data(); }
    std::size_t size() const noexcept { return image_.size(); }

    // Raw flash byte; offsets wrap at the 256 KiB chip size. Returns 0xFF
    // when no image is loaded.
    std::uint8_t readByte(std::uint32_t address) const noexcept;

    // Header fields (little-endian). All are bounded to the validated image.
    std::uint16_t headerU16(std::uint32_t offset) const noexcept;
    std::uint32_t headerU32(std::uint32_t offset) const noexcept;
    std::uint8_t consoleType() const noexcept;
    std::uint32_t userSettingsOffset() const noexcept;
    std::uint16_t part3Crc() const noexcept;
    std::uint16_t part5Crc() const noexcept;

    // User settings validation and newest-area selection. An area is valid
    // when version == 5, update counter <= 0x7F, and its CRC-16 (seed FFFFh
    // over the first 0x70 bytes) matches the stored value. When both areas
    // are valid, area 1 is newer iff count1 == ((count0 + 1) & 0x7F);
    // otherwise area 0 is newer. If only one area is valid, that one is used.
    bool isValidUserSettingsArea(std::uint32_t flashOffset) const noexcept;
    bool newestUserSettingsOffset(std::uint32_t& flashOffset) const noexcept;
    bool copyUserSettings(std::uint8_t out[kUserSettingsChecksumLength]) const noexcept;

    // Complete structural validation; does not require an existing instance.
    static FirmwareError validateImage(const std::uint8_t* data,
                                       std::size_t size) noexcept;

    // Fills out with kImageSize original default bytes. Returns MissingImage
    // for a null pointer; the generated image always passes validateImage().
    static FirmwareError generateDefaultImage(std::uint8_t* out) noexcept;

    // --- SPI flash device -------------------------------------------------
    // Power-on/reset protocol state: deselect, WEL=0, leave deep power-down,
    // abort any command. Flash contents (including guest writes) are kept.
    void resetFlashDevice() noexcept;

    // Chip-select (/CS). Releasing CS commits a pending page program, page
    // write, page erase or sector erase when WEL is set.
    void setChipSelect(bool selected) noexcept;
    bool chipSelected() const noexcept { return selected_; }

    // One SPI byte exchange while selected; returns the MISO byte.
    // Commands: 06 WREN, 04 WRDI, 9F RDID, 05 RDSR, 03 READ, 0B FAST READ,
    // 02 PP, 0A PW, DB page erase (256 B), D8 sector erase (64 KiB),
    // B9 deep power-down, AB release from deep power-down. Absent/invalid
    // commands return 0xFF and leave state unchanged. Page operations wrap
    // inside the addressed 256-byte page; extra program bytes are ignored.
    std::uint8_t transfer(std::uint8_t mosi) noexcept;

    std::uint8_t statusRegister() const noexcept {
        return writeEnable_ ? kStatusWriteEnable : 0u;
    }
    bool writeEnable() const noexcept { return writeEnable_; }
    bool deepPowerDown() const noexcept { return deepPowerDown_; }

private:
    enum class Command : std::uint8_t {
        Idle,
        ReadId,
        ReadStatus,
        Read,
        FastRead,
        Write,
        PageErase,
        SectorErase,
    };

    void resetProtocolState() noexcept;
    void beginCommand(std::uint8_t opcode) noexcept;
    void commitPendingOperation() noexcept;

    std::vector<std::uint8_t> image_;
    bool loaded_ = false;
    FirmwareOrigin origin_ = FirmwareOrigin::None;
    FirmwareError validationError_ = FirmwareError::MissingImage;

    // SPI flash protocol/device state.
    Command command_ = Command::Idle;
    bool selected_ = false;
    bool writeEnable_ = false;
    bool deepPowerDown_ = false;
    bool pageProgram_ = false;
    std::uint32_t address_ = 0u;
    std::uint32_t addressBytesLeft_ = 0u;
    std::uint32_t dummyBytesLeft_ = 0u;
    std::uint32_t readIndex_ = 0u;
    std::array<std::uint8_t, 256> pageBuffer_{};
    std::uint32_t pageLength_ = 0u;
    std::uint32_t pageAddress_ = 0u;
};

}  // namespace duet::firmware
