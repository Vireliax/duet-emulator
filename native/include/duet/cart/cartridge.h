#pragma once

#include <cstddef>
#include <cstdint>

namespace duet::cart {

// Abstract SPI backup device attached to the cartridge (EEPROM, FRAM or
// FLASH). The Game Card controller only provides the SPI transport
// (AUXSPICNT/AUXSPIDATA and chip-select); concrete chips are separate devices
// mounted with the cartridge so that adding one does not change the
// controller. A chip receives one byte per transfer() and returns the byte
// shifted out during the same eight clocks. With no chip selected the
// controller never calls the device.
class BackupMemory {
public:
    virtual ~BackupMemory() = default;

    // Power-on/reset state: deselect the chip, clear any transfer-in-progress
    // state and return to the idle command state.
    virtual void reset() noexcept = 0;

    // Chip-select (/CS) line. true selects the device; false deselects it and
    // ends the current command.
    virtual void setChipSelect(bool selected) noexcept = 0;

    // Exchanges one byte on MOSI/MISO while the chip is selected.
    virtual std::uint8_t transfer(std::uint8_t out) noexcept = 0;

    // Optional monotonic master-cycle tick for chips with write/erase busy
    // times. Chips without timing state keep the default no-op. cycle is the
    // same master-cycle value passed to GameCardController::tick().
    virtual void tick(std::uint64_t /*masterCycle*/) noexcept {}
};

// Platform-neutral cartridge abstraction. Storage lives in the cartridge;
// hardware state, registers, timing and encryption live in the controller.
// readByte() must return 0xFF (open bus / HIGH-Z) for offsets at or beyond
// size(); callers still validate addresses before calling it.
//
// Save-memory devices are attached through backupMemory() without
// changing the Game Card register model.
class Cartridge {
public:
    virtual ~Cartridge() = default;

    // Size of the readable ROM image in bytes. DS ROM images are at most
    // 512 MiB; the controller uses 32-bit ROM addresses.
    virtual std::uint32_t size() const noexcept = 0;

    // Reads one ROM byte. Offsets outside [0, size()) return 0xFF.
    virtual std::uint8_t readByte(std::uint32_t offset) const noexcept = 0;

    // The 4-byte cartridge chip ID stored at header offset 0x60 in little
    // endian order (the first ID byte is header[0x60]). Returns 0xFFFFFFFF
    // when the image does not contain a complete header.
    virtual std::uint32_t chipId() const noexcept = 0;

    // Resets cartridge-side protocol state on a cartridge reset (for example
    // after the /RES pin is toggled). Does not erase user save data.
    virtual void reset() noexcept {}

    // Optional SPI backup chip exposed through AUXSPICNT/AUXSPIDATA. May
    // return nullptr when the cartridge has no save memory.
    virtual BackupMemory* backupMemory() noexcept { return nullptr; }
};

// Non-owning view of a caller-supplied ROM image. No copy of the ROM is made;
// the caller must keep the bytes alive until the view is cleared or replaced
// with another buffer that outlives it. This is the standard way to mount a
// user-supplied ROM without duplicating a large file in memory.
class RomImage final : public Cartridge {
public:
    RomImage() noexcept = default;

    // Sets the view. A null data pointer, zero size, or a size larger than
    // 32-bit ROM address space clears the view instead of storing a partial
    // image.
    void setImage(const std::uint8_t* data, std::size_t size) noexcept;
    void clear() noexcept;

    const std::uint8_t* data() const noexcept { return data_; }
    std::size_t byteSize() const noexcept { return size_; }

    std::uint32_t size() const noexcept override;
    std::uint8_t readByte(std::uint32_t offset) const noexcept override;
    std::uint32_t chipId() const noexcept override;

    // Header gamecode at 0x0C..0x0F loaded as a little-endian 32-bit word.
    // Missing header bytes read as 0xFF, matching an open bus.
    std::uint32_t gameCode() const noexcept;

    // Header byte at offset, or 0xFF when outside the image.
    std::uint8_t headerByte(std::uint32_t offset) const noexcept;

private:
    const std::uint8_t* data_ = nullptr;
    std::size_t size_ = 0u;
};

}  // namespace duet::cart
