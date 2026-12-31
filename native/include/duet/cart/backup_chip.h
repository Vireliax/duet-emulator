#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "duet/cart/cartridge.h"

namespace duet::cart {

// Host-side backing storage for a save chip. The interface is byte-oriented
// and platform neutral: Android, desktop or tests decide where the bytes live.
// A chip with no storage attached still works in memory but forgets changes
// when it is destroyed.
class BackupStorage {
public:
    virtual ~BackupStorage() = default;

    // Reads exactly size bytes into destination. Returns false on failure;
    // the chip then keeps its power-on contents instead of guessing.
    virtual bool read(std::uint8_t* destination, std::size_t size) noexcept = 0;

    // Writes exactly size bytes from source after a successful save commit.
    // Returning false is reported by lastStorageWriteOk().
    virtual bool write(const std::uint8_t* source, std::size_t size) noexcept = 0;
};

// Common ownership/persistence plumbing shared by the concrete save chips.
// Sizes are clamped to 1 byte..16 MiB (zero becomes 1). pageSize zero selects
// the documented default for that chip type and is clamped to the chip size.
class SaveChipBase : public BackupMemory {
public:
    std::uint32_t sizeBytes() const noexcept { return static_cast<std::uint32_t>(data_.size()); }
    bool hasStorage() const noexcept { return storage_ != nullptr; }
    bool lastStorageWriteOk() const noexcept { return lastStorageWriteOk_; }

    // Attaches (or detaches with nullptr) host backing storage. When
    // loadExisting is true and read() succeeds for the full image, the chip
    // contents are replaced by the stored image. A failed or wrong-size load
    // leaves the existing contents untouched and returns false.
    bool attachStorage(BackupStorage* storage, bool loadExisting = true) noexcept;
    BackupStorage* storage() const noexcept { return storage_; }

    // Copies the full save image in or out. loadData() requires an exact size
    // match and does not touch attached storage until the next save commit.
    bool loadData(const std::uint8_t* data, std::size_t size) noexcept;
    bool snapshot(std::uint8_t* destination, std::size_t size) const noexcept;
    const std::vector<std::uint8_t>& data() const noexcept { return data_; }

    // /CS handling is shared; chips call their own onSelect/onDeselect hooks.
    void reset() noexcept override;
    void setChipSelect(bool selected) noexcept override;
    std::uint8_t transfer(std::uint8_t out) noexcept override;
    void tick(std::uint64_t masterCycle) noexcept override;

protected:
    explicit SaveChipBase(std::uint32_t sizeBytes, std::uint8_t powerOnFill = 0xFFu) noexcept;

    virtual void resetState() noexcept = 0;
    virtual void onSelect() noexcept {}
    virtual void onDeselect() noexcept {}
    virtual std::uint8_t onTransfer(std::uint8_t out) noexcept = 0;

    void finishSave(bool changed) noexcept;
    bool selectable() const noexcept { return selected_; }
    bool busy() const noexcept { return busyCycles_ != 0u; }
    void beginBusy(std::uint64_t cycles) noexcept { busyCycles_ = cycles; }

    std::vector<std::uint8_t> data_;

private:
    BackupStorage* storage_ = nullptr;
    bool selected_ = false;
    bool lastStorageWriteOk_ = true;
    bool haveTick_ = false;
    std::uint64_t lastTickCycle_ = 0u;
    std::uint64_t busyCycles_ = 0u;
};

// EEPROM with the documented DS layouts:
//   0.5 KiB  (512 bytes, 16-byte pages): 8+1-bit addressing via 03/0B/02/0A.
//   8/32/64 KiB (16-bit address):        03 read, 02 write, 32/64/128-byte pages.
//   128 KiB (24-bit address):            03 read, 02 write.
// Supports WREN, WRDI, RDSR and WRSR; RDID (9F) is recognised but returns
// 0xFF because no JEDEC ID is modelled. Status WP bits protect the top quarter
// (WP=1), top half (WP=2) or whole array (WP=3); SRWD is stored and read back
// only (there is no /WP pin or write hardening). The 0.5 KiB format reads bits
// 4-7 of status as 1 and does not store SRWD. WIP is asserted for one modelled
// 5 ms write cycle after a write/WRSR commit; the exact 5 ms value matches the
// documented EEPROM write-cycle maximum at the 33.513982 MHz master clock.
// reset() keeps the nonvolatile array and the WP/SRWD status bits while
// clearing the protocol state, WEL, busy status and dirty commit.
class EepromBackupMemory final : public SaveChipBase {
public:
    static constexpr std::uint64_t kWriteCycleMasterCycles = 167570u;  // ~5 ms

    explicit EepromBackupMemory(std::uint32_t sizeBytes,
                                std::uint32_t pageSize = 0u) noexcept;

    std::uint32_t pageSize() const noexcept { return pageSize_; }
    unsigned addressBytes() const noexcept { return addressBytes_; }
    bool usesNineBitAddress() const noexcept { return addressBytes_ == 0u; }

protected:
    void resetState() noexcept override;
    void onSelect() noexcept override;
    void onDeselect() noexcept override;
    std::uint8_t onTransfer(std::uint8_t out) noexcept override;

private:
    enum class State : std::uint8_t {
        Command,
        Address,
        WriteStatus,
        ReadData,
        WriteData,
        StatusRead,
        IdRead,
        Ignore,
    };

    void startRead(std::uint32_t address) noexcept;
    void startWrite(std::uint32_t address) noexcept;
    std::uint32_t mapAddress(std::uint32_t address) const noexcept;
    bool isProtected(std::uint32_t address) const noexcept;
    std::uint8_t status() const noexcept;

    std::uint32_t pageSize_ = 0u;
    unsigned addressBytes_ = 2u;  // 0 means the 0.5 KiB 8+1-bit format.
    unsigned addressIndex_ = 0u;
    unsigned addressLength_ = 0u;
    std::uint32_t address_ = 0u;
    std::uint32_t writeBase_ = 0u;
    std::uint32_t writeCount_ = 0u;

    State state_ = State::Command;
    bool wel_ = false;
    bool writeCommand_ = false;
    bool writePermitted_ = false;
    bool writePulse_ = false;
    bool dirty_ = false;
    std::uint8_t wp_ = 0u;
    bool srwd_ = false;
};

// FRAM uses the EEPROM command set (RDID is recognised but returns 0xFF) but
// has no page-write limit, never reports WIP, and applies each write to memory
// immediately; the BackupStorage commit happens on /CS release or reset.
// 8/32 KiB are the documented DS sizes; a 24-bit form is available for larger
// images. Status WP bits protect the top quarter (WP=1), top half (WP=2) or
// whole array (WP=3); SRWD is stored and read back only. reset() keeps the
// nonvolatile array and the WP/SRWD status bits while clearing protocol state,
// WEL and the dirty commit.
class FramBackupMemory final : public SaveChipBase {
public:
    explicit FramBackupMemory(std::uint32_t sizeBytes) noexcept;

protected:
    void resetState() noexcept override;
    void onSelect() noexcept override;
    void onDeselect() noexcept override;
    std::uint8_t onTransfer(std::uint8_t out) noexcept override;

private:
    enum class State : std::uint8_t {
        Command,
        Address,
        WriteStatus,
        ReadData,
        WriteData,
        StatusRead,
        IdRead,
        Ignore,
    };

    std::uint32_t mapAddress(std::uint32_t address) const noexcept;
    bool isProtected(std::uint32_t address) const noexcept;
    std::uint8_t status() const noexcept;

    unsigned addressBytes_ = 2u;
    unsigned addressIndex_ = 0u;
    unsigned addressLength_ = 0u;
    std::uint32_t address_ = 0u;
    State state_ = State::Command;
    bool wel_ = false;
    bool writeCommand_ = false;
    bool writePermitted_ = false;
    bool dirty_ = false;
    bool srwd_ = false;
    std::uint8_t wp_ = 0u;
};

// SPI FLASH with the DS firmware/cartridge command set, 24-bit addresses and
// a configurable JEDEC ID. Supports WREN/WRDI/RDSR/RDID, READ (03), FAST READ
// (0B), page program (02, bits only 1->0), page write (0A), page erase (DB),
// sector erase (D8), deep power-down (B9) and release (AB). 0A erases the
// addressed 256-byte page to 0xFF on the first supplied data byte, then writes
// the supplied bytes (zero data bytes leaves the page untouched). An optional
// leading 00h prefix byte is accepted for carts that share SPI with infrared.
// Page program/write/erase set WIP for deterministic modelled delays; reset()
// returns to the idle state and clears deep power-down.
class FlashBackupMemory final : public SaveChipBase {
public:
    static constexpr std::uint64_t kPageProgramCycles = 167570u;   // ~5 ms
    static constexpr std::uint64_t kPageWriteCycles = 837850u;     // ~25 ms
    static constexpr std::uint64_t kPageEraseCycles = 670280u;     // ~20 ms
    static constexpr std::uint64_t kSectorEraseCycles = 167569910u; // ~5 s

    explicit FlashBackupMemory(std::uint32_t sizeBytes,
                               std::array<std::uint8_t, 3> jedecId = {0x20u, 0x40u, 0x12u},
                               bool acceptZeroPrefix = true) noexcept;

    std::uint32_t pageSize() const noexcept { return 0x100u; }
    std::uint32_t sectorSize() const noexcept { return 0x10000u; }
    std::array<std::uint8_t, 3> jedecId() const noexcept { return jedecId_; }
    bool deepPowerDown() const noexcept { return deepPowerDown_; }

protected:
    void resetState() noexcept override;
    void onSelect() noexcept override;
    void onDeselect() noexcept override;
    std::uint8_t onTransfer(std::uint8_t out) noexcept override;

private:
    enum class State : std::uint8_t {
        Command,
        PrefixCommand,
        Address,
        FastDummy,
        ReadData,
        ProgramData,
        WritePageData,
        ErasePage,
        EraseSector,
        StatusRead,
        IdRead,
        Ignore,
    };

    std::uint32_t mapAddress(std::uint32_t address) const noexcept;
    std::uint32_t pageAligned(std::uint32_t address) const noexcept;
    std::uint8_t status() const noexcept;
    void eraseStart(std::uint32_t address, bool sector) noexcept;

    std::array<std::uint8_t, 3> jedecId_{};
    bool acceptZeroPrefix_ = true;
    unsigned addressIndex_ = 0u;
    std::uint32_t address_ = 0u;
    std::uint32_t pageOffset_ = 0u;
    State state_ = State::Command;
    State pendingDataState_ = State::Ignore;
    bool wel_ = false;
    bool dirty_ = false;
    bool deepPowerDown_ = false;
    bool writeActive_ = false;
    bool operationPerformed_ = false;
    unsigned writeBytes_ = 0u;
    std::uint64_t pendingBusyCycles_ = 0u;
};

}  // namespace duet::cart
