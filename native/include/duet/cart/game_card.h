#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "duet/cart/cartridge.h"

namespace duet::cart {

// Nintendo DS Game Card bus controller and cartridge protocol.
//
// The controller models the two CPU views of the slot (slot 0 = ARM9, slot 1 =
// ARM7). AUXSPICNT, AUXSPIDATA, ROMCTRL, the 8 command bytes and the encryption
// seed registers are private per CPU; EXMEMCNT selects which CPU is actually
// connected to the cartridge (bit 11: 0 = ARM9, 1 = ARM7). The non-selected
// CPU keeps its private register values but cannot start transfers or read
// card data (the data port returns 0xFFFFFFFF and SPI writes are ignored).
//
// ROM storage and optional save memory belong to a mounted Cartridge. Mounting
// a user ROM by pointer copies no ROM bytes. The controller never bundles or
// synthesises copyrighted firmware, key tables or ROM images.
//
// Registers (as mapped by SystemBus):
//   0x040001A0 AUXSPICNT   16-bit per CPU (SystemBus also accepts byte
//                          lanes at +0/+1 and merges them into this value)
//   0x040001A2 AUXSPIDATA   8-bit per CPU
//   0x040001A4 ROMCTRL     32-bit per CPU
//   0x040001A8 CARD_COMMAND 8 x 8-bit per CPU (write-only, reads as zero)
//   0x040001B0 Seed0 low   32-bit per CPU
//   0x040001B4 Seed1 low   32-bit per CPU
//   0x040001B8 Seed0 high  16-bit per CPU (bits 0-6 stored)
//   0x040001BA Seed1 high  16-bit per CPU (bits 0-6 stored)
//   0x04000204 EXMEMCNT    16-bit both CPUs (shared upper bits, local low 7 bits)
//   0x04100010 Data port   32-bit per CPU view
//
// Unencrypted command decoding is implemented for 9F (HIGH-Z), 00 (header
// region), 90 (chip ID) and 3C (activate KEY1). 3D, 3E, A0 and any other
// unencrypted command are unsupported and return a HIGH-Z (0xFF) stream
// without changing state.
//
// KEY1 uses a user-supplied copy of the 0x1048-byte NDS key table (18 P words
// followed by four 256-word S boxes). loadKeyTable() accepts exactly that many
// bytes; without it, 3C still enters KEY1 mode but encrypted KEY1/KEY2 commands
// cannot be decoded and deterministically return the KEY1 dummy stream followed
// by KEY2-encrypted zero bytes without fabricating ROM data.
//
// KEY2 uses the documented 39-bit x/y stream registers. A KEY2-active command
// consumes 8 stream bytes: when ROMCTRL bit 22 is set, the CPU-written command
// bytes are plaintext and are used as written; when clear, the CPU-written
// bytes are XORed with the stream to recover the command. Each KEY2 response
// byte advances the stream once; when ROMCTRL bit 13 is set the CPU sees the
// plaintext byte, otherwise the encrypted stream byte. This coherent shared
// stream is a deterministic emulator model of the hardware's transparent
// command/data encryption.
//
// Transfer timing (master cycles): byte clock = 5 (ROMCTRL bit 27 = 0) or 8
// (bit 27 = 1). cmdDelay = 8 + gap1 + (length != 0 ? gap2 : 0) byte clocks.
// The first data word is due at start + byteClock * (cmdDelay + 4); later
// words are due at the previous due time + byteClock * (4 + gap2 when the next
// byte position is a multiple of 0x200). A 2-word FIFO holds received words;
// when full, production stalls until a read frees a slot. For a non-zero data
// length, the transfer completes and raises IRQ 19 only after the final word
// has been read; for length 0 it completes after byteClock * cmdDelay cycles.
// SPI bytes take 64 << baud master cycles and complete in tick().
class GameCardController {
public:
    static constexpr unsigned kSlotCount = 2u;
    static constexpr unsigned kArm9Slot = 0u;
    static constexpr unsigned kArm7Slot = 1u;

    static constexpr std::uint32_t kAuxSpiCntAddress = 0x040001A0u;
    static constexpr std::uint32_t kAuxSpiDataAddress = 0x040001A2u;
    static constexpr std::uint32_t kRomCtrlAddress = 0x040001A4u;
    static constexpr std::uint32_t kCommandAddress = 0x040001A8u;
    static constexpr std::uint32_t kSeed0LowAddress = 0x040001B0u;
    static constexpr std::uint32_t kSeed1LowAddress = 0x040001B4u;
    static constexpr std::uint32_t kSeed0HighAddress = 0x040001B8u;
    static constexpr std::uint32_t kSeed1HighAddress = 0x040001BAu;
    static constexpr std::uint32_t kDataAddress = 0x04100010u;
    static constexpr std::uint32_t kExmemCntAddress = 0x04000204u;

    static constexpr std::uint16_t kAuxSpiCntWriteMask = 0xE043u;
    static constexpr std::uint32_t kRomCtrlWriteMask = 0x7F7F7FFFu;
    static constexpr std::uint16_t kExmemCntResetValue = 0x6000u;
    static constexpr std::uint16_t kExmemCntArm9WriteMask = 0x88FFu;
    static constexpr std::uint16_t kExmemCntLocalMask = 0x007Fu;
    static constexpr std::uint16_t kExmemCntSharedMask = 0xFF80u;

    static constexpr std::uint32_t kKeyTableSize = 0x1048u;
    static constexpr std::uint32_t kKey1DummyBytes = 0x910u;

    static constexpr unsigned kTransferIrqBit = 19u;
    static constexpr unsigned kIreqMcIrqBit = 20u;

    // callback(context, slot, irqBit): slot 0 = ARM9, 1 = ARM7. Bit 19 is
    // raised for the transfer-owning CPU when that CPU's AUXSPICNT bit 14 is
    // set; bit 20 is raised for both slots on mount/unmount.
    using IrqCallback = void (*)(void* context, unsigned slot, unsigned bit);

    GameCardController() noexcept;

    GameCardController(const GameCardController&) = delete;
    GameCardController& operator=(const GameCardController&) = delete;
    GameCardController(GameCardController&&) = delete;
    GameCardController& operator=(GameCardController&&) = delete;

    // Resets both register banks, protocol/encryption state, FIFO, timing and
    // active transfers. The mounted cartridge and user key table are retained.
    void reset() noexcept;

    // Direct-boot helper: puts the cartridge side into the post-BIOS KEY2
    // main-data state (the state normally reached by the BIOS card commands)
    // so games can immediately issue KEY2 commands such as B7/B8. Cancels any
    // active transfer and resets the default KEY2 stream; the mounted
    // cartridge, SPI state and user key table are retained.
    void setupDirectBoot() noexcept;

    void attachIrq(IrqCallback callback, void* context) noexcept;

    // --- User-supplied KEY1 key table (0x1048 bytes exactly) --------------
    bool loadKeyTable(const std::uint8_t* data, std::size_t size) noexcept;
    void clearKeyTable() noexcept;
    bool hasKeyTable() const noexcept { return keyTableLoaded_; }

    // Direct-boot helper: decrypts the KEY1-encrypted first 2 KiB of a DS
    // secure area in place. secureArea points at the secure-area bytes (ROM
    // 0x4000..0x47FF in a ROM copy) and gameCode is the four header bytes at
    // 0x0C..0x0F in little-endian order. The first 8 bytes are decrypted with
    // the level-2 schedule and checked for "encryObj"; the remaining 0x7F8
    // bytes use the level-3 schedule. On success the verified ID is replaced
    // with E7FFDEFFh twice, matching BIOS behaviour. Plain data (an existing
    // "encryObj"/E7FFDEFF ID or an all-zero block) is left untouched and
    // reported as success; without a key table, or when encrypted data does
    // not decrypt to "encryObj", the bytes are left unchanged and false is
    // returned. The live KEY1 command schedule is saved and restored around
    // the operation.
    bool decryptSecureArea(std::uint8_t* secureArea, std::size_t size,
                           std::uint32_t gameCode) noexcept;

    // --- Cartridge mounting (storage stays in the cartridge) --------------
    // Non-owning pointer: the cartridge must outlive its mount. Passing
    // nullptr unmounts. Mounting or unmounting cancels an active transfer/SPI
    // operation, resets cartridge-side protocol/encryption state and raises
    // the media-change IRQ (bit 20) on both CPUs.
    void mount(Cartridge* cartridge) noexcept;
    // Convenience wrapper that stores a non-owning RomImage view over user
    // bytes inside the controller. Returns false (and leaves the slot
    // unchanged) if the image is empty or too large.
    bool mountRom(const std::uint8_t* data, std::size_t size) noexcept;
    void unmount() noexcept;
    const Cartridge* cartridge() const noexcept { return cartridge_; }
    bool mounted() const noexcept { return cartridge_ != nullptr; }

    // --- Master-clock tick ------------------------------------------------
    // Must be called once per master cycle before DMA/CPU slots. Updates
    // currentCycle(), finishes due SPI byte transfers and clocks due data
    // words / zero-length completions.
    void tick(std::uint64_t cycle) noexcept;

    // --- EXMEMCNT ---------------------------------------------------------
    std::uint16_t readExmemCnt(unsigned slot) const noexcept;
    void writeExmemCnt(unsigned slot, std::uint16_t value) noexcept;
    // True when EXMEMCNT bit 11 connects this slot's CPU to the cartridge.
    bool slotOwnsCard(unsigned slot) const noexcept;

    // --- Per-slot registers -----------------------------------------------
    std::uint16_t readAuxSpiCnt(unsigned slot) const noexcept;
    void writeAuxSpiCnt(unsigned slot, std::uint16_t value) noexcept;
    std::uint8_t readAuxSpiData(unsigned slot) const noexcept;
    void writeAuxSpiData(unsigned slot, std::uint8_t value) noexcept;

    std::uint32_t readRomCtrl(unsigned slot) const noexcept;
    void writeRomCtrl(unsigned slot, std::uint32_t value) noexcept;

    // Command bytes are write-only; reads deterministically return zero.
    std::uint8_t readCommand(unsigned slot, unsigned index) const noexcept;
    void writeCommand(unsigned slot, unsigned index, std::uint8_t value) noexcept;

    // seedIndex 0 = Seed0, 1 = Seed1.
    std::uint32_t readSeedLow(unsigned slot, unsigned seedIndex) const noexcept;
    void writeSeedLow(unsigned slot, unsigned seedIndex, std::uint32_t value) noexcept;
    std::uint16_t readSeedHigh(unsigned slot, unsigned seedIndex) const noexcept;
    void writeSeedHigh(unsigned slot, unsigned seedIndex, std::uint16_t value) noexcept;

    // Data port: pops the next 32-bit little-endian word from the 2-word FIFO,
    // advancing the FIFO. Returns 0xFFFFFFFF when the slot does not own the
    // card, no read transfer is active for it, or the FIFO is empty. Writes
    // are accepted by the bus but ignored (WR=1 transfers are unsupported and
    // complete deterministically with no data).
    std::uint32_t readData(unsigned slot) noexcept;
    void writeData(unsigned slot, std::uint32_t value) noexcept;

    // --- Status -----------------------------------------------------------
    bool transferBusy() const noexcept { return transfer_.active; }
    bool dataReady(unsigned slot) const noexcept;
    bool spiBusy(unsigned slot) const noexcept;

private:
    enum class Phase : std::uint8_t {
        Unencrypted,
        Key1,
        Key2,
        Key2Stuck,
        Key2Disabled,
    };

    enum class ResponseKind : std::uint8_t {
        HighZ,
        Header,
        ChipIdRaw,
        Key1ChipId,
        Key1SecureBlock,
        Key1Key2Init,
        Key1Key2Zeros,
        Key1RawZeros,
        Key2Data,
        Key2ChipId,
        Key2Zeros,
        RawZeros,
    };

    struct Slot {
        std::uint16_t auxSpiCnt = 0u;
        std::uint8_t spiData = 0u;
        std::uint32_t romCtrl = 0u;
        bool resetReleased = false;
        std::array<std::uint8_t, 8> command{};
        std::uint32_t seedLow[2] = {0u, 0u};
        std::uint16_t seedHigh[2] = {0u, 0u};

        bool spiBusy = false;
        std::uint64_t spiBusyUntil = 0u;

        std::uint32_t fifo[2] = {0u, 0u};
        unsigned fifoCount = 0u;
        unsigned fifoHead = 0u;
    };

    struct Transfer {
        bool active = false;
        unsigned owner = kArm9Slot;
        bool writeTransfer = false;
        ResponseKind kind = ResponseKind::HighZ;

        std::uint32_t totalWords = 0u;
        std::uint32_t wordsProduced = 0u;
        std::uint64_t startCycle = 0u;
        std::uint64_t nextWordCycle = 0u;
        std::uint64_t endCycle = 0u;
        std::uint32_t byteClock = 5u;
        std::uint32_t gap2 = 0u;
        std::uint32_t cmdDelay = 0u;

        // KEY1 commands: 0x910 dummy bytes precede the payload. Pending
        // state changes take effect only after all dummy bytes are generated.
        std::uint32_t dummyTotal = 0u;
        std::uint32_t dummyProduced = 0u;
        bool applyPhaseAfterDummy = false;
        Phase pendingPhase = Phase::Unencrypted;
        bool applySeedAfterDummy = false;
        std::uint64_t pendingSeed0 = 0u;
        std::uint64_t pendingSeed1 = 0u;
        std::uint32_t payloadPos = 0u;

        std::uint32_t headerAddr = 0u;
        std::uint32_t secureBlock = 0u;
        std::uint32_t dataAddr = 0u;
    };

    static bool validSlot(unsigned slot) noexcept;
    static bool usesKey2Response(ResponseKind kind) noexcept;
    static std::uint64_t reverseBits39(std::uint64_t value) noexcept;

    // KEY1 key schedule (stored as decoded little-endian 32-bit words).
    void buildKey1Schedule(std::uint32_t idcode) noexcept;
    void key1EncryptBlock(std::uint32_t words[2]) const noexcept;
    void key1DecryptBlock(std::uint32_t words[2]) const noexcept;
    void key1ApplyKeycode(std::uint32_t keycode[3], unsigned moduloWords) noexcept;
    std::array<std::uint8_t, 8> key1DecryptCommand(
        const std::array<std::uint8_t, 8>& command) const noexcept;

    // KEY2 stream.
    void resetKey2State() noexcept;
    void applyKey2Seeds(std::uint64_t seed0, std::uint64_t seed1) noexcept;
    void applyKey2SeedFromSlot(unsigned slot) noexcept;
    std::uint8_t key2Step() noexcept;

    // Cartridge/protocol state.
    void resetCartridgeState() noexcept;
    void resetSlotRegisters(Slot& slot) noexcept;
    void raiseIrq(unsigned slot, unsigned bit) noexcept;
    void cancelActiveTransfer() noexcept;
    void cancelSpi(unsigned slot) noexcept;
    void deselectBackup() noexcept;
    void onOwnerChanged() noexcept;
    void finishSpi(unsigned slot) noexcept;

    void tryStartTransfer(unsigned slot) noexcept;
    void decodeCommand(unsigned slot) noexcept;
    std::uint8_t nextResponseByte() noexcept;
    std::uint8_t emitKey2(std::uint8_t plain) noexcept;
    std::uint8_t romByte(std::uint32_t address) const noexcept;
    std::uint32_t chipId() const noexcept;
    std::uint32_t mappedDataAddress(std::uint32_t rawAddress) const noexcept;
    void tickTransfer(std::uint64_t cycle) noexcept;
    void completeTransfer() noexcept;

    Slot slots_[kSlotCount]{};
    Transfer transfer_{};
    std::uint64_t currentCycle_ = 0u;

    std::uint16_t exmemCntArm9_ = kExmemCntResetValue;
    std::uint16_t exmemCntArm7_ = kExmemCntResetValue;

    Cartridge* cartridge_ = nullptr;
    RomImage romView_{};
    bool spiSelected_ = false;

    IrqCallback irqCallback_ = nullptr;
    void* irqContext_ = nullptr;

    bool keyTableLoaded_ = false;
    std::array<std::uint32_t, 0x412> keyTable_{};
    std::array<std::uint32_t, 0x412> key1Schedule_{};

    Phase phase_ = Phase::Unencrypted;
    bool key1Available_ = false;

    // 39-bit KEY2 x/y registers (upper bits always masked to 39 bits).
    std::uint64_t key2X_ = 0u;
    std::uint64_t key2Y_ = 0u;
};

}  // namespace duet::cart
