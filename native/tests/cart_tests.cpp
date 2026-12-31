#include "duet/cart/game_card.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

#include "duet/cart/backup_chip.h"
#include "duet/cart/cartridge.h"
#include "key1_fixture.h"
#include "test_support.h"

namespace {

using duet::cart::BackupMemory;
using duet::cart::BackupStorage;
using duet::cart::Cartridge;
using duet::cart::EepromBackupMemory;
using duet::cart::FlashBackupMemory;
using duet::cart::FramBackupMemory;
using duet::cart::GameCardController;
using duet::cart::RomImage;
using namespace duet::test::key1;

struct IrqEvent {
    unsigned slot;
    unsigned bit;
};

const std::array<std::uint8_t, GameCardController::kKeyTableSize>& syntheticKeyTable() {
    static const std::array<std::uint8_t, GameCardController::kKeyTableSize> table = [] {
        std::array<std::uint8_t, GameCardController::kKeyTableSize> t{};
        for (std::size_t i = 0u; i < t.size(); ++i) {
            t[i] = static_cast<std::uint8_t>(
                (i * 73u + (i >> 8) * 19u + 5u) & 0xFFu);
        }
        return t;
    }();
    return table;
}

void fillSyntheticRom(std::vector<std::uint8_t>& rom, std::size_t size = 0x10000u) {
    rom.resize(size);
    for (std::size_t i = 0u; i < size; ++i) {
        rom[i] = static_cast<std::uint8_t>(
            (i * 29u + (i >> 8) * 7u + 3u) & 0xFFu);
    }
    if (size > 0x14u) {
        rom[0x0C] = 0x41u;  // "ABCD" gamecode
        rom[0x0D] = 0x42u;
        rom[0x0Eu] = 0x43u;
        rom[0x0Fu] = 0x44u;
        rom[0x13] = 0x05u;  // seed table index 5 -> 0x8F
    }
    if (size > 0x64u) {
        rom[0x60] = 0x78u;  // chip ID 0x12345678
        rom[0x61] = 0x56u;
        rom[0x62] = 0x34u;
        rom[0x63] = 0x12u;
    }
}

std::uint32_t romWord(const std::vector<std::uint8_t>& rom, std::size_t offset) {
    std::uint32_t value = 0u;
    for (unsigned b = 0u; b < 4u; ++b) {
        const std::size_t index = offset + b;
        const std::uint8_t byte = index < rom.size() ? rom[index] : 0xFFu;
        value |= static_cast<std::uint32_t>(byte) << (b * 8u);
    }
    return value;
}

class FakeBackup final : public BackupMemory {
public:
    int resets = 0;
    bool selected = false;
    std::vector<bool> selectLog;
    std::vector<std::uint8_t> transfers;
    std::uint8_t responseXor = 0xAAu;

    void reset() noexcept override {
        ++resets;
        selected = false;
    }

    void setChipSelect(bool value) noexcept override {
        selected = value;
        selectLog.push_back(value);
    }

    std::uint8_t transfer(std::uint8_t out) noexcept override {
        transfers.push_back(out);
        return static_cast<std::uint8_t>(out ^ responseXor);
    }
};

class TestCartridge final : public Cartridge {
public:
    std::vector<std::uint8_t> rom;
    FakeBackup backup;
    bool hasBackup = true;
    int resets = 0;

    std::uint32_t size() const noexcept override {
        return static_cast<std::uint32_t>(rom.size());
    }

    std::uint8_t readByte(std::uint32_t offset) const noexcept override {
        if (offset >= rom.size()) {
            return 0xFFu;
        }
        return rom[offset];
    }

    std::uint32_t chipId() const noexcept override {
        if (rom.size() < 0x64u) {
            return 0xFFFFFFFFu;
        }
        return romWord(rom, 0x60u);
    }

    void reset() noexcept override { ++resets; }

    BackupMemory* backupMemory() noexcept override {
        return hasBackup ? &backup : nullptr;
    }
};

struct Harness {
    GameCardController gc;
    TestCartridge cart;
    std::uint64_t now = 0u;
    std::vector<IrqEvent> events;

    explicit Harness(bool withTable = true) {
        fillSyntheticRom(cart.rom);
        gc.attachIrq(&Harness::irqCallback, this);
        if (withTable) {
            const auto& table = syntheticKeyTable();
            DUET_CHECK(gc.loadKeyTable(table.data(), table.size()));
        }
        gc.tick(0u);
        gc.mount(&cart);
        events.clear();
    }

    static void irqCallback(void* context, unsigned slot, unsigned bit) {
        static_cast<Harness*>(context)->events.push_back({slot, bit});
    }

    void tick() {
        ++now;
        gc.tick(now);
    }

    void runTo(std::uint64_t target) {
        while (now < target) {
            tick();
        }
    }
};

void resetController(Harness& h) {
    h.gc.reset();
    h.now = 0u;
    h.gc.tick(0u);
    h.events.clear();
}

bool waitReady(Harness& h, unsigned slot, std::uint32_t maxCycles = 2000000u) {
    const std::uint64_t limit = h.now + maxCycles;
    while (!h.gc.dataReady(slot)) {
        if (h.now >= limit) {
            return false;
        }
        h.tick();
    }
    return true;
}

std::uint32_t takeWord(Harness& h, unsigned slot, std::uint32_t maxCycles = 2000000u) {
    if (!waitReady(h, slot, maxCycles)) {
        DUET_CHECK(false);
        return 0u;
    }
    return h.gc.readData(slot);
}

void skipWords(Harness& h, unsigned slot, unsigned count) {
    for (unsigned i = 0u; i < count; ++i) {
        (void)takeWord(h, slot);
    }
}

void programCommand(Harness& h, unsigned slot,
                    const std::array<std::uint8_t, 8>& command) {
    for (unsigned i = 0u; i < 8u; ++i) {
        h.gc.writeCommand(slot, i, command[i]);
    }
}

const std::array<std::uint8_t, 8> kCmdHeaderZero = {0x00u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
const std::array<std::uint8_t, 8> kCmd9F = {0x9Fu, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
const std::array<std::uint8_t, 8> kCmd90 = {0x90u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
const std::array<std::uint8_t, 8> kCmd3C = {0x3Cu, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
const std::array<std::uint8_t, 8> kCmdB8 = {0xB8u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};

const std::array<std::uint8_t, 8> kCipher1x = {0x1Du, 0x22u, 0xBFu, 0xB0u,
                                               0x7Cu, 0xBCu, 0x99u, 0xBCu};
const std::array<std::uint8_t, 8> kCipher2x = {0x3Cu, 0x3Fu, 0x04u, 0x60u,
                                               0x57u, 0xEFu, 0x38u, 0x01u};
const std::array<std::uint8_t, 8> kCipher4x = {0x35u, 0x17u, 0xF4u, 0x7Au,
                                               0x05u, 0x50u, 0x46u, 0xD9u};
const std::array<std::uint8_t, 8> kCipher6x = {0xA7u, 0x53u, 0xBBu, 0x4Bu,
                                               0xE7u, 0x31u, 0x2Du, 0x5Au};
const std::array<std::uint8_t, 8> kCipherAx = {0xC5u, 0x56u, 0x8Cu, 0x7Au,
                                               0xFCu, 0x22u, 0x16u, 0x28u};
const std::array<std::uint8_t, 8> kCipherBad = {0xA9u, 0x9Fu, 0x7Fu, 0x9Cu,
                                                0x8Au, 0x59u, 0xBEu, 0x53u};

void enterKey1(Harness& h) {
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd3C);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u);  // length 0, due at 40
    h.runTo(40u);
    DUET_CHECK(!h.gc.transferBusy());
}

void startKey1Command(Harness& h, const std::array<std::uint8_t, 8>& command,
                      std::uint32_t blockSize, std::uint32_t flags = 0u) {
    programCommand(h, 0u, command);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u |
                              (blockSize << 24u) | flags);
}

void enterKey2(Harness& h) {
    enterKey1(h);
    startKey1Command(h, kCipher4x, 4u);
    for (unsigned k = 0u; k < 1024u; ++k) {
        const std::uint32_t word = takeWord(h, 0u);
        if (k == 0u) {
            DUET_CHECK(word == 0x813AC5FFu);
        } else if (k == 580u) {
            DUET_CHECK(word == 0x7E954BAFu);
        } else if (k == 581u) {
            DUET_CHECK(word == 0x22F134A9u);
        }
    }
    DUET_CHECK(!h.gc.transferBusy());
}

void startKey2Command(Harness& h, const std::array<std::uint8_t, 8>& command,
                      std::uint32_t blockSize, std::uint32_t flags = 0u) {
    programCommand(h, 0u, command);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u |
                              (blockSize << 24u) | flags);
}

// ---------------------------------------------------------------------------

void testRomImageAndCartridge() {
    RomImage image;
    DUET_CHECK(image.size() == 0u);
    DUET_CHECK(image.data() == nullptr);
    DUET_CHECK(image.readByte(0u) == 0xFFu);
    DUET_CHECK(image.chipId() == 0xFFFFFFFFu);
    DUET_CHECK(image.gameCode() == 0xFFFFFFFFu);
    image.clear();
    DUET_CHECK(image.size() == 0u);

    std::vector<std::uint8_t> rom;
    fillSyntheticRom(rom);
    image.setImage(rom.data(), rom.size());
    DUET_CHECK(image.size() == 0x10000u);
    DUET_CHECK(image.data() == rom.data());
    DUET_CHECK(image.byteSize() == 0x10000u);
    DUET_CHECK(image.readByte(0u) == rom[0]);
    DUET_CHECK(image.readByte(0xFFFEu) == rom[0xFFFEu]);
    DUET_CHECK(image.readByte(0xFFFFu) == rom[0xFFFFu]);
    DUET_CHECK(image.readByte(0x10000u) == 0xFFu);
    DUET_CHECK(image.readByte(0xFFFFFFFFu) == 0xFFu);
    DUET_CHECK(image.chipId() == 0x12345678u);
    DUET_CHECK(image.gameCode() == 0x44434241u);
    DUET_CHECK(image.headerByte(0x13u) == 0x05u);
    DUET_CHECK(image.headerByte(0x10000u) == 0xFFu);

    // A short image has no complete chip ID header.
    image.setImage(rom.data(), 0x63u);
    DUET_CHECK(image.size() == 0x63u);
    DUET_CHECK(image.chipId() == 0xFFFFFFFFu);
    DUET_CHECK(image.readByte(0x62u) == rom[0x62u]);
    DUET_CHECK(image.readByte(0x63u) == 0xFFu);
    DUET_CHECK(image.gameCode() == 0x44434241u);

    // Invalid sizes clear the view instead of keeping a partial image.
    image.setImage(nullptr, 16u);
    DUET_CHECK(image.size() == 0u);
    DUET_CHECK(image.data() == nullptr);
    image.setImage(rom.data(), 0u);
    DUET_CHECK(image.size() == 0u);
    if (sizeof(std::size_t) > 4u) {
        image.setImage(rom.data(), static_cast<std::size_t>(0x100000000ull));
        DUET_CHECK(image.size() == 0u);
        DUET_CHECK(image.data() == nullptr);
    }

    // A missing header byte reads as 0xFF in the gamecode helper.
    image.setImage(rom.data(), 0x0Du);
    DUET_CHECK(image.readByte(0x0Cu) == 0x41u);
    DUET_CHECK(image.gameCode() == 0xFFFFFF41u);

    TestCartridge cartridge;
    fillSyntheticRom(cartridge.rom, 0x2000u);
    cartridge.hasBackup = false;
    DUET_CHECK(cartridge.backupMemory() == nullptr);
    DUET_CHECK(cartridge.size() == 0x2000u);
    DUET_CHECK(cartridge.chipId() == 0x12345678u);
    DUET_CHECK(cartridge.readByte(0x1FFFu) == cartridge.rom[0x1FFFu]);
    DUET_CHECK(cartridge.readByte(0x2000u) == 0xFFu);
    cartridge.hasBackup = true;
    DUET_CHECK(cartridge.backupMemory() == &cartridge.backup);
}

void testKeyTableLoading() {
    Harness h(false);
    DUET_CHECK(!h.gc.hasKeyTable());
    const auto& table = syntheticKeyTable();
    DUET_CHECK(!h.gc.loadKeyTable(nullptr, table.size()));
    DUET_CHECK(!h.gc.loadKeyTable(table.data(), table.size() - 1u));
    DUET_CHECK(!h.gc.loadKeyTable(table.data(), table.size() + 1u));
    DUET_CHECK(!h.gc.hasKeyTable());
    DUET_CHECK(h.gc.loadKeyTable(table.data(), table.size()));
    DUET_CHECK(h.gc.hasKeyTable());
    // A failed reload must not discard an already loaded table.
    DUET_CHECK(!h.gc.loadKeyTable(nullptr, 0u));
    DUET_CHECK(h.gc.hasKeyTable());

    // Retained across reset, mount and unmount.
    resetController(h);
    DUET_CHECK(h.gc.hasKeyTable());
    h.gc.mount(&h.cart);
    h.events.clear();
    DUET_CHECK(h.gc.hasKeyTable());
    h.gc.unmount();
    h.events.clear();
    DUET_CHECK(h.gc.hasKeyTable());

    h.gc.clearKeyTable();
    DUET_CHECK(!h.gc.hasKeyTable());
    h.gc.clearKeyTable();
    DUET_CHECK(!h.gc.hasKeyTable());
}

void testSecureAreaDecryption() {
    const auto& table = syntheticKeyTable();
    constexpr std::uint32_t kGameCode = 0x44434241u;  // "ABCD"
    const std::array<std::uint8_t, 8> destroyed = {
        0xFFu, 0xDEu, 0xFFu, 0xE7u, 0xFFu, 0xDEu, 0xFFu, 0xE7u};

    const std::array<std::uint8_t, 0x800> plain = makePlainSecureArea();
    const std::array<std::uint8_t, 0x800> encrypted =
        makeEncryptedSecureArea(kGameCode, table);
    // The fixture must not accidentally stay plaintext.
    DUET_CHECK(std::memcmp(encrypted.data(), "encryObj", 8u) != 0);
    DUET_CHECK(std::memcmp(encrypted.data() + 8u, plain.data() + 8u, 0x100u) != 0);

    // Round trip with a loaded key table: ID is verified and replaced by the
    // BIOS destroyed marker, and the rest decrypts to the original payload.
    {
        Harness h(true);
        std::array<std::uint8_t, 0x800> area = encrypted;
        DUET_CHECK(h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        DUET_CHECK(std::memcmp(area.data(), destroyed.data(), 8u) == 0);
        DUET_CHECK(std::memcmp(area.data() + 8u, plain.data() + 8u,
                               area.size() - 8u) == 0);
        // Decrypting the already-destroyed result is a no-op reported as
        // success (the plain/destroyed early-out).
        const auto again = area;
        DUET_CHECK(h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        DUET_CHECK(area == again);

        // A second independent encryption with a different game code works
        // too: the schedule follows the supplied game code, not the header.
        constexpr std::uint32_t kOtherCode = 0x5A595857u;  // "WXYZ"
        auto area2 = makeEncryptedSecureArea(kOtherCode, table);
        DUET_CHECK(h.gc.decryptSecureArea(area2.data(), area2.size(), kOtherCode));
        DUET_CHECK(std::memcmp(area2.data(), destroyed.data(), 8u) == 0);
        DUET_CHECK(std::memcmp(area2.data() + 8u, plain.data() + 8u,
                               area2.size() - 8u) == 0);
    }

    // Without a key table the bytes are left untouched and failure reported.
    {
        Harness h(false);
        std::array<std::uint8_t, 0x800> area = encrypted;
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        DUET_CHECK(area == encrypted);
    }

    // Wrong game code fails the ID check and leaves every byte unchanged,
    // including the data that would have used the level-3 schedule.
    {
        Harness h(true);
        std::array<std::uint8_t, 0x800> area = encrypted;
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), area.size(),
                                           kGameCode ^ 1u));
        DUET_CHECK(area == encrypted);
        // A single corrupted ciphertext byte in the ID block fails likewise.
        area = encrypted;
        area[3] ^= 0x40u;
        const auto damaged = area;
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        DUET_CHECK(area == damaged);
    }

    // Plaintext and homebrew-style zero secure areas are accepted unchanged
    // even without a key table.
    {
        Harness h(false);
        std::array<std::uint8_t, 0x800> area = plain;
        DUET_CHECK(h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        DUET_CHECK(area == plain);
        area.fill(0u);
        DUET_CHECK(h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        for (const std::uint8_t byte : area) {
            DUET_CHECK(byte == 0u);
        }
        // Destroyed marker with arbitrary trailing bytes is also left alone.
        std::array<std::uint8_t, 0x800> marked = encrypted;
        std::memcpy(marked.data(), destroyed.data(), 8u);
        const auto before = marked;
        DUET_CHECK(h.gc.decryptSecureArea(marked.data(), marked.size(), kGameCode));
        DUET_CHECK(marked == before);
    }

    // Size and pointer validation: a secure area needs the full 2 KiB.
    {
        Harness h(true);
        std::array<std::uint8_t, 0x800> area = encrypted;
        DUET_CHECK(!h.gc.decryptSecureArea(nullptr, 0x800u, kGameCode));
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), 0u, kGameCode));
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), 0x7FFu, kGameCode));
        DUET_CHECK(area == encrypted);
        // Larger buffers are accepted; only the first 2 KiB is touched.
        std::array<std::uint8_t, 0x840> bigger{};
        std::memcpy(bigger.data(), encrypted.data(), encrypted.size());
        for (std::size_t i = 0x800u; i < bigger.size(); ++i) {
            bigger[i] = static_cast<std::uint8_t>(0xE0u + (i & 0x0Fu));
        }
        const auto tail = bigger;
        DUET_CHECK(h.gc.decryptSecureArea(bigger.data(), bigger.size(), kGameCode));
        DUET_CHECK(std::memcmp(bigger.data(), destroyed.data(), 8u) == 0);
        DUET_CHECK(std::memcmp(bigger.data() + 8u, plain.data() + 8u,
                               encrypted.size() - 8u) == 0);
        DUET_CHECK(std::memcmp(bigger.data() + 0x800u, tail.data() + 0x800u,
                               bigger.size() - 0x800u) == 0);
    }

    // The live KEY1 command schedule is saved and restored: after decrypting
    // a secure area mid-session the next encrypted command still decrypts
    // with the same schedule (known 1x command vector).
    {
        Harness h(true);
        enterKey1(h);
        std::array<std::uint8_t, 0x800> area = encrypted;
        DUET_CHECK(h.gc.decryptSecureArea(area.data(), area.size(), kGameCode));
        startKey1Command(h, kCipher1x, 4u);
        DUET_CHECK(takeWord(h, 0u) == 0x813AC5FFu);
        skipWords(h, 0u, 579u);
        DUET_CHECK(takeWord(h, 0u) == 0xB72EE3D5u);
        DUET_CHECK(takeWord(h, 0u) == 0xFDB31E7Bu);
    }

    // A failed decrypt mid-session also restores the live schedule.
    {
        Harness h(true);
        enterKey1(h);
        std::array<std::uint8_t, 0x800> area = encrypted;
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), area.size(),
                                           kGameCode ^ 1u));
        DUET_CHECK(!h.gc.decryptSecureArea(area.data(), 0x7FFu, kGameCode));
        startKey1Command(h, kCipher1x, 4u);
        DUET_CHECK(takeWord(h, 0u) == 0x813AC5FFu);
        skipWords(h, 0u, 579u);
        DUET_CHECK(takeWord(h, 0u) == 0xB72EE3D5u);
    }
}

void testRegisterBanksAndMasks() {
    Harness h(false);
    resetController(h);
    DUET_CHECK(h.gc.readAuxSpiCnt(0u) == 0u);
    DUET_CHECK(h.gc.readAuxSpiCnt(1u) == 0u);
    DUET_CHECK(h.gc.readAuxSpiData(0u) == 0u);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0u);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0x6000u);
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0x6000u);
    DUET_CHECK(h.gc.readSeedLow(0u, 0u) == 0u);
    DUET_CHECK(h.gc.readSeedHigh(0u, 0u) == 0u);
    DUET_CHECK(!h.gc.slotOwnsCard(0u) == false);
    DUET_CHECK(!h.gc.slotOwnsCard(1u));

    // Invalid slot/index queries are deterministic and safe.
    DUET_CHECK(h.gc.readAuxSpiCnt(2u) == 0u);
    DUET_CHECK(h.gc.readAuxSpiData(2u) == 0u);
    DUET_CHECK(h.gc.readRomCtrl(2u) == 0u);
    DUET_CHECK(h.gc.readExmemCnt(2u) == 0u);
    DUET_CHECK(!h.gc.slotOwnsCard(2u));
    DUET_CHECK(h.gc.readSeedLow(2u, 0u) == 0u);
    DUET_CHECK(h.gc.readSeedLow(0u, 2u) == 0u);
    DUET_CHECK(h.gc.readSeedHigh(2u, 0u) == 0u);
    DUET_CHECK(h.gc.readSeedHigh(0u, 2u) == 0u);
    DUET_CHECK(h.gc.readCommand(2u, 0u) == 0u);
    DUET_CHECK(h.gc.readData(2u) == 0xFFFFFFFFu);
    DUET_CHECK(!h.gc.dataReady(2u));
    DUET_CHECK(!h.gc.spiBusy(2u));
    h.gc.writeAuxSpiCnt(2u, 0xFFFFu);
    h.gc.writeAuxSpiData(2u, 0xFFu);
    h.gc.writeRomCtrl(2u, 0xFFFFFFFFu);
    h.gc.writeCommand(2u, 0u, 0xAAu);
    h.gc.writeCommand(0u, 8u, 0xAAu);
    h.gc.writeSeedLow(2u, 0u, 0xAAu);
    h.gc.writeSeedHigh(0u, 2u, 0xAAu);
    h.gc.writeData(2u, 0xAAu);
    DUET_CHECK(h.gc.readAuxSpiCnt(2u) == 0u);
    DUET_CHECK(h.gc.readRomCtrl(2u) == 0u);

    // AUXSPICNT mask and independent per-CPU banks; busy bit 7 is read-only.
    h.gc.writeAuxSpiCnt(0u, 0xFFFFu);
    DUET_CHECK(h.gc.readAuxSpiCnt(0u) == 0xE043u);
    DUET_CHECK(h.gc.readAuxSpiCnt(1u) == 0u);
    h.gc.writeAuxSpiCnt(1u, 0x0040u);
    DUET_CHECK(h.gc.readAuxSpiCnt(1u) == 0x0040u);
    DUET_CHECK(h.gc.readAuxSpiCnt(0u) == 0xE043u);
    // Busy bit 7 cannot be written, only reflects an active SPI transfer.
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x2000u);
    h.gc.writeAuxSpiData(0u, 0x5Au);
    DUET_CHECK((h.gc.readAuxSpiCnt(0u) & 0x0080u) != 0u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.tick();

    // ROMCTRL stored mask excludes bit 15 (write-only seed apply), bit 23
    // (read-only DRQ) and bit 31 (read-only start status).
    resetController(h);
    h.gc.writeRomCtrl(0u, 0x5F7F7FFFu);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0x5F7F7FFFu);
    h.gc.writeRomCtrl(0u, 0x00008000u);  // bit 15 only
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0u);
    h.gc.writeRomCtrl(0u, 0x00800000u);  // bit 23 only
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0u);
    // Sticky RESB bit 29: setting is sticky, later clears do not clear it.
    h.gc.writeRomCtrl(0u, 0x20000000u);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0x20000000u);
    h.gc.writeRomCtrl(0u, 0x00000000u);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0x20000000u);
    h.gc.writeRomCtrl(0u, 0x00000001u);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0x20000001u);
    // Per-CPU ROMCTRL banks are independent.
    DUET_CHECK(h.gc.readRomCtrl(1u) == 0u);
    h.gc.writeRomCtrl(1u, 0x20001234u);
    DUET_CHECK(h.gc.readRomCtrl(1u) == 0x20001234u);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0x20000001u);

    // Command bytes are write-only and read back as zero.
    for (unsigned i = 0u; i < 8u; ++i) {
        h.gc.writeCommand(0u, i, static_cast<std::uint8_t>(0xA0u + i));
        h.gc.writeCommand(1u, i, static_cast<std::uint8_t>(0x10u + i));
    }
    for (unsigned i = 0u; i < 8u; ++i) {
        DUET_CHECK(h.gc.readCommand(0u, i) == 0u);
        DUET_CHECK(h.gc.readCommand(1u, i) == 0u);
    }

    // Seed registers: full 32-bit low, 7-bit high, independent per CPU.
    h.gc.writeSeedLow(0u, 0u, 0xAABBCCDDu);
    h.gc.writeSeedLow(0u, 1u, 0x11223344u);
    h.gc.writeSeedHigh(0u, 0u, 0xFFFFu);
    h.gc.writeSeedHigh(0u, 1u, 0x0055u);
    DUET_CHECK(h.gc.readSeedLow(0u, 0u) == 0xAABBCCDDu);
    DUET_CHECK(h.gc.readSeedLow(0u, 1u) == 0x11223344u);
    DUET_CHECK(h.gc.readSeedHigh(0u, 0u) == 0x007Fu);
    DUET_CHECK(h.gc.readSeedHigh(0u, 1u) == 0x0055u);
    DUET_CHECK(h.gc.readSeedLow(1u, 0u) == 0u);
    DUET_CHECK(h.gc.readSeedHigh(1u, 0u) == 0u);
    h.gc.writeSeedLow(1u, 0u, 0x55667788u);
    h.gc.writeSeedHigh(1u, 0u, 0x0003u);
    DUET_CHECK(h.gc.readSeedLow(1u, 0u) == 0x55667788u);
    DUET_CHECK(h.gc.readSeedHigh(1u, 0u) == 0x0003u);
    DUET_CHECK(h.gc.readSeedLow(0u, 0u) == 0xAABBCCDDu);

    // Data port writes are ignored; empty/inactive reads return 0xFFFFFFFF.
    h.gc.writeData(0u, 0x12345678u);
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);
}

void testExmemCntBehaviour() {
    Harness h(false);
    resetController(h);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0x6000u);
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0x6000u);
    DUET_CHECK(h.gc.slotOwnsCard(0u));
    DUET_CHECK(!h.gc.slotOwnsCard(1u));

    // ARM9 write: only bits 15,11,7..0 are writable and bits 13-14 are
    // always set (0x6000); bits 8-10 read zero.
    h.gc.writeExmemCnt(0u, 0xFFFFu);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0xE8FFu);
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0xE880u);
    // ARM7 write updates only its local low 7 bits, not ARM9's local bits.
    h.gc.writeExmemCnt(1u, 0x1234u);
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0xE8B4u);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0xE8FFu);
    // ARM9 write sets shared bits on both but only affects its own local bits.
    h.gc.writeExmemCnt(0u, 0x00000000u);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0x6000u);
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0x6034u);
    // Bits 8-10 are always zero even if written.
    h.gc.writeExmemCnt(0u, 0x0700u);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0x6000u);
    // Ownership bit 11 is shared.
    h.gc.writeExmemCnt(0u, 0x0800u);
    DUET_CHECK(h.gc.slotOwnsCard(0u) == false);
    DUET_CHECK(h.gc.slotOwnsCard(1u));
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0x6834u);
    h.gc.writeExmemCnt(0u, 0x0000u);
    DUET_CHECK(h.gc.slotOwnsCard(0u));
    DUET_CHECK(!h.gc.slotOwnsCard(1u));

    // Ownership change cancels an active transfer silently and prevents the
    // former owner from starting one. Data port returns 0xFFFFFFFF to it.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    h.runTo(60u);
    DUET_CHECK(h.gc.dataReady(0u));
    DUET_CHECK(h.gc.transferBusy());
    h.gc.writeExmemCnt(0u, 0x0800u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(!h.gc.dataReady(0u));
    DUET_CHECK((h.gc.readRomCtrl(0u) & 0x80000000u) == 0u);
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);
    DUET_CHECK(h.events.empty());

    // Re-writing an identical EXMEMCNT value does not disturb a transfer.
    h.gc.writeExmemCnt(0u, 0x0000u);
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    h.runTo(60u);
    DUET_CHECK(h.gc.dataReady(0u));
    h.gc.writeExmemCnt(0u, 0x6000u);
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(h.gc.dataReady(0u));
    DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
    DUET_CHECK(h.events.size() == 1u);
    DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 19u);

    // Non-owner register writes are stored privately but cannot start a
    // transfer or apply seeds; ownership handoff lets ARM7 run the card.
    resetController(h);
    h.gc.writeExmemCnt(0u, 0x0800u);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(!h.gc.transferBusy());
    h.gc.writeAuxSpiCnt(1u, 0x8000u | 0x4000u);
    programCommand(h, 1u, kCmd90);
    h.gc.writeRomCtrl(1u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(h.gc.transferBusy());
    h.runTo(60u);
    DUET_CHECK(h.gc.readData(1u) == 0x12345678u);
    DUET_CHECK(h.events.size() == 1u);
    DUET_CHECK(h.events[0].slot == 1u && h.events[0].bit == 19u);
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);
}

void testStartGatingAndReset() {
    Harness h(false);

    // Slot disabled: no start.
    resetController(h);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK((h.gc.readRomCtrl(0u) & 0x80000000u) == 0u);
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);

    // SPI mode selected: no ROM start.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x2000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(!h.gc.transferBusy());

    // RESB not released: no start until bit 29 has been set.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x80000000u | (7u << 24u));
    DUET_CHECK(!h.gc.transferBusy());
    h.gc.writeRomCtrl(0u, 0x20000000u);  // sticky release, no start
    DUET_CHECK(!h.gc.transferBusy());
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(takeWord(h, 0u) == 0x12345678u);

    // A second start written while busy is ignored; the active command's
    // response is still produced.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(h.gc.transferBusy());
    programCommand(h, 0u, kCmd9F);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == 0x12345678u);
    DUET_CHECK(!h.gc.transferBusy());

    // Reset cancels transfers/SPI, clears registers, resets the mounted
    // cartridge and backup, retains the mount and does not raise IRQ 19.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u | 0x2000u);  // IRQ + SPI mode
    h.gc.writeAuxSpiData(0u, 0x33u);                        // start SPI
    DUET_CHECK(h.gc.spiBusy(0u));
    const int cartResetsBefore = h.cart.resets;
    const int backupResetsBefore = h.cart.backup.resets;
    h.gc.reset();
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.gc.readAuxSpiCnt(0u) == 0u);
    DUET_CHECK(h.gc.readRomCtrl(0u) == 0u);
    DUET_CHECK(h.gc.readExmemCnt(0u) == 0x6000u);
    DUET_CHECK(h.gc.readExmemCnt(1u) == 0x6000u);
    DUET_CHECK(h.gc.mounted());
    DUET_CHECK(h.gc.cartridge() == &h.cart);
    DUET_CHECK(h.cart.resets == cartResetsBefore + 1);
    DUET_CHECK(h.cart.backup.resets == backupResetsBefore + 1);
    DUET_CHECK(h.events.empty());
}

void testUnencryptedCommands() {
    Harness h(false);

    // 9F returns HIGH-Z (0xFF) for every byte.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd9F);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (1u << 24u));
    for (unsigned k = 0u; k < 128u; ++k) {
        DUET_CHECK(takeWord(h, 0u) == 0xFFFFFFFFu);
    }
    DUET_CHECK(!h.gc.transferBusy());

    // 00 reads the header region, masked to 12 bits and cycled.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmdHeaderZero);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0u));
    const std::array<std::uint8_t, 8> cmdHeaderGamecode = {
        0x00u, 0x00u, 0x00u, 0x00u, 0x0Cu, 0u, 0u, 0u};
    programCommand(h, 0u, cmdHeaderGamecode);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == 0x44434241u);
    // 0x100C mirrors to 0x00C because only address bits 11..0 are used.
    const std::array<std::uint8_t, 8> cmdHeaderMirror = {
        0x00u, 0x00u, 0x00u, 0x10u, 0x0Cu, 0u, 0u, 0u};
    programCommand(h, 0u, cmdHeaderMirror);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == 0x44434241u);
    // Offset at the top of the 4 KiB window.
    const std::array<std::uint8_t, 8> cmdHeaderTop = {
        0x00u, 0x00u, 0x00u, 0x0Fu, 0xFCu, 0u, 0u, 0u};
    programCommand(h, 0u, cmdHeaderTop);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0xFFCu));

    // 90 returns the 4-byte chip ID little-endian, repeated.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (1u << 24u));
    for (unsigned k = 0u; k < 128u; ++k) {
        DUET_CHECK(takeWord(h, 0u) == 0x12345678u);
    }
    // A small cartridge whose header is complete still reports its chip ID.
    Harness tiny(false);
    tiny.cart.rom.resize(0x100u);
    for (std::size_t i = 0u; i < tiny.cart.rom.size(); ++i) {
        tiny.cart.rom[i] = static_cast<std::uint8_t>((i * 11u + 7u) & 0xFFu);
    }
    resetController(tiny);
    tiny.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(tiny, 0u, kCmd90);
    tiny.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    const std::uint32_t expectedTinyChipId = romWord(tiny.cart.rom, 0x60u);
    DUET_CHECK(takeWord(tiny, 0u) == expectedTinyChipId);
    // Header reads past the end of a small image return 0xFF.
    programCommand(tiny, 0u, kCmdHeaderZero);
    tiny.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(tiny, 0u) == romWord(tiny.cart.rom, 0u));
    const std::array<std::uint8_t, 8> cmdHeaderPast = {
        0x00u, 0x00u, 0x00u, 0x01u, 0x00u, 0u, 0u, 0u};
    programCommand(tiny, 0u, cmdHeaderPast);
    tiny.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(tiny, 0u) == 0xFFFFFFFFu);

    // 3C enters KEY1 mode (see KEY1 tests) and returns HIGH-Z.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd3C);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == 0xFFFFFFFFu);

    // Unsupported unencrypted commands return HIGH-Z without changing phase.
    const std::uint8_t unsupported[] = {0x3Du, 0x3Eu, 0xA0u, 0x12u, 0x9Eu, 0xFFu};
    for (std::uint8_t op : unsupported) {
        resetController(h);
        h.gc.writeAuxSpiCnt(0u, 0x8000u);
        const std::array<std::uint8_t, 8> cmd = {op, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
        programCommand(h, 0u, cmd);
        h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
        DUET_CHECK(takeWord(h, 0u) == 0xFFFFFFFFu);
        // Still in unencrypted mode: 90 immediately returns the chip ID.
        programCommand(h, 0u, kCmd90);
        h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
        DUET_CHECK(takeWord(h, 0u) == 0x12345678u);
    }

    // With no cartridge mounted every read returns 0xFF.
    resetController(h);
    h.gc.unmount();
    h.events.clear();
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK(takeWord(h, 0u) == 0xFFFFFFFFu);
}

void testKey1VectorsAndStreams() {
    // First five dummy words of a fresh KEY1 transfer.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher1x, 4u);
        const std::uint32_t expected[5] = {
            0x813AC5FFu, 0xB0BAE0C3u, 0xDBED61F0u, 0x650F7282u, 0xA5CFCFB9u};
        for (unsigned k = 0u; k < 5u; ++k) {
            DUET_CHECK(takeWord(h, 0u) == expected[k]);
        }
    }

    // 1x returns the KEY2-encrypted chip ID after the 0x910 dummy bytes.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher1x, 4u);
        skipWords(h, 0u, 580u);
        DUET_CHECK(takeWord(h, 0u) == 0xB72EE3D5u);
        // The chip ID repeats every 4 bytes, so word 1 repeats the same bytes.
        DUET_CHECK(takeWord(h, 0u) == 0xFDB31E7Bu);
    }

    // 2x (chip ID bit 31 clear) returns secure area data + 0x18 zeros.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher2x, 4u);
        skipWords(h, 0u, 580u);
        DUET_CHECK(takeWord(h, 0u) == 0xBFE7556Eu);
    }

    // 4x changes KEY2 seeding and switches to KEY2 after the dummy bytes.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher4x, 4u);
        for (unsigned k = 0u; k < 1024u; ++k) {
            const std::uint32_t word = takeWord(h, 0u);
            if (k == 0u) {
                DUET_CHECK(word == 0x813AC5FFu);
            } else if (k == 580u) {
                DUET_CHECK(word == 0x7E954BAFu);
            } else if (k == 581u) {
                DUET_CHECK(word == 0x22F134A9u);
            }
        }
        // Phase is now KEY2 with stream cursor at newStream[0x6F0].
        // B8 with plaintext commands (bit 22) and plaintext data (bit 13).
        startKey2Command(h, kCmdB8, 7u, 0x00400000u | 0x00002000u);
        DUET_CHECK(takeWord(h, 0u) == 0x12345678u);
    }

    // 6x switches to KEY2-disabled: dummy first, then raw zero stream, and
    // later commands return raw zeros immediately with no dummy.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher6x, 4u);
        for (unsigned k = 0u; k < 1024u; ++k) {
            const std::uint32_t word = takeWord(h, 0u);
            if (k == 0u) {
                DUET_CHECK(word == 0x813AC5FFu);
            } else if (k >= 580u) {
                DUET_CHECK(word == 0u);
            }
        }
        DUET_CHECK(!h.gc.transferBusy());
        // Next command is raw zeros with no KEY1 dummy delay: ready at
        // cycle now + 5*(8+4) with N=7.
        const std::uint64_t startCycle = h.now;
        programCommand(h, 0u, kCmd90);
        h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
        h.runTo(startCycle + 59u);
        DUET_CHECK(!h.gc.dataReady(0u));
        h.tick();
        DUET_CHECK(h.now == startCycle + 60u);
        DUET_CHECK(h.gc.dataReady(0u));
        DUET_CHECK(h.gc.readData(0u) == 0u);
    }

    // Ax switches to KEY2 without reseeding; payload is KEY2 zeros from the
    // reset stream at offset 0x910. A following B8 uses the continuing stream.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipherAx, 4u);
        for (unsigned k = 0u; k < 1024u; ++k) {
            const std::uint32_t word = takeWord(h, 0u);
            if (k == 0u) {
                DUET_CHECK(word == 0x813AC5FFu);
            } else if (k == 580u) {
                DUET_CHECK(word == 0xA51AB5ADu);
            } else if (k == 581u) {
                DUET_CHECK(word == 0xEF874803u);
            }
        }
        // Cursor is reset stream 0x1000. B8 with plaintext command consumes 8
        // stream bytes, response is encrypted with stream from 0x1008.
        startKey2Command(h, kCmdB8, 7u, 0x00400000u);
        DUET_CHECK(takeWord(h, 0u) == 0xFDF30CF3u);
    }

    // Invalid KEY1 opcode stays in KEY1 and returns dummy + KEY2 zeros.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipherBad, 4u);
        for (unsigned k = 0u; k < 582u; ++k) {
            const std::uint32_t word = takeWord(h, 0u);
            if (k == 0u) {
                DUET_CHECK(word == 0x813AC5FFu);
            } else if (k == 580u) {
                DUET_CHECK(word == 0xA51AB5ADu);
            } else if (k == 581u) {
                DUET_CHECK(word == 0xEF874803u);
            }
        }
        skipWords(h, 0u, 1024u - 582u);
        // Still in KEY1: c6x is accepted and produces a dummy followed by
        // raw zeros (phase change to KEY2-disabled), not KEY2 output.
        startKey1Command(h, kCipher6x, 4u);
        std::uint32_t word = takeWord(h, 0u);
        DUET_CHECK((word & 0xFFu) == 0xFFu);
        skipWords(h, 0u, 579u);
        DUET_CHECK(takeWord(h, 0u) == 0u);
    }

    // Without a key table 3C still enters KEY1, but encrypted commands are
    // not decrypted: deterministic dummy + KEY2 zeros, no ROM data.
    {
        Harness h(false);
        enterKey1(h);
        startKey1Command(h, kCipher1x, 4u);
        for (unsigned k = 0u; k < 582u; ++k) {
            const std::uint32_t word = takeWord(h, 0u);
            if (k == 0u) {
                DUET_CHECK(word == 0x813AC5FFu);
            } else if (k == 580u) {
                DUET_CHECK(word == 0xA51AB5ADu);
            } else if (k == 581u) {
                DUET_CHECK(word == 0xEF874803u);
            }
        }
        skipWords(h, 0u, 1024u - 582u);
        // Still KEY1: another command again begins with the dummy (continuing
        // stream), not a KEY2 data response.
        startKey1Command(h, kCipher1x, 4u);
        const std::uint32_t next = takeWord(h, 0u);
        DUET_CHECK((next & 0xFFu) == 0xFFu);
    }

    // 4x state change applies only after all 0x910 dummy bytes were clocked.
    // A 4-byte transfer leaves phase and seed unchanged.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher4x, 7u);  // length 4 = one word
        DUET_CHECK(takeWord(h, 0u) == 0x813AC5FFu);
        DUET_CHECK(!h.gc.transferBusy());
        startKey1Command(h, kCipher1x, 4u);
        DUET_CHECK(takeWord(h, 0u) == 0xB0BAE0FFu);
    }
}

void testKey1SecureBlocks() {
    // Chip ID bit 31 clear: 0x1000 data bytes then 0x18 zeros, total 0x1018.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipher2x, 5u, 0x00002000u);  // bit 13 plaintext data
        skipWords(h, 0u, 580u);
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x4000u));
        skipWords(h, 0u, 1023u);  // words 581..1603; next is data byte 0x1000
        DUET_CHECK(takeWord(h, 0u) == 0u);  // bytes 0x1000..0x1003 zero
        skipWords(h, 0u, 4u);     // bytes 0x1004..0x1013 zero
        DUET_CHECK(takeWord(h, 0u) == 0u);  // bytes 0x1014..0x1017 zero
        // Byte 0x1018 wraps to chunk 0 again.
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x4000u));
    }

    // Chip ID bit 31 set: eight chunks of 0x200 data + 0x18 zeros (0x10C0).
    {
        Harness h;
        fillSyntheticRom(h.cart.rom);
        h.cart.rom[0x60] = 0x78u;
        h.cart.rom[0x61] = 0x56u;
        h.cart.rom[0x62] = 0x34u;
        h.cart.rom[0x63] = 0x92u;  // chip ID 0x92345678
        DUET_CHECK(h.cart.chipId() == 0x92345678u);
        enterKey1(h);
        startKey1Command(h, kCipher2x, 5u, 0x00002000u);
        skipWords(h, 0u, 580u);
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x4000u));
        skipWords(h, 0u, 127u);  // words up to data offset 0x1FC
        DUET_CHECK(takeWord(h, 0u) == 0u);  // data offset 0x200 padding
        skipWords(h, 0u, 4u);    // 0x204..0x213 padding
        DUET_CHECK(takeWord(h, 0u) == 0u);  // 0x214..0x217 padding
        // Offset 0x218 is chunk 1: ROM at block*0x1000 + 0x200.
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x4200u));
        // Payload word 134 was just consumed; payload word 1072 is offset
        // 0x10C0, which wraps to chunk 0 data start.
        skipWords(h, 0u, 1072u - 135u);
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x4000u));
    }
}

void testKey2CommandsAndStuck() {
    // B7 with plaintext command and plaintext data reads the ROM at 0x8000.
    {
        Harness h;
        enterKey2(h);
        const std::array<std::uint8_t, 8> cmd = {
            0xB7u, 0x00u, 0x00u, 0x80u, 0x00u, 0u, 0u, 0u};
        startKey2Command(h, cmd, 7u, 0x00400000u | 0x00002000u);
        DUET_CHECK(takeWord(h, 0u) == 0xDABDA083u);
    }
    // B7 plaintext command + encrypted data response (bit 13 clear).
    {
        Harness h;
        enterKey2(h);
        const std::array<std::uint8_t, 8> cmd = {
            0xB7u, 0x00u, 0x00u, 0x80u, 0x00u, 0u, 0u, 0u};
        startKey2Command(h, cmd, 7u, 0x00400000u);
        DUET_CHECK(takeWord(h, 0u) == 0x55B29330u);
    }
    // B7 with CPU-written ciphertext command (bit 22 clear) and plaintext
    // data (bit 13 set).
    {
        Harness h;
        enterKey2(h);
        const std::array<std::uint8_t, 8> cmd = {
            0xD6u, 0x3Du, 0x59u, 0xD0u, 0x3Bu, 0x83u, 0x07u, 0x7Cu};
        startKey2Command(h, cmd, 7u, 0x00002000u);
        DUET_CHECK(takeWord(h, 0u) == 0xDABDA083u);
    }
    // B7 with ciphertext command and encrypted data.
    {
        Harness h;
        enterKey2(h);
        const std::array<std::uint8_t, 8> cmd = {
            0xD6u, 0x3Du, 0x59u, 0xD0u, 0x3Bu, 0x83u, 0x07u, 0x7Cu};
        startKey2Command(h, cmd, 7u);
        DUET_CHECK(takeWord(h, 0u) == 0x55B29330u);
    }
    // B8 chip ID plaintext and encrypted.
    {
        Harness h;
        enterKey2(h);
        startKey2Command(h, kCmdB8, 7u, 0x00400000u | 0x00002000u);
        DUET_CHECK(takeWord(h, 0u) == 0x12345678u);
    }
    {
        Harness h;
        enterKey2(h);
        startKey2Command(h, kCmdB8, 7u, 0x00400000u);
        DUET_CHECK(takeWord(h, 0u) == 0x9D3B65CBu);
    }

    // B7 address mapping, masking and 4 KiB wrap-around. All commands and
    // data are plaintext here so the stream state does not affect data.
    {
        Harness h;
        enterKey2(h);
        const std::uint32_t flags = 0x00400000u | 0x00002000u;
        auto readB7 = [&](std::uint32_t addr, std::uint32_t blocks) -> std::uint32_t {
            const std::array<std::uint8_t, 8> cmd = {
                0xB7u,
                static_cast<std::uint8_t>((addr >> 24) & 0xFFu),
                static_cast<std::uint8_t>((addr >> 16) & 0xFFu),
                static_cast<std::uint8_t>((addr >> 8) & 0xFFu),
                static_cast<std::uint8_t>(addr & 0xFFu), 0u, 0u, 0u};
            startKey2Command(h, cmd, blocks, flags);
            return takeWord(h, 0u);
        };
        // Addresses below 0x8000 map to 0x8000 + (addr & 0x1FF).
        DUET_CHECK(readB7(0x00000000u, 7u) == romWord(h.cart.rom, 0x8000u));
        DUET_CHECK(readB7(0x00000123u, 7u) == romWord(h.cart.rom, 0x8123u));
        DUET_CHECK(readB7(0x00007FFFu, 7u) == romWord(h.cart.rom, 0x81FFu));
        DUET_CHECK(readB7(0x00008000u, 7u) == romWord(h.cart.rom, 0x8000u));
        // Power-of-two ROM size masks the address with size - 1.
        DUET_CHECK(readB7(0x00018000u, 7u) == romWord(h.cart.rom, 0x8000u));
        DUET_CHECK(readB7(0x12348000u, 7u) == romWord(h.cart.rom, 0x8000u));
        // Reading across a 4 KiB block wraps within the block: addr 0x8FFC
        // with N=1 (0x200 bytes). Bytes 0..3 = 0x8FFC..0x8FFF; next word
        // wraps to 0x8000..0x8003.
        const std::array<std::uint8_t, 8> cmdWrap = {
            0xB7u, 0x00u, 0x00u, 0x8Fu, 0xFCu, 0u, 0u, 0u};
        startKey2Command(h, cmdWrap, 1u, flags);
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x8FFCu));
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x8000u));
        skipWords(h, 0u, 126u);
        DUET_CHECK(!h.gc.transferBusy());
    }

    // Non-power-of-two image: out-of-image addresses return 0xFF.
    {
        Harness h;
        fillSyntheticRom(h.cart.rom, 0x9000u);
        enterKey2(h);
        const std::uint32_t flags = 0x00400000u | 0x00002000u;
        const std::array<std::uint8_t, 8> cmdInRange = {
            0xB7u, 0x00u, 0x00u, 0x80u, 0x00u, 0u, 0u, 0u};
        startKey2Command(h, cmdInRange, 7u, flags);
        DUET_CHECK(takeWord(h, 0u) == romWord(h.cart.rom, 0x8000u));
        const std::array<std::uint8_t, 8> cmdOut = {
            0xB7u, 0x00u, 0x00u, 0x90u, 0x00u, 0u, 0u, 0u};
        startKey2Command(h, cmdOut, 7u, flags);
        DUET_CHECK(takeWord(h, 0u) == 0xFFFFFFFFu);
    }

    // Invalid KEY2 command returns KEY2 zeros and enters Key2Stuck. The
    // command itself consumes 8 stream bytes; later commands do not.
    {
        Harness h;
        enterKey1(h);
        startKey1Command(h, kCipherAx, 4u);
        skipWords(h, 0u, 1024u);
        DUET_CHECK(!h.gc.transferBusy());
        // Cursor is reset stream 0x1000. Invalid plaintext command (bit 22).
        const std::array<std::uint8_t, 8> invalid = {0x00u, 0, 0, 0, 0, 0, 0, 0};
        startKey2Command(h, invalid, 1u, 0x00400000u);  // 0x200 bytes
        DUET_CHECK(takeWord(h, 0u) == 0xEFC75A8Bu);
        skipWords(h, 0u, 127u);
        DUET_CHECK(!h.gc.transferBusy());
        // Stuck: the first response advanced the stream from 0x1008 to
        // 0x1208. Further command bytes are not consumed; each one-word
        // response advances the stream by 4 bytes.
        startKey2Command(h, kCmdB8, 7u);
        DUET_CHECK(takeWord(h, 0u) == 0x4E8CDE43u);
        startKey2Command(h, kCmdB8, 7u);
        DUET_CHECK(takeWord(h, 0u) == 0x098C0AB9u);
    }
}


void testSeedPortApplication() {
    // ARM9 writes seeds, then ROMCTRL bit 15 applies them to KEY2 state.
    {
        Harness h;
        enterKey1(h);
        h.gc.writeSeedLow(0u, 0u, 0xE6F7E08Fu);  // newSeed0 low
        h.gc.writeSeedHigh(0u, 0u, 0x0055u);    // newSeed0 high (7 bits)
        h.gc.writeSeedLow(0u, 1u, 0x879B9B05u); // resetSeed1 low
        h.gc.writeSeedHigh(0u, 1u, 0x005Cu);    // resetSeed1 high
        // Apply without starting a transfer.
        h.gc.writeRomCtrl(0u, 0x00008000u);
        DUET_CHECK(!h.gc.transferBusy());
        startKey1Command(h, kCipher1x, 4u);
        DUET_CHECK(takeWord(h, 0u) == 0x7E954BFFu);
    }

    // A non-owner seed apply is ignored; the owner's apply is honoured.
    {
        Harness h;
        resetController(h);
        h.gc.writeExmemCnt(0u, 0x0800u);  // ARM7 owns
        // ARM7 enters KEY1 (3C from the owner CPU).
        h.gc.writeAuxSpiCnt(1u, 0x8000u);
        programCommand(h, 1u, kCmd3C);
        h.gc.writeRomCtrl(1u, 0x20000000u | 0x80000000u);
        h.runTo(40u);
        DUET_CHECK(!h.gc.transferBusy());
        // ARM9 (non-owner) seed registers and bit 15 write are ignored.
        h.gc.writeSeedLow(0u, 0u, 0xE6F7E08Fu);
        h.gc.writeSeedHigh(0u, 0u, 0x0055u);
        h.gc.writeSeedLow(0u, 1u, 0x879B9B05u);
        h.gc.writeSeedHigh(0u, 1u, 0x005Cu);
        h.gc.writeRomCtrl(0u, 0x00008000u);
        programCommand(h, 1u, kCipher1x);
        h.gc.writeRomCtrl(1u, 0x20000000u | 0x80000000u | (4u << 24u));
        DUET_CHECK(takeWord(h, 1u) == 0x813AC5FFu);  // reset stream unchanged
        skipWords(h, 1u, 1023u);
        DUET_CHECK(!h.gc.transferBusy());
        // ARM7 sets its own seeds and applies them; next KEY1 dummy uses the
        // custom seed stream from byte 0 (stream was 0x1000 bytes further).
        h.gc.writeSeedLow(1u, 0u, 0xE6F7E08Fu);
        h.gc.writeSeedHigh(1u, 0u, 0x0055u);
        h.gc.writeSeedLow(1u, 1u, 0x879B9B05u);
        h.gc.writeSeedHigh(1u, 1u, 0x005Cu);
        h.gc.writeRomCtrl(1u, 0x00008000u);
        programCommand(h, 1u, kCipher1x);
        h.gc.writeRomCtrl(1u, 0x20000000u | 0x80000000u | (4u << 24u));
        DUET_CHECK(takeWord(h, 1u) == 0x7E954BFFu);
    }
}

void testTimingAndFifo() {
    Harness h(false);

    // Zero-length transfer: completion at byteClock * cmdDelay; gap2 is not
    // included when the data length is zero.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd9F);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (5u << 16u));
    DUET_CHECK(h.gc.transferBusy());
    h.runTo(39u);
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(h.events.empty());
    h.tick();
    DUET_CHECK(h.now == 40u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(h.events.size() == 1u);
    DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 19u);
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);

    // gap1 is included; gap2 still excluded for length 0.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd9F);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (5u << 16u) | 3u);
    h.runTo(54u);
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(h.events.empty());
    h.tick();
    DUET_CHECK(h.now == 55u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(h.events.size() == 1u);

    // ROMCTRL bit 27 selects the 8-cycle byte clock.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd9F);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | 0x08000000u);
    h.runTo(63u);
    DUET_CHECK(h.gc.transferBusy());
    h.tick();
    DUET_CHECK(h.now == 64u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(h.events.size() == 1u);

    // Length-0 with IRQ disabled completes with no interrupt.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd9F);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u);
    h.runTo(40u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(h.events.empty());

    // Four-byte transfer: first word due at byteClock * (cmdDelay + 4).
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
    DUET_CHECK((h.gc.readRomCtrl(0u) & 0x80000000u) != 0u);
    h.runTo(59u);
    DUET_CHECK(!h.gc.dataReady(0u));
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(h.events.empty());
    h.tick();
    DUET_CHECK(h.now == 60u);
    DUET_CHECK(h.gc.dataReady(0u));
    DUET_CHECK((h.gc.readRomCtrl(0u) & 0x00800000u) != 0u);
    DUET_CHECK(h.events.empty());  // completion IRQ waits for final read
    DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(h.events.size() == 1u);
    DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 19u);
    DUET_CHECK((h.gc.readRomCtrl(0u) & 0x80800000u) == 0u);
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);

    // gap1 and gap2 are both included in cmdDelay for nonzero lengths.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u,
                      0x20000000u | 0x80000000u | (1u << 24u) |
                          (3u << 16u) | 2u);
    h.runTo(84u);
    DUET_CHECK(!h.gc.dataReady(0u));
    h.tick();
    DUET_CHECK(h.now == 85u);
    DUET_CHECK(h.gc.dataReady(0u));

    // 8-cycle byte clock first word.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u,
                      0x20000000u | 0x80000000u | (1u << 24u) |
                          0x08000000u);
    h.runTo(95u);
    DUET_CHECK(!h.gc.dataReady(0u));
    h.tick();
    DUET_CHECK(h.now == 96u);
    DUET_CHECK(h.gc.dataReady(0u));

    // gap2 is re-inserted whenever the next byte position is a multiple of
    // 0x200. For N=2 (0x400 bytes), word k is due at 80 + 20k for k<=127 and
    // at 80 + 20*127 + 40 for word 128.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u,
                      0x20000000u | 0x80000000u | (2u << 24u) |
                          (4u << 16u));
    for (unsigned k = 0u; k < 256u; ++k) {
        const std::uint64_t expected =
            k <= 127u ? 80u + 20u * k
                      : 2660u + 20u * static_cast<std::uint64_t>(k - 128u);
        std::uint64_t guard = 0u;
        while (!h.gc.dataReady(0u) && guard < 20000u) {
            h.tick();
            ++guard;
        }
        DUET_CHECK(h.gc.dataReady(0u));
        DUET_CHECK(h.now == expected);
        DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
    }
    DUET_CHECK(!h.gc.transferBusy());

    // FIFO holds at most two words; production stalls and later catches up
    // using the original schedule. The transfer completes only after the
    // final FIFO read, raising IRQ 19 at that moment.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (1u << 24u));
    h.runTo(200u);
    DUET_CHECK(h.gc.dataReady(0u));
    DUET_CHECK((h.gc.readRomCtrl(0u) & 0x00800000u) != 0u);
    DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
    DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
    DUET_CHECK(!h.gc.dataReady(0u));
    DUET_CHECK(h.gc.transferBusy());
    h.tick();  // cycle 201: two overdue words become available
    DUET_CHECK(h.gc.dataReady(0u));
    unsigned readCount = 2u;
    std::uint64_t guard = 0u;
    while (readCount < 128u && guard < 100000u) {
        if (h.gc.dataReady(0u)) {
            const std::uint32_t word = h.gc.readData(0u);
            DUET_CHECK(word == 0x12345678u);
            ++readCount;
            if (readCount < 128u) {
                DUET_CHECK(h.events.empty());
                DUET_CHECK(h.gc.transferBusy());
            } else {
                DUET_CHECK(h.events.size() == 1u);
                DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 19u);
            }
        } else {
            h.tick();
            ++guard;
        }
    }
    DUET_CHECK(readCount == 128u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);

    // WR=1 (write transfer) is unsupported: deterministic no-data completion
    // at cmdDelay with no fabricated response and no data port handshake.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
    programCommand(h, 0u, kCmd90);
    h.gc.writeRomCtrl(0u,
                      0x20000000u | 0x80000000u | (1u << 24u) |
                          (2u << 16u) | 0x40000000u);
    h.runTo(49u);
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(!h.gc.dataReady(0u));
    DUET_CHECK(h.events.empty());
    h.tick();
    DUET_CHECK(h.now == 50u);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(!h.gc.dataReady(0u));
    DUET_CHECK(h.gc.readData(0u) == 0xFFFFFFFFu);
    DUET_CHECK(h.events.size() == 1u);
    DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 19u);
}

void testInterruptsAndOwnership() {
    // IRQ 19 goes only to the transfer-owning slot.
    {
        Harness h(false);
        resetController(h);
        h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
        h.gc.writeAuxSpiCnt(1u, 0x8000u | 0x4000u);
        programCommand(h, 0u, kCmd90);
        h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
        h.runTo(60u);
        DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
        DUET_CHECK(h.events.size() == 1u);
        DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 19u);

        resetController(h);
        h.gc.writeExmemCnt(0u, 0x0800u);
        h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
        h.gc.writeAuxSpiCnt(1u, 0x8000u | 0x4000u);
        programCommand(h, 1u, kCmd90);
        h.gc.writeRomCtrl(1u, 0x20000000u | 0x80000000u | (7u << 24u));
        h.runTo(60u);
        DUET_CHECK(h.gc.readData(1u) == 0x12345678u);
        DUET_CHECK(h.events.size() == 1u);
        DUET_CHECK(h.events[0].slot == 1u && h.events[0].bit == 19u);
    }

    // Clearing bit 14 before completion suppresses IRQ 19.
    {
        Harness h(false);
        resetController(h);
        h.gc.writeAuxSpiCnt(0u, 0x8000u | 0x4000u);
        programCommand(h, 0u, kCmd90);
        h.gc.writeRomCtrl(0u, 0x20000000u | 0x80000000u | (7u << 24u));
        h.runTo(60u);
        h.gc.writeAuxSpiCnt(0u, 0x8000u);  // clear bit 14 before final read
        DUET_CHECK(h.gc.readData(0u) == 0x12345678u);
        DUET_CHECK(!h.gc.transferBusy());
        DUET_CHECK(h.events.empty());
    }

    // Mount/unmount raise IRQ 20 on both slots; reset does not.
    {
        GameCardController gc;
        std::vector<IrqEvent> events;
        gc.attachIrq(
            [](void* context, unsigned slot, unsigned bit) {
                static_cast<std::vector<IrqEvent>*>(context)->push_back({slot, bit});
            },
            &events);
        TestCartridge cart;
        fillSyntheticRom(cart.rom);
        gc.tick(0u);
        gc.mount(&cart);
        DUET_CHECK(events.size() == 2u);
        DUET_CHECK(events[0].slot == 0u && events[0].bit == 20u);
        DUET_CHECK(events[1].slot == 1u && events[1].bit == 20u);
        events.clear();
        gc.mount(&cart);
        DUET_CHECK(events.size() == 2u);
        events.clear();
        gc.reset();
        DUET_CHECK(events.empty());
        gc.unmount();
        DUET_CHECK(events.size() == 2u);
        DUET_CHECK(events[0].slot == 0u && events[0].bit == 20u);
        DUET_CHECK(events[1].slot == 1u && events[1].bit == 20u);
        events.clear();
        gc.unmount();  // unmounting an empty slot still signals media change
        DUET_CHECK(events.size() == 2u);
        events.clear();
        gc.mount(nullptr);
        DUET_CHECK(events.size() == 2u);
    }
}

void testSpiTransport() {
    Harness h(false);

    // Baud 1 => 128 cycles; busy bit visible until completion; exchange
    // happens on completion; data read returns the received byte.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA001u);  // enable, SPI mode, baud 1, no hold
    h.gc.writeAuxSpiData(0u, 0xA5u);
    DUET_CHECK(h.gc.spiBusy(0u));
    DUET_CHECK((h.gc.readAuxSpiCnt(0u) & 0x80u) != 0u);
    DUET_CHECK(h.gc.readAuxSpiData(0u) == 0xA5u);
    h.runTo(127u);
    DUET_CHECK(h.gc.spiBusy(0u));
    DUET_CHECK(h.cart.backup.transfers.empty());
    h.tick();
    DUET_CHECK(h.now == 128u);
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK((h.gc.readAuxSpiCnt(0u) & 0x80u) == 0u);
    DUET_CHECK(h.cart.backup.transfers.size() == 1u);
    DUET_CHECK(h.cart.backup.transfers[0] == 0xA5u);
    DUET_CHECK(h.gc.readAuxSpiData(0u) == static_cast<std::uint8_t>(0xA5u ^ 0xAAu));
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.events.empty());  // AUXSPI transfer raises no IRQ 19

    // Baud 0 = 64 cycles, baud 3 = 512 cycles.
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0xA000u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(63u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.tick();
    DUET_CHECK(h.now == 64u);
    DUET_CHECK(!h.gc.spiBusy(0u));
    resetController(h);
    h.gc.writeAuxSpiCnt(0u, 0xA003u);
    h.gc.writeAuxSpiData(0u, 0x22u);
    h.runTo(511u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.tick();
    DUET_CHECK(h.now == 512u);
    DUET_CHECK(!h.gc.spiBusy(0u));

    // Hold chip select (bit 6) keeps the device selected between bytes;
    // clearing bit 6 before the last transfer deselects after it.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    DUET_CHECK(h.cart.backup.selectLog.size() == 1u);
    DUET_CHECK(h.cart.backup.selectLog[0] == true);
    h.gc.writeAuxSpiData(0u, 0x22u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.runTo(128u);
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(h.cart.backup.selected);
    DUET_CHECK(h.cart.backup.selectLog.size() == 1u);  // stays selected
    DUET_CHECK(h.cart.backup.transfers.size() == 2u);
    h.gc.writeAuxSpiCnt(0u, 0xA000u);  // hold cleared while idle
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.cart.backup.selectLog.size() == 2u);
    DUET_CHECK(h.cart.backup.selectLog[1] == false);
    h.gc.writeAuxSpiData(0u, 0x33u);
    h.runTo(h.now + 63u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.tick();
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.cart.backup.selectLog.size() == 4u);
    DUET_CHECK(h.cart.backup.selectLog[2] == true);
    DUET_CHECK(h.cart.backup.selectLog[3] == false);
    DUET_CHECK(h.cart.backup.transfers.size() == 3u);

    // Clearing CS hold while a byte is in progress does not cancel the byte;
    // the device is deselected when that byte completes.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    h.gc.writeAuxSpiData(0u, 0x22u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.gc.writeAuxSpiCnt(0u, 0xA000u);  // clear hold while byte is busy
    DUET_CHECK(h.gc.spiBusy(0u));
    DUET_CHECK(h.cart.backup.selected);
    h.runTo(128u);
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.cart.backup.transfers.size() == 2u);
    DUET_CHECK(h.cart.backup.transfers[1] == 0x22u);
    DUET_CHECK(h.cart.backup.selectLog.size() == 2u);
    DUET_CHECK(h.cart.backup.selectLog[1] == false);

    // Writing data while an SPI byte is busy is ignored.
    resetController(h);
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA000u);
    h.gc.writeAuxSpiData(0u, 0x44u);
    h.gc.writeAuxSpiData(0u, 0x55u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.transfers.size() == 1u);
    DUET_CHECK(h.cart.backup.transfers[0] == 0x44u);

    // Disabling the slot cancels a busy transfer and releases chip select.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    h.gc.writeAuxSpiCnt(0u, 0xA000u);
    h.gc.writeAuxSpiData(0u, 0x22u);
    DUET_CHECK(h.gc.spiBusy(0u));
    h.gc.writeAuxSpiCnt(0u, 0x2000u);  // clear slot enable
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    const std::size_t transfersBefore = h.cart.backup.transfers.size();
    h.runTo(h.now + 500u);
    DUET_CHECK(h.cart.backup.transfers.size() == transfersBefore);

    // Leaving SPI mode cancels a busy transfer and releases chip select.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    h.gc.writeAuxSpiCnt(0u, 0xA000u);
    h.gc.writeAuxSpiData(0u, 0x22u);
    h.gc.writeAuxSpiCnt(0u, 0x8000u);  // leave SPI mode (bit 13 clear)
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    h.runTo(h.now + 500u);
    DUET_CHECK(h.cart.backup.transfers.size() == 1u);

    // Disabling the slot while a held chip select is idle deselects it.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    h.gc.writeAuxSpiCnt(0u, 0x2000u);
    DUET_CHECK(!h.cart.backup.selected);

    // Ownership change cancels SPI and deselects without IRQ 19.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    h.gc.writeAuxSpiCnt(0u, 0xA000u);
    h.gc.writeAuxSpiData(0u, 0x22u);
    h.gc.writeExmemCnt(0u, 0x0800u);
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.events.empty());
    h.runTo(h.now + 500u);
    DUET_CHECK(h.cart.backup.transfers.size() == 1u);

    // Ownership change with a held chip select idle deselects it immediately
    // without raising IRQ 19 or transferring a byte.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    DUET_CHECK(!h.gc.spiBusy(0u));
    h.gc.writeExmemCnt(0u, 0x0800u);
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.cart.backup.selectLog.size() == 2u);
    DUET_CHECK(h.cart.backup.selectLog[1] == false);
    DUET_CHECK(h.events.empty());
    h.runTo(h.now + 500u);
    DUET_CHECK(h.cart.backup.transfers.size() == 1u);

    // Clearing CS hold on the non-owning CPU is stored privately and does
    // not release the owning CPU's held chip select.
    resetController(h);
    h.cart.backup.selectLog.clear();
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x11u);
    h.runTo(64u);
    DUET_CHECK(h.cart.backup.selected);
    h.gc.writeAuxSpiCnt(1u, 0xA000u);  // ARM7 does not own the card
    DUET_CHECK(h.cart.backup.selected);
    DUET_CHECK((h.gc.readAuxSpiCnt(1u) & 0x0040u) == 0u);
    DUET_CHECK((h.gc.readAuxSpiCnt(0u) & 0x0040u) != 0u);
    h.gc.writeAuxSpiCnt(0u, 0xA000u);  // owner releases it
    DUET_CHECK(!h.cart.backup.selected);

    // Non-owner writes to AUXSPIDATA are ignored; the owner can transfer.
    resetController(h);
    h.gc.writeExmemCnt(0u, 0x0800u);
    h.cart.backup.transfers.clear();
    h.gc.writeAuxSpiCnt(0u, 0xA000u);
    h.gc.writeAuxSpiData(0u, 0x77u);
    DUET_CHECK(!h.gc.spiBusy(0u));
    h.gc.writeAuxSpiCnt(1u, 0xA000u);
    h.gc.writeAuxSpiData(1u, 0x66u);
    DUET_CHECK(h.gc.spiBusy(1u));
    h.runTo(h.now + 64u);
    DUET_CHECK(h.cart.backup.transfers.size() == 1u);
    DUET_CHECK(h.cart.backup.transfers[0] == 0x66u);
    DUET_CHECK(h.gc.readAuxSpiData(1u) ==
               static_cast<std::uint8_t>(0x66u ^ 0xAAu));

    // Cartridge without a backup device and empty slot both return 0xFF.
    {
        resetController(h);
        TestCartridge noBackup;
        fillSyntheticRom(noBackup.rom);
        noBackup.hasBackup = false;
        h.gc.mount(&noBackup);
        h.events.clear();
        h.gc.writeAuxSpiCnt(0u, 0xA000u);
        h.gc.writeAuxSpiData(0u, 0x99u);
        const std::uint64_t due = h.now + 64u;
        h.runTo(due);
        DUET_CHECK(!h.gc.spiBusy(0u));
        DUET_CHECK(h.gc.readAuxSpiData(0u) == 0xFFu);

        h.gc.unmount();
        h.events.clear();
        h.gc.writeAuxSpiCnt(0u, 0xA000u);
        h.gc.writeAuxSpiData(0u, 0x99u);
        h.runTo(h.now + 64u);
        DUET_CHECK(!h.gc.spiBusy(0u));
        DUET_CHECK(h.gc.readAuxSpiData(0u) == 0xFFu);
    }
}

void testMountUnmountResetSemantics() {
    Harness h;
    // Constructor mount resets the cartridge and backup, raises IRQ 20 twice.
    DUET_CHECK(h.cart.resets == 1);
    DUET_CHECK(h.cart.backup.resets == 1);
    DUET_CHECK(h.gc.mounted());
    DUET_CHECK(h.gc.cartridge() == &h.cart);

    // Start a KEY1 transfer with data waiting and SPI selected; mounting a
    // new cartridge resets both cartridges, deselects the old backup, cancels
    // the transfer and raises only IRQ 20.
    enterKey1(h);
    startKey1Command(h, kCipher1x, 1u);
    h.runTo(h.now + 100u);
    DUET_CHECK(h.gc.transferBusy());
    DUET_CHECK(h.gc.dataReady(0u));

    // Also hold an AUXSPI backup selection on the old cartridge.
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x12u);
    h.runTo(h.now + 64u);
    DUET_CHECK(h.cart.backup.selected);

    h.events.clear();
    TestCartridge other;
    fillSyntheticRom(other.rom);
    const int oldCartResets = h.cart.resets;
    const int oldBackupResets = h.cart.backup.resets;
    h.gc.mount(&other);
    DUET_CHECK(h.gc.cartridge() == &other);
    DUET_CHECK(!h.gc.transferBusy());
    DUET_CHECK(!h.gc.dataReady(0u));
    DUET_CHECK(!h.gc.spiBusy(0u));
    DUET_CHECK(!h.cart.backup.selected);
    DUET_CHECK(h.cart.resets == oldCartResets + 1);
    DUET_CHECK(h.cart.backup.resets == oldBackupResets + 1);
    DUET_CHECK(other.resets == 1);
    DUET_CHECK(other.backup.resets == 1);
    DUET_CHECK(h.events.size() == 2u);
    DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 20u);
    DUET_CHECK(h.events[1].slot == 1u && h.events[1].bit == 20u);
    // Key table retained and KEY2 state/phase reset: a fresh 3C + 1x starts
    // with the reset stream again.
    DUET_CHECK(h.gc.hasKeyTable());
    enterKey1(h);
    startKey1Command(h, kCipher1x, 4u);
    DUET_CHECK(takeWord(h, 0u) == 0x813AC5FFu);

    // reset() retains the cartridge and key table, resets the protocol state
    // and calls cartridge + backup reset on the mounted cartridge.
    const int mountedResetsBefore = other.resets;
    const int mountedBackupResetsBefore = other.backup.resets;
    resetController(h);
    DUET_CHECK(other.resets == mountedResetsBefore + 1);
    DUET_CHECK(other.backup.resets == mountedBackupResetsBefore + 1);
    DUET_CHECK(h.gc.mounted());
    DUET_CHECK(h.gc.cartridge() == &other);
    DUET_CHECK(h.gc.hasKeyTable());

    // unmount resets and deselects the mounted cartridge/backup, clears the
    // slot and raises IRQ 20 on both CPUs.
    const int otherCartResets = other.resets;
    const int otherBackupResets = other.backup.resets;
    h.gc.writeAuxSpiCnt(0u, 0xA040u);
    h.gc.writeAuxSpiData(0u, 0x34u);
    h.runTo(h.now + 64u);
    DUET_CHECK(other.backup.selected);
    h.events.clear();
    h.gc.unmount();
    DUET_CHECK(!h.gc.mounted());
    DUET_CHECK(h.gc.cartridge() == nullptr);
    DUET_CHECK(other.resets == otherCartResets + 1);
    DUET_CHECK(other.backup.resets == otherBackupResets + 1);
    DUET_CHECK(!other.backup.selected);
    DUET_CHECK(h.events.size() == 2u);
    DUET_CHECK(h.events[0].slot == 0u && h.events[0].bit == 20u);
    DUET_CHECK(h.events[1].slot == 1u && h.events[1].bit == 20u);

    // mountRom validation rejects null/empty/too-large views and leaves the
    // current mount unchanged.
    DUET_CHECK(!h.gc.mountRom(nullptr, 16u));
    DUET_CHECK(!h.gc.mountRom(other.rom.data(), 0u));
    DUET_CHECK(!h.gc.mounted());
    DUET_CHECK(h.gc.mountRom(other.rom.data(), other.rom.size()));
    DUET_CHECK(h.gc.mounted());
    DUET_CHECK(h.gc.cartridge() != nullptr);
    DUET_CHECK(h.gc.cartridge()->size() == 0x10000u);
    DUET_CHECK(h.gc.cartridge()->readByte(0x0Cu) == 0x41u);
    if (sizeof(std::size_t) > 4u) {
        DUET_CHECK(!h.gc.mountRom(other.rom.data(),
                                  static_cast<std::size_t>(0x100000000ull)));
        DUET_CHECK(h.gc.mounted());  // failed mount leaves existing view
        DUET_CHECK(h.gc.cartridge()->size() == 0x10000u);
    }
    // User key table still loaded after unmount/mountRom.
    DUET_CHECK(h.gc.hasKeyTable());
    // Mounting a view then unmounting clears the view bytes reference safely.
    h.gc.unmount();
    DUET_CHECK(!h.gc.mounted());
    DUET_CHECK(h.gc.cartridge() == nullptr);
}

class MemoryBackupStorage final : public BackupStorage {
public:
    std::vector<std::uint8_t> bytes;
    int reads = 0;
    int writes = 0;
    bool failRead = false;
    bool failWrite = false;

    bool read(std::uint8_t* destination, std::size_t size) noexcept override {
        ++reads;
        if (failRead || destination == nullptr || bytes.size() != size) {
            return false;
        }
        std::memcpy(destination, bytes.data(), size);
        return true;
    }

    bool write(const std::uint8_t* source, std::size_t size) noexcept override {
        ++writes;
        if (failWrite || source == nullptr) {
            return false;
        }
        bytes.assign(source, source + size);
        return true;
    }
};

class BackupCartridge final : public Cartridge {
public:
    std::vector<std::uint8_t> rom;
    BackupMemory* chip = nullptr;

    std::uint32_t size() const noexcept override {
        return static_cast<std::uint32_t>(rom.size());
    }
    std::uint8_t readByte(std::uint32_t offset) const noexcept override {
        return offset < rom.size() ? rom[offset] : 0xFFu;
    }
    std::uint32_t chipId() const noexcept override {
        if (rom.size() < 0x64u) {
            return 0xFFFFFFFFu;
        }
        return romWord(rom, 0x60u);
    }
    BackupMemory* backupMemory() noexcept override { return chip; }
};

template <typename Chip>
void chipSend(Chip& chip, std::initializer_list<std::uint8_t> bytes) {
    chip.setChipSelect(true);
    for (std::uint8_t byte : bytes) {
        (void)chip.transfer(byte);
    }
    chip.setChipSelect(false);
}

template <typename Chip>
std::vector<std::uint8_t> chipExchange(Chip& chip,
                                       std::initializer_list<std::uint8_t> bytes) {
    chip.setChipSelect(true);
    std::vector<std::uint8_t> response;
    for (std::uint8_t byte : bytes) {
        response.push_back(chip.transfer(byte));
    }
    chip.setChipSelect(false);
    return response;
}

template <typename Chip>
void chipSendBytes(Chip& chip, std::initializer_list<std::uint8_t> prefix,
                   const std::vector<std::uint8_t>& payload) {
    chip.setChipSelect(true);
    for (std::uint8_t byte : prefix) {
        (void)chip.transfer(byte);
    }
    for (std::uint8_t byte : payload) {
        (void)chip.transfer(byte);
    }
    chip.setChipSelect(false);
}

template <typename Chip>
void chipReadBytes(Chip& chip, std::initializer_list<std::uint8_t> prefix,
                   std::vector<std::uint8_t>& out, std::size_t count) {
    out.clear();
    chip.setChipSelect(true);
    for (std::uint8_t byte : prefix) {
        (void)chip.transfer(byte);
    }
    for (std::size_t i = 0u; i < count; ++i) {
        out.push_back(chip.transfer(0xFFu));
    }
    chip.setChipSelect(false);
}

void testSaveChipsEeprom() {
    // Default page sizes and addressing by documented EEPROM capacity.
    EepromBackupMemory default512(512u);
    EepromBackupMemory default8k(8192u);
    EepromBackupMemory default32k(32768u);
    EepromBackupMemory default64k(65536u);
    EepromBackupMemory default128k(131072u);
    DUET_CHECK(default512.pageSize() == 16u && default512.addressBytes() == 0u);
    DUET_CHECK(default8k.pageSize() == 32u && default8k.addressBytes() == 2u);
    DUET_CHECK(default32k.pageSize() == 64u && default32k.addressBytes() == 2u);
    DUET_CHECK(default64k.pageSize() == 128u && default64k.addressBytes() == 2u);
    DUET_CHECK(default128k.pageSize() == 128u && default128k.addressBytes() == 3u);

    EepromBackupMemory chip(512u, 16u);
    chip.tick(0u);
    DUET_CHECK(chip.sizeBytes() == 512u);
    DUET_CHECK(chip.pageSize() == 16u);
    DUET_CHECK(chip.addressBytes() == 0u);
    DUET_CHECK(chip.usesNineBitAddress());
    DUET_CHECK(chip.transfer(0x05u) == 0xFFu);  // deselected HIGH-Z

    auto response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response.size() == 2u && response[1] == 0xF0u);
    response = chipExchange(chip, {0x9Fu, 0xFFu, 0xFFu});
    DUET_CHECK(response[1] == 0xFFu && response[2] == 0xFFu);

    chipSend(chip, {0x06u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF2u);  // WEL set
    chipSend(chip, {0x04u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF0u);

    // 8+1-bit WRHI/address 0x100, two-byte page write and busy polling.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x0Au, 0x00u, 0x12u, 0x34u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF1u);  // WIP set, WEL cleared
    chip.tick(1000u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF1u);
    chip.tick(EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF0u);
    response = chipExchange(chip, {0x0Bu, 0x00u, 0xFFu, 0xFFu});
    DUET_CHECK(response[2] == 0x12u && response[3] == 0x34u);
    response = chipExchange(chip, {0x03u, 0x00u, 0xFFu});
    DUET_CHECK(response[2] == 0xFFu);

    // Low-half write wraps within the 16-byte page.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x0Fu, 0xAAu, 0xBBu});
    chip.tick(2u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x03u, 0x0Fu, 0xFFu, 0xFFu});
    DUET_CHECK(response[2] == 0xAAu && response[3] == 0xFFu);
    response = chipExchange(chip, {0x03u, 0x00u, 0xFFu});
    DUET_CHECK(response[2] == 0xBBu);

    // WRSR sets WP bits and upper-quarter protection; bit 7 is fixed in 0.5K.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x84u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF5u);  // WIP + WP=1, upper bits stay ones
    chip.tick(3u * EepromBackupMemory::kWriteCycleMasterCycles);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x0Au, 0x80u, 0x55u});  // upper quarter (0x180)
    chip.tick(4u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x0Bu, 0x80u, 0xFFu});
    DUET_CHECK(response[2] == 0xFFu);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x00u});
    chip.tick(5u * EepromBackupMemory::kWriteCycleMasterCycles);

    // CS abort mid-address leaves data, WEL and busy state untouched.
    chipSend(chip, {0x06u});
    chip.setChipSelect(true);
    (void)chip.transfer(0x02u);
    (void)chip.transfer(0x20u);
    chip.setChipSelect(false);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF2u);  // WEL still set, no busy cycle
    chip.reset();
    chip.tick(6u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xF0u);
    response = chipExchange(chip, {0x0Bu, 0x00u, 0xFFu});
    DUET_CHECK(response[2] == 0x12u);  // reset preserves data

    // WRSR WP bits survive reset and keep protecting the array.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x0Cu});  // WP=3 (all)
    chip.reset();
    chip.tick(6u * EepromBackupMemory::kWriteCycleMasterCycles);  // re-base tick clock
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xFCu);  // WP=3 + fixed upper nibble, WIP/WEL clear
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x66u});
    chip.tick(7u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x03u, 0x00u, 0xFFu});
    DUET_CHECK(response[2] == 0xBBu);  // write still blocked after reset

    EepromBackupMemory storageChip(8192u, 32u);
    storageChip.tick(0u);
    MemoryBackupStorage storage;
    storage.bytes.assign(8192u, 0xFFu);
    DUET_CHECK(storageChip.attachStorage(&storage));
    DUET_CHECK(storageChip.hasStorage());
    chipSend(storageChip, {0x06u});
    chipSend(storageChip, {0x02u, 0x01u, 0x23u, 0x5Au});
    DUET_CHECK(storage.writes == 1);
    DUET_CHECK(storage.bytes.size() == 8192u && storage.bytes[0x123u] == 0x5Au);
    DUET_CHECK(storageChip.lastStorageWriteOk());
    std::vector<std::uint8_t> saved(8192u, 0u);
    DUET_CHECK(storageChip.snapshot(saved.data(), saved.size()));
    DUET_CHECK(saved[0x123u] == 0x5Au);
    storageChip.tick(EepromBackupMemory::kWriteCycleMasterCycles);

    EepromBackupMemory restored(8192u, 32u);
    restored.tick(0u);
    DUET_CHECK(restored.attachStorage(&storage));
    response = chipExchange(restored, {0x03u, 0x01u, 0x23u, 0xFFu});
    DUET_CHECK(response[3] == 0x5Au);

    MemoryBackupStorage wrongSize;
    wrongSize.bytes.assign(16u, 0x00u);
    EepromBackupMemory untouched(8192u, 32u);
    untouched.tick(0u);
    DUET_CHECK(!untouched.attachStorage(&wrongSize));
    DUET_CHECK(untouched.data()[0] == 0xFFu);

    storage.failWrite = true;
    chipSend(storageChip, {0x06u});
    chipSend(storageChip, {0x02u, 0x01u, 0x24u, 0x77u});
    DUET_CHECK(!storageChip.lastStorageWriteOk());
    chipSend(storageChip, {0x04u});

    // SRWD is stored, read back, and survives reset; it is not hardening.
    storage.failWrite = false;
    storageChip.tick(2u * EepromBackupMemory::kWriteCycleMasterCycles);
    chipSend(storageChip, {0x06u});
    chipSend(storageChip, {0x01u, 0x8Cu});  // SRWD + WP=3
    storageChip.reset();
    storageChip.tick(2u * EepromBackupMemory::kWriteCycleMasterCycles);  // re-base
    response = chipExchange(storageChip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x8Cu);  // SRWD/WP survive reset
    chipSend(storageChip, {0x06u});
    chipSend(storageChip, {0x01u, 0x80u});  // SRWD only, WP=0
    storageChip.tick(3u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(storageChip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x80u);
    chipSend(storageChip, {0x06u});
    chipSend(storageChip, {0x02u, 0x01u, 0x25u, 0xABu});
    DUET_CHECK(storageChip.data()[0x125u] == 0xABu);  // SRWD does not block writes
}

void testSaveChipsFram() {
    FramBackupMemory chip(32768u);
    chip.tick(0u);
    DUET_CHECK(chip.sizeBytes() == 32768u);
    auto response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    chipSend(chip, {0x02u, 0x00u, 0x10u, 0x99u});
    response = chipExchange(chip, {0x03u, 0x00u, 0x10u, 0xFFu});
    DUET_CHECK(response[3] == 0xFFu);  // write ignored without WEL

    chipSend(chip, {0x06u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x02u);
    chipSend(chip, {0x02u, 0x00u, 0x1Fu, 0x11u, 0x22u, 0x33u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);  // FRAM never sets WIP; WEL cleared
    response = chipExchange(chip, {0x03u, 0x00u, 0x1Fu, 0xFFu, 0xFFu, 0xFFu});
    DUET_CHECK(response[3] == 0x11u && response[4] == 0x22u &&
               response[5] == 0x33u);  // no page limit across 0x1F/0x20/0x21

    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x0Cu});  // WP=3 (all)
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x0Cu);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x40u, 0x44u});
    response = chipExchange(chip, {0x03u, 0x00u, 0x40u, 0xFFu});
    DUET_CHECK(response[3] == 0xFFu);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x00u});

    // WP/SRWD status bits survive reset and keep protecting the array.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x8Cu});  // SRWD + WP=3
    chip.reset();
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x8Cu);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x41u, 0x55u});
    response = chipExchange(chip, {0x03u, 0x00u, 0x41u, 0xFFu});
    DUET_CHECK(response[3] == 0xFFu);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x01u, 0x80u});  // SRWD only, WP=0
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x42u, 0x66u});
    response = chipExchange(chip, {0x03u, 0x00u, 0x42u, 0xFFu});
    DUET_CHECK(response[3] == 0x66u);  // SRWD does not block writes
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x80u);

    MemoryBackupStorage storage;
    storage.bytes.assign(32768u, 0xFFu);
    FramBackupMemory stored(32768u);
    stored.tick(0u);
    DUET_CHECK(stored.attachStorage(&storage));
    chipSend(stored, {0x06u});
    chipSend(stored, {0x02u, 0x7Fu, 0xFEu, 0xABu, 0xCDu});
    DUET_CHECK(storage.bytes[0x7FFEu] == 0xABu &&
               storage.bytes[0x7FFFu] == 0xCDu);
    DUET_CHECK(stored.snapshot(nullptr, 0u) == false);
}

void testSaveChipsFlash() {
    FlashBackupMemory chip(256u * 1024u);
    chip.tick(0u);
    DUET_CHECK(chip.sizeBytes() == 0x40000u);
    DUET_CHECK(chip.pageSize() == 0x100u);
    DUET_CHECK(chip.sectorSize() == 0x10000u);

    auto response = chipExchange(chip, {0x9Fu, 0xFFu, 0xFFu, 0xFFu, 0xFFu});
    DUET_CHECK(response[1] == 0x20u && response[2] == 0x40u &&
               response[3] == 0x12u && response[4] == 0xFFu);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // Without WREN, page program and erase are ignored.
    chipSend(chip, {0x02u, 0x00u, 0x00u, 0x10u, 0x12u});
    response = chipExchange(chip, {0x03u, 0x00u, 0x00u, 0x10u, 0xFFu});
    DUET_CHECK(response[4] == 0xFFu);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // Page write, WIP/WEL status and timeout, then read back.
    chipSend(chip, {0x06u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x02u);
    chipSend(chip, {0x0Au, 0x00u, 0x00u, 0x10u, 0xAAu, 0x55u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(1000u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(FlashBackupMemory::kPageWriteCycles + 1000u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);
    response = chipExchange(chip, {0x03u, 0x00u, 0x00u, 0x10u, 0xFFu, 0xFFu});
    DUET_CHECK(response[4] == 0xAAu && response[5] == 0x55u);

    // Page write wraps at the 256-byte page boundary.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x0Au, 0x00u, 0x00u, 0xFFu, 0x77u, 0x88u});
    chip.tick(3u * FlashBackupMemory::kPageWriteCycles);
    response = chipExchange(chip, {0x03u, 0x00u, 0x00u, 0xFFu, 0xFFu, 0xFFu});
    DUET_CHECK(response[4] == 0x77u);
    response = chipExchange(chip, {0x03u, 0x00u, 0x00u, 0x00u, 0xFFu});
    DUET_CHECK(response[4] == 0x88u);

    // Page program only clears bits (1 -> 0).
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x00u, 0x30u, 0xF0u, 0x0Fu});
    chip.tick(4u * FlashBackupMemory::kPageWriteCycles);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x00u, 0x30u, 0x0Fu, 0xF0u});
    chip.tick(5u * FlashBackupMemory::kPageWriteCycles);
    response = chipExchange(chip, {0x03u, 0x00u, 0x00u, 0x30u, 0xFFu, 0xFFu});
    DUET_CHECK(response[4] == 0x00u && response[5] == 0x00u);

    // Fast read consumes one dummy byte before data. The wrapping page
    // write erased the page first, so read the byte it wrote at 0x00.
    response = chipExchange(chip, {0x0Bu, 0x00u, 0x00u, 0x00u, 0x00u, 0xFFu});
    DUET_CHECK(response[5] == 0x88u);

    // Page erase clears one 256-byte page and clears WEL.
    chipSend(chip, {0x06u});
    chipSend(chip, {0xDBu, 0x00u, 0x00u, 0x10u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(5u * FlashBackupMemory::kPageWriteCycles +
              6u * FlashBackupMemory::kPageEraseCycles);
    response = chipExchange(chip, {0x03u, 0x00u, 0x00u, 0x10u, 0xFFu});
    DUET_CHECK(response[4] == 0xFFu);

    // 0A erases the whole addressed page before writing: untouched bytes in
    // the page become 0xFF while adjacent pages are preserved.
    const std::uint64_t step = FlashBackupMemory::kSectorEraseCycles / 2u;
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x03u, 0xFFu, 0x77u});
    chip.tick(FlashBackupMemory::kSectorEraseCycles);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x05u, 0x00u, 0x88u});
    chip.tick(FlashBackupMemory::kSectorEraseCycles + step);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x04u, 0x10u, 0x11u});
    chip.tick(2u * FlashBackupMemory::kSectorEraseCycles);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x04u, 0x20u, 0x22u});
    chip.tick(2u * FlashBackupMemory::kSectorEraseCycles + step);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x04u, 0xFFu, 0x33u});
    chip.tick(3u * FlashBackupMemory::kSectorEraseCycles);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x0Au, 0x00u, 0x04u, 0x00u, 0x5Au});
    chip.tick(3u * FlashBackupMemory::kSectorEraseCycles + step);
    DUET_CHECK(chip.data()[0x3FFu] == 0x77u);
    DUET_CHECK(chip.data()[0x400u] == 0x5Au);
    DUET_CHECK(chip.data()[0x410u] == 0xFFu);
    DUET_CHECK(chip.data()[0x420u] == 0xFFu);
    DUET_CHECK(chip.data()[0x4FFu] == 0xFFu);
    DUET_CHECK(chip.data()[0x500u] == 0x88u);

    // 0A with no data bytes leaves the page unchanged and asserts no WIP.
    chipSend(chip, {0x06u});
    chip.setChipSelect(true);
    (void)chip.transfer(0x0Au);
    (void)chip.transfer(0x00u);
    (void)chip.transfer(0x04u);
    (void)chip.transfer(0x00u);
    chip.setChipSelect(false);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK((response[1] & 0x01u) == 0u);
    DUET_CHECK(chip.data()[0x400u] == 0x5Au);
    DUET_CHECK(chip.data()[0x410u] == 0xFFu);
    chipSend(chip, {0x04u});
    chip.tick(4u * FlashBackupMemory::kSectorEraseCycles);

    // Sector erase clears 64 KiB but preserves the next sector.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x0Au, 0x01u, 0x23u, 0x44u, 0x11u, 0x22u});
    chip.tick(7u * FlashBackupMemory::kSectorEraseCycles);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x0Au, 0x02u, 0x00u, 0x00u, 0xA5u});
    chip.tick(8u * FlashBackupMemory::kSectorEraseCycles);
    DUET_CHECK(chip.data()[0x12345u] == 0x22u);
    DUET_CHECK(chip.data()[0x20000u] == 0xA5u);
    chipSend(chip, {0x06u});
    chipSend(chip, {0xD8u, 0x01u, 0x23u, 0x00u});
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(9u * FlashBackupMemory::kSectorEraseCycles);
    DUET_CHECK(chip.data()[0x12345u] == 0xFFu);
    DUET_CHECK(chip.data()[0x20000u] == 0xA5u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // CS abort before data leaves memory and busy state untouched.
    chipSend(chip, {0x06u});
    chip.setChipSelect(true);
    (void)chip.transfer(0x02u);
    (void)chip.transfer(0x00u);
    (void)chip.transfer(0x00u);
    (void)chip.transfer(0x40u);
    chip.setChipSelect(false);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x02u);
    DUET_CHECK(chip.data()[0x40u] == 0xFFu);
    chipSend(chip, {0x04u});

    // Optional 00h prefix for shared SPI/IR carts.
    response = chipExchange(chip, {0x00u, 0x9Fu, 0xFFu});
    DUET_CHECK(response[2] == 0x20u);

    // Deep power-down ignores commands except release (ABh).
    chipSend(chip, {0xB9u});
    DUET_CHECK(chip.deepPowerDown());
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0xFFu);
    chipSend(chip, {0xABu});
    DUET_CHECK(!chip.deepPowerDown());
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // Reset preserves data, clears transient WEL/deep-power state.
    chipSend(chip, {0x06u});
    chipSend(chip, {0xB9u});
    chip.reset();
    chip.tick(10u * FlashBackupMemory::kSectorEraseCycles);
    DUET_CHECK(!chip.deepPowerDown());
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);
    DUET_CHECK(chip.data()[0x20000u] == 0xA5u);

    MemoryBackupStorage storage;
    storage.bytes.assign(256u * 1024u, 0xFFu);
    FlashBackupMemory stored(256u * 1024u);
    stored.tick(0u);
    DUET_CHECK(stored.attachStorage(&storage));
    chipSend(stored, {0x06u});
    chipSend(stored, {0x02u, 0x00u, 0x00u, 0x50u, 0x5Au});
    DUET_CHECK(storage.bytes[0x50u] == 0x5Au);
    FlashBackupMemory loaded(256u * 1024u);
    loaded.tick(0u);
    DUET_CHECK(loaded.attachStorage(&storage));
    DUET_CHECK(loaded.data()[0x50u] == 0x5Au);
}

void testSaveChipsThroughAuxSpi() {
    EepromBackupMemory chip(8192u, 32u);
    chip.tick(0u);
    MemoryBackupStorage storage;
    storage.bytes.assign(8192u, 0xFFu);
    DUET_CHECK(chip.attachStorage(&storage));

    BackupCartridge cartridge;
    fillSyntheticRom(cartridge.rom);
    cartridge.chip = &chip;
    GameCardController gc;
    gc.tick(0u);
    gc.mount(&cartridge);
    std::uint64_t now = 0u;

    auto beginTransaction = [&]() {
        gc.writeAuxSpiCnt(0u, 0xA040u);  // enable, SPI mode, CS hold, baud 0
    };
    auto transferByte = [&](std::uint8_t out) -> std::uint8_t {
        gc.writeAuxSpiData(0u, out);
        for (unsigned cycle = 0u; cycle < 64u; ++cycle) {
            gc.tick(++now);
        }
        return gc.readAuxSpiData(0u);
    };
    auto endTransaction = [&]() {
        gc.writeAuxSpiCnt(0u, 0xA000u);  // clear hold -> deselect
    };

    beginTransaction();
    (void)transferByte(0x06u);  // WREN
    endTransaction();
    beginTransaction();
    (void)transferByte(0x02u);
    (void)transferByte(0x05u);
    (void)transferByte(0x00u);
    (void)transferByte(0xC3u);
    (void)transferByte(0x3Cu);
    endTransaction();
    DUET_CHECK(storage.bytes[0x500u] == 0xC3u);
    DUET_CHECK(storage.bytes[0x501u] == 0x3Cu);
    DUET_CHECK(storage.writes == 1);

    gc.tick(now += EepromBackupMemory::kWriteCycleMasterCycles + 64u);
    beginTransaction();
    (void)transferByte(0x03u);
    (void)transferByte(0x05u);
    (void)transferByte(0x00u);
    const std::uint8_t value = transferByte(0xFFu);
    const std::uint8_t next = transferByte(0xFFu);
    endTransaction();
    DUET_CHECK(value == 0xC3u && next == 0x3Cu);

    // Reset through the controller keeps save data and deselects the chip.
    gc.reset();
    DUET_CHECK(gc.readAuxSpiCnt(0u) == 0u);
    DUET_CHECK(chip.data()[0x500u] == 0xC3u);
    gc.mount(&cartridge);
    gc.tick(now += 1u);
    beginTransaction();
    (void)transferByte(0x03u);
    (void)transferByte(0x05u);
    (void)transferByte(0x00u);
    DUET_CHECK(transferByte(0xFFu) == 0xC3u);
    endTransaction();
}

void testSaveChipStorageLifecycle() {
    // A failed attach must not replace previously working storage, reset the
    // last-write status, or alter the save data.
    MemoryBackupStorage first;
    first.bytes.assign(8192u, 0xFFu);
    EepromBackupMemory chip(8192u, 32u);
    chip.tick(0u);
    DUET_CHECK(chip.attachStorage(&first));
    DUET_CHECK(chip.storage() == &first);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x10u, 0x11u});
    chip.tick(EepromBackupMemory::kWriteCycleMasterCycles);
    DUET_CHECK(first.writes == 1 && first.bytes[0x10u] == 0x11u);
    DUET_CHECK(chip.lastStorageWriteOk());

    first.failWrite = true;
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x11u, 0x22u});
    DUET_CHECK(!chip.lastStorageWriteOk());
    chip.tick(2u * EepromBackupMemory::kWriteCycleMasterCycles);
    first.failWrite = false;

    MemoryBackupStorage wrongSize;
    wrongSize.bytes.assign(16u, 0x00u);
    DUET_CHECK(!chip.attachStorage(&wrongSize));
    DUET_CHECK(chip.storage() == &first);
    DUET_CHECK(chip.hasStorage());
    DUET_CHECK(!chip.lastStorageWriteOk());
    DUET_CHECK(chip.data()[0x11u] == 0x22u);
    DUET_CHECK(first.bytes[0x11u] == 0xFFu);
    DUET_CHECK(wrongSize.reads == 1 && wrongSize.writes == 0);

    // The next commit still targets the original storage.
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x12u, 0x33u});
    chip.tick(3u * EepromBackupMemory::kWriteCycleMasterCycles);
    DUET_CHECK(chip.lastStorageWriteOk());
    DUET_CHECK(first.writes == 3);
    DUET_CHECK(first.bytes[0x11u] == 0x22u && first.bytes[0x12u] == 0x33u);

    // A failed initial attach leaves the chip detached.
    MemoryBackupStorage failing;
    failing.bytes.assign(8192u, 0xFFu);
    failing.failRead = true;
    EepromBackupMemory fresh(8192u, 32u);
    fresh.tick(0u);
    DUET_CHECK(!fresh.attachStorage(&failing));
    DUET_CHECK(!fresh.hasStorage());
    DUET_CHECK(fresh.data()[0] == 0xFFu);
    chipSend(fresh, {0x06u});
    chipSend(fresh, {0x02u, 0x00u, 0x20u, 0x44u});
    DUET_CHECK(fresh.data()[0x20u] == 0x44u);
    DUET_CHECK(failing.writes == 0);

    // Detach, modify in memory, and attach without loading: memory wins and
    // only the next save commit updates storage.
    MemoryBackupStorage stored;
    stored.bytes.assign(32768u, 0xFFu);
    FramBackupMemory fram(32768u);
    fram.tick(0u);
    DUET_CHECK(fram.attachStorage(&stored));
    chipSend(fram, {0x06u});
    chipSend(fram, {0x02u, 0x01u, 0x00u, 0xAAu});
    DUET_CHECK(stored.bytes[0x100u] == 0xAAu);
    DUET_CHECK(fram.attachStorage(nullptr));
    DUET_CHECK(!fram.hasStorage());
    DUET_CHECK(fram.storage() == nullptr);
    chipSend(fram, {0x06u});
    chipSend(fram, {0x02u, 0x01u, 0x01u, 0xBBu});
    DUET_CHECK(fram.data()[0x101u] == 0xBBu);
    DUET_CHECK(stored.bytes[0x101u] == 0xFFu);
    const int readsBefore = stored.reads;
    DUET_CHECK(fram.attachStorage(&stored, false));
    DUET_CHECK(fram.hasStorage() && fram.storage() == &stored);
    DUET_CHECK(stored.reads == readsBefore);
    DUET_CHECK(fram.data()[0x100u] == 0xAAu &&
               fram.data()[0x101u] == 0xBBu);
    chipSend(fram, {0x06u});
    chipSend(fram, {0x02u, 0x01u, 0x02u, 0xCCu});
    DUET_CHECK(stored.bytes[0x100u] == 0xAAu &&
               stored.bytes[0x101u] == 0xBBu &&
               stored.bytes[0x102u] == 0xCCu);

    // Reattaching with loadExisting restores the stored image and a valid
    // switch to another storage reads that image instead.
    (void)fram.attachStorage(nullptr);
    chipSend(fram, {0x06u});
    chipSend(fram, {0x02u, 0x01u, 0x00u, 0x99u});
    DUET_CHECK(fram.attachStorage(&stored, true));
    DUET_CHECK(fram.data()[0x100u] == 0xAAu);
    MemoryBackupStorage second;
    second.bytes.assign(32768u, 0x11u);
    DUET_CHECK(fram.attachStorage(&second));
    DUET_CHECK(fram.storage() == &second);
    DUET_CHECK(fram.data()[0] == 0x11u && fram.data()[0x100u] == 0x11u);

    // loadData validates exact size, copies into memory, and defers the
    // storage commit until the next save event.
    MemoryBackupStorage loadStore;
    loadStore.bytes.assign(32768u, 0xFFu);
    FramBackupMemory loadChip(32768u);
    loadChip.tick(0u);
    DUET_CHECK(loadChip.attachStorage(&loadStore));
    std::vector<std::uint8_t> image(32768u, 0x5Au);
    DUET_CHECK(!loadChip.loadData(nullptr, image.size()));
    DUET_CHECK(!loadChip.loadData(image.data(), image.size() - 1u));
    DUET_CHECK(loadChip.data()[0] == 0xFFu);
    const int loadWritesBefore = loadStore.writes;
    DUET_CHECK(loadChip.loadData(image.data(), image.size()));
    DUET_CHECK(loadChip.data()[0] == 0x5Au &&
               loadChip.data()[32767] == 0x5Au);
    DUET_CHECK(loadStore.writes == loadWritesBefore);
    DUET_CHECK(loadStore.bytes[0] == 0xFFu);
    chipSend(loadChip, {0x06u});
    chipSend(loadChip, {0x02u, 0x00u, 0x20u, 0x77u});
    DUET_CHECK(loadStore.bytes[0] == 0x5Au &&
               loadStore.bytes[0x20u] == 0x77u);

    // Reset commits dirty in-flight data from each chip and clears transient
    // state. EEPROM: data written but not yet deselected is committed.
    MemoryBackupStorage eepromStore;
    eepromStore.bytes.assign(8192u, 0xFFu);
    EepromBackupMemory eeprom(8192u, 32u);
    eeprom.tick(0u);
    DUET_CHECK(eeprom.attachStorage(&eepromStore));
    eeprom.setChipSelect(true);
    (void)eeprom.transfer(0x06u);
    eeprom.setChipSelect(false);
    eeprom.setChipSelect(true);
    (void)eeprom.transfer(0x02u);
    (void)eeprom.transfer(0x01u);
    (void)eeprom.transfer(0x00u);
    (void)eeprom.transfer(0xABu);
    DUET_CHECK(eeprom.data()[0x100u] == 0xABu);
    DUET_CHECK(eepromStore.bytes[0x100u] == 0xFFu &&
               eepromStore.writes == 0);
    eeprom.reset();
    DUET_CHECK(eepromStore.writes == 1 &&
               eepromStore.bytes[0x100u] == 0xABu);
    auto response = chipExchange(eeprom, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);  // WIP/WEL cleared by reset

    // EEPROM busy status is also cleared by reset.
    chipSend(eeprom, {0x06u});
    chipSend(eeprom, {0x02u, 0x01u, 0x01u, 0xCDu});
    response = chipExchange(eeprom, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    eeprom.reset();
    response = chipExchange(eeprom, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);
    DUET_CHECK(eepromStore.bytes[0x101u] == 0xCDu);

    // FRAM: write applied in memory while selected is committed by reset.
    MemoryBackupStorage framStore;
    framStore.bytes.assign(32768u, 0xFFu);
    FramBackupMemory framInFlight(32768u);
    framInFlight.tick(0u);
    DUET_CHECK(framInFlight.attachStorage(&framStore));
    framInFlight.setChipSelect(true);
    (void)framInFlight.transfer(0x06u);
    framInFlight.setChipSelect(false);
    framInFlight.setChipSelect(true);
    (void)framInFlight.transfer(0x02u);
    (void)framInFlight.transfer(0x00u);
    (void)framInFlight.transfer(0x30u);
    (void)framInFlight.transfer(0xEEu);
    DUET_CHECK(framInFlight.data()[0x30u] == 0xEEu);
    DUET_CHECK(framStore.writes == 0 && framStore.bytes[0x30u] == 0xFFu);
    framInFlight.reset();
    DUET_CHECK(framStore.writes == 1 && framStore.bytes[0x30u] == 0xEEu);
    response = chipExchange(framInFlight, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // FLASH: page-program data applies in memory and is committed by reset;
    // reset also clears deep power-down and busy status.
    MemoryBackupStorage flashStore;
    flashStore.bytes.assign(256u * 1024u, 0xFFu);
    FlashBackupMemory flashInFlight(256u * 1024u);
    flashInFlight.tick(0u);
    DUET_CHECK(flashInFlight.attachStorage(&flashStore));
    flashInFlight.setChipSelect(true);
    (void)flashInFlight.transfer(0x06u);
    flashInFlight.setChipSelect(false);
    flashInFlight.setChipSelect(true);
    (void)flashInFlight.transfer(0x02u);
    (void)flashInFlight.transfer(0x00u);
    (void)flashInFlight.transfer(0x00u);
    (void)flashInFlight.transfer(0x40u);
    (void)flashInFlight.transfer(0x99u);
    DUET_CHECK(flashInFlight.data()[0x40u] == 0x99u);
    DUET_CHECK(flashStore.writes == 0 && flashStore.bytes[0x40u] == 0xFFu);
    flashInFlight.reset();
    DUET_CHECK(flashStore.writes == 1 && flashStore.bytes[0x40u] == 0x99u);
    response = chipExchange(flashInFlight, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);
}

void testSaveChipBoundariesAndTiming() {
    // Constructors clamp sizes and page sizes as documented.
    {
        EepromBackupMemory zero(0u);
        DUET_CHECK(zero.sizeBytes() == 1u);
        DUET_CHECK(zero.pageSize() == 1u);
        EepromBackupMemory largePage(8192u, 0xFFFFu);
        DUET_CHECK(largePage.pageSize() == 8192u);
    }
    {
        FlashBackupMemory maximumSize(0xFFFFFFFFu);
        DUET_CHECK(maximumSize.sizeBytes() == 16u * 1024u * 1024u);
    }

    // Busy countdown: equal cycles do nothing, a backwards cycle only rebases,
    // boundary elapsed clears on the exact cycle, and large gaps saturate.
    EepromBackupMemory chip(8192u, 32u);
    chip.tick(100u);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x10u, 0x55u});
    auto response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(100u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(50u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(50u + EepromBackupMemory::kWriteCycleMasterCycles - 1u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(50u + EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);
    chip.tick(50u + 20u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // Reset drops the tick baseline; the next tick re-bases and an equal
    // cycle does not consume the new write's busy period.
    chip.reset();
    chip.tick(1000000u);
    chipSend(chip, {0x06u});
    chipSend(chip, {0x02u, 0x00u, 0x11u, 0x66u});
    chip.tick(1000000u);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x01u);
    chip.tick(1000000u + EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(chip, {0x05u, 0xFFu});
    DUET_CHECK(response[1] == 0x00u);

    // Non-power-of-two EEPROM: in-bounds page wrap stays in bounds and
    // out-of-range addresses return 0xFF without wrapping or writing.
    EepromBackupMemory odd(300u, 16u);
    odd.tick(0u);
    DUET_CHECK(odd.sizeBytes() == 300u && odd.pageSize() == 16u);
    chipSend(odd, {0x06u});
    chipSend(odd, {0x02u, 0x01u, 0x2Bu, 0x5Au});
    odd.tick(EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(odd, {0x03u, 0x01u, 0x2Bu, 0xFFu});
    DUET_CHECK(response[3] == 0x5Au);
    chipSend(odd, {0x06u});
    // Bytes after 0x12B map to 0x12C..0x12F (past the 300-byte end, skipped)
    // before the sixth supplied byte wraps within the page to 0x120.
    chipSend(odd, {0x02u, 0x01u, 0x2Bu, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u,
                   0x66u});
    odd.tick(2u * EepromBackupMemory::kWriteCycleMasterCycles);
    DUET_CHECK(odd.data()[0x12Bu] == 0x11u);
    DUET_CHECK(odd.data()[0x120u] == 0x66u);
    chipSend(odd, {0x06u});
    chipSend(odd, {0x02u, 0x01u, 0x2Cu, 0xEEu});
    odd.tick(3u * EepromBackupMemory::kWriteCycleMasterCycles);
    response = chipExchange(odd, {0x03u, 0x01u, 0x2Cu, 0xFFu, 0xFFu});
    DUET_CHECK(response[3] == 0xFFu && response[4] == 0xFFu);
    DUET_CHECK(odd.data()[0] == 0xFFu);

    // Non-power-of-two FRAM skips out-of-range writes and reads 0xFF.
    FramBackupMemory oddFram(1000u);
    oddFram.tick(0u);
    chipSend(oddFram, {0x06u});
    chipSend(oddFram, {0x02u, 0x03u, 0xE7u, 0xAAu, 0xBBu});
    DUET_CHECK(oddFram.data()[999] == 0xAAu);
    DUET_CHECK(oddFram.data()[0] == 0xFFu);
    response = chipExchange(oddFram, {0x03u, 0x03u, 0xE7u, 0xFFu, 0xFFu});
    DUET_CHECK(response[3] == 0xAAu && response[4] == 0xFFu);
    DUET_CHECK(chipExchange(oddFram, {0x9Fu, 0xFFu})[1] == 0xFFu);

    // Power-of-two FRAM wraps reads and writes at the end of the array.
    FramBackupMemory wrap(8u);
    wrap.tick(0u);
    chipSend(wrap, {0x06u});
    chipSend(wrap, {0x02u, 0x00u, 0x07u, 0x12u, 0x34u});
    DUET_CHECK(wrap.data()[7] == 0x12u && wrap.data()[0] == 0x34u);
    response = chipExchange(wrap, {0x03u, 0x00u, 0x07u, 0xFFu, 0xFFu});
    DUET_CHECK(response[3] == 0x12u && response[4] == 0x34u);

    // Non-power-of-two FLASH page write: 0A erases the valid part of the page,
    // skipped wrapped-tail bytes do not clear dirty/busy, and the next write
    // wraps to the page base. Out-of-range 0A is ignored.
    MemoryBackupStorage oddStore;
    oddStore.bytes.assign(0x1F0u, 0xFFu);
    FlashBackupMemory oddFlash(0x1F0u);
    oddFlash.tick(0u);
    DUET_CHECK(oddFlash.attachStorage(&oddStore));
    chipSend(oddFlash, {0x06u});
    oddFlash.setChipSelect(true);
    (void)oddFlash.transfer(0x0Au);
    (void)oddFlash.transfer(0x00u);
    (void)oddFlash.transfer(0x01u);
    (void)oddFlash.transfer(0xE0u);
    for (unsigned i = 0u; i < 0x20u; ++i) {
        (void)oddFlash.transfer(static_cast<std::uint8_t>(0x40u + i));
    }
    DUET_CHECK(oddFlash.data()[0x1E0u] == 0x40u);
    DUET_CHECK(oddFlash.data()[0x1EFu] == 0x4Fu);
    DUET_CHECK(oddFlash.data()[0x100u] == 0xFFu);
    DUET_CHECK(oddStore.writes == 0);
    (void)oddFlash.transfer(0x5Au);
    oddFlash.setChipSelect(false);
    DUET_CHECK(oddFlash.data()[0x100u] == 0x5Au);
    DUET_CHECK(oddStore.writes == 1);
    DUET_CHECK(oddStore.bytes[0x100u] == 0x5Au &&
               oddStore.bytes[0x1E0u] == 0x40u &&
               oddStore.bytes[0x1EFu] == 0x4Fu);
    DUET_CHECK(oddStore.bytes == oddFlash.data());
    response = chipExchange(oddFlash, {0x05u, 0xFFu});
    DUET_CHECK((response[1] & 0x01u) != 0u);
    oddFlash.tick(FlashBackupMemory::kPageWriteCycles);
    response = chipExchange(oddFlash, {0x05u, 0xFFu});
    DUET_CHECK((response[1] & 0x01u) == 0u);
    chipSend(oddFlash, {0x06u});
    chipSend(oddFlash, {0x0Au, 0x00u, 0x01u, 0xF0u, 0x77u});
    response = chipExchange(oddFlash, {0x05u, 0xFFu});
    DUET_CHECK((response[1] & 0x01u) == 0u);
    DUET_CHECK(oddFlash.data()[0] == 0xFFu &&
               oddFlash.data()[0x100u] == 0x5Au);
    DUET_CHECK(oddStore.writes == 1);
}

void testSaveChipStressAndPersistence() {
    // EEPROM write/commit/readback stress with every write committed.
    MemoryBackupStorage eepromStore;
    eepromStore.bytes.assign(8192u, 0xFFu);
    EepromBackupMemory eeprom(8192u, 32u);
    eeprom.tick(0u);
    DUET_CHECK(eeprom.attachStorage(&eepromStore));
    std::uint64_t cycle = 0u;
    for (unsigned i = 0u; i < 48u; ++i) {
        const std::uint32_t address = (i * 73u + 5u) % 8192u;
        const std::uint8_t value =
            static_cast<std::uint8_t>((i * 37u + 11u) & 0xFFu);
        chipSend(eeprom, {0x06u});
        chipSend(eeprom, {0x02u, static_cast<std::uint8_t>(address >> 8u),
                          static_cast<std::uint8_t>(address & 0xFFu), value});
        cycle += EepromBackupMemory::kWriteCycleMasterCycles;
        eeprom.tick(cycle);
        DUET_CHECK(eepromStore.writes == static_cast<int>(i + 1u));
        DUET_CHECK(eeprom.data()[address] == value);
        DUET_CHECK(eepromStore.bytes[address] == value);
        const auto read = chipExchange(
            eeprom, {0x03u, static_cast<std::uint8_t>(address >> 8u),
                     static_cast<std::uint8_t>(address & 0xFFu), 0xFFu});
        DUET_CHECK(read[3] == value);
    }
    DUET_CHECK(eepromStore.bytes == eeprom.data());

    // FRAM write/commit/readback stress including end-of-array wrap.
    MemoryBackupStorage framStore;
    framStore.bytes.assign(32768u, 0xFFu);
    FramBackupMemory fram(32768u);
    fram.tick(0u);
    DUET_CHECK(fram.attachStorage(&framStore));
    for (unsigned i = 0u; i < 64u; ++i) {
        const std::uint32_t address = (i * 257u + 13u) % 32768u;
        const std::uint8_t v0 =
            static_cast<std::uint8_t>((i * 19u + 7u) & 0xFFu);
        const std::uint8_t v1 = static_cast<std::uint8_t>(v0 ^ 0xFFu);
        const std::uint8_t v2 = static_cast<std::uint8_t>(v0 + 1u);
        chipSend(fram, {0x06u});
        chipSend(fram, {0x02u,
                        static_cast<std::uint8_t>(address >> 8u),
                        static_cast<std::uint8_t>(address & 0xFFu),
                        v0, v1, v2});
        DUET_CHECK(framStore.writes == static_cast<int>(i + 1u));
        const std::uint32_t p0 = address;
        const std::uint32_t p1 = (address + 1u) % 32768u;
        const std::uint32_t p2 = (address + 2u) % 32768u;
        DUET_CHECK(fram.data()[p0] == v0 && fram.data()[p1] == v1 &&
                   fram.data()[p2] == v2);
        DUET_CHECK(framStore.bytes == fram.data());
        const auto read = chipExchange(
            fram, {0x03u, static_cast<std::uint8_t>(address >> 8u),
                   static_cast<std::uint8_t>(address & 0xFFu),
                   0xFFu, 0xFFu, 0xFFu});
        DUET_CHECK(read[3] == v0 && read[4] == v1 && read[5] == v2);
    }

    // FLASH page write / program / page erase / sector erase stress, each
    // operation committed to storage and read back.
    MemoryBackupStorage flashStore;
    flashStore.bytes.assign(256u * 1024u, 0xFFu);
    FlashBackupMemory flash(256u * 1024u);
    flash.tick(0u);
    DUET_CHECK(flash.attachStorage(&flashStore));
    int expectedWrites = 0;
    cycle = 0u;
    auto flashPageWrite = [&](std::uint32_t address,
                              const std::vector<std::uint8_t>& data) {
        chipSend(flash, {0x06u});
        const std::uint8_t b0 = static_cast<std::uint8_t>((address >> 16u) & 0xFFu);
        const std::uint8_t b1 = static_cast<std::uint8_t>((address >> 8u) & 0xFFu);
        const std::uint8_t b2 = static_cast<std::uint8_t>(address & 0xFFu);
        chipSendBytes(flash, {0x0Au, b0, b1, b2}, data);
        ++expectedWrites;
        cycle += FlashBackupMemory::kPageWriteCycles;
        flash.tick(cycle);
        DUET_CHECK(flashStore.writes == expectedWrites);
        DUET_CHECK(flashStore.bytes == flash.data());
    };
    for (unsigned i = 0u; i < 24u; ++i) {
        const std::uint32_t page = (i * 37u + 3u) % 1024u;
        const std::uint32_t base = page * 0x100u;
        const std::uint32_t offset = (i * 7u) & 0x3Fu;
        const std::uint32_t address = base + offset;
        std::vector<std::uint8_t> payload;
        for (unsigned j = 0u; j < 4u; ++j) {
            payload.push_back(static_cast<std::uint8_t>(
                (i * 29u + j * 17u + 5u) & 0xFFu));
        }
        flashPageWrite(address, payload);
        for (unsigned j = 0u; j < 4u; ++j) {
            DUET_CHECK(flash.data()[address + j] == payload[j]);
        }
        const std::uint8_t b0 = static_cast<std::uint8_t>((address >> 16u) & 0xFFu);
        const std::uint8_t b1 = static_cast<std::uint8_t>((address >> 8u) & 0xFFu);
        const std::uint8_t b2 = static_cast<std::uint8_t>(address & 0xFFu);
        std::vector<std::uint8_t> read;
        chipReadBytes(flash, {0x03u, b0, b1, b2}, read, 4u);
        DUET_CHECK(read.size() == 4u);
        for (unsigned j = 0u; j < 4u; ++j) {
            DUET_CHECK(read[j] == payload[j]);
        }
    }
    for (unsigned i = 0u; i < 8u; ++i) {
        const std::uint32_t page = 100u + i * 3u;
        const std::uint32_t base = page * 0x100u;
        const std::uint32_t offset = (i * 5u) & 0x3Fu;
        const std::uint32_t address = base + offset;
        const std::uint8_t value =
            static_cast<std::uint8_t>((i * 41u + 0x31u) & 0xFFu);
        std::vector<std::uint8_t> payload(1u, value);
        flashPageWrite(address, payload);
        DUET_CHECK(flash.data()[address] == value);
        chipSend(flash, {0x06u});
        const std::uint8_t b0 = static_cast<std::uint8_t>((address >> 16u) & 0xFFu);
        const std::uint8_t b1 = static_cast<std::uint8_t>((address >> 8u) & 0xFFu);
        const std::uint8_t b2 = static_cast<std::uint8_t>(address & 0xFFu);
        chipSend(flash, {0xDBu, b0, b1, b2});
        ++expectedWrites;
        cycle += FlashBackupMemory::kPageEraseCycles;
        flash.tick(cycle);
        DUET_CHECK(flashStore.writes == expectedWrites);
        DUET_CHECK(flash.data()[address] == 0xFFu);
        DUET_CHECK(flashStore.bytes == flash.data());
    }
    // Sector erase clears the targeted sector and preserves the next one.
    flashPageWrite(0x00100u, std::vector<std::uint8_t>(1u, 0xA5u));
    flashPageWrite(0x10100u, std::vector<std::uint8_t>(1u, 0x5Au));
    chipSend(flash, {0x06u});
    chipSend(flash, {0xD8u, 0x00u, 0x01u, 0x00u});
    ++expectedWrites;
    cycle += FlashBackupMemory::kSectorEraseCycles;
    flash.tick(cycle);
    DUET_CHECK(flashStore.writes == expectedWrites);
    DUET_CHECK(flash.data()[0x100u] == 0xFFu);
    DUET_CHECK(flash.data()[0x10100u] == 0x5Au);
    DUET_CHECK(flashStore.bytes == flash.data());
}

void testSaveChipsThroughAuxSpiLifecycle() {
    // FLASH through AUXSPI: storage commit on /CS release, WIP timeout, and
    // reset commit/deselect while chip select is held.
    MemoryBackupStorage flashStore;
    flashStore.bytes.assign(256u * 1024u, 0xFFu);
    FlashBackupMemory flash(256u * 1024u);
    flash.tick(0u);
    DUET_CHECK(flash.attachStorage(&flashStore));
    BackupCartridge flashCart;
    fillSyntheticRom(flashCart.rom);
    flashCart.chip = &flash;
    GameCardController gc;
    gc.tick(0u);
    gc.mount(&flashCart);
    std::uint64_t now = 0u;
    auto begin = [&]() { gc.writeAuxSpiCnt(0u, 0xA040u); };
    auto transferByte = [&](std::uint8_t out) -> std::uint8_t {
        gc.writeAuxSpiData(0u, out);
        for (unsigned cycle = 0u; cycle < 64u; ++cycle) {
            gc.tick(++now);
        }
        return gc.readAuxSpiData(0u);
    };
    auto end = [&]() { gc.writeAuxSpiCnt(0u, 0xA000u); };

    begin();
    (void)transferByte(0x06u);
    end();
    begin();
    (void)transferByte(0x0Au);
    (void)transferByte(0x00u);
    (void)transferByte(0x01u);
    (void)transferByte(0x00u);
    (void)transferByte(0xDEu);
    (void)transferByte(0xADu);
    end();
    DUET_CHECK(flashStore.bytes[0x100u] == 0xDEu &&
               flashStore.bytes[0x101u] == 0xADu);
    DUET_CHECK(flashStore.writes == 1);
    begin();
    (void)transferByte(0x05u);
    const std::uint8_t busyStatus = transferByte(0xFFu);
    end();
    DUET_CHECK((busyStatus & 0x01u) != 0u);
    now += FlashBackupMemory::kPageWriteCycles / 2u;
    gc.tick(now);
    begin();
    (void)transferByte(0x05u);
    const std::uint8_t halfStatus = transferByte(0xFFu);
    end();
    DUET_CHECK((halfStatus & 0x01u) != 0u);
    now += FlashBackupMemory::kPageWriteCycles;
    gc.tick(now);
    begin();
    (void)transferByte(0x05u);
    const std::uint8_t doneStatus = transferByte(0xFFu);
    end();
    DUET_CHECK((doneStatus & 0x01u) == 0u);
    begin();
    (void)transferByte(0x03u);
    (void)transferByte(0x00u);
    (void)transferByte(0x01u);
    (void)transferByte(0x00u);
    DUET_CHECK(transferByte(0xFFu) == 0xDEu);
    DUET_CHECK(transferByte(0xFFu) == 0xADu);
    end();

    // Leave a FLASH page write selected with CS hold; reset must deselect and
    // commit the dirty page before clearing busy/WEL state.
    MemoryBackupStorage heldStore;
    heldStore.bytes.assign(256u * 1024u, 0xFFu);
    FlashBackupMemory heldFlash(256u * 1024u);
    heldFlash.tick(0u);
    DUET_CHECK(heldFlash.attachStorage(&heldStore));
    BackupCartridge heldCart;
    fillSyntheticRom(heldCart.rom);
    heldCart.chip = &heldFlash;
    GameCardController heldGc;
    heldGc.tick(0u);
    heldGc.mount(&heldCart);
    std::uint64_t heldNow = 0u;
    auto heldBegin = [&]() { heldGc.writeAuxSpiCnt(0u, 0xA040u); };
    auto heldTransfer = [&](std::uint8_t out) -> std::uint8_t {
        heldGc.writeAuxSpiData(0u, out);
        for (unsigned cycle = 0u; cycle < 64u; ++cycle) {
            heldGc.tick(++heldNow);
        }
        return heldGc.readAuxSpiData(0u);
    };
    auto heldEnd = [&]() { heldGc.writeAuxSpiCnt(0u, 0xA000u); };
    heldBegin();
    (void)heldTransfer(0x06u);
    heldEnd();
    heldBegin();
    (void)heldTransfer(0x0Au);
    (void)heldTransfer(0x00u);
    (void)heldTransfer(0x00u);
    (void)heldTransfer(0x80u);
    (void)heldTransfer(0x5Au);
    DUET_CHECK(heldFlash.data()[0x80u] == 0x5Au);
    DUET_CHECK(heldStore.writes == 0 && heldStore.bytes[0x80u] == 0xFFu);
    heldGc.reset();
    DUET_CHECK(heldStore.writes == 1 && heldStore.bytes[0x80u] == 0x5Au);
    heldGc.mount(&heldCart);
    heldNow += 1u;
    heldGc.tick(heldNow);
    heldBegin();
    (void)heldTransfer(0x05u);
    const std::uint8_t resetStatus = heldTransfer(0xFFu);
    heldEnd();
    DUET_CHECK(resetStatus == 0x00u);
    heldBegin();
    (void)heldTransfer(0x03u);
    (void)heldTransfer(0x00u);
    (void)heldTransfer(0x00u);
    (void)heldTransfer(0x80u);
    DUET_CHECK(heldTransfer(0xFFu) == 0x5Au);
    heldEnd();

    // FRAM through AUXSPI: a held chip select is released by an EXMEMCNT
    // ownership change, which commits the pending write to storage.
    MemoryBackupStorage framStore;
    framStore.bytes.assign(32768u, 0xFFu);
    FramBackupMemory fram(32768u);
    fram.tick(0u);
    DUET_CHECK(fram.attachStorage(&framStore));
    BackupCartridge framCart;
    fillSyntheticRom(framCart.rom);
    framCart.chip = &fram;
    GameCardController framGc;
    framGc.tick(0u);
    framGc.mount(&framCart);
    std::uint64_t framNow = 0u;
    auto framBegin = [&]() { framGc.writeAuxSpiCnt(0u, 0xA040u); };
    auto framTransfer = [&](std::uint8_t out) -> std::uint8_t {
        framGc.writeAuxSpiData(0u, out);
        for (unsigned cycle = 0u; cycle < 64u; ++cycle) {
            framGc.tick(++framNow);
        }
        return framGc.readAuxSpiData(0u);
    };
    auto framEnd = [&]() { framGc.writeAuxSpiCnt(0u, 0xA000u); };
    framBegin();
    (void)framTransfer(0x06u);
    framEnd();
    framBegin();
    (void)framTransfer(0x02u);
    (void)framTransfer(0x00u);
    (void)framTransfer(0x20u);
    (void)framTransfer(0x77u);
    DUET_CHECK(fram.data()[0x20u] == 0x77u);
    DUET_CHECK(framStore.bytes[0x20u] == 0xFFu && framStore.writes == 0);
    framGc.writeExmemCnt(0u, 0x0800u);  // ARM7 takes ownership
    DUET_CHECK(framStore.writes == 1 && framStore.bytes[0x20u] == 0x77u);
    framGc.writeAuxSpiData(0u, 0x99u);  // non-owner write ignored
    for (unsigned cycle = 0u; cycle < 64u; ++cycle) {
        framGc.tick(++framNow);
    }
    DUET_CHECK(framStore.writes == 1);
    DUET_CHECK(fram.data()[0x20u] == 0x77u);
    framGc.writeExmemCnt(0u, 0x0000u);  // ARM9 owns again
    framBegin();
    (void)framTransfer(0x03u);
    (void)framTransfer(0x00u);
    (void)framTransfer(0x20u);
    DUET_CHECK(framTransfer(0xFFu) == 0x77u);
    framEnd();
}

}  // namespace

int main() {
    testRomImageAndCartridge();
    testKeyTableLoading();
    testSecureAreaDecryption();
    testRegisterBanksAndMasks();
    testExmemCntBehaviour();
    testStartGatingAndReset();
    testUnencryptedCommands();
    testKey1VectorsAndStreams();
    testKey1SecureBlocks();
    testKey2CommandsAndStuck();
    testSeedPortApplication();
    testTimingAndFifo();
    testInterruptsAndOwnership();
    testSpiTransport();
    testMountUnmountResetSemantics();
    testSaveChipsEeprom();
    testSaveChipsFram();
    testSaveChipsFlash();
    testSaveChipsThroughAuxSpi();
    testSaveChipStorageLifecycle();
    testSaveChipBoundariesAndTiming();
    testSaveChipStressAndPersistence();
    testSaveChipsThroughAuxSpiLifecycle();

    std::printf("duet_cart_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
