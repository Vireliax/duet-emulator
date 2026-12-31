#include "duet/system/machine.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "duet/cart/cartridge.h"
#include "duet/cart/game_card.h"
#include "duet/firmware/firmware.h"
#include "duet/memory/builtin_bios.h"
#include "duet/memory/memory_bus.h"
#include "duet/system/spi.h"
#include "key1_fixture.h"
#include "test_support.h"

namespace {

using namespace duet::cpu;
using namespace duet::system;

constexpr CpuModel kArm9 = CpuModel::Arm946eS;
constexpr CpuModel kArm7 = CpuModel::Arm7Tdmi;

constexpr std::uint32_t kSpiCnt = 0x040001C0u;
constexpr std::uint32_t kSpiData = 0x040001C2u;
constexpr std::uint32_t kPostflg = 0x04000300u;
constexpr std::uint32_t kBiosProt = 0x04000308u;
constexpr std::uint32_t kExmemCnt = 0x04000204u;

void put16(std::vector<std::uint8_t>& bytes, std::size_t offset,
           std::uint16_t value) {
    bytes[offset] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[offset + 1u] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
}

void put32(std::vector<std::uint8_t>& bytes, std::size_t offset,
           std::uint32_t value) {
    bytes[offset] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[offset + 1u] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    bytes[offset + 2u] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
    bytes[offset + 3u] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
}

std::uint16_t get16(const std::vector<std::uint8_t>& bytes, std::size_t offset) {
    return static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(bytes[offset]) |
        (static_cast<std::uint32_t>(bytes[offset + 1u]) << 8));
}

std::uint32_t get32(const std::vector<std::uint8_t>& bytes, std::size_t offset) {
    return static_cast<std::uint32_t>(bytes[offset]) |
           (static_cast<std::uint32_t>(bytes[offset + 1u]) << 8) |
           (static_cast<std::uint32_t>(bytes[offset + 2u]) << 16) |
           (static_cast<std::uint32_t>(bytes[offset + 3u]) << 24);
}

void writeUserSettings(std::vector<std::uint8_t>& fw, std::size_t area,
                       std::uint16_t counter, std::uint8_t fill) {
    fw[area] = 5u;
    fw[area + 1u] = 0u;
    for (std::size_t i = 2u; i < 0x70u; ++i) {
        fw[area + i] = static_cast<std::uint8_t>(fill + i);
    }
    put16(fw, area + 0x70u, static_cast<std::uint16_t>(counter & 0x7Fu));
    const std::uint16_t crc = duet::firmware::crc16(
        fw.data() + area, 0x70u, 0xFFFFu);
    put16(fw, area + 0x72u, crc);
}

std::vector<std::uint8_t> makeFirmware() {
    using namespace duet::firmware;
    std::vector<std::uint8_t> fw(kImageSize, 0xFFu);
    fw[0x08] = 'M';
    fw[0x09] = 'A';
    fw[0x0A] = 'C';
    fw[0x0B] = 0u;
    put16(fw, 0x00u, 0x0080u);  // part3 address field
    put16(fw, 0x02u, 0x0090u);  // part4 address field
    put16(fw, 0x04u, 0x1234u);  // part3/4 CRC
    put16(fw, 0x0Cu, 0x0100u);  // part1 address field
    put16(fw, 0x10u, 0x0200u);  // part2 address field
    put16(fw, 0x14u, 0x2000u);  // chip size code 2, all shifts 0
    put16(fw, 0x16u, 0x00A0u);  // part5 address field
    fw[0x1Du] = 0xFFu;          // original DS console type
    put16(fw, 0x20u, 0x7FC0u);  // user settings offset 0x3FE00 >> 3
    put16(fw, 0x26u, 0x5678u);  // part5 CRC
    put16(fw, 0x2Au, 0u);
    put16(fw, 0x2Cu, 8u);       // Wi-Fi config length (CRC covers length + data)
    for (std::size_t i = 0u; i < 8u; ++i) {
        fw[0x2Eu + i] = static_cast<std::uint8_t>(0xA0u + i);
    }
    put16(fw, 0x2Au, crc16(fw.data() + 0x2Cu, 8u, 0x0000u));
    writeUserSettings(fw, kUserSettingsArea0, 3u, 0x10u);
    // Area 1 stays invalid (0xFFFF version) by default.
    return fw;
}

struct CartFixture {
    std::vector<std::uint8_t> rom;
    duet::cart::RomImage view;
};

CartFixture makeCartridge(std::uint32_t arm9Entry = 0x02000000u,
                          std::uint32_t arm7Entry = 0x03800000u,
                          bool validCrc = true) {
    CartFixture fixture;
    fixture.rom.assign(0x800u, 0x00u);
    put32(fixture.rom, 0x20u, 0x200u);        // ARM9 ROM offset
    put32(fixture.rom, 0x24u, arm9Entry);     // ARM9 entry
    put32(fixture.rom, 0x28u, 0x02000000u);   // ARM9 RAM address
    put32(fixture.rom, 0x2Cu, 0x20u);         // ARM9 size
    put32(fixture.rom, 0x30u, 0x300u);        // ARM7 ROM offset
    put32(fixture.rom, 0x34u, arm7Entry);     // ARM7 entry
    put32(fixture.rom, 0x38u, 0x03800000u);   // ARM7 RAM address
    put32(fixture.rom, 0x3Cu, 0x20u);         // ARM7 size
    fixture.rom[0x60] = 0x34u;
    fixture.rom[0x61] = 0x12u;
    fixture.rom[0x62] = 0xCDu;
    fixture.rom[0x63] = 0xABu;
    put16(fixture.rom, 0x6Cu, 0xBEEFu);       // secure area CRC field
    // ARM9: MOV r0,#0x42 ; B .
    put32(fixture.rom, 0x200u, 0xE3A00042u);
    put32(fixture.rom, 0x204u, 0xEAFFFFFEu);
    // ARM7: MOV r1,#0x55 ; B .
    put32(fixture.rom, 0x300u, 0xE3A01055u);
    put32(fixture.rom, 0x304u, 0xEAFFFFFEu);
    const std::uint16_t crc = duet::firmware::crc16(
        fixture.rom.data(), 0x15Eu, 0xFFFFu);
    put16(fixture.rom, 0x15Eu,
          validCrc ? crc : static_cast<std::uint16_t>(crc ^ 0xFFFFu));
    fixture.view.setImage(fixture.rom.data(), fixture.rom.size());
    return fixture;
}

void loadBios(Machine& machine, bool arm9 = true, bool arm7 = true) {
    std::vector<std::uint8_t> bios7(0x4000u, 0x00u);
    std::vector<std::uint8_t> bios9(0x1000u, 0x00u);
    if (arm7) {
        DUET_CHECK(machine.memory().loadArm7Bios(bios7.data(), bios7.size()));
    }
    if (arm9) {
        DUET_CHECK(machine.memory().loadArm9Bios(bios9.data(), bios9.size()));
    }
}

void testFirmwareValidationAndUserSettings() {
    using namespace duet::firmware;
    DUET_CHECK(crc16(nullptr, 0u, 0xFFFFu) == 0xFFFFu);
    const std::uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    DUET_CHECK(crc16(digits, sizeof(digits), 0x0000u) == 0xBB3Du);
    DUET_CHECK(crc16(digits, sizeof(digits), 0xFFFFu) == 0x4B37u);

    std::vector<std::uint8_t> fw = makeFirmware();
    DUET_CHECK(Firmware::validateImage(fw.data(), fw.size()) ==
               FirmwareError::None);
    DUET_CHECK(Firmware::validateImage(nullptr, 0u) ==
               FirmwareError::MissingImage);
    DUET_CHECK(Firmware::validateImage(fw.data(), fw.size() - 1u) ==
               FirmwareError::InvalidSize);

    {
        std::vector<std::uint8_t> bad = fw;
        bad[0x08] = 'Z';
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::InvalidIdentifier);
        bad = fw;
        bad[0x08] = 'X';
        bad[0x09] = 'B';
        bad[0x0A] = 'O';
        bad[0x0B] = 'O';
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::None);
    }
    {
        std::vector<std::uint8_t> bad = fw;
        bad[0x1D] = 0x01u;
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::UnsupportedConsole);
    }
    {
        std::vector<std::uint8_t> bad = fw;
        put16(bad, 0x14u, 0x1000u);  // chip-size code 1
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::InvalidChipSize);
    }
    {
        std::vector<std::uint8_t> bad = fw;
        put16(bad, 0x00u, 0u);
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::InvalidBootAddress);
    }
    {
        std::vector<std::uint8_t> bad = fw;
        put16(bad, 0x20u, 0u);
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::InvalidSettingsOffset);
    }
    {
        std::vector<std::uint8_t> bad = fw;
        bad[0x2Au] ^= 0xFFu;
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::InvalidWifiConfig);
    }
    {
        std::vector<std::uint8_t> bad = fw;
        bad[kUserSettingsArea0] = 4u;
        DUET_CHECK(Firmware::validateImage(bad.data(), bad.size()) ==
                   FirmwareError::InvalidUserSettings);
    }

    Firmware image;
    DUET_CHECK(image.load(fw.data(), fw.size()) == FirmwareError::None);
    DUET_CHECK(image.loaded());
    DUET_CHECK(image.size() == kImageSize);
    DUET_CHECK(image.consoleType() == 0xFFu);
    DUET_CHECK(image.userSettingsOffset() == kUserSettingsArea0);
    DUET_CHECK(image.part3Crc() == 0x1234u);
    DUET_CHECK(image.part5Crc() == 0x5678u);
    DUET_CHECK(std::memcmp(image.data(), fw.data(), fw.size()) == 0);

    // A failed load leaves the previous valid image in place.
    std::vector<std::uint8_t> invalid = fw;
    invalid[0x1D] = 0x77u;
    DUET_CHECK(image.load(invalid.data(), invalid.size()) ==
               FirmwareError::UnsupportedConsole);
    DUET_CHECK(image.loaded());
    DUET_CHECK(std::memcmp(image.data(), fw.data(), fw.size()) == 0);

    // Newest user-settings selection and CRC validation.
    std::vector<std::uint8_t> settingsFw = makeFirmware();
    writeUserSettings(settingsFw, kUserSettingsArea0, 0x7Fu, 0x20u);
    writeUserSettings(settingsFw, kUserSettingsArea1, 0x00u, 0x60u);
    DUET_CHECK(image.load(settingsFw.data(), settingsFw.size()) ==
               FirmwareError::None);
    DUET_CHECK(image.isValidUserSettingsArea(kUserSettingsArea0));
    DUET_CHECK(image.isValidUserSettingsArea(kUserSettingsArea1));
    std::uint32_t newest = 0u;
    DUET_CHECK(image.newestUserSettingsOffset(newest));
    DUET_CHECK(newest == kUserSettingsArea1);
    std::array<std::uint8_t, kUserSettingsChecksumLength> settings{};
    DUET_CHECK(image.copyUserSettings(settings.data()));
    DUET_CHECK(settings[2] == static_cast<std::uint8_t>(0x60u + 2u));

    // GBATEK rule: area1 is newer only when count1 == (count0 + 1) & 0x7F.
    writeUserSettings(settingsFw, kUserSettingsArea1, 0x06u, 0x60u);
    DUET_CHECK(image.load(settingsFw.data(), settingsFw.size()) ==
               FirmwareError::None);
    DUET_CHECK(image.newestUserSettingsOffset(newest));
    DUET_CHECK(newest == kUserSettingsArea0);

    writeUserSettings(settingsFw, kUserSettingsArea0, 0x05u, 0x20u);
    DUET_CHECK(image.load(settingsFw.data(), settingsFw.size()) ==
               FirmwareError::None);
    DUET_CHECK(image.newestUserSettingsOffset(newest));
    DUET_CHECK(newest == kUserSettingsArea1);

    writeUserSettings(settingsFw, kUserSettingsArea0, 0x7Fu, 0x20u);
    writeUserSettings(settingsFw, kUserSettingsArea1, 0x07u, 0x60u);
    DUET_CHECK(image.load(settingsFw.data(), settingsFw.size()) ==
               FirmwareError::None);
    DUET_CHECK(image.newestUserSettingsOffset(newest));
    DUET_CHECK(newest == kUserSettingsArea0);

    settingsFw[kUserSettingsArea0] = 0u;  // invalidate area 0
    DUET_CHECK(image.load(settingsFw.data(), settingsFw.size()) ==
               FirmwareError::None);
    DUET_CHECK(!image.isValidUserSettingsArea(kUserSettingsArea0));
    DUET_CHECK(image.newestUserSettingsOffset(newest));
    DUET_CHECK(newest == kUserSettingsArea1);

    settingsFw[kUserSettingsArea1 + 0x72u] ^= 0xFFu;  // break area 1 CRC
    DUET_CHECK(image.load(settingsFw.data(), settingsFw.size()) ==
               FirmwareError::InvalidUserSettings);
    image.clear();
    DUET_CHECK(!image.loaded());
}

void testGeneratedDefaultFirmware() {
    using namespace duet::firmware;
    DUET_CHECK(Firmware::generateDefaultImage(nullptr) ==
               FirmwareError::MissingImage);
    std::vector<std::uint8_t> generated(kImageSize, 0xCCu);
    DUET_CHECK(Firmware::generateDefaultImage(generated.data()) ==
               FirmwareError::None);
    DUET_CHECK(Firmware::validateImage(generated.data(), generated.size()) ==
               FirmwareError::None);
    DUET_CHECK(generated[0x08] == 'M' && generated[0x09] == 'A' &&
               generated[0x0A] == 'C' && generated[0x0B] == 0u);
    DUET_CHECK(generated[0x1Du] == 0xFFu);
    DUET_CHECK(get16(generated, 0x20u) == 0x7FC0u);
    const std::uint16_t wifiLength = get16(generated, 0x2Cu);
    DUET_CHECK(wifiLength == 0x00E0u);
    DUET_CHECK(get16(generated, 0x2Au) ==
               crc16(generated.data() + 0x2Cu, wifiLength, 0x0000u));
    bool wifiZeroed = true;
    for (std::uint32_t i = 2u; i < wifiLength; ++i) {
        if (generated[0x2Cu + i] != 0u) {
            wifiZeroed = false;
        }
    }
    DUET_CHECK(wifiZeroed);
    DUET_CHECK(get16(generated, kUserSettingsArea0 + 0x70u) == 0u);
    DUET_CHECK(get16(generated, kUserSettingsArea1 + 0x70u) == 1u);

    Firmware image;
    DUET_CHECK(!image.loaded());
    DUET_CHECK(image.origin() == FirmwareOrigin::None);
    DUET_CHECK(!image.isBuiltIn());
    DUET_CHECK(image.loadDefault() == FirmwareError::None);
    DUET_CHECK(image.loaded());
    DUET_CHECK(image.origin() == FirmwareOrigin::BuiltIn);
    DUET_CHECK(image.isBuiltIn());
    DUET_CHECK(image.size() == kImageSize);
    DUET_CHECK(image.validationError() == FirmwareError::None);
    DUET_CHECK(std::memcmp(image.data(), generated.data(), kImageSize) == 0);
    DUET_CHECK(image.isValidUserSettingsArea(kUserSettingsArea0));
    DUET_CHECK(image.isValidUserSettingsArea(kUserSettingsArea1));
    std::uint32_t newest = 0u;
    DUET_CHECK(image.newestUserSettingsOffset(newest));
    DUET_CHECK(newest == kUserSettingsArea1);
    std::array<std::uint8_t, kUserSettingsChecksumLength> settings{};
    DUET_CHECK(image.copyUserSettings(settings.data()));
    DUET_CHECK(settings[0] == 5u && settings[1] == 0u);
    bool settingsZeroed = true;
    for (std::uint32_t i = 2u; i < kUserSettingsChecksumLength; ++i) {
        if (settings[i] != 0u) {
            settingsZeroed = false;
        }
    }
    DUET_CHECK(settingsZeroed);
    DUET_CHECK(image.readByte(0u) == generated[0]);
    DUET_CHECK(image.readByte(kImageSize) == generated[0]);
    DUET_CHECK(image.readByte(kImageSize + 0x20u) == generated[0x20u]);

    // User uploads keep their own origin; loadDefault switches back to BuiltIn.
    std::vector<std::uint8_t> user = makeFirmware();
    DUET_CHECK(image.load(user.data(), user.size()) == FirmwareError::None);
    DUET_CHECK(image.origin() == FirmwareOrigin::User);
    DUET_CHECK(!image.isBuiltIn());
    DUET_CHECK(image.loadDefault() == FirmwareError::None);
    DUET_CHECK(image.origin() == FirmwareOrigin::BuiltIn);
    DUET_CHECK(image.isBuiltIn());
    image.clear();
    DUET_CHECK(!image.loaded());
    DUET_CHECK(image.origin() == FirmwareOrigin::None);
    DUET_CHECK(!image.isBuiltIn());
    DUET_CHECK(image.size() == 0u);
    DUET_CHECK(image.readByte(0u) == 0xFFu);
}

void testBuiltinBiosImagesAndFreeBiosServices() {
    using duet::memory::BiosOrigin;
    using duet::memory::MemoryBus;
    const std::uint8_t* arm7 = duet::memory::builtinArm7Bios();
    const std::uint8_t* arm9 = duet::memory::builtinArm9Bios();
    DUET_CHECK(arm7 != nullptr);
    DUET_CHECK(arm9 != nullptr);
    DUET_CHECK(duet::memory::kBuiltinBiosArm7ImageLength > 0u);
    DUET_CHECK(duet::memory::kBuiltinBiosArm7ImageLength <
               MemoryBus::kArm7BiosSize);
    DUET_CHECK(duet::memory::kBuiltinBiosArm9ImageLength > 0u);
    DUET_CHECK(duet::memory::kBuiltinBiosArm9ImageLength <
               MemoryBus::kArm9BiosSize);
    // Both images begin with an unconditional ARM branch vector.
    DUET_CHECK((arm7[3] & 0x0Fu) == 0x0Au);
    DUET_CHECK((arm9[3] & 0x0Fu) == 0x0Au);

    MemoryBus bus;
    DUET_CHECK(!bus.hasArm7Bios());
    DUET_CHECK(!bus.hasArm9Bios());
    DUET_CHECK(bus.arm7BiosOrigin() == BiosOrigin::None);
    DUET_CHECK(bus.arm9BiosOrigin() == BiosOrigin::None);
    DUET_CHECK(bus.loadBuiltinArm7Bios());
    DUET_CHECK(bus.hasArm7Bios());
    DUET_CHECK(bus.arm7BiosOrigin() == BiosOrigin::BuiltIn);
    DUET_CHECK(bus.loadBuiltinArm9Bios());
    DUET_CHECK(bus.hasArm9Bios());
    DUET_CHECK(bus.arm9BiosOrigin() == BiosOrigin::BuiltIn);

    bool arm7SourceMatches = true;
    for (std::uint32_t i = 0u;
         i < duet::memory::kBuiltinBiosArm7ImageLength; ++i) {
        std::uint8_t byte = 0xAAu;
        if (!bus.read8(kArm7, i, byte) || byte != arm7[i]) {
            arm7SourceMatches = false;
        }
    }
    DUET_CHECK(arm7SourceMatches);
    bool arm7PaddingZero = true;
    for (std::uint32_t i = duet::memory::kBuiltinBiosArm7ImageLength;
         i < MemoryBus::kArm7BiosSize; ++i) {
        std::uint8_t byte = 0xAAu;
        if (!bus.read8(kArm7, i, byte) || byte != 0u) {
            arm7PaddingZero = false;
        }
    }
    DUET_CHECK(arm7PaddingZero);
    bool arm9SourceMatches = true;
    for (std::uint32_t i = 0u;
         i < duet::memory::kBuiltinBiosArm9ImageLength; ++i) {
        std::uint8_t byte = 0xAAu;
        if (!bus.read8(kArm9, MemoryBus::kArm9BiosBase + i, byte) ||
            byte != arm9[i]) {
            arm9SourceMatches = false;
        }
    }
    DUET_CHECK(arm9SourceMatches);
    bool arm9PaddingZero = true;
    for (std::uint32_t i = duet::memory::kBuiltinBiosArm9ImageLength;
         i < MemoryBus::kArm9BiosSize; ++i) {
        std::uint8_t byte = 0xAAu;
        if (!bus.read8(kArm9, MemoryBus::kArm9BiosBase + i, byte) ||
            byte != 0u) {
            arm9PaddingZero = false;
        }
    }
    DUET_CHECK(arm9PaddingZero);

    // A user replacement takes the User origin until built-in reload.
    std::vector<std::uint8_t> user7(MemoryBus::kArm7BiosSize, 0x5Au);
    DUET_CHECK(bus.loadArm7Bios(user7.data(), user7.size()));
    DUET_CHECK(bus.arm7BiosOrigin() == BiosOrigin::User);
    std::uint8_t first = 0u;
    DUET_CHECK(bus.read8(kArm7, 0u, first) && first == 0x5Au);
    DUET_CHECK(bus.loadBuiltinArm7Bios());
    DUET_CHECK(bus.arm7BiosOrigin() == BiosOrigin::BuiltIn);
    DUET_CHECK(bus.read8(kArm7, 0u, first) && first == arm7[0]);

    // Execute FreeBIOS SWI 09h (signed divide) through each CPU's vector.
    // ARM SWI comments are carried in bits 23:16 because the handler reads
    // the byte at LR-2.
    auto runDivide = [&](CpuModel model) {
        MemoryBus swiBus;
        const bool loaded = model == kArm7 ? swiBus.loadBuiltinArm7Bios()
                                           : swiBus.loadBuiltinArm9Bios();
        DUET_CHECK(loaded);
        duet::cpu::Cpu cpu(model);
        cpu.reset();
        // The handler switches to System mode, so give both banked SPs room.
        cpu.setCpsr(0x000000DFu);
        cpu.setReg(13u, 0x02006000u);
        cpu.setCpsr(0x000000D3u);
        cpu.setReg(13u, 0x02008000u);
        DUET_CHECK(swiBus.write32(model, 0x02000000u, 0xEF090000u));
        DUET_CHECK(swiBus.write32(model, 0x02000004u, 0xEAFFFFFEu));
        cpu.setReg(0u, 100u);
        cpu.setReg(1u, 7u);
        cpu.setPc(0x02000000u);
        bool ok = true;
        std::uint32_t steps = 0u;
        while (cpu.pc() != 0x02000004u && steps < 100000u) {
            if (cpu.step(swiBus) != StepResult::Ok) {
                ok = false;
                break;
            }
            ++steps;
        }
        DUET_CHECK(ok);
        DUET_CHECK(cpu.pc() == 0x02000004u);
        DUET_CHECK(cpu.reg(0u) == 14u);
        DUET_CHECK(cpu.reg(1u) == 2u);
        DUET_CHECK(cpu.mode() == duet::cpu::ProcessorMode::Supervisor);
    };
    runDivide(kArm7);
    runDivide(kArm9);
}

void testBuiltinAssetsDirectBootWithGeneratedFirmware() {
    Machine machine;
    DUET_CHECK(machine.firmware().loadDefault() ==
               duet::firmware::FirmwareError::None);
    DUET_CHECK(machine.firmware().origin() ==
               duet::firmware::FirmwareOrigin::BuiltIn);
    DUET_CHECK(machine.firmware().isBuiltIn());
    DUET_CHECK(machine.memory().loadBuiltinArm7Bios());
    DUET_CHECK(machine.memory().loadBuiltinArm9Bios());
    DUET_CHECK(machine.memory().arm7BiosOrigin() ==
               duet::memory::BiosOrigin::BuiltIn);
    DUET_CHECK(machine.memory().arm9BiosOrigin() ==
               duet::memory::BiosOrigin::BuiltIn);
    // Both built-in BIOS vector tables are mapped before direct boot.
    auto loadLe32 = [](const std::uint8_t* bytes) {
        return static_cast<std::uint32_t>(bytes[0]) |
               (static_cast<std::uint32_t>(bytes[1]) << 8) |
               (static_cast<std::uint32_t>(bytes[2]) << 16) |
               (static_cast<std::uint32_t>(bytes[3]) << 24);
    };
    std::uint32_t vector = 0u;
    DUET_CHECK(machine.bus().read32(kArm9, 0xFFFF0008u, vector));
    DUET_CHECK(vector == loadLe32(duet::memory::builtinArm9Bios() + 8u));
    DUET_CHECK(machine.bus().read32(kArm7, 0x00000008u, vector));
    DUET_CHECK(vector == loadLe32(duet::memory::builtinArm7Bios() + 8u));
    CartFixture cart = makeCartridge();
    DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(), cart.rom.size()));
    DUET_CHECK(machine.bootDirect());
    DUET_CHECK(machine.boot().succeeded());
    DUET_CHECK(machine.boot().mode() == BootMode::Direct);
    DUET_CHECK(machine.boot().stage() == BootStage::Handoff);
    DUET_CHECK(machine.boot().error() == BootError::None);
    DUET_CHECK(machine.arm9().pc() == 0x02000000u);
    DUET_CHECK(machine.arm7().pc() == 0x03800000u);
    // The first 0x70 bytes of generated default settings (newest area 1:
    // version 5, zeroed payload) are copied to RAM at 0x027FFC80.
    std::uint8_t byte = 0xFFu;
    bool copiedSettingsMatch = true;
    for (std::uint32_t i = 0u;
         i < duet::firmware::kUserSettingsChecksumLength; ++i) {
        if (!machine.bus().read8(kArm9, 0x027FFC80u + i, byte) ||
            byte != machine.firmware().data()[
                        duet::firmware::kUserSettingsArea1 + i]) {
            copiedSettingsMatch = false;
        }
    }
    DUET_CHECK(copiedSettingsMatch);
    DUET_CHECK(machine.bus().read8(kArm9, 0x027FFC80u, byte) && byte == 5u);
    DUET_CHECK(machine.bus().read8(kArm9, 0x027FFC81u, byte) && byte == 0u);
    DUET_CHECK(machine.bus().read8(kArm9, 0x027FFCF0u, byte) && byte == 0u);
    // Built-in origins survive the boot; ARM9 BIOS stays readable while
    // direct boot's BIOSPROT protects the ARM7 BIOS from outside reads.
    DUET_CHECK(machine.firmware().isBuiltIn());
    DUET_CHECK(machine.memory().arm7BiosOrigin() ==
               duet::memory::BiosOrigin::BuiltIn);
    DUET_CHECK(machine.memory().arm9BiosOrigin() ==
               duet::memory::BiosOrigin::BuiltIn);
    DUET_CHECK(machine.bus().read32(kArm9, 0xFFFF0008u, vector));
    DUET_CHECK(vector == loadLe32(duet::memory::builtinArm9Bios() + 8u));
    // Blocked ARM7 BIOS reads complete with all-ones, not the vector.
    DUET_CHECK(machine.bus().read32(kArm7, 0x00000008u, vector));
    DUET_CHECK(vector == 0xFFFFFFFFu);
    // Handoff still executes the cartridge entries.
    machine.stepMasterCycle();
    DUET_CHECK(machine.arm9().reg(0u) == 0x42u);
    DUET_CHECK(machine.arm7().reg(1u) == 0x55u);
}

void testFirmwareSpiFlashProtocol() {
    using namespace duet::firmware;
    std::vector<std::uint8_t> fw = makeFirmware();
    Firmware image;
    DUET_CHECK(image.load(fw.data(), fw.size()) == FirmwareError::None);
    image.resetFlashDevice();
    DUET_CHECK(!image.chipSelected());
    DUET_CHECK(!image.writeEnable());
    DUET_CHECK(!image.deepPowerDown());

    auto xfer = [&image](std::uint8_t value) {
        return image.transfer(value);
    };
    auto select = [&image](bool selected) { image.setChipSelect(selected); };

    // RDID: opcode byte returns 0xFF, then 20 40 12, then 0xFF.
    select(true);
    DUET_CHECK(xfer(0x9Fu) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 0x20u);
    DUET_CHECK(xfer(0xFFu) == 0x40u);
    DUET_CHECK(xfer(0xFFu) == 0x12u);
    DUET_CHECK(xfer(0xFFu) == 0xFFu);
    select(false);

    // Status, WREN and WRDI.
    select(true);
    DUET_CHECK(xfer(0x05u) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 0x00u);
    select(false);
    select(true);
    DUET_CHECK(xfer(0x06u) == 0xFFu);
    select(false);
    DUET_CHECK(image.writeEnable());
    select(true);
    DUET_CHECK(xfer(0x05u) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 0x02u);
    select(false);
    select(true);
    DUET_CHECK(xfer(0x04u) == 0xFFu);
    select(false);
    DUET_CHECK(!image.writeEnable());

    // READ from address 0x000008 and endless wrap at 256 KiB.
    select(true);
    DUET_CHECK(xfer(0x03u) == 0xFFu);
    DUET_CHECK(xfer(0x00u) == 0xFFu);
    DUET_CHECK(xfer(0x00u) == 0xFFu);
    DUET_CHECK(xfer(0x08u) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 'M');
    DUET_CHECK(xfer(0xFFu) == 'A');
    DUET_CHECK(xfer(0xFFu) == 'C');
    select(false);

    select(true);
    DUET_CHECK(xfer(0x03u) == 0xFFu);
    DUET_CHECK(xfer(0x03u) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == image.readByte(kImageSize - 1u));
    DUET_CHECK(xfer(0xFFu) == image.readByte(0u));
    select(false);

    // FAST READ has one dummy byte before data.
    select(true);
    DUET_CHECK(xfer(0x0Bu) == 0xFFu);
    DUET_CHECK(xfer(0x00u) == 0xFFu);
    DUET_CHECK(xfer(0x00u) == 0xFFu);
    DUET_CHECK(xfer(0x08u) == 0xFFu);
    DUET_CHECK(xfer(0xFFu) == 0xFFu);  // dummy
    DUET_CHECK(xfer(0xFFu) == 'M');
    select(false);

    // Page program requires WEL, commits on CS release.
    auto program = [&xfer, &select](std::uint32_t address,
                                             const std::vector<std::uint8_t>& data,
                                             bool writeEnable) {
        if (writeEnable) {
            select(true);
            (void)xfer(0x06u);
            select(false);
        }
        select(true);
        (void)xfer(0x02u);
        (void)xfer(static_cast<std::uint8_t>((address >> 16) & 0xFFu));
        (void)xfer(static_cast<std::uint8_t>((address >> 8) & 0xFFu));
        (void)xfer(static_cast<std::uint8_t>(address & 0xFFu));
        for (std::uint8_t byte : data) {
            (void)xfer(byte);
        }
        select(false);
    };

    const std::uint8_t before0 = image.readByte(0x100u);
    program(0x100u, {0x0Fu, 0xF0u}, false);
    DUET_CHECK(image.readByte(0x100u) == before0);
    program(0x100u, {0x0Fu, 0xF0u}, true);
    DUET_CHECK(image.readByte(0x100u) == 0x0Fu);
    DUET_CHECK(image.readByte(0x101u) == 0xF0u);
    DUET_CHECK(!image.writeEnable());

    // Page program wraps within the 256-byte page (erased page 0x300).
    program(0x3FEu, {0x11u, 0x22u, 0x33u, 0x44u}, true);
    DUET_CHECK(image.readByte(0x3FEu) == 0x11u);
    DUET_CHECK(image.readByte(0x3FFu) == 0x22u);
    DUET_CHECK(image.readByte(0x300u) == 0x33u);
    DUET_CHECK(image.readByte(0x301u) == 0x44u);

    // Extra program bytes beyond 256 are ignored.
    std::vector<std::uint8_t> longData(260u);
    for (std::size_t i = 0u; i < longData.size(); ++i) {
        longData[i] = static_cast<std::uint8_t>(i % 251u);
    }
    const std::uint8_t nextBefore = image.readByte(0x300u);
    program(0x200u, longData, true);
    DUET_CHECK(image.readByte(0x200u) == 0x00u);
    DUET_CHECK(image.readByte(0x2FFu) == static_cast<std::uint8_t>(255u % 251u));
    DUET_CHECK(image.readByte(0x300u) == nextBefore);

    // Page write (0A) clears the rest of the page to 0xFF.
    select(true);
    (void)xfer(0x06u);
    select(false);
    select(true);
    (void)xfer(0x0Au);
    (void)xfer(0x00u);
    (void)xfer(0x04u);
    (void)xfer(0x10u);
    (void)xfer(0x01u);
    (void)xfer(0x02u);
    select(false);
    DUET_CHECK(image.readByte(0x400u) == 0xFFu);
    DUET_CHECK(image.readByte(0x410u) == 0x01u);
    DUET_CHECK(image.readByte(0x411u) == 0x02u);

    // Page erase 0xDB erases one 256-byte page.
    const std::uint8_t neighborBefore = image.readByte(0x0FFu);
    select(true);
    (void)xfer(0x06u);
    select(false);
    select(true);
    (void)xfer(0xDBu);
    (void)xfer(0x00u);
    (void)xfer(0x01u);
    (void)xfer(0x00u);
    select(false);
    DUET_CHECK(image.readByte(0x100u) == 0xFFu);
    DUET_CHECK(image.readByte(0x1FFu) == 0xFFu);
    DUET_CHECK(image.readByte(0x0FFu) == neighborBefore);
    DUET_CHECK(!image.writeEnable());

    // Sector erase 0xD8 erases 64 KiB.
    const std::uint8_t sectorNeighborBefore = image.readByte(0x0FFFFu);
    select(true);
    (void)xfer(0x06u);
    select(false);
    select(true);
    (void)xfer(0xD8u);
    (void)xfer(0x01u);
    (void)xfer(0x00u);
    (void)xfer(0x00u);
    select(false);
    DUET_CHECK(image.readByte(0x10000u) == 0xFFu);
    DUET_CHECK(image.readByte(0x1FFFFu) == 0xFFu);
    DUET_CHECK(image.readByte(0x20000u) == 0xFFu);
    DUET_CHECK(image.readByte(0x0FFFFu) == sectorNeighborBefore);

    // Deep power-down blanks reads until the release command 0xAB.
    select(true);
    (void)xfer(0xB9u);
    select(false);
    DUET_CHECK(image.deepPowerDown());
    select(true);
    (void)xfer(0x9Fu);
    DUET_CHECK(xfer(0xFFu) == 0xFFu);
    (void)xfer(0xABu);
    DUET_CHECK(!image.deepPowerDown());
    (void)xfer(0x9Fu);
    DUET_CHECK(xfer(0xFFu) == 0x20u);
    select(false);

    // resetFlashDevice clears protocol state but keeps guest-written bytes.
    const std::uint8_t kept = image.readByte(0x410u);
    select(true);
    (void)xfer(0x06u);
    image.resetFlashDevice();
    DUET_CHECK(!image.chipSelected());
    DUET_CHECK(!image.writeEnable());
    DUET_CHECK(!image.deepPowerDown());
    DUET_CHECK(image.readByte(0x410u) == kept);
}

void testSpiHostTimingIrqAndDevices() {
    std::vector<std::uint8_t> fwBytes = makeFirmware();
    duet::firmware::Firmware fw;
    DUET_CHECK(fw.load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);

    SpiController spi;
    int irqCount = 0;
    spi.attachIrq([](void* context) { ++(*static_cast<int*>(context)); }, &irqCount);
    spi.attachFirmware(&fw);

    DUET_CHECK(spi.readSpiCnt() == 0u);
    DUET_CHECK(spi.readSpiData() == 0u);
    spi.writeSpiData(0x9Fu);  // disabled: ignored
    DUET_CHECK(!spi.busy());

    spi.writeSpiCnt(0x8100u);
    DUET_CHECK(spi.readSpiCnt() == 0x8100u);
    spi.writeSpiData(0x9Fu);
    DUET_CHECK(spi.busy());
    DUET_CHECK(spi.readSpiCnt() == 0x8180u);
    DUET_CHECK(spi.readSpiData() == 0u);
    spi.writeSpiData(0xAAu);  // busy: ignored
    spi.tick(63u);
    DUET_CHECK(spi.busy());
    DUET_CHECK(irqCount == 0);
    spi.tick(64u);
    DUET_CHECK(!spi.busy());
    DUET_CHECK(spi.readSpiData() == 0xFFu);  // RDID opcode response
    DUET_CHECK(irqCount == 0);

    // IRQ enable raises ARM7 SPI IRQ bit on completion when enabled.
    spi.writeSpiCnt(0xC100u);
    spi.writeSpiData(0x9Fu);
    spi.tick(127u);
    DUET_CHECK(spi.busy());
    DUET_CHECK(irqCount == 0);
    spi.tick(128u);
    DUET_CHECK(!spi.busy());
    DUET_CHECK(irqCount == 1);

    // Hold chip select across a multi-byte RDID sequence.
    spi.reset();
    DUET_CHECK(spi.readSpiCnt() == 0u);
    spi.writeSpiCnt(0x8900u);  // enable, firmware, CS hold
    spi.writeSpiData(0x9Fu);
    spi.tick(64u);
    DUET_CHECK(spi.firmwareSelected());
    DUET_CHECK(spi.readSpiData() == 0xFFu);
    spi.writeSpiData(0xFFu);
    spi.tick(128u);
    DUET_CHECK(spi.readSpiData() == 0x20u);
    spi.writeSpiData(0xFFu);
    spi.tick(192u);
    DUET_CHECK(spi.readSpiData() == 0x40u);
    spi.writeSpiData(0xFFu);
    spi.tick(256u);
    DUET_CHECK(spi.readSpiData() == 0x12u);
    DUET_CHECK(spi.firmwareSelected());

    // Clearing hold while idle does not deselect immediately.
    spi.writeSpiCnt(0x8100u);
    DUET_CHECK(spi.firmwareSelected());
    spi.writeSpiData(0xFFu);
    spi.tick(320u);
    DUET_CHECK(!spi.firmwareSelected());
    DUET_CHECK(spi.readSpiData() == 0xFFu);

    // Disabling or changing device while idle deselects immediately.
    spi.writeSpiCnt(0x8900u);
    spi.writeSpiData(0x9Fu);
    spi.tick(384u);
    DUET_CHECK(spi.firmwareSelected());
    spi.writeSpiCnt(0x0000u);
    DUET_CHECK(!spi.firmwareSelected());
    spi.writeSpiCnt(0x8900u);
    spi.writeSpiData(0x9Fu);
    spi.tick(448u);
    DUET_CHECK(spi.firmwareSelected());
    spi.writeSpiCnt(0x8A00u);  // device 2 (touchscreen, absent)
    DUET_CHECK(!spi.firmwareSelected());

    // Absent devices return 0xFF.
    spi.writeSpiCnt(0x8300u);  // device 3 reserved
    spi.writeSpiData(0x9Fu);
    DUET_CHECK(spi.busy());
    spi.tick(512u);
    DUET_CHECK(!spi.busy());
    DUET_CHECK(spi.readSpiData() == 0xFFu);

    spi.writeSpiCnt(0x8000u);  // Powerman device 0, absent
    spi.writeSpiData(0x9Fu);
    spi.tick(576u);
    DUET_CHECK(spi.readSpiData() == 0xFFu);

    // Missing firmware on device 1 also returns 0xFF and selects nothing.
    SpiController noFirmware;
    noFirmware.writeSpiCnt(0x8100u);
    noFirmware.writeSpiData(0x9Fu);
    DUET_CHECK(noFirmware.busy());
    noFirmware.tick(64u);
    DUET_CHECK(noFirmware.readSpiData() == 0xFFu);
    DUET_CHECK(!noFirmware.firmwareSelected());

    // Baud field scales byte time: 64 << baud.
    noFirmware.writeSpiCnt(0x8103u);
    noFirmware.writeSpiData(0x00u);
    noFirmware.tick(64u + 511u);
    DUET_CHECK(noFirmware.busy());
    noFirmware.tick(64u + 512u);
    DUET_CHECK(!noFirmware.busy());

    // Reset clears host registers/busy and flash protocol state.
    SpiController resetSpi;
    resetSpi.attachFirmware(&fw);
    resetSpi.writeSpiCnt(0x8900u);
    resetSpi.writeSpiData(0x06u);  // WREN
    resetSpi.tick(64u);
    DUET_CHECK(fw.writeEnable());
    resetSpi.reset();
    DUET_CHECK(!resetSpi.busy());
    DUET_CHECK(!resetSpi.firmwareSelected());
    DUET_CHECK(resetSpi.readSpiCnt() == 0u);
    DUET_CHECK(!fw.writeEnable());
}

void testSpiThroughMachineBusAndInterrupts() {
    Machine machine;
    std::vector<std::uint8_t> fwBytes = makeFirmware();
    DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);
    DUET_CHECK(machine.spi().firmware() == &machine.firmware());

    std::uint16_t value16 = 0u;
    DUET_CHECK(!machine.bus().write16(kArm9, kSpiCnt, 0x8100u));
    DUET_CHECK(!machine.bus().write8(kArm9, kSpiData, 0x9Fu));
    DUET_CHECK(!machine.bus().read16(kArm9, kSpiCnt, value16));

    DUET_CHECK(machine.bus().write16(kArm7, kSpiCnt, 0x8100u));
    DUET_CHECK(machine.bus().read16(kArm7, kSpiCnt, value16));
    DUET_CHECK(value16 == 0x8100u);

    // Enable SPI IRQ on ARM7 (bit 23).
    machine.arm7Interrupts().writeIe(1u << 23);
    machine.arm7Interrupts().writeIme(1u);
    DUET_CHECK(machine.arm7Interrupts().pending() == 0u);
    DUET_CHECK(machine.bus().write16(kArm7, kSpiCnt, 0xC100u));
    DUET_CHECK(machine.bus().write8(kArm7, kSpiData, 0x9Fu));
    DUET_CHECK(machine.spi().busy());
    std::uint64_t guard = 0u;
    while (machine.spi().busy() && guard < 200u) {
        machine.stepMasterCycle();
        ++guard;
    }
    DUET_CHECK(!machine.spi().busy());
    DUET_CHECK(guard <= 66u);
    DUET_CHECK((machine.arm7Interrupts().pending() & (1u << 23)) != 0u);
    // IME enabled and IE bit 23 set -> ARM7 IRQ line is asserted.
    DUET_CHECK(machine.arm7().irqLine());
    DUET_CHECK((machine.arm9Interrupts().pending() & (1u << 23)) == 0u);

    // Reading SPIDATA returns the last received byte while enabled/idle.
    std::uint8_t data = 0u;
    DUET_CHECK(machine.bus().read8(kArm7, kSpiData, data));
    DUET_CHECK(data == 0xFFu);

    // Completing on the shared timeline is deterministic.
    Machine a;
    Machine b;
    DUET_CHECK(a.firmware().load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);
    DUET_CHECK(b.firmware().load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);
    DUET_CHECK(a.bus().write16(kArm7, kSpiCnt, 0xC100u));
    DUET_CHECK(b.bus().write16(kArm7, kSpiCnt, 0xC100u));
    DUET_CHECK(a.bus().write8(kArm7, kSpiData, 0x9Fu));
    DUET_CHECK(b.bus().write8(kArm7, kSpiData, 0x9Fu));
    a.runMasterCycles(64u);
    b.runMasterCycles(32u);
    b.runMasterCycles(32u);
    DUET_CHECK(a.spi().busy() == b.spi().busy());
    DUET_CHECK(a.spi().readSpiCnt() == b.spi().readSpiCnt());
    DUET_CHECK(a.arm7Interrupts().pending() == b.arm7Interrupts().pending());
    DUET_CHECK(a.masterCycles() == b.masterCycles());
}

void testPostflgThroughSystemBus() {
    Machine machine;
    std::uint8_t value = 0u;
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value));
    DUET_CHECK(value == 0u);
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, value));
    DUET_CHECK(value == 0u);

    // ARM9: bit0 set-only, bit1 read/write.
    DUET_CHECK(machine.bus().write8(kArm9, kPostflg, 0x03u));
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value));
    DUET_CHECK(value == 0x03u);
    DUET_CHECK(machine.bus().write8(kArm9, kPostflg, 0x00u));
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value));
    DUET_CHECK(value == 0x01u);
    DUET_CHECK(machine.bus().write8(kArm9, kPostflg, 0x02u));
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value));
    DUET_CHECK(value == 0x03u);
    DUET_CHECK(machine.bus().write8(kArm9, kPostflg, 0x00u));
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value));
    DUET_CHECK(value == 0x01u);

    // ARM7 writes are ignored unless executing below 0x4000. Only bit0 exists.
    DUET_CHECK(machine.bus().write8(kArm7, kPostflg, 0x03u));
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, value));
    DUET_CHECK(value == 0u);
    machine.bus().setExecutionPc(kArm7, 0x00003FFFu);
    DUET_CHECK(machine.bus().write8(kArm7, kPostflg, 0x03u));
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, value));
    DUET_CHECK(value == 0x01u);
    DUET_CHECK(machine.bus().write8(kArm7, kPostflg, 0x00u));
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, value));
    DUET_CHECK(value == 0x01u);
    machine.bus().setExecutionPc(kArm7, 0x00004000u);
    DUET_CHECK(machine.bus().write8(kArm7, kPostflg, 0x01u));

    machine.reset();
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value));
    DUET_CHECK(value == 0u);
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, value));
    DUET_CHECK(value == 0u);
}

// Regression for Pokemon HeartGold, whose ARM9 and ARM7 both read POSTFLG at
// 0x04000300 with a 16-bit LDRH. On hardware the register is an undocumented
// 32-bit location; rejecting wider accesses turned the reads into data aborts.
void testPostflgHalfwordWordAccess() {
    Machine machine;
    std::uint16_t value16 = 0u;
    std::uint32_t value32 = 0u;

    // ARM9 halfword read/write: bit0 set-only, bit1 read/write, upper bits 0.
    DUET_CHECK(machine.bus().read16(kArm9, kPostflg, value16));
    DUET_CHECK(value16 == 0u);
    DUET_CHECK(machine.bus().write16(kArm9, kPostflg, 0xFF03u));
    DUET_CHECK(machine.bus().read16(kArm9, kPostflg, value16));
    DUET_CHECK(value16 == 0x0003u);
    DUET_CHECK(machine.bus().write16(kArm9, kPostflg, 0x0000u));
    DUET_CHECK(machine.bus().read16(kArm9, kPostflg, value16));
    DUET_CHECK(value16 == 0x0001u);

    // ARM9 word access shares the same state as the byte and halfword views.
    DUET_CHECK(machine.bus().read32(kArm9, kPostflg, value32));
    DUET_CHECK(value32 == 0x00000001u);
    DUET_CHECK(machine.bus().write32(kArm9, kPostflg, 0xFFFFFF02u));
    DUET_CHECK(machine.bus().read32(kArm9, kPostflg, value32));
    DUET_CHECK(value32 == 0x00000003u);
    std::uint8_t value8 = 0u;
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, value8));
    DUET_CHECK(value8 == 0x03u);
    DUET_CHECK(machine.bus().read32(kArm9, kPostflg, value32));
    DUET_CHECK(value32 == 0x00000003u);

    // ARM7 wider views expose only bit 0 in the low byte. Writes remain
    // restricted to ARM7 code executing below 0x4000.
    machine.reset();
    DUET_CHECK(machine.bus().read16(kArm7, kPostflg, value16));
    DUET_CHECK(value16 == 0u);
    DUET_CHECK(machine.bus().read32(kArm7, kPostflg, value32));
    DUET_CHECK(value32 == 0u);
    DUET_CHECK(machine.bus().write16(kArm7, kPostflg, 0x0003u));
    DUET_CHECK(machine.bus().read16(kArm7, kPostflg, value16));
    DUET_CHECK(value16 == 0u);
    DUET_CHECK(machine.bus().write32(kArm7, kPostflg, 0x00000003u));
    DUET_CHECK(machine.bus().read32(kArm7, kPostflg, value32));
    DUET_CHECK(value32 == 0u);
    machine.bus().setExecutionPc(kArm7, 0x00003FFFu);
    DUET_CHECK(machine.bus().write16(kArm7, kPostflg, 0xFF03u));
    DUET_CHECK(machine.bus().read16(kArm7, kPostflg, value16));
    DUET_CHECK(value16 == 0x0001u);
    DUET_CHECK(machine.bus().write16(kArm7, kPostflg, 0x0000u));
    DUET_CHECK(machine.bus().read16(kArm7, kPostflg, value16));
    DUET_CHECK(value16 == 0x0001u);
    DUET_CHECK(machine.bus().write32(kArm7, kPostflg, 0xFFFFFF03u));
    DUET_CHECK(machine.bus().read32(kArm7, kPostflg, value32));
    DUET_CHECK(value32 == 0x00000001u);
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, value8));
    DUET_CHECK(value8 == 0x01u);
    machine.bus().setExecutionPc(kArm7, 0x00004000u);
    DUET_CHECK(machine.bus().write16(kArm7, kPostflg, 0x0000u));
    DUET_CHECK(machine.bus().read16(kArm7, kPostflg, value16));
    DUET_CHECK(value16 == 0x0001u);

    machine.reset();
    DUET_CHECK(machine.bus().read32(kArm9, kPostflg, value32));
    DUET_CHECK(value32 == 0u);
    DUET_CHECK(machine.bus().read16(kArm9, kPostflg, value16));
    DUET_CHECK(value16 == 0u);
}

void testBiosProtRegisterAndRestrictions() {
    Machine machine;
    std::vector<std::uint8_t> bios7(0x4000u);
    std::vector<std::uint8_t> bios9(0x1000u);
    for (std::size_t i = 0u; i < bios7.size(); ++i) {
        bios7[i] = static_cast<std::uint8_t>((i * 3u + 1u) & 0xFFu);
    }
    for (std::size_t i = 0u; i < bios9.size(); ++i) {
        bios9[i] = static_cast<std::uint8_t>((i * 5u + 7u) & 0xFFu);
    }
    DUET_CHECK(machine.memory().loadArm7Bios(bios7.data(), bios7.size()));
    DUET_CHECK(machine.memory().loadArm9Bios(bios9.data(), bios9.size()));

    // Protection disabled by reset: ARM7 reads BIOS directly as before.
    std::uint32_t value = 0u;
    DUET_CHECK(machine.bus().read32(kArm7, 0u, value));
    DUET_CHECK(value == get32(bios7, 0u));
    DUET_CHECK(machine.bus().read32(kArm7, kBiosProt, value));
    DUET_CHECK(value == 0u);
    DUET_CHECK(!machine.memory().arm7BiosProtLocked());

    // Zero writes do not lock. ARM9 cannot access BIOSPROT.
    DUET_CHECK(!machine.bus().write32(kArm9, kBiosProt, 0x1204u));
    DUET_CHECK(machine.bus().write32(kArm7, kBiosProt, 0x0000u));
    DUET_CHECK(!machine.memory().arm7BiosProtLocked());
    DUET_CHECK(machine.bus().write32(kArm7, kBiosProt, 0x1205u));
    DUET_CHECK(machine.memory().arm7BiosProtLocked());
    DUET_CHECK(machine.bus().read32(kArm7, kBiosProt, value));
    DUET_CHECK(value == 0x1204u);
    DUET_CHECK(machine.bus().write32(kArm7, kBiosProt, 0x00000100u));
    DUET_CHECK(machine.bus().read32(kArm7, kBiosProt, value));
    DUET_CHECK(value == 0x1204u);

    // Outside BIOS (no executing instruction) everything below 0x4000 is 0xFF.
    std::uint8_t value8 = 0u;
    std::uint16_t value16 = 0u;
    DUET_CHECK(machine.bus().read8(kArm7, 0x0123u, value8));
    DUET_CHECK(value8 == 0xFFu);
    DUET_CHECK(machine.bus().read16(kArm7, 0x0122u, value16));
    DUET_CHECK(value16 == 0xFFFFu);
    DUET_CHECK(machine.bus().read32(kArm7, 0x1204u, value));
    DUET_CHECK(value == 0xFFFFFFFFu);

    // PC below BIOSPROT can read the whole ARM7 BIOS.
    machine.bus().setExecutionPc(kArm7, 0x00000000u);
    DUET_CHECK(machine.bus().read32(kArm7, 0u, value));
    DUET_CHECK(value == get32(bios7, 0u));
    DUET_CHECK(machine.bus().read32(kArm7, 0x1200u, value));
    DUET_CHECK(value == get32(bios7, 0x1200u));
    DUET_CHECK(machine.bus().read32(kArm7, 0x2000u, value));
    DUET_CHECK(value == get32(bios7, 0x2000u));

    // PC at/above BIOSPROT can read only at/above BIOSPROT.
    machine.bus().setExecutionPc(kArm7, 0x00001204u);
    DUET_CHECK(machine.bus().read32(kArm7, 0x1200u, value));
    DUET_CHECK(value == 0xFFFFFFFFu);
    DUET_CHECK(machine.bus().read32(kArm7, 0x1204u, value));
    DUET_CHECK(value == get32(bios7, 0x1204u));
    DUET_CHECK(machine.bus().read8(kArm7, 0x1203u, value8));
    DUET_CHECK(value8 == 0xFFu);

    // PC outside BIOS can never read it.
    machine.bus().setExecutionPc(kArm7, 0x00004000u);
    DUET_CHECK(machine.bus().read32(kArm7, 0x1204u, value));
    DUET_CHECK(value == 0xFFFFFFFFu);
    machine.bus().setExecutionPc(kArm7, 0x02000000u);
    DUET_CHECK(machine.bus().read32(kArm7, 0x00000000u, value));
    DUET_CHECK(value == 0xFFFFFFFFu);

    // ARM9 BIOS is unaffected.
    machine.bus().setExecutionPc(kArm9, 0x02000000u);
    DUET_CHECK(machine.bus().read32(kArm9, 0xFFFF0000u, value));
    DUET_CHECK(value == get32(bios9, 0u));
    machine.bus().setExecutionPc(kArm7, 0xFFFFFFFFu);

    // Reset clears protection and lock but keeps uploaded BIOS images.
    machine.reset();
    DUET_CHECK(!machine.memory().arm7BiosProtLocked());
    DUET_CHECK(machine.bus().read32(kArm7, kBiosProt, value));
    DUET_CHECK(value == 0u);
    DUET_CHECK(machine.bus().read32(kArm7, 0u, value));
    DUET_CHECK(value == get32(bios7, 0u));
}

void testExecutionPcDrivesBiosProtAndPostflg() {
    Machine machine;
    std::vector<std::uint8_t> bios7(0x4000u, 0u);
    // ARM7 BIOS: LDR r0,[r1] at offset 0, data word at 0x100.
    put32(bios7, 0u, 0xE5910000u);
    put32(bios7, 0x100u, 0x44332211u);
    DUET_CHECK(machine.memory().loadArm7Bios(bios7.data(), bios7.size()));
    loadBios(machine, true, false);
    // ARM7 code outside BIOS at main RAM: LDR r0,[r1] ; MOV r2,#1 ; STRB r2,[r3].
    DUET_CHECK(machine.memory().write32(kArm7, 0x02000000u, 0xE5910000u));
    DUET_CHECK(machine.memory().write32(kArm7, 0x02000004u, 0xE3A02001u));
    DUET_CHECK(machine.memory().write32(kArm7, 0x02000008u, 0xE5C32000u));

    DUET_CHECK(machine.bus().write32(kArm7, kBiosProt, 0x1204u));
    machine.arm7().setPc(0u);
    machine.arm7().setReg(1u, 0x00000100u);
    machine.stepMasterCycle();
    DUET_CHECK(machine.arm7().reg(0u) == 0x44332211u);
    DUET_CHECK(machine.arm7().pc() == 4u);
    DUET_CHECK(machine.memory().executionPc(kArm7) == 0xFFFFFFFFu);

    // Outside BIOS the same load returns 0xFFFFFFFF (blocked -> 0xFF bytes).
    machine.arm7().setPc(0x02000000u);
    machine.arm7().setReg(1u, 0x00000100u);
    machine.stepMasterCycle();
    DUET_CHECK(machine.arm7().reg(0u) == 0xFFFFFFFFu);
    DUET_CHECK(machine.arm7().pc() == 0x02000004u);

    // POSTFLG write from outside BIOS (PC 0x02000004/08) is ignored.
    machine.arm7().setReg(3u, kPostflg);
    machine.stepMasterCycle();  // MOV r2,#1 at 0x02000004
    machine.stepMasterCycle();  // STRB at 0x02000008 (exec PC >= 0x4000)
    std::uint8_t postflg = 0u;
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, postflg));
    DUET_CHECK(postflg == 0u);

    // Put the same POSTFLG sequence at the start of ARM7 BIOS.
    put32(bios7, 0u, 0xE3A02001u);  // MOV r2,#1
    put32(bios7, 4u, 0xE5C32000u);  // STRB r2,[r3]
    DUET_CHECK(machine.memory().loadArm7Bios(bios7.data(), bios7.size()));
    machine.arm7().setPc(0u);
    machine.arm7().setReg(3u, kPostflg);
    machine.stepMasterCycle();  // MOV at PC 0
    machine.stepMasterCycle();  // STRB at PC 4 (< 0x4000)
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, postflg));
    DUET_CHECK(postflg == 1u);
}

void testFirmwareBootDiagnosticsAndStartup() {
    std::vector<std::uint8_t> fwBytes = makeFirmware();

    // Missing firmware.
    {
        Machine machine;
        loadBios(machine);
        DUET_CHECK(!machine.bootFirmware());
        DUET_CHECK(machine.boot().mode() == BootMode::Firmware);
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateFirmware);
        DUET_CHECK(machine.boot().error() == BootError::FirmwareMissing);
        DUET_CHECK(machine.boot().firmwareError() ==
                   duet::firmware::FirmwareError::MissingImage);
        DUET_CHECK(std::strcmp(bootStageName(machine.boot().stage()),
                               "validate-firmware") == 0);
        DUET_CHECK(std::strcmp(bootErrorName(machine.boot().error()),
                               "firmware-missing") == 0);
        DUET_CHECK(std::strcmp(bootModeName(machine.boot().mode()),
                               "firmware") == 0);
        DUET_CHECK(!machine.boot().succeeded());
    }

    // Invalid firmware after a previous valid image was cleared.
    {
        Machine machine;
        loadBios(machine);
        std::vector<std::uint8_t> bad = fwBytes;
        bad[0x1D] = 0x11u;
        DUET_CHECK(machine.firmware().load(bad.data(), bad.size()) ==
                   duet::firmware::FirmwareError::UnsupportedConsole);
        DUET_CHECK(!machine.bootFirmware());
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateFirmware);
        DUET_CHECK(machine.boot().error() == BootError::FirmwareInvalid);
        DUET_CHECK(machine.boot().firmwareError() ==
                   duet::firmware::FirmwareError::UnsupportedConsole);
    }

    // Missing BIOS.
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(!machine.bootFirmware());
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateBios);
        DUET_CHECK(machine.boot().error() == BootError::BiosMissing);
        loadBios(machine, false, true);
        DUET_CHECK(!machine.bootFirmware());
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateBios);
        DUET_CHECK(machine.boot().error() == BootError::BiosMissing);
    }

    // Successful firmware boot with both BIOS images and no cartridge.
    {
        Machine machine;
        loadBios(machine);
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        // Pretend a previous boot left machine state dirty.
        DUET_CHECK(machine.bus().write8(kArm9, kPostflg, 1u));
        machine.arm9().setPc(0x12345678u);
        machine.arm9().setReg(0u, 0xDEADBEEFu);
        machine.runMasterCycles(3u);

        DUET_CHECK(machine.bootFirmware());
        DUET_CHECK(machine.boot().succeeded());
        DUET_CHECK(machine.boot().mode() == BootMode::Firmware);
        DUET_CHECK(machine.boot().stage() == BootStage::Handoff);
        DUET_CHECK(machine.boot().error() == BootError::None);
        DUET_CHECK(machine.masterCycles() == 0u);
        DUET_CHECK(machine.arm9().pc() == 0xFFFF0000u);
        DUET_CHECK(machine.arm7().pc() == 0x00000000u);
        DUET_CHECK(machine.arm9().cpsr() == 0x000000D3u);
        DUET_CHECK(machine.arm7().cpsr() == 0x000000D3u);
        DUET_CHECK(machine.arm9().reg(0u) == 0u);
        DUET_CHECK(machine.arm9().reg(13u) == 0u);
        DUET_CHECK(machine.arm7().reg(13u) == 0u);
        std::uint8_t postflg = 0u;
        DUET_CHECK(machine.bus().read8(kArm9, kPostflg, postflg));
        DUET_CHECK(postflg == 0u);
        DUET_CHECK(machine.bus().read8(kArm7, kPostflg, postflg));
        DUET_CHECK(postflg == 0u);
        std::uint32_t prot = 0u;
        DUET_CHECK(machine.bus().read32(kArm7, kBiosProt, prot));
        DUET_CHECK(prot == 0u);
        DUET_CHECK(machine.memory().wramControl() == 0u);
        std::uint16_t exmem = 0u;
        DUET_CHECK(machine.bus().read16(kArm9, kExmemCnt, exmem));
        DUET_CHECK(exmem == duet::cart::GameCardController::kExmemCntResetValue);
        std::uint16_t spiCnt = 0u;
        DUET_CHECK(machine.bus().read16(kArm7, kSpiCnt, spiCnt));
        DUET_CHECK(spiCnt == 0u);
        DUET_CHECK(machine.spi().firmware() == &machine.firmware());
        DUET_CHECK(machine.firmware().loaded());
        DUET_CHECK(machine.memory().hasArm7Bios());
        DUET_CHECK(machine.memory().hasArm9Bios());
        DUET_CHECK(machine.gameCard().mounted() == false);
        DUET_CHECK(!machine.arm7Interrupts().line());
        DUET_CHECK(!machine.arm9Interrupts().line());
    }

    // Firmware boot with an invalid mounted cartridge is rejected at the
    // cartridge-validation stage and leaves the machine unchanged.
    {
        Machine machine;
        loadBios(machine);
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        CartFixture badCart = makeCartridge(0x02000000u, 0x03800000u, false);
        DUET_CHECK(machine.gameCard().mountRom(badCart.rom.data(),
                                               badCart.rom.size()));
        const std::uint32_t oldPc = machine.arm9().pc();
        DUET_CHECK(!machine.bootFirmware());
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateCartridge);
        DUET_CHECK(machine.boot().error() == BootError::CartridgeInvalid);
        DUET_CHECK(machine.arm9().pc() == oldPc);
    }
}

void testDirectBootValidationMemoryAndHandoff() {
    std::vector<std::uint8_t> fwBytes = makeFirmware();
    {
        Machine machine;
        DUET_CHECK(!machine.bootDirect());
        DUET_CHECK(machine.boot().mode() == BootMode::Direct);
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateFirmware);
        DUET_CHECK(machine.boot().error() == BootError::FirmwareMissing);
    }
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(!machine.bootDirect());
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateCartridge);
        DUET_CHECK(machine.boot().error() == BootError::CartridgeMissing);
    }

    auto expectInvalidCart = [&fwBytes](std::vector<std::uint8_t> rom) {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        duet::cart::RomImage view;
        view.setImage(rom.data(), rom.size());
        machine.gameCard().mount(&view);
        DUET_CHECK(!machine.bootDirect());
        DUET_CHECK(machine.boot().stage() == BootStage::ValidateCartridge);
        DUET_CHECK(machine.boot().error() == BootError::CartridgeInvalid);
    };

    {
        CartFixture bad = makeCartridge(0x02000000u, 0x03800000u, false);
        expectInvalidCart(bad.rom);
    }
    {
        CartFixture bad = makeCartridge();
        put32(bad.rom, 0x20u, 0x150u);  // ARM9 ROM offset inside header
        const std::uint16_t crc = duet::firmware::crc16(
            bad.rom.data(), 0x15Eu, 0xFFFFu);
        put16(bad.rom, 0x15Eu, crc);
        expectInvalidCart(bad.rom);
    }
    {
        CartFixture bad = makeCartridge();
        put32(bad.rom, 0x2Cu, 0x800u);  // ARM9 range exceeds cartridge
        const std::uint16_t crc = duet::firmware::crc16(
            bad.rom.data(), 0x15Eu, 0xFFFFu);
        put16(bad.rom, 0x15Eu, crc);
        expectInvalidCart(bad.rom);
    }
    {
        CartFixture bad = makeCartridge();
        put32(bad.rom, 0x28u, 0x03000000u);  // ARM9 RAM outside main RAM
        put32(bad.rom, 0x24u, 0x03000000u);
        const std::uint16_t crc = duet::firmware::crc16(
            bad.rom.data(), 0x15Eu, 0xFFFFu);
        put16(bad.rom, 0x15Eu, crc);
        expectInvalidCart(bad.rom);
    }
    {
        CartFixture bad = makeCartridge();
        put32(bad.rom, 0x38u, 0x0380FFF0u);  // ARM7 WRAM range overflows
        put32(bad.rom, 0x34u, 0x0380FFF0u);
        const std::uint16_t crc = duet::firmware::crc16(
            bad.rom.data(), 0x15Eu, 0xFFFFu);
        put16(bad.rom, 0x15Eu, crc);
        expectInvalidCart(bad.rom);
    }
    {
        CartFixture bad = makeCartridge();
        put32(bad.rom, 0x24u, 0x02000030u);  // entry outside loaded range
        const std::uint16_t crc = duet::firmware::crc16(
            bad.rom.data(), 0x15Eu, 0xFFFFu);
        put16(bad.rom, 0x15Eu, crc);
        expectInvalidCart(bad.rom);
    }
    {
        std::vector<std::uint8_t> tiny = makeCartridge().rom;
        tiny.resize(0x100u);
        expectInvalidCart(tiny);
    }

    // Successful direct boot: no BIOS required.
    Machine machine;
    DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);
    CartFixture cart = makeCartridge();
    DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(), cart.rom.size()));
    DUET_CHECK(!machine.memory().hasArm7Bios());
    DUET_CHECK(!machine.memory().hasArm9Bios());
    // Dirty state that reset should clear before setup.
    machine.arm9().setPc(0x12345678u);
    machine.runMasterCycles(2u);

    DUET_CHECK(machine.bootDirect());
    DUET_CHECK(machine.boot().succeeded());
    DUET_CHECK(machine.boot().mode() == BootMode::Direct);
    DUET_CHECK(machine.boot().stage() == BootStage::Handoff);
    DUET_CHECK(machine.boot().error() == BootError::None);
    DUET_CHECK(machine.masterCycles() == 0u);

    // CPU startup state.
    DUET_CHECK(machine.arm9().pc() == 0x02000000u);
    DUET_CHECK(machine.arm7().pc() == 0x03800000u);
    DUET_CHECK(machine.arm9().cpsr() == 0x000000D3u);
    DUET_CHECK(machine.arm7().cpsr() == 0x000000D3u);
    DUET_CHECK(machine.arm9().reg(12u) == 0x02000000u);
    DUET_CHECK(machine.arm9().reg(14u) == 0x02000000u);
    DUET_CHECK(machine.arm7().reg(12u) == 0x03800000u);
    DUET_CHECK(machine.arm7().reg(14u) == 0x03800000u);
    for (std::uint8_t r = 0u; r < 12u; ++r) {
        DUET_CHECK(machine.arm9().reg(r) == 0u);
        DUET_CHECK(machine.arm7().reg(r) == 0u);
    }
    DUET_CHECK(machine.arm9().reg(13u) == 0x03003FC0u);
    DUET_CHECK(machine.arm7().reg(13u) == 0x0380FFC0u);
    // Banked System and IRQ stack pointers.
    machine.arm9().setCpsr(0x000000DFu);
    DUET_CHECK(machine.arm9().reg(13u) == 0x03002F7Cu);
    machine.arm9().setCpsr(0x000000D2u);
    DUET_CHECK(machine.arm9().reg(13u) == 0x03003F80u);
    machine.arm9().setCpsr(0x000000D3u);
    machine.arm7().setCpsr(0x000000DFu);
    DUET_CHECK(machine.arm7().reg(13u) == 0x0380FD80u);
    machine.arm7().setCpsr(0x000000D2u);
    DUET_CHECK(machine.arm7().reg(13u) == 0x0380FF80u);
    machine.arm7().setCpsr(0x000000D3u);

    // POSTFLG both 1, BIOSPROT locked 0x1204, WRAMCNT 3, EXMEMCNT and AUXSPI.
    std::uint8_t postflg = 0u;
    DUET_CHECK(machine.bus().read8(kArm9, kPostflg, postflg));
    DUET_CHECK(postflg == 0x01u);
    DUET_CHECK(machine.bus().read8(kArm7, kPostflg, postflg));
    DUET_CHECK(postflg == 0x01u);
    std::uint32_t prot = 0u;
    DUET_CHECK(machine.bus().read32(kArm7, kBiosProt, prot));
    DUET_CHECK(prot == 0x1204u);
    DUET_CHECK(machine.memory().arm7BiosProtLocked());
    DUET_CHECK(machine.memory().wramControl() == 3u);
    std::uint16_t exmem9 = 0u;
    std::uint16_t exmem7 = 0u;
    DUET_CHECK(machine.bus().read16(kArm9, kExmemCnt, exmem9));
    DUET_CHECK(machine.bus().read16(kArm7, kExmemCnt, exmem7));
    DUET_CHECK(exmem9 == 0xE880u);
    DUET_CHECK(exmem7 == 0xE880u);
    DUET_CHECK(machine.gameCard().slotOwnsCard(
                   duet::cart::GameCardController::kArm7Slot));
    DUET_CHECK(machine.bus().read16(
                   kArm9, duet::cart::GameCardController::kAuxSpiCntAddress, exmem9));
    DUET_CHECK(machine.bus().read16(
                   kArm7, duet::cart::GameCardController::kAuxSpiCntAddress, exmem7));
    DUET_CHECK(exmem9 == 0x8000u);
    DUET_CHECK(exmem7 == 0x8000u);
    DUET_CHECK(machine.bus().read16(
                   kArm9, duet::video::DisplayController::kPowerCntAddress, exmem9));
    DUET_CHECK(machine.bus().read16(
                   kArm7, duet::video::DisplayController::kPowerCntAddress, exmem7));
    DUET_CHECK(exmem9 == duet::video::DisplayController::kDirectPowerCnt1);
    DUET_CHECK(exmem7 == duet::video::DisplayController::kDirectPowerCnt2);

    // CP15 direct-boot state via architectural reads.
    std::uint32_t cpValue = 0u;
    DUET_CHECK(machine.arm9().readArm9Cp15(1u, 0u, 0u, 0u, cpValue));
    DUET_CHECK(cpValue == 0x00052078u);
    DUET_CHECK(machine.arm9().readArm9Cp15(2u, 0u, 0u, 0u, cpValue));
    DUET_CHECK(cpValue == 0x42u);
    DUET_CHECK(machine.arm9().readArm9Cp15(2u, 0u, 0u, 1u, cpValue));
    DUET_CHECK(cpValue == 0x42u);
    DUET_CHECK(machine.arm9().readArm9Cp15(3u, 0u, 0u, 0u, cpValue));
    DUET_CHECK(cpValue == 0x02u);
    DUET_CHECK(machine.arm9().readArm9Cp15(5u, 0u, 0u, 2u, cpValue));
    DUET_CHECK(cpValue == 0x15111011u);
    DUET_CHECK(machine.arm9().readArm9Cp15(5u, 0u, 0u, 3u, cpValue));
    DUET_CHECK(cpValue == 0x05100011u);
    const std::uint32_t expectedRegions[8] = {
        0x04000033u, 0x0200002Bu, 0u, 0x08000035u,
        0x0300001Bu, 0u, 0xFFFF001Du, 0x027FF017u,
    };
    for (std::uint32_t region = 0u; region < 8u; ++region) {
        DUET_CHECK(machine.arm9().readArm9Cp15(6u, region, 0u, 0u, cpValue));
        DUET_CHECK(cpValue == expectedRegions[region]);
    }
    DUET_CHECK(machine.arm9().readArm9Cp15(9u, 1u, 0u, 0u, cpValue));
    DUET_CHECK(cpValue == 0x0300000Au);
    DUET_CHECK(machine.arm9().readArm9Cp15(9u, 1u, 0u, 1u, cpValue));
    DUET_CHECK(cpValue == 0x00000020u);

    // Direct-boot RAM header copy and parameter blocks.
    for (std::uint32_t i = 0u; i < 0x200u; ++i) {
        std::uint8_t byte = 0u;
        DUET_CHECK(machine.bus().read8(kArm9, 0x027FFE00u + i, byte));
        DUET_CHECK(byte == cart.rom[i]);
    }
    const std::uint32_t chipId = cart.view.chipId();
    DUET_CHECK(get32(cart.rom, 0x60u) == chipId);
    std::uint32_t word = 0u;
    std::uint16_t half = 0u;
    DUET_CHECK(machine.bus().read32(kArm9, 0x027FF800u, word));
    DUET_CHECK(word == chipId);
    DUET_CHECK(machine.bus().read32(kArm9, 0x027FF804u, word));
    DUET_CHECK(word == chipId);
    DUET_CHECK(machine.bus().read32(kArm9, 0x027FFC00u, word));
    DUET_CHECK(word == chipId);
    DUET_CHECK(machine.bus().read32(kArm9, 0x027FFC04u, word));
    DUET_CHECK(word == chipId);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FF808u, half));
    DUET_CHECK(half == get16(cart.rom, 0x15Eu));
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FF80Au, half));
    DUET_CHECK(half == 0xBEEFu);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FFC08u, half));
    DUET_CHECK(half == get16(cart.rom, 0x15Eu));
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FFC0Au, half));
    DUET_CHECK(half == 0xBEEFu);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FF850u, half));
    DUET_CHECK(half == 0x5835u);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FFC10u, half));
    DUET_CHECK(half == 0x5835u);
    const std::uint32_t zeroFlags[] = {
        0x027FF80Cu, 0x027FF80Eu, 0x027FF812u,
        0x027FFC0Cu, 0x027FFC0Eu, 0x027FFC12u,
    };
    for (std::uint32_t address : zeroFlags) {
        DUET_CHECK(machine.bus().read16(kArm9, address, half));
        DUET_CHECK(half == 0u);
    }
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FFC30u, half));
    DUET_CHECK(half == 0xFFFFu);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FFC40u, half));
    DUET_CHECK(half == 0x0001u);
    DUET_CHECK(machine.bus().read32(kArm9, 0x027FF864u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(machine.bus().read32(kArm9, 0x027FF868u, word));
    DUET_CHECK(word == duet::firmware::kUserSettingsArea0);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FF874u, half));
    DUET_CHECK(half == 0x5678u);
    DUET_CHECK(machine.bus().read16(kArm9, 0x027FF876u, half));
    DUET_CHECK(half == 0x1234u);
    // Newest user settings bytes (area 0 default, fill 0x10).
    for (std::uint32_t i = 0u; i < 0x70u; ++i) {
        std::uint8_t byte = 0u;
        DUET_CHECK(machine.bus().read8(kArm9, 0x027FFC80u + i, byte));
        DUET_CHECK(byte == fwBytes[duet::firmware::kUserSettingsArea0 + i]);
    }

    // Raw ARM9/ARM7 binaries copied to header RAM addresses; no decryption.
    for (std::uint32_t i = 0u; i < 0x20u; ++i) {
        std::uint8_t b9 = 0u;
        std::uint8_t b7 = 0u;
        DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u + i, b9));
        DUET_CHECK(b9 == cart.rom[0x200u + i]);
        DUET_CHECK(machine.bus().read8(kArm7, 0x03800000u + i, b7));
        DUET_CHECK(b7 == cart.rom[0x300u + i]);
    }

    // Handoff: stepping the shared timeline executes the cartridge entries.
    machine.stepMasterCycle();  // ARM9 executes twice, ARM7 once
    DUET_CHECK(machine.arm9().reg(0u) == 0x42u);
    DUET_CHECK(machine.arm7().reg(1u) == 0x55u);
    DUET_CHECK(machine.arm9().pc() == 0x02000004u);
    DUET_CHECK(machine.arm7().pc() == 0x03800004u);

    // A second boot resets state and repeats deterministically.
    machine.arm9().setReg(2u, 0xCAFEBABEu);
    DUET_CHECK(machine.bootDirect());
    DUET_CHECK(machine.boot().succeeded());
    DUET_CHECK(machine.arm9().reg(2u) == 0u);
    DUET_CHECK(machine.arm9().pc() == 0x02000000u);
    DUET_CHECK(machine.arm7().pc() == 0x03800000u);
    DUET_CHECK(machine.masterCycles() == 0u);
    machine.stepMasterCycle();
    DUET_CHECK(machine.arm9().reg(0u) == 0x42u);
    DUET_CHECK(machine.arm7().reg(1u) == 0x55u);
}

std::array<std::uint8_t, duet::cart::GameCardController::kKeyTableSize>
syntheticBootKeyTable() {
    std::array<std::uint8_t,
               duet::cart::GameCardController::kKeyTableSize> table{};
    for (std::size_t i = 0u; i < table.size(); ++i) {
        table[i] = static_cast<std::uint8_t>(
            (i * 73u + (i >> 8) * 19u + 5u) & 0xFFu);
    }
    return table;
}

// Builds a valid cartridge whose ARM9 image starts at ROM 0x4000 with the
// given 2 KiB secure area placed at 0x4000..0x47FF. The ROM is large enough
// to also cover ARM7 at 0x300 and any requested trailing bytes.
CartFixture makeSecureAreaCartridge(
    const std::array<std::uint8_t, 0x800>& secureArea,
    std::size_t romSize = 0x5000u, std::uint32_t arm9Size = 0x40u) {
    CartFixture fixture = makeCartridge();
    fixture.rom.assign(romSize, 0x5Au);
    put32(fixture.rom, 0x0Cu, 0x44434241u);  // "ABCD" game code
    put32(fixture.rom, 0x20u, 0x4000u);      // ARM9 ROM offset (secure area)
    put32(fixture.rom, 0x24u, 0x02000000u);  // ARM9 entry
    put32(fixture.rom, 0x28u, 0x02000000u);  // ARM9 RAM
    put32(fixture.rom, 0x2Cu, arm9Size);     // ARM9 size
    put32(fixture.rom, 0x30u, 0x300u);       // ARM7 ROM offset
    put32(fixture.rom, 0x34u, 0x03800000u);  // ARM7 entry
    put32(fixture.rom, 0x38u, 0x03800000u);  // ARM7 RAM
    put32(fixture.rom, 0x3Cu, 0x20u);        // ARM7 size
    fixture.rom[0x60] = 0x34u;
    fixture.rom[0x61] = 0x12u;
    fixture.rom[0x62] = 0xCDu;
    fixture.rom[0x63] = 0xABu;
    std::memcpy(fixture.rom.data() + 0x4000u, secureArea.data(),
                secureArea.size());
    // ARM7: MOV r1,#0x55 ; B .
    put32(fixture.rom, 0x300u, 0xE3A01055u);
    put32(fixture.rom, 0x304u, 0xEAFFFFFEu);
    const std::uint16_t crc = duet::firmware::crc16(
        fixture.rom.data(), 0x15Eu, 0xFFFFu);
    put16(fixture.rom, 0x15Eu, crc);
    fixture.view.setImage(fixture.rom.data(), fixture.rom.size());
    return fixture;
}

void testDirectBootSecureAreaDecryption() {
    std::vector<std::uint8_t> fwBytes = makeFirmware();
    const auto table = syntheticBootKeyTable();
    const auto plain = duet::test::key1::makePlainSecureArea();
    const auto encrypted = duet::test::key1::encryptSecureArea(
        plain, 0x44434241u, table);
    const std::array<std::uint8_t, 8> destroyed = {
        0xFFu, 0xDEu, 0xFFu, 0xE7u, 0xFFu, 0xDEu, 0xFFu, 0xE7u};

    // Encrypted secure area with a loaded key table: direct boot decrypts the
    // first 2 KiB, replaces the verified ID, and copies the payload.
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(machine.gameCard().loadKeyTable(table.data(), table.size()));
        CartFixture cart = makeSecureAreaCartridge(encrypted);
        DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(),
                                               cart.rom.size()));
        DUET_CHECK(machine.bootDirect());
        DUET_CHECK(machine.boot().succeeded());
        DUET_CHECK(machine.arm9().pc() == 0x02000000u);
        for (std::uint32_t i = 0u; i < 0x40u; ++i) {
            std::uint8_t byte = 0u;
            DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u + i, byte));
            if (i < 8u) {
                DUET_CHECK(byte == destroyed[i]);
            } else {
                DUET_CHECK(byte == plain[i]);
            }
        }
        // The cartridge image itself is read-only and stays encrypted.
        for (std::uint32_t i = 0u; i < 0x40u; ++i) {
            DUET_CHECK(cart.rom[0x4000u + i] == encrypted[i]);
        }
        // ARM7 still receives its raw image.
        for (std::uint32_t i = 0u; i < 0x20u; ++i) {
            std::uint8_t byte = 0u;
            DUET_CHECK(machine.bus().read8(kArm7, 0x03800000u + i, byte));
            DUET_CHECK(byte == cart.rom[0x300u + i]);
        }
    }

    // Without a key table the same ROM copies the encrypted bytes unchanged.
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(!machine.gameCard().hasKeyTable());
        CartFixture cart = makeSecureAreaCartridge(encrypted);
        DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(),
                                               cart.rom.size()));
        DUET_CHECK(machine.bootDirect());
        for (std::uint32_t i = 0u; i < 0x40u; ++i) {
            std::uint8_t byte = 0u;
            DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u + i, byte));
            DUET_CHECK(byte == encrypted[i]);
        }
    }

    // Plain (already decrypted/homebrew) secure area is copied unchanged.
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(machine.gameCard().loadKeyTable(table.data(), table.size()));
        CartFixture cart = makeSecureAreaCartridge(plain);
        DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(),
                                               cart.rom.size()));
        DUET_CHECK(machine.bootDirect());
        for (std::uint32_t i = 0u; i < 0x40u; ++i) {
            std::uint8_t byte = 0u;
            DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u + i, byte));
            DUET_CHECK(byte == plain[i]);
        }
    }

    // An all-zero secure area (homebrew/devkit style) is accepted unchanged
    // without needing a key table.
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(!machine.gameCard().hasKeyTable());
        auto zero = duet::test::key1::makePlainSecureArea();
        zero.fill(0u);
        CartFixture cart = makeSecureAreaCartridge(zero);
        DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(),
                                               cart.rom.size()));
        DUET_CHECK(machine.bootDirect());
        for (std::uint32_t i = 0u; i < 0x40u; ++i) {
            std::uint8_t byte = 0xFFu;
            DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u + i, byte));
            DUET_CHECK(byte == 0u);
        }
    }

    // Only the first 2 KiB (0x4000..0x47FF) is decrypted; bytes after 0x4800
    // in a larger ARM9 payload are copied raw from the ROM.
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(machine.gameCard().loadKeyTable(table.data(), table.size()));
        CartFixture cart = makeSecureAreaCartridge(encrypted, 0x5400u, 0x1000u);
        for (std::uint32_t i = 0u; i < 0x800u; ++i) {
            cart.rom[0x4800u + i] = static_cast<std::uint8_t>(
                (i * 53u + 17u) & 0xFFu);
        }
        const std::uint16_t crc = duet::firmware::crc16(
            cart.rom.data(), 0x15Eu, 0xFFFFu);
        put16(cart.rom, 0x15Eu, crc);
        DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(),
                                               cart.rom.size()));
        DUET_CHECK(machine.bootDirect());
        std::uint8_t byte = 0u;
        DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u, byte));
        DUET_CHECK(byte == 0xFFu);
        DUET_CHECK(machine.bus().read8(kArm9, 0x02000008u, byte));
        DUET_CHECK(byte == plain[8]);
        for (std::uint32_t i = 0u; i < 0x800u; ++i) {
            DUET_CHECK(machine.bus().read8(kArm9, 0x02000800u + i, byte));
            DUET_CHECK(byte == cart.rom[0x4800u + i]);
        }
    }

    // A key table for a different game code fails the ID check and leaves
    // the copied bytes encrypted (no partial write or game-code guesswork).
    {
        Machine machine;
        DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(machine.gameCard().loadKeyTable(table.data(), table.size()));
        CartFixture cart = makeSecureAreaCartridge(encrypted);
        cart.rom[0x0C] = 'W';
        cart.rom[0x0D] = 'X';
        cart.rom[0x0E] = 'Y';
        cart.rom[0x0F] = 'Z';
        const std::uint16_t crc = duet::firmware::crc16(
            cart.rom.data(), 0x15Eu, 0xFFFFu);
        put16(cart.rom, 0x15Eu, crc);
        DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(),
                                               cart.rom.size()));
        DUET_CHECK(machine.bootDirect());
        for (std::uint32_t i = 0u; i < 0x40u; ++i) {
            std::uint8_t byte = 0u;
            DUET_CHECK(machine.bus().read8(kArm9, 0x02000000u + i, byte));
            DUET_CHECK(byte == encrypted[i]);
        }
    }
}

void testDirectBootWithUserSettingsArea1AndArm7MainRam() {
    std::vector<std::uint8_t> fwBytes = makeFirmware();
    writeUserSettings(fwBytes, duet::firmware::kUserSettingsArea0, 0x10u, 0x30u);
    writeUserSettings(fwBytes, duet::firmware::kUserSettingsArea1, 0x11u, 0x70u);
    Machine machine;
    DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);
    CartFixture cart = makeCartridge();
    // ARM7 binary in main RAM (allowed by the direct-boot range rules).
    put32(cart.rom, 0x38u, 0x02001000u);
    put32(cart.rom, 0x34u, 0x02001000u);
    put32(cart.rom, 0x304u, 0xE3A07077u);  // MOV r7,#0x77
    const std::uint16_t crc = duet::firmware::crc16(
        cart.rom.data(), 0x15Eu, 0xFFFFu);
    put16(cart.rom, 0x15Eu, crc);
    DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(), cart.rom.size()));
    DUET_CHECK(machine.bootDirect());
    DUET_CHECK(machine.arm7().pc() == 0x02001000u);
    std::uint8_t byte = 0u;
    DUET_CHECK(machine.bus().read8(kArm9, 0x027FFC80u + 2u, byte));
    DUET_CHECK(byte == static_cast<std::uint8_t>(0x70u + 2u));
    machine.stepMasterCycle();  // MOV r1,#0x55
    machine.stepMasterCycle();  // MOV r7,#0x77
    DUET_CHECK(machine.arm7().reg(7u) == 0x77u);
}

void testDirectBootStartsWithKey2CardMode() {
    std::vector<std::uint8_t> fwBytes = makeFirmware();
    Machine machine;
    DUET_CHECK(machine.firmware().load(fwBytes.data(), fwBytes.size()) ==
               duet::firmware::FirmwareError::None);
    CartFixture cart = makeCartridge();
    DUET_CHECK(machine.gameCard().mountRom(cart.rom.data(), cart.rom.size()));
    DUET_CHECK(machine.bootDirect());

    // Direct boot sets ARM7 as the card owner. BIOS normally leaves the card
    // in KEY2 main-data mode; without that state the first B8 game command
    // would be treated as an unknown unencrypted opcode and return HIGH-Z.
    using duet::cart::GameCardController;
    DUET_CHECK(machine.gameCard().slotOwnsCard(GameCardController::kArm7Slot));
    static const std::uint8_t kKey2ChipId[8] = {0xB8u, 0u, 0u, 0u,
                                                0u, 0u, 0u, 0u};
    for (std::uint32_t i = 0u; i < 8u; ++i) {
        DUET_CHECK(machine.bus().write8(
            kArm7, GameCardController::kCommandAddress + i, kKey2ChipId[i]));
    }
    // 4-byte read with start and reset-release set, plaintext command (bit22)
    // and plaintext data (bit13), matching the retail 3rd chip-ID request.
    DUET_CHECK(machine.bus().write32(kArm7, GameCardController::kRomCtrlAddress,
                                     0xA7416000u));
    machine.runMasterCycles(100u);
    std::uint32_t word = 0u;
    DUET_CHECK(machine.bus().read32(kArm7, GameCardController::kDataAddress,
                                    word));
    DUET_CHECK(word == cart.view.chipId());
}

}  // namespace

int main() {
    testFirmwareValidationAndUserSettings();
    testGeneratedDefaultFirmware();
    testBuiltinBiosImagesAndFreeBiosServices();
    testBuiltinAssetsDirectBootWithGeneratedFirmware();
    testFirmwareSpiFlashProtocol();
    testSpiHostTimingIrqAndDevices();
    testSpiThroughMachineBusAndInterrupts();
    testPostflgThroughSystemBus();
    testPostflgHalfwordWordAccess();
    testBiosProtRegisterAndRestrictions();
    testExecutionPcDrivesBiosProtAndPostflg();
    testFirmwareBootDiagnosticsAndStartup();
    testDirectBootValidationMemoryAndHandoff();
    testDirectBootSecureAreaDecryption();
    testDirectBootStartsWithKey2CardMode();
    testDirectBootWithUserSettingsArea1AndArm7MainRam();

    std::printf("duet_boot_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
