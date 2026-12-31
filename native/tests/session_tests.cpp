#include "duet/system/session.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "duet/cart/cartridge.h"
#include "duet/firmware/firmware.h"
#include "duet/system/machine.h"
#include "duet/video/renderer.h"
#include "test_support.h"

#ifdef _WIN32
extern "C" void Sleep(unsigned long milliseconds);
#else
#include <unistd.h>
#endif

namespace {

using namespace duet::system;

void sleepMs(unsigned milliseconds) {
#ifdef _WIN32
    Sleep(milliseconds);
#else
    (void)usleep(milliseconds * 1000u);
#endif
}

template <typename Predicate>
bool waitFor(Predicate predicate, unsigned timeoutMilliseconds) {
    for (unsigned elapsed = 0u; elapsed <= timeoutMilliseconds; elapsed += 2u) {
        if (predicate()) {
            return true;
        }
        sleepMs(2u);
    }
    return predicate();
}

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

void writeUserSettings(std::vector<std::uint8_t>& fw, std::size_t area,
                       std::uint16_t counter, std::uint8_t fill) {
    fw[area] = 5u;
    fw[area + 1u] = 0u;
    for (std::size_t i = 2u; i < 0x70u; ++i) {
        fw[area + i] = static_cast<std::uint8_t>(fill + i);
    }
    put16(fw, area + 0x70u, static_cast<std::uint16_t>(counter & 0x7Fu));
    const std::uint16_t crc =
        duet::firmware::crc16(fw.data() + area, 0x70u, 0xFFFFu);
    put16(fw, area + 0x72u, crc);
}

std::vector<std::uint8_t> makeFirmware() {
    using namespace duet::firmware;
    std::vector<std::uint8_t> fw(kImageSize, 0xFFu);
    fw[0x08] = 'M';
    fw[0x09] = 'A';
    fw[0x0A] = 'C';
    fw[0x0B] = 0u;
    put16(fw, 0x00u, 0x0080u);
    put16(fw, 0x02u, 0x0090u);
    put16(fw, 0x04u, 0x1234u);
    put16(fw, 0x0Cu, 0x0100u);
    put16(fw, 0x10u, 0x0200u);
    put16(fw, 0x14u, 0x2000u);
    put16(fw, 0x16u, 0x00A0u);
    fw[0x1Du] = 0xFFu;
    put16(fw, 0x20u, 0x7FC0u);
    put16(fw, 0x26u, 0x5678u);
    put16(fw, 0x2Au, 0u);
    put16(fw, 0x2Cu, 8u);
    for (std::size_t i = 0u; i < 8u; ++i) {
        fw[0x2Eu + i] = static_cast<std::uint8_t>(0xA0u + i);
    }
    put16(fw, 0x2Au, crc16(fw.data() + 0x2Cu, 8u, 0x0000u));
    writeUserSettings(fw, kUserSettingsArea0, 3u, 0x10u);
    return fw;
}

std::vector<std::uint8_t> makeCartridgeBytes(bool validCrc = true,
                                             std::uint32_t arm9Size = 0x20u) {
    std::vector<std::uint8_t> rom(0x800u, 0x00u);
    put32(rom, 0x20u, 0x200u);
    put32(rom, 0x24u, 0x02000000u);
    put32(rom, 0x28u, 0x02000000u);
    put32(rom, 0x2Cu, arm9Size);
    put32(rom, 0x30u, 0x300u);
    put32(rom, 0x34u, 0x03800000u);
    put32(rom, 0x38u, 0x03800000u);
    put32(rom, 0x3Cu, 0x20u);
    rom[0x60] = 0x34u;
    rom[0x61] = 0x12u;
    rom[0x62] = 0xCDu;
    rom[0x63] = 0xABu;
    put16(rom, 0x6Cu, 0xBEEFu);
    put32(rom, 0x200u, 0xE3A00042u);
    put32(rom, 0x204u, 0xEAFFFFFEu);
    put32(rom, 0x300u, 0xE3A01055u);
    put32(rom, 0x304u, 0xEAFFFFFEu);
    const std::uint16_t crc =
        duet::firmware::crc16(rom.data(), 0x15Eu, 0xFFFFu);
    put16(rom, 0x15Eu,
          validCrc ? crc : static_cast<std::uint16_t>(crc ^ 0xFFFFu));
    return rom;
}

std::vector<std::uint8_t> makeDisplayCartridgeBytes() {
    std::vector<std::uint8_t> rom = makeCartridgeBytes(true, 0x30u);
    // ARM9 program: switch Engine A to display mode 1 and set backdrop
    // palette entry 0 to red. With no BG enabled every pixel is rendered as
    // the backdrop, which gives the frame check a known pixel value without
    // depending on VRAM bank configuration.
    static const std::uint32_t code[] = {
        0xE59F0018u,  // ldr r0, [pc, #0x18] -> 0x04000000
        0xE59F1018u,  // ldr r1, [pc, #0x18] -> 0x00010000
        0xE59F2018u,  // ldr r2, [pc, #0x18] -> 0x05000000
        0xE59F3018u,  // ldr r3, [pc, #0x18] -> 0x0000001F
        0xE5801000u,  // str r1, [r0] (DISPCNT engine A: display mode 1)
        0xE5823000u,  // str r3, [r2] (palette entry 0 -> red)
        0xEAFFFFFEu,  // b .
        0x00000000u,  // padding so the literal pool starts at offset 32
        0x04000000u,
        0x00010000u,
        0x05000000u,
        0x0000001Fu,
    };
    for (std::size_t i = 0u; i < sizeof(code) / sizeof(code[0]); ++i) {
        put32(rom, 0x200u + i * 4u, code[i]);
    }
    const std::uint16_t crc =
        duet::firmware::crc16(rom.data(), 0x15Eu, 0xFFFFu);
    put16(rom, 0x15Eu, crc);
    return rom;
}

std::vector<std::uint8_t> makeExtKeyInCartridgeBytes() {
    std::vector<std::uint8_t> rom = makeCartridgeBytes(true, 0x40u);
    // ARM9: enable Engine A in display mode 1 and repeatedly copy the word
    // shared main RAM at 0x02001000 into palette entry 0 (backdrop).
    static const std::uint32_t arm9[] = {
        0xE59F0018u,  // ldr r0, [pc, #0x18] -> 0x04000000
        0xE59F1018u,  // ldr r1, [pc, #0x18] -> 0x00010000
        0xE5801000u,  // str r1, [r0] (DISPCNT engine A)
        0xE59F4014u,  // ldr r4, [pc, #0x14] -> 0x02001000
        0xE59F2014u,  // ldr r2, [pc, #0x14] -> 0x05000000
        0xE1D430B0u,  // ldrh r3, [r4]
        0xE1C230B0u,  // strh r3, [r2]
        0xEAFFFFFCu,  // b back to ldrh
        0x04000000u,
        0x00010000u,
        0x02001000u,
        0x05000000u,
    };
    // ARM7: repeatedly read EXTKEYIN and publish it to shared main RAM.
    static const std::uint32_t arm7[] = {
        0xE59F400Cu,  // ldr r4, [pc, #0x0C] -> 0x04000136
        0xE59F500Cu,  // ldr r5, [pc, #0x0C] -> 0x02001000
        0xE1D430B0u,  // ldrh r3, [r4]
        0xE1C530B0u,  // strh r3, [r5]
        0xEAFFFFFCu,  // b back to ldrh
        0x04000136u,
        0x02001000u,
    };
    for (std::size_t i = 0u; i < sizeof(arm9) / sizeof(arm9[0]); ++i) {
        put32(rom, 0x200u + i * 4u, arm9[i]);
    }
    for (std::size_t i = 0u; i < sizeof(arm7) / sizeof(arm7[0]); ++i) {
        put32(rom, 0x300u + i * 4u, arm7[i]);
    }
    const std::uint16_t crc =
        duet::firmware::crc16(rom.data(), 0x15Eu, 0xFFFFu);
    put16(rom, 0x15Eu, crc);
    return rom;
}

void testAssetValidationAndRejection() {
    EmulatorSession session;
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(!session.hasRom());
    DUET_CHECK(!session.hasFirmware());
    DUET_CHECK(!session.hasArm7Bios());
    DUET_CHECK(!session.hasArm9Bios());
    DUET_CHECK(session.frameSequence() == 0u);
    DUET_CHECK(session.keyInput() == 0x03FFu);
    DUET_CHECK(!session.touchActive());
    DUET_CHECK(session.pause() == SessionError::NotRunning);
    DUET_CHECK(session.resume() == SessionError::NotRunning);
    DUET_CHECK(session.stop() == SessionError::None);

    std::uint32_t pixels[4] = {0u, 0u, 0u, 0u};
    DUET_CHECK(!session.copyFrame(0u, pixels, 256u, true));
    DUET_CHECK(session.drainAudio(nullptr, 10u) == 0u);
    DUET_CHECK(session.droppedAudioFrames() == 0u);

    const std::vector<std::uint8_t> rom = makeCartridgeBytes();
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> bios7(0x4000u, 0u);
    const std::vector<std::uint8_t> bios9(0x1000u, 0u);
    std::uint8_t oneByte = 0u;

    DUET_CHECK(session.loadRom(nullptr, rom.size()) == SessionError::NullData);
    DUET_CHECK(session.loadRom(rom.data(), 0u) == SessionError::EmptyData);
    DUET_CHECK(session.loadRom(&oneByte, 0x20000001u) == SessionError::TooLarge);
    DUET_CHECK(session.loadRom(rom.data(), 0x100u) == SessionError::RomTooSmall);
    DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
    DUET_CHECK(session.hasRom());

    const std::vector<std::uint8_t> badCrc = makeCartridgeBytes(false);
    DUET_CHECK(session.loadRom(badCrc.data(), badCrc.size()) ==
               SessionError::RomHeaderCrc);
    DUET_CHECK(session.hasRom());

    std::vector<std::uint8_t> badLayout = makeCartridgeBytes();
    put32(badLayout, 0x2Cu, 0x2000u);
    put16(badLayout, 0x15Eu,
          duet::firmware::crc16(badLayout.data(), 0x15Eu, 0xFFFFu));
    DUET_CHECK(session.loadRom(badLayout.data(), badLayout.size()) ==
               SessionError::RomLayout);
    DUET_CHECK(session.hasRom());

    DUET_CHECK(session.loadFirmware(nullptr, firmware.size()) ==
               SessionError::NullData);
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size() - 1u) ==
               SessionError::FirmwareWrongSize);
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasFirmware());

    std::vector<std::uint8_t> badFirmware = firmware;
    badFirmware[0x08] = 'Z';
    DUET_CHECK(session.loadFirmware(badFirmware.data(), badFirmware.size()) ==
               SessionError::FirmwareInvalid);
    DUET_CHECK(session.hasFirmware());
    DUET_CHECK(session.lastFirmwareError() ==
               duet::firmware::FirmwareError::InvalidIdentifier);

    DUET_CHECK(session.loadArm7Bios(nullptr, bios7.size()) ==
               SessionError::NullData);
    DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size() - 1u) ==
               SessionError::Bios7WrongSize);
    DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasArm7Bios());
    DUET_CHECK(!session.hasArm9Bios());

    DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size() - 1u) ==
               SessionError::Bios9WrongSize);
    DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasArm9Bios());
}

void testBootValidationFailuresAreClean() {
    EmulatorSession session;
    DUET_CHECK(session.checkBoot(BootMode::Direct) ==
               SessionError::MissingFirmware);
    DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
               SessionError::MissingFirmware);
    DUET_CHECK(session.checkBoot(static_cast<BootMode>(99)) ==
               SessionError::InvalidBootMode);
    DUET_CHECK(session.start(BootMode::Direct) ==
               SessionError::MissingFirmware);
    DUET_CHECK(session.start(static_cast<BootMode>(99)) ==
               SessionError::InvalidBootMode);
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(session.bootMode() == BootMode::None);
    DUET_CHECK(session.bootStage() == BootStage::Idle);
    DUET_CHECK(session.bootError() == BootError::None);

    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> rom = makeCartridgeBytes();
    const std::vector<std::uint8_t> bios7(0x4000u, 0u);
    const std::vector<std::uint8_t> bios9(0x1000u, 0u);
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);

    DUET_CHECK(session.checkBoot(BootMode::Direct) == SessionError::MissingRom);
    DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
               SessionError::MissingBios);
    DUET_CHECK(session.start(BootMode::Direct) == SessionError::MissingRom);
    DUET_CHECK(session.start(BootMode::Firmware) ==
               SessionError::MissingBios);
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(session.bootMode() == BootMode::None);
    DUET_CHECK(session.bootStage() == BootStage::Idle);
    DUET_CHECK(session.bootError() == BootError::None);

    DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
               SessionError::None);
    DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
               SessionError::MissingBios);
    DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
               SessionError::None);
    DUET_CHECK(session.checkBoot(BootMode::Firmware) == SessionError::None);

    // Firmware boot does not need a cartridge.
    DUET_CHECK(session.start(BootMode::Firmware) == SessionError::None);
    DUET_CHECK(session.isRunning());
    DUET_CHECK(session.bootMode() == BootMode::Firmware);
    DUET_CHECK(session.bootStage() == BootStage::Handoff);
    DUET_CHECK(session.bootError() == BootError::None);
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(session.bootMode() == BootMode::None);
    DUET_CHECK(session.bootStage() == BootStage::Idle);

    // Loading a ROM while running is rejected without disturbing the session.
    DUET_CHECK(session.start(BootMode::Firmware) == SessionError::None);
    DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::Busy);
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::Busy);
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(!session.hasRom());
}

void testFirmwareBootFramesPauseResumeAndStop() {
    EmulatorSession session;
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> bios7(0x4000u, 0u);
    const std::vector<std::uint8_t> bios9(0x1000u, 0u);
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
               SessionError::None);
    DUET_CHECK(session.start(BootMode::Firmware) == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Running);

    DUET_CHECK(waitFor([&] { return session.frameSequence() >= 3u; }, 2000u));
    const std::uint64_t firstSequence = session.frameSequence();

    static std::uint32_t buffer[300u * 192u];
    for (std::size_t i = 0u; i < 300u * 192u; ++i) {
        buffer[i] = 0xDEADBEEFu;
    }
    DUET_CHECK(session.copyFrame(0u, buffer, 300u, true));
    DUET_CHECK(buffer[0] != 0xDEADBEEFu);
    DUET_CHECK(buffer[255] != 0xDEADBEEFu);
    DUET_CHECK(buffer[256] == 0xDEADBEEFu);
    DUET_CHECK(buffer[300] != 0xDEADBEEFu);
    DUET_CHECK(buffer[300u * 191u + 255u] != 0xDEADBEEFu);
    DUET_CHECK(buffer[300u * 192u - 1u] == 0xDEADBEEFu);

    for (std::size_t i = 0u; i < 256u; ++i) {
        buffer[i] = 0xDEADBEEFu;
    }
    DUET_CHECK(session.copyFrame(1u, buffer, 256u, false));
    DUET_CHECK(buffer[0] != 0xDEADBEEFu);
    DUET_CHECK(buffer[255] != 0xDEADBEEFu);
    DUET_CHECK(!session.copyFrame(2u, buffer, 256u, false));
    DUET_CHECK(!session.copyFrame(0u, nullptr, 256u, false));
    DUET_CHECK(!session.copyFrame(0u, buffer, 255u, false));

    DUET_CHECK(session.pause() == SessionError::None);
    DUET_CHECK(session.pause() == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Paused);
    DUET_CHECK(!session.isRunning());
    DUET_CHECK(session.keyInput() == 0x03FFu);
    DUET_CHECK(!session.touchActive());
    const std::uint64_t pausedSequence = session.frameSequence();
    sleepMs(70u);
    DUET_CHECK(session.frameSequence() == pausedSequence);

    DUET_CHECK(session.resume() == SessionError::None);
    DUET_CHECK(session.resume() == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Running);
    DUET_CHECK(waitFor([&] {
        return session.frameSequence() > firstSequence + 1u;
    }, 2000u));
    const std::uint64_t resumedSequence = session.frameSequence();
    DUET_CHECK(resumedSequence > pausedSequence);

    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(!session.isRunning());
    DUET_CHECK(session.frameSequence() == 0u);
    DUET_CHECK(!session.copyFrame(0u, buffer, 256u, false));
}

void testDirectBootEnginesInputAndRepeatedCycles() {
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> rom = makeDisplayCartridgeBytes();
    const std::vector<std::uint8_t> bios7(0x4000u, 0u);
    const std::vector<std::uint8_t> bios9(0x1000u, 0u);

    EmulatorSession session;
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
    DUET_CHECK(session.checkBoot(BootMode::Direct) == SessionError::None);

    for (unsigned cycle = 0u; cycle < 4u; ++cycle) {
        DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);
        DUET_CHECK(session.state() == EmulatorSession::State::Running);
        DUET_CHECK(session.bootMode() == BootMode::Direct);
        DUET_CHECK(session.bootStage() == BootStage::Handoff);
        DUET_CHECK(session.bootError() == BootError::None);
        DUET_CHECK(waitFor([&] { return session.frameSequence() >= 2u; }, 2000u));

        if (cycle == 0u) {
            static std::uint32_t frameA[256u * 192u];
            static std::uint32_t frameB[256u * 192u];
            DUET_CHECK(session.copyFrame(0u, frameA, 256u, true));
            DUET_CHECK(session.copyFrame(1u, frameB, 256u, true));
            // Engine A palette entry 1 is red; Android RGBA byte order puts
            // red in the low byte after the red/blue swap.
            DUET_CHECK(frameA[0] == 0xFF0000FFu);
            DUET_CHECK(frameA[256u + 7u] == 0xFF0000FFu);
        }

        const std::uint16_t mask =
            static_cast<std::uint16_t>((1u << 0u) | (1u << 9u));
        session.setButtons(mask);
        DUET_CHECK(waitFor([&] {
            return session.keyInput() ==
                   static_cast<std::uint16_t>(~mask & 0x03FFu);
        }, 1000u));
        session.setButtons(0xFFFFu);
        DUET_CHECK(waitFor([&] { return session.keyInput() == 0x0000u; },
                           1000u));
        session.setButtons(0u);
        DUET_CHECK(waitFor([&] { return session.keyInput() == 0x03FFu; },
                           1000u));

        session.setTouch(true, 300u, 500u);
        DUET_CHECK(waitFor([&] {
            return session.touchActive() && session.touchX() == 255u &&
                   session.touchY() == 191u;
        }, 1000u));
        session.setTouch(false, 0u, 0u);
        DUET_CHECK(waitFor([&] { return !session.touchActive(); }, 1000u));

        // Extra EXTKEYIN inputs are masked, applied by the worker, and
        // reported back as the applied mask.
        DUET_CHECK(session.extraInputs() == 0u);
        session.setExtraInputs(0xFFu);
        DUET_CHECK(waitFor([&] {
            return session.extraInputs() == EmulatorSession::kExtraInputMask;
        }, 1000u));
        session.setExtraInputs(EmulatorSession::kExtraInputX |
                               EmulatorSession::kExtraInputHingeClosed);
        DUET_CHECK(waitFor([&] {
            return session.extraInputs() ==
                   (EmulatorSession::kExtraInputX |
                    EmulatorSession::kExtraInputHingeClosed);
        }, 1000u));
        session.setExtraInputs(0u);
        DUET_CHECK(waitFor([&] { return session.extraInputs() == 0u; },
                           1000u));

        // Hold input and confirm pause and stop release it.
        session.setButtons(mask);
        session.setTouch(true, 10u, 20u);
        session.setExtraInputs(EmulatorSession::kExtraInputMask);
        DUET_CHECK(waitFor([&] {
            return session.keyInput() ==
                       static_cast<std::uint16_t>(~mask & 0x03FFu) &&
                   session.touchActive() &&
                   session.extraInputs() == EmulatorSession::kExtraInputMask;
        }, 1000u));
        DUET_CHECK(session.pause() == SessionError::None);
        DUET_CHECK(session.keyInput() == 0x03FFu);
        DUET_CHECK(!session.touchActive());
        DUET_CHECK(session.extraInputs() == 0u);
        DUET_CHECK(session.resume() == SessionError::None);
        // Released inputs stay released after resume.
        sleepMs(10u);
        DUET_CHECK(session.keyInput() == 0x03FFu);
        DUET_CHECK(!session.touchActive());
        DUET_CHECK(session.extraInputs() == 0u);

        session.setButtons(mask);
        DUET_CHECK(waitFor([&] {
            return session.keyInput() ==
                   static_cast<std::uint16_t>(~mask & 0x03FFu);
        }, 1000u));
        DUET_CHECK(session.stop() == SessionError::None);
        DUET_CHECK(session.state() == EmulatorSession::State::Idle);
        DUET_CHECK(session.keyInput() == 0x03FFu);
        DUET_CHECK(!session.touchActive());
        DUET_CHECK(session.bootMode() == BootMode::None);
        DUET_CHECK(session.frameSequence() == 0u);
    }

    // Released touch retains last applied coordinates but reports inactive;
    // after a full stop the session can still load a different ROM.
    std::vector<std::uint8_t> other = makeCartridgeBytes();
    DUET_CHECK(session.loadRom(other.data(), other.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasRom());
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
}

void testAudioStreamingAndOverflow() {
    EmulatorSession session;
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> bios7(0x4000u, 0u);
    const std::vector<std::uint8_t> bios9(0x1000u, 0u);
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
               SessionError::None);
    DUET_CHECK(session.start(BootMode::Firmware) == SessionError::None);

    static std::int16_t samples[8192u * 2u];
    DUET_CHECK(waitFor([&] {
        return session.drainAudio(samples, 4096u) > 0u;
    }, 2000u));
    DUET_CHECK(session.drainAudio(samples, 0u) == 0u);
    DUET_CHECK(session.drainAudio(nullptr, 100u) == 0u);
    const std::uint32_t bounded = session.drainAudio(samples, 7u);
    DUET_CHECK(bounded <= 7u);

    DUET_CHECK(session.pause() == SessionError::None);
    session.clearAudio();
    DUET_CHECK(session.droppedAudioFrames() == 0u);
    DUET_CHECK(session.drainAudio(samples, 4096u) == 0u);
    DUET_CHECK(session.resume() == SessionError::None);

    // The resumed worker produces audio again.
    DUET_CHECK(waitFor([&] {
        return session.drainAudio(samples, 4096u) > 0u;
    }, 2000u));

    // Check ring capacity/overflow deterministically by acting as the single
    // producer while the worker is parked. A slow CI host may not fill the
    // whole ring in real time within a short wall-clock timeout.
    DUET_CHECK(session.pause() == SessionError::None);
    session.clearAudio();
    DUET_CHECK(session.droppedAudioFrames() == 0u);
    duet::audio::StereoFrame frame;
    frame.left = 1234;
    frame.right = -1234;
    for (std::uint32_t i = 0u; i < EmulatorSession::kAudioRingFrames; ++i) {
        session.onAudioFrame(frame);
    }
    DUET_CHECK(session.droppedAudioFrames() == 0u);
    session.onAudioFrame(frame);
    DUET_CHECK(session.droppedAudioFrames() == 1u);
    const std::uint32_t drained = session.drainAudio(samples, 8192u);
    DUET_CHECK(drained == 8192u);
    DUET_CHECK(session.drainAudio(samples, 8192u) ==
               EmulatorSession::kAudioRingFrames - 8192u);
    DUET_CHECK(session.drainAudio(samples, 8192u) == 0u);
    DUET_CHECK(session.stop() == SessionError::None);
    session.clearAudio();
    DUET_CHECK(session.droppedAudioFrames() == 0u);
    DUET_CHECK(session.drainAudio(samples, 8192u) == 0u);

    // All input paths remain safe on an idle/stopped session.
    session.setButtons(0x0001u);
    session.setTouch(true, 1u, 2u);
    session.releaseInputs();
    session.clearAudio();
    DUET_CHECK(session.keyInput() == 0x03FFu);
    DUET_CHECK(!session.touchActive());
}

void testConcurrentInputDuringPauseResume() {
    EmulatorSession session;
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> rom = makeCartridgeBytes();
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
    DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);

    for (unsigned round = 0u; round < 20u; ++round) {
        session.setButtons(static_cast<std::uint16_t>(round & 0x03FFu));
        session.setTouch((round & 1u) != 0u,
                         static_cast<std::uint16_t>(round * 13u),
                         static_cast<std::uint16_t>(round * 7u));
        if ((round % 5u) == 0u) {
            DUET_CHECK(session.pause() == SessionError::None);
            session.releaseInputs();
            DUET_CHECK(session.resume() == SessionError::None);
        }
        if ((round % 3u) == 1u) {
            sleepMs(2u);
        }
    }

    // A pause issued immediately after resume, before the worker has woken,
    // must still be acknowledged instead of being lost.
    DUET_CHECK(session.pause() == SessionError::None);
    for (unsigned round = 0u; round < 50u; ++round) {
        DUET_CHECK(session.resume() == SessionError::None);
        DUET_CHECK(session.pause() == SessionError::None);
        DUET_CHECK(session.state() == EmulatorSession::State::Paused);
    }
    DUET_CHECK(session.resume() == SessionError::None);

    DUET_CHECK(waitFor([&] { return session.frameSequence() >= 1u; }, 2000u));
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(session.keyInput() == 0x03FFu);
    DUET_CHECK(!session.touchActive());

    // Start/stop quickly several times from scratch; stop must always join.
    for (unsigned i = 0u; i < 6u; ++i) {
        DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);
        DUET_CHECK(session.stop() == SessionError::None);
        DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    }
}

void testTouchPressureAndKeyTable() {
    EmulatorSession session;
    constexpr std::size_t kKeyTableSize = 0x1048u;
    std::vector<std::uint8_t> keyTable(kKeyTableSize);
    std::vector<std::uint8_t> otherTable(kKeyTableSize);
    for (std::size_t i = 0u; i < kKeyTableSize; ++i) {
        keyTable[i] = static_cast<std::uint8_t>((i * 29u + 7u) & 0xFFu);
        otherTable[i] = static_cast<std::uint8_t>((i * 53u + 11u) & 0xFFu);
    }
    DUET_CHECK(session.touchPressure() == 128u);
    DUET_CHECK(!session.hasKeyTable());

    // Key-table validation while idle; rejected loads leave state unchanged.
    DUET_CHECK(session.loadKeyTable(nullptr, kKeyTableSize) ==
               SessionError::NullData);
    DUET_CHECK(session.loadKeyTable(keyTable.data(), kKeyTableSize - 1u) ==
               SessionError::KeyTableWrongSize);
    DUET_CHECK(session.loadKeyTable(keyTable.data(), 0u) ==
               SessionError::KeyTableWrongSize);
    DUET_CHECK(!session.hasKeyTable());
    DUET_CHECK(session.loadKeyTable(keyTable.data(), keyTable.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasKeyTable());
    session.clearKeyTable();
    DUET_CHECK(!session.hasKeyTable());
    DUET_CHECK(session.loadKeyTable(keyTable.data(), keyTable.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasKeyTable());

    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> rom = makeCartridgeBytes();
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);

    // A touch set while idle is discarded by start() and is not applied.
    session.setTouch(true, 10u, 20u, 200u);
    DUET_CHECK(!session.touchActive());
    DUET_CHECK(session.touchPressure() == 128u);

    DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);

    // Key-table changes are rejected while running; clearing is ignored.
    DUET_CHECK(session.loadKeyTable(otherTable.data(), otherTable.size()) ==
               SessionError::Busy);
    DUET_CHECK(session.hasKeyTable());
    session.clearKeyTable();
    DUET_CHECK(session.hasKeyTable());

    DUET_CHECK(waitFor([&] { return session.frameSequence() >= 1u; }, 2000u));
    DUET_CHECK(!session.touchActive());
    DUET_CHECK(session.touchPressure() == 128u);

    // Pressure, coordinates and clamping are forwarded to applied input.
    session.setTouch(true, 10u, 20u, 200u);
    DUET_CHECK(waitFor([&] {
        return session.touchActive() && session.touchX() == 10u &&
               session.touchY() == 20u && session.touchPressure() == 200u;
    }, 1000u));
    session.setTouch(true, 10u, 20u, 0u);  // zero becomes minimum contact
    DUET_CHECK(waitFor([&] { return session.touchPressure() == 1u; }, 1000u));
    session.setTouch(true, 300u, 500u, 77u);
    DUET_CHECK(waitFor([&] {
        return session.touchX() == 255u && session.touchY() == 191u &&
               session.touchPressure() == 77u;
    }, 1000u));
    session.setTouch(false, 0u, 0u, 0u);  // release keeps last pressure reading
    DUET_CHECK(waitFor([&] { return !session.touchActive(); }, 1000u));
    DUET_CHECK(session.touchPressure() == 77u);
    session.setTouch(true, 5u, 6u, 255u);
    DUET_CHECK(waitFor([&] {
        return session.touchActive() && session.touchX() == 5u &&
               session.touchY() == 6u && session.touchPressure() == 255u;
    }, 1000u));

    // Pause releases the touch; resume does not restore it.
    DUET_CHECK(session.pause() == SessionError::None);
    DUET_CHECK(!session.touchActive());
    DUET_CHECK(session.touchPressure() == 255u);
    DUET_CHECK(session.resume() == SessionError::None);
    sleepMs(10u);
    DUET_CHECK(!session.touchActive());
    DUET_CHECK(session.touchPressure() == 255u);

    // Fully stopped, input is released and the key table is retained.
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.state() == EmulatorSession::State::Idle);
    DUET_CHECK(!session.touchActive());
    DUET_CHECK(session.hasKeyTable());

    // A fresh start resets the applied pressure to its default.
    DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);
    DUET_CHECK(waitFor([&] { return session.frameSequence() >= 1u; }, 2000u));
    DUET_CHECK(session.touchPressure() == 128u);
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.hasKeyTable());

    // Idle key-table replacement/clear works after a run and a table can be
    // loaded again for same-session restarts.
    DUET_CHECK(session.loadKeyTable(otherTable.data(), otherTable.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasKeyTable());
    session.clearKeyTable();
    DUET_CHECK(!session.hasKeyTable());
    DUET_CHECK(session.loadKeyTable(keyTable.data(), keyTable.size()) ==
               SessionError::None);
    DUET_CHECK(session.hasKeyTable());
}

void testGuestExtKeyInReadThroughSession() {
    EmulatorSession session;
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> rom = makeExtKeyInCartridgeBytes();
    DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
               SessionError::None);
    DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
    DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);

    static std::uint32_t pixels[256u * 192u];
    auto waitPixel = [&](std::uint16_t extKeyIn) {
        const std::uint32_t expected =
            duet::video::Renderer::bgr555ToArgb(extKeyIn);
        return waitFor([&] {
            return session.copyFrame(0u, pixels, 256u, false) &&
                   pixels[0] == expected;
        }, 3000u);
    };
    auto applyExtra = [&](std::uint8_t mask) {
        session.setExtraInputs(mask);
        const std::uint8_t masked =
            static_cast<std::uint8_t>(mask & EmulatorSession::kExtraInputMask);
        return waitFor([&] { return session.extraInputs() == masked; }, 1000u);
    };
    auto expectMask = [&](std::uint8_t mask, std::uint16_t extKeyIn) {
        DUET_CHECK(applyExtra(mask));
        DUET_CHECK(waitPixel(extKeyIn));
    };

    // Idle EXTKEYIN is 0x7F, read by the ARM7 guest and rendered through the
    // ARM9 guest into palette entry 0 (the whole backdrop).
    DUET_CHECK(session.extraInputs() == 0u);
    DUET_CHECK(waitPixel(0x007Fu));
    DUET_CHECK(pixels[0] == duet::video::Renderer::bgr555ToArgb(0x007Fu));
    DUET_CHECK(pixels[255u] == duet::video::Renderer::bgr555ToArgb(0x007Fu));

    // Each host extra input drives its active-low EXTKEYIN bit, hinge sets
    // bit 7, and combined masks are observed by the guest.
    expectMask(EmulatorSession::kExtraInputX, 0x007Eu);
    expectMask(EmulatorSession::kExtraInputY, 0x007Du);
    expectMask(EmulatorSession::kExtraInputDebug, 0x0077u);
    expectMask(EmulatorSession::kExtraInputX | EmulatorSession::kExtraInputY |
                   EmulatorSession::kExtraInputDebug,
               0x0074u);
    expectMask(EmulatorSession::kExtraInputHingeClosed, 0x00FFu);
    expectMask(0xFFu, 0x00F4u);
    DUET_CHECK(applyExtra(0u));
    DUET_CHECK(waitPixel(0x007Fu));

    // A pen-down touch forces EXTKEYIN bit 6 low; releasing restores idle.
    session.setTouch(true, 10u, 20u, 128u);
    DUET_CHECK(waitFor([&] { return session.touchActive(); }, 1000u));
    DUET_CHECK(waitPixel(0x003Fu));
    session.setTouch(false, 0u, 0u, 0u);
    DUET_CHECK(waitFor([&] { return !session.touchActive(); }, 1000u));
    DUET_CHECK(waitPixel(0x007Fu));

    // Pause releases pending/extra inputs and resume does not restore them;
    // the guest observes the idle register after resume.
    expectMask(EmulatorSession::kExtraInputMask, 0x00F4u);
    DUET_CHECK(session.pause() == SessionError::None);
    DUET_CHECK(session.extraInputs() == 0u);
    DUET_CHECK(session.resume() == SessionError::None);
    DUET_CHECK(waitPixel(0x007Fu));

    // Stop/start also clears extra inputs and the restarted guest sees idle.
    expectMask(EmulatorSession::kExtraInputMask, 0x00F4u);
    DUET_CHECK(session.stop() == SessionError::None);
    DUET_CHECK(session.extraInputs() == 0u);
    DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);
    DUET_CHECK(waitPixel(0x007Fu));
    DUET_CHECK(session.stop() == SessionError::None);
}

void testAutoBootUsesBuiltinsAndPreservesUserAssets() {
    DUET_CHECK(std::strcmp(sessionErrorName(SessionError::FirmwareBootUnsupported),
                           "firmware-boot-unsupported") == 0);
    const std::vector<std::uint8_t> rom = makeDisplayCartridgeBytes();
    const std::vector<std::uint8_t> firmware = makeFirmware();
    const std::vector<std::uint8_t> bios7(0x4000u, 0u);
    const std::vector<std::uint8_t> bios9(0x1000u, 0u);
    static std::uint32_t frame[256u * 192u];

    // Fresh session: Auto needs only a ROM and installs every built-in.
    {
        EmulatorSession session;
        DUET_CHECK(session.checkBoot(BootMode::Auto) == SessionError::MissingRom);
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::MissingRom);
        DUET_CHECK(session.state() == EmulatorSession::State::Idle);
        DUET_CHECK(!session.hasFirmware());
        DUET_CHECK(!session.firmwareBuiltIn());
        DUET_CHECK(!session.hasArm7Bios());
        DUET_CHECK(!session.arm7BiosBuiltIn());
        DUET_CHECK(!session.hasArm9Bios());
        DUET_CHECK(!session.arm9BiosBuiltIn());
        DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
        DUET_CHECK(session.checkBoot(BootMode::Auto) == SessionError::None);
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::None);
        DUET_CHECK(session.isRunning());
        DUET_CHECK(session.bootMode() == BootMode::Direct);
        DUET_CHECK(session.bootStage() == BootStage::Handoff);
        DUET_CHECK(session.bootError() == BootError::None);
        DUET_CHECK(session.hasFirmware() && session.firmwareBuiltIn());
        DUET_CHECK(session.hasArm7Bios() && session.arm7BiosBuiltIn());
        DUET_CHECK(session.hasArm9Bios() && session.arm9BiosBuiltIn());
        DUET_CHECK(session.lastFirmwareError() ==
                   duet::firmware::FirmwareError::None);
        DUET_CHECK(waitFor([&] { return session.frameSequence() >= 2u; }, 2000u));
        DUET_CHECK(session.copyFrame(0u, frame, 256u, true));
        DUET_CHECK(frame[0] == 0xFF0000FFu);
        DUET_CHECK(session.stop() == SessionError::None);

        // Built-ins persist like user assets across stop/start.
        DUET_CHECK(session.hasFirmware() && session.firmwareBuiltIn());
        DUET_CHECK(session.hasArm7Bios() && session.arm7BiosBuiltIn());
        DUET_CHECK(session.hasArm9Bios() && session.arm9BiosBuiltIn());
        DUET_CHECK(session.checkBoot(BootMode::Direct) == SessionError::None);
        DUET_CHECK(session.start(BootMode::Direct) == SessionError::None);
        DUET_CHECK(session.bootMode() == BootMode::Direct);
        DUET_CHECK(waitFor([&] { return session.frameSequence() >= 1u; }, 2000u));
        DUET_CHECK(session.stop() == SessionError::None);

        // Explicit Firmware never treats built-ins as a bootable firmware set.
        DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);
        DUET_CHECK(session.start(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);
        DUET_CHECK(session.state() == EmulatorSession::State::Idle);
        DUET_CHECK(session.bootMode() == BootMode::None);
        DUET_CHECK(session.bootStage() == BootStage::Idle);
        DUET_CHECK(session.bootError() == BootError::None);

        // Clearing built-in firmware restores the explicit Direct failure
        // and makes Auto regenerate the generated image.
        session.clearFirmware();
        DUET_CHECK(!session.hasFirmware());
        DUET_CHECK(!session.firmwareBuiltIn());
        DUET_CHECK(session.checkBoot(BootMode::Direct) ==
                   SessionError::MissingFirmware);
        DUET_CHECK(session.checkBoot(BootMode::Auto) == SessionError::None);
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::None);
        DUET_CHECK(session.firmwareBuiltIn());
        DUET_CHECK(session.arm7BiosBuiltIn());
        DUET_CHECK(session.arm9BiosBuiltIn());
        DUET_CHECK(session.stop() == SessionError::None);
        session.clearRom();
        DUET_CHECK(session.checkBoot(BootMode::Auto) == SessionError::MissingRom);
    }

    // User firmware with built-in BIOS: Auto fills only the missing BIOS,
    // keeps user origins, and explicit Firmware rejects the mixed set.
    {
        EmulatorSession session;
        DUET_CHECK(session.loadFirmware(firmware.data(), firmware.size()) ==
                   SessionError::None);
        DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::None);
        DUET_CHECK(!session.firmwareBuiltIn());
        DUET_CHECK(session.hasArm7Bios() && session.arm7BiosBuiltIn());
        DUET_CHECK(session.hasArm9Bios() && session.arm9BiosBuiltIn());
        DUET_CHECK(session.stop() == SessionError::None);
        DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);
        DUET_CHECK(session.start(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);

        // Replacing ARM7 with a user image leaves ARM9 built-in: Auto keeps
        // both origins, and Firmware boot is still refused.
        DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
                   SessionError::None);
        DUET_CHECK(!session.arm7BiosBuiltIn());
        DUET_CHECK(session.arm9BiosBuiltIn());
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::None);
        DUET_CHECK(!session.firmwareBuiltIn());
        DUET_CHECK(!session.arm7BiosBuiltIn());
        DUET_CHECK(session.arm9BiosBuiltIn());
        DUET_CHECK(session.stop() == SessionError::None);
        DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);

        // With all three user assets supplied, no built-in is used and
        // explicit Firmware boot is available again.
        DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
                   SessionError::None);
        DUET_CHECK(!session.arm9BiosBuiltIn());
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::None);
        DUET_CHECK(!session.firmwareBuiltIn());
        DUET_CHECK(!session.arm7BiosBuiltIn());
        DUET_CHECK(!session.arm9BiosBuiltIn());
        DUET_CHECK(session.stop() == SessionError::None);
        DUET_CHECK(session.checkBoot(BootMode::Firmware) == SessionError::None);
        DUET_CHECK(session.start(BootMode::Firmware) == SessionError::None);
        DUET_CHECK(session.bootMode() == BootMode::Firmware);
        DUET_CHECK(session.bootStage() == BootStage::Handoff);
        DUET_CHECK(session.stop() == SessionError::None);
    }

    // User BIOS with no firmware: Auto fills only the generated firmware.
    {
        EmulatorSession session;
        DUET_CHECK(session.loadArm7Bios(bios7.data(), bios7.size()) ==
                   SessionError::None);
        DUET_CHECK(session.loadArm9Bios(bios9.data(), bios9.size()) ==
                   SessionError::None);
        DUET_CHECK(session.loadRom(rom.data(), rom.size()) == SessionError::None);
        DUET_CHECK(session.start(BootMode::Auto) == SessionError::None);
        DUET_CHECK(session.hasFirmware() && session.firmwareBuiltIn());
        DUET_CHECK(!session.arm7BiosBuiltIn());
        DUET_CHECK(!session.arm9BiosBuiltIn());
        DUET_CHECK(session.stop() == SessionError::None);
        DUET_CHECK(session.checkBoot(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);
        DUET_CHECK(session.start(BootMode::Firmware) ==
                   SessionError::FirmwareBootUnsupported);
    }
}

}  // namespace

int main() {
    testAssetValidationAndRejection();
    testBootValidationFailuresAreClean();
    testAutoBootUsesBuiltinsAndPreservesUserAssets();
    testFirmwareBootFramesPauseResumeAndStop();
    testDirectBootEnginesInputAndRepeatedCycles();
    testAudioStreamingAndOverflow();
    testConcurrentInputDuringPauseResume();
    testTouchPressureAndKeyTable();
    testGuestExtKeyInReadThroughSession();

    std::printf("session tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
