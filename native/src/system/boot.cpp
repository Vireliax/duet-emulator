#include "duet/system/boot.h"

#include <array>
#include <cstring>

#include "duet/cart/cartridge.h"
#include "duet/system/machine.h"

namespace duet::system {
namespace {

constexpr std::uint32_t kHeaderSize = 0x200u;
constexpr std::uint32_t kHeaderCrcOffset = 0x15Eu;
constexpr std::uint32_t kSecureCrcOffset = 0x06Cu;
constexpr std::uint32_t kArm9RomOffsetField = 0x20u;
constexpr std::uint32_t kArm9EntryField = 0x24u;
constexpr std::uint32_t kArm9RamField = 0x28u;
constexpr std::uint32_t kArm9SizeField = 0x2Cu;
constexpr std::uint32_t kArm7RomOffsetField = 0x30u;
constexpr std::uint32_t kArm7EntryField = 0x34u;
constexpr std::uint32_t kArm7RamField = 0x38u;
constexpr std::uint32_t kArm7SizeField = 0x3Cu;

constexpr std::uint32_t kMainRamStart = 0x02000000u;
constexpr std::uint32_t kMainRamEnd = 0x03000000u;
constexpr std::uint32_t kArm7WramStart = 0x03800000u;
constexpr std::uint32_t kArm7WramEnd = 0x03810000u;

constexpr std::uint32_t kDirectArm9SpSystem = 0x03002F7Cu;
constexpr std::uint32_t kDirectArm9SpIrq = 0x03003F80u;
constexpr std::uint32_t kDirectArm9SpSupervisor = 0x03003FC0u;
constexpr std::uint32_t kDirectArm7SpSystem = 0x0380FD80u;
constexpr std::uint32_t kDirectArm7SpIrq = 0x0380FF80u;
constexpr std::uint32_t kDirectArm7SpSupervisor = 0x0380FFC0u;

struct CartLayout {
    std::uint32_t chipId = 0u;
    std::uint16_t headerCrc = 0u;
    std::uint16_t secureCrc = 0u;
    std::uint32_t arm9RomOffset = 0u;
    std::uint32_t arm9Entry = 0u;
    std::uint32_t arm9Ram = 0u;
    std::uint32_t arm9Size = 0u;
    std::uint32_t arm7RomOffset = 0u;
    std::uint32_t arm7Entry = 0u;
    std::uint32_t arm7Ram = 0u;
    std::uint32_t arm7Size = 0u;
};

std::uint16_t cartU16(const cart::Cartridge& cart, std::uint32_t offset) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(cart.readByte(offset)) |
        (static_cast<std::uint32_t>(cart.readByte(offset + 1u)) << 8));
}

std::uint32_t cartU32(const cart::Cartridge& cart, std::uint32_t offset) noexcept {
    return static_cast<std::uint32_t>(cart.readByte(offset)) |
           (static_cast<std::uint32_t>(cart.readByte(offset + 1u)) << 8) |
           (static_cast<std::uint32_t>(cart.readByte(offset + 2u)) << 16) |
           (static_cast<std::uint32_t>(cart.readByte(offset + 3u)) << 24);
}

bool rangeWithin(std::uint32_t start, std::uint32_t size, std::uint64_t low,
                 std::uint64_t high) noexcept {
    if (size == 0u) {
        return false;
    }
    const std::uint64_t first = start;
    const std::uint64_t last = first + size;
    return first >= low && last <= high;
}

CartridgeIssue validateCartridgeDetailed(const cart::Cartridge* cartridge,
                                         CartLayout* layout) noexcept {
    if (cartridge == nullptr) {
        return CartridgeIssue::Missing;
    }
    if (cartridge->size() < kHeaderSize) {
        return CartridgeIssue::TooSmall;
    }

    std::array<std::uint8_t, kHeaderSize> header{};
    for (std::uint32_t i = 0u; i < kHeaderSize; ++i) {
        header[i] = cartridge->readByte(i);
    }
    const std::uint16_t storedHeaderCrc = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(header[kHeaderCrcOffset]) |
        (static_cast<std::uint32_t>(header[kHeaderCrcOffset + 1u]) << 8));
    if (storedHeaderCrc != firmware::crc16(header.data(), kHeaderCrcOffset, 0xFFFFu)) {
        return CartridgeIssue::HeaderCrc;
    }

    CartLayout cart{};
    cart.chipId = cartridge->chipId();
    cart.headerCrc = storedHeaderCrc;
    cart.secureCrc = cartU16(*cartridge, kSecureCrcOffset);
    cart.arm9RomOffset = cartU32(*cartridge, kArm9RomOffsetField);
    cart.arm9Entry = cartU32(*cartridge, kArm9EntryField);
    cart.arm9Ram = cartU32(*cartridge, kArm9RamField);
    cart.arm9Size = cartU32(*cartridge, kArm9SizeField);
    cart.arm7RomOffset = cartU32(*cartridge, kArm7RomOffsetField);
    cart.arm7Entry = cartU32(*cartridge, kArm7EntryField);
    cart.arm7Ram = cartU32(*cartridge, kArm7RamField);
    cart.arm7Size = cartU32(*cartridge, kArm7SizeField);

    if (cart.arm9RomOffset < kHeaderSize || cart.arm7RomOffset < kHeaderSize) {
        return CartridgeIssue::Layout;
    }
    const std::uint64_t cartSize = cartridge->size();
    if (static_cast<std::uint64_t>(cart.arm9RomOffset) + cart.arm9Size > cartSize ||
        static_cast<std::uint64_t>(cart.arm7RomOffset) + cart.arm7Size > cartSize) {
        return CartridgeIssue::Layout;
    }
    if (!rangeWithin(cart.arm9Ram, cart.arm9Size, kMainRamStart, kMainRamEnd)) {
        return CartridgeIssue::Layout;
    }
    const bool arm7RamOk =
        rangeWithin(cart.arm7Ram, cart.arm7Size, kMainRamStart, kMainRamEnd) ||
        rangeWithin(cart.arm7Ram, cart.arm7Size, kArm7WramStart, kArm7WramEnd);
    if (!arm7RamOk) {
        return CartridgeIssue::Layout;
    }
    if (cart.arm9Entry < cart.arm9Ram ||
        cart.arm9Entry >= cart.arm9Ram + cart.arm9Size) {
        return CartridgeIssue::Layout;
    }
    if (cart.arm7Entry < cart.arm7Ram ||
        cart.arm7Entry >= cart.arm7Ram + cart.arm7Size) {
        return CartridgeIssue::Layout;
    }
    if (layout != nullptr) {
        *layout = cart;
    }
    return CartridgeIssue::None;
}

bool validateCartridge(const cart::Cartridge* cartridge,
                       CartLayout* layout) noexcept {
    return validateCartridgeDetailed(cartridge, layout) == CartridgeIssue::None;
}

bool writeBytes(memory::MemoryBus& memory, cpu::CpuModel cpu,
                std::uint32_t address, const std::uint8_t* bytes,
                std::uint32_t size) noexcept {
    for (std::uint32_t i = 0u; i < size; ++i) {
        if (!memory.write8(cpu, address + i, bytes[i])) {
            return false;
        }
    }
    return true;
}

bool writeCartRange(memory::MemoryBus& memory, cpu::CpuModel cpu,
                    const cart::Cartridge& cartridge, std::uint32_t romOffset,
                    std::uint32_t ramAddress, std::uint32_t size,
                    const std::uint8_t* secureArea = nullptr) noexcept {
    constexpr std::uint32_t kSecureAreaStart = 0x4000u;
    constexpr std::uint32_t kSecureAreaSize = 0x800u;
    for (std::uint32_t i = 0u; i < size; ++i) {
        const std::uint32_t address = romOffset + i;
        std::uint8_t byte = cartridge.readByte(address);
        if (secureArea != nullptr && address >= kSecureAreaStart &&
            address < kSecureAreaStart + kSecureAreaSize) {
            byte = secureArea[address - kSecureAreaStart];
        }
        if (!memory.write8(cpu, ramAddress + i, byte)) {
            return false;
        }
    }
    return true;
}

bool setupDirectMemory(Machine& machine, const firmware::Firmware& firmware,
                       const cart::Cartridge& cartridge,
                       const CartLayout& cart) noexcept {
    memory::MemoryBus& memory = machine.memory();
    constexpr cpu::CpuModel arm9 = cpu::CpuModel::Arm946eS;
    constexpr cpu::CpuModel arm7 = cpu::CpuModel::Arm7Tdmi;

    // Shared WRAM belongs to ARM7 in direct boot.
    memory.setWramControl(3u);

    // Cartridge header copy and per-CPU boot parameter blocks.
    for (std::uint32_t i = 0u; i < kHeaderSize; ++i) {
        if (!memory.write8(arm9, 0x027FFE00u + i, cartridge.readByte(i))) {
            return false;
        }
    }
    if (!memory.write32(arm9, 0x027FF800u, cart.chipId) ||
        !memory.write32(arm9, 0x027FF804u, cart.chipId) ||
        !memory.write16(arm9, 0x027FF808u, cart.headerCrc) ||
        !memory.write16(arm9, 0x027FF80Au, cart.secureCrc) ||
        !memory.write16(arm9, 0x027FF80Cu, 0u) ||
        !memory.write16(arm9, 0x027FF80Eu, 0u) ||
        !memory.write16(arm9, 0x027FF812u, 0u) ||
        !memory.write16(arm9, 0x027FF850u, 0x5835u) ||
        !memory.write32(arm9, 0x027FFC00u, cart.chipId) ||
        !memory.write32(arm9, 0x027FFC04u, cart.chipId) ||
        !memory.write16(arm9, 0x027FFC08u, cart.headerCrc) ||
        !memory.write16(arm9, 0x027FFC0Au, cart.secureCrc) ||
        !memory.write16(arm9, 0x027FFC0Cu, 0u) ||
        !memory.write16(arm9, 0x027FFC0Eu, 0u) ||
        !memory.write16(arm9, 0x027FFC12u, 0u) ||
        !memory.write16(arm9, 0x027FFC10u, 0x5835u) ||
        !memory.write16(arm9, 0x027FFC30u, 0xFFFFu) ||
        !memory.write16(arm9, 0x027FFC40u, 0x0001u) ||
        !memory.write32(arm9, 0x027FF864u, 0u) ||
        !memory.write32(arm9, 0x027FF868u, firmware.userSettingsOffset()) ||
        !memory.write16(arm9, 0x027FF874u, firmware.part5Crc()) ||
        !memory.write16(arm9, 0x027FF876u, firmware.part3Crc())) {
        return false;
    }

    std::array<std::uint8_t, firmware::kUserSettingsChecksumLength> userSettings{};
    if (!firmware.copyUserSettings(userSettings.data()) ||
        !writeBytes(memory, arm9, 0x027FFC80u, userSettings.data(),
                    static_cast<std::uint32_t>(userSettings.size()))) {
        return false;
    }

    // Direct boot bypasses the BIOS, so the KEY1-encrypted first 2 KiB of
    // the secure area (ROM 0x4000..0x47FF) is decrypted here when the ARM9
    // code starts inside the secure area and a user key table is loaded. If
    // the ID does not verify (for example an unencrypted homebrew image or a
    // missing key table), the original bytes are copied unchanged.
    std::array<std::uint8_t, 0x800> secureArea{};
    const std::uint8_t* secureAreaPtr = nullptr;
    const bool hasSecureArea = cart.arm9RomOffset >= 0x4000u &&
                               cart.arm9RomOffset < 0x8000u &&
                               cartridge.size() >= 0x4800u;
    if (hasSecureArea) {
        for (std::uint32_t i = 0u; i < secureArea.size(); ++i) {
            secureArea[i] = cartridge.readByte(0x4000u + i);
        }
        const std::uint32_t gameCode = cartU32(cartridge, 0x0Cu);
        (void)machine.gameCard().decryptSecureArea(secureArea.data(),
                                                   secureArea.size(),
                                                   gameCode);
        secureAreaPtr = secureArea.data();
    }

    if (!writeCartRange(memory, arm9, cartridge, cart.arm9RomOffset,
                        cart.arm9Ram, cart.arm9Size, secureAreaPtr) ||
        !writeCartRange(memory, arm7, cartridge, cart.arm7RomOffset,
                        cart.arm7Ram, cart.arm7Size)) {
        return false;
    }

    // Direct-boot CP15 state (same published values used by DS direct-boot
    // loaders; protection regions use opcode2=0, which is the only region
    // write encoding modeled by Duet's ARM946E-S CP15).
    cpu::Cpu& cpu9 = machine.arm9();
    if (!cpu9.writeArm9Cp15(1u, 0u, 0u, 0u, 0x00052078u) ||
        !cpu9.writeArm9Cp15(2u, 0u, 0u, 0u, 0x00000042u) ||
        !cpu9.writeArm9Cp15(2u, 0u, 0u, 1u, 0x00000042u) ||
        !cpu9.writeArm9Cp15(3u, 0u, 0u, 0u, 0x00000002u) ||
        !cpu9.writeArm9Cp15(5u, 0u, 0u, 2u, 0x15111011u) ||
        !cpu9.writeArm9Cp15(5u, 0u, 0u, 3u, 0x05100011u)) {
        return false;
    }
    const std::uint32_t regions[8] = {
        0x04000033u, 0x0200002Bu, 0x00000000u, 0x08000035u,
        0x0300001Bu, 0x00000000u, 0xFFFF001Du, 0x027FF017u,
    };
    for (std::uint32_t region = 0u; region < 8u; ++region) {
        if (!cpu9.writeArm9Cp15(6u, region, 0u, 0u, regions[region])) {
            return false;
        }
    }
    if (!cpu9.writeArm9Cp15(9u, 1u, 0u, 0u, 0x0300000Au) ||
        !cpu9.writeArm9Cp15(9u, 1u, 0u, 1u, 0x00000020u)) {
        return false;
    }

    return true;
}

void setupDirectCpu(cpu::Cpu& cpu, std::uint32_t entry, std::uint32_t systemSp,
                    std::uint32_t irqSp, std::uint32_t supervisorSp) noexcept {
    // Supervisor mode, ARM state, IRQ/FIQ masked: CPSR = 0xD3.
    cpu.setCpsr(0x000000D3u);
    for (std::uint8_t r = 0u; r < 12u; ++r) {
        cpu.setReg(r, 0u);
    }
    cpu.setReg(12u, entry);
    cpu.setReg(14u, entry);

    cpu.setCpsr(0x000000DFu);  // System mode (preserves flags/masks).
    cpu.setReg(13u, systemSp);
    cpu.setCpsr(0x000000D2u);  // IRQ mode.
    cpu.setReg(13u, irqSp);
    cpu.setCpsr(0x000000D3u);  // Supervisor mode.
    cpu.setReg(13u, supervisorSp);
    cpu.setPc(entry);
}

}  // namespace

const char* cartridgeIssueName(CartridgeIssue issue) noexcept {
    switch (issue) {
    case CartridgeIssue::None:
        return "none";
    case CartridgeIssue::Missing:
        return "missing";
    case CartridgeIssue::TooSmall:
        return "too-small";
    case CartridgeIssue::HeaderCrc:
        return "header-crc";
    case CartridgeIssue::Layout:
        return "layout";
    }
    return "unknown-cartridge-issue";
}

CartridgeIssue validateCartridgeForBoot(const cart::Cartridge* cartridge) noexcept {
    return validateCartridgeDetailed(cartridge, nullptr);
}

const char* bootModeName(BootMode mode) noexcept {
    switch (mode) {
    case BootMode::None:
        return "none";
    case BootMode::Firmware:
        return "firmware";
    case BootMode::Direct:
        return "direct";
    case BootMode::Auto:
        return "auto";
    }
    return "unknown-boot-mode";
}

const char* bootStageName(BootStage stage) noexcept {
    switch (stage) {
    case BootStage::Idle:
        return "idle";
    case BootStage::ValidateFirmware:
        return "validate-firmware";
    case BootStage::ValidateBios:
        return "validate-bios";
    case BootStage::ValidateCartridge:
        return "validate-cartridge";
    case BootStage::Reset:
        return "reset";
    case BootStage::FirmwareMount:
        return "firmware-mount";
    case BootStage::MemorySetup:
        return "memory-setup";
    case BootStage::CpuInit:
        return "cpu-init";
    case BootStage::Handoff:
        return "handoff";
    }
    return "unknown-boot-stage";
}

const char* bootErrorName(BootError error) noexcept {
    switch (error) {
    case BootError::None:
        return "none";
    case BootError::FirmwareMissing:
        return "firmware-missing";
    case BootError::FirmwareInvalid:
        return "firmware-invalid";
    case BootError::BiosMissing:
        return "bios-missing";
    case BootError::BiosInvalid:
        return "bios-invalid";
    case BootError::CartridgeMissing:
        return "cartridge-missing";
    case BootError::CartridgeInvalid:
        return "cartridge-invalid";
    case BootError::MemorySetupFailed:
        return "memory-setup-failed";
    case BootError::CpuInitFailed:
        return "cpu-init-failed";
    }
    return "unknown-boot-error";
}

void BootController::reset() noexcept {
    postflgArm9_ = 0u;
    postflgArm7_ = 0u;
    mode_ = BootMode::None;
    stage_ = BootStage::Idle;
    error_ = BootError::None;
    firmwareError_ = firmware::FirmwareError::None;
}

std::uint8_t BootController::readPostflg(cpu::CpuModel cpu) const noexcept {
    if (cpu == cpu::CpuModel::Arm946eS) {
        return static_cast<std::uint8_t>(postflgArm9_ & 0x03u);
    }
    return static_cast<std::uint8_t>(postflgArm7_ & 0x01u);
}

void BootController::hostWritePostflg(cpu::CpuModel cpu,
                                      std::uint8_t value) noexcept {
    if (cpu == cpu::CpuModel::Arm946eS) {
        // Bit 0 is set-only; bit 1 is a normal read/write bit.
        postflgArm9_ = static_cast<std::uint8_t>(
            (postflgArm9_ & 0x01u) | (value & 0x03u));
    } else {
        postflgArm7_ = static_cast<std::uint8_t>(
            postflgArm7_ | (value & 0x01u));
    }
}

void BootController::writePostflg(cpu::CpuModel cpu, std::uint8_t value,
                                  std::uint32_t executionPc) noexcept {
    if (cpu == cpu::CpuModel::Arm7Tdmi && executionPc >= 0x00004000u) {
        return;
    }
    hostWritePostflg(cpu, value);
}

bool BootController::fail(BootStage stage, BootError error) noexcept {
    stage_ = stage;
    error_ = error;
    return false;
}

bool BootController::checkFirmware(const firmware::Firmware& firmware) noexcept {
    if (firmware.loaded()) {
        return true;
    }
    firmwareError_ = firmware.validationError();
    if (firmwareError_ == firmware::FirmwareError::MissingImage) {
        return fail(BootStage::ValidateFirmware, BootError::FirmwareMissing);
    }
    return fail(BootStage::ValidateFirmware, BootError::FirmwareInvalid);
}

void BootController::applyCommonDirectState(Machine& machine) noexcept {
    machine.memory().setWramControl(3u);
    machine.gameCard().writeExmemCnt(cart::GameCardController::kArm9Slot, 0xE880u);
    machine.gameCard().writeExmemCnt(cart::GameCardController::kArm7Slot, 0x0080u);
    machine.gameCard().writeAuxSpiCnt(cart::GameCardController::kArm9Slot, 0x8000u);
    machine.gameCard().writeAuxSpiCnt(cart::GameCardController::kArm7Slot, 0x8000u);
    machine.gameCard().setupDirectBoot();
    machine.display().writePowerCnt1(video::DisplayController::kDirectPowerCnt1);
    machine.display().writePowerCnt2(video::DisplayController::kDirectPowerCnt2);
    machine.memory().writeArm7BiosProt(kDirectBiosProtValue);
}

bool BootController::bootFirmware(Machine& machine) {
    mode_ = BootMode::Firmware;
    stage_ = BootStage::ValidateFirmware;
    error_ = BootError::None;
    firmwareError_ = firmware::FirmwareError::None;

    if (!checkFirmware(machine.firmware())) {
        return false;
    }

    stage_ = BootStage::ValidateBios;
    if (!machine.memory().hasArm7Bios() || !machine.memory().hasArm9Bios()) {
        return fail(BootStage::ValidateBios, BootError::BiosMissing);
    }

    stage_ = BootStage::ValidateCartridge;
    if (machine.gameCard().mounted() &&
        !validateCartridge(machine.gameCard().cartridge(), nullptr)) {
        return fail(BootStage::ValidateCartridge, BootError::CartridgeInvalid);
    }

    // All inputs validated. Reset the running machine; BootController::reset()
    // clears diagnostics and POSTFLG as part of Machine::reset(), so the
    // intended mode/stage are restored after the reset completes.
    stage_ = BootStage::Reset;
    machine.reset();
    mode_ = BootMode::Firmware;
    error_ = BootError::None;
    firmwareError_ = firmware::FirmwareError::None;
    stage_ = BootStage::FirmwareMount;
    machine.spi().attachFirmware(&machine.firmware());

    stage_ = BootStage::MemorySetup;
    // Firmware boot leaves memory in reset state; the BIOS configures WRAM,
    // CP15 and protection registers itself.

    stage_ = BootStage::CpuInit;
    // Machine::reset() placed ARM9 at 0xFFFF0000 and ARM7 at 0x00000000 in
    // Supervisor mode with IRQ/FIQ masked.

    stage_ = BootStage::Handoff;
    return true;
}

bool BootController::bootDirect(Machine& machine) {
    mode_ = BootMode::Direct;
    stage_ = BootStage::ValidateFirmware;
    error_ = BootError::None;
    firmwareError_ = firmware::FirmwareError::None;

    if (!checkFirmware(machine.firmware())) {
        return false;
    }

    stage_ = BootStage::ValidateCartridge;
    const cart::Cartridge* cartridge = machine.gameCard().cartridge();
    if (cartridge == nullptr) {
        return fail(BootStage::ValidateCartridge, BootError::CartridgeMissing);
    }
    CartLayout layout{};
    if (!validateCartridge(cartridge, &layout)) {
        return fail(BootStage::ValidateCartridge, BootError::CartridgeInvalid);
    }

    stage_ = BootStage::Reset;
    machine.reset();
    mode_ = BootMode::Direct;
    error_ = BootError::None;
    firmwareError_ = firmware::FirmwareError::None;
    stage_ = BootStage::FirmwareMount;
    machine.spi().attachFirmware(&machine.firmware());

    stage_ = BootStage::MemorySetup;
    if (!setupDirectMemory(machine, machine.firmware(), *cartridge, layout)) {
        return fail(BootStage::MemorySetup, BootError::MemorySetupFailed);
    }
    applyCommonDirectState(machine);

    stage_ = BootStage::CpuInit;
    setupDirectCpu(machine.arm9(), layout.arm9Entry, kDirectArm9SpSystem,
                   kDirectArm9SpIrq, kDirectArm9SpSupervisor);
    setupDirectCpu(machine.arm7(), layout.arm7Entry, kDirectArm7SpSystem,
                   kDirectArm7SpIrq, kDirectArm7SpSupervisor);
    hostWritePostflg(cpu::CpuModel::Arm946eS, 0x01u);
    hostWritePostflg(cpu::CpuModel::Arm7Tdmi, 0x01u);

    stage_ = BootStage::Handoff;
    return true;
}

}  // namespace duet::system
