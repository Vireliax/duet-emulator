#include "duet/memory/memory_bus.h"

#include <array>

#include "test_support.h"

namespace {

using duet::cpu::CpuModel;
using duet::memory::MemoryBus;

constexpr CpuModel kArm9 = CpuModel::Arm946eS;
constexpr CpuModel kArm7 = CpuModel::Arm7Tdmi;

bool fails32(const MemoryBus& bus, CpuModel cpu, std::uint32_t address) {
    std::uint32_t value = 0u;
    return !bus.read32(cpu, address, value);
}

bool failsWrite32(MemoryBus& bus, CpuModel cpu, std::uint32_t address) {
    return !bus.write32(cpu, address, 0u);
}

void testMainRamWidthsAndEndianness() {
    MemoryBus bus;

    // Word write, byte/halfword reads in little-endian order.
    DUET_CHECK(bus.write32(kArm9, 0x02000000u, 0x11223344u));
    const std::uint8_t expectedBytes[4] = {0x44u, 0x33u, 0x22u, 0x11u};
    for (std::uint32_t i = 0u; i < 4u; ++i) {
        std::uint8_t byte = 0u;
        DUET_CHECK(bus.read8(kArm9, 0x02000000u + i, byte));
        DUET_CHECK(byte == expectedBytes[i]);
    }

    std::uint16_t half0 = 0u;
    std::uint16_t half2 = 0u;
    DUET_CHECK(bus.read16(kArm9, 0x02000000u, half0));
    DUET_CHECK(half0 == 0x3344u);
    DUET_CHECK(bus.read16(kArm9, 0x02000002u, half2));
    DUET_CHECK(half2 == 0x1122u);

    // Narrow writes modify only their own bytes.
    DUET_CHECK(bus.write8(kArm9, 0x02000001u, 0xAAu));
    std::uint32_t word = 0u;
    DUET_CHECK(bus.read32(kArm9, 0x02000000u, word));
    DUET_CHECK(word == 0x1122AA44u);

    DUET_CHECK(bus.write16(kArm7, 0x02000002u, 0xBEEFu));
    DUET_CHECK(bus.read32(kArm7, 0x02000000u, word));
    DUET_CHECK(word == 0xBEEFAA44u);

    const std::uint8_t expectedAfter[4] = {0x44u, 0xAAu, 0xEFu, 0xBEu};
    for (std::uint32_t i = 0u; i < 4u; ++i) {
        std::uint8_t byte = 0u;
        DUET_CHECK(bus.read8(kArm7, 0x02000000u + i, byte));
        DUET_CHECK(byte == expectedAfter[i]);
    }

    // A store at a later address must not disturb this word.
    DUET_CHECK(bus.write32(kArm9, 0x02000004u, 0x55667788u));
    DUET_CHECK(bus.read32(kArm9, 0x02000000u, word));
    DUET_CHECK(word == 0xBEEFAA44u);
    DUET_CHECK(bus.read32(kArm9, 0x02000004u, word));
    DUET_CHECK(word == 0x55667788u);

    // Every 16-bit lane is addressable and independent.
    for (std::uint32_t lane = 0u; lane < 2u; ++lane) {
        DUET_CHECK(bus.write16(kArm9, 0x02000010u + lane * 2u,
                               static_cast<std::uint16_t>(0xA000u + lane)));
    }
    DUET_CHECK(bus.read32(kArm9, 0x02000010u, word));
    DUET_CHECK(word == 0xA001A000u);
}

void testMainRamMirrorsAndFetches() {
    MemoryBus bus;

    // All backing storage starts zeroed.
    std::uint32_t word = 0xFFFFFFFFu;
    DUET_CHECK(bus.read32(kArm9, 0x02000000u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(bus.read32(kArm7, 0x02FFFFFCu, word));
    DUET_CHECK(word == 0u);

    // Three distinct locations: start of RAM, a word below the last mirror
    // boundary, and the final word of the 4 MiB block.
    DUET_CHECK(bus.write32(kArm9, 0x02000000u, 0xA1B2C3D4u));
    DUET_CHECK(bus.write32(kArm7, 0x023FFFF0u, 0x01020304u));
    DUET_CHECK(bus.write32(kArm9, 0x02FFFFFCu, 0xDEADBEEFu));

    // Writes through any mirror are visible through every other mirror on
    // both CPUs. Main RAM repeats every 4 MiB (0x00400000) across
    // 0x02000000-0x02FFFFFF.
    struct ReadCase {
        CpuModel cpu;
        std::uint32_t address;
        std::uint32_t expected;
    };
    static const ReadCase readCases[] = {
        {kArm9, 0x02000000u, 0xA1B2C3D4u},
        {kArm7, 0x02400000u, 0xA1B2C3D4u},
        {kArm7, 0x02C00000u, 0xA1B2C3D4u},
        {kArm9, 0x023FFFF0u, 0x01020304u},
        {kArm7, 0x027FFFF0u, 0x01020304u},
        {kArm9, 0x02BFFFF0u, 0x01020304u},
        {kArm9, 0x02FFFFFCu, 0xDEADBEEFu},
        {kArm7, 0x023FFFF0u + 0x00400000u, 0x01020304u},  // 0x027FFFF0 alias
    };
    for (const ReadCase& testCase : readCases) {
        std::uint32_t value = 0u;
        DUET_CHECK(bus.read32(testCase.cpu, testCase.address, value));
        DUET_CHECK(value == testCase.expected);
    }

    // Bytes at the top of each mirror alias the top of the backing store.
    std::uint8_t byte = 0u;
    DUET_CHECK(bus.read8(kArm7, 0x02FFFFFFu, byte));
    DUET_CHECK(byte == 0xDEu);
    DUET_CHECK(bus.read8(kArm9, 0x023FFFFFu, byte));
    DUET_CHECK(byte == 0xDEu);
    DUET_CHECK(bus.read8(kArm9, 0x027FFFF3u, byte));
    DUET_CHECK(byte == 0x01u);
    DUET_CHECK(bus.read8(kArm7, 0x02BFFFF2u, byte));
    DUET_CHECK(byte == 0x02u);

    // Instruction fetches use the same decode and backing store.
    std::uint32_t fetchedWord = 0u;
    std::uint16_t fetchedHalf = 0u;
    DUET_CHECK(bus.fetch32(kArm7, 0x027FFFF0u, fetchedWord));
    DUET_CHECK(fetchedWord == 0x01020304u);
    DUET_CHECK(bus.fetch32(kArm9, 0x02FFFFFCu, fetchedWord));
    DUET_CHECK(fetchedWord == 0xDEADBEEFu);
    DUET_CHECK(bus.fetch16(kArm9, 0x02FFFFFEu, fetchedHalf));
    DUET_CHECK(fetchedHalf == 0xDEADu);
    DUET_CHECK(!bus.fetch16(kArm9, 0x02FFFFFFu, fetchedHalf));
    DUET_CHECK(!bus.fetch32(kArm9, 0x02FFFFFEu, fetchedWord));

    // Main RAM and shared WRAM are separate backing stores: the write to
    // 0x02FFFFFC must not have spilled into ARM9's shared WRAM at 0x03000000.
    DUET_CHECK(bus.read32(kArm9, 0x03000000u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x03004000u, word));
    DUET_CHECK(word == 0u);
}

void testDirectPrimitiveAlignment() {
    MemoryBus bus;
    DUET_CHECK(bus.write32(kArm9, 0x02000100u, 0x44332211u));

    std::uint32_t word = 0u;
    std::uint16_t half = 0u;
    DUET_CHECK(!bus.read32(kArm9, 0x02000101u, word));
    DUET_CHECK(!bus.read32(kArm9, 0x02000102u, word));
    DUET_CHECK(!bus.read32(kArm9, 0x02000103u, word));
    DUET_CHECK(!bus.read16(kArm9, 0x02000101u, half));
    DUET_CHECK(!bus.fetch32(kArm7, 0x02000101u, word));
    DUET_CHECK(!bus.fetch16(kArm7, 0x02000103u, half));
    DUET_CHECK(bus.read16(kArm7, 0x02000102u, half));
    DUET_CHECK(half == 0x4433u);

    // Rejected writes must change nothing.
    DUET_CHECK(!bus.write32(kArm9, 0x02000102u, 0xFFFFFFFFu));
    DUET_CHECK(!bus.write16(kArm7, 0x02000103u, 0xFFFFu));
    DUET_CHECK(bus.read32(kArm9, 0x02000100u, word));
    DUET_CHECK(word == 0x44332211u);

    // Every byte lane is readable and sees the little-endian byte order.
    std::uint8_t byte = 0u;
    for (std::uint32_t lane = 0u; lane < 4u; ++lane) {
        DUET_CHECK(bus.read8(kArm7, 0x02000100u + lane, byte));
        DUET_CHECK(byte == static_cast<std::uint8_t>(0x11u * (lane + 1u)));
    }
}

void testWramControlRegister() {
    MemoryBus bus;
    DUET_CHECK(bus.wramControl() == 0u);

    std::uint8_t byte = 0xFFu;
    DUET_CHECK(bus.read8(kArm9, MemoryBus::kWramControlAddress, byte));
    DUET_CHECK(byte == 0u);

    // Only bits 0-1 are implemented; the rest read as zero.
    DUET_CHECK(bus.write8(kArm9, MemoryBus::kWramControlAddress, 0xFEu));
    DUET_CHECK(bus.wramControl() == 0x02u);
    DUET_CHECK(bus.read8(kArm9, MemoryBus::kWramControlAddress, byte));
    DUET_CHECK(byte == 0x02u);

    DUET_CHECK(bus.write8(kArm9, MemoryBus::kWramControlAddress, 0x03u));
    DUET_CHECK(bus.wramControl() == 0x03u);

    // ARM7 has no access to WRAMCNT (its WRAMSTAT register is deferred).
    byte = 0x03u;
    DUET_CHECK(!bus.read8(kArm7, MemoryBus::kWramControlAddress, byte));
    DUET_CHECK(byte == 0x03u);  // Failed reads do not overwrite the output.
    DUET_CHECK(!bus.write8(kArm7, MemoryBus::kWramControlAddress, 0x00u));
    DUET_CHECK(bus.wramControl() == 0x03u);

    // Only 8-bit accesses at the exact register address are decoded.
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;
    DUET_CHECK(!bus.read16(kArm9, 0x04000246u, half));
    DUET_CHECK(!bus.read16(kArm9, 0x04000247u, half));
    DUET_CHECK(!bus.read32(kArm9, 0x04000244u, word));
    DUET_CHECK(!bus.write16(kArm9, 0x04000246u, 0x0000u));
    DUET_CHECK(!bus.write32(kArm9, 0x04000244u, 0x00000000u));
    DUET_CHECK(bus.wramControl() == 0x03u);

    // Byte accesses to neighbouring addresses are not decoded as the
    // register, and ARM7 cannot reach it with any width.
    byte = 0x5Au;
    DUET_CHECK(!bus.read8(kArm9, 0x04000246u, byte));
    DUET_CHECK(!bus.read8(kArm9, 0x04000248u, byte));
    DUET_CHECK(byte == 0x5Au);
    DUET_CHECK(!bus.write8(kArm9, 0x04000246u, 0x00u));
    DUET_CHECK(!bus.write8(kArm9, 0x04000248u, 0x00u));
    DUET_CHECK(!bus.read16(kArm7, 0x04000246u, half));
    DUET_CHECK(!bus.read16(kArm7, 0x04000248u, half));
    DUET_CHECK(!bus.read32(kArm7, 0x04000244u, word));
    DUET_CHECK(!bus.write16(kArm7, 0x04000246u, 0x0000u));
    DUET_CHECK(!bus.write32(kArm7, 0x04000244u, 0x00000000u));
    DUET_CHECK(half == 0u);
    DUET_CHECK(word == 0u);
    DUET_CHECK(bus.wramControl() == 0x03u);

    // Host-side configuration is equivalent to an ARM9 write.
    bus.setWramControl(0xA0u);
    DUET_CHECK(bus.wramControl() == 0x00u);
    DUET_CHECK(bus.read8(kArm9, MemoryBus::kWramControlAddress, byte));
    DUET_CHECK(byte == 0x00u);
}

void testWramAllocationAndMirrors() {
    MemoryBus bus;

    // WRAMCNT = 0 after reset: ARM9 owns both 16 KiB banks.
    DUET_CHECK(bus.wramControl() == 0u);
    DUET_CHECK(bus.write32(kArm9, 0x03000000u, 0x11110000u));  // lower bank, offset 0
    DUET_CHECK(bus.write32(kArm9, 0x03004000u, 0x22220000u));  // upper bank, offset 0
    DUET_CHECK(bus.write32(kArm9, 0x03007FFCu, 0x33330000u));  // upper bank, offset 0x3FFC
    DUET_CHECK(bus.write32(kArm9, 0x03003FFCu, 0x44440000u));  // lower bank, offset 0x3FFC

    // ARM7 private WRAM: 64 KiB mirrored across 0x03800000-0x03FFFFFF.
    DUET_CHECK(bus.write32(kArm7, 0x03800000u, 0x77770000u));
    DUET_CHECK(bus.write32(kArm7, 0x0380FFFCu, 0x7777FFFCu));

    std::uint32_t word = 0u;
    // ARM9 window mirrors 32 KiB across its 16 MiB aperture.
    DUET_CHECK(bus.read32(kArm9, 0x03008000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm9, 0x0300C000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm9, 0x03FFFFFCu, word));
    DUET_CHECK(word == 0x33330000u);
    DUET_CHECK(bus.read32(kArm9, 0x03FFBFFCu, word));
    DUET_CHECK(word == 0x44440000u);

    // 0x03800000 is CPU-dependent: ARM9 sees shared WRAM offset 0 there.
    DUET_CHECK(bus.read32(kArm9, 0x03800000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm9, 0x03FFFFFCu, word));
    DUET_CHECK(word == 0x33330000u);

    // With 0 KiB allocated on ARM7, its shared window mirrors the 64 KiB
    // private WRAM instead of shared WRAM.
    DUET_CHECK(bus.read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0x77770000u);
    DUET_CHECK(bus.read32(kArm7, 0x03010000u, word));
    DUET_CHECK(word == 0x77770000u);
    DUET_CHECK(bus.read32(kArm7, 0x037F0000u, word));
    DUET_CHECK(word == 0x77770000u);
    DUET_CHECK(bus.read32(kArm7, 0x037EFFFCu, word));
    DUET_CHECK(word == 0x7777FFFCu);
    DUET_CHECK(bus.read32(kArm7, 0x03800000u, word));
    DUET_CHECK(word == 0x77770000u);
    DUET_CHECK(bus.read32(kArm7, 0x03FFFFFCu, word));
    DUET_CHECK(word == 0x7777FFFCu);

    // Cross-CPU visible backing store: a private ARM7 write must not appear
    // in shared WRAM, and vice versa.
    DUET_CHECK(bus.write32(kArm7, 0x03800004u, 0x77770004u));
    DUET_CHECK(bus.read32(kArm9, 0x03800004u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(bus.read32(kArm7, 0x03000004u, word));
    DUET_CHECK(word == 0x77770004u);  // ARM7's window mirrors private offset 4

    // WRAMCNT = 1: ARM9 gets the upper bank, ARM7 gets the lower bank.
    DUET_CHECK(bus.write8(kArm9, MemoryBus::kWramControlAddress, 1u));
    DUET_CHECK(bus.wramControl() == 1u);
    DUET_CHECK(bus.read32(kArm9, 0x03000000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm9, 0x03004000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm9, 0x03003FFCu, word));
    DUET_CHECK(word == 0x33330000u);
    DUET_CHECK(bus.read32(kArm9, 0x03800000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm7, 0x037FC000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm7, 0x037FFFFCu, word));
    DUET_CHECK(word == 0x44440000u);
    DUET_CHECK(bus.read32(kArm7, 0x037C3FFCu, word));
    DUET_CHECK(word == 0x44440000u);

    // With WRAMCNT = 1 the CPUs hold different banks, so a write through one
    // CPU's window is not visible through the other's. The same two backing
    // banks reappear on the other CPU when the allocation is swapped below.
    DUET_CHECK(bus.write32(kArm9, 0x03004100u, 0x55550000u));  // upper bank +0x100
    DUET_CHECK(bus.read32(kArm9, 0x03000100u, word));
    DUET_CHECK(word == 0x55550000u);  // mirrored within ARM9's 16 KiB window
    DUET_CHECK(bus.read32(kArm7, 0x03000100u, word));
    DUET_CHECK(word == 0u);  // ARM7's window maps the lower bank
    DUET_CHECK(bus.write32(kArm7, 0x03000100u, 0xABCD0001u));  // lower bank +0x100
    DUET_CHECK(bus.read32(kArm9, 0x03000100u, word));
    DUET_CHECK(word == 0x55550000u);  // ARM9's upper bank is unchanged
    DUET_CHECK(bus.write32(kArm9, 0x03004200u, 0xABCD0002u));  // upper bank +0x200
    DUET_CHECK(bus.read32(kArm7, 0x03000200u, word));
    DUET_CHECK(word == 0u);  // ARM7's lower bank is untouched
    // Shared writes do not disturb ARM7 private WRAM.
    DUET_CHECK(bus.read32(kArm7, 0x03800000u, word));
    DUET_CHECK(word == 0x77770000u);
    DUET_CHECK(bus.read32(kArm7, 0x03800004u, word));
    DUET_CHECK(word == 0x77770004u);

    // WRAMCNT = 2: ARM9 gets the lower bank, ARM7 gets the upper bank.
    DUET_CHECK(bus.write8(kArm9, MemoryBus::kWramControlAddress, 2u));
    DUET_CHECK(bus.read32(kArm9, 0x03000000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm9, 0x03000100u, word));
    DUET_CHECK(word == 0xABCD0001u);
    DUET_CHECK(bus.read32(kArm9, 0x03800000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm7, 0x03000200u, word));
    DUET_CHECK(word == 0xABCD0002u);
    DUET_CHECK(bus.read32(kArm7, 0x03004000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm7, 0x037FFFFCu, word));
    DUET_CHECK(word == 0x33330000u);

    // Same offset on both CPUs now refers to different banks.
    DUET_CHECK(bus.write32(kArm9, 0x03000300u, 0x99990003u));
    DUET_CHECK(bus.read32(kArm7, 0x03000300u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x03000300u, word));
    DUET_CHECK(word == 0x99990003u);

    // WRAMCNT = 3: ARM9 has no shared WRAM; ARM7 owns both banks.
    DUET_CHECK(bus.write8(kArm9, MemoryBus::kWramControlAddress, 3u));
    DUET_CHECK(bus.read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm7, 0x03004000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm7, 0x037FFFFCu, word));
    DUET_CHECK(word == 0x33330000u);
    DUET_CHECK(bus.read32(kArm7, 0x037FC000u, word));
    DUET_CHECK(word == 0x22220000u);
    DUET_CHECK(bus.read32(kArm7, 0x03000300u, word));
    DUET_CHECK(word == 0x99990003u);

    DUET_CHECK(fails32(bus, kArm9, 0x03000000u));
    DUET_CHECK(fails32(bus, kArm9, 0x03004000u));
    DUET_CHECK(fails32(bus, kArm9, 0x03800000u));
    DUET_CHECK(fails32(bus, kArm9, 0x03FFFFFCu));
    DUET_CHECK(failsWrite32(bus, kArm9, 0x03000000u));
    DUET_CHECK(failsWrite32(bus, kArm9, 0x03FFFFFCu));
    // The failed ARM9 writes changed nothing on ARM7.
    DUET_CHECK(bus.read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm7, 0x037FFFFCu, word));
    DUET_CHECK(word == 0x33330000u);

    // ARM7 private WRAM still exists separately and mirrors itself.
    DUET_CHECK(bus.read32(kArm7, 0x03800000u, word));
    DUET_CHECK(word == 0x77770000u);
    DUET_CHECK(bus.read32(kArm7, 0x03FFFFFCu, word));
    DUET_CHECK(word == 0x7777FFFCu);

    // Returning to WRAMCNT = 0 restores the original ARM9/ARM7 split and the
    // earlier contents.
    DUET_CHECK(bus.write8(kArm9, MemoryBus::kWramControlAddress, 0u));
    DUET_CHECK(bus.read32(kArm9, 0x03000000u, word));
    DUET_CHECK(word == 0x11110000u);
    DUET_CHECK(bus.read32(kArm9, 0x03007FFCu, word));
    DUET_CHECK(word == 0x33330000u);
    DUET_CHECK(bus.read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0x77770000u);
}

void testSharedWramBoundaries() {
    MemoryBus bus;

    // Last bytes of ARM9's 32 KiB slice with WRAMCNT = 0.
    DUET_CHECK(bus.write32(kArm9, 0x03007FFCu, 0xCAFEBABEu));
    std::uint16_t half = 0u;
    std::uint8_t byte = 0u;
    DUET_CHECK(bus.read16(kArm9, 0x03007FFCu, half));
    DUET_CHECK(half == 0xBABEu);
    DUET_CHECK(bus.read16(kArm9, 0x03007FFEu, half));
    DUET_CHECK(half == 0xCAFEu);
    DUET_CHECK(bus.read8(kArm9, 0x03007FFFu, byte));
    DUET_CHECK(byte == 0xCAu);

    // Same locations in the next 32 KiB mirror.
    std::uint32_t word = 0u;
    DUET_CHECK(bus.read32(kArm9, 0x0300FFFCu, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(bus.read32(kArm9, 0x03017FFCu, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(bus.read8(kArm9, 0x0300FFFFu, byte));
    DUET_CHECK(byte == 0xCAu);

    // The first bytes of the next mirror wrap to the start of the 32 KiB
    // slice, which is untouched.
    DUET_CHECK(bus.read8(kArm9, 0x03008000u, byte));
    DUET_CHECK(byte == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x03008000u, word));
    DUET_CHECK(word == 0u);

    // Last bytes of ARM7 private WRAM.
    DUET_CHECK(bus.write32(kArm7, 0x0380FFFCu, 0x12345678u));
    DUET_CHECK(bus.read32(kArm7, 0x0380FFFCu, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(bus.read32(kArm7, 0x03FFFFFFu - 3u, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(bus.read8(kArm7, 0x0380FFFFu, byte));
    DUET_CHECK(byte == 0x12u);
    DUET_CHECK(bus.read8(kArm7, 0x03FFFFFFu, byte));
    DUET_CHECK(byte == 0x12u);
    // The first byte of the next 64 KiB mirror is a different location.
    DUET_CHECK(bus.read8(kArm7, 0x03810000u, byte));
    DUET_CHECK(byte == 0u);
}

void testUnmappedRegionsFail() {
    MemoryBus bus;
    DUET_CHECK(bus.write32(kArm9, 0x02000000u, 0x13572468u));
    DUET_CHECK(bus.write32(kArm9, 0x03000000u, 0x24681357u));

    struct Hole {
        std::uint32_t address;
        const char* name;
    };
    static const Hole holes[] = {
        {0x00000000u, "ARM7 BIOS / ARM9 ITCM"},
        {0x00003FFCu, "ARM7 BIOS end"},
        {0x01000000u, "unmapped block below main RAM"},
        {0x01FFFFFCu, "last word below main RAM"},
        {0x04000000u, "I/O space (other than WRAMCNT 8-bit)"},
        {0x04800000u, "Wi-Fi registers"},
        {0x05000000u, "palette RAM"},
        {0x06000000u, "VRAM"},
        {0x07000000u, "OAM"},
        {0x08000000u, "GBA slot ROM"},
        {0x0A000000u, "GBA slot RAM"},
        {0x10000000u, "unmapped high address"},
        {0xFFFF0000u, "ARM9 BIOS"},
    };

    for (const Hole& hole : holes) {
        for (CpuModel cpu : {kArm9, kArm7}) {
            std::uint8_t byte = 0x5Au;
            std::uint16_t half = 0x5A5Au;
            std::uint32_t word = 0x5A5A5A5Au;
            DUET_CHECK(!bus.read8(cpu, hole.address, byte));
            DUET_CHECK(byte == 0x5Au);  // Failure leaves the output untouched.
            DUET_CHECK(!bus.read16(cpu, hole.address, half));
            DUET_CHECK(half == 0x5A5Au);
            DUET_CHECK(!bus.read32(cpu, hole.address, word));
            DUET_CHECK(word == 0x5A5A5A5Au);
            DUET_CHECK(!bus.fetch16(cpu, hole.address, half));
            DUET_CHECK(!bus.fetch32(cpu, hole.address, word));
            DUET_CHECK(!bus.write8(cpu, hole.address, 0xFFu));
            DUET_CHECK(!bus.write16(cpu, hole.address, 0xFFFFu));
            DUET_CHECK(!bus.write32(cpu, hole.address, 0xFFFFFFFFu));
        }
    }

    // None of the rejected writes touched the mapped RAM.
    std::uint32_t word = 0u;
    DUET_CHECK(bus.read32(kArm9, 0x02000000u, word));
    DUET_CHECK(word == 0x13572468u);
    DUET_CHECK(bus.read32(kArm9, 0x03000000u, word));
    DUET_CHECK(word == 0x24681357u);
}

void testFreshBusIsZeroedAndIndependent() {
    MemoryBus first;
    MemoryBus second;
    DUET_CHECK(first.write32(kArm9, 0x02000000u, 0xDEADC0DEu));
    DUET_CHECK(first.write32(kArm7, 0x03800000u, 0x0000BEEFu));

    std::uint32_t word = 0xFFFFFFFFu;
    DUET_CHECK(second.read32(kArm9, 0x02000000u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(second.read32(kArm7, 0x03800000u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(second.wramControl() == 0u);
}

void testBiosUploadAndMapping() {
    MemoryBus bus;
    DUET_CHECK(!bus.hasArm7Bios());
    DUET_CHECK(!bus.hasArm9Bios());

    // E-1: with no image loaded, the BIOS regions are unmapped on the owning
    // CPU; accesses fail and leave the output untouched.
    for (CpuModel cpu : {kArm9, kArm7}) {
        const std::uint32_t base = cpu == kArm9 ? 0xFFFF0000u : 0x00000000u;
        std::uint8_t byte = 0x5Au;
        std::uint16_t half = 0x5A5Au;
        std::uint32_t word = 0x5A5A5A5Au;
        DUET_CHECK(!bus.read8(cpu, base, byte));
        DUET_CHECK(byte == 0x5Au);
        DUET_CHECK(!bus.read16(cpu, base, half));
        DUET_CHECK(half == 0x5A5Au);
        DUET_CHECK(!bus.read32(cpu, base, word));
        DUET_CHECK(word == 0x5A5A5A5Au);
        DUET_CHECK(!bus.fetch16(cpu, base, half));
        DUET_CHECK(!bus.fetch32(cpu, base, word));
        DUET_CHECK(!bus.write8(cpu, base, 0u));
        DUET_CHECK(!bus.write16(cpu, base, 0u));
        DUET_CHECK(!bus.write32(cpu, base, 0u));
    }

    std::array<std::uint8_t, MemoryBus::kArm9BiosSize> arm9Image{};
    std::array<std::uint8_t, MemoryBus::kArm7BiosSize> arm7Image{};
    for (std::uint32_t i = 0u; i < arm9Image.size(); ++i) {
        arm9Image[i] = static_cast<std::uint8_t>((i * 3u + 1u) & 0xFFu);
    }
    for (std::uint32_t i = 0u; i < arm7Image.size(); ++i) {
        arm7Image[i] = static_cast<std::uint8_t>((i * 5u + 7u) & 0xFFu);
    }

    // E-2: null pointers and wrong sizes are rejected and leave the bus
    // unchanged.
    DUET_CHECK(!bus.loadArm9Bios(nullptr, MemoryBus::kArm9BiosSize));
    DUET_CHECK(!bus.loadArm9Bios(arm9Image.data(), MemoryBus::kArm9BiosSize - 1u));
    DUET_CHECK(!bus.loadArm9Bios(arm9Image.data(), MemoryBus::kArm9BiosSize + 1u));
    DUET_CHECK(!bus.loadArm9Bios(arm9Image.data(), 0u));
    DUET_CHECK(!bus.hasArm9Bios());
    DUET_CHECK(!bus.loadArm7Bios(nullptr, MemoryBus::kArm7BiosSize));
    DUET_CHECK(!bus.loadArm7Bios(arm7Image.data(), MemoryBus::kArm7BiosSize - 1u));
    DUET_CHECK(!bus.loadArm7Bios(arm7Image.data(), MemoryBus::kArm7BiosSize + 1u));
    DUET_CHECK(!bus.loadArm7Bios(arm7Image.data(), 0u));
    DUET_CHECK(!bus.hasArm7Bios());

    // E-2: exact-size upload succeeds, one CPU at a time.
    DUET_CHECK(bus.loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(bus.hasArm9Bios());
    DUET_CHECK(!bus.hasArm7Bios());

    // Every width at the first and last bytes of the 4 KiB image.
    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0000u, byte));
    DUET_CHECK(byte == arm9Image[0]);
    DUET_CHECK(bus.read16(kArm9, 0xFFFF0000u, half));
    DUET_CHECK(half == static_cast<std::uint16_t>(arm9Image[0] | (arm9Image[1] << 8)));
    DUET_CHECK(bus.fetch32(kArm9, 0xFFFF0000u, word));
    DUET_CHECK(word == (static_cast<std::uint32_t>(arm9Image[0]) |
                        (static_cast<std::uint32_t>(arm9Image[1]) << 8) |
                        (static_cast<std::uint32_t>(arm9Image[2]) << 16) |
                        (static_cast<std::uint32_t>(arm9Image[3]) << 24)));
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0FFFu, byte));
    DUET_CHECK(byte == arm9Image[0xFFF]);
    DUET_CHECK(bus.read16(kArm9, 0xFFFF0FFEu, half));
    DUET_CHECK(half == static_cast<std::uint16_t>(arm9Image[0xFFE] | (arm9Image[0xFFF] << 8)));
    DUET_CHECK(bus.read32(kArm9, 0xFFFF0FFCu, word));
    DUET_CHECK(word == (static_cast<std::uint32_t>(arm9Image[0xFFC]) |
                        (static_cast<std::uint32_t>(arm9Image[0xFFD]) << 8) |
                        (static_cast<std::uint32_t>(arm9Image[0xFFE]) << 16) |
                        (static_cast<std::uint32_t>(arm9Image[0xFFF]) << 24)));

    // E-10: the 4 KiB image is mirrored every 4 KiB across the whole top
    // 64 KiB window (0xFFFF0000-0xFFFFFFFF).
    for (std::uint32_t mirror : {0xFFFF1000u, 0xFFFF2000u, 0xFFFF7FFCu, 0xFFFF8000u,
                                 0xFFFFF000u, 0xFFFFFFFCu}) {
        const std::uint32_t offset = (mirror & 0xFFFu) & ~3u;
        DUET_CHECK(bus.fetch32(kArm9, mirror, word));
        DUET_CHECK(word == (static_cast<std::uint32_t>(arm9Image[offset]) |
                            (static_cast<std::uint32_t>(arm9Image[offset + 1u]) << 8) |
                            (static_cast<std::uint32_t>(arm9Image[offset + 2u]) << 16) |
                            (static_cast<std::uint32_t>(arm9Image[offset + 3u]) << 24)));
        DUET_CHECK(bus.read8(kArm9, mirror + 3u, byte));
        DUET_CHECK(byte == arm9Image[offset + 3u]);
    }

    // Misaligned reads and fetches are rejected before any decode.
    DUET_CHECK(!bus.read16(kArm9, 0xFFFF0001u, half));
    DUET_CHECK(!bus.read32(kArm9, 0xFFFF0002u, word));
    DUET_CHECK(!bus.read32(kArm9, 0xFFFF0FFEu, word));
    DUET_CHECK(!bus.fetch16(kArm9, 0xFFFF0001u, half));
    DUET_CHECK(!bus.fetch32(kArm9, 0xFFFF0002u, word));

    // E-4: the ARM7 sees neither the image nor the callable region, and the
    // ARM9 does not see the ARM7 BIOS region.
    DUET_CHECK(!bus.read8(kArm7, 0xFFFF0000u, byte));
    DUET_CHECK(!bus.read32(kArm7, 0xFFFF0000u, word));
    DUET_CHECK(!bus.fetch32(kArm7, 0xFFFF0000u, word));
    DUET_CHECK(!bus.write32(kArm7, 0xFFFF0000u, 0u));
    DUET_CHECK(!bus.read8(kArm9, 0x00000000u, byte));
    DUET_CHECK(!bus.read32(kArm9, 0x00000000u, word));
    DUET_CHECK(!bus.write32(kArm9, 0x00000000u, 0u));

    // E-3: writes to the loaded ARM9 BIOS (every width, direct and mirrored,
    // and via fetch-adjacent addresses) return true and are ignored.
    DUET_CHECK(bus.write8(kArm9, 0xFFFF0000u, 0xAAu));
    DUET_CHECK(bus.write16(kArm9, 0xFFFF0000u, 0xBBCCu));
    DUET_CHECK(bus.write32(kArm9, 0xFFFF0000u, 0xDDEEFF11u));
    DUET_CHECK(bus.write32(kArm9, 0xFFFF0FFCu, 0xFFFFFFFFu));
    DUET_CHECK(bus.write8(kArm9, 0xFFFF0FFFu, 0x42u));
    DUET_CHECK(bus.write16(kArm9, 0xFFFF0FFEu, 0x4242u));
    DUET_CHECK(bus.write32(kArm9, 0xFFFF8000u, 0x01020304u));
    DUET_CHECK(bus.write8(kArm9, 0xFFFFFFFCu, 0x99u));
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0000u, byte));
    DUET_CHECK(byte == arm9Image[0]);
    DUET_CHECK(bus.read32(kArm9, 0xFFFF0FFCu, word));
    DUET_CHECK(word == (static_cast<std::uint32_t>(arm9Image[0xFFC]) |
                        (static_cast<std::uint32_t>(arm9Image[0xFFD]) << 8) |
                        (static_cast<std::uint32_t>(arm9Image[0xFFE]) << 16) |
                        (static_cast<std::uint32_t>(arm9Image[0xFFF]) << 24)));
    DUET_CHECK(bus.read8(kArm9, 0xFFFF8000u, byte));
    DUET_CHECK(byte == arm9Image[0]);

    // A rejected re-upload leaves the loaded image intact; a valid one
    // replaces it.
    DUET_CHECK(!bus.loadArm9Bios(arm9Image.data(), 64u));
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0000u, byte));
    DUET_CHECK(byte == arm9Image[0]);
    arm9Image[0] = 0x77u;
    DUET_CHECK(bus.loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0000u, byte));
    DUET_CHECK(byte == 0x77u);

    // E-11: main RAM is independent of BIOS; an ARM7 BIOS upload does not
    // shadow main RAM or change what the ARM9 sees at 0xFFFF0000.
    DUET_CHECK(bus.write32(kArm9, 0x02000000u, 0x12345678u));
    DUET_CHECK(bus.read32(kArm9, 0x02000000u, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0000u, byte));
    DUET_CHECK(byte == 0x77u);

    // ARM7 BIOS: exact 16 KiB image at 0x0, ARM7 only, not mirrored.
    DUET_CHECK(bus.loadArm7Bios(arm7Image.data(), arm7Image.size()));
    DUET_CHECK(bus.hasArm7Bios());
    DUET_CHECK(bus.hasArm9Bios());
    DUET_CHECK(bus.read8(kArm7, 0x00000000u, byte));
    DUET_CHECK(byte == arm7Image[0]);
    DUET_CHECK(bus.fetch32(kArm7, 0x00000000u, word));
    DUET_CHECK(word == (static_cast<std::uint32_t>(arm7Image[0]) |
                        (static_cast<std::uint32_t>(arm7Image[1]) << 8) |
                        (static_cast<std::uint32_t>(arm7Image[2]) << 16) |
                        (static_cast<std::uint32_t>(arm7Image[3]) << 24)));
    DUET_CHECK(bus.read16(kArm7, 0x00003FFEu, half));
    DUET_CHECK(half == static_cast<std::uint16_t>(arm7Image[0x3FFE] | (arm7Image[0x3FFF] << 8)));
    DUET_CHECK(bus.fetch32(kArm7, 0x00003FFCu, word));
    DUET_CHECK(word == (static_cast<std::uint32_t>(arm7Image[0x3FFC]) |
                        (static_cast<std::uint32_t>(arm7Image[0x3FFD]) << 8) |
                        (static_cast<std::uint32_t>(arm7Image[0x3FFE]) << 16) |
                        (static_cast<std::uint32_t>(arm7Image[0x3FFF]) << 24)));

    // Not mirrored: the first byte past the 16 KiB image is unmapped.
    DUET_CHECK(!bus.read8(kArm7, 0x00004000u, byte));
    DUET_CHECK(!bus.read16(kArm7, 0x00004000u, half));
    DUET_CHECK(!bus.read32(kArm7, 0x00003FFCu + 4u, word));
    DUET_CHECK(!bus.fetch16(kArm7, 0x00004000u, half));
    DUET_CHECK(!bus.fetch32(kArm7, 0x00004000u, word));
    DUET_CHECK(!bus.write32(kArm7, 0x00004000u, 0u));
    DUET_CHECK(!bus.read8(kArm7, 0x00010000u, byte));

    // Writes to the ARM7 BIOS are accepted and ignored, every width.
    DUET_CHECK(bus.write8(kArm7, 0x00000000u, 0xAAu));
    DUET_CHECK(bus.write16(kArm7, 0x00000000u, 0xBBCCu));
    DUET_CHECK(bus.write32(kArm7, 0x00003FFCu, 0xDDEEFF11u));
    DUET_CHECK(bus.write8(kArm7, 0x00003FFFu, 0x55u));
    DUET_CHECK(bus.read8(kArm7, 0x00000000u, byte));
    DUET_CHECK(byte == arm7Image[0]);
    DUET_CHECK(bus.read32(kArm7, 0x00003FFCu, word));
    DUET_CHECK(word == (static_cast<std::uint32_t>(arm7Image[0x3FFC]) |
                        (static_cast<std::uint32_t>(arm7Image[0x3FFD]) << 8) |
                        (static_cast<std::uint32_t>(arm7Image[0x3FFE]) << 16) |
                        (static_cast<std::uint32_t>(arm7Image[0x3FFF]) << 24)));

    // The ARM7 BIOS sits in front of nothing else: main RAM and the ARM9
    // high BIOS remain intact.
    DUET_CHECK(bus.read32(kArm7, 0x02000000u, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(bus.read8(kArm9, 0xFFFF0000u, byte));
    DUET_CHECK(byte == 0x77u);
}

}  // namespace

int main() {
    testMainRamWidthsAndEndianness();
    testMainRamMirrorsAndFetches();
    testDirectPrimitiveAlignment();
    testWramControlRegister();
    testWramAllocationAndMirrors();
    testSharedWramBoundaries();
    testUnmappedRegionsFail();
    testFreshBusIsZeroedAndIndependent();
    testBiosUploadAndMapping();

    std::printf("memory tests: %d checks, %d failures\n", duet::test::checks,
                duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
