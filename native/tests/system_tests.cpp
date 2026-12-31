#include "duet/system/machine.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <type_traits>
#include <vector>

#include "duet/system/interrupt_controller.h"
#include "duet/system/keypad.h"
#include "duet/system/machine.h"
#include "duet/system/mmio_bus.h"
#include "duet/system/timers.h"
#include "test_support.h"

namespace {

using namespace duet::cpu;
using namespace duet::system;

constexpr CpuModel kArm9 = CpuModel::Arm946eS;
constexpr CpuModel kArm7 = CpuModel::Arm7Tdmi;

constexpr std::uint32_t kTimerBase = 0x04000100u;
constexpr std::uint32_t kKeyInput = 0x04000130u;
constexpr std::uint32_t kKeyCnt = 0x04000132u;
constexpr std::uint32_t kIme = 0x04000208u;
constexpr std::uint32_t kIe = 0x04000210u;
constexpr std::uint32_t kIf = 0x04000214u;
constexpr std::uint32_t kWramCnt = 0x04000247u;

constexpr std::uint32_t kDmaBase = 0x040000B0u;
constexpr std::uint32_t kDmaFillBase = 0x040000E0u;
constexpr std::uint32_t kIpcSync = 0x04000180u;
constexpr std::uint32_t kIpcFifoControl = 0x04000184u;
constexpr std::uint32_t kIpcFifoSend = 0x04000188u;
constexpr std::uint32_t kIpcFifoRecv = 0x04100000u;

constexpr std::uint32_t dmaReg(unsigned channel, std::uint32_t offset) {
    return kDmaBase + channel * 0x0Cu + offset;
}

constexpr std::uint32_t kDmaDestDec = 1u << 21;
constexpr std::uint32_t kDmaDestFixed = 2u << 21;
constexpr std::uint32_t kDmaDestReload = 3u << 21;
constexpr std::uint32_t kDmaSrcDec = 1u << 23;
constexpr std::uint32_t kDmaSrcFixed = 2u << 23;
constexpr std::uint32_t kDmaRepeat = 1u << 25;
constexpr std::uint32_t kDmaUnit32 = 1u << 26;
constexpr std::uint32_t kDmaArm9VBlank = 1u << 27;
constexpr std::uint32_t kDmaArm9HBlank = 2u << 27;
constexpr std::uint32_t kDmaArm9DisplayStart = 3u << 27;
constexpr std::uint32_t kDmaArm9MainMemDisplay = 4u << 27;
constexpr std::uint32_t kDmaArm9DsCart = 5u << 27;
constexpr std::uint32_t kDmaArm9GbaCart = 6u << 27;
constexpr std::uint32_t kDmaArm9Geometry = 7u << 27;
constexpr std::uint32_t kDmaIrq = 1u << 30;
constexpr std::uint32_t kDmaEnable = 1u << 31;
constexpr std::uint32_t kDmaArm7DsCart = 2u << 28;
constexpr std::uint32_t kDmaArm7WirelessOrGba = 3u << 28;

const std::uint32_t kMainCountArm9 = 0x02000000u;
const std::uint32_t kMainCountArm7 = 0x02000004u;

// Machine and SystemBus hold self-referential attachment pointers; moving or
// copying them would leave those pointers targeting the old object.
static_assert(!std::is_copy_constructible<Machine>::value, "Machine must not be copyable");
static_assert(!std::is_copy_assignable<Machine>::value, "Machine must not be copy-assignable");
static_assert(!std::is_move_constructible<Machine>::value, "Machine must not be movable");
static_assert(!std::is_move_assignable<Machine>::value, "Machine must not be move-assignable");
static_assert(!std::is_copy_constructible<SystemBus>::value, "SystemBus must not be copyable");
static_assert(!std::is_copy_assignable<SystemBus>::value, "SystemBus must not be copy-assignable");
static_assert(!std::is_move_constructible<SystemBus>::value, "SystemBus must not be movable");
static_assert(!std::is_move_assignable<SystemBus>::value, "SystemBus must not be move-assignable");

// ---------------------------------------------------------------------------
// Small instruction encoders (independent of the CPU implementation).
// ---------------------------------------------------------------------------

constexpr std::uint32_t armLdrLiteral(std::uint32_t rd, std::uint32_t offset) {
    return 0xE59F0000u | ((rd & 0xFu) << 12) | (offset & 0xFFFu);
}

constexpr std::uint32_t armLdrReg(std::uint32_t rd, std::uint32_t rn) {
    return 0xE5900000u | ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12);
}

constexpr std::uint32_t armStrReg(std::uint32_t rd, std::uint32_t rn) {
    return 0xE5800000u | ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12);
}

constexpr std::uint32_t armStrbReg(std::uint32_t rd, std::uint32_t rn) {
    return 0xE5C00000u | ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12);
}

constexpr std::uint32_t armAddImm(std::uint32_t rd, std::uint32_t rn, std::uint32_t imm) {
    return 0xE2800000u | ((rn & 0xFu) << 16) | ((rd & 0xFu) << 12) | (imm & 0xFFu);
}

constexpr std::uint32_t armB(std::int32_t wordOffsetFromPc8) {
    return 0xEA000000u | (static_cast<std::uint32_t>(wordOffsetFromPc8) & 0x00FFFFFFu);
}

constexpr std::uint32_t armMovImm(std::uint32_t rd, std::uint32_t imm8) {
    return 0xE3A00000u | ((rd & 0xFu) << 12) | (imm8 & 0xFFu);
}

constexpr std::uint32_t armSubsPcLrImm4() {
    return 0xE25EF004u;  // SUBS PC, LR, #4
}

// Builds a BIOS image whose reset vector runs a four-instruction increment
// loop on the 32-bit counter at `counterAddress`.
template <std::size_t Size>
std::vector<std::uint8_t> makeCounterBios(std::uint32_t counterAddress) {
    std::vector<std::uint8_t> image(Size, 0u);
    auto put = [&image](std::uint32_t address, std::uint32_t word) {
        image[address + 0u] = static_cast<std::uint8_t>(word & 0xFFu);
        image[address + 1u] = static_cast<std::uint8_t>((word >> 8) & 0xFFu);
        image[address + 2u] = static_cast<std::uint8_t>((word >> 16) & 0xFFu);
        image[address + 3u] = static_cast<std::uint8_t>((word >> 24) & 0xFFu);
    };
    // 0x00: LDR R0, [PC, #12]  -> literal at 0x14
    // 0x04: LDR R1, [R0]
    // 0x08: ADD R1, R1, #1
    // 0x0C: STR R1, [R0]
    // 0x10: B 0x04 (-5 words from PC+8 = 0x18)
    // 0x14: literal counterAddress
    put(0x00u, armLdrLiteral(0u, 12u));
    put(0x04u, armLdrReg(1u, 0u));
    put(0x08u, armAddImm(1u, 1u, 1u));
    put(0x0Cu, armStrReg(1u, 0u));
    put(0x10u, armB(-5));
    put(0x14u, counterAddress);
    return image;
}

// ARM9 BIOS used for interrupt-entry tests:
//   reset -> branch to 0x40; unmask IRQ; spin at B .
//   IRQ   -> branch to 0x60; write 1<<3 to IF; SUBS PC, LR, #4
struct Arm9IrqBios {
    std::array<std::uint8_t, duet::memory::MemoryBus::kArm9BiosSize> image{};

    Arm9IrqBios() {
        auto put = [this](std::uint32_t address, std::uint32_t word) {
            image[address + 0u] = static_cast<std::uint8_t>(word & 0xFFu);
            image[address + 1u] = static_cast<std::uint8_t>((word >> 8) & 0xFFu);
            image[address + 2u] = static_cast<std::uint8_t>((word >> 16) & 0xFFu);
            image[address + 3u] = static_cast<std::uint8_t>((word >> 24) & 0xFFu);
        };
        put(0x00u, armB(14));  // 0x00 + 8 + 14*4 = 0x40
        put(0x04u, 0u);
        put(0x08u, 0u);
        put(0x0Cu, 0u);
        put(0x10u, 0u);
        put(0x14u, 0u);
        put(0x18u, armB(16));  // 0x18 + 8 + 16*4 = 0x60
        put(0x1Cu, 0u);

        put(0x40u, 0xE321F013u);  // MSR CPSR_c, #0x13 (Supervisor, IRQ unmasked)
        put(0x44u, 0xEAFFFFFEu);  // B .

        put(0x60u, armLdrLiteral(0u, 8u));  // LDR R0, [PC, #8] -> 0x60+8+8 = 0x70
        put(0x64u, armMovImm(1u, 8u));      // MOV R1, #8 (timer 0 bit)
        put(0x68u, armStrReg(1u, 0u));      // STR R1, [R0] (acknowledge IF bit 3)
        put(0x6Cu, armSubsPcLrImm4());      // SUBS PC, LR, #4
        put(0x70u, kIf);
    }
};

// A minimal ARM text that spins in place: B .
std::array<std::uint8_t, duet::memory::MemoryBus::kArm7BiosSize> makeArm7SpinBios() {
    std::array<std::uint8_t, duet::memory::MemoryBus::kArm7BiosSize> image{};
    const std::uint32_t spin = 0xEAFFFFFEu;
    image[0] = static_cast<std::uint8_t>(spin & 0xFFu);
    image[1] = static_cast<std::uint8_t>((spin >> 8) & 0xFFu);
    image[2] = static_cast<std::uint8_t>((spin >> 16) & 0xFFu);
    image[3] = static_cast<std::uint8_t>((spin >> 24) & 0xFFu);
    return image;
}

std::array<std::uint8_t, duet::memory::MemoryBus::kArm9BiosSize> makeArm9SpinBios() {
    std::array<std::uint8_t, duet::memory::MemoryBus::kArm9BiosSize> image{};
    const std::uint32_t spin = 0xEAFFFFFEu;
    image[0] = static_cast<std::uint8_t>(spin & 0xFFu);
    image[1] = static_cast<std::uint8_t>((spin >> 8) & 0xFFu);
    image[2] = static_cast<std::uint8_t>((spin >> 16) & 0xFFu);
    image[3] = static_cast<std::uint8_t>((spin >> 24) & 0xFFu);
    return image;
}

// ---------------------------------------------------------------------------
// Scheduler and master clock
// ---------------------------------------------------------------------------

void testSchedulerCadenceAndChunking() {
    auto arm9Image = makeCounterBios<duet::memory::MemoryBus::kArm9BiosSize>(kMainCountArm9);
    auto arm7Image = makeCounterBios<duet::memory::MemoryBus::kArm7BiosSize>(kMainCountArm7);

    Machine a;
    DUET_CHECK(a.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(a.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));

    Machine b;
    DUET_CHECK(b.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(b.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));

    DUET_CHECK(a.masterCycles() == 0u);
    DUET_CHECK(a.arm9().pc() == 0xFFFF0000u);
    DUET_CHECK(a.arm7().pc() == 0x00000000u);

    // A: one master tick at a time. B: the same total in varied chunks.
    for (int i = 0; i < 12; ++i) {
        a.stepMasterCycle();
    }
    b.runMasterCycles(3u);
    b.runMasterCycles(0u);
    b.runMasterCycles(4u);
    b.runMasterCycles(5u);

    DUET_CHECK(a.masterCycles() == 12u);
    DUET_CHECK(b.masterCycles() == 12u);

    std::uint32_t a9 = 0u;
    std::uint32_t a7 = 0u;
    std::uint32_t b9 = 0u;
    std::uint32_t b7 = 0u;
    DUET_CHECK(a.bus().read32(kArm9, kMainCountArm9, a9));
    DUET_CHECK(a.bus().read32(kArm9, kMainCountArm7, a7));
    DUET_CHECK(b.bus().read32(kArm9, kMainCountArm9, b9));
    DUET_CHECK(b.bus().read32(kArm7, kMainCountArm7, b7));

    // 24 ARM9 instruction slots: 1 setup + 5 full 4-instruction loop bodies
    // + 3 instructions (LDR, ADD, STR) of the next body = 6 increments.
    DUET_CHECK(a9 == 6u);
    // 12 ARM7 instruction slots: 1 setup + 2 full loop bodies + 3 = 3.
    DUET_CHECK(a7 == 3u);

    DUET_CHECK(a9 == b9);
    DUET_CHECK(a7 == b7);
    DUET_CHECK(a.arm9().pc() == b.arm9().pc());
    DUET_CHECK(a.arm7().pc() == b.arm7().pc());
    DUET_CHECK(a.arm9().cpsr() == b.arm9().cpsr());
    DUET_CHECK(a.arm7().cpsr() == b.arm7().cpsr());
    DUET_CHECK(a.arm9().reg(1u) == b.arm9().reg(1u));
    DUET_CHECK(a.arm7().reg(1u) == b.arm7().reg(1u));

    // The fixed 2:1 cadence: after 1 tick, ARM9 has run 2 slots and ARM7 1.
    Machine c;
    DUET_CHECK(c.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(c.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));
    c.stepMasterCycle();
    // ARM9: LDR R0 (0xFFFF0000), LDR R1 (0xFFFF0004) -> PC 0xFFFF0008, counter 0.
    DUET_CHECK(c.arm9().pc() == 0xFFFF0008u);
    // ARM7: LDR R0 (0x0) -> PC 0x4, counter 0.
    DUET_CHECK(c.arm7().pc() == 0x00000004u);
    c.stepMasterCycle();
    // ARM9: ADD, STR -> PC 0xFFFF0010, counter 1. ARM7: LDR R1 -> PC 0x8.
    DUET_CHECK(c.arm9().pc() == 0xFFFF0010u);
    DUET_CHECK(c.arm7().pc() == 0x00000008u);
    std::uint32_t count = 0u;
    DUET_CHECK(c.bus().read32(kArm9, kMainCountArm9, count));
    DUET_CHECK(count == 1u);

    // Long mixed-chunk determinism with timers and hand-entered IRQs.
    Machine d;
    Machine e;
    for (Machine* m : {&d, &e}) {
        DUET_CHECK(m->memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
        DUET_CHECK(m->memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));
        DUET_CHECK(m->bus().write16(kArm9, kTimerBase, 0xFFF8u));  // period 8
        DUET_CHECK(m->bus().write16(kArm9, kTimerBase + 2u, 0x00C0u));
        DUET_CHECK(m->bus().write16(kArm7, kTimerBase + 4u, 0xFFE0u));  // period 32
        DUET_CHECK(m->bus().write16(kArm7, kTimerBase + 6u, 0x0080u));  // IRQ off
    }
    const std::uint64_t total = 12345u;
    d.runMasterCycles(total);
    const std::uint64_t chunks[] = {1u, 2u, 7u, 64u, 999u, 4096u};
    std::uint64_t done = 0u;
    for (std::uint64_t chunk : chunks) {
        e.runMasterCycles(chunk);
        done += chunk;
    }
    e.runMasterCycles(total - done);

    DUET_CHECK(d.masterCycles() == total);
    DUET_CHECK(e.masterCycles() == total);
    DUET_CHECK(d.arm9().pc() == e.arm9().pc());
    DUET_CHECK(d.arm7().pc() == e.arm7().pc());
    DUET_CHECK(d.arm9Interrupts().pending() == e.arm9Interrupts().pending());
    DUET_CHECK(d.arm7Interrupts().pending() == e.arm7Interrupts().pending());
    DUET_CHECK(d.arm9Timers().counter(0u) == e.arm9Timers().counter(0u));
    DUET_CHECK(d.arm7Timers().counter(1u) == e.arm7Timers().counter(1u));
    // Explicit final state after 12345 master ticks (chunking-independent):
    // ARM9 timer 0: reload 0xFFF8, period 8; 12345 = 1543 * 8 + 1, so the
    // final counter is 0xFFF8 + 1 = 0xFFF9.
    DUET_CHECK(d.arm9Timers().counter(0u) == 0xFFF9u);
    // ARM7 timer 1: reload 0xFFE0, period 32; 12345 = 385 * 32 + 25, so the
    // final counter is 0xFFE0 + 25 = 0xFFF9.
    DUET_CHECK(d.arm7Timers().counter(1u) == 0xFFF9u);
    // Only ARM9 timer 0 has IRQ enabled, so only ARM9 IF bit 3 is pending.
    DUET_CHECK(d.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(d.arm7Interrupts().pending() == 0u);
}

void testTimersRunAlongsideCpuExecution() {
    auto arm9Image = makeCounterBios<duet::memory::MemoryBus::kArm9BiosSize>(kMainCountArm9);
    auto arm7Image = makeCounterBios<duet::memory::MemoryBus::kArm7BiosSize>(kMainCountArm7);

    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(m.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));

    // Start both timer 0 banks through the guest bus before running.
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase, 0xFFF6u));  // period 10
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x00C0u));
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase, 0xFFFBu));  // period 5
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase + 2u, 0x00C0u));

    m.runMasterCycles(12u);

    // ARM9 counter: reload 0xFFF6 -> overflow at tick 10 -> 2 increments = 0xFFF8.
    DUET_CHECK(m.arm9Timers().counter(0u) == 0xFFF8u);
    // ARM7 counter: reload 0xFFFB -> overflows at ticks 5 and 10 -> 2 increments = 0xFFFD.
    DUET_CHECK(m.arm7Timers().counter(0u) == 0xFFFDu);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 3));

    // CPU loops still made progress: counts are independent of timer work.
    std::uint32_t count9 = 0u;
    std::uint32_t count7 = 0u;
    DUET_CHECK(m.bus().read32(kArm9, kMainCountArm9, count9));
    DUET_CHECK(m.bus().read32(kArm7, kMainCountArm7, count7));
    DUET_CHECK(count9 == 6u);
    DUET_CHECK(count7 == 3u);

    // Reads through the bus return the current counter; control round-trips.
    std::uint16_t value = 0u;
    DUET_CHECK(m.bus().read16(kArm9, kTimerBase, value));
    DUET_CHECK(value == 0xFFF8u);
    DUET_CHECK(m.bus().read16(kArm9, kTimerBase + 2u, value));
    DUET_CHECK(value == 0x00C0u);
    std::uint32_t word = 0u;
    DUET_CHECK(m.bus().read32(kArm9, kTimerBase, word));
    DUET_CHECK(word == (0x00C0u << 16 | 0xFFF8u));
}

// ---------------------------------------------------------------------------
// MMIO table
// ---------------------------------------------------------------------------

void testMmioTableValidationAndOwnership() {
    MmioBus bus;

    struct Context {
        std::uint32_t value = 0u;
    };
    Context arm9Context;
    Context arm7Context;
    auto readValue = [](const void* context, std::uint32_t& value) {
        value = static_cast<const Context*>(context)->value;
    };
    auto writeValue = [](void* context, std::uint32_t value) {
        static_cast<Context*>(context)->value = value;
    };

    // Misaligned, empty CPU mask, unknown CPU bits, missing handlers, and
    // neither-direction entries are rejected.
    MmioRegister bad;
    bad.address = 0x10000002u;
    bad.width = MmioWidth::Word;
    bad.cpus = kCpuArm9;
    bad.readable = true;
    bad.read = readValue;
    bad.context = &arm9Context;
    DUET_CHECK(!bus.add(bad));

    bad = MmioRegister{};
    bad.address = 0x10000000u;
    bad.width = MmioWidth::Word;
    bad.cpus = 0u;
    bad.readable = true;
    bad.read = readValue;
    DUET_CHECK(!bus.add(bad));

    bad.cpus = 0x80u;
    DUET_CHECK(!bus.add(bad));

    bad.cpus = kCpuArm9;
    bad.read = nullptr;
    DUET_CHECK(!bus.add(bad));

    bad.readable = false;
    bad.writable = false;
    DUET_CHECK(!bus.add(bad));

    bad.writable = true;
    bad.write = nullptr;
    DUET_CHECK(!bus.add(bad));

    // A read-only entry rejects writes without touching state; a write-only
    // entry rejects reads without touching the output.
    MmioRegister ro;
    ro.address = 0x10000000u;
    ro.width = MmioWidth::Word;
    ro.cpus = kCpuArm9;
    ro.readable = true;
    ro.read = readValue;
    ro.context = &arm9Context;
    DUET_CHECK(bus.add(ro));

    arm9Context.value = 0x12345678u;
    std::uint32_t value = 0xAAAAAAAAu;
    DUET_CHECK(!bus.read(0x10000000u, MmioWidth::Word, kArm7, value));
    DUET_CHECK(value == 0xAAAAAAAAu);
    DUET_CHECK(!bus.write(0x10000000u, MmioWidth::Word, kArm9, 0u));
    DUET_CHECK(arm9Context.value == 0x12345678u);
    DUET_CHECK(!bus.read(0x10000000u, MmioWidth::Halfword, kArm9, value));
    DUET_CHECK(value == 0xAAAAAAAAu);  // failed read leaves output untouched
    DUET_CHECK(bus.read(0x10000000u, MmioWidth::Word, kArm9, value));
    DUET_CHECK(value == 0x12345678u);

    // Same address and width may be registered for the other CPU only.
    MmioRegister arm7Only = ro;
    arm7Only.cpus = kCpuArm7;
    arm7Only.context = &arm7Context;
    DUET_CHECK(bus.add(arm7Only));
    arm7Context.value = 0xCAFEBABEu;
    DUET_CHECK(bus.read(0x10000000u, MmioWidth::Word, kArm9, value));
    DUET_CHECK(value == 0x12345678u);
    DUET_CHECK(bus.read(0x10000000u, MmioWidth::Word, kArm7, value));
    DUET_CHECK(value == 0xCAFEBABEu);

    // Overlapping CPU ownership at the same address and width is rejected.
    DUET_CHECK(!bus.add(ro));

    // Handlers see a value masked to the entry width and reads are masked.
    MmioRegister byteReg;
    byteReg.address = 0x10000010u;
    byteReg.width = MmioWidth::Byte;
    byteReg.cpus = kCpuBoth;
    byteReg.readable = true;
    byteReg.writable = true;
    byteReg.read = readValue;
    byteReg.write = writeValue;
    byteReg.context = &arm9Context;
    DUET_CHECK(bus.add(byteReg));
    DUET_CHECK(bus.write(0x10000010u, MmioWidth::Byte, kArm9, 0xFFFFFFABu));
    DUET_CHECK(arm9Context.value == 0xABu);
    arm9Context.value = 0xFFFFFF5Au;
    DUET_CHECK(bus.read(0x10000010u, MmioWidth::Byte, kArm7, value));
    DUET_CHECK(value == 0x5Au);

    // A 32-bit entry and 8-bit entries can share a base address: lookup is
    // by exact (address, width), never by range overlap.
    MmioRegister wordReg;
    wordReg.address = 0x10000010u;
    wordReg.width = MmioWidth::Word;
    wordReg.cpus = kCpuBoth;
    wordReg.readable = true;
    wordReg.read = readValue;
    wordReg.context = &arm9Context;
    DUET_CHECK(bus.add(wordReg));
    arm9Context.value = 0x11223344u;
    DUET_CHECK(bus.read(0x10000010u, MmioWidth::Byte, kArm9, value));
    DUET_CHECK(value == 0x44u);
    DUET_CHECK(bus.read(0x10000010u, MmioWidth::Word, kArm9, value));
    DUET_CHECK(value == 0x11223344u);
}

void testMmioAccessRulesThroughSystemBus() {
    Machine m;

    // IME: 16-bit and 32-bit accepted on both CPUs; 8-bit rejected and
    // changes nothing. Upper bits read zero and are ignored on write.
    DUET_CHECK(m.bus().write16(kArm9, kIme, 0xFFFFu));
    DUET_CHECK(m.arm9Interrupts().ime());
    std::uint32_t value = 0xAAAAAAAAu;
    DUET_CHECK(m.bus().read32(kArm9, kIme, value));
    DUET_CHECK(value == 1u);
    std::uint16_t halfValue = 0u;
    DUET_CHECK(m.bus().read16(kArm9, kIme, halfValue));
    DUET_CHECK(halfValue == 1u);
    DUET_CHECK(!m.bus().write8(kArm9, kIme, 0u));
    DUET_CHECK(m.arm9Interrupts().ime());
    std::uint8_t byte = 0x5Au;
    DUET_CHECK(!m.bus().read8(kArm9, kIme, byte));
    DUET_CHECK(byte == 0x5Au);
    DUET_CHECK(m.bus().write32(kArm9, kIme, 0u));
    DUET_CHECK(!m.arm9Interrupts().ime());

    // ARM7 IME is a separate register.
    DUET_CHECK(m.bus().write32(kArm7, kIme, 1u));
    DUET_CHECK(m.arm7Interrupts().ime());
    DUET_CHECK(!m.arm9Interrupts().ime());

    // IE/IF are 32-bit only on both CPUs.
    std::uint16_t half = 0xBEEFu;
    DUET_CHECK(!m.bus().read16(kArm9, kIe, half));
    DUET_CHECK(half == 0xBEEFu);
    DUET_CHECK(!m.bus().write16(kArm9, kIe, 0xFFFFu));
    DUET_CHECK(m.arm9Interrupts().ie() == 0u);
    DUET_CHECK(!m.bus().write8(kArm9, kIf, 0xFFu));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.bus().write32(kArm9, kIe, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().read32(kArm9, kIe, value));
    DUET_CHECK(value == InterruptController::kArm9ImplementedBits);
    DUET_CHECK(m.bus().write32(kArm7, kIe, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().read32(kArm7, kIe, value));
    DUET_CHECK(value == InterruptController::kArm7ImplementedBits);

    // IME handler on ARM7 does not alias ARM9.
    DUET_CHECK(m.arm9Interrupts().ie() == InterruptController::kArm9ImplementedBits);

    // Timer widths: 16-bit L/H and 32-bit combined word. 8-bit accesses are
    // rejected at both lanes and leave state untouched.
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase, 0x1234u));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x0040u));
    std::uint8_t byteValue = 0x77u;
    DUET_CHECK(!m.bus().read8(kArm9, kTimerBase, byteValue));
    DUET_CHECK(byteValue == 0x77u);
    DUET_CHECK(!m.bus().write8(kArm9, kTimerBase, 0xAAu));
    DUET_CHECK(!m.bus().write8(kArm9, kTimerBase + 2u, 0xAAu));
    DUET_CHECK(m.arm9Timers().reload(0u) == 0x1234u);
    DUET_CHECK(m.arm9Timers().control(0u) == 0x0040u);
    // Misaligned / non-matching widths fall through to the memory bus, which
    // also rejects the I/O range.
    DUET_CHECK(!m.bus().read16(kArm9, kTimerBase + 1u, half));
    DUET_CHECK(!m.bus().write32(kArm9, kTimerBase + 2u, 0x00C00000u));
    DUET_CHECK(m.arm9Timers().control(0u) == 0x0040u);

    // 32-bit timer write sets L and H atomically and, starting the timer,
    // copies the new reload into the counter.
    DUET_CHECK(m.bus().write32(kArm9, kTimerBase, 0x00C00005u));
    DUET_CHECK(m.arm9Timers().reload(0u) == 5u);
    DUET_CHECK(m.arm9Timers().counter(0u) == 5u);
    DUET_CHECK(m.arm9Timers().control(0u) == 0x00C0u);
    DUET_CHECK(m.arm9Timers().running(0u));
    DUET_CHECK(m.bus().read32(kArm9, kTimerBase, value));
    DUET_CHECK(value == 0x00C00005u);

    // A failed 32-bit write at the H lane address must not touch either
    // timer's lanes.
    DUET_CHECK(!m.bus().write32(kArm9, kTimerBase + 2u, 0xDEADBEEFu));
    DUET_CHECK(m.arm9Timers().reload(0u) == 5u);
    DUET_CHECK(m.arm9Timers().control(0u) == 0x00C0u);

    // Timer and interrupt registers are private per CPU at the same address.
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase, 0x4321u));
    DUET_CHECK(m.arm7Timers().reload(0u) == 0x4321u);
    DUET_CHECK(m.arm9Timers().reload(0u) == 5u);

    // Keypad widths: 16-bit only. KEYINPUT writes are accepted and ignored.
    DUET_CHECK(m.bus().read16(kArm9, kKeyInput, half));
    DUET_CHECK(half == 0x03FFu);
    DUET_CHECK(m.bus().write16(kArm9, kKeyInput, 0x0000u));
    DUET_CHECK(m.bus().read16(kArm7, kKeyInput, half));
    DUET_CHECK(half == 0x03FFu);
    DUET_CHECK(!m.bus().read8(kArm9, kKeyInput, byteValue));
    DUET_CHECK(byteValue == 0x77u);
    DUET_CHECK(!m.bus().read32(kArm9, kKeyInput, value));
    DUET_CHECK(!m.bus().write32(kArm9, kKeyInput, 0u));
    DUET_CHECK(!m.bus().write8(kArm9, kKeyCnt, 0xFFu));
    DUET_CHECK(!m.bus().read16(kArm9, kKeyCnt + 1u, half));
    DUET_CHECK(m.bus().write16(kArm9, kKeyCnt, 0xFFFFu));
    DUET_CHECK(m.bus().read16(kArm9, kKeyCnt, half));
    DUET_CHECK(half == 0xC3FFu);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.bus().read16(kArm7, kKeyCnt, half));
    DUET_CHECK(half == 0u);

    // Unmapped gaps and registers that belong to other milestones or to DSi
    // mode are rejected on both CPUs, leaving sentinels untouched.
    const std::uint32_t gaps[] = {
        0x04000140u,
        0x0400020Cu,  // before IME
        0x04000218u,  // IE2 would be DSi7-only; not on original DS
        0x0400021Cu,  // IF2 would be DSi7-only
    };
    for (std::uint32_t address : gaps) {
        for (CpuModel cpu : {kArm9, kArm7}) {
            value = 0xA5A5A5A5u;
            DUET_CHECK(!m.bus().read32(cpu, address, value));
            DUET_CHECK(value == 0xA5A5A5A5u);
            DUET_CHECK(!m.bus().write32(cpu, address, 0x12345678u));
            half = 0xBEEFu;
            DUET_CHECK(!m.bus().read16(cpu, address, half));
            DUET_CHECK(half == 0xBEEFu);
            DUET_CHECK(!m.bus().write16(cpu, address, 0x1234u));
        }
    }

    // Failed MMIO read through the 16-bit path leaves the output untouched.
    half = 0x1111u;
    DUET_CHECK(!m.bus().read16(kArm9, kIe, half));
    DUET_CHECK(half == 0x1111u);
}

void testSystemBusMemoryFallbackAndWramCnt() {
    Machine m;

    // Main RAM and WRAM work through the system bus.
    DUET_CHECK(m.bus().write32(kArm9, 0x02000000u, 0x11223344u));
    std::uint32_t value = 0u;
    DUET_CHECK(m.bus().read32(kArm7, 0x02000000u, value));
    DUET_CHECK(value == 0x11223344u);

    // WRAMCNT is still ARM9-only 8-bit and passes through the MMIO layer.
    std::uint8_t byte = 0x55u;
    DUET_CHECK(!m.bus().read8(kArm7, kWramCnt, byte));
    DUET_CHECK(byte == 0x55u);
    DUET_CHECK(!m.bus().write8(kArm7, kWramCnt, 1u));
    DUET_CHECK(m.memory().wramControl() == 0u);

    DUET_CHECK(m.bus().write8(kArm9, kWramCnt, 1u));
    DUET_CHECK(m.memory().wramControl() == 1u);
    DUET_CHECK(m.bus().read8(kArm9, kWramCnt, byte));
    DUET_CHECK(byte == 1u);
    std::uint16_t halfWram = 0x1234u;
    DUET_CHECK(!m.bus().read16(kArm9, kWramCnt, halfWram));
    DUET_CHECK(halfWram == 0x1234u);

    // WRAMCNT=1: ARM9 gets the upper 16 KiB bank, ARM7 the lower bank.
    DUET_CHECK(m.bus().write8(kArm9, 0x03000000u, 0xAAu));
    DUET_CHECK(m.bus().write8(kArm7, 0x03000000u, 0x55u));
    DUET_CHECK(m.bus().read8(kArm9, 0x03000000u, byte));
    DUET_CHECK(byte == 0xAAu);
    DUET_CHECK(m.bus().read8(kArm7, 0x03000000u, byte));
    DUET_CHECK(byte == 0x55u);

    // 0xFE is masked to bits 1:0 = 2; remaining bits ignored.
    DUET_CHECK(m.bus().write8(kArm9, kWramCnt, 0xFEu));
    DUET_CHECK(m.memory().wramControl() == 2u);
    DUET_CHECK(m.bus().read8(kArm9, kWramCnt, byte));
    DUET_CHECK(byte == 2u);

    // 0x04000000 and 0x04000004 are display controller registers, not
    // interrupt-controller registers. DISP3DCNT at 0x04000060 is a 16-bit
    // ARM9-only 3D display-control stub: control bits are stored, status bits
    // 12-13 always read zero, and wide/ARM7 accesses remain unmapped.
    std::uint16_t disp3d = 0xFFFFu;
    DUET_CHECK(m.bus().read16(kArm9, 0x04000060u, disp3d));
    DUET_CHECK(disp3d == 0u);
    DUET_CHECK(m.bus().write16(kArm9, 0x04000060u, 0xFFFFu));
    DUET_CHECK(m.bus().read16(kArm9, 0x04000060u, disp3d));
    DUET_CHECK(disp3d == 0x4FFFu);
    DUET_CHECK(!m.bus().read16(kArm7, 0x04000060u, disp3d));
    DUET_CHECK(!m.bus().read32(kArm9, 0x04000060u, value));
    DUET_CHECK(!m.bus().read32(kArm7, 0x04000062u, value));
    DUET_CHECK(!m.bus().write32(kArm9, 0x04000060u, 0xFFFFFFFFu));
}

// ---------------------------------------------------------------------------
// Interrupt controller
// ---------------------------------------------------------------------------

void testInterruptMaskingAndWriteOneToClear() {
    Machine m;
    InterruptController& irq9 = m.arm9Interrupts();
    InterruptController& irq7 = m.arm7Interrupts();

    DUET_CHECK(irq9.cpu() == kArm9);
    DUET_CHECK(irq7.cpu() == kArm7);
    DUET_CHECK(irq9.implementedBits() == 0x003F3F7Fu);
    DUET_CHECK(irq7.implementedBits() == 0x01DF3FFFu);
    DUET_CHECK(irq9.ie() == 0u && irq9.pending() == 0u && !irq9.ime());
    DUET_CHECK(!irq9.line() && !irq7.line());

    // IF cannot be set by writing; only W1C.
    DUET_CHECK(m.bus().write32(kArm9, kIf, 0xFFFFFFFFu));
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 0u));
    DUET_CHECK(irq9.pending() == 0u);

    // Sources implemented on this CPU become pending; unimplemented ones do
    // not.
    irq9.raise(0xFFFFFFFFu);
    DUET_CHECK(irq9.pending() == 0x003F3F7Fu);
    DUET_CHECK((irq9.pending() & (1u << 7)) == 0u);   // ARM7 SIO/RTC only
    DUET_CHECK((irq9.pending() & (1u << 21)) != 0u);  // ARM9 geometry FIFO
    DUET_CHECK(m.bus().write32(kArm9, kIf, 0xFFFFFFFFu));
    DUET_CHECK(irq9.pending() == 0u);

    irq7.raise(0xFFFFFFFFu);
    DUET_CHECK(irq7.pending() == 0x01DF3FFFu);
    DUET_CHECK((irq7.pending() & (1u << 7)) != 0u);
    DUET_CHECK((irq7.pending() & (1u << 21)) == 0u);
    DUET_CHECK((irq7.pending() & (1u << 24)) != 0u);
    irq7.acknowledge(0xFFFFFFFFu);
    DUET_CHECK(irq7.pending() == 0u);

    // W1C: writing 1 clears only those bits, writing 0 changes nothing, and
    // clearing one bit leaves the others pending.
    irq9.raise((1u << 3) | (1u << 5) | (1u << 12));
    DUET_CHECK(irq9.pending() == 0x1028u);
    std::uint32_t value = 0u;
    DUET_CHECK(m.bus().read32(kArm9, kIf, value));
    DUET_CHECK(value == 0x1028u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 0u));
    DUET_CHECK(irq9.pending() == 0x1028u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 3));
    DUET_CHECK(irq9.pending() == 0x1020u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 4));  // not pending
    DUET_CHECK(irq9.pending() == 0x1020u);

    // Line = IME && (IE & IF). IE and IME changes update the CPU line at once.
    irq9.setIme(true);
    DUET_CHECK(!irq9.line());
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 4));
    DUET_CHECK(!irq9.line());
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 5));
    DUET_CHECK(irq9.line());
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(!m.arm9().fiqLine());  // DS peripherals never drive FIQ
    DUET_CHECK(!m.arm7().irqLine());

    // Deassert when IE drops the bit, without touching IF.
    DUET_CHECK(m.bus().write32(kArm9, kIe, 0u));
    DUET_CHECK(!irq9.line());
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(irq9.pending() == 0x1020u);

    // Pending survives IME toggles; line follows immediately.
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 5));
    DUET_CHECK(m.bus().write32(kArm9, kIme, 0u));
    DUET_CHECK(!irq9.line());
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(irq9.pending() == 0x1020u);
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));
    DUET_CHECK(irq9.line());
    DUET_CHECK(m.arm9().irqLine());

    // Acknowledge the enabled source: line drops.
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 5));
    DUET_CHECK(irq9.pending() == (1u << 12));
    DUET_CHECK(!irq9.line());
    DUET_CHECK(!m.arm9().irqLine());

    // Per-CPU separation: ARM7 pending/sources never touch ARM9's line.
    irq7.setIme(true);
    irq7.setIe(1u << 4);
    irq7.raise(1u << 4);
    DUET_CHECK(irq7.line());
    DUET_CHECK(m.arm7().irqLine());
    DUET_CHECK(!irq9.line());
    DUET_CHECK(!m.arm9().irqLine());
    irq7.acknowledge(1u << 4);
    DUET_CHECK(!m.arm7().irqLine());

    // 16/8-bit access to IE/IF is rejected and does not mutate.
    std::uint16_t half = 0u;
    DUET_CHECK(!m.bus().read16(kArm9, kIf, half));
    DUET_CHECK(!m.bus().write16(kArm9, kIf, 0xFFFFu));
    DUET_CHECK(irq9.pending() == (1u << 12));
    DUET_CHECK(m.bus().write32(kArm7, kIme, 0u));
    irq9.setIme(false);

    // Reattaching a controller to another CPU drops the old CPU's line.
    InterruptController reattach(kArm9);
    Cpu cpuA(kArm9);
    Cpu cpuB(kArm9);
    reattach.attach(&cpuA);
    reattach.setIme(true);
    reattach.setIe(1u << 5);
    reattach.raise(1u << 5);
    DUET_CHECK(cpuA.irqLine());
    reattach.attach(&cpuB);
    DUET_CHECK(!cpuA.irqLine());
    DUET_CHECK(cpuB.irqLine());
    reattach.acknowledge(1u << 5);
    DUET_CHECK(!cpuB.irqLine());
}

void testIrqEntryAtInstructionBoundaryAndHandlerAck() {
    Arm9IrqBios bios;
    const auto arm7Image = makeArm7SpinBios();

    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(bios.image.data(), bios.image.size()));
    DUET_CHECK(m.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));

    // Timer 0: reload 0xFFFE, prescaler 1, IRQ enabled, started. Period is
    // 0x10000 - 0xFFFE = 2 ticks: the counter goes 0xFFFE -> 0xFFFF on tick 1
    // and overflows on ticks 2, 4, 6, ...
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase, 0xFFFEu));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x00C0u));
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 3));
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));

    // The reset vector branches to 0x40; the first slot executes the branch.
    DUET_CHECK(m.arm9().pc() == 0xFFFF0000u);
    const std::uint32_t oldCpsr = m.arm9().cpsr();
    DUET_CHECK((oldCpsr & kCpsrI) != 0u);  // IRQ masked at reset

    // Tick 1: timers tick (no overflow: counter 0xFFFE -> 0xFFFF), ARM9 executes B to
    // 0x40, ARM7 spins, ARM9 executes MSR CPSR_c, #0x13 (unmasks IRQ). The
    // IRQ flag is still clear after the tick, and the next ARM9 slot is the
    // spin instruction.
    m.stepMasterCycle();
    DUET_CHECK(m.arm9().pc() == 0xFFFF0044u);
    DUET_CHECK((m.arm9().cpsr() & kCpsrI) == 0u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(!m.arm9().irqLine());

    // Tick 2: timer 0 overflows at the start of the tick (period 2: overflow
    // on ticks 2, 4, 6, ...), raising IF bit 3 and asserting the ARM9 IRQ
    // line. The IRQ line is sampled at the start of each slot, so ARM9's
    // first slot enters the exception at the 0x44 boundary: PC becomes the
    // high IRQ vector 0xFFFF0018 and LR_irq = 0xFFFF0044 + 4. The second slot
    // executes the vector branch at 0xFFFF0018 to 0xFFFF0060.
    m.stepMasterCycle();
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Irq);
    DUET_CHECK(m.arm9().pc() == 0xFFFF0060u);
    DUET_CHECK((m.arm9().cpsr() & kCpsrI) != 0u);
    DUET_CHECK(m.arm9().reg(14u) == 0xFFFF0048u);

    // Tick 3: no timer overflow (counter 0xFFFE -> 0xFFFF), but IRQ is masked inside the
    // handler. ARM9 runs two handler slots: LDR R0 (IF address) -> PC
    // 0xFFFF0064, then MOV R1, #8 -> PC 0xFFFF0068. IF stays pending.
    m.stepMasterCycle();
    DUET_CHECK(m.arm9().pc() == 0xFFFF0068u);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));

    // Tick 4: timer overflows again at the start and sets IF bit 3. The first
    // handler slot stores 1<<3 to IF (clearing pending and deasserting the
    // CPU line); the second slot SUBS PC, LR, #4 returns to 0xFFFF0044 in
    // Supervisor mode with IRQ unmasked.
    m.stepMasterCycle();
    DUET_CHECK(m.arm9().pc() == 0xFFFF0044u);
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
    DUET_CHECK((m.arm9().cpsr() & kCpsrI) == 0u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(!m.arm9().irqLine());

    // Tick 5: no overflow, so the CPU stays in the spin loop at 0x44.
    m.stepMasterCycle();
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm9().pc() == 0xFFFF0044u);

    // Tick 6: timer overflows again -> IRQ entry at the 0x44 boundary once
    // more; the second slot branches to the handler at 0xFFFF0060.
    m.stepMasterCycle();
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Irq);
    DUET_CHECK(m.arm9().pc() == 0xFFFF0060u);
    DUET_CHECK(m.arm9().reg(14u) == 0xFFFF0048u);

    // Stop the timer; let the handler finish and return. No further entries.
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x0000u));
    m.runMasterCycles(4u);
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm9().pc() == 0xFFFF0044u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(!m.arm9().irqLine());
}

void testIrqMaskedByCpsrAndImeToggle() {
    auto arm9Image = makeCounterBios<duet::memory::MemoryBus::kArm9BiosSize>(kMainCountArm9);
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    // ARM9 stays in reset state with CPSR.I set for the whole test.
    m.arm9Interrupts().setIe(1u << 3);
    m.arm9Interrupts().setIme(true);
    m.arm9Interrupts().raise(1u << 3);
    DUET_CHECK(m.arm9Interrupts().line());
    DUET_CHECK(m.arm9().irqLine());
    const std::uint32_t startPc = m.arm9().pc();
    m.runMasterCycles(4u);
    // Line remains high but CPSR.I masks it: no exception entry, PC moves
    // through normal code (setup + loop instructions).
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm9().pc() != startPc);
    DUET_CHECK(m.arm9().pc() != 0xFFFF0018u);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));

    // Toggling IME off deasserts the CPU line without losing the pending bit.
    m.arm9Interrupts().setIme(false);
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    m.arm9Interrupts().setIme(true);
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
}

// ---------------------------------------------------------------------------
// Timers
// ---------------------------------------------------------------------------

void testTimerPrescalersExact() {
    const std::uint32_t divisors[4] = {1u, 64u, 256u, 1024u};
    for (unsigned prescaler = 0u; prescaler < 4u; ++prescaler) {
        const std::uint32_t d = divisors[prescaler];

        // Reload 0xFFFE: period is 2 increments, so the first overflow is at
        // 2 * D ticks.
        {
            TimerBank bank;
            InterruptController irq(kArm9);
            bank.attach(&irq);
            bank.writeReload(0u, 0xFFFEu);
            bank.writeControl(0u, static_cast<std::uint16_t>(0x00C0u | prescaler));
            DUET_CHECK(bank.counter(0u) == 0xFFFEu);
            bank.tick(2u * d - 1u);
            DUET_CHECK(bank.counter(0u) == 0xFFFFu);
            DUET_CHECK(irq.pending() == 0u);
            bank.tick(1u);
            DUET_CHECK(irq.pending() == (1u << 3));
            DUET_CHECK(bank.counter(0u) == 0xFFFEu);  // reloaded
            irq.acknowledge(0xFFFFFFFFu);
            bank.tick(2u * d);
            DUET_CHECK(irq.pending() == (1u << 3));
            DUET_CHECK(bank.counter(0u) == 0xFFFEu);
        }

        // Reload 0xFFFF: period is 1 increment, so the timer overflows every D
        // ticks and the counter stays at 0xFFFF.
        {
            TimerBank bank;
            InterruptController irq(kArm9);
            bank.attach(&irq);
            bank.writeReload(1u, 0xFFFFu);
            bank.writeControl(1u, static_cast<std::uint16_t>(0x00C0u | prescaler));
            bank.tick(d - 1u);
            DUET_CHECK(bank.counter(1u) == 0xFFFFu);
            DUET_CHECK(irq.pending() == 0u);
            bank.tick(1u);
            DUET_CHECK(bank.counter(1u) == 0xFFFFu);
            DUET_CHECK(irq.pending() == (1u << 4));  // timer 1 -> bit 4
        }
    }
}

void testTimerReloadStartStopAndReads() {
    TimerBank bank;
    InterruptController irq(kArm9);
    bank.attach(&irq);

    // Writing L while stopped sets reload but reading L returns the counter.
    bank.writeReload(2u, 0x1234u);
    DUET_CHECK(bank.reload(2u) == 0x1234u);
    DUET_CHECK(bank.counter(2u) == 0u);
    DUET_CHECK(!bank.running(2u));

    bank.tick(100u);
    DUET_CHECK(bank.counter(2u) == 0u);

    // Start 0 -> 1 copies reload into the counter.
    bank.writeControl(2u, 0x00C0u);
    DUET_CHECK(bank.counter(2u) == 0x1234u);
    DUET_CHECK(bank.running(2u));
    DUET_CHECK(bank.prescaler(2u) == 1u);
    DUET_CHECK(bank.cascaded(2u) == false);
    DUET_CHECK(bank.irqEnabled(2u));

    bank.tick(1u);
    DUET_CHECK(bank.counter(2u) == 0x1235u);
    DUET_CHECK(irq.pending() == 0u);

    // Reading does not disturb the counter or prescaler.
    DUET_CHECK(bank.counter(2u) == 0x1235u);

    // Writing L while running only changes the reload value; the current
    // counter is unchanged.
    bank.writeReload(2u, 0x0100u);
    DUET_CHECK(bank.reload(2u) == 0x0100u);
    DUET_CHECK(bank.counter(2u) == 0x1235u);

    // Stop freezes the counter and does not reload.
    bank.writeControl(2u, 0x0040u);
    DUET_CHECK(!bank.running(2u));
    DUET_CHECK(bank.counter(2u) == 0x1235u);
    bank.tick(1000u);
    DUET_CHECK(bank.counter(2u) == 0x1235u);
    DUET_CHECK(irq.pending() == 0u);

    // Restart: 0 -> 1 copies the latest reload (0x0100).
    bank.writeControl(2u, 0x00C0u);
    DUET_CHECK(bank.counter(2u) == 0x0100u);
    bank.tick(1u);
    DUET_CHECK(bank.counter(2u) == 0x0101u);

    // Writing control again with start already 1 does not reload the counter
    // and does not reset the running count.
    bank.writeControl(2u, 0x00C0u);
    DUET_CHECK(bank.counter(2u) == 0x0101u);
    bank.tick(1u);
    DUET_CHECK(bank.counter(2u) == 0x0102u);

    // IRQ enable/disable and unused control bits.
    bank.writeControl(2u, 0xFFFFu);
    DUET_CHECK(bank.control(2u) == 0x00C7u);
    DUET_CHECK(bank.irqEnabled(2u));
    bank.writeControl(2u, 0x0080u);
    DUET_CHECK(bank.control(2u) == 0x0080u);
    DUET_CHECK(!bank.irqEnabled(2u));

    // Unused bits (0x38) read zero. Timer 0 does not implement the cascade bit
    // (hardware marks it not used in TM0CNT_H), so bit 2 is also masked out.
    bank.writeReload(0u, 5u);
    // All bits set except prescaler bits 0-1 (kept at F/1); only 0x00C0 remains.
    bank.writeControl(0u, 0xFFF4u);
    DUET_CHECK(bank.control(0u) == 0x00C0u);
    DUET_CHECK(!bank.cascaded(0u));
    DUET_CHECK(bank.counter(0u) == 5u);  // 0 -> 1 start edge copies reload
    bank.tick(1u);  // up-counter at F/1: 5 -> 6
    DUET_CHECK(bank.counter(0u) == 6u);

    // Reload 0xFFFF gives a period of one increment.
    bank.writeReload(0u, 0xFFFFu);
    bank.writeControl(0u, 0x0000u);
    bank.writeControl(0u, 0x00C0u);
    bank.tick(1u);
    DUET_CHECK(bank.counter(0u) == 0xFFFFu);
    DUET_CHECK(irq.pending() == (1u << 3));
}

void testTimerOverflowBoundariesAndLargeChunks() {
    // reload = 0: period is 65536 increments (the counter wraps past 0xFFFF).
    {
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(0u, 0u);
        bank.writeControl(0u, 0x00C0u);
        DUET_CHECK(bank.counter(0u) == 0u);
        bank.tick(65535u);
        DUET_CHECK(bank.counter(0u) == 0xFFFFu);
        DUET_CHECK(irq.pending() == 0u);
        bank.tick(1u);
        DUET_CHECK(bank.counter(0u) == 0u);
        DUET_CHECK(irq.pending() == (1u << 3));
    }

    // Read-current-counter values and no drift across the prescaler phase.
    {
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(0u, 0u);
        bank.writeControl(0u, 0x00C0u);
        bank.tick(100u);
        DUET_CHECK(bank.counter(0u) == 0x0064u);
        DUET_CHECK(irq.pending() == 0u);
        bank.tick(100u);
        DUET_CHECK(bank.counter(0u) == 0x00C8u);
        bank.tick(65536u - 200u);
        DUET_CHECK(bank.counter(0u) == 0u);
        DUET_CHECK(irq.pending() == (1u << 3));
    }

    // Large mixed chunks stay exact for a /64 timer.
    {
        TimerBank bank;
        InterruptController irq(kArm7);
        bank.attach(&irq);
        bank.writeReload(3u, 0xFFFFu);  // period 1 increment -> overflow every 64 ticks
        bank.writeControl(3u, static_cast<std::uint16_t>(0x00C1u));
        bank.tick(63u);
        DUET_CHECK(irq.pending() == 0u);
        DUET_CHECK(bank.counter(3u) == 0xFFFFu);
        bank.tick(1u);
        DUET_CHECK(irq.pending() == (1u << 6));
        DUET_CHECK(bank.counter(3u) == 0xFFFFu);
        irq.acknowledge(0xFFFFFFFFu);
        bank.tick(63u);  // 63 / 64 ticks after the overflow: no new increment
        DUET_CHECK(irq.pending() == 0u);
        DUET_CHECK(bank.counter(3u) == 0xFFFFu);
        bank.tick(1u);
        DUET_CHECK(irq.pending() == (1u << 6));
        DUET_CHECK(bank.counter(3u) == 0xFFFFu);

        // Many overflow periods in one call report one pending bit with the
        // exact final counter (reload + leftover increments).
        irq.acknowledge(0xFFFFFFFFu);
        bank.writeReload(3u, 0xFFF6u);  // period 10 increments
        bank.writeControl(3u, 0x0001u);  // stop: freezes counter and phase
        bank.writeControl(3u, 0x00C1u);  // 0 -> 1 restart: counter = 0xFFF6, phase 0
        DUET_CHECK(bank.counter(3u) == 0xFFF6u);
        bank.tick(64u * 10u + 64u * 3u);  // 10 increments (1 overflow) + 3
        DUET_CHECK(irq.pending() == (1u << 6));
        DUET_CHECK(bank.counter(3u) == 0xFFF9u);
    }

    // Write 32-bit word while running: start already 1 does not reload.
    {
        TimerBank bank;
        bank.writeWord(1u, 0x00C0FFF8u);
        DUET_CHECK(bank.counter(1u) == 0xFFF8u);
        DUET_CHECK(bank.reload(1u) == 0xFFF8u);
        DUET_CHECK(bank.control(1u) == 0x00C0u);
        bank.tick(2u);
        DUET_CHECK(bank.counter(1u) == 0xFFFAu);
        bank.writeWord(1u, 0x00C0FFF0u);
        DUET_CHECK(bank.reload(1u) == 0xFFF0u);
        DUET_CHECK(bank.counter(1u) == 0xFFFAu);
        DUET_CHECK(bank.control(1u) == 0x00C0u);
        DUET_CHECK(bank.readWord(1u) == 0x00C0FFFAu);
        bank.tick(5u);  // 0xFFFA + 5 = 0xFFFF without overflow
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
        bank.tick(1u);  // overflow, reload 0xFFF0
        DUET_CHECK(bank.counter(1u) == 0xFFF0u);
    }

    // Changing prescaler mid-run resets the phase deterministically.
    {
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(0u, 0x100u);
        bank.writeControl(0u, 0x0081u);  // /64, IRQ off
        bank.tick(63u);
        DUET_CHECK(bank.counter(0u) == 0x100u);
        bank.writeControl(0u, 0x0080u);  // switch to /1, still running
        bank.tick(1u);
        DUET_CHECK(bank.counter(0u) == 0x0101u);
    }

    // Cascade timer ignores its own prescaler bits and phase.
    {
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(0u, 0xFFFFu);
        bank.writeControl(0u, 0x0080u);  // timer 0 period 1, IRQ off
        bank.writeReload(1u, 0xFFFCu);   // cascade period 4 increments
        bank.writeControl(1u, 0x00C7u);  // cascade + prescaler 3, IRQ on
        bank.tick(1u);                   // T0 overflows; T1 0xFFFC -> 0xFFFD
        DUET_CHECK(bank.counter(1u) == 0xFFFDu);
        DUET_CHECK(irq.pending() == 0u);
        bank.tick(1u);                   // T1 0xFFFD -> 0xFFFE
        DUET_CHECK(bank.counter(1u) == 0xFFFEu);
        bank.tick(1u);                   // T1 0xFFFE -> 0xFFFF
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
        DUET_CHECK(irq.pending() == 0u);
        bank.tick(1u);                   // T1 0xFFFF -> overflow, reload 0xFFFC
        DUET_CHECK(bank.counter(1u) == 0xFFFCu);
        DUET_CHECK(irq.pending() == (1u << 4));
        DUET_CHECK((irq.pending() & (1u << 3)) == 0u);  // T0 IRQ disabled

        // Stopping the upstream timer freezes the cascade timer.
        irq.acknowledge(0xFFFFFFFFu);
        bank.writeControl(0u, 0x0000u);
        bank.tick(100u);
        DUET_CHECK(bank.counter(1u) == 0xFFFCu);
        DUET_CHECK(irq.pending() == 0u);
    }

    // Cascade timer started while its upstream is stopped stays frozen.
    {
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(1u, 0x1234u);
        bank.writeControl(1u, 0x00C4u);  // cascade, start, IRQ on
        bank.tick(1000u);
        DUET_CHECK(bank.counter(1u) == 0x1234u);
        DUET_CHECK(irq.pending() == 0u);
    }

    // Chain 0 -> 1 -> 2 -> 3 propagates in order within one tick.
    {
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(0u, 0xFFFFu);
        bank.writeControl(0u, 0x00C0u);  // T0 period 1
        bank.writeReload(1u, 0xFFFEu);
        bank.writeControl(1u, 0x00C4u);  // T1 period 2
        bank.writeReload(2u, 0xFFFFu);
        bank.writeControl(2u, 0x00C4u);  // T2 period 1
        bank.writeReload(3u, 0xFFFFu);
        bank.writeControl(3u, 0x00C4u);  // T3 period 1

        // Tick 1: T0 overflows (bit 3); T1 0xFFFE -> 0xFFFF; T2/T3 get no
        // increment.
        bank.tick(1u);
        DUET_CHECK(irq.pending() == (1u << 3));
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
        DUET_CHECK(bank.counter(2u) == 0xFFFFu);
        DUET_CHECK(bank.counter(3u) == 0xFFFFu);

        // Tick 2: T0 overflows (bit 3); T1 0xFFFF -> overflow (bit 4), reload
        // 0xFFFE; T2 0xFFFF -> overflow (bit 5), reload 0xFFFF; T3 0xFFFF ->
        // overflow (bit 6), reload 0xFFFF.
        bank.tick(1u);
        DUET_CHECK(irq.pending() == 0x78u);
        DUET_CHECK(bank.counter(1u) == 0xFFFEu);
        DUET_CHECK(bank.counter(2u) == 0xFFFFu);
        DUET_CHECK(bank.counter(3u) == 0xFFFFu);
    }

    // Cascade boundaries with reload 0 / 0xFFFF.
    {
        // Upstream period 1; cascade timer reload 0 has period 65536.
        TimerBank bank;
        InterruptController irq(kArm9);
        bank.attach(&irq);
        bank.writeReload(0u, 0xFFFFu);
        bank.writeControl(0u, 0x0080u);  // T0 overflow every tick, IRQ off
        bank.writeReload(1u, 0u);
        bank.writeControl(1u, 0x00C4u);  // cascade, IRQ on, counter = 0
        bank.tick(65535u);
        DUET_CHECK(irq.pending() == 0u);
        DUET_CHECK(bank.counter(0u) == 0xFFFFu);
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
        bank.tick(1u);  // T0 overflows once more; T1 wraps and reloads 0
        DUET_CHECK(irq.pending() == (1u << 4));
        DUET_CHECK(bank.counter(0u) == 0xFFFFu);
        DUET_CHECK(bank.counter(1u) == 0u);

        // Upstream reload 0 has period 65536; cascade timer reload 0xFFFF has
        // period 1 and overflows on the first upstream overflow.
        irq.acknowledge(0xFFFFFFFFu);
        bank.writeControl(0u, 0x0000u);
        bank.writeControl(1u, 0x0000u);
        bank.writeReload(0u, 0u);
        bank.writeControl(0u, 0x0080u);  // T0 period 65536, IRQ off
        bank.writeReload(1u, 0xFFFFu);
        bank.writeControl(1u, 0x00C4u);  // T1 period 1, IRQ on
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
        bank.tick(65535u);
        DUET_CHECK(irq.pending() == 0u);
        DUET_CHECK(bank.counter(0u) == 0xFFFFu);
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
        bank.tick(1u);
        DUET_CHECK(irq.pending() == (1u << 4));
        DUET_CHECK(bank.counter(0u) == 0u);
        DUET_CHECK(bank.counter(1u) == 0xFFFFu);
    }
}

void testTimerPerCpuIndependenceAndNoDrift() {
    Machine m;
    // ARM9 timer 0 reload 0xFFFE (period 2); ARM7 timer 0 reload 0xFFFD
    // (period 3); both /1, IRQ on, started.
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase, 0xFFFEu));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x00C0u));
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase, 0xFFFDu));
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase + 2u, 0x00C0u));

    // No BIOS is loaded: CPUs will take aborts, but that does not affect the
    // timer banks.
    m.runMasterCycles(3u);
    // ARM9: 0xFFFE -> 0xFFFF -> overflow 0xFFFE -> 0xFFFF.
    DUET_CHECK(m.arm9Timers().counter(0u) == 0xFFFFu);
    // ARM7: 0xFFFD -> 0xFFFE -> 0xFFFF -> overflow 0xFFFD.
    DUET_CHECK(m.arm7Timers().counter(0u) == 0xFFFDu);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 3));

    // Stop the ARM7 timer and clear pending bits; ARM9 keeps counting.
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 3));
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 3));
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase + 2u, 0x0040u));
    m.runMasterCycles(3u);
    // ARM9: 0xFFFF -> overflow 0xFFFE -> 0xFFFF -> overflow 0xFFFE.
    DUET_CHECK(m.arm9Timers().counter(0u) == 0xFFFEu);
    DUET_CHECK(m.arm7Timers().counter(0u) == 0xFFFDu);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    // ARM9 timer 2 overflow sets only ARM9 IF bit 5.
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 3));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 8u, 0xFFFFu));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 10u, 0x00C0u));
    m.stepMasterCycle();
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 5));
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    DUET_CHECK(!m.arm9().irqLine());  // IME is 0

    // No drift over repeated overflow boundaries in mixed chunks.
    TimerBank bank;
    InterruptController irq(kArm9);
    bank.attach(&irq);
    bank.writeReload(0u, 0xFFFFu);     // T0 overflow every tick, IRQ off
    bank.writeControl(0u, 0x0080u);
    bank.writeReload(1u, 0u);          // cascade reload 0: period 65536 increments
    bank.writeControl(1u, 0x00C4u);    // cascade, IRQ on
    DUET_CHECK(bank.counter(1u) == 0u);

    const std::uint64_t chunkPattern[] = {1u, 999u, 65536u, 3u, 60000u, 535u, 65536u};
    std::uint64_t elapsed = 0u;
    std::uint64_t overflowsSeen = 0u;
    for (int period = 0; period < 10; ++period) {
        for (std::uint64_t chunk : chunkPattern) {
            const std::uint64_t before = elapsed;
            elapsed += chunk;
            bank.tick(chunk);

            const std::uint64_t boundariesBefore = before / 65536u;
            const std::uint64_t boundariesAfter = elapsed / 65536u;
            if (boundariesAfter > boundariesBefore) {
                DUET_CHECK(irq.pending() == (1u << 4));
                irq.acknowledge(0xFFFFFFFFu);
                overflowsSeen += boundariesAfter - boundariesBefore;
            } else {
                DUET_CHECK(irq.pending() == 0u);
            }
            // Up-counter reloaded at 0 and increments once per elapsed tick.
            DUET_CHECK(bank.counter(1u) ==
                       static_cast<std::uint16_t>(elapsed % 65536u));
        }

        // Advance to the next exact boundary and check the tick before it is
        // still clear of any new overflow.
        const std::uint64_t toBoundary = 65536u - (elapsed % 65536u);
        if (toBoundary > 1u) {
            bank.tick(toBoundary - 1u);
            elapsed += toBoundary - 1u;
            DUET_CHECK(irq.pending() == 0u);
            DUET_CHECK(bank.counter(1u) == 0xFFFFu);
            bank.tick(1u);
            ++elapsed;
            ++overflowsSeen;
            DUET_CHECK(irq.pending() == (1u << 4));
            DUET_CHECK(bank.counter(1u) == 0u);
            irq.acknowledge(0xFFFFFFFFu);
        } else if (toBoundary == 1u) {
            bank.tick(1u);
            ++elapsed;
            ++overflowsSeen;
            DUET_CHECK(irq.pending() == (1u << 4));
            DUET_CHECK(bank.counter(1u) == 0u);
            irq.acknowledge(0xFFFFFFFFu);
        }
    }
    DUET_CHECK(elapsed % 65536u == 0u);
    DUET_CHECK(overflowsSeen == elapsed / 65536u);
    DUET_CHECK(bank.counter(1u) == 0u);
}

// ---------------------------------------------------------------------------
// Keypad
// ---------------------------------------------------------------------------

void testKeypadRegistersAndIrqConditions() {
    Keypad keypad;
    InterruptController irq9(kArm9);
    InterruptController irq7(kArm7);
    keypad.attach(kArm9, &irq9);
    keypad.attach(kArm7, &irq7);

    DUET_CHECK(keypad.keyInput() == 0x03FFu);
    DUET_CHECK(keypad.keyCnt(kArm9) == 0u);
    DUET_CHECK(keypad.keyCnt(kArm7) == 0u);

    // Active-low button bits.
    keypad.setButton(Keypad::Button::A, true);
    DUET_CHECK(keypad.keyInput() == 0x03FEu);
    DUET_CHECK(keypad.pressedMask() == 0x0001u);
    keypad.setButton(Keypad::Button::L, true);
    DUET_CHECK(keypad.keyInput() == (0x03FFu & ~0x0201u));
    keypad.setButton(Keypad::Button::A, true);  // idempotent
    DUET_CHECK(keypad.keyInput() == (0x03FFu & ~0x0201u));
    keypad.setButton(Keypad::Button::A, false);
    keypad.setButton(Keypad::Button::L, false);
    DUET_CHECK(keypad.keyInput() == 0x03FFu);

    // No condition enabled: no IRQ even with keys held.
    keypad.setButton(Keypad::Button::A, true);
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(irq7.pending() == 0u);
    keypad.setButton(Keypad::Button::A, false);

    // Bulk mask mirrors bit i -> button i.
    for (unsigned i = 0u; i < 10u; ++i) {
        keypad.setButton(static_cast<Keypad::Button>(i), true);
        DUET_CHECK(keypad.pressedMask() == ((1u << (i + 1u)) - 1u));
        DUET_CHECK(keypad.keyInput() == (0x3FFu & ~((1u << (i + 1u)) - 1u)));
    }
    keypad.setPressedMask(0u);
    DUET_CHECK(keypad.keyInput() == 0x03FFu);

    // OR mode: any selected button. KEYCNT masks unused bits.
    keypad.writeKeyCnt(kArm9, 0x4003u);  // A | B, OR, enabled
    DUET_CHECK(keypad.keyCnt(kArm9) == 0x4003u);
    DUET_CHECK(irq9.pending() == 0u);
    keypad.setButton(Keypad::Button::A, true);
    DUET_CHECK(irq9.pending() == (1u << 12));
    DUET_CHECK(irq9.line() == false);  // IME/IE gating still applies
    DUET_CHECK(irq7.pending() == 0u);  // ARM7 KEYCNT still 0
    irq9.acknowledge(1u << 12);
    DUET_CHECK(irq9.pending() == 0u);
    // A stays held: no state change, so no re-raise.
    keypad.setButton(Keypad::Button::A, true);
    DUET_CHECK(irq9.pending() == 0u);
    // Releasing A is a state change; condition false, so still no raise.
    keypad.setButton(Keypad::Button::A, false);
    DUET_CHECK(irq9.pending() == 0u);
    // Pressing B alone raises again.
    keypad.setButton(Keypad::Button::B, true);
    DUET_CHECK(irq9.pending() == (1u << 12));
    irq9.acknowledge(1u << 12);
    // Pressing an unselected button while B is held: state change, condition
    // (B still pressed) holds, so the policy raises IF again.
    keypad.setButton(Keypad::Button::L, true);
    DUET_CHECK(irq9.pending() == (1u << 12));
    irq9.acknowledge(1u << 12);
    // Releasing the unselected button also re-evaluates while B is held.
    keypad.setButton(Keypad::Button::L, false);
    DUET_CHECK(irq9.pending() == (1u << 12));
    irq9.acknowledge(1u << 12);
    keypad.setButton(Keypad::Button::B, false);
    DUET_CHECK(irq9.pending() == 0u);

    // AND mode: all selected buttons. Enable while condition holds triggers.
    keypad.writeKeyCnt(kArm7, 0xC003u);  // A | B, AND, enabled
    DUET_CHECK(keypad.keyCnt(kArm7) == 0xC003u);
    DUET_CHECK(irq7.pending() == 0u);
    keypad.setButton(Keypad::Button::A, true);
    DUET_CHECK(irq7.pending() == 0u);
    keypad.setButton(Keypad::Button::B, true);
    DUET_CHECK(irq7.pending() == (1u << 12));
    irq7.acknowledge(1u << 12);
    DUET_CHECK(irq7.pending() == 0u);
    // Releasing one selected button drops the condition; pressing it again
    // with the other still held satisfies AND and raises.
    keypad.setButton(Keypad::Button::A, false);
    DUET_CHECK(irq7.pending() == 0u);
    keypad.setButton(Keypad::Button::A, true);
    DUET_CHECK(irq7.pending() == (1u << 12));
    irq7.acknowledge(1u << 12);

    // Writing KEYCNT while the condition already holds raises immediately
    // for that CPU only.
    keypad.writeKeyCnt(kArm9, 0x4001u);  // select A, OR, enable
    DUET_CHECK(irq9.pending() == (1u << 12));
    irq9.acknowledge(1u << 12);
    // Rewriting the same KEYCNT value re-evaluates and raises again.
    keypad.writeKeyCnt(kArm9, 0x4001u);
    DUET_CHECK(irq9.pending() == (1u << 12));
    irq9.acknowledge(1u << 12);
    // Disabling KEYCNT on ARM9; ARM7 keeps its AND config and pending state.
    keypad.writeKeyCnt(kArm9, 0x0001u);
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(irq7.pending() == 0u);

    // Empty selection never triggers, even in AND mode.
    keypad.setPressedMask(0u);
    irq9.acknowledge(0xFFFFFFFFu);
    irq7.acknowledge(0xFFFFFFFFu);
    keypad.writeKeyCnt(kArm9, 0x4000u);  // OR, enable, no buttons
    DUET_CHECK(irq9.pending() == 0u);
    keypad.writeKeyCnt(kArm7, 0xC000u);  // AND, enable, no buttons
    DUET_CHECK(irq7.pending() == 0u);
    keypad.setPressedMask(0x03FFu);
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(irq7.pending() == 0u);

    // Unused KEYCNT bits are masked.
    keypad.writeKeyCnt(kArm9, 0xFFFFu);
    DUET_CHECK(keypad.keyCnt(kArm9) == 0xC3FFu);

    // Reset clears held keys and both KEYCNT; controller pending bits are
    // owned by the controllers and reset separately.
    keypad.reset();
    DUET_CHECK(keypad.keyInput() == 0x03FFu);
    DUET_CHECK(keypad.pressedMask() == 0u);
    DUET_CHECK(keypad.keyCnt(kArm9) == 0u);
    DUET_CHECK(keypad.keyCnt(kArm7) == 0u);
}

void testKeypadThroughSystemBus() {
    Machine m;
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 12));
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));
    DUET_CHECK(m.bus().write16(kArm9, kKeyCnt, 0x4001u));  // A, OR, enable

    std::uint16_t value = 0u;
    DUET_CHECK(m.bus().read16(kArm9, kKeyInput, value));
    DUET_CHECK(value == 0x03FFu);

    m.keypad().setButton(Keypad::Button::A, true);
    DUET_CHECK(m.bus().read16(kArm9, kKeyInput, value));
    DUET_CHECK(value == 0x03FEu);
    DUET_CHECK(m.bus().read16(kArm7, kKeyInput, value));
    DUET_CHECK(value == 0x03FEu);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 12));
    DUET_CHECK(m.arm9Interrupts().line());
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(!m.arm7Interrupts().line());

    // RCNT (0x04000134) is an ARM7-only 16-bit debug serial latch with byte
    // views; it resets to 0x8000. Pokemon HeartGold's ARM7 reads it with LDRH
    // during early boot, so the access must not abort.
    std::uint8_t byteValue = 0u;
    DUET_CHECK(m.bus().read16(kArm7, Keypad::kRcntAddress, value));
    DUET_CHECK(value == Keypad::kRcntResetValue);
    DUET_CHECK(m.bus().read8(kArm7, Keypad::kRcntAddress, byteValue));
    DUET_CHECK(byteValue == 0x00u);
    DUET_CHECK(m.bus().read8(kArm7, Keypad::kRcntAddress + 1u, byteValue));
    DUET_CHECK(byteValue == 0x80u);
    DUET_CHECK(!m.bus().read16(kArm9, Keypad::kRcntAddress, value));
    DUET_CHECK(!m.bus().read8(kArm9, Keypad::kRcntAddress, byteValue));
    DUET_CHECK(m.bus().write16(kArm7, Keypad::kRcntAddress, 0x1234u));
    DUET_CHECK(m.bus().read16(kArm7, Keypad::kRcntAddress, value));
    DUET_CHECK(value == 0x1234u);
    DUET_CHECK(m.bus().write8(kArm7, Keypad::kRcntAddress, 0xABu));
    DUET_CHECK(m.bus().write8(kArm7, Keypad::kRcntAddress + 1u, 0xCDu));
    DUET_CHECK(m.bus().read16(kArm7, Keypad::kRcntAddress, value));
    DUET_CHECK(value == 0xCDABu);
    DUET_CHECK(!m.bus().write16(kArm9, Keypad::kRcntAddress, 0x0000u));
    DUET_CHECK(!m.bus().write32(kArm7, Keypad::kRcntAddress, 0x00000000u));
    DUET_CHECK(m.bus().read16(kArm7, Keypad::kRcntAddress, value));
    DUET_CHECK(value == 0xCDABu);

    // Acknowledge through the bus; holding the key does not re-raise.
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 12));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(!m.arm9().irqLine());
    m.stepMasterCycle();
    m.stepMasterCycle();
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);

    // ARM7 KEYCNT is separate and triggers its own keypad IRQ.
    DUET_CHECK(m.bus().write16(kArm7, kKeyCnt, 0x4001u));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 12));

    // Release clears the visible state but does not raise in OR mode.
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 12));
    m.keypad().setButton(Keypad::Button::A, false);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
}

// ---------------------------------------------------------------------------
// Reset
// ---------------------------------------------------------------------------

void testMachineResetClearsNewComponents() {
    auto arm9Image = makeCounterBios<duet::memory::MemoryBus::kArm9BiosSize>(kMainCountArm9);
    auto arm7Image = makeCounterBios<duet::memory::MemoryBus::kArm7BiosSize>(kMainCountArm7);

    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(m.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));
    DUET_CHECK(m.bus().write8(kArm9, kWramCnt, 1u));

    // Dirty everything: running timers with pending IRQs, IE/IF/IME,
    // KEYCNT, held keys, non-zero clock, and main RAM content.
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase, 0xFFFFu));      // period 1
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x00C0u));
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase + 4u, 0xFFFFu));  // period 1
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase + 6u, 0x00C0u));
    DUET_CHECK(m.bus().write32(kArm9, kIe, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));
    DUET_CHECK(m.bus().write32(kArm7, kIe, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().write32(kArm7, kIme, 1u));
    DUET_CHECK(m.bus().write16(kArm9, kKeyCnt, 0x4001u));
    DUET_CHECK(m.bus().write16(kArm7, kKeyCnt, 0x4001u));
    DUET_CHECK(m.bus().write16(kArm7, Keypad::kRcntAddress, 0x1234u));
    m.keypad().setButton(Keypad::Button::A, true);
    DUET_CHECK(m.bus().write32(kArm9, 0x02000010u, 0xCAFEBABEu));
    DUET_CHECK(m.bus().write16(kArm9, Arm9Math::kBaseAddress, 1u));
    DUET_CHECK(m.bus().write32(kArm9, Arm9Math::kBaseAddress + 0x10u,
                               0x11111111u));
    DUET_CHECK(m.bus().write16(kArm9, Arm9Math::kBaseAddress + 0x30u, 1u));
    DUET_CHECK(m.bus().write32(kArm9, Arm9Math::kBaseAddress + 0x38u,
                               0x22222222u));

    // Let the CPU counters and timers run for a while (CPUs will execute the
    // loop code; IF bits accumulate and keypad IRQ is pending).
    m.runMasterCycles(7u);
    DUET_CHECK(m.masterCycles() != 0u);
    DUET_CHECK(m.arm9Interrupts().pending() != 0u);
    DUET_CHECK(m.arm7Interrupts().pending() != 0u);

    // Dirty the ARM7 HALT latch too; reset must release it.
    DUET_CHECK(m.bus().write8(kArm7, Arm7Halt::kAddress, 0x80u));
    DUET_CHECK(m.arm7Halt().halted());

    m.reset();

    DUET_CHECK(m.masterCycles() == 0u);
    DUET_CHECK(m.arm9().pc() == 0xFFFF0000u);
    DUET_CHECK(m.arm7().pc() == 0x00000000u);
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm7().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm9().cpsr() == 0xD3u);
    DUET_CHECK(m.arm7().cpsr() == 0xD3u);
    DUET_CHECK(!m.arm7Halt().halted());

    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    DUET_CHECK(m.arm9Interrupts().ie() == 0u);
    DUET_CHECK(m.arm7Interrupts().ie() == 0u);
    DUET_CHECK(!m.arm9Interrupts().ime());
    DUET_CHECK(!m.arm7Interrupts().ime());
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(!m.arm7().irqLine());

    for (unsigned i = 0u; i < TimerBank::kTimerCount; ++i) {
        DUET_CHECK(m.arm9Timers().reload(i) == 0u);
        DUET_CHECK(m.arm9Timers().counter(i) == 0u);
        DUET_CHECK(m.arm9Timers().control(i) == 0u);
        DUET_CHECK(!m.arm9Timers().running(i));
        DUET_CHECK(m.arm7Timers().reload(i) == 0u);
        DUET_CHECK(m.arm7Timers().counter(i) == 0u);
        DUET_CHECK(m.arm7Timers().control(i) == 0u);
        DUET_CHECK(!m.arm7Timers().running(i));
    }

    std::uint16_t half = 0u;
    DUET_CHECK(m.bus().read16(kArm9, kKeyInput, half));
    DUET_CHECK(half == 0x03FFu);
    DUET_CHECK(m.keypad().pressedMask() == 0u);
    DUET_CHECK(m.bus().read16(kArm9, kKeyCnt, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read16(kArm7, kKeyCnt, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read16(kArm7, Keypad::kRcntAddress, half));
    DUET_CHECK(half == Keypad::kRcntResetValue);
    DUET_CHECK(m.bus().read16(kArm9, Arm9Math::kBaseAddress, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read16(kArm9, Arm9Math::kBaseAddress + 0x30u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.keypad().pressedMask());

    // Timers stay stopped, no stale IRQ when IME is later enabled.
    DUET_CHECK(m.memory().wramControl() == 0u);
    std::uint8_t byte = 0u;
    DUET_CHECK(m.bus().read8(kArm9, kWramCnt, byte));
    DUET_CHECK(byte == 0u);

    m.runMasterCycles(100u);
    DUET_CHECK(m.masterCycles() == 100u);
    for (unsigned i = 0u; i < TimerBank::kTimerCount; ++i) {
        DUET_CHECK(m.arm9Timers().counter(i) == 0u);
        DUET_CHECK(m.arm7Timers().counter(i) == 0u);
    }
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));
    DUET_CHECK(m.bus().write32(kArm7, kIme, 1u));
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(!m.arm7().irqLine());
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    // Main RAM contents and uploaded BIOS images persist across reset.
    std::uint32_t word = 0u;
    DUET_CHECK(m.bus().read32(kArm9, 0x02000010u, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(m.memory().hasArm9Bios());
    DUET_CHECK(m.memory().hasArm7Bios());
    // The ARM9 reset vector is fetched again from the retained BIOS.
    DUET_CHECK(m.bus().fetch32(kArm9, 0xFFFF0000u, word));
    DUET_CHECK(word == armLdrLiteral(0u, 12u));
    // Existing attachments still work after reset: raise via timer again.
    // IME is already 1 from above; IE must be programmed again after reset.
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 3));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase, 0xFFFFu));
    DUET_CHECK(m.bus().write16(kArm9, kTimerBase + 2u, 0x00C0u));
    m.stepMasterCycle();
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 3));
    DUET_CHECK(m.arm9().irqLine());
}

// ---------------------------------------------------------------------------
// Milestone 6: DMA and inter-processor communication
// ---------------------------------------------------------------------------

void testDmaRegistersAndOwnership() {
    Machine m;
    for (unsigned ch = 0u; ch < 4u; ++ch) {
        std::uint32_t value = 0xFFFFFFFFu;
        DUET_CHECK(m.bus().read32(kArm9, dmaReg(ch, 0u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm9, dmaReg(ch, 4u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm9, dmaReg(ch, 8u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 0u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 4u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 8u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm9, kDmaFillBase + ch * 4u, value));
        DUET_CHECK(value == 0u);
    }

    std::uint32_t word = 0u;
    std::uint16_t half = 0u;

    // ARM9: 28-bit source/destination addresses; CNT uses all 32 bits.
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0xFFFFFFFFu));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 0u), word));
    DUET_CHECK(word == 0x0FFFFFFFu);
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0xFFFFFFFFu));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 4u), word));
    DUET_CHECK(word == 0x0FFFFFFFu);
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u), 0x7FFFFFFFu));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == 0x7FFFFFFFu);

    // CNT_L / CNT_H lanes write only their own halves; CNT is the 32-bit word.
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u), 0u));
    DUET_CHECK(m.bus().write16(kArm9, dmaReg(0u, 8u), 0xABCDu));
    DUET_CHECK(m.bus().write16(kArm9, dmaReg(0u, 10u), 0x4123u));
    DUET_CHECK(m.bus().read16(kArm9, dmaReg(0u, 8u), half));
    DUET_CHECK(half == 0xABCDu);
    DUET_CHECK(m.bus().read16(kArm9, dmaReg(0u, 10u), half));
    DUET_CHECK(half == 0x4123u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == 0x4123ABCDu);
    DUET_CHECK(m.bus().write16(kArm9, dmaReg(0u, 8u), 0x0005u));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == 0x41230005u);
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u), 0x001FFFFFu));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == 0x001FFFFFu);

    // ARM7: inherited GBA count/address limits, bit 27 unused.
    const std::uint32_t arm7SadMasks[4] = {0x07FFFFFFu, 0x0FFFFFFFu, 0x0FFFFFFFu, 0x0FFFFFFFu};
    const std::uint32_t arm7DadMasks[4] = {0x07FFFFFFu, 0x07FFFFFFu, 0x07FFFFFFu, 0x0FFFFFFFu};
    const std::uint32_t arm7CntMasks[4] = {0x77E03FFFu, 0x77E03FFFu, 0x77E03FFFu, 0x77E0FFFFu};
    for (unsigned ch = 0u; ch < 4u; ++ch) {
        DUET_CHECK(m.bus().write32(kArm7, dmaReg(ch, 0u), 0xFFFFFFFFu));
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 0u), word));
        DUET_CHECK(word == arm7SadMasks[ch]);
        DUET_CHECK(m.bus().write32(kArm7, dmaReg(ch, 4u), 0xFFFFFFFFu));
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 4u), word));
        DUET_CHECK(word == arm7DadMasks[ch]);
        DUET_CHECK(m.bus().write32(kArm7, dmaReg(ch, 8u), 0x7FFFFFFFu));
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 8u), word));
        DUET_CHECK(word == arm7CntMasks[ch]);
        DUET_CHECK(m.bus().write16(kArm7, dmaReg(ch, 8u), 0xFFFFu));
        DUET_CHECK(m.bus().read16(kArm7, dmaReg(ch, 8u), half));
        DUET_CHECK(half == (ch == 3u ? 0xFFFFu : 0x3FFFu));
    }

    // Per-CPU register banks are independent.
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000100u));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 0u), word));
    DUET_CHECK(word == 0x02000100u);
    DUET_CHECK(m.bus().read32(kArm7, dmaReg(0u, 0u), word));
    DUET_CHECK(word == 0x07FFFFFFu);
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 0u), 0x03000100u));
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 0u), word));
    DUET_CHECK(word == 0x02000100u);
    DUET_CHECK(m.bus().read32(kArm7, dmaReg(0u, 0u), word));
    DUET_CHECK(word == 0x03000100u);

    // ARM9-only FILL registers are 32-bit; ARM7 and other widths reject them.
    DUET_CHECK(m.bus().write32(kArm9, kDmaFillBase, 0xDEADBEEFu));
    DUET_CHECK(m.bus().write32(kArm9, kDmaFillBase + 12u, 0x12345678u));
    DUET_CHECK(m.bus().read32(kArm9, kDmaFillBase, word));
    DUET_CHECK(word == 0xDEADBEEFu);
    DUET_CHECK(m.bus().read32(kArm9, kDmaFillBase + 12u, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(!m.bus().read32(kArm7, kDmaFillBase, word));
    DUET_CHECK(!m.bus().write32(kArm7, kDmaFillBase, 0u));
    DUET_CHECK(!m.bus().read16(kArm9, kDmaFillBase, half));
    DUET_CHECK(!m.bus().write16(kArm9, kDmaFillBase, 0u));

    // Unsupported widths and unaligned word addresses change nothing.
    std::uint8_t byte = 0u;
    DUET_CHECK(!m.bus().read8(kArm9, dmaReg(0u, 0u), byte));
    DUET_CHECK(!m.bus().write8(kArm9, dmaReg(0u, 0u), 0u));
    DUET_CHECK(!m.bus().read16(kArm9, dmaReg(0u, 0u), half));
    DUET_CHECK(!m.bus().write16(kArm9, dmaReg(0u, 0u), 0u));
    DUET_CHECK(!m.bus().read16(kArm9, dmaReg(0u, 4u), half));
    DUET_CHECK(!m.bus().write16(kArm9, dmaReg(0u, 4u), 0u));
    DUET_CHECK(!m.bus().read8(kArm9, dmaReg(0u, 8u), byte));
    DUET_CHECK(!m.bus().write8(kArm9, dmaReg(0u, 8u), 0u));
    DUET_CHECK(!m.bus().read32(kArm9, dmaReg(0u, 10u), word));
    DUET_CHECK(!m.bus().read8(kArm7, kDmaFillBase, byte));
    DUET_CHECK(m.arm9Dma().readSad(0u) == 0x02000100u);
    DUET_CHECK(m.arm7Dma().readSad(0u) == 0x03000100u);
    DUET_CHECK(m.arm9Dma().readFill(0u) == 0xDEADBEEFu);
    DUET_CHECK(m.arm7Dma().readFill(0u) == 0u);
}

void testDmaImmediateTransferModes() {
    auto arm9Image = makeCounterBios<duet::memory::MemoryBus::kArm9BiosSize>(kMainCountArm9);
    auto arm7Image = makeCounterBios<duet::memory::MemoryBus::kArm7BiosSize>(kMainCountArm7);

    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(m.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));

    // --- ARM9 DMA0: 16-bit inc/inc, immediate, IRQ, CPU halted while busy ---
    for (unsigned i = 0u; i < 4u; ++i) {
        DUET_CHECK(m.bus().write16(kArm9, 0x02000100u + i * 2u,
                                   static_cast<std::uint16_t>(0x1000u + i)));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000200u + i * 2u, 0u));
    }
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000100u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000200u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u), 3u | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.arm9Dma().enabled(0u));
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().channelActive(0u));

    m.runMasterCycles(2u);  // Immediate start delay (cycles 0-1).
    std::uint16_t half = 0u;
    DUET_CHECK(m.bus().read16(kArm9, 0x02000200u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(0u));
    std::uint32_t count = 0u;
    DUET_CHECK(m.bus().read32(kArm9, kMainCountArm9, count));
    DUET_CHECK(count == 0u);  // CPU slots skipped while DMA was busy.

    m.runMasterCycles(1u);  // First unit at cycle 2.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000200u, half));
    DUET_CHECK(half == 0x1000u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000202u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().busy());

    m.runMasterCycles(2u);  // Second unit at cycle 4.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000202u, half));
    DUET_CHECK(half == 0x1001u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000204u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(0u));
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 8)) == 0u);

    m.runMasterCycles(2u);  // Third unit at cycle 6; CPU resumes in cycle 6.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000204u, half));
    DUET_CHECK(half == 0x1002u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000206u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.arm9Dma().enabled(0u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 8)) != 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    // Programmed registers keep SAD/DAD/count/control; only enable clears.
    std::uint32_t reg = 0u;
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 0u), reg));
    DUET_CHECK(reg == 0x02000100u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 4u), reg));
    DUET_CHECK(reg == 0x02000200u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), reg));
    DUET_CHECK(reg == (3u | kDmaIrq));

    // CPU resumes once the pass completes.
    DUET_CHECK(m.bus().read32(kArm9, kMainCountArm9, count));
    DUET_CHECK(count == 0u);
    m.runMasterCycles(2u);
    DUET_CHECK(m.bus().read32(kArm9, kMainCountArm9, count));
    DUET_CHECK(count == 1u);

    // IRQ line gating through IME/IE/IF.
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 8));
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 8));
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(m.bus().write32(kArm9, kIe, 0u));
    DUET_CHECK(m.bus().write32(kArm9, kIme, 0u));

    // --- ARM7 DMA3: 32-bit inc/inc, immediate, IRQ bit 11 ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000200u, 0x11223344u));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000204u, 0x55667788u));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000210u, 0u));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000214u, 0u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 0u), 0x02000200u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 4u), 0x02000210u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 8u), 2u | kDmaUnit32 | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.arm7Dma().busy());
    m.runMasterCycles(5u);
    std::uint32_t word = 0u;
    DUET_CHECK(m.bus().read32(kArm7, 0x02000210u, word));
    DUET_CHECK(word == 0x11223344u);
    DUET_CHECK(m.bus().read32(kArm7, 0x02000214u, word));
    DUET_CHECK(word == 0x55667788u);
    DUET_CHECK(!m.arm7Dma().busy());
    DUET_CHECK(!m.arm7Dma().enabled(3u));
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 11)) != 0u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.bus().read32(kArm7, dmaReg(3u, 8u), word));
    DUET_CHECK(word == (2u | kDmaUnit32 | kDmaIrq));

    // --- Decrementing source and destination ---
    m.reset();
    DUET_CHECK(m.bus().write16(kArm9, 0x02000300u, 0xAAAAu));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000302u, 0xBBBBu));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000400u, 0u));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000402u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), 0x02000302u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 4u), 0x02000402u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u),
                               2u | kDmaDestDec | kDmaSrcDec | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000402u, half));
    DUET_CHECK(half == 0xBBBBu);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000400u, half));
    DUET_CHECK(half == 0xAAAAu);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000404u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(1u, 0u), word));
    DUET_CHECK(word == 0x02000302u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(1u, 4u), word));
    DUET_CHECK(word == 0x02000402u);

    // --- Fixed source through ARM9 DMA FILL (32-bit) ---
    m.reset();
    DUET_CHECK(m.bus().write32(kArm9, kDmaFillBase, 0xCAFEBABEu));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000200u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000204u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), kDmaFillBase));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000200u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaUnit32 | kDmaSrcFixed | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000200u, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000204u, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(m.bus().read32(kArm9, kDmaFillBase, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 0u), word));
    DUET_CHECK(word == kDmaFillBase);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 4u), word));
    DUET_CHECK(word == 0x02000200u);

    // --- Fixed destination: last unit wins ---
    m.reset();
    DUET_CHECK(m.bus().write32(kArm9, 0x02000300u, 0xAAAA0001u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000304u, 0xBBBB0002u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000310u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000314u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000300u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000310u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaUnit32 | kDmaDestFixed | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000310u, word));
    DUET_CHECK(word == 0xBBBB0002u);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000314u, word));
    DUET_CHECK(word == 0u);

    // --- Repeat + immediate: one pass per 0 -> 1 enable, enable stays set ---
    m.reset();
    for (unsigned i = 0u; i < 4u; ++i) {
        DUET_CHECK(m.bus().write16(kArm9, 0x02000400u + i * 2u,
                                   static_cast<std::uint16_t>(0x0101u * (i + 1u))));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000420u + i * 2u, 0u));
    }
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 0u), 0x02000400u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 4u), 0x02000420u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 8u),
                               2u | kDmaRepeat | kDmaIrq | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000420u, half));
    DUET_CHECK(half == 0x0101u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000422u, half));
    DUET_CHECK(half == 0x0202u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000424u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().enabled(2u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 10)) != 0u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 10));

    // No automatic second pass and no new IRQ while enable stays set.
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000424u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().enabled(2u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 10)) == 0u);

    // Toggle enable 0 -> 1 to start one more pass.
    DUET_CHECK(m.bus().write16(kArm9, dmaReg(2u, 10u), 0x4200u));
    DUET_CHECK(!m.arm9Dma().enabled(2u));
    DUET_CHECK(m.bus().write16(kArm9, dmaReg(2u, 10u), 0xC200u));
    DUET_CHECK(m.arm9Dma().enabled(2u));
    DUET_CHECK(m.arm9Dma().busy());
    m.runMasterCycles(4u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000420u, half));
    DUET_CHECK(half == 0x0101u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000422u, half));
    DUET_CHECK(half == 0x0202u);
    DUET_CHECK(m.arm9Dma().enabled(2u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 10)) != 0u);
}

void testDmaRepeatTriggersAndPriorities() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));

    // --- HBlank-triggered repeat, destination inc/reload, source continues ---
    const std::uint16_t src[4] = {0x1111u, 0x2222u, 0x3333u, 0x4444u};
    for (unsigned i = 0u; i < 4u; ++i) {
        DUET_CHECK(m.bus().write16(kArm9, 0x02000500u + i * 2u, src[i]));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000600u + i * 2u, 0u));
    }
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u),
                               2u | kDmaDestReload | kDmaRepeat | kDmaIrq |
                                   kDmaArm9HBlank | kDmaEnable));
    DUET_CHECK(m.arm9Dma().enabled(1u));
    DUET_CHECK(!m.arm9Dma().busy());  // Event-triggered channel waits armed.

    std::uint16_t half = 0u;
    std::uint32_t word = 0u;
    m.runMasterCycles(1536u);  // Cycles 0..1535: no HBlank yet.
    DUET_CHECK(m.masterCycles() == 1536u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 9)) == 0u);

    m.stepMasterCycle();  // Cycle 1536: HBlank edge, first unit.
    DUET_CHECK(m.masterCycles() == 1537u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0x1111u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 9)) == 0u);

    m.stepMasterCycle();  // Cycle 1537: gap between units.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);

    m.stepMasterCycle();  // Cycle 1538: second unit, pass ends (IRQ, repeat).
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0x1111u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0x2222u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000604u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(1u));
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 9)) != 0u);
    DUET_CHECK(m.masterCycles() == 1539u);
    std::uint32_t reg = 0u;
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(1u, 4u), reg));
    DUET_CHECK(reg == 0x02000600u);
    DUET_CHECK(m.bus().read16(kArm9, dmaReg(1u, 8u), half));
    DUET_CHECK(half == 2u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 9));

    // Second HBlank is line 1 cycle 2130 + 1536 = 3666; units at 3666, 3668.
    m.runMasterCycles(2130u);  // Cycles 1539..3668.
    DUET_CHECK(m.masterCycles() == 3669u);
    // Destination restarted at DAD (0x0600); source continued at 0x0504.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0x3333u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0x4444u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000604u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(1u));
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 9)) != 0u);

    // --- Priority: lower channel index wins; higher one stays paused ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    for (unsigned i = 0u; i < 4u; ++i) {
        DUET_CHECK(m.bus().write16(kArm9, 0x02000500u + i * 2u, src[i]));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000600u + i * 2u, 0u));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000610u + i * 2u, 0u));
    }
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaArm9DisplayStart | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), 0x02000504u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 4u), 0x02000610u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u),
                               2u | kDmaArm9DisplayStart | kDmaIrq | kDmaEnable));
    DUET_CHECK(!m.arm9Dma().busy());  // Both armed for display-start.

    // No display-start edge on scanlines 0-1; the first edge is on line 2 at
    // cycle 2 * 2130 = 4260.
    const std::uint64_t displayStartCycle =
        2u * static_cast<std::uint64_t>(Machine::kDisplayCyclesPerLine);
    DUET_CHECK(displayStartCycle == 4260u);
    m.runMasterCycles(Machine::kDisplayCyclesPerLine);  // Line 0.
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(0u));
    DUET_CHECK(m.arm9Dma().enabled(1u));
    m.runMasterCycles(Machine::kDisplayCyclesPerLine);  // Line 1.
    DUET_CHECK(m.masterCycles() == displayStartCycle);
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000610u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);

    m.stepMasterCycle();  // Cycle 4260: display-start edge; DMA0 unit 1 only.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0x1111u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000610u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().busy());

    m.runMasterCycles(2u);  // Cycles 4261-4262: DMA0 unit 2 finishes.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0x2222u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000610u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.arm9Dma().enabled(0u));
    DUET_CHECK(m.arm9Dma().enabled(1u));
    DUET_CHECK(m.arm9Dma().busy());  // DMA1 was paused, still pending.
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 8)) != 0u);
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 9)) == 0u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 8));

    m.runMasterCycles(3u);  // DMA1 runs two ticks later (cycles 4263, 4265).
    DUET_CHECK(m.bus().read16(kArm9, 0x02000610u, half));
    DUET_CHECK(half == 0x3333u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000612u, half));
    DUET_CHECK(half == 0x4444u);
    DUET_CHECK(!m.arm9Dma().enabled(1u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 9)) != 0u);

    // --- Mid-pass higher-priority preemption: a later-triggered DMA0 pauses
    // an active DMA2 until DMA0's pass completes ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    for (unsigned i = 0u; i < 4u; ++i) {
        DUET_CHECK(m.bus().write16(kArm9, 0x02000500u + i * 2u, src[i]));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000600u + i * 2u, 0u));
        DUET_CHECK(m.bus().write16(kArm9, 0x02000610u + i * 2u, 0u));
    }
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 8u), 4u | kDmaIrq | kDmaEnable));
    m.runMasterCycles(3u);  // Cycles 0-2: DMA2 starts and moves unit 1.
    DUET_CHECK(m.masterCycles() == 3u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0x1111u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().channelActive(2u));

    // Arm DMA0 now; its first unit is due at cycle 4.
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000502u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000610u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u), 2u | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.arm9Dma().busy());
    m.stepMasterCycle();  // Cycle 3: neither channel moves a unit.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);
    m.stepMasterCycle();  // Cycle 4: DMA0 unit 1; DMA2 stays paused.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000610u, half));
    DUET_CHECK(half == 0x2222u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().channelActive(0u));
    DUET_CHECK(m.arm9Dma().channelActive(2u));
    m.stepMasterCycle();  // Cycle 5: DMA0 waiting; DMA2 still paused.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);
    m.stepMasterCycle();  // Cycle 6: DMA0 unit 2 completes.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000612u, half));
    DUET_CHECK(half == 0x3333u);
    DUET_CHECK(!m.arm9Dma().enabled(0u));
    DUET_CHECK(!m.arm9Dma().channelActive(0u));
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 8)) != 0u);
    // DMA2 did not run in cycle 6 (one unit per tick, lower priority).
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().channelActive(2u));

    // DMA2 resumes: unit 2 at cycle 7, unit 3 at 9, unit 4 at 11.
    m.stepMasterCycle();  // Cycle 7.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0x2222u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000604u, half));
    DUET_CHECK(half == 0u);
    m.runMasterCycles(3u);  // Cycles 8-10: unit 3 at cycle 9.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000604u, half));
    DUET_CHECK(half == 0x3333u);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000606u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm9Dma().channelActive(2u));
    m.stepMasterCycle();  // Cycle 11: unit 4 completes DMA2.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000606u, half));
    DUET_CHECK(half == 0x4444u);
    DUET_CHECK(!m.arm9Dma().enabled(2u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 10)) != 0u);

    // --- Self-disable re-entrancy: an active channel's own write clears its
    // CNT enable bit, cancelling the pass with no further unit or IRQ ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000700u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000704u, 0x03001234u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), 0u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000700u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), dmaReg(0u, 8u)));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaUnit32 | kDmaIrq | kDmaEnable));
    m.runMasterCycles(2u);  // Immediate start delay (cycles 0-1).
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(0u));
    m.stepMasterCycle();  // Cycle 2: unit 1 writes 0 to DMA0CNT.
    DUET_CHECK(!m.arm9Dma().enabled(0u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(!m.arm9Dma().channelActive(0u));
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 8)) == 0u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(1u, 0u), word));
    DUET_CHECK(word == 0u);
    m.runMasterCycles(8u);
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(!m.arm9Dma().enabled(0u));
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 8)) == 0u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(1u, 0u), word));
    DUET_CHECK(word == 0u);  // Would hold the 2nd word if unit 2 ran.

    // --- VBlank trigger at the start of line 192 ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000500u, 0xAAAAu));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000502u, 0xBBBBu));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000600u, 0u));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000602u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 8u),
                               2u | kDmaArm9VBlank | kDmaIrq | kDmaEnable));
    DUET_CHECK(!m.arm9Dma().busy());

    const std::uint64_t vblankCycle =
        static_cast<std::uint64_t>(Machine::kDisplayVisibleLines) *
        Machine::kDisplayCyclesPerLine;
    DUET_CHECK(vblankCycle == 408960u);
    m.runMasterCycles(vblankCycle);  // Cycles 0..408959: still before VBlank.
    DUET_CHECK(m.masterCycles() == vblankCycle);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(m.arm9Dma().enabled(2u));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);

    m.runMasterCycles(3u);  // 408960 edge+unit1, 408962 unit2 completes.
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0xAAAAu);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000602u, half));
    DUET_CHECK(half == 0xBBBBu);
    DUET_CHECK(!m.arm9Dma().enabled(2u));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 10)) != 0u);

    // --- Unimplemented triggers stay armed and idle for a full frame ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000500u, 0x1111u));
    DUET_CHECK(m.bus().write16(kArm9, 0x02000600u, 0x5A5Au));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaArm9MainMemDisplay | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u),
                               2u | kDmaArm9DsCart | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(2u, 8u),
                               2u | kDmaArm9GbaCart | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(3u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(3u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(3u, 8u),
                               2u | kDmaArm9Geometry | kDmaIrq | kDmaEnable));

    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 8u),
                               2u | kDmaArm7WirelessOrGba | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(1u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(1u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(1u, 8u),
                               2u | kDmaArm7WirelessOrGba | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 8u),
                               2u | kDmaArm7DsCart | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 8u),
                               2u | kDmaArm7WirelessOrGba | kDmaIrq | kDmaEnable));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(!m.arm7Dma().busy());

    m.runMasterCycles(Machine::kDisplayFrameCycles);
    DUET_CHECK(m.masterCycles() == Machine::kDisplayFrameCycles);
    DUET_CHECK(m.bus().read16(kArm9, 0x02000600u, half));
    DUET_CHECK(half == 0x5A5Au);
    for (unsigned ch = 0u; ch < 4u; ++ch) {
        DUET_CHECK(m.arm9Dma().enabled(ch));
        DUET_CHECK(m.arm7Dma().enabled(ch));
    }
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(!m.arm7Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & 0x0F00u) == 0u);
    DUET_CHECK((m.arm7Interrupts().pending() & 0x0F00u) == 0u);

    // --- ARM7 count 0 means 0x4000; disabling an active pass cancels it ---
    m.reset();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    for (unsigned i = 0u; i < 4u; ++i) {
        DUET_CHECK(m.bus().write16(kArm7, 0x02000500u + i * 2u, src[i]));
        DUET_CHECK(m.bus().write16(kArm7, 0x02000600u + i * 2u, 0u));
    }
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(0u, 8u), kDmaIrq | kDmaEnable));  // count 0
    DUET_CHECK(m.arm7Dma().enabled(0u));
    DUET_CHECK(m.arm7Dma().busy());
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read16(kArm7, 0x02000600u, half));
    DUET_CHECK(half == 0x1111u);
    DUET_CHECK(m.bus().read16(kArm7, 0x02000602u, half));
    DUET_CHECK(half == 0x2222u);
    DUET_CHECK(m.bus().read16(kArm7, 0x02000604u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.arm7Dma().busy());  // Count 0 is not a one-unit pass.
    DUET_CHECK(m.arm7Dma().enabled(0u));
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 8)) == 0u);

    DUET_CHECK(m.bus().write16(kArm7, dmaReg(0u, 10u), 0u));  // Disable mid-pass.
    DUET_CHECK(!m.arm7Dma().enabled(0u));
    DUET_CHECK(!m.arm7Dma().busy());
    DUET_CHECK(!m.arm7Dma().channelActive(0u));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read16(kArm7, 0x02000604u, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 8)) == 0u);

    // Re-enabling restarts from SAD/DAD and delivers a full pass IRQ.
    DUET_CHECK(m.bus().write16(kArm7, dmaReg(0u, 8u), 2u));  // Short count.
    DUET_CHECK(m.bus().write16(kArm7, dmaReg(0u, 10u), 0xC000u));
    DUET_CHECK(m.arm7Dma().enabled(0u));
    DUET_CHECK(m.arm7Dma().busy());
    m.runMasterCycles(4u);
    DUET_CHECK(m.bus().read16(kArm7, 0x02000600u, half));
    DUET_CHECK(half == 0x1111u);
    DUET_CHECK(m.bus().read16(kArm7, 0x02000602u, half));
    DUET_CHECK(half == 0x2222u);
    DUET_CHECK(!m.arm7Dma().enabled(0u));
    DUET_CHECK(!m.arm7Dma().busy());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 8)) != 0u);
}

void testIpcRegistersSyncAndFifos() {
    Ipc ipc;
    InterruptController irq9(kArm9);
    InterruptController irq7(kArm7);
    ipc.attach(kArm9, &irq9);
    ipc.attach(kArm7, &irq7);
    ipc.reset();

    DUET_CHECK(ipc.readSync(kArm9) == 0u);
    DUET_CHECK(ipc.readSync(kArm7) == 0u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x0101u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x0101u);

    // --- IPCSYNC cross-CPU nibble views and sync IRQ ---
    ipc.writeSync(kArm9, 0x4A00u);  // output A, own IRQ enable
    DUET_CHECK(ipc.readSync(kArm9) == 0x4A00u);
    DUET_CHECK(ipc.readSync(kArm7) == 0x000Au);

    ipc.writeSync(kArm7, 0x6500u);  // output 5, enable, send strobe
    DUET_CHECK(ipc.readSync(kArm9) == 0x4A05u);
    DUET_CHECK(ipc.readSync(kArm7) == 0x450Au);
    DUET_CHECK(irq9.pending() == (1u << 16));
    DUET_CHECK(irq7.pending() == 0u);

    irq9.writeIf(1u << 16);
    DUET_CHECK(irq9.pending() == 0u);
    ipc.writeSync(kArm7, 0x4500u);  // No strobe: no re-raise.
    DUET_CHECK(irq9.pending() == 0u);
    ipc.writeSync(kArm7, 0x6500u);  // Strobe raises again.
    DUET_CHECK(irq9.pending() == (1u << 16));
    irq9.writeIf(1u << 16);

    // With the receiver's enable clear, a strobe does not raise its IF.
    ipc.writeSync(kArm9, 0x0A00u);
    DUET_CHECK(ipc.readSync(kArm9) == 0x0A05u);
    ipc.writeSync(kArm7, 0x6500u);
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(irq7.pending() == 0u);

    // Reserved bits read zero, bit 13 reads zero; writing all ones stores only
    // the implemented fields (and strobes the peer whose enable is set).
    ipc.writeSync(kArm9, 0xFFFFu);
    DUET_CHECK(ipc.readSync(kArm9) == 0x4F05u);
    DUET_CHECK(ipc.readSync(kArm7) == 0x450Fu);
    DUET_CHECK(irq7.pending() == (1u << 16));
    irq7.writeIf(1u << 16);

    // --- FIFO reset state, disabled send, empty read and error W1C ---
    ipc.reset();
    irq9.reset();
    irq7.reset();
    ipc.writeFifoSend(kArm9, 0x12345678u);  // Disabled: ignored, no error.
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x0101u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x0101u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0u);  // Empty read returns reset zero.
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x4101u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x0101u);
    ipc.writeFifoControl(kArm7, 0x4000u);  // W1C error.
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x0101u);

    ipc.writeFifoControl(kArm9, 0x8000u);
    ipc.writeFifoControl(kArm7, 0x8000u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8101u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8101u);

    // Ordering and status bits across the 16-word queue.
    ipc.writeFifoSend(kArm9, 0x100u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8100u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8001u);
    for (std::uint32_t i = 1u; i < Ipc::kFifoCapacity; ++i) {
        ipc.writeFifoSend(kArm9, 0x100u + i);
    }
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8102u);  // send full, recv empty
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8201u);  // send empty, recv full
    ipc.writeFifoSend(kArm9, 0xDEADu);  // Full: dropped, local error set.
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0xC102u);
    ipc.writeFifoControl(kArm9, 0xC000u);  // W1C error, keep FIFO enabled.
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8102u);

    // Disabled receiver peeks the oldest word without popping.
    ipc.writeFifoControl(kArm7, 0x0000u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x0201u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8102u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x100u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x0201u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8102u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x100u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x0201u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8102u);

    // Enabled receiver pops in order.
    ipc.writeFifoControl(kArm7, 0x8000u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8201u);
    for (std::uint32_t i = 0u; i < Ipc::kFifoCapacity; ++i) {
        DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x100u + i);
    }
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8101u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8101u);
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(irq7.pending() == 0u);

    // Empty enabled read returns the last popped word and sets error.
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x10Fu);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0xC101u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8101u);
    ipc.writeFifoControl(kArm7, 0x8000u);  // Bit 14 = 0 leaves the error set.
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0xC101u);
    ipc.writeFifoControl(kArm7, 0xC000u);  // W1C error, keep FIFO enabled.
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8101u);

    // --- Flush clears only the local send queue and the peer latch ---
    ipc.writeFifoSend(kArm9, 0xABCu);
    ipc.writeFifoSend(kArm9, 0xDEFu);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0xABCu);  // lastReceived ARM7 = 0xABC
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8100u);  // send nonempty
    ipc.writeFifoControl(kArm9, 0x8008u);  // Flush ARM9 send queue.
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8101u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8101u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0u);  // Latch was cleared.
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0xC101u);
    ipc.writeFifoControl(kArm7, 0xC000u);  // W1C error, keep FIFO enabled.
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8101u);

    // ARM7 sends to ARM9; flushing ARM9's own (empty) send queue must not
    // disturb ARM9's receive queue.
    ipc.writeFifoSend(kArm7, 0x777u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8001u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8100u);
    ipc.writeFifoControl(kArm9, 0x8008u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8001u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8100u);
    DUET_CHECK(ipc.readFifoRecv(kArm9) == 0x777u);
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8101u);
    DUET_CHECK(ipc.readFifoControl(kArm7) == 0x8101u);

    // --- Edge-triggered FIFO IRQs ---
    ipc.reset();
    irq9.reset();
    irq7.reset();
    ipc.writeFifoControl(kArm9, 0x8004u);  // enable + send-empty IRQ enable
    DUET_CHECK(irq9.pending() == (1u << 17));
    DUET_CHECK(irq7.pending() == 0u);
    irq9.writeIf(1u << 17);
    ipc.writeFifoControl(kArm9, 0x8004u);  // Condition unchanged: no re-raise.
    DUET_CHECK(irq9.pending() == 0u);

    ipc.writeFifoControl(kArm7, 0x8000u);
    ipc.writeFifoSend(kArm9, 0x111u);  // Condition goes false.
    DUET_CHECK(irq9.pending() == 0u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x111u);  // Becomes empty: rises again.
    DUET_CHECK(irq9.pending() == (1u << 17));
    irq9.writeIf(1u << 17);
    ipc.writeFifoControl(kArm9, 0x8000u);  // Disable send-empty IRQ after test.

    // Flushing a non-empty send queue raises the send-empty IF edge.
    ipc.writeFifoControl(kArm9, 0x8004u);  // Enable + send-empty IRQ enable.
    DUET_CHECK(irq9.pending() == (1u << 17));  // Queue is empty: rises.
    irq9.writeIf(1u << 17);
    ipc.writeFifoSend(kArm9, 0x555u);  // Condition goes false.
    DUET_CHECK(irq9.pending() == 0u);
    ipc.writeFifoControl(kArm9, 0x800Cu);  // Enable + IRQ enable + flush.
    DUET_CHECK(ipc.readFifoControl(kArm9) == 0x8105u);  // Bit 2 reads back.
    DUET_CHECK(irq9.pending() == (1u << 17));
    irq9.writeIf(1u << 17);
    ipc.writeFifoControl(kArm9, 0x8000u);  // Disable send-empty IRQ after test.

    ipc.writeFifoControl(kArm7, 0x8400u);  // enable + receive-not-empty enable
    DUET_CHECK(irq7.pending() == 0u);
    ipc.writeFifoSend(kArm9, 0x222u);
    DUET_CHECK(irq7.pending() == (1u << 18));
    irq7.writeIf(1u << 18);
    ipc.writeFifoSend(kArm9, 0x333u);  // Still nonempty: no re-raise.
    DUET_CHECK(irq7.pending() == 0u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x222u);
    DUET_CHECK(irq7.pending() == 0u);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x333u);  // Now empty.
    ipc.writeFifoSend(kArm9, 0x444u);  // Empty -> nonempty again: raises.
    DUET_CHECK(irq7.pending() == (1u << 18));
    irq7.writeIf(1u << 18);
    // Turning bit 10 back on while data is waiting raises on the new 0 -> 1
    // control condition.
    ipc.writeFifoControl(kArm7, 0x8000u);
    DUET_CHECK(irq7.pending() == 0u);
    ipc.writeFifoControl(kArm7, 0x8400u);
    DUET_CHECK(irq7.pending() == (1u << 18));
    irq7.writeIf(1u << 18);
    DUET_CHECK(ipc.readFifoRecv(kArm7) == 0x444u);
    DUET_CHECK(irq7.pending() == 0u);
    DUET_CHECK(irq9.pending() == 0u);
}

void testIpcAndDmaThroughMachineBusAndReset() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));

    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // --- IPCSYNC and FIFO registers through SystemBus ---
    DUET_CHECK(m.bus().write16(kArm9, kIpcSync, 0x4B00u));
    DUET_CHECK(m.bus().read16(kArm9, kIpcSync, half));
    DUET_CHECK(half == 0x4B00u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcSync, half));
    DUET_CHECK(half == 0x000Bu);
    DUET_CHECK(m.bus().write16(kArm7, kIpcSync, 0x0500u));
    DUET_CHECK(m.bus().read16(kArm9, kIpcSync, half));
    DUET_CHECK(half == 0x4B05u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcSync, half));
    DUET_CHECK(half == 0x050Bu);

    // Native widths only: SYNC/FIFOCNT halfword, SEND write-only 32-bit,
    // RECV read-only 32-bit.
    std::uint8_t byte = 0u;
    DUET_CHECK(!m.bus().read8(kArm9, kIpcSync, byte));
    DUET_CHECK(!m.bus().write8(kArm9, kIpcSync, 0u));
    DUET_CHECK(!m.bus().read32(kArm9, kIpcSync, word));
    DUET_CHECK(!m.bus().write32(kArm9, kIpcSync, 0u));
    DUET_CHECK(!m.bus().read32(kArm9, kIpcFifoControl, word));
    DUET_CHECK(!m.bus().write32(kArm9, kIpcFifoControl, 0u));
    DUET_CHECK(!m.bus().read16(kArm9, kIpcFifoSend, half));
    DUET_CHECK(!m.bus().write16(kArm9, kIpcFifoSend, 0u));
    DUET_CHECK(!m.bus().read32(kArm9, kIpcFifoSend, word));
    DUET_CHECK(!m.bus().write16(kArm9, kIpcFifoRecv, 0u));
    DUET_CHECK(!m.bus().write32(kArm9, kIpcFifoRecv, 0u));
    DUET_CHECK(!m.bus().read16(kArm9, kIpcFifoRecv, half));

    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8000u));
    DUET_CHECK(m.bus().write16(kArm7, kIpcFifoControl, 0x8000u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000500u, 0x11223344u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000504u, 0x55667788u));

    // --- ARM9 DMA0 feeds ARM7's IPCFIFORECV via IPCFIFOSEND ---
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), kIpcFifoSend));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaUnit32 | kDmaDestFixed | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 0u), word));
    DUET_CHECK(word == 0x02000500u);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 4u), word));
    DUET_CHECK(word == kIpcFifoSend);
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(0u, 8u), word));
    DUET_CHECK(word == (2u | kDmaUnit32 | kDmaDestFixed));
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(m.bus().read16(kArm9, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8100u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8001u);
    DUET_CHECK(m.bus().read32(kArm7, kIpcFifoRecv, word));
    DUET_CHECK(word == 0x11223344u);
    DUET_CHECK(m.bus().read32(kArm7, kIpcFifoRecv, word));
    DUET_CHECK(word == 0x55667788u);
    DUET_CHECK(m.bus().read16(kArm9, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8101u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8101u);

    // Empty read through the bus returns the last popped word and sets error.
    DUET_CHECK(m.bus().read32(kArm7, kIpcFifoRecv, word));
    DUET_CHECK(word == 0x55667788u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0xC101u);
    DUET_CHECK(m.bus().write16(kArm7, kIpcFifoControl, 0xC000u));
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8101u);

    // --- ARM7 DMA1 drains the FIFO by reading IPCFIFORECV ---
    DUET_CHECK(m.bus().write32(kArm9, kIpcFifoSend, 0xA1B2C3D4u));
    DUET_CHECK(m.bus().write32(kArm9, kIpcFifoSend, 0x01020304u));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000600u, 0u));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000604u, 0u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(1u, 0u), kIpcFifoRecv));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(1u, 4u), 0x02000600u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(1u, 8u),
                               2u | kDmaUnit32 | kDmaSrcFixed | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read32(kArm7, 0x02000600u, word));
    DUET_CHECK(word == 0xA1B2C3D4u);
    DUET_CHECK(m.bus().read32(kArm7, 0x02000604u, word));
    DUET_CHECK(word == 0x01020304u);
    DUET_CHECK(!m.arm7Dma().busy());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 9)) == 0u);
    DUET_CHECK(m.bus().read16(kArm9, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8101u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8101u);

    // --- DMA uses the initiating CPU's bus permissions and address view ---
    DUET_CHECK(m.bus().write32(kArm9, kDmaFillBase, 0xDEADBEEFu));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000700u, 0xFFFFFFFFu));
    DUET_CHECK(!m.bus().read32(kArm7, kDmaFillBase, word));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 0u), kDmaFillBase));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 4u), 0x02000700u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 8u),
                               1u | kDmaUnit32 | kDmaSrcFixed | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read32(kArm7, 0x02000700u, word));
    DUET_CHECK(word == 0u);  // ARM7 DMA cannot read the ARM9-only FILL register.
    DUET_CHECK(m.bus().read32(kArm9, kDmaFillBase, word));
    DUET_CHECK(word == 0xDEADBEEFu);

    // Shared WRAM view depends on the initiating CPU.
    DUET_CHECK(m.bus().write8(kArm9, kWramCnt, 1u));
    DUET_CHECK(m.bus().write32(kArm9, 0x03000000u, 0x11223344u));
    DUET_CHECK(m.bus().write32(kArm7, 0x03000000u, 0x55667788u));
    DUET_CHECK(m.bus().write32(kArm7, 0x02000710u, 0xCAFEBABEu));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 0u), 0x02000710u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 4u), 0x03000000u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 8u), 1u | kDmaUnit32 | kDmaEnable));
    m.runMasterCycles(5u);
    DUET_CHECK(m.bus().read32(kArm7, 0x03000000u, word));
    DUET_CHECK(word == 0xCAFEBABEu);
    DUET_CHECK(m.bus().read32(kArm9, 0x03000000u, word));
    DUET_CHECK(word == 0x11223344u);

    // --- IPC sync IRQ and FIFO edge IRQ through bus + line gating ---
    DUET_CHECK(m.bus().write32(kArm9, kIf, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().write32(kArm7, kIf, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().write16(kArm7, kIpcSync, 0x4500u));  // output 5 + enable
    DUET_CHECK(m.bus().write32(kArm7, kIme, 1u));
    DUET_CHECK(m.bus().write32(kArm7, kIe, 1u << 16));
    DUET_CHECK(m.bus().write16(kArm9, kIpcSync, 0x2B00u));  // output B + strobe
    DUET_CHECK(m.bus().read16(kArm9, kIpcSync, half));
    DUET_CHECK(half == 0x0B05u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcSync, half));
    DUET_CHECK(half == 0x450Bu);
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 16));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7().irqLine());
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(m.bus().write32(kArm7, kIe, 0u));
    DUET_CHECK(!m.arm7().irqLine());
    DUET_CHECK(m.bus().write32(kArm7, kIe, 1u << 16));
    DUET_CHECK(m.arm7().irqLine());
    DUET_CHECK(m.bus().write16(kArm7, kIme, 0u));
    DUET_CHECK(!m.arm7().irqLine());
    DUET_CHECK(m.bus().write16(kArm7, kIme, 1u));
    DUET_CHECK(m.arm7().irqLine());
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 16));
    DUET_CHECK(!m.arm7().irqLine());
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    // FIFO send-empty edge raises ARM9 IF17 and drives its line once enabled.
    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8004u));
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 17));
    DUET_CHECK(m.bus().write32(kArm9, kIme, 1u));
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 17));
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 17));
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8000u));
}

void testMachineResetClearsDmaAndIpc() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));

    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // Dirty IPC: outputs, enables, FIFO data, flush, last-received latch,
    // error bit and pending sync/FIFO IRQs.
    DUET_CHECK(m.bus().write16(kArm9, kIpcSync, 0x4C00u));
    DUET_CHECK(m.bus().write16(kArm7, kIpcSync, 0x4D00u));
    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8000u));
    DUET_CHECK(m.bus().write16(kArm7, kIpcFifoControl, 0x8000u));
    DUET_CHECK(m.bus().write32(kArm9, kIpcFifoSend, 0x11111111u));
    DUET_CHECK(m.bus().write32(kArm7, kIpcFifoSend, 0x22222222u));
    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8008u));  // Flush ARM9 send.
    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8004u));  // IF17 on ARM9.
    DUET_CHECK(m.bus().read32(kArm9, kIpcFifoRecv, word));
    DUET_CHECK(word == 0x22222222u);
    DUET_CHECK(m.bus().read32(kArm9, kIpcFifoRecv, word));  // Empty: error + latch.
    DUET_CHECK(word == 0x22222222u);
    DUET_CHECK(m.bus().write16(kArm9, kIpcSync, 0x2C00u));  // Strobe -> ARM7 IF16.

    // Dirty DMA: registers, FILL, and pending immediate starts on both CPUs.
    DUET_CHECK(m.bus().write32(kArm9, 0x02000500u, 0xDEADBEEFu));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000800u, 0x11111111u));
    DUET_CHECK(m.bus().write32(kArm9, 0x02000810u, 0x11111111u));
    DUET_CHECK(m.bus().write32(kArm9, kDmaFillBase, 0xFACEB00Cu));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000800u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(0u, 8u),
                               2u | kDmaUnit32 | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 4u), 0x02000810u));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(3u, 8u),
                               2u | kDmaUnit32 | kDmaIrq | kDmaEnable));
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK(m.arm7Dma().busy());
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 17));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 16));
    DUET_CHECK(m.bus().read16(kArm9, kIpcFifoControl, half));
    DUET_CHECK(half == 0xC105u);

    m.runMasterCycles(2u);
    DUET_CHECK(m.masterCycles() == 2u);
    DUET_CHECK(m.arm9Dma().busy());
    DUET_CHECK(m.arm7Dma().busy());
    DUET_CHECK(m.bus().read32(kArm9, 0x02000800u, word));
    DUET_CHECK(word == 0x11111111u);  // Still in the immediate start delay.
    DUET_CHECK(m.bus().read32(kArm9, 0x02000810u, word));
    DUET_CHECK(word == 0x11111111u);

    m.reset();
    DUET_CHECK(m.masterCycles() == 0u);
    DUET_CHECK(m.memory().hasArm9Bios());
    DUET_CHECK(m.memory().hasArm7Bios());
    for (unsigned ch = 0u; ch < 4u; ++ch) {
        std::uint32_t value = 0u;
        DUET_CHECK(m.bus().read32(kArm9, dmaReg(ch, 0u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm9, dmaReg(ch, 4u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm9, dmaReg(ch, 8u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm9, kDmaFillBase + ch * 4u, value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 0u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 4u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(m.bus().read32(kArm7, dmaReg(ch, 8u), value));
        DUET_CHECK(value == 0u);
        DUET_CHECK(!m.arm9Dma().enabled(ch));
        DUET_CHECK(!m.arm7Dma().enabled(ch));
        DUET_CHECK(!m.arm9Dma().channelActive(ch));
        DUET_CHECK(!m.arm7Dma().channelActive(ch));
    }
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK(!m.arm7Dma().busy());
    DUET_CHECK(m.bus().read16(kArm9, kIpcSync, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcSync, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(m.bus().read16(kArm9, kIpcFifoControl, half));
    DUET_CHECK(half == 0x0101u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x0101u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    DUET_CHECK(!m.arm9Interrupts().ime());
    DUET_CHECK(!m.arm7Interrupts().ime());
    DUET_CHECK(m.arm9Interrupts().ie() == 0u);
    DUET_CHECK(m.arm7Interrupts().ie() == 0u);
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(!m.arm7().irqLine());

    // Queues and last-received latches are empty/zero after reset.
    DUET_CHECK(m.bus().read32(kArm7, kIpcFifoRecv, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x4101u);
    DUET_CHECK(m.bus().write16(kArm7, kIpcFifoControl, 0x4000u));
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x0101u);

    // No stale pass resumes after reset; RAM is preserved.
    m.runMasterCycles(5u);
    DUET_CHECK(m.masterCycles() == 5u);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000800u, word));
    DUET_CHECK(word == 0x11111111u);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000810u, word));
    DUET_CHECK(word == 0x11111111u);
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    // Attachments were preserved: FIFO, sync IRQ and DMA work after reset.
    DUET_CHECK(m.bus().write16(kArm9, kIpcFifoControl, 0x8000u));
    DUET_CHECK(m.bus().write16(kArm7, kIpcFifoControl, 0x8000u));
    DUET_CHECK(m.bus().write32(kArm9, kIpcFifoSend, 0xABCD1234u));
    DUET_CHECK(m.bus().read32(kArm7, kIpcFifoRecv, word));
    DUET_CHECK(word == 0xABCD1234u);
    DUET_CHECK(m.bus().read16(kArm7, kIpcFifoControl, half));
    DUET_CHECK(half == 0x8101u);

    DUET_CHECK(m.bus().write16(kArm7, kIpcSync, 0x4100u));
    DUET_CHECK(m.bus().write32(kArm7, kIme, 1u));
    DUET_CHECK(m.bus().write32(kArm7, kIe, 1u << 16));
    DUET_CHECK(m.bus().write16(kArm9, kIpcSync, 0x2200u));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 16));
    DUET_CHECK(m.arm7().irqLine());
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 16));
    DUET_CHECK(!m.arm7().irqLine());

    DUET_CHECK(m.bus().write32(kArm9, 0x02000820u, 0u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), 0x02000500u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 4u), 0x02000820u));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u),
                               1u | kDmaUnit32 | kDmaEnable));
    m.runMasterCycles(4u);
    DUET_CHECK(m.bus().read32(kArm9, 0x02000820u, word));
    DUET_CHECK(word == 0xDEADBEEFu);
    DUET_CHECK(!m.arm9Dma().busy());
}


// ---------------------------------------------------------------------------
// Milestone 7: graphics foundations (VRAM, palettes, OAM, display, renderer)
// ---------------------------------------------------------------------------

using duet::video::DisplayController;
using duet::video::FrameBuffer;
using duet::video::FrameSink;
using duet::video::Renderer;
using duet::video::VideoMemory;

constexpr std::uint32_t kM7DispCntA = 0x04000000u;
constexpr std::uint32_t kM7DispCntB = 0x04001000u;
constexpr std::uint32_t kM7DispStat = 0x04000004u;
constexpr std::uint32_t kM7VCount = 0x04000006u;
constexpr std::uint32_t kM7BgCntA = 0x04000008u;
constexpr std::uint32_t kM7BgCntB = 0x04001008u;
constexpr std::uint32_t kM7BgOfsA = 0x04000010u;
constexpr std::uint32_t kM7BgOfsB = 0x04001010u;
constexpr std::uint32_t kM7Palette = 0x05000000u;
constexpr std::uint32_t kM7Vram = 0x06000000u;
constexpr std::uint32_t kM7ObjVram = 0x06400000u;
constexpr std::uint32_t kM7Oam = 0x07000000u;

void m7LoadSpinBios(Machine& m) {
    const auto spin9 = makeArm9SpinBios();
    const auto spin7 = makeArm7SpinBios();
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
}

void m7SetBgPalette(VideoMemory& vm, unsigned index, std::uint16_t color) {
    DUET_CHECK(vm.write16(kArm9, kM7Palette + index * 2u, color));
}

void m7SetObjPalette(VideoMemory& vm, unsigned index, std::uint16_t color) {
    DUET_CHECK(vm.write16(kArm9, kM7Palette + 0x200u + index * 2u, color));
}

void m7WriteVramBytes(VideoMemory& vm, std::uint32_t base, std::uint32_t offset,
                      const std::uint8_t* bytes, std::uint32_t count) {
    for (std::uint32_t i = 0u; i < count; i += 2u) {
        const std::uint16_t lo = bytes[i];
        const std::uint16_t hi = (i + 1u < count) ? bytes[i + 1u] : 0u;
        DUET_CHECK(vm.write16(kArm9, base + offset + i,
                              static_cast<std::uint16_t>(lo | (hi << 8))));
    }
}

void m7FillVram(VideoMemory& vm, std::uint32_t base, std::uint32_t offset,
                std::uint8_t value, std::uint32_t byteCount) {
    for (std::uint32_t i = 0u; i < byteCount; i += 2u) {
        const std::uint16_t pair = static_cast<std::uint16_t>(value | (value << 8));
        DUET_CHECK(vm.write16(kArm9, base + offset + i, pair));
    }
}

void m7WriteBg16(VideoMemory& vm, std::uint32_t offset, std::uint16_t value) {
    DUET_CHECK(vm.write16(kArm9, kM7Vram + offset, value));
}

void m7WriteOamEntry(VideoMemory& vm, unsigned index, std::uint16_t attr0,
                     std::uint16_t attr1, std::uint16_t attr2) {
    const std::uint32_t base = static_cast<std::uint32_t>(index) * 8u;
    DUET_CHECK(vm.write16(kArm9, kM7Oam + base, attr0));
    DUET_CHECK(vm.write16(kArm9, kM7Oam + base + 2u, attr1));
    DUET_CHECK(vm.write16(kArm9, kM7Oam + base + 4u, attr2));
    DUET_CHECK(vm.write16(kArm9, kM7Oam + base + 6u, 0u));
}

// ---------------------------------------------------------------------------
// Milestone 11: graphics completion helpers
// ---------------------------------------------------------------------------

constexpr std::uint32_t kM11PaletteB = 0x05000400u;
constexpr std::uint32_t kM11OamB = 0x07000400u;
constexpr std::uint32_t kM11VramB = 0x06200000u;
constexpr std::uint32_t kM11ObjVramB = 0x06600000u;

void m11WriteReg16(Machine& m, std::uint32_t address, std::uint16_t value) {
    DUET_CHECK(m.bus().write16(kArm9, address, value));
}

void m11WriteReg32(Machine& m, std::uint32_t address, std::uint32_t value) {
    DUET_CHECK(m.bus().write32(kArm9, address, value));
}

void m11SetBgPalette(VideoMemory& vm, unsigned engine, unsigned index,
                     std::uint16_t color) {
    const std::uint32_t base = engine == 0u ? 0x05000000u : kM11PaletteB;
    DUET_CHECK(vm.write16(kArm9, base + index * 2u, color));
}

void m11SetObjPalette(VideoMemory& vm, unsigned engine, unsigned index,
                      std::uint16_t color) {
    const std::uint32_t base = engine == 0u ? 0x05000200u : 0x05000600u;
    DUET_CHECK(vm.write16(kArm9, base + index * 2u, color));
}

void m11WriteVram16(VideoMemory& vm, std::uint32_t address,
                    std::uint16_t value) {
    DUET_CHECK(vm.write16(kArm9, address, value));
}

void m11WriteVramBytes(VideoMemory& vm, std::uint32_t address,
                       const std::uint8_t* bytes, std::uint32_t count) {
    for (std::uint32_t i = 0u; i < count; i += 2u) {
        const std::uint16_t lo = bytes[i];
        const std::uint16_t hi = (i + 1u < count) ? bytes[i + 1u] : 0u;
        DUET_CHECK(vm.write16(kArm9, address + i,
                              static_cast<std::uint16_t>(lo | (hi << 8))));
    }
}

void m11FillVram(VideoMemory& vm, std::uint32_t address, std::uint8_t value,
                 std::uint32_t byteCount) {
    for (std::uint32_t i = 0u; i < byteCount; i += 2u) {
        const std::uint16_t pair =
            static_cast<std::uint16_t>(value | (value << 8));
        DUET_CHECK(vm.write16(kArm9, address + i, pair));
    }
}

void m11WriteOamEntry(VideoMemory& vm, unsigned engine, unsigned index,
                      std::uint16_t attr0, std::uint16_t attr1,
                      std::uint16_t attr2) {
    const std::uint32_t base =
        (engine == 0u ? 0x07000000u : kM11OamB) + index * 8u;
    DUET_CHECK(vm.write16(kArm9, base, attr0));
    DUET_CHECK(vm.write16(kArm9, base + 2u, attr1));
    DUET_CHECK(vm.write16(kArm9, base + 4u, attr2));
    DUET_CHECK(vm.write16(kArm9, base + 6u, 0u));
}

void m11DisableOamFrom(VideoMemory& vm, unsigned engine, unsigned first) {
    for (unsigned index = first; index < 128u; ++index) {
        m11WriteOamEntry(vm, engine, index, 0x0200u, 0u, 0u);
    }
}

void m11WriteOamHalfword(VideoMemory& vm, unsigned engine,
                         std::uint32_t byteOffset, std::uint16_t value) {
    DUET_CHECK(vm.write16(
        kArm9, (engine == 0u ? 0x07000000u : kM11OamB) + byteOffset, value));
}

void m11MapBank(VideoMemory& vm, unsigned bank, std::uint8_t value) {
    vm.writeBankControl(bank, value);
    DUET_CHECK(vm.readBankControl(bank) == (value & VideoMemory::kBankMasks[bank]));
}

void testM7VramBankControlsPalettesAndOam() {
    Machine m;
    SystemBus& bus = m.bus();
    VideoMemory& vm = m.videoMemory();
    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // Every VRAMCNT register accepts only its implemented bits (GBATEK
    // masks), is ARM9-only, and is an 8-bit register.
    const std::uint8_t expectedMasks[VideoMemory::kBankCount] = {
        0x9Bu, 0x9Bu, 0x9Fu, 0x9Fu, 0x87u, 0x9Fu, 0x9Fu, 0x83u, 0x83u,
    };
    for (unsigned bank = 0u; bank < VideoMemory::kBankCount; ++bank) {
        const std::uint32_t address = VideoMemory::kBankControlAddresses[bank];
        DUET_CHECK(vm.readBankControl(bank) == 0u);
        DUET_CHECK(bus.write8(kArm9, address, 0xFFu));
        DUET_CHECK(vm.readBankControl(bank) == expectedMasks[bank]);
        DUET_CHECK(bus.read8(kArm9, address, byte));
        DUET_CHECK(byte == expectedMasks[bank]);
        DUET_CHECK(bus.write8(kArm9, address, 0x00u));
        DUET_CHECK(vm.readBankControl(bank) == 0u);
    }

    // Aligned 16/32-bit ARM9 accesses decompose across the addressed
    // VRAMCNT bytes (HeartGold writes VRAMCNT_A-D with one word). A word at
    // 0x04000244 also reaches WRAMCNT at 0x04000247; a word at 0x04000248
    // ignores its unused high half. ARM7 byte ownership is unchanged.
    DUET_CHECK(bus.write16(kArm9, 0x04000240u, 0x8281u));
    DUET_CHECK(vm.readBankControl(0u) == 0x81u);
    DUET_CHECK(vm.readBankControl(1u) == 0x82u);
    DUET_CHECK(bus.read16(kArm9, 0x04000240u, half) && half == 0x8281u);
    DUET_CHECK(bus.write32(kArm9, 0x04000240u, 0x84838281u));
    DUET_CHECK(vm.readBankControl(0u) == 0x81u);
    DUET_CHECK(vm.readBankControl(1u) == 0x82u);
    DUET_CHECK(vm.readBankControl(2u) == 0x83u);
    DUET_CHECK(vm.readBankControl(3u) == 0x84u);
    DUET_CHECK(bus.read32(kArm9, 0x04000240u, word) && word == 0x84838281u);
    DUET_CHECK(bus.write16(kArm9, 0x04000244u, 0x8587u));
    DUET_CHECK(vm.readBankControl(4u) == 0x87u);
    DUET_CHECK(vm.readBankControl(5u) == 0x85u);
    DUET_CHECK(bus.read16(kArm9, 0x04000244u, half) && half == 0x8587u);
    DUET_CHECK(bus.write32(kArm9, 0x04000244u, 0x03020101u));
    DUET_CHECK(vm.readBankControl(4u) == 0x01u);
    DUET_CHECK(vm.readBankControl(5u) == 0x01u);
    DUET_CHECK(vm.readBankControl(6u) == 0x02u);
    DUET_CHECK(m.memory().wramControl() == 0x03u);
    DUET_CHECK(bus.read32(kArm9, 0x04000244u, word) && word == 0x03020101u);
    DUET_CHECK(bus.write16(kArm9, 0x04000248u, 0x8381u));
    DUET_CHECK(vm.readBankControl(7u) == 0x81u);
    DUET_CHECK(vm.readBankControl(8u) == 0x83u);
    DUET_CHECK(bus.read16(kArm9, 0x04000248u, half) && half == 0x8381u);
    DUET_CHECK(bus.write32(kArm9, 0x04000248u, 0xFFFFFFFFu));
    DUET_CHECK(vm.readBankControl(7u) == 0x83u);
    DUET_CHECK(vm.readBankControl(8u) == 0x83u);
    DUET_CHECK(bus.read32(kArm9, 0x04000248u, word) && word == 0x00008383u);
    DUET_CHECK(!bus.read16(kArm7, 0x04000240u, half));
    DUET_CHECK(!bus.write16(kArm7, 0x04000240u, 0xFFFFu));
    DUET_CHECK(!bus.read32(kArm7, 0x04000240u, word));
    DUET_CHECK(!bus.write32(kArm7, 0x04000240u, 0xFFFFFFFFu));
    DUET_CHECK(bus.write32(kArm9, 0x04000240u, 0u));
    DUET_CHECK(bus.write32(kArm9, 0x04000244u, 0u));
    DUET_CHECK(bus.write32(kArm9, 0x04000248u, 0u));
    DUET_CHECK(m.memory().wramControl() == 0u);
    for (unsigned bank = 0u; bank < VideoMemory::kBankCount; ++bank) {
        DUET_CHECK(vm.readBankControl(bank) == 0u);
    }
    DUET_CHECK(!bus.write8(kArm7, VideoMemory::kBankControlAddresses[1], 0x81u));
    DUET_CHECK(!bus.read8(kArm7, VideoMemory::kBankControlAddresses[1], byte));
    DUET_CHECK(!bus.write8(kArm7, 0x04000248u, 0x81u));
    DUET_CHECK(!bus.write8(kArm7, 0x04000249u, 0x81u));
    DUET_CHECK(vm.readBankControl(0u) == 0u);

    // ARM7 VRAMSTAT shares 0x04000240 with ARM9 VRAMCNT_A. Writes are
    // accepted and ignored; reads never expose VRAMCNT_A.
    DUET_CHECK(bus.read8(kArm7, 0x04000240u, byte) && byte == 0u);
    DUET_CHECK(bus.write8(kArm7, 0x04000240u, 0xFFu));
    DUET_CHECK(vm.readBankControl(0u) == 0u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
    DUET_CHECK(bus.read8(kArm7, 0x04000240u, byte) && byte == 0u);
    // VRAMSTAT bit 0/1 reflect C/D enabled in mode 2 regardless of OFS.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x82u));
    DUET_CHECK(bus.read8(kArm7, 0x04000240u, byte) && byte == 0x01u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[3], 0x92u));
    DUET_CHECK(bus.read8(kArm7, 0x04000240u, byte) && byte == 0x03u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x84u));
    DUET_CHECK(bus.read8(kArm7, 0x04000240u, byte) && byte == 0x02u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[3], 0x00u));
    DUET_CHECK(bus.read8(kArm7, 0x04000240u, byte) && byte == 0x00u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x00u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x00u));

    // Standard palette RAM: ARM9 16/32-bit writes, 2 KiB mirror, Engine A/B
    // BG and OBJ halves, and ARM9 8-bit writes accepted but ignored.
    DUET_CHECK(bus.write16(kArm9, kM7Palette + 0u, 0x001Fu));
    DUET_CHECK(bus.read16(kArm9, kM7Palette + 0u, half) && half == 0x001Fu);
    DUET_CHECK(bus.read16(kArm9, kM7Palette + 0x800u, half) && half == 0x001Fu);
    DUET_CHECK(bus.write16(kArm9, kM7Palette + 0x802u, 0x03E0u));
    DUET_CHECK(bus.read16(kArm9, kM7Palette + 2u, half) && half == 0x03E0u);
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineA, 0u) == 0x001Fu);
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineA, 1u) == 0x03E0u);
    DUET_CHECK(bus.read8(kArm9, kM7Palette + 0u, byte) && byte == 0x1Fu);
    DUET_CHECK(bus.read8(kArm9, kM7Palette + 1u, byte) && byte == 0x00u);
    DUET_CHECK(bus.write8(kArm9, kM7Palette + 0u, 0xFFu));
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineA, 0u) == 0x001Fu);
    DUET_CHECK(bus.write16(kArm9, kM7Palette + 0x200u, 0x7C00u));
    DUET_CHECK(vm.objPaletteColor(VideoMemory::kEngineA, 0u) == 0x7C00u);
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineA, 0u) == 0x001Fu);
    DUET_CHECK(bus.write32(kArm9, kM7Palette + 0x400u, 0x12345678u));
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineB, 0u) == 0x5678u);
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineB, 1u) == 0x1234u);
    DUET_CHECK(bus.write16(kArm9, kM7Palette + 0x600u, 0x7FFFu));
    DUET_CHECK(vm.objPaletteColor(VideoMemory::kEngineB, 0u) == 0x7FFFu);
    DUET_CHECK(vm.objPaletteColor(VideoMemory::kEngineA, 0u) == 0x7C00u);
    DUET_CHECK(!bus.read16(kArm7, kM7Palette, half));
    DUET_CHECK(!bus.write16(kArm7, kM7Palette, 0u));
    DUET_CHECK(!bus.write32(kArm7, kM7Palette, 0u));

    // OAM: 16/32-bit ARM9 writes, 2 KiB mirror, Engine B OAM at +0x400,
    // ARM9 8-bit writes ignored, ARM7 rejected.
    DUET_CHECK(bus.write16(kArm9, kM7Oam, 0xABCDu));
    DUET_CHECK(bus.read16(kArm9, kM7Oam, half) && half == 0xABCDu);
    DUET_CHECK(bus.read16(kArm9, kM7Oam + 0x800u, half) && half == 0xABCDu);
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineA, 0u) == 0xABCDu);
    DUET_CHECK(bus.write32(kArm9, kM7Oam + 4u, 0x11223344u));
    DUET_CHECK(bus.read8(kArm9, kM7Oam + 4u, byte) && byte == 0x44u);
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineA, 4u) == 0x3344u);
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineA, 6u) == 0x1122u);
    DUET_CHECK(bus.write16(kArm9, kM7Oam + 0x400u, 0x5566u));
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineB, 0u) == 0x5566u);
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineA, 0u) == 0xABCDu);
    DUET_CHECK(bus.read16(kArm9, kM7Oam + 0xC00u, half) && half == 0x5566u);
    DUET_CHECK(bus.write8(kArm9, kM7Oam, 0xFFu));
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineA, 0u) == 0xABCDu);
    DUET_CHECK(!bus.read16(kArm7, kM7Oam, half));
    DUET_CHECK(!bus.write16(kArm7, kM7Oam, 0u));

    // Reset clears VRAMCNT and display registers but keeps VRAM, palette,
    // and OAM contents.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
    DUET_CHECK(bus.write32(kArm9, kM7Vram, 0xCAFEBABEu));
    DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010400u));
    DUET_CHECK(bus.write16(kArm9, kM7BgOfsA, 0x0012u));
    m.reset();
    DUET_CHECK(vm.readBankControl(0u) == 0u);
    DUET_CHECK(bus.read32(kArm9, kM7Vram, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kM7DispCntA, word) && word == 0u);
    DUET_CHECK(bus.read16(kArm9, kM7BgOfsA, half) && half == 0u);
    DUET_CHECK(vm.bgPaletteColor(VideoMemory::kEngineA, 0u) == 0x001Fu);
    DUET_CHECK(vm.oamHalfword(VideoMemory::kEngineA, 0u) == 0xABCDu);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
    DUET_CHECK(bus.read32(kArm9, kM7Vram, word) && word == 0xCAFEBABEu);
}

void testM7VramMappingOverlapAndWindowRules() {
    Machine m;
    SystemBus& bus = m.bus();
    VideoMemory& vm = m.videoMemory();
    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // Bank A in Engine A BG mode at 0x06000000. ARM9 8-bit writes are
    // accepted and ignored; 16/32-bit writes work.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
    DUET_CHECK(bus.write8(kArm9, kM7Vram, 0xEEu));
    DUET_CHECK(bus.read8(kArm9, kM7Vram, byte) && byte == 0u);
    DUET_CHECK(bus.write32(kArm9, kM7Vram, 0x11223344u));
    DUET_CHECK(bus.read32(kArm9, kM7Vram, word) && word == 0x11223344u);
    DUET_CHECK(bus.read8(kArm9, kM7Vram + 1u, byte) && byte == 0x33u);
    DUET_CHECK(bus.write16(kArm9, kM7Vram + 4u, 0xBEEFu));
    DUET_CHECK(bus.read16(kArm9, kM7Vram + 4u, half) && half == 0xBEEFu);
    // LCDC alias is only for mode 0; mode 1 is not visible at 0x06800000.
    DUET_CHECK(bus.read32(kArm9, 0x06800000u, word) && word == 0u);
    // Tail of the 512 KiB Engine A BG window is unmapped (reads zero).
    DUET_CHECK(bus.read32(kArm9, 0x06020000u, word) && word == 0u);
    // Bank B OFS 1 occupies the next 128 KiB without disturbing bank A.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[1], 0x89u));
    DUET_CHECK(bus.write32(kArm9, 0x06020000u, 0x55667788u));
    DUET_CHECK(bus.read32(kArm9, 0x06020000u, word) && word == 0x55667788u);
    DUET_CHECK(bus.read32(kArm9, kM7Vram, word) && word == 0x11223344u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x00u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[1], 0x00u));

    // Bank E (64 KiB): OFS is ignored; only slots 0-3 are mapped.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[4], 0x89u));
    DUET_CHECK(bus.write32(kArm9, 0x06008000u, 0xA1B2C3D4u));
    DUET_CHECK(bus.read32(kArm9, 0x06008000u, word) && word == 0xA1B2C3D4u);
    DUET_CHECK(bus.read32(kArm9, 0x06010000u, word) && word == 0u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[4], 0x00u));

    // Bank F at OFS 0 -> slots 0 and 2 (0x0000/0x8000), mirroring the
    // 16 KiB bank across each 32 KiB block.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[5], 0x81u));
    DUET_CHECK(bus.write16(kArm9, 0x06000000u, 0x1234u));
    DUET_CHECK(bus.read16(kArm9, 0x06008000u, half) && half == 0x1234u);
    DUET_CHECK(bus.read32(kArm9, 0x06004000u, word) && word == 0u);
    // F at OFS 1 -> slots 1 and 3 (0x4000/0xC000); slot 0 is unmapped.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[5], 0x89u));
    DUET_CHECK(bus.write16(kArm9, 0x06004000u, 0x5678u));
    DUET_CHECK(bus.read16(kArm9, 0x0600C000u, half) && half == 0x5678u);
    DUET_CHECK(bus.read32(kArm9, 0x06000000u, word) && word == 0u);
    // G at OFS 2 -> slots 4 and 6 (0x10000/0x18000).
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[6], 0x91u));
    DUET_CHECK(bus.write16(kArm9, 0x06010000u, 0x9ABCu));
    DUET_CHECK(bus.read16(kArm9, 0x06018000u, half) && half == 0x9ABCu);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[5], 0x00u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[6], 0x00u));

    // Bank A in Engine A OBJ mode. OFS bit 1 is prohibited for OBJ banks and
    // leaves the window unmapped; texture mode 3 is also unmapped.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x82u));
    DUET_CHECK(bus.write32(kArm9, kM7ObjVram, 0xDEADBEEFu));
    DUET_CHECK(bus.read32(kArm9, kM7ObjVram, word) && word == 0xDEADBEEFu);
    DUET_CHECK(vm.readObjByte(VideoMemory::kEngineA, 0u) == 0xEFu);
    DUET_CHECK(vm.readBgByte(VideoMemory::kEngineA, 0u) == 0u);
    DUET_CHECK(bus.read32(kArm9, kM7Vram, word) && word == 0u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x92u));
    DUET_CHECK(bus.read32(kArm9, kM7ObjVram, word) && word == 0u);
    DUET_CHECK(bus.write32(kArm9, kM7ObjVram, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm9, kM7ObjVram, word) && word == 0u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x83u));
    DUET_CHECK(bus.write32(kArm9, kM7Vram, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm9, kM7Vram, word) && word == 0u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x00u));

    // Bank C + D in ARM7 work-RAM mode: OFS 1 appears at 0x06020000 for
    // ARM7 and accepts 8-bit writes; invisible to ARM9's Engine A window.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x8Au));
    DUET_CHECK(bus.write8(kArm7, 0x06020000u, 0x5Au));
    DUET_CHECK(bus.read8(kArm7, 0x06020000u, byte) && byte == 0x5Au);
    DUET_CHECK(bus.write16(kArm7, 0x06020002u, 0x1234u));
    DUET_CHECK(bus.read16(kArm7, 0x06020002u, half) && half == 0x1234u);
    DUET_CHECK(bus.read8(kArm9, 0x06020000u, byte) && byte == 0u);
    // Prohibited OFS.1 for ARM7 work RAM leaves the window unmapped.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x92u));
    DUET_CHECK(bus.read8(kArm7, 0x06020000u, byte) && byte == 0u);
    DUET_CHECK(bus.write8(kArm7, 0x06020000u, 0xFFu));
    DUET_CHECK(bus.read8(kArm7, 0x06020000u, byte) && byte == 0u);
    // Bank D at OFS 0 gives ARM7 its own 128 KiB window.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[3], 0x82u));
    DUET_CHECK(bus.write8(kArm7, 0x06000000u, 0x77u));
    DUET_CHECK(bus.read8(kArm7, 0x06000000u, byte) && byte == 0x77u);
    // Move C to Engine B BG mode: ARM7's earlier bytes remain in the bank
    // and become visible at 0x06200000.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x84u));
    DUET_CHECK(bus.read8(kArm9, 0x06200000u, byte) && byte == 0x5Au);
    DUET_CHECK(bus.read8(kArm9, 0x06200002u, byte) && byte == 0x34u);
    // Bank D to Engine B OBJ mode at 0x06600000.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[3], 0x84u));
    DUET_CHECK(bus.write8(kArm7, 0x06000000u, 0x99u));  // unmapped: ignored
    DUET_CHECK(bus.write32(kArm9, 0x06600000u, 0x0BADF00Du));
    DUET_CHECK(vm.readObjByte(VideoMemory::kEngineB, 0u) == 0x0Du);
    DUET_CHECK(bus.read8(kArm9, 0x06200000u, byte) && byte == 0x5Au);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x00u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[3], 0x00u));

    // Overlap: two banks in the same Engine A BG slot read as the bitwise OR
    // and receive broadcast writes.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x89u));
    DUET_CHECK(bus.write16(kArm9, 0x06020000u, 0x0030u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x00u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
    DUET_CHECK(bus.write16(kArm9, 0x06000000u, 0x0005u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x81u));
    DUET_CHECK(bus.read16(kArm9, 0x06000000u, half) && half == 0x0035u);
    DUET_CHECK(bus.write16(kArm9, 0x06000000u, 0x0040u));
    DUET_CHECK(bus.read16(kArm9, 0x06000000u, half) && half == 0x0040u);
    // Removing one bank leaves the surviving bank's copy.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[2], 0x00u));
    DUET_CHECK(bus.read16(kArm9, 0x06000000u, half) && half == 0x0040u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x00u));

    // LCDC plain ARM9 view: fixed bank offsets, mode-0 banks only, distinct
    // 16 KiB chunks, 8-bit writes ignored.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x80u));
    DUET_CHECK(bus.write32(kArm9, 0x06800000u, 0x13579BDFu));
    DUET_CHECK(bus.read32(kArm9, 0x06000000u, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x06800000u, word) && word == 0x13579BDFu);
    DUET_CHECK(bus.write32(kArm9, 0x0680C000u, 0x2468ACE0u));
    DUET_CHECK(bus.read32(kArm9, 0x0680C000u, word) && word == 0x2468ACE0u);
    DUET_CHECK(bus.read32(kArm9, 0x06800000u, word) && word == 0x13579BDFu);
    DUET_CHECK(bus.read32(kArm9, 0x06810000u, word) && word == 0u);
    DUET_CHECK(bus.write8(kArm9, 0x06800010u, 0xAAu));
    DUET_CHECK(bus.read32(kArm9, 0x06800010u, word) && word == 0u);
    DUET_CHECK(bus.write16(kArm9, 0x06800010u, 0xBEEFu));
    DUET_CHECK(bus.read16(kArm9, 0x06800010u, half) && half == 0xBEEFu);
    // Switching bank A away from mode 0 hides it from the LCDC view.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
    DUET_CHECK(bus.read32(kArm9, 0x06800000u, word) && word == 0u);
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x00u));
    // Bank I (16 KiB) is fixed at 0x068A0000; beyond the LCDC window is empty.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[8], 0x80u));
    DUET_CHECK(bus.write16(kArm9, 0x068A0000u, 0x2468u));
    DUET_CHECK(bus.read16(kArm9, 0x068A0000u, half) && half == 0x2468u);
    DUET_CHECK(bus.read16(kArm9, 0x068A4000u, half) && half == 0u);
    DUET_CHECK(bus.write16(kArm9, 0x068A4000u, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm9, 0x068A4000u, half) && half == 0u);

    // Engine B BG/OBJ via H and I slots and their mirrors.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[7], 0x81u));
    DUET_CHECK(bus.write32(kArm9, 0x06200000u, 0x0A0B0C0Du));
    DUET_CHECK(bus.read32(kArm9, 0x06210000u, word) && word == 0x0A0B0C0Du);
    DUET_CHECK(bus.read32(kArm9, 0x06214000u, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x06204000u, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x06208000u, word) && word == 0u);
    DUET_CHECK(vm.readBgByte(VideoMemory::kEngineB, 0u) == 0x0Du);
    // Bank I in Engine B BG mode occupies slots 2, 3, 6 and 7.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[8], 0x81u));
    DUET_CHECK(bus.write16(kArm9, 0x06208000u, 0x1357u));
    DUET_CHECK(bus.read16(kArm9, 0x0620C000u, half) && half == 0x1357u);
    DUET_CHECK(bus.read16(kArm9, 0x06218000u, half) && half == 0x1357u);
    DUET_CHECK(bus.read16(kArm9, 0x06200000u, half) && half == 0x0C0Du);
    // Bank I in Engine B OBJ mode mirrors its 16 KiB across the 128 KiB window.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[8], 0x82u));
    DUET_CHECK(bus.write16(kArm9, 0x06600000u, 0x55AAu));
    DUET_CHECK(bus.read16(kArm9, 0x06604000u, half) && half == 0x55AAu);
    DUET_CHECK(bus.read16(kArm9, 0x0661C000u, half) && half == 0x55AAu);
    DUET_CHECK(vm.readObjByte(VideoMemory::kEngineB, 0u) == 0xAAu);
    // H accepts only modes 0, 1, 3; I accepts modes 0, 1, 2, 3. Mode 2 on H
    // and extended-palette mode 3 on I are unmapped.
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[7], 0x82u));
    DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[8], 0x83u));
    DUET_CHECK(bus.read32(kArm9, 0x06200000u, word) && word == 0u);
    DUET_CHECK(bus.read16(kArm9, 0x06600000u, half) && half == 0u);
}

void testPowerControlRegistersThroughSystemBus() {
    constexpr std::uint32_t kPowerCnt = DisplayController::kPowerCntAddress;
    Machine m;
    SystemBus& bus = m.bus();
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;
    std::uint8_t byte = 0u;

    // Reset clears both CPU-specific views of 0x04000304.
    DUET_CHECK(bus.read16(kArm9, kPowerCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kPowerCnt, word) && word == 0u);
    DUET_CHECK(bus.read16(kArm7, kPowerCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm7, kPowerCnt, word) && word == 0u);

    // POWCNT1 (ARM9) implements bits 0, 1, 2, 3, 9 and 15 only. This is the
    // halfword read/OR/write sequence HeartGold uses during startup.
    DUET_CHECK(bus.write16(kArm9, kPowerCnt, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm9, kPowerCnt, half) && half == 0x820Fu);
    DUET_CHECK(bus.read32(kArm9, kPowerCnt, word) && word == 0x0000820Fu);
    DUET_CHECK(m.display().readPowerCnt1() == 0x820Fu);

    // POWCNT2 (ARM7) is a separate view at the same address and implements
    // only bits 0-1; writes to one CPU do not affect the other.
    DUET_CHECK(bus.read16(kArm7, kPowerCnt, half) && half == 0u);
    DUET_CHECK(bus.write16(kArm7, kPowerCnt, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm7, kPowerCnt, half) && half == 0x0003u);
    DUET_CHECK(bus.read32(kArm7, kPowerCnt, word) && word == 0x00000003u);
    DUET_CHECK(m.display().readPowerCnt2() == 0x0003u);
    DUET_CHECK(bus.read16(kArm9, kPowerCnt, half) && half == 0x820Fu);

    // Word writes mask the low half and ignore the unused upper half.
    DUET_CHECK(bus.write32(kArm9, kPowerCnt, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm9, kPowerCnt, word) && word == 0x0000820Fu);
    DUET_CHECK(bus.write32(kArm7, kPowerCnt, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm7, kPowerCnt, word) && word == 0x00000003u);

    // Clear individual documented bits; unused bits never become set.
    DUET_CHECK(bus.write16(kArm9, kPowerCnt, 0x8001u));
    DUET_CHECK(bus.read16(kArm9, kPowerCnt, half) && half == 0x8001u);
    DUET_CHECK(bus.write16(kArm7, kPowerCnt, 0x0001u));
    DUET_CHECK(bus.read16(kArm7, kPowerCnt, half) && half == 0x0001u);

    // Both are 16-bit registers; byte accesses are rejected without change.
    DUET_CHECK(!bus.read8(kArm9, kPowerCnt, byte));
    DUET_CHECK(!bus.write8(kArm9, kPowerCnt, 0xFFu));
    DUET_CHECK(!bus.read8(kArm7, kPowerCnt, byte));
    DUET_CHECK(!bus.write8(kArm7, kPowerCnt, 0xFFu));
    DUET_CHECK(bus.read16(kArm9, kPowerCnt, half) && half == 0x8001u);
    DUET_CHECK(bus.read16(kArm7, kPowerCnt, half) && half == 0x0001u);

    // Reset aborts stored state back to zero for both registers.
    m.reset();
    DUET_CHECK(bus.read16(kArm9, kPowerCnt, half) && half == 0u);
    DUET_CHECK(bus.read16(kArm7, kPowerCnt, half) && half == 0u);
}

void testGeometryStatusRegisterStub() {
    constexpr std::uint32_t kGxStat = DisplayController::kGxStatAddress;
    constexpr std::uint32_t kEmpty = DisplayController::kGxStatFifoLessThanHalf |
                                     DisplayController::kGxStatFifoEmpty;
    Machine m;
    SystemBus& bus = m.bus();
    std::uint32_t word = 0u;
    std::uint16_t half = 0u;
    std::uint8_t byte = 0u;

    // GXSTAT is an ARM9-only 32-bit register. With no geometry engine or
    // command FIFO modeled, it reports the FIFO as empty and less than half
    // full, with no busy flags and a clear stack error at reset.
    DUET_CHECK(bus.read32(kArm9, kGxStat, word) && word == kEmpty);
    DUET_CHECK(!bus.read32(kArm7, kGxStat, word));
    DUET_CHECK(!bus.write32(kArm7, kGxStat, 0xC0000000u));
    DUET_CHECK(!bus.read16(kArm9, kGxStat, half));
    DUET_CHECK(!bus.write16(kArm9, kGxStat, 0xFFFFu));
    DUET_CHECK(!bus.read16(kArm9, kGxStat + 2u, half));
    DUET_CHECK(!bus.read8(kArm9, kGxStat, byte));
    DUET_CHECK(!bus.write8(kArm9, kGxStat, 0xFFu));

    // Bits 30-31 are the stored FIFO IRQ mode; all other writable bits are
    // ignored, and bits 25-26 always describe the empty stub FIFO.
    DUET_CHECK(bus.write32(kArm9, kGxStat, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm9, kGxStat, word));
    DUET_CHECK(word == (0xC0000000u | kEmpty));
    DUET_CHECK(m.display().readGxStat() == (0xC0000000u | kEmpty));
    DUET_CHECK(bus.write32(kArm9, kGxStat, 0x40000000u));
    DUET_CHECK(bus.read32(kArm9, kGxStat, word));
    DUET_CHECK(word == (0x40000000u | kEmpty));
    // Writing bit 15 (stack-error acknowledge) does not make it readable.
    DUET_CHECK(bus.write32(kArm9, kGxStat, 0x00008000u));
    DUET_CHECK(bus.read32(kArm9, kGxStat, word) && word == kEmpty);

    // Reset clears the stored IRQ mode and restores the stub's idle status.
    DUET_CHECK(bus.write32(kArm9, kGxStat, 0x80000000u));
    m.reset();
    DUET_CHECK(bus.read32(kArm9, kGxStat, word) && word == kEmpty);
}

void testM7DisplayRegistersAndTiming() {
    Machine m;
    SystemBus& bus = m.bus();
    DisplayController& display = m.display();
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // DISPCNT Engine A/B: ARM9-only 16/32-bit; Engine B masks reserved bits.
    DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm9, kM7DispCntA, word) && word == 0xFFFFFFFFu);
    DUET_CHECK(bus.write32(kArm9, kM7DispCntB, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm9, kM7DispCntB, word) && word == 0xC0B1FFF7u);
    DUET_CHECK(display.readDispCnt(DisplayController::kEngineA) == 0xFFFFFFFFu);
    DUET_CHECK(!bus.read32(kArm7, kM7DispCntA, word));
    DUET_CHECK(!bus.write32(kArm7, kM7DispCntA, 0u));
    // Halfword reads/writes touch only their half and preserve the other;
    // ARM7 accesses are rejected for both widths.
    DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010100u));
    DUET_CHECK(bus.read16(kArm9, kM7DispCntA, half) && half == 0x0100u);
    DUET_CHECK(bus.read16(kArm9, kM7DispCntA + 2u, half) && half == 0x0001u);
    DUET_CHECK(bus.write16(kArm9, kM7DispCntA + 2u, 0x1234u));
    DUET_CHECK(bus.read32(kArm9, kM7DispCntA, word) && word == 0x12340100u);
    DUET_CHECK(bus.write16(kArm9, kM7DispCntA, 0xABCDu));
    DUET_CHECK(bus.read32(kArm9, kM7DispCntA, word) && word == 0x1234ABCDu);
    DUET_CHECK(display.readDispCnt(DisplayController::kEngineA) == 0x1234ABCDu);
    DUET_CHECK(!bus.read16(kArm7, kM7DispCntA, half));
    DUET_CHECK(!bus.write16(kArm7, kM7DispCntA, 0u));
    // Engine B applies its reserved-bit mask to halfword writes as well.
    DUET_CHECK(bus.write16(kArm9, kM7DispCntB + 2u, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm9, kM7DispCntB + 2u, half) && half == 0xC0B1u);
    DUET_CHECK(bus.read32(kArm9, kM7DispCntB, word) && word == 0xC0B1FFF7u);
    DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0u));
    DUET_CHECK(bus.write32(kArm9, kM7DispCntB, 0u));

    // BGxCNT and BGxHOFS/BGxVOFS are ARM9-only 16-bit registers.
    for (unsigned bg = 0u; bg < 4u; ++bg) {
        const std::uint32_t cntA = kM7BgCntA + bg * 2u;
        const std::uint32_t ofsA = kM7BgOfsA + bg * 4u;
        const std::uint16_t cnt = static_cast<std::uint16_t>(0x1000u + bg);
        const std::uint16_t hofs = static_cast<std::uint16_t>(0x1111u + bg);
        const std::uint16_t vofs = static_cast<std::uint16_t>(0x2222u + bg);
        DUET_CHECK(bus.write16(kArm9, cntA, cnt));
        DUET_CHECK(bus.read16(kArm9, cntA, half) && half == cnt);
        DUET_CHECK(bus.write16(kArm9, ofsA, hofs));
        DUET_CHECK(bus.write16(kArm9, ofsA + 2u, vofs));
        DUET_CHECK(bus.read16(kArm9, ofsA, half) && half == hofs);
        DUET_CHECK(bus.read16(kArm9, ofsA + 2u, half) && half == vofs);
        DUET_CHECK(!bus.write16(kArm7, cntA, 0u));
        DUET_CHECK(!bus.write16(kArm7, ofsA, 0u));
        DUET_CHECK(!bus.read16(kArm7, cntA, half));
    }
    DUET_CHECK(bus.write16(kArm9, kM7BgCntB, 0x1234u));
    DUET_CHECK(bus.read16(kArm9, kM7BgCntB, half) && half == 0x1234u);
    DUET_CHECK(bus.write16(kArm9, kM7BgOfsB, 0x4321u));
    DUET_CHECK(bus.read16(kArm9, kM7BgOfsB, half) && half == 0x4321u);
    DUET_CHECK(!bus.write16(kArm7, kM7BgCntB, 0u));

    // DISPSTAT: per-CPU control bits (writable mask 0xFFB8); status bits
    // 0..2 are read-only, and rewriting LYC recomputes the match flag
    // without creating an IRQ edge.
    DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && half == 0xFFB8u);
    DUET_CHECK(bus.write16(kArm7, kM7DispStat, 0x0000u));
    // ARM7 LYC is 0 and VCOUNT is 0 before any line start: match bit is set.
    DUET_CHECK(bus.read16(kArm7, kM7DispStat, half) && half == 0x0004u);
    DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && half == 0xFFB8u);
    DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0x0007u));
    DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && half == 0x0004u);
    DUET_CHECK(!bus.read32(kArm9, kM7DispStat, word));
    DUET_CHECK(display.readDispStat(kArm9) == 0x0004u);
    DUET_CHECK(display.readDispStat(kArm7) == 0x0004u);
    DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0u));
    DUET_CHECK(bus.write16(kArm7, kM7DispStat, 0u));

    // VCOUNT is shared, reads 0 at reset, advances at line boundaries, and
    // is visible to both CPUs.
    DUET_CHECK(display.vcount() == 0u);
    DUET_CHECK(bus.read16(kArm7, kM7VCount, half) && half == 0u);
    m.runMasterCycles(Machine::kDisplayCyclesPerLine);  // cycles 0..2129
    DUET_CHECK(m.masterCycles() == Machine::kDisplayCyclesPerLine);
    DUET_CHECK(display.vcount() == 0u);
    m.stepMasterCycle();  // cycle 2130: line 1 start
    DUET_CHECK(display.vcount() == 1u);
    DUET_CHECK(bus.read16(kArm9, kM7VCount, half) && half == 1u);
    DUET_CHECK(bus.read16(kArm7, kM7VCount, half) && half == 1u);

    // HBlank flag: clear at line start, sets at cycle 1606 of each line.
    DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && (half & 0x0002u) == 0u);
    m.runMasterCycles(1605u);  // cycles 2131..3735 -> position line 1 dot 1606
    DUET_CHECK(m.masterCycles() == 2130u + 1606u);
    DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && (half & 0x0002u) == 0u);
    m.stepMasterCycle();  // cycle 3736 = line 1 cycle 1606
    DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && (half & 0x0002u) != 0u);
    DUET_CHECK(display.readDispStat(kArm7) & 0x0002u);
    // Clears at the next line start.
    m.runMasterCycles(4260u - m.masterCycles());
    DUET_CHECK(display.vcount() == 1u);  // line 2 start not executed yet
    m.stepMasterCycle();                 // cycle 4260
    DUET_CHECK(display.vcount() == 2u);
    DUET_CHECK((display.readDispStat(kArm9) & 0x0002u) == 0u);
    DUET_CHECK((display.readDispStat(kArm7) & 0x0002u) == 0u);
}

void testM7DisplayVBlankHBlankAndVCountIrqs() {
    // --- HBlank IRQ at cycle 1606 of every line ---
    {
        Machine m;
        m7LoadSpinBios(m);
        SystemBus& bus = m.bus();
        DisplayController& display = m.display();
        std::uint16_t half = 0u;

        DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0x0010u));  // ARM9 HBlank IRQ
        DUET_CHECK(bus.write16(kArm7, kM7DispStat, 0x0018u));  // ARM7 HBlank+VBlank
        m.runMasterCycles(1606u);  // cycles 0..1605
        DUET_CHECK(m.masterCycles() == 1606u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);
        DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && (half & 0x0002u) == 0u);
        m.stepMasterCycle();  // cycle 1606
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 1));
        DUET_CHECK(m.arm7Interrupts().pending() == (1u << 1));
        DUET_CHECK((bus.read16(kArm9, kM7DispStat, half) && (half & 0x0002u) != 0u));
        DUET_CHECK(display.readDispStat(kArm7) & 0x0002u);

        // Rewriting DISPSTAT while the flag is already set does not raise a
        // new HBlank edge.
        DUET_CHECK(bus.write32(kArm9, kIf, 1u << 1));
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0x0010u));
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);

        // Second HBlank is line 1 cycle 2130 + 1606 = 3736.
        m.runMasterCycles(3736u - m.masterCycles());
        DUET_CHECK(m.masterCycles() == 3736u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(display.vcount() == 1u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0002u) == 0u);
        m.stepMasterCycle();
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 1));
        DUET_CHECK(m.arm7Interrupts().pending() == (1u << 1));

        // Disable ARM9 HBlank; line 2 HBlank at 4260 + 1606 = 5866 only
        // raises on ARM7.
        DUET_CHECK(bus.write32(kArm9, kIf, 1u << 1));
        DUET_CHECK(bus.write32(kArm7, kIf, 1u << 1));
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0x0000u));
        m.runMasterCycles(5866u - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(m.arm7Interrupts().pending() == (1u << 1));
        DUET_CHECK(display.readDispStat(kArm9) & 0x0002u);
        DUET_CHECK(display.readDispStat(kArm7) & 0x0002u);
    }

    // --- VBlank flag/IRQ at line 192, flag cleared at line 262 ---
    {
        Machine m;
        m7LoadSpinBios(m);
        SystemBus& bus = m.bus();
        DisplayController& display = m.display();
        std::uint16_t half = 0u;
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0x0008u));  // VBlank enable
        DUET_CHECK(bus.write16(kArm7, kM7DispStat, 0x0008u));

        const std::uint64_t vblankCycle =
            static_cast<std::uint64_t>(Machine::kDisplayVisibleLines) *
            Machine::kDisplayCyclesPerLine;
        DUET_CHECK(vblankCycle == 408960u);
        m.runMasterCycles(vblankCycle);  // cycles 0..408959
        DUET_CHECK(m.masterCycles() == vblankCycle);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0001u) == 0u);
        DUET_CHECK(display.vcount() == 191u);
        m.stepMasterCycle();  // cycle 408960: line 192 start
        DUET_CHECK(display.vcount() == 192u);
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 0));
        DUET_CHECK(m.arm7Interrupts().pending() == (1u << 0));
        DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && (half & 0x0001u) != 0u);
        DUET_CHECK(bus.read16(kArm7, kM7DispStat, half) && (half & 0x0001u) != 0u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0002u) == 0u);
        DUET_CHECK(bus.write32(kArm9, kIf, 1u << 0));
        DUET_CHECK(bus.write32(kArm7, kIf, 1u << 0));
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);

        // VBlank flag stays set through line 261 and clears at line 262
        // (262 * 2130 = 558060) without another IRQ edge.
        const std::uint64_t line262 = 262u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line262 - m.masterCycles());
        DUET_CHECK(display.vcount() == 261u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0001u) != 0u);
        DUET_CHECK((display.readDispStat(kArm7) & 0x0001u) != 0u);
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 262u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0001u) == 0u);
        DUET_CHECK((display.readDispStat(kArm7) & 0x0001u) == 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);
        DUET_CHECK(bus.read16(kArm9, kM7DispStat, half) && (half & 0x0001u) == 0u);

        // Next VBlank edge exactly one frame later.
        const std::uint64_t nextVBlank = Machine::kDisplayFrameCycles + vblankCycle;
        m.runMasterCycles(nextVBlank - m.masterCycles());
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 192u);
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 0));
        DUET_CHECK(m.arm7Interrupts().pending() == (1u << 0));
        DUET_CHECK((display.readDispStat(kArm9) & 0x0001u) != 0u);
    }

    // --- VCount match edge at line start, only when enabled ---
    {
        Machine m;
        m7LoadSpinBios(m);
        SystemBus& bus = m.bus();
        DisplayController& display = m.display();
        // ARM9 LYC = 5 with VCount IRQ enable (bit 5). ARM7 keeps LYC = 0
        // and has no enables.
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, (5u << 8) | 0x0020u));
        DUET_CHECK(bus.write16(kArm7, kM7DispStat, 0x0000u));
        DUET_CHECK((display.readDispStat(kArm9) & 0x0004u) == 0u);
        DUET_CHECK((display.readDispStat(kArm7) & 0x0004u) != 0u);

        const std::uint64_t line5 = 5u * Machine::kDisplayCyclesPerLine;
        DUET_CHECK(line5 == 10650u);
        m.runMasterCycles(line5);  // cycles 0..10649: lines 0..4 only
        DUET_CHECK(display.vcount() == 4u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        m.stepMasterCycle();  // cycle 10650: line 5 start
        DUET_CHECK(display.vcount() == 5u);
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 2));
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0004u) != 0u);
        DUET_CHECK((display.readDispStat(kArm7) & 0x0004u) == 0u);

        // Rewriting the same LYC while the match flag stays set creates no
        // new edge.
        DUET_CHECK(bus.write32(kArm9, kIf, 1u << 2));
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, (5u << 8) | 0x0020u));
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0004u) != 0u);

        // Rewriting LYC to a non-matching value clears the read-only flag;
        // rewriting back sets it again without synthesizing an IRQ.
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, (6u << 8) | 0x0020u));
        DUET_CHECK((display.readDispStat(kArm9) & 0x0004u) == 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, (5u << 8) | 0x0020u));
        DUET_CHECK((display.readDispStat(kArm9) & 0x0004u) != 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);

        // Line 6 start clears the flag with no IRQ edge.
        const std::uint64_t line6 = 6u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line6 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 6u);
        DUET_CHECK((display.readDispStat(kArm9) & 0x0004u) == 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);

        // Line 5 of the next frame raises the edge again.
        const std::uint64_t nextLine5 = Machine::kDisplayFrameCycles + line5;
        m.runMasterCycles(nextLine5 - m.masterCycles());
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 5u);
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 2));
        DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    }
}

void testM7VCountSyncAndM6DmaRegression() {
    // --- VCOUNT write latching and the 202..212 sync window ---
    {
        Machine m;
        m7LoadSpinBios(m);
        SystemBus& bus = m.bus();
        DisplayController& display = m.display();
        std::uint16_t half = 0u;

        // Before line 202 (old and new outside the window): ignored.
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 205u));
        m.runMasterCycles(Machine::kDisplayCyclesPerLine + 1u);
        DUET_CHECK(display.vcount() == 1u);
        DUET_CHECK(bus.read16(kArm9, kM7VCount, half) && half == 1u);

        // Advance to line 202 start (202 * 2130 = 430260).
        const std::uint64_t line202 = 202u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line202 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 202u);

        // A valid write is latched and applied at the next scanline.
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 210u));
        DUET_CHECK(bus.read16(kArm7, kM7VCount, half) && half == 202u);
        const std::uint64_t line203 = 203u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line203 - m.masterCycles());
        DUET_CHECK(display.vcount() == 202u);
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 210u);
        DUET_CHECK(bus.read16(kArm9, kM7VCount, half) && half == 210u);

        // Candidates outside the window are ignored even while the current
        // VCOUNT is inside it.
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 201u));
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 213u));
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 0xFFFFu));  // 9-bit 511
        const std::uint64_t line204 = 204u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line204 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 204u);  // no pending write applied

        // At line 204 (inside window), 212 is latched and applied at line 205.
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 212u));
        const std::uint64_t line205 = 205u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line205 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 212u);

        // Physical line 212 (VCOUNT 212): 205 is inside the window.
        const std::uint64_t line212 = 212u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line212 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 212u);
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 205u));
        const std::uint64_t line213 = 213u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line213 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 205u);

        // Physical tracking resumes on the next line. Once VCOUNT is 214
        // (old value outside the window), writes are ignored again.
        const std::uint64_t line214 = 214u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line214 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 214u);
        DUET_CHECK(bus.write16(kArm9, kM7VCount, 205u));
        const std::uint64_t line215 = 215u * Machine::kDisplayCyclesPerLine;
        m.runMasterCycles(line215 - m.masterCycles());
        m.stepMasterCycle();
        DUET_CHECK(display.vcount() == 215u);
        DUET_CHECK(bus.read16(kArm7, kM7VCount, half) && half == 215u);
    }

    // --- M6 HBlank DMA edge stays at cycle 1536; display HBlank at 1606 ---
    {
        auto spin9 = makeArm9SpinBios();
        auto spin7 = makeArm7SpinBios();
        Machine m;
        DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
        DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
        SystemBus& bus = m.bus();
        std::uint16_t half = 0u;

        DUET_CHECK(bus.write16(kArm9, 0x02000500u, 0x1111u));
        DUET_CHECK(bus.write16(kArm9, 0x02000600u, 0u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(0u, 4u), 0x02000600u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(0u, 8u),
                               1u | kDmaArm9HBlank | kDmaEnable));
        DUET_CHECK(bus.write16(kArm9, kM7DispStat, 0x0010u));
        DUET_CHECK(bus.write32(kArm9, kIf, 0xFFFFFFFFu));

        m.runMasterCycles(Machine::kDisplayVisibleCycles);  // cycles 0..1535
        DUET_CHECK(bus.read16(kArm9, 0x02000600u, half) && half == 0u);
        DUET_CHECK((m.display().readDispStat(kArm9) & 0x0002u) == 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        m.stepMasterCycle();  // cycle 1536: M6 HBlank DMA edge
        DUET_CHECK(bus.read16(kArm9, 0x02000600u, half) && half == 0x1111u);
        DUET_CHECK((m.display().readDispStat(kArm9) & 0x0002u) == 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        m.runMasterCycles(1606u - m.masterCycles());
        DUET_CHECK((m.display().readDispStat(kArm9) & 0x0002u) == 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        m.stepMasterCycle();  // cycle 1606: DISPSTAT HBlank flag/IRQ
        DUET_CHECK((m.display().readDispStat(kArm9) & 0x0002u) != 0u);
        DUET_CHECK(m.arm9Interrupts().pending() == (1u << 1));
        DUET_CHECK(!m.arm9Dma().enabled(0u));
    }

    // --- Display-start DMA at line 2 cycle 0 and VBlank DMA at line 192 ---
    {
        auto spin9 = makeArm9SpinBios();
        auto spin7 = makeArm7SpinBios();
        Machine m;
        DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
        DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
        SystemBus& bus = m.bus();
        std::uint16_t half = 0u;

        DUET_CHECK(bus.write16(kArm9, 0x02000500u, 0xAAAAu));
        DUET_CHECK(bus.write16(kArm9, 0x02000502u, 0xBBBBu));
        DUET_CHECK(bus.write16(kArm9, 0x02000600u, 0u));
        DUET_CHECK(bus.write16(kArm9, 0x02000610u, 0u));
        // Channel 0: display-start; channel 1: VBlank.
        DUET_CHECK(bus.write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(0u, 4u), 0x02000600u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(0u, 8u),
                               1u | kDmaArm9DisplayStart | kDmaEnable));
        DUET_CHECK(bus.write32(kArm9, dmaReg(1u, 0u), 0x02000502u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(1u, 4u), 0x02000610u));
        DUET_CHECK(bus.write32(kArm9, dmaReg(1u, 8u),
                               1u | kDmaArm9VBlank | kDmaEnable));

        const std::uint64_t displayStartCycle =
            2u * static_cast<std::uint64_t>(Machine::kDisplayCyclesPerLine);
        DUET_CHECK(displayStartCycle == 4260u);
        m.runMasterCycles(displayStartCycle);  // cycles 0..4259
        DUET_CHECK(bus.read16(kArm9, 0x02000600u, half) && half == 0u);
        DUET_CHECK(bus.read16(kArm9, 0x02000610u, half) && half == 0u);
        m.stepMasterCycle();  // cycle 4260
        DUET_CHECK(bus.read16(kArm9, 0x02000600u, half) && half == 0xAAAAu);
        DUET_CHECK(bus.read16(kArm9, 0x02000610u, half) && half == 0u);

        const std::uint64_t vblankCycle =
            static_cast<std::uint64_t>(Machine::kDisplayVisibleLines) *
            Machine::kDisplayCyclesPerLine;
        DUET_CHECK(vblankCycle == 408960u);
        m.runMasterCycles(vblankCycle - m.masterCycles());
        DUET_CHECK(bus.read16(kArm9, 0x02000610u, half) && half == 0u);
        m.stepMasterCycle();  // cycle 408960
        DUET_CHECK(bus.read16(kArm9, 0x02000610u, half) && half == 0xBBBBu);
    }
}


void testM7RendererTextBackgrounds() {
    // BGR555 to opaque 0xAARRGGBB with high-bit replication.
    DUET_CHECK(Renderer::bgr555ToArgb(0x0000u) == 0xFF000000u);
    DUET_CHECK(Renderer::bgr555ToArgb(0x7FFFu) == 0xFFFFFFFFu);
    DUET_CHECK(Renderer::bgr555ToArgb(0x001Fu) == 0xFFFF0000u);
    DUET_CHECK(Renderer::bgr555ToArgb(0x03E0u) == 0xFF00FF00u);
    DUET_CHECK(Renderer::bgr555ToArgb(0x7C00u) == 0xFF0000FFu);
    DUET_CHECK(Renderer::bgr555ToArgb(0x4210u) == 0xFF848484u);

    // --- 4bpp tiles, palette banks, H/V flip, 8bpp, base/display control ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 0u, 0x0000u);
        m7SetBgPalette(vm, 1u, 0x001Fu);   // red
        m7SetBgPalette(vm, 2u, 0x03E0u);   // green
        m7SetBgPalette(vm, 17u, 0x7C00u);  // blue, palette bank 1 index 1

        std::array<std::uint8_t, 32> tile{};
        tile[0] = 0x10u;  // x0 idx0, x1 idx1
        tile[1] = 0x02u;  // x2 idx2, x3 idx0
        tile[2] = 0x10u;  // x4 idx0, x5 idx1
        tile[3] = 0x02u;  // x6 idx2, x7 idx0
        for (unsigned i = 0u; i < 4u; ++i) {
            tile[7u * 4u + i] = 0x11u;  // row 7 all idx1
        }
        m7WriteVramBytes(vm, kM7Vram, 0u, tile.data(), 32u);
        std::array<std::uint8_t, 32> tile1{};
        tile1[0] = 0x10u;
        m7WriteVramBytes(vm, kM7Vram, 32u, tile1.data(), 32u);

        m7WriteBg16(vm, 0x800u + 0u, 0x0000u);  // tile 0, palette bank 0
        m7WriteBg16(vm, 0x800u + 2u, 0x1001u);  // tile 1, palette bank 1
        m7WriteBg16(vm, 0x800u + 4u, 0x0400u);  // tile 0, H-flip
        m7WriteBg16(vm, 0x800u + 6u, 0x0800u);  // tile 0, V-flip

        DUET_CHECK(bus.write16(kArm9, kM7BgCntA, 0x0100u));
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010100u));
        m.renderer().render(vm, display, fb);

        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);  // index 0 -> backdrop
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFF0000u);  // palette entry 1 red
        DUET_CHECK(fb.at(2u, 0u) == 0xFF00FF00u);  // entry 2 green
        DUET_CHECK(fb.at(3u, 0u) == 0xFF000000u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFF000000u);
        DUET_CHECK(fb.at(0u, 7u) == 0xFFFF0000u);  // row 7 tile pixel 0
        DUET_CHECK(fb.at(7u, 7u) == 0xFFFF0000u);
        // Tile 1 with palette bank 1: pixel 1 maps to entry 17 (blue).
        DUET_CHECK(fb.at(8u, 0u) == 0xFF000000u);
        DUET_CHECK(fb.at(9u, 0u) == 0xFF0000FFu);
        // H-flip at x=16: screen x=16+5 samples local pixel 2 (green).
        DUET_CHECK(fb.at(16u, 0u) == 0xFF000000u);
        DUET_CHECK(fb.at(21u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(22u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(23u, 0u) == 0xFF000000u);
        // V-flip at x=24: screen y=0 samples local row 7 (red everywhere);
        // screen y=7 samples local row 0.
        DUET_CHECK(fb.at(24u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(31u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(24u, 7u) == 0xFF000000u);
        DUET_CHECK(fb.at(25u, 7u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(26u, 7u) == 0xFF00FF00u);

        // BG0 disabled (display mode 1): backdrop only, not white.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010000u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF000000u);
        // Forced blank, display off (mode 0), and display modes 2/3 are white.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010180u));  // forced blank
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == FrameBuffer::kWhite);
        DUET_CHECK(fb.at(255u, 191u) == FrameBuffer::kWhite);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00000100u));  // display mode 0
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(1u, 0u) == FrameBuffer::kWhite);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00020100u));  // VRAM display
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(1u, 0u) == FrameBuffer::kWhite);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00030100u));  // main-memory
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(1u, 0u) == FrameBuffer::kWhite);
    }

    // --- 8bpp text layer ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 0u, 0x0000u);
        m7SetBgPalette(vm, 1u, 0x001Fu);
        m7SetBgPalette(vm, 2u, 0x03E0u);
        m7SetBgPalette(vm, 3u, 0x7C00u);
        std::array<std::uint8_t, 64> tile{};
        tile[0] = 0u;
        tile[1] = 1u;
        tile[2] = 2u;
        tile[3] = 3u;
        m7WriteVramBytes(vm, kM7Vram, 0u, tile.data(), 64u);
        m7WriteBg16(vm, 0x800u, 0x0000u);
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA, 0x0180u));  // 8bpp, map base 1
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010100u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(2u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(3u, 0u) == 0xFF0000FFu);
        DUET_CHECK(fb.at(4u, 0u) == 0xFF000000u);
    }

    // --- Scrolling with 9-bit masks ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 1u, 0x001Fu);
        m7SetBgPalette(vm, 2u, 0x03E0u);
        m7SetBgPalette(vm, 3u, 0x7C00u);
        m7FillVram(vm, kM7Vram, 0u, 0x11u, 32u);   // tile 0 red
        m7FillVram(vm, kM7Vram, 32u, 0x22u, 32u);  // tile 1 green
        m7FillVram(vm, kM7Vram, 64u, 0x33u, 32u);  // tile 2 blue
        m7WriteBg16(vm, 0x800u + 0u, 0x0000u);     // (0,0) tile 0
        m7WriteBg16(vm, 0x800u + 2u, 0x0001u);     // (1,0) tile 1
        m7WriteBg16(vm, 0x800u + 64u, 0x0002u);    // (0,1) tile 2
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA, 0x0100u));
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010100u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(0u, 8u) == 0xFF0000FFu);

        // Horizontal scroll by 8 pixels.
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 0u, 8u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 8u) == 0xFFFF0000u);
        // Bits above bit 8 are ignored (0x0208 scrolls by 8).
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 0u, 0x0208u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        // Vertical scroll by 8 pixels.
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 0u, 0u));
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 2u, 8u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF0000FFu);
        DUET_CHECK(fb.at(8u, 0u) == 0xFFFF0000u);
        // Both scroll: screen (0,0) maps to map tile (1,1), default tile 0.
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 0u, 8u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- Wide 512x256 and wide+tall 512x512 map blocks ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 1u, 0x001Fu);
        m7SetBgPalette(vm, 2u, 0x03E0u);
        m7SetBgPalette(vm, 3u, 0x7C00u);
        m7FillVram(vm, kM7Vram, 0u, 0x11u, 32u);
        m7FillVram(vm, kM7Vram, 32u, 0x22u, 32u);
        m7FillVram(vm, kM7Vram, 64u, 0x33u, 32u);
        m7WriteBg16(vm, 0x800u + 31u * 2u, 0x0001u);   // block 0, tile (31,0) green
        m7WriteBg16(vm, 0x1000u + 0u, 0x0002u);        // block 1, tile (0,0) blue
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010100u));

        DUET_CHECK(bus.write16(kArm9, kM7BgCntA, 0x4100u));  // wide, map base 1
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 0u, 248u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFF0000FFu);   // block 1, tile (0,0)
        DUET_CHECK(fb.at(16u, 0u) == 0xFFFF0000u);  // block 1, default tile 0

        // Wide + tall: block index = blockY * 2 + blockX.
        m7WriteBg16(vm, 0x1800u, 0x0002u);  // block 2, tile (0,0) blue
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA, 0xC100u));
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 0u, 0u));
        DUET_CHECK(bus.write16(kArm9, kM7BgOfsA + 2u, 248u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 8u) == 0xFF0000FFu);
    }

    // --- Text-layer table per BG mode and BG0 skip when 3D is selected ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 1u, 0x001Fu);
        m7SetBgPalette(vm, 2u, 0x03E0u);
        m7SetBgPalette(vm, 3u, 0x7C00u);
        m7FillVram(vm, kM7Vram, 0u, 0x11u, 32u);   // tile 0 red
        m7FillVram(vm, kM7Vram, 32u, 0x22u, 32u);  // tile 1 green
        m7FillVram(vm, kM7Vram, 64u, 0x33u, 32u);  // tile 2 blue
        m7WriteBg16(vm, 0x2000u, 0x0000u);  // BG3 (map base 4) tile 0 red
        m7WriteBg16(vm, 0x2800u, 0x0002u);  // BG2 (map base 5) tile 2 blue
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 6u, 0x0400u));  // BG3: map base 4
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 4u, 0x0500u));  // BG2: map base 5

        // Mode 0: BG3 is text -> red.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010800u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        // Mode 1: BG3 is affine -> skipped; BG2 is text.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010801u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010401u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF0000FFu);
        // Mode 2: BG2 is affine -> skipped.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010402u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        // Mode 3: BG2 is text -> blue.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010403u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF0000FFu);
        // Mode 4/5: BG2 is affine/extended -> skipped.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010404u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010405u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        // Mode 6/7: no text layers.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010406u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010407u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);

        // BG0 is skipped when DISPCNT bit 3 selects the 3D engine. BG0 red
        // (map 0x800) over BG1 green (map 0x1000).
        m7WriteBg16(vm, 0x800u, 0x0000u);
        m7WriteBg16(vm, 0x1000u, 0x0001u);
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 0u, 0x0100u));
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 2u, 0x0200u));
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010300u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010308u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
    }

    // --- BG priority and index-0 transparency ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 1u, 0x001Fu);
        m7SetBgPalette(vm, 2u, 0x03E0u);
        std::array<std::uint8_t, 32> tile{};
        tile[0] = 0x10u;  // pixel 0 transparent, pixel 1 opaque
        for (unsigned i = 1u; i < 4u; ++i) tile[i] = 0x11u;
        for (unsigned i = 4u; i < 32u; ++i) tile[i] = 0x11u;
        m7WriteVramBytes(vm, kM7Vram, 0u, tile.data(), 32u);
        m7FillVram(vm, kM7Vram, 32u, 0x22u, 32u);  // tile 1 solid green
        m7WriteBg16(vm, 0x800u, 0x0000u);
        m7WriteBg16(vm, 0x1000u, 0x0001u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010300u));

        // BG0 priority 0 (front), BG1 priority 1: pixel 0 is transparent in
        // BG0 so BG1 shows; pixel 1 is opaque red.
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 0u, 0x0100u));
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 2u, 0x0201u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFF0000u);
        // Equal priority: BG0 is in front of BG1.
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 2u, 0x0200u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFF0000u);
        // BG1 priority 0 (front), BG0 priority 1: BG1 covers BG0.
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 0u, 0x0101u));
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 2u, 0x0200u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF00FF00u);
    }

    // --- 4-bit character base above 48 KiB ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x81u));
        m7SetBgPalette(vm, 1u, 0x001Fu);   // red
        m7SetBgPalette(vm, 2u, 0x03E0u);   // green
        m7FillVram(vm, kM7Vram, 0u, 0x22u, 32u);       // tile 0 at base 0: green
        m7FillVram(vm, kM7Vram, 0x10000u, 0x11u, 32u); // tile 0 at base 64 KiB: red
        m7WriteBg16(vm, 0x800u, 0x0000u);              // map entry tile 0
        // BG0 char base 4 (64 KiB), map base 0, priority 0.
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA, 0x0100u | (4u << 2)));
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010100u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);  // red from 64 KiB base
        DUET_CHECK(fb.at(7u, 7u) == 0xFFFF0000u);
    }
}

void testM7RendererSpritesAndPriority() {
    // --- 4bpp/8bpp normal sprites, flips, palette banks, clipping, Y wrap ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x82u));
        m7SetBgPalette(vm, 0u, 0x0000u);
        m7SetObjPalette(vm, 1u, 0x001Fu);   // red
        m7SetObjPalette(vm, 2u, 0x03E0u);   // green
        m7SetObjPalette(vm, 17u, 0x7C00u);  // blue, palette bank 1 index 1

        std::array<std::uint8_t, 32> tile{};
        tile[0] = 0x10u;
        tile[1] = 0x02u;
        tile[2] = 0x10u;
        tile[3] = 0x02u;
        for (unsigned i = 4u; i < 32u; ++i) {
            tile[i] = 0x11u;
        }
        m7WriteVramBytes(vm, kM7ObjVram, 0u, tile.data(), 32u);
        m7FillVram(vm, kM7ObjVram, 32u, 0x11u, 32u);  // tile 1 solid red
        std::array<std::uint8_t, 64> tile8{};
        tile8[0] = 0u;
        tile8[1] = 1u;
        tile8[2] = 2u;
        m7WriteVramBytes(vm, kM7ObjVram, 64u, tile8.data(), 64u);  // tile 2, 8bpp
        // Tile 3: row 6 pixel 0 = index 1 (red), row 7 pixel 0 = index 2 (green).
        std::array<std::uint8_t, 32> wrapTile{};
        wrapTile[6u * 4u] = 0x01u;
        wrapTile[7u * 4u] = 0x02u;
        m7WriteVramBytes(vm, kM7ObjVram, 3u * 32u, wrapTile.data(), 32u);

        // Sprite 0: 8x8 4bpp at (20, 10), tile 0, priority 0.
        m7WriteOamEntry(vm, 0u, 10u, 20u, 0x0000u);
        // Sprite 1: H-flipped at (40, 10).
        m7WriteOamEntry(vm, 1u, 10u, 0x1028u, 0x0000u);
        // Sprite 2: V-flipped at (60, 10).
        m7WriteOamEntry(vm, 2u, 10u, 0x203Cu, 0x0000u);
        // Sprite 3: palette bank 1 at (80, 10).
        m7WriteOamEntry(vm, 3u, 10u, 80u, 0x1000u);
        // Sprite 4: 8bpp at (20, 30), tile 2.
        m7WriteOamEntry(vm, 4u, 30u | 0x2000u, 20u, 0x0002u);
        // Sprite 5: X = -4 (9-bit 0x1FC) at Y = 50.
        m7WriteOamEntry(vm, 5u, 50u, 0x01FCu, 0x0000u);
        // Sprite 6: clipped at right edge X = 250, Y = 70, tile 1 solid red.
        m7WriteOamEntry(vm, 6u, 70u, 250u, 0x0001u);
        // Sprite 7: Y = 250 wraps; screen y = 0..1 show local rows 6..7.
        m7WriteOamEntry(vm, 7u, 250u, 120u, 0x0003u);

        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00011000u));  // display mode 1 + OBJ
        m.renderer().render(vm, display, fb);

        // Sprite 0 pattern.
        DUET_CHECK(fb.at(19u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(20u, 10u) == 0xFF000000u);  // index 0 transparent
        DUET_CHECK(fb.at(21u, 10u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(22u, 10u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(23u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(24u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(25u, 10u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(26u, 10u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(20u, 11u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(20u, 17u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(20u, 18u) == 0xFF000000u);
        DUET_CHECK(fb.at(28u, 10u) == 0xFF000000u);
        // H-flip at x=40: screen x=45 samples local pixel 2 (green).
        DUET_CHECK(fb.at(40u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(45u, 10u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(46u, 10u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(47u, 10u) == 0xFF000000u);
        // V-flip at x=60: screen y=10 samples local row 7 (red).
        DUET_CHECK(fb.at(60u, 10u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(67u, 10u) == 0xFFFF0000u);
        // Palette bank 1 at x=80: pixel 1 maps to OBJ palette entry 17.
        DUET_CHECK(fb.at(80u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(81u, 10u) == 0xFF0000FFu);
        // 8bpp sprite.
        DUET_CHECK(fb.at(20u, 30u) == 0xFF000000u);
        DUET_CHECK(fb.at(21u, 30u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(22u, 30u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(23u, 30u) == 0xFF000000u);
        // Signed X = -4: columns visible at screen x = 0..3 are local 4..7.
        DUET_CHECK(fb.at(0u, 50u) == 0xFF000000u);
        DUET_CHECK(fb.at(1u, 50u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(2u, 50u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(3u, 50u) == 0xFF000000u);
        DUET_CHECK(fb.at(4u, 50u) == 0xFF000000u);
        // Right-edge clipping (no wrap to x=0).
        DUET_CHECK(fb.at(250u, 70u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(255u, 70u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 70u) == 0xFF000000u);
        // Y = 250 wraps: screen y = 0 and 1 map to local rows 6 and 7.
        DUET_CHECK(fb.at(120u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(120u, 1u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(120u, 2u) == 0xFF000000u);
        DUET_CHECK(fb.at(120u, 191u) == 0xFF000000u);
        // OBJ disabled: no sprite pixels.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010000u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(21u, 10u) == 0xFF000000u);
    }

    // --- 1D vs 2D tile mapping, sprite shapes/sizes, skipped sprite kinds ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x82u));
        m7SetBgPalette(vm, 0u, 0x0000u);
        m7SetObjPalette(vm, 1u, 0x001Fu);
        m7SetObjPalette(vm, 2u, 0x03E0u);

        // 16x16 4bpp sprite with tileNumber 4 using 1D mapping: tiles 4, 5,
        // 6, 7 form the 2x2 tile grid.
        std::array<std::uint8_t, 32> topLeft{};
        topLeft[0] = 0x20u;  // local (1,0) = index 2 (green)
        m7WriteVramBytes(vm, kM7ObjVram, 4u * 32u, topLeft.data(), 32u);
        std::array<std::uint8_t, 32> topRight{};
        topRight[0] = 0x01u;  // local (0,0) = index 1 (red)
        m7WriteVramBytes(vm, kM7ObjVram, 5u * 32u, topRight.data(), 32u);
        std::array<std::uint8_t, 32> bottomLeft{};
        bottomLeft[0] = 0x20u;
        m7WriteVramBytes(vm, kM7ObjVram, 6u * 32u, bottomLeft.data(), 32u);
        std::array<std::uint8_t, 32> bottomRight{};
        bottomRight[0] = 0x01u;
        m7WriteVramBytes(vm, kM7ObjVram, 7u * 32u, bottomRight.data(), 32u);

        // 16x16 square: shape 0, size 1 -> attr1 bits 14-15 = 1.
        // Sprite 0 at (10, 10), tile 4.
        m7WriteOamEntry(vm, 0u, 10u, 10u | 0x4000u, 0x0004u);
        // 1D mapping needs DISPCNT bit 4; otherwise 2D tile layout is used.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00011010u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(11u, 10u) == 0xFF00FF00u);  // top-left pixel 1
        DUET_CHECK(fb.at(18u, 10u) == 0xFFFF0000u);  // top-right tile px 0
        DUET_CHECK(fb.at(11u, 18u) == 0xFF00FF00u);  // bottom-left tile px 1
        DUET_CHECK(fb.at(18u, 18u) == 0xFFFF0000u);  // bottom-right tile px 0
        DUET_CHECK(fb.at(10u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(25u, 25u) == 0xFF000000u);

        // Same sprite with 2D mapping (DispCnt bit 4 clear): rows below the
        // first use tileNumber + 32 (far away, currently empty).
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00011000u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(11u, 10u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(18u, 10u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(11u, 18u) == 0xFF000000u);
        DUET_CHECK(fb.at(18u, 18u) == 0xFF000000u);

        // 1D mapping with a 64-byte boundary (DispCnt bits 20-21 = 1):
        // tileNumber 4 becomes base unit 8 (byte 256).
        std::array<std::uint8_t, 32> altLeft{};
        altLeft[0] = 0x01u;  // pixel 1? no: low nibble -> pixel 0 = index 1
        m7WriteVramBytes(vm, kM7ObjVram, 8u * 32u, altLeft.data(), 32u);
        std::array<std::uint8_t, 32> altRight{};
        altRight[0] = 0x20u;  // pixel 1 -> index 2
        // Top-right tile is the next 32-byte unit: 8 + 1 = 9.
        m7WriteVramBytes(vm, kM7ObjVram, 9u * 32u, altRight.data(), 32u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00111010u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(10u, 10u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(18u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(19u, 10u) == 0xFF00FF00u);

        // Milestone 11: disabled sprites stay skipped, OBJ-window sprites do
        // not composite, and bitmap sprites with alpha nibble 0 are invisible.
        // Affine, double-size affine, semi-transparent, and shape-3 sprites
        // render with the reference tables (shape 3 uses size indices 12-15).
        for (unsigned i = 0u; i < 16u; ++i) {
            m7WriteOamEntry(vm, i, 0x0200u, 0u, 0u);  // disabled offscreen
        }
        // Solid tile 20 at offset 20*32 with a valid 8x8 square.
        m7FillVram(vm, kM7ObjVram, 20u * 32u, 0x11u, 32u);
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00011000u));
        m7WriteOamEntry(vm, 0u, 100u, 10u, 20u);              // normal (drawn)
        m7WriteOamEntry(vm, 1u, 100u | 0x0200u, 20u, 20u);    // disabled type
        m7WriteOamEntry(vm, 2u, 100u | 0x0100u, 30u, 20u);    // affine type
        m7WriteOamEntry(vm, 3u, 100u | 0x0300u, 40u, 20u);    // double-size affine
        m7WriteOamEntry(vm, 4u, 100u | 0x0400u, 50u, 20u);    // semi-transparent
        m7WriteOamEntry(vm, 5u, 100u | 0x0800u, 60u, 20u);    // OBJ window
        m7WriteOamEntry(vm, 6u, 100u | 0x0C00u, 70u, 20u);    // bitmap OBJ
        m7WriteOamEntry(vm, 7u, 100u | 0xC000u, 80u, 20u);    // prohibited shape
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(10u, 100u) == 0xFFFF0000u);  // normal
        DUET_CHECK(fb.at(20u, 100u) == 0xFF000000u);  // disabled
        DUET_CHECK(fb.at(30u, 100u) == 0xFFFF0000u);  // affine (identity)
        DUET_CHECK(fb.at(40u, 100u) == 0xFFFF0000u);  // double-size affine
        DUET_CHECK(fb.at(50u, 100u) == 0xFFFF0000u);  // semi-transparent
        DUET_CHECK(fb.at(60u, 100u) == 0xFF000000u);  // OBJ window only
        DUET_CHECK(fb.at(70u, 100u) == 0xFF000000u);  // bitmap, alpha nibble 0
        DUET_CHECK(fb.at(80u, 100u) == 0xFFFF0000u);  // shape 3 size 0 (8x8)
    }

    // --- Composition with BGs: priority and sprite index order ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        VideoMemory& vm = m.videoMemory();
        DisplayController& display = m.display();
        FrameBuffer fb;
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[0], 0x82u));  // A OBJ
        DUET_CHECK(bus.write8(kArm9, VideoMemory::kBankControlAddresses[1], 0x81u));  // B BG
        m7SetBgPalette(vm, 0u, 0x0000u);
        m7SetBgPalette(vm, 1u, 0x001Fu);  // BG red
        m7SetBgPalette(vm, 2u, 0x03E0u);  // BG green
        m7SetObjPalette(vm, 1u, 0x03FFu);  // OBJ yellow
        m7SetObjPalette(vm, 2u, 0x7C1Fu);  // OBJ magenta

        m7FillVram(vm, kM7Vram, 0u, 0x11u, 32u);   // BG tile 0 red
        m7FillVram(vm, kM7Vram, 32u, 0x22u, 32u);  // BG tile 1 green
        m7WriteBg16(vm, 0x800u, 0x0000u);
        m7WriteBg16(vm, 0x1000u, 0x0001u);
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 0u, 0x0100u));  // BG0 map 1, prio 0
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 2u, 0x0200u));  // BG1 map 2, prio 0

        std::array<std::uint8_t, 32> sprYellow{};
        sprYellow[0] = 0x10u;  // pixel 0 transparent, pixel 1 opaque
        for (unsigned i = 1u; i < 32u; ++i) sprYellow[i] = 0x11u;
        m7WriteVramBytes(vm, kM7ObjVram, 0u, sprYellow.data(), 32u);
        m7FillVram(vm, kM7ObjVram, 32u, 0x22u, 32u);  // OBJ tile 1 solid magenta

        // BG0 over BG1 at equal priority; BG1 in front when it has priority 0
        // and BG0 has priority 1.
        DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00011300u));  // display1 + BG0 + BG1 + OBJ
        // OAM powers on with zeroed entries; zero attrs describe an 8x8 tile-0
        // sprite at (0,0), so explicitly disable every entry first.
        for (unsigned i = 0u; i < 128u; ++i) {
            m7WriteOamEntry(vm, i, 0x0200u, 0u, 0u);
        }
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 0u, 0x0101u));
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(bus.write16(kArm9, kM7BgCntA + 0u, 0x0100u));

        // OBJ at (0,0) priority 0 vs BG0 priority 0: OBJ is in front.
        m7WriteOamEntry(vm, 0u, 0u, 0u, 0x0000u);
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);  // sprite px0 transparent -> BG0 red
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFFFF00u);  // sprite yellow over BG
        // OBJ priority 1 is behind BG0 (priority 0).
        m7WriteOamEntry(vm, 0u, 0u, 0u, 0x0400u);
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFF0000u);
        // Sprite index order at equal priority: lower index in front, higher
        // index visible only through transparent index 0. Both at (8,0).
        m7WriteOamEntry(vm, 0u, 0u, 8u, 0x0000u);  // yellow pattern (px0 transparent)
        m7WriteOamEntry(vm, 1u, 0u, 8u, 0x0001u);  // magenta solid
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(8u, 0u) == 0xFFFF00FFu);   // sprite 1 through px0 hole
        DUET_CHECK(fb.at(9u, 0u) == 0xFFFFFF00u);   // sprite 0 in front
        // Sprite index 0 fully transparent pixel with no other sprite shows BG.
        m7WriteOamEntry(vm, 0u, 0u, 20u, 0x0000u);
        m7WriteOamEntry(vm, 1u, 0x0200u, 0u, 0x0000u);  // disabled
        m.renderer().render(vm, display, fb);
        DUET_CHECK(fb.at(20u, 0u) == 0xFFFF0000u);  // BG0 red through hole
        DUET_CHECK(fb.at(21u, 0u) == 0xFFFFFF00u);
    }
}

class M7RecordingFrameSink final : public FrameSink {
public:
    void onFrame(const FrameBuffer& frame) override {
        ++frames;
        lastPixel = frame.at(0u, 0u);
        pixelCount = frame.size();
        nativePixel = frame.data()[0];
    }
    unsigned frames = 0u;
    std::uint32_t lastPixel = 0u;
    std::uint32_t nativePixel = 0u;
    std::size_t pixelCount = 0u;
};

void testM7FrameDeliveryThroughMachine() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    SystemBus& bus = m.bus();
    VideoMemory& vm = m.videoMemory();
    M7RecordingFrameSink sink;

    DUET_CHECK(m.frameSink() == nullptr);
    m.setFrameSink(&sink);
    DUET_CHECK(m.frameSink() == &sink);
    DUET_CHECK(m.frameBuffer().at(0u, 0u) == FrameBuffer::kWhite);

    // Backdrop red, display mode 1, no layers.
    m7SetBgPalette(vm, 0u, 0x001Fu);
    DUET_CHECK(bus.write32(kArm9, kM7DispCntA, 0x00010000u));

    // No frame is delivered before the VBlank edge at line 192.
    const std::uint64_t vblankCycle =
        static_cast<std::uint64_t>(Machine::kDisplayVisibleLines) *
        Machine::kDisplayCyclesPerLine;
    m.runMasterCycles(vblankCycle);
    DUET_CHECK(m.masterCycles() == vblankCycle);
    DUET_CHECK(sink.frames == 0u);
    DUET_CHECK(m.frameBuffer().at(0u, 0u) == FrameBuffer::kWhite);
    DUET_CHECK(m.display().vcount() == 191u);

    // One step executes cycle 408960: line 192 start, then render + deliver.
    m.stepMasterCycle();
    DUET_CHECK(sink.frames == 1u);
    DUET_CHECK(sink.pixelCount == FrameBuffer::kPixelCount);
    DUET_CHECK(sink.pixelCount == 256u * 192u);
    DUET_CHECK(sink.lastPixel == 0xFFFF0000u);
    DUET_CHECK(sink.nativePixel == 0xFFFF0000u);
    DUET_CHECK(m.frameBuffer().at(0u, 0u) == 0xFFFF0000u);
    DUET_CHECK(m.frameBuffer().at(255u, 191u) == 0xFFFF0000u);
    DUET_CHECK(m.display().vcount() == 192u);

    // The sink is retained across reset(); reset clears DISPCNT, so the next
    // delivered frame is the white display-mode-0 frame. Pending delivery
    // still happens at line 192, one frame later.
    m.reset();
    DUET_CHECK(m.frameSink() == &sink);
    DUET_CHECK(m.masterCycles() == 0u);
    DUET_CHECK(m.display().vcount() == 0u);
    m.runMasterCycles(vblankCycle);
    DUET_CHECK(sink.frames == 1u);
    m.stepMasterCycle();
    DUET_CHECK(sink.frames == 2u);
    DUET_CHECK(sink.lastPixel == FrameBuffer::kWhite);

    // A second frame is delivered exactly kDisplayFrameCycles after the first.
    m.runMasterCycles(Machine::kDisplayFrameCycles - 1u);
    DUET_CHECK(sink.frames == 2u);
    m.stepMasterCycle();
    DUET_CHECK(sink.frames == 3u);
    DUET_CHECK(sink.lastPixel == FrameBuffer::kWhite);

    // Detaching stops delivery without affecting rendering.
    m.setFrameSink(nullptr);
    DUET_CHECK(m.frameSink() == nullptr);
    m.runMasterCycles(Machine::kDisplayFrameCycles);
    DUET_CHECK(sink.frames == 3u);
}

void testM11DisplayRegistersAndExtendedPalettes() {
    // --- Engine-relative MMIO registers, masks, and reset ---
    {
        Machine m;
        SystemBus& bus = m.bus();
        DisplayController& display = m.display();
        std::uint16_t half = 0u;
        std::uint32_t word = 0u;

        // BG2/BG3 affine parameters on Engine A (0x04000020..0x0400003C).
        for (unsigned affine = 0u; affine < 2u; ++affine) {
            for (unsigned param = 0u; param < 4u; ++param) {
                const std::uint32_t address =
                    0x04000020u + affine * 0x10u + param * 2u;
                const std::uint16_t value = static_cast<std::uint16_t>(
                    0x1100u + affine * 0x0100u + param * 0x0011u);
                DUET_CHECK(bus.write16(kArm9, address, value));
                DUET_CHECK(bus.read16(kArm9, address, half));
                DUET_CHECK(half == value);
                DUET_CHECK(display.readBgParam(DisplayController::kEngineA,
                                               affine, param) == value);
            }
        }
        // Engine B affine parameter at 0x04001036.
        DUET_CHECK(bus.write16(kArm9, 0x04001036u, 0x7FFFu));
        DUET_CHECK(bus.read16(kArm9, 0x04001036u, half));
        DUET_CHECK(half == 0x7FFFu);
        DUET_CHECK(display.readBgParam(DisplayController::kEngineB, 1u, 3u) ==
                   0x7FFFu);

        // Reference points: word and halfword accesses share one register.
        DUET_CHECK(bus.write32(kArm9, 0x04000028u, 0x12345678u));
        DUET_CHECK(bus.read32(kArm9, 0x04000028u, word));
        DUET_CHECK(word == 0x12345678u);
        DUET_CHECK(bus.read16(kArm9, 0x04000028u, half));
        DUET_CHECK(half == 0x5678u);
        DUET_CHECK(bus.read16(kArm9, 0x0400002Au, half));
        DUET_CHECK(half == 0x1234u);
        DUET_CHECK(bus.write16(kArm9, 0x04000028u, 0xABCDu));
        DUET_CHECK(bus.write16(kArm9, 0x0400002Au, 0x0FF0u));
        DUET_CHECK(display.readBgRefX(DisplayController::kEngineA, 0u) ==
                   0x0FF0ABCDu);
        DUET_CHECK(bus.write32(kArm9, 0x04000038u, 0x87654321u));
        DUET_CHECK(display.readBgRefX(DisplayController::kEngineA, 1u) ==
                   0x87654321u);
        DUET_CHECK(bus.write32(kArm9, 0x0400102Cu, 0x0AAAA555u));
        DUET_CHECK(display.readBgRefY(DisplayController::kEngineB, 0u) ==
                   0x0AAAA555u);

        // Windows and effects on Engine A and Engine B.
        DUET_CHECK(bus.write16(kArm9, 0x04000040u, 0x1234u));  // WIN0H
        DUET_CHECK(bus.write16(kArm9, 0x04000042u, 0x5678u));  // WIN1H
        DUET_CHECK(bus.write16(kArm9, 0x04000044u, 0x9ABCu));  // WIN0V
        DUET_CHECK(bus.write16(kArm9, 0x04000046u, 0xDEF0u));  // WIN1V
        DUET_CHECK(bus.read16(kArm9, 0x04000044u, half));
        DUET_CHECK(half == 0x9ABCu);
        DUET_CHECK(display.readWinH(DisplayController::kEngineA, 1u) == 0x5678u);
        DUET_CHECK(display.readWinV(DisplayController::kEngineA, 0u) == 0x9ABCu);
        DUET_CHECK(bus.write16(kArm9, 0x04000048u, 0xFFFFu));  // WININ
        DUET_CHECK(bus.read16(kArm9, 0x04000048u, half));
        DUET_CHECK(half == DisplayController::kWinInOutMask);
        DUET_CHECK(bus.write16(kArm9, 0x0400004Au, 0xFFFFu));  // WINOUT
        DUET_CHECK(bus.read16(kArm9, 0x0400004Au, half));
        DUET_CHECK(half == DisplayController::kWinInOutMask);
        DUET_CHECK(bus.write16(kArm9, 0x0400004Cu, 0xFEDCu));  // MOSAIC
        DUET_CHECK(display.readMosaic(DisplayController::kEngineA) == 0xFEDCu);
        DUET_CHECK(bus.write16(kArm9, 0x04000050u, 0xFFFFu));  // BLDCNT
        DUET_CHECK(bus.read16(kArm9, 0x04000050u, half));
        DUET_CHECK(half == 0x3FFFu);
        DUET_CHECK(bus.write16(kArm9, 0x04000052u, 0xFFFFu));  // BLDALPHA
        DUET_CHECK(bus.read16(kArm9, 0x04000052u, half));
        DUET_CHECK(half == DisplayController::kBldAlphaMask);
        DUET_CHECK(bus.write16(kArm9, 0x04000054u, 0xFFFFu));  // BLDY
        DUET_CHECK(bus.read16(kArm9, 0x04000054u, half));
        DUET_CHECK(half == 0x001Fu);
        DUET_CHECK(bus.write16(kArm9, 0x0400006Cu, 0xFFFFu));  // MASTER_BRIGHT
        DUET_CHECK(bus.read16(kArm9, 0x0400006Cu, half));
        DUET_CHECK(half == DisplayController::kMasterBrightMask);

        // Engine B mirrors.
        DUET_CHECK(bus.write16(kArm9, 0x04001040u, 0x0A1Eu));
        DUET_CHECK(display.readWinH(DisplayController::kEngineB, 0u) == 0x0A1Eu);
        DUET_CHECK(bus.write16(kArm9, 0x0400104Au, 0x1500u));
        DUET_CHECK(display.readWinOut(DisplayController::kEngineB) == 0x1500u);
        DUET_CHECK(bus.write16(kArm9, 0x0400104Cu, 0x0022u));
        DUET_CHECK(display.readMosaic(DisplayController::kEngineB) == 0x0022u);
        DUET_CHECK(bus.write16(kArm9, 0x04001052u, 0x0808u));
        DUET_CHECK(display.readBldAlpha(DisplayController::kEngineB) == 0x0808u);
        DUET_CHECK(bus.write16(kArm9, 0x04001054u, 0x0008u));
        DUET_CHECK(display.readBldY(DisplayController::kEngineB) == 0x0008u);
        DUET_CHECK(bus.write16(kArm9, 0x0400106Cu, 0x4008u));
        DUET_CHECK(display.readMasterBright(DisplayController::kEngineB) ==
                   0x4008u);
        // Engine A registers are unaffected by Engine B writes.
        DUET_CHECK(display.readWinOut(DisplayController::kEngineA) ==
                   DisplayController::kWinInOutMask);
        DUET_CHECK(display.readMasterBright(DisplayController::kEngineA) ==
                   DisplayController::kMasterBrightMask);

        // Wide accesses span adjacent 16-bit display registers: BG0/1CNT and
        // BG2/3CNT, each BG's HOFS/VOFS pair, affine PA/PB and PC/PD pairs,
        // window pairs, WININ/WINOUT, and BLDCNT/BLDALPHA.
        DUET_CHECK(bus.write32(kArm9, 0x04000008u, 0xAABBCCDDu));
        DUET_CHECK(bus.read32(kArm9, 0x04000008u, word));
        DUET_CHECK(word == 0xAABBCCDDu);
        DUET_CHECK(display.readBgCnt(DisplayController::kEngineA, 0u) == 0xCCDDu);
        DUET_CHECK(display.readBgCnt(DisplayController::kEngineA, 1u) == 0xAABBu);
        DUET_CHECK(bus.write32(kArm9, 0x0400000Cu, 0x13572468u));
        DUET_CHECK(bus.read32(kArm9, 0x0400000Cu, word));
        DUET_CHECK(word == 0x13572468u);
        DUET_CHECK(display.readBgCnt(DisplayController::kEngineA, 2u) == 0x2468u);
        DUET_CHECK(display.readBgCnt(DisplayController::kEngineA, 3u) == 0x1357u);

        DUET_CHECK(bus.write32(kArm9, 0x0400001Cu, 0x01234567u));
        DUET_CHECK(bus.read32(kArm9, 0x0400001Cu, word));
        DUET_CHECK(word == 0x01234567u);
        DUET_CHECK(display.readBgHOffset(DisplayController::kEngineA, 3u) == 0x4567u);
        DUET_CHECK(display.readBgVOffset(DisplayController::kEngineA, 3u) == 0x0123u);
        DUET_CHECK(bus.write32(kArm9, 0x04001010u, 0x11223344u));
        DUET_CHECK(bus.read32(kArm9, 0x04001010u, word));
        DUET_CHECK(word == 0x11223344u);
        DUET_CHECK(display.readBgHOffset(DisplayController::kEngineB, 0u) == 0x3344u);
        DUET_CHECK(display.readBgVOffset(DisplayController::kEngineB, 0u) == 0x1122u);

        DUET_CHECK(bus.write32(kArm9, 0x04000020u, 0x12345678u));
        DUET_CHECK(bus.read32(kArm9, 0x04000020u, word));
        DUET_CHECK(word == 0x12345678u);
        DUET_CHECK(display.readBgParam(DisplayController::kEngineA, 0u, 0u) == 0x5678u);
        DUET_CHECK(display.readBgParam(DisplayController::kEngineA, 0u, 1u) == 0x1234u);
        DUET_CHECK(bus.write32(kArm9, 0x04001034u, 0x89ABCDEFu));
        DUET_CHECK(bus.read32(kArm9, 0x04001034u, word));
        DUET_CHECK(word == 0x89ABCDEFu);
        DUET_CHECK(display.readBgParam(DisplayController::kEngineB, 1u, 2u) == 0xCDEFu);
        DUET_CHECK(display.readBgParam(DisplayController::kEngineB, 1u, 3u) == 0x89ABu);

        DUET_CHECK(bus.write32(kArm9, 0x04000040u, 0x89ABCDEFu));
        DUET_CHECK(bus.read32(kArm9, 0x04000040u, word));
        DUET_CHECK(word == 0x89ABCDEFu);
        DUET_CHECK(display.readWinH(DisplayController::kEngineA, 0u) == 0xCDEFu);
        DUET_CHECK(display.readWinH(DisplayController::kEngineA, 1u) == 0x89ABu);
        DUET_CHECK(bus.write32(kArm9, 0x04001044u, 0x11223344u));
        DUET_CHECK(bus.read32(kArm9, 0x04001044u, word));
        DUET_CHECK(word == 0x11223344u);
        DUET_CHECK(display.readWinV(DisplayController::kEngineB, 0u) == 0x3344u);
        DUET_CHECK(display.readWinV(DisplayController::kEngineB, 1u) == 0x1122u);

        DUET_CHECK(bus.write32(kArm9, 0x04000048u, 0xFFFF1234u));
        DUET_CHECK(bus.read32(kArm9, 0x04000048u, word));
        DUET_CHECK(word == 0x3F3F1234u);
        DUET_CHECK(display.readWinIn(DisplayController::kEngineA) == 0x1234u);
        DUET_CHECK(display.readWinOut(DisplayController::kEngineA) == 0x3F3Fu);
        DUET_CHECK(bus.write32(kArm9, 0x04000050u, 0xFFFFABCDu));
        DUET_CHECK(bus.read32(kArm9, 0x04000050u, word));
        DUET_CHECK(word == 0x1F1F2BCDu);
        DUET_CHECK(display.readBldCnt(DisplayController::kEngineA) == 0x2BCDu);
        DUET_CHECK(display.readBldAlpha(DisplayController::kEngineA) == 0x1F1Fu);

        // DISP3DCNT is a 16-bit ARM9-only stub: control bits are stored,
        // underflow/overflow status bits 12-13 are write-1-to-clear no-ops
        // that always read zero, and wide/ARM7 accesses stay unmapped.
        DUET_CHECK(bus.write16(kArm9, 0x04000060u, 0x7FFFu));
        DUET_CHECK(bus.read16(kArm9, 0x04000060u, half));
        DUET_CHECK(half == DisplayController::kDisp3dCntMask);
        DUET_CHECK(display.readDisp3dCnt() == DisplayController::kDisp3dCntMask);
        DUET_CHECK(!bus.read32(kArm9, 0x04000060u, word));
        DUET_CHECK(!bus.write16(kArm7, 0x04000060u, 0x0001u));

        // reset() clears all new registers on both engines.
        display.reset();
        for (unsigned engine = 0u; engine < 2u; ++engine) {
            for (unsigned affine = 0u; affine < 2u; ++affine) {
                for (unsigned param = 0u; param < 4u; ++param) {
                    DUET_CHECK(display.readBgParam(engine, affine, param) == 0u);
                }
                DUET_CHECK(display.readBgRefX(engine, affine) == 0u);
                DUET_CHECK(display.readBgRefY(engine, affine) == 0u);
            }
            for (unsigned window = 0u; window < 2u; ++window) {
                DUET_CHECK(display.readWinH(engine, window) == 0u);
                DUET_CHECK(display.readWinV(engine, window) == 0u);
            }
            DUET_CHECK(display.readWinIn(engine) == 0u);
            DUET_CHECK(display.readWinOut(engine) == 0u);
            DUET_CHECK(display.readMosaic(engine) == 0u);
            DUET_CHECK(display.readBldCnt(engine) == 0u);
            DUET_CHECK(display.readBldAlpha(engine) == 0u);
            DUET_CHECK(display.readBldY(engine) == 0u);
            DUET_CHECK(display.readMasterBright(engine) == 0u);
        }
        DUET_CHECK(display.readDisp3dCnt() == 0u);
    }

    // --- Extended palette backing stores and CPU unmapping ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        std::uint16_t half = 0u;
        constexpr unsigned A = VideoMemory::kEngineA;

        // Engine A BG: bank F mode 4 OFS=1 fills ext slots 2 and 3.
        m11MapBank(vm, 5u, 0x81u);  // F: ABG mode 1 OFS 0 for loading
        m11WriteVram16(vm, 0x06000000u + 0x0000u, 0x001Fu);  // slot 2 [0]
        m11WriteVram16(vm, 0x06000000u + 0x0002u, 0x7C00u);  // slot 2 [1]
        m11WriteVram16(vm, 0x06000000u + 0x2000u, 0x03E0u);  // slot 3 [0]
        m11MapBank(vm, 5u, 0x8Cu);  // F: ABG ext palette, OFS=1
        DUET_CHECK(vm.extBgPaletteColor(A, 2u, 0u) == 0x001Fu);
        DUET_CHECK(vm.extBgPaletteColor(A, 2u, 1u) == 0x7C00u);
        DUET_CHECK(vm.extBgPaletteColor(A, 3u, 0u) == 0x03E0u);
        // CPU-accessible window reads zero while in ext-palette mode.
        DUET_CHECK(vm.read16(kArm9, 0x06000000u, half));
        DUET_CHECK(half == 0u);
        // Same bank with OFS=0 fills ext slots 0 and 1 instead.
        m11MapBank(vm, 5u, 0x84u);
        DUET_CHECK(vm.extBgPaletteColor(A, 0u, 0u) == 0x001Fu);
        DUET_CHECK(vm.extBgPaletteColor(A, 1u, 0u) == 0x03E0u);
        DUET_CHECK(vm.extBgPaletteColor(A, 2u, 0u) == 0u);

        // Bank G mode 4 OFS=0 overlaps F in ext slots 0 and 1; reads OR.
        m11MapBank(vm, 6u, 0x81u);  // G: ABG mode 1 OFS 0 for loading
        m11WriteVram16(vm, 0x06000000u, 0x03E0u);
        m11MapBank(vm, 6u, 0x84u);  // G: ABG ext palette OFS 0
        DUET_CHECK(vm.extBgPaletteColor(A, 0u, 0u) == (0x001Fu | 0x03E0u));
        DUET_CHECK(vm.extBgPaletteColor(A, 1u, 0u) == (0x03E0u | 0x0000u));
        DUET_CHECK(vm.read16(kArm9, 0x06000000u, half));
        DUET_CHECK(half == 0u);
    }

    // --- Engine B BG extended palette via bank H mode 2 ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        std::uint16_t half = 0u;
        constexpr unsigned B = VideoMemory::kEngineB;
        m11MapBank(vm, 7u, 0x81u);  // H: BBG mode 1 OFS 0 for loading
        m11WriteVram16(vm, kM11VramB + 0x0000u, 0x7C00u);
        m11WriteVram16(vm, kM11VramB + 0x2000u, 0x03E0u);
        m11WriteVram16(vm, kM11VramB + 0x4000u, 0x001Fu);
        m11WriteVram16(vm, kM11VramB + 0x6000u, 0x7FFFu);
        m11MapBank(vm, 7u, 0x82u);  // H: BBG ext palette
        DUET_CHECK(vm.extBgPaletteColor(B, 0u, 0u) == 0x7C00u);
        DUET_CHECK(vm.extBgPaletteColor(B, 1u, 0u) == 0x03E0u);
        DUET_CHECK(vm.extBgPaletteColor(B, 2u, 0u) == 0x001Fu);
        DUET_CHECK(vm.extBgPaletteColor(B, 3u, 0u) == 0x7FFFu);
        DUET_CHECK(vm.read16(kArm9, kM11VramB, half));
        DUET_CHECK(half == 0u);
    }

    // --- Engine A OBJ extended palette via bank G mode 5 ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        std::uint16_t half = 0u;
        m11MapBank(vm, 6u, 0x82u);  // G: AOBJ mode 2 OFS 0 for loading
        m11WriteVram16(vm, 0x06400000u + 5u * 2u, 0x03E0u);
        m11MapBank(vm, 6u, 0x85u);  // G: AOBJ ext palette
        DUET_CHECK(vm.extObjPaletteColor(VideoMemory::kEngineA, 5u) == 0x03E0u);
        DUET_CHECK(vm.read16(kArm9, 0x06400000u, half));
        DUET_CHECK(half == 0u);
    }

    // --- Engine B OBJ extended palette via bank I mode 3 ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        std::uint16_t half = 0u;
        m11MapBank(vm, 8u, 0x82u);  // I: BOBJ mode 2 OFS 0 for loading
        m11WriteVram16(vm, kM11ObjVramB + 7u * 2u, 0x7C00u);
        m11MapBank(vm, 8u, 0x83u);  // I: BOBJ ext palette
        DUET_CHECK(vm.extObjPaletteColor(VideoMemory::kEngineB, 7u) == 0x7C00u);
        DUET_CHECK(vm.read16(kArm9, kM11ObjVramB, half));
        DUET_CHECK(half == 0u);
    }

    // --- 8bpp text BG picks extended palette with DISPCNT bit 30 ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        // Bank F ext slot 2 gets red at bank 2 index 1 (2*256+1 = 513).
        m11MapBank(vm, 5u, 0x81u);  // F ABG mode 1 OFS 0 for loading
        m11WriteVram16(vm, 0x06000000u + 513u * 2u, 0x001Fu);
        m11MapBank(vm, 5u, 0x8Cu);  // F ext BG OFS 1 -> slots 2 and 3
        // Bank A holds tile data at 0 and the map at 0x800.
        m11MapBank(vm, 0u, 0x81u);
        m11FillVram(vm, 0x06000000u, 0x01u, 64u);  // tile 0: all index 1
        m11WriteVram16(vm, 0x06000800u, 0x2000u);  // tile 0, palette bank 2
        m11SetBgPalette(vm, 0u, 1u, 0x03E0u);      // standard palette green
        // BG0CNT: 8bpp, screen base 1, bit 13 selects ext slot 2.
        m11WriteReg16(m, kM7BgCntA, 0x2180u);
        // DISPCNT: mode 0, BG0 on, display mode 1, BG ext palette (bit 30).
        m11WriteReg32(m, kM7DispCntA, 0x40010100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(7u, 7u) == 0xFFFF0000u);
        // Without bit 30 the standard palette index 1 (green) is used.
        m11WriteReg32(m, kM7DispCntA, 0x00010100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
    }
}

void testM11BackgroundModesAndTransforms() {
    // --- Classic affine BG2 (mode 2): identity, translation, wrap, overflow ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x03E0u);  // green
        m11FillVram(vm, 0x06000000u, 0x01u, 64u);  // tile 0: index 1
        m11FillVram(vm, 0x06000040u, 0x02u, 64u);  // tile 1: index 2
        // 8-bit map at 0x800: map[0]=tile0, map[1]=tile1, map[16]=tile1.
        m11WriteVram16(vm, 0x06000800u, 0x0100u);
        m11WriteVram16(vm, 0x06000810u, 0x0001u);
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0100u);  // BG2CNT: screen base 1
        m11WriteReg32(m, kM7DispCntA, 0x00010402u); // mode 2, BG2, display 1
        m11WriteReg16(m, 0x04000020u, 0x0100u);  // PA
        m11WriteReg16(m, 0x04000022u, 0x0000u);  // PB
        m11WriteReg16(m, 0x04000024u, 0x0000u);  // PC
        m11WriteReg16(m, 0x04000026u, 0x0100u);  // PD
        m11WriteReg32(m, 0x04000028u, 0u);       // refX
        m11WriteReg32(m, 0x0400002Cu, 0u);       // refY
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(7u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(15u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(16u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 8u) == 0xFF00FF00u);  // map row 1
        // Translate by 8 texels: pixel 0 samples map[1].
        m11WriteReg32(m, 0x04000028u, 0x00000800u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFFFF0000u);
        // Overflow: refX=128 texels is outside the 128-dot area.
        m11WriteReg32(m, 0x04000028u, 0x00008000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFF000000u);
        // Wrap enabled (BG2CNT bit 13) wraps refX 0x8000 back to x=0.
        m11WriteReg16(m, kM7BgCntA + 4u, 0x2100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFF00FF00u);
        // Vertical translation by 8 texels via refY.
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0100u);
        m11WriteReg32(m, 0x04000028u, 0u);
        m11WriteReg32(m, 0x0400002Cu, 0x00000800u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(0u, 8u) == 0xFFFF0000u);
    }

    // --- Extended affine BG3 (mode 3): 16-bit map, flips, wrap, overflow ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);
        m11SetBgPalette(vm, 0u, 2u, 0x03E0u);
        std::uint8_t tile[64];
        for (unsigned i = 0u; i < 64u; ++i) tile[i] = 2u;
        tile[0] = 1u;  // row 0, col 0 red; everything else green
        m11WriteVramBytes(vm, 0x06000000u, tile, 64u);
        std::uint8_t tile1[64];
        for (unsigned i = 0u; i < 64u; ++i) tile1[i] = 1u;
        m11WriteVramBytes(vm, 0x06000040u, tile1, 64u);
        // 16-bit map at 0x800: tile0, tile1, tile0 hflip, tile0 vflip.
        m11WriteVram16(vm, 0x06000800u + 0u, 0x0000u);
        m11WriteVram16(vm, 0x06000800u + 2u, 0x0001u);
        m11WriteVram16(vm, 0x06000800u + 4u, 0x0400u);
        m11WriteVram16(vm, 0x06000800u + 6u, 0x0800u);
        m11WriteReg16(m, kM7BgCntA + 6u, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010803u);  // mode 3, BG3, display 1
        m11WriteReg16(m, 0x04000030u, 0x0100u);  // PA
        m11WriteReg16(m, 0x04000032u, 0x0000u);  // PB
        m11WriteReg16(m, 0x04000034u, 0x0000u);  // PC
        m11WriteReg16(m, 0x04000036u, 0x0100u);  // PD
        m11WriteReg32(m, 0x04000038u, 0u);       // refX
        m11WriteReg32(m, 0x0400003Cu, 0u);       // refY
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(7u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(8u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(16u, 0u) == 0xFF00FF00u);  // hflip: col 0 -> tex 7
        DUET_CHECK(fb.at(23u, 0u) == 0xFFFF0000u);  // hflip: col 7 -> tex 0
        DUET_CHECK(fb.at(24u, 0u) == 0xFF00FF00u);  // vflip: row 0 -> tex row 7
        DUET_CHECK(fb.at(24u, 7u) == 0xFFFF0000u);  // vflip: row 7 -> tex row 0
        // Overflow and wrap via BG3CNT bit 13.
        m11WriteReg32(m, 0x04000038u, 0x00008000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        m11WriteReg16(m, kM7BgCntA + 6u, 0x2100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- Mode 3 BG3 direct-color bitmap with alpha flag ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        // BG3CNT: bitmap (bit 7), direct color (bit 2), base 0.
        m11WriteReg16(m, kM7BgCntA + 6u, 0x0084u);
        m11WriteReg32(m, kM7DispCntA, 0x00010803u);
        m11WriteReg16(m, 0x04000030u, 0x0100u);
        m11WriteReg16(m, 0x04000032u, 0x0000u);
        m11WriteReg16(m, 0x04000034u, 0x0000u);
        m11WriteReg16(m, 0x04000036u, 0x0100u);
        m11WriteReg32(m, 0x04000038u, 0u);
        m11WriteReg32(m, 0x0400003Cu, 0u);
        m11WriteVram16(vm, 0x06000000u, 0x801Fu);        // alpha=1, red
        m11WriteVram16(vm, 0x06000002u, 0x001Fu);        // alpha=0 -> clear
        m11WriteVram16(vm, 0x06000000u + 256u, 0x83E0u); // row 1 green
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF000000u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFF00FF00u);
        // Overflow and wrap on the bitmap layer.
        m11WriteReg32(m, 0x04000038u, 0x00008000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        m11WriteReg16(m, kM7BgCntA + 6u, 0x2084u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- Mode 5 BG2 256-color bitmap with screen base and wrap ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x03E0u);  // green
        // BG2CNT: bitmap, 256-color, screen base 1 -> base 0x4000.
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0180u);
        m11WriteReg32(m, kM7DispCntA, 0x00010405u);  // mode 5, BG2, display 1
        m11WriteReg16(m, 0x04000020u, 0x0100u);
        m11WriteReg16(m, 0x04000022u, 0x0000u);
        m11WriteReg16(m, 0x04000024u, 0x0000u);
        m11WriteReg16(m, 0x04000026u, 0x0100u);
        m11WriteReg32(m, 0x04000028u, 0u);
        m11WriteReg32(m, 0x0400002Cu, 0u);
        m11WriteVram16(vm, 0x06004000u + 0u, 0x0201u);   // byte0=1, byte1=2
        m11WriteVram16(vm, 0x06004000u + 128u, 0x0001u); // row 1, x=0 = 1
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFFFF0000u);
        // Overflow then wrap with bit 13.
        m11WriteReg32(m, 0x04000028u, 0x00008000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        m11WriteReg16(m, kM7BgCntA + 4u, 0x2180u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- Mode 4: BG2 affine map ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);
        m11FillVram(vm, 0x06000000u, 0x01u, 64u);  // tile 0 index 1 (8bpp)
        m11WriteVram16(vm, 0x06000800u, 0x0000u);  // 8-bit map[0] = tile 0
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010404u);  // mode 4, BG2, display 1
        m11WriteReg16(m, 0x04000020u, 0x0100u);
        m11WriteReg16(m, 0x04000022u, 0x0000u);
        m11WriteReg16(m, 0x04000024u, 0x0000u);
        m11WriteReg16(m, 0x04000026u, 0x0100u);
        m11WriteReg32(m, 0x04000028u, 0u);
        m11WriteReg32(m, 0x0400002Cu, 0u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(255u, 191u) == 0xFF000000u);  // outside 128x128 map
    }

    // --- Mode 6 BG2 large 256-color bitmap (512x1024) ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x03E0u);  // green
        m11SetBgPalette(vm, 0u, 3u, 0x7C00u);  // blue
        // BG2CNT size 0 (512x1024); large bitmap ignores screen base.
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010406u);  // mode 6, BG2, display 1
        m11WriteReg16(m, 0x04000020u, 0x0100u);
        m11WriteReg16(m, 0x04000022u, 0x0000u);
        m11WriteReg16(m, 0x04000024u, 0x0000u);
        m11WriteReg16(m, 0x04000026u, 0x0100u);
        m11WriteReg32(m, 0x04000028u, 0u);
        m11WriteReg32(m, 0x0400002Cu, 0u);
        m11WriteVram16(vm, 0x06000000u + 0u, 0x0201u);   // x0=1, x1=2
        m11WriteVram16(vm, 0x06000000u + 512u, 0x0003u); // y1,x0 = 3 (blue)
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFF0000FFu);
        DUET_CHECK(fb.at(2u, 0u) == 0xFF000000u);  // index 0 transparent
        // Overflow then wrap: refX = 512 texels = 0x20000.
        m11WriteReg32(m, 0x04000028u, 0x00020000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        m11WriteReg16(m, kM7BgCntA + 4u, 0x2100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- Mode 7 reserved mode behaves as text BG0/BG1 ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);
        std::uint8_t tile[32];
        for (unsigned i = 0u; i < 32u; ++i) tile[i] = 0x11u;
        m11WriteVramBytes(vm, 0x06000000u, tile, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010107u);  // mode 7, BG0, display 1
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        // BG2 is not a layer in mode 7: only BG2 enabled -> blank.
        m11WriteReg32(m, kM7DispCntA, 0x00010407u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
    }

    // --- Engine B: text BG0, extended affine BG2, large bitmap ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 2u, 0x84u);  // bank C -> Engine B BG
        m11SetBgPalette(vm, 1u, 1u, 0x7C00u);  // blue
        std::uint8_t tile[32];
        for (unsigned i = 0u; i < 32u; ++i) tile[i] = 0x11u;
        m11WriteVramBytes(vm, kM11VramB, tile, 32u);  // tile 0 at 0
        m11WriteReg16(m, kM7BgCntB, 0x0100u);  // screen base 1, 4bpp
        m11WriteReg32(m, kM7DispCntB, 0x00010100u);  // mode 0, BG0, display 1
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF0000FFu);
        // Engine A remains blank white (DISPCNT=0 is display mode 0).
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineA, fb);
        DUET_CHECK(fb.at(0u, 0u) == FrameBuffer::kWhite);

        // Engine B mode 5: BG2 extended affine (16-bit map).
        m11SetBgPalette(vm, 1u, 2u, 0x03E0u);  // green
        std::uint8_t tile2[64];
        for (unsigned i = 0u; i < 64u; ++i) tile2[i] = 2u;
        m11WriteVramBytes(vm, kM11VramB + 0x40u, tile2, 64u);  // tile 1
        m11WriteVram16(vm, kM11VramB + 0x800u, 0x0001u);  // map[0] = tile 1
        m11WriteReg16(m, kM7BgCntB + 4u, 0x0100u);  // BG2CNT extended affine
        m11WriteReg32(m, kM7DispCntB, 0x00010405u);  // mode 5, BG2 on
        m11WriteReg16(m, 0x04001020u, 0x0100u);
        m11WriteReg16(m, 0x04001022u, 0x0000u);
        m11WriteReg16(m, 0x04001024u, 0x0000u);
        m11WriteReg16(m, 0x04001026u, 0x0100u);
        m11WriteReg32(m, 0x04001028u, 0u);
        m11WriteReg32(m, 0x0400102Cu, 0u);
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);

        // Engine B mode 6: large bitmap is also drawn (reference behavior).
        m11SetBgPalette(vm, 1u, 3u, 0x001Fu);  // red
        m11WriteVram16(vm, kM11VramB, 0x0103u);  // byte0 = 3 (red), byte1 = 1
        m11WriteReg16(m, kM7BgCntB + 4u, 0x0000u);
        m11WriteReg32(m, kM7DispCntB, 0x00010406u);  // mode 6, BG2 on
        m11WriteReg16(m, 0x04001020u, 0x0100u);
        m11WriteReg16(m, 0x04001022u, 0x0000u);
        m11WriteReg16(m, 0x04001024u, 0x0000u);
        m11WriteReg16(m, 0x04001026u, 0x0100u);
        m11WriteReg32(m, 0x04001028u, 0u);
        m11WriteReg32(m, 0x0400102Cu, 0u);
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF0000FFu);  // byte1 = 1 -> palette blue
    }

    // --- Text BG horizontal and vertical mosaic ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x03E0u);  // green
        // 4bpp tile 0: row 0 pixels [1,2,2,2, 1,2,2,2]; other rows all 2.
        std::uint8_t tile[32];
        for (unsigned i = 0u; i < 32u; ++i) tile[i] = 0x22u;
        tile[0] = 0x21u;
        tile[1] = 0x22u;
        tile[2] = 0x21u;
        tile[3] = 0x22u;
        m11WriteVramBytes(vm, 0x06000000u, tile, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);   // screen base 1, no mosaic
        m11WriteReg32(m, kM7DispCntA, 0x00010100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(4u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(5u, 0u) == 0xFF00FF00u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFF00FF00u);
        // Horizontal mosaic size 4 (MOSAIC bits 0-3 = 3).
        m11WriteReg16(m, kM7BgCntA, 0x0140u);   // BG0 mosaic enable
        m11WriteReg16(m, 0x0400004Cu, 0x0003u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 0u) == 0xFFFF0000u);  // held from x=0
        DUET_CHECK(fb.at(3u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(4u, 0u) == 0xFFFF0000u);  // block x=4 sample
        DUET_CHECK(fb.at(5u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFF00FF00u);  // vertical not enabled
        // Vertical mosaic size 4 (MOSAIC bits 4-7 = 3): y=1 samples row 0.
        m11WriteReg16(m, 0x0400004Cu, 0x0030u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 1u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 3u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(1u, 1u) == 0xFF00FF00u);  // horizontal back to normal
        DUET_CHECK(fb.at(0u, 4u) == 0xFF00FF00u);  // next block samples row 4
    }

    // --- Affine BG vertical mosaic holds the sampled line ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x03E0u);  // green
        // 8bpp tile 0: row 4 pixel 0 red, all else green.
        std::uint8_t tile[64];
        for (unsigned i = 0u; i < 64u; ++i) tile[i] = 2u;
        tile[4u * 8u] = 1u;
        m11WriteVramBytes(vm, 0x06000000u, tile, 64u);
        m11WriteVram16(vm, 0x06000800u, 0x0000u);
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010402u);  // mode 2, BG2
        m11WriteReg16(m, 0x04000020u, 0x0100u);
        m11WriteReg16(m, 0x04000022u, 0x0000u);
        m11WriteReg16(m, 0x04000024u, 0x0000u);
        m11WriteReg16(m, 0x04000026u, 0x0100u);
        m11WriteReg32(m, 0x04000028u, 0u);
        m11WriteReg32(m, 0x0400002Cu, 0u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 4u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 5u) == 0xFF00FF00u);
        // BG2CNT bit 6 mosaic + MOSAIC V size 4: y=4..7 sample line y=4.
        m11WriteReg16(m, kM7BgCntA + 4u, 0x0140u);
        m11WriteReg16(m, 0x0400004Cu, 0x0030u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 4u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 5u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 7u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 8u) == 0xFF00FF00u);  // next block samples line 8
    }
}

void testM11SpritesAffineBitmapAndPriority() {
    // --- Affine rotation (180 degrees), identity, double-size ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x82u);  // bank A -> Engine A OBJ
        m11SetObjPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetObjPalette(vm, 0u, 2u, 0x03E0u);  // green
        // 4bpp tile 0: all green except pixel (7,7) red.
        std::uint8_t tile[32];
        for (unsigned i = 0u; i < 32u; ++i) tile[i] = 0x22u;
        tile[31] = 0x12u;  // row 7, pixel 7 = 1 (red), pixel 6 = 2
        m11WriteVramBytes(vm, 0x06400000u, tile, 32u);
        m11WriteReg32(m, kM7DispCntA, 0x00011000u);  // display 1, OBJ on
        // Sprite 0: affine (type 1), 8x8, at (40, 0), tile 0.
        m11WriteOamEntry(vm, 0u, 0u, 0x0100u, 40u, 0x0000u);
        m11DisableOamFrom(vm, 0u, 1u);  // before writing affine params in attr3
        // Rotation group 0 params at OAM bytes 6, 14, 22, 30.
        m11WriteOamHalfword(vm, 0u, 6u, 0xFF00u);   // PA = -0x100
        m11WriteOamHalfword(vm, 0u, 14u, 0x0000u);  // PB = 0
        m11WriteOamHalfword(vm, 0u, 22u, 0x0000u);  // PC = 0
        m11WriteOamHalfword(vm, 0u, 30u, 0xFF00u);  // PD = -0x100
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(41u, 1u) == 0xFFFF0000u);  // tex(7,7) rotated to (1,1)
        DUET_CHECK(fb.at(47u, 1u) == 0xFF00FF00u);  // tex(1,7)
        DUET_CHECK(fb.at(41u, 7u) == 0xFF00FF00u);  // tex(7,1)
        DUET_CHECK(fb.at(40u, 0u) == 0xFF000000u);  // rotation clips corner
        // Identity: tex(7,7) lands at local (7,7).
        m11WriteOamHalfword(vm, 0u, 6u, 0x0100u);   // PA
        m11WriteOamHalfword(vm, 0u, 30u, 0x0100u);  // PD
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(47u, 7u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(40u, 0u) == 0xFF00FF00u);
        // Double-size affine (type 3): 16x16 bounds centred on the tile.
        m11WriteOamEntry(vm, 0u, 0u, 0x0300u, 40u, 0x0000u);
        m11WriteOamHalfword(vm, 0u, 6u, 0x0100u);
        m11WriteOamHalfword(vm, 0u, 14u, 0x0000u);
        m11WriteOamHalfword(vm, 0u, 22u, 0x0000u);
        m11WriteOamHalfword(vm, 0u, 30u, 0x0100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(44u, 4u) == 0xFF00FF00u);  // tex(0,0) at local (4,4)
        DUET_CHECK(fb.at(51u, 11u) == 0xFFFF0000u); // tex(7,7) at local (11,11)
        DUET_CHECK(fb.at(43u, 4u) == 0xFF000000u);  // outside tex range
        DUET_CHECK(fb.at(52u, 11u) == 0xFF000000u);
    }

    // --- Bitmap OBJ (direct color + alpha nibble) ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11MapBank(vm, 1u, 0x82u);  // bank B -> A OBJ
        m11SetBgPalette(vm, 0u, 1u, 0x7C00u);  // blue BG0
        std::uint8_t bgTile[32];
        for (unsigned i = 0u; i < 32u; ++i) bgTile[i] = 0x11u;
        m11WriteVramBytes(vm, 0x06000000u, bgTile, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00011100u);  // display 1, BG0, OBJ
        // Bitmap OBJ data: 8x8 direct color at 2D mapping base 0, stride 256.
        for (unsigned yy = 0u; yy < 8u; ++yy) {
            for (unsigned xx = 0u; xx < 8u; ++xx) {
                std::uint16_t color = 0x801Fu;  // alpha flag + red
                if (xx == 0u && yy == 0u) color = 0x001Fu;  // alpha flag clear
                m11WriteVram16(vm, 0x06400000u + yy * 256u + xx * 2u, color);
            }
        }
        // Sprite mode bits 10-11 = 3 (bitmap), alpha nibble in attr2 bits 12-15.
        m11WriteOamEntry(vm, 0u, 0u, 0x0C00u, 20u, 0x5000u);
        m11DisableOamFrom(vm, 0u, 1u);
        // BLDCNT: target 2 includes BG0 -> bitmap OBJ blends with BG0.
        m11WriteReg16(m, 0x04000050u, 0x0100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(21u, 0u) == 0xFF63009Cu);  // red x alpha6 + blue
        DUET_CHECK(fb.at(20u, 0u) == 0xFF0000FFu);  // alpha flag clear -> BG0
        // Nibble 15 -> alpha 16 -> fully red.
        m11WriteOamEntry(vm, 0u, 0u, 0x0C00u, 20u, 0xF000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(21u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(20u, 0u) == 0xFF0000FFu);
        // Nibble 0 disables the bitmap sprite entirely.
        m11WriteOamEntry(vm, 0u, 0u, 0x0C00u, 20u, 0x0000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(21u, 0u) == 0xFF0000FFu);
        // Without the BG0 target-2 bit no blend happens.
        m11WriteOamEntry(vm, 0u, 0u, 0x0C00u, 20u, 0x5000u);
        m11WriteReg16(m, 0x04000050u, 0x0000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(21u, 0u) == 0xFFFF0000u);
    }

    // --- Semi-transparent tiled OBJ blend ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11MapBank(vm, 1u, 0x82u);  // bank B -> A OBJ
        m11SetBgPalette(vm, 0u, 1u, 0x7C00u);   // blue BG0
        m11SetObjPalette(vm, 0u, 1u, 0x001Fu);  // red OBJ
        std::uint8_t bgTile[32];
        std::uint8_t objTile[32];
        for (unsigned i = 0u; i < 32u; ++i) {
            bgTile[i] = 0x11u;
            objTile[i] = 0x11u;
        }
        m11WriteVramBytes(vm, 0x06000000u, bgTile, 32u);
        m11WriteVramBytes(vm, 0x06400000u, objTile, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);  // BG0 prio 0
        m11WriteReg32(m, kM7DispCntA, 0x00011100u);
        // Semi-transparent OBJ (mode bits 10-11 = 1).
        m11WriteOamEntry(vm, 0u, 0u, 0x0400u, 0u, 0x0000u);
        m11DisableOamFrom(vm, 0u, 1u);
        // BLDCNT: target1 OBJ, alpha blend, target2 BG0.
        m11WriteReg16(m, 0x04000050u, 0x0150u);
        m11WriteReg16(m, 0x04000052u, 0x0808u);  // EVA=8, EVB=8
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF840084u);   // red/blue 50/50
        DUET_CHECK(fb.at(10u, 0u) == 0xFF0000FFu);  // BG0 outside sprite
        // No effect selected -> plain OBJ colour.
        m11WriteReg16(m, 0x04000050u, 0x0000u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- OBJ/BG priority and OAM index order ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11MapBank(vm, 1u, 0x82u);  // bank B -> A OBJ
        m11SetBgPalette(vm, 0u, 1u, 0x7C00u);   // blue BG0
        m11SetObjPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetObjPalette(vm, 0u, 2u, 0x03E0u);  // green
        std::uint8_t blueTile[32];
        std::uint8_t redTile[32];
        std::uint8_t greenTile[32];
        for (unsigned i = 0u; i < 32u; ++i) {
            blueTile[i] = 0x11u;
            redTile[i] = 0x11u;
            greenTile[i] = 0x22u;
        }
        m11WriteVramBytes(vm, 0x06000000u, blueTile, 32u);
        m11WriteVramBytes(vm, 0x06400000u, redTile, 32u);
        m11WriteVramBytes(vm, 0x06400020u, greenTile, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0101u);  // BG0 prio 1
        m11WriteReg32(m, kM7DispCntA, 0x00011100u);
        // OAM 0 red at x=0, OAM 1 green at x=4, both prio 0.
        m11WriteOamEntry(vm, 0u, 0u, 0x0000u, 0u, 0x0000u);
        m11WriteOamEntry(vm, 0u, 1u, 0x0000u, 4u, 0x0001u);
        m11DisableOamFrom(vm, 0u, 2u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(4u, 0u) == 0xFFFF0000u);   // lower OAM index wins
        DUET_CHECK(fb.at(10u, 0u) == 0xFF00FF00u);  // sprite 1 only

        // Disable sprite 1, set sprite 0 prio 1: OBJ in front of BG prio 1.
        m11WriteOamEntry(vm, 0u, 0u, 0x0000u, 0u, 0x0400u);
        m11WriteOamEntry(vm, 0u, 1u, 0x0200u, 4u, 0x0001u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(10u, 0u) == 0xFF0000FFu);
        // Sprite 0 prio 2 falls behind BG prio 1.
        m11WriteOamEntry(vm, 0u, 0u, 0x0000u, 0u, 0x0800u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF0000FFu);
        // BG prio 3 lets OBJ prio 2 back in front.
        m11WriteReg16(m, kM7BgCntA, 0x0103u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        // BG prio 0 beats OBJ prio 1.
        m11WriteOamEntry(vm, 0u, 0u, 0x0000u, 0u, 0x0400u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF0000FFu);
    }

    // --- Engine B OBJ rendering ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 3u, 0x84u);  // bank D -> Engine B OBJ
        m11SetObjPalette(vm, 1u, 1u, 0x03E0u);  // green
        std::uint8_t tile[32];
        for (unsigned i = 0u; i < 32u; ++i) tile[i] = 0x11u;
        m11WriteVramBytes(vm, kM11ObjVramB, tile, 32u);
        m11WriteOamEntry(vm, 1u, 0u, 0x0000u, 0u, 0x0000u);
        m11DisableOamFrom(vm, 1u, 1u);
        m11WriteReg32(m, kM7DispCntB, 0x00011000u);  // display 1, OBJ on
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF00FF00u);
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineA, fb);
        DUET_CHECK(fb.at(0u, 0u) == FrameBuffer::kWhite);
    }
}

void testM11WindowsEffectsAndBlending() {
    // --- WIN0 overrides WIN1, outside backdrop, vertical wrap ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x7C00u);  // blue
        std::uint8_t redTile[32];
        std::uint8_t blueTile[32];
        for (unsigned i = 0u; i < 32u; ++i) {
            redTile[i] = 0x11u;
            blueTile[i] = 0x22u;
        }
        m11WriteVramBytes(vm, 0x06000000u, redTile, 32u);   // tile 0: index 1
        m11WriteVramBytes(vm, 0x06000020u, blueTile, 32u);  // tile 1: index 2
        for (unsigned i = 0u; i < 1024u; ++i) {
            m11WriteVram16(vm, 0x06000800u + i * 2u, 0x0000u);  // BG0 map
            m11WriteVram16(vm, 0x06001000u + i * 2u, 0x0001u);  // BG1 map
        }
        m11WriteReg16(m, kM7BgCntA, 0x0101u);        // BG0: base 1, prio 1
        m11WriteReg16(m, kM7BgCntA + 2u, 0x0200u);   // BG1: base 2, prio 0
        // WIN0: x 0..63, y 0..63, BG0 only. WIN1: x 32..95, y 0..63, BG1 only.
        m11WriteReg16(m, 0x04000040u, 0x0040u);  // WIN0H x1=0,x2=64
        m11WriteReg16(m, 0x04000042u, 0x2060u);  // WIN1H x1=32,x2=96
        m11WriteReg16(m, 0x04000044u, 0x0040u);  // WIN0V y 0..63
        m11WriteReg16(m, 0x04000046u, 0x0040u);  // WIN1V y 0..63
        m11WriteReg16(m, 0x04000048u, 0x0201u);  // WININ: WIN0=0x01, WIN1=0x02
        m11WriteReg16(m, 0x0400004Au, 0x0000u);  // WINOUT: nothing -> backdrop
        m11WriteReg32(m, kM7DispCntA, 0x00017300u);  // mode0, BG0/BG1, display1, WIN0/1
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(10u, 10u) == 0xFFFF0000u);   // WIN0 only -> BG0
        DUET_CHECK(fb.at(40u, 10u) == 0xFFFF0000u);   // overlap -> WIN0 wins
        DUET_CHECK(fb.at(80u, 10u) == 0xFF0000FFu);   // WIN1 only -> BG1 (prio 0)
        DUET_CHECK(fb.at(150u, 10u) == 0xFF000000u);  // outside -> backdrop
        // Vertical wrap: WIN0V y1=186, y2=10 -> active y>=186 or y<10.
        m11WriteReg16(m, 0x04000044u, 0xBA0Au);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(10u, 9u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(10u, 10u) == 0xFF000000u);
        DUET_CHECK(fb.at(10u, 100u) == 0xFF000000u);
        DUET_CHECK(fb.at(10u, 191u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(40u, 191u) == 0xFFFF0000u);  // WIN0 still beats WIN1
    }

    // --- OBJ window with WINOUT OBJ bits; OBJ display disabled skips it ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11MapBank(vm, 1u, 0x82u);  // bank B -> A OBJ
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetObjPalette(vm, 0u, 1u, 0x7C00u); // blue (never composited)
        std::uint8_t redTile[32];
        std::uint8_t blueTile[32];
        for (unsigned i = 0u; i < 32u; ++i) {
            redTile[i] = 0x11u;
            blueTile[i] = 0x11u;
        }
        m11WriteVramBytes(vm, 0x06000000u, redTile, 32u);  // BG0 tile 0
        m11WriteVramBytes(vm, 0x06400000u, blueTile, 32u); // OBJ tile 0 opaque
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        // OBJ-window sprite (sprite mode 2) 8x8 at (16,16).
        m11WriteOamEntry(vm, 0u, 0u, 0x0810u, 16u, 0x0000u);
        m11DisableOamFrom(vm, 0u, 1u);
        // WINOUT: outside nothing, OBJ window shows BG0 only.
        m11WriteReg16(m, 0x0400004Au, 0x0100u);
        // mode0, BG0, OBJ, display1, OBJ window enable.
        m11WriteReg32(m, kM7DispCntA, 0x00019100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(20u, 20u) == 0xFFFF0000u);  // inside OBJ window -> BG0
        DUET_CHECK(fb.at(15u, 20u) == 0xFF000000u);  // outside -> backdrop
        DUET_CHECK(fb.at(20u, 15u) == 0xFF000000u);
        // OBJ display disabled: window sprite is not processed at all.
        m11WriteReg32(m, kM7DispCntA, 0x00018100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(20u, 20u) == 0xFF000000u);
        // Even with OBJ bit in the OBJ-window mask, the window sprite itself
        // is never drawn.
        m11WriteReg16(m, 0x0400004Au, 0x1100u);
        m11WriteReg32(m, kM7DispCntA, 0x00019100u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(20u, 20u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(20u, 16u) == 0xFFFF0000u);
    }

    // --- Window effect bit gates blending; no windows ignores WINOUT ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 0u, 2u, 0x7C00u);  // blue
        std::uint8_t redTile[32];
        std::uint8_t blueTile[32];
        for (unsigned i = 0u; i < 32u; ++i) {
            redTile[i] = 0x11u;
            blueTile[i] = 0x22u;
        }
        m11WriteVramBytes(vm, 0x06000000u, redTile, 32u);
        m11WriteVramBytes(vm, 0x06000020u, blueTile, 32u);
        for (unsigned i = 0u; i < 1024u; ++i) {
            m11WriteVram16(vm, 0x06000800u + i * 2u, 0x0000u);
            m11WriteVram16(vm, 0x06001000u + i * 2u, 0x0001u);
        }
        m11WriteReg16(m, kM7BgCntA, 0x0100u);        // BG0 prio 0
        m11WriteReg16(m, kM7BgCntA + 2u, 0x0201u);   // BG1 prio 1
        // Target 1 BG0, alpha blend, target 2 BG1, EVA=EVB=8.
        m11WriteReg16(m, 0x04000050u, 0x0241u);
        m11WriteReg16(m, 0x04000052u, 0x0808u);
        m11WriteReg32(m, kM7DispCntA, 0x00010300u);  // mode0, BG0/BG1, display1
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF840084u);  // no windows: blend applies
        // WIN0 shows BG0+BG1 without the effect bit; WINOUT enables the effect.
        m11WriteReg16(m, 0x04000040u, 0x0020u);  // WIN0H x 0..31
        m11WriteReg16(m, 0x04000044u, 0x0040u);  // WIN0V y 0..63
        m11WriteReg16(m, 0x04000048u, 0x0003u);  // WININ0 = BG0|BG1
        m11WriteReg16(m, 0x0400004Au, 0x0023u);  // WINOUT = BG0|BG1|effect
        m11WriteReg32(m, kM7DispCntA, 0x00012300u);  // + WIN0
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);   // inside: plain top BG0
        DUET_CHECK(fb.at(40u, 0u) == 0xFF840084u);  // outside: blend still on
        // WININ0 effect bit set: blend inside WIN0 too.
        m11WriteReg16(m, 0x04000048u, 0x0023u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF840084u);
        // WINOUT effect bit cleared: layers drawn but plain outside.
        m11WriteReg16(m, 0x0400004Au, 0x0003u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(40u, 0u) == 0xFFFF0000u);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF840084u);
    }

    // --- BLDCNT/BLDY brightness increase and decrease; master brightness ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11FillVram(vm, 0x06000000u, 0x11u, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010100u);
        // Target 1 BG0, mode 2 (increase), EVY=8.
        m11WriteReg16(m, 0x04000050u, 0x0081u);
        m11WriteReg16(m, 0x04000054u, 0x0008u);
        m.renderer().render(vm, m.display(), fb);
        // r5 stays 31; g5 = b5 = ((31*8+8)>>4) = 16.
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF8484u);
        // Mode 3 (decrease), EVY=8: r5 = 31 - ((31*8+7)>>4) = 16.
        m11WriteReg16(m, 0x04000050u, 0x00C1u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF840000u);
        // EVY is clamped to 16: mode 3 drives red to black.
        m11WriteReg16(m, 0x04000054u, 0x001Fu);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        // Master brightness increase (mode 1, factor 8).
        m11WriteReg16(m, 0x04000050u, 0x0000u);
        m11WriteReg16(m, 0x0400006Cu, 0x4008u);
        m.renderer().render(vm, m.display(), fb);
        // g5 = b5 = (31*8)>>4 = 15.
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF7B7Bu);
        // Master brightness decrease (mode 2, factor 8): r5 = 31 - 16 = 15.
        m11WriteReg16(m, 0x0400006Cu, 0x8008u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF7B0000u);
        // Factor is clamped to 16: mode 2 drives red to black.
        m11WriteReg16(m, 0x0400006Cu, 0x801Fu);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFF000000u);
        // Mode 0 (none) leaves the colour unchanged.
        m11WriteReg16(m, 0x0400006Cu, 0x0010u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- BG+OBJ alpha blend and backdrop blending ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11MapBank(vm, 1u, 0x82u);  // bank B -> A OBJ
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);   // red BG0
        m11SetObjPalette(vm, 0u, 1u, 0x7C00u);  // blue OBJ
        std::uint8_t redTile[32];
        std::uint8_t blueTile[32];
        for (unsigned i = 0u; i < 32u; ++i) {
            redTile[i] = 0x11u;
            blueTile[i] = 0x11u;
        }
        m11WriteVramBytes(vm, 0x06000000u, redTile, 32u);
        m11WriteVramBytes(vm, 0x06400000u, blueTile, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        m11WriteOamEntry(vm, 0u, 0u, 0x0000u, 0u, 0x0000u);  // blue 8x8 at (0,0)
        m11DisableOamFrom(vm, 0u, 1u);
        // Target 1 OBJ, alpha blend, target 2 BG0; EVA=12, EVB=4.
        m11WriteReg16(m, 0x04000050u, 0x0150u);
        m11WriteReg16(m, 0x04000052u, 0x040Cu);
        m11WriteReg32(m, kM7DispCntA, 0x00011100u);  // BG0 + OBJ
        m.renderer().render(vm, m.display(), fb);
        // OBJ blue x 12 + BG0 red x 4: r5=(31*4+8)>>4=8, b5=(31*12+8)>>4=23.
        DUET_CHECK(fb.at(0u, 0u) == 0xFF4200BDu);
        DUET_CHECK(fb.at(10u, 0u) == 0xFFFF0000u);  // BG0 alone untouched
        // BG0 top over backdrop with target 2 backdrop (bit 13).
        m11WriteReg32(m, kM7DispCntA, 0x00010100u);  // OBJ display off
        m11WriteReg16(m, 0x04000050u, 0x2041u);
        m11WriteReg16(m, 0x04000052u, 0x0808u);
        m.renderer().render(vm, m.display(), fb);
        // Red 50% over black backdrop: r5=(31*8+8)>>4=16.
        DUET_CHECK(fb.at(0u, 0u) == 0xFF840000u);
        DUET_CHECK(fb.at(10u, 0u) == 0xFF840000u);
        // Without the backdrop target-2 bit the blend is cancelled.
        m11WriteReg16(m, 0x04000050u, 0x0041u);
        m.renderer().render(vm, m.display(), fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }

    // --- Engine B effects are independent from Engine A ---
    {
        Machine m;
        VideoMemory& vm = m.videoMemory();
        FrameBuffer fb;
        m11MapBank(vm, 0u, 0x81u);  // bank A -> A BG
        m11MapBank(vm, 2u, 0x84u);  // bank C -> B BG
        m11SetBgPalette(vm, 0u, 1u, 0x001Fu);  // red
        m11SetBgPalette(vm, 1u, 1u, 0x03E0u);  // green
        m11FillVram(vm, 0x06000000u, 0x11u, 32u);
        m11FillVram(vm, kM11VramB, 0x11u, 32u);
        m11WriteReg16(m, kM7BgCntA, 0x0100u);
        m11WriteReg32(m, kM7DispCntA, 0x00010100u);
        m11WriteReg16(m, kM7BgCntB, 0x0100u);
        m11WriteReg32(m, kM7DispCntB, 0x00010100u);
        // Engine B master brightness increase, factor 8 (0x0400106C).
        m11WriteReg16(m, 0x0400106Cu, 0x4008u);
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, fb);
        // Green with r5 = b5 = (31*8)>>4 = 15.
        DUET_CHECK(fb.at(0u, 0u) == 0xFF7BFF7Bu);
        // Engine A is unaffected by Engine B's master brightness.
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineA, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
        // Engine B BLDCNT/BLDY (0x04001050/0x04001054): increase, EVY=8.
        m11WriteReg16(m, 0x0400106Cu, 0x0000u);
        m11WriteReg16(m, 0x04001050u, 0x0081u);
        m11WriteReg16(m, 0x04001054u, 0x0008u);
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, fb);
        // Green: g5 stays 31, r5 = b5 = ((31*8+8)>>4) = 16.
        DUET_CHECK(fb.at(0u, 0u) == 0xFF84FF84u);
        m.renderer().renderEngine(vm, m.display(), Renderer::kEngineA, fb);
        DUET_CHECK(fb.at(0u, 0u) == 0xFFFF0000u);
    }
}

void testM11FrameIntegrationResetAndDeterminism() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    VideoMemory& vm = m.videoMemory();
    M7RecordingFrameSink sink;
    m.setFrameSink(&sink);

    // Engine A: BG0 red (bank A). Engine B: BG0 green (bank C).
    m11MapBank(vm, 0u, 0x81u);
    m11MapBank(vm, 2u, 0x84u);
    m11SetBgPalette(vm, 0u, 1u, 0x001Fu);
    m11SetBgPalette(vm, 1u, 1u, 0x03E0u);
    m11FillVram(vm, 0x06000000u, 0x11u, 32u);
    m11FillVram(vm, kM11VramB, 0x11u, 32u);
    m11WriteReg16(m, kM7BgCntA, 0x0100u);
    m11WriteReg32(m, kM7DispCntA, 0x00010100u);
    m11WriteReg16(m, kM7BgCntB, 0x0100u);
    m11WriteReg32(m, kM7DispCntB, 0x00010100u);
    // Set some M11-only registers so reset clearing can be observed.
    m11WriteReg16(m, 0x0400004Cu, 0x1234u);  // MOSAIC A
    m11WriteReg16(m, 0x04000050u, 0x0241u);  // BLDCNT A
    m11WriteReg16(m, 0x04000052u, 0x0808u);  // BLDALPHA A
    m11WriteReg16(m, 0x04000054u, 0x0008u);  // BLDY A
    m11WriteReg16(m, 0x0400006Cu, 0x4008u);  // MASTER_BRIGHT A
    m11WriteReg16(m, 0x04000040u, 0x0040u);  // WIN0H A
    m11WriteReg16(m, 0x04000044u, 0x0040u);  // WIN0V A
    m11WriteReg16(m, 0x04000048u, 0x0023u);  // WININ A
    m11WriteReg16(m, 0x0400004Au, 0x0023u);  // WINOUT A
    m11WriteReg16(m, 0x0400104Cu, 0x0030u);  // MOSAIC B
    m11WriteReg16(m, 0x0400106Cu, 0x8008u);  // MASTER_BRIGHT B
    m11WriteReg16(m, 0x04000020u, 0x0100u);  // PA A
    m11WriteReg32(m, 0x04000028u, 0x00010000u);  // refX A

    const std::uint64_t vblankCycle =
        static_cast<std::uint64_t>(Machine::kDisplayVisibleLines) *
        Machine::kDisplayCyclesPerLine;
    m.runMasterCycles(vblankCycle);
    DUET_CHECK(sink.frames == 0u);
    m.stepMasterCycle();  // VBlank edge: both engines render, sink gets A.
    DUET_CHECK(sink.frames == 1u);
    DUET_CHECK(sink.lastPixel == 0xFFFF7B7Bu);  // primary Engine A only
    // Engine A: DISPCNT has no window enable bits so the window registers are
    // ignored; alpha-blend target 2 (BG1) is not the backdrop, so the blend is
    // cancelled and master brightness increase factor 8 applies to the red BG0.
    DUET_CHECK(m.frameBuffer().at(0u, 0u) == 0xFFFF7B7Bu);
    DUET_CHECK(m.frameBuffer().at(255u, 191u) == 0xFFFF7B7Bu);
    // Engine B: BG0 green with master brightness decrease factor 8.
    DUET_CHECK(m.engineBFrameBuffer().at(0u, 0u) == 0xFF007B00u);
    DUET_CHECK(m.engineBFrameBuffer().at(255u, 191u) == 0xFF007B00u);

    // Determinism: repeated direct renders are bit-identical.
    FrameBuffer a1;
    FrameBuffer a2;
    FrameBuffer b1;
    m.renderer().render(vm, m.display(), a1);
    m.renderer().render(vm, m.display(), a2);
    m.renderer().renderEngine(vm, m.display(), Renderer::kEngineB, b1);
    bool sameA = true;
    for (std::uint32_t i = 0u; i < FrameBuffer::kPixelCount; ++i) {
        if (a1.data()[i] != a2.data()[i]) sameA = false;
        if (a1.data()[i] != m.frameBuffer().data()[i]) sameA = false;
    }
    DUET_CHECK(sameA);
    DUET_CHECK(a1.at(128u, 96u) == 0xFFFF7B7Bu);
    DUET_CHECK(b1.at(128u, 96u) == 0xFF007B00u);

    // --- Scanline boundary y=191 and bottom-right corner coverage ---
    // Clear the display effects so plain colours are easy to check.
    m11WriteReg32(m, kM7DispCntA, 0x00010100u);  // mode0, BG0, display1, no windows
    m11WriteReg16(m, 0x0400006Cu, 0x0000u);
    m11WriteReg16(m, 0x04000050u, 0x0000u);
    m11WriteReg16(m, 0x0400004Cu, 0x0000u);
    m11WriteReg32(m, kM7DispCntB, 0x00010100u);
    m11WriteReg16(m, 0x0400106Cu, 0x0000u);
    // Add a blue sprite at y=191, x=250 using bank B mapped to A OBJ.
    m11MapBank(vm, 1u, 0x82u);
    m11SetObjPalette(vm, 0u, 1u, 0x7C00u);
    m11FillVram(vm, 0x06400000u, 0x11u, 32u);
    m11WriteOamEntry(vm, 0u, 0u, 0x00BFu, 250u, 0x0000u);
    m11DisableOamFrom(vm, 0u, 1u);
    m11WriteReg32(m, kM7DispCntA, 0x00011100u);  // BG0 + OBJ + display1
    FrameBuffer edge;
    m.renderer().render(vm, m.display(), edge);
    DUET_CHECK(edge.at(250u, 191u) == 0xFF0000FFu);  // last visible line
    DUET_CHECK(edge.at(255u, 191u) == 0xFF0000FFu);  // clipped at right edge
    DUET_CHECK(edge.at(250u, 190u) == 0xFFFF0000u);  // row above stays BG0
    DUET_CHECK(edge.at(250u, 0u) == 0xFFFF0000u);
    DUET_CHECK(edge.at(0u, 191u) == 0xFFFF0000u);    // BG0 covers full row
    DUET_CHECK(edge.at(0u, 0u) == 0xFFFF0000u);
    // No writes past the last row/column: render after changing nothing but
    // the sprite coordinates confirms only the intended pixels change.
    m11WriteOamEntry(vm, 0u, 0u, 0x00C0u, 0u, 0x0000u);  // y=192: not visible
    m.renderer().render(vm, m.display(), edge);
    DUET_CHECK(edge.at(0u, 0u) == 0xFFFF0000u);
    DUET_CHECK(edge.at(0u, 191u) == 0xFFFF0000u);
    DUET_CHECK(edge.at(250u, 191u) == 0xFFFF0000u);
    // A sprite at y=0, x=0 covers the first scanline only as expected.
    m11WriteOamEntry(vm, 0u, 0u, 0x0000u, 0u, 0x0000u);
    m.renderer().render(vm, m.display(), edge);
    DUET_CHECK(edge.at(0u, 0u) == 0xFF0000FFu);
    DUET_CHECK(edge.at(7u, 7u) == 0xFF0000FFu);
    DUET_CHECK(edge.at(0u, 8u) == 0xFFFF0000u);
    DUET_CHECK(edge.at(8u, 0u) == 0xFFFF0000u);

    // --- Reset clears display registers and VRAMCNT; render becomes white ---
    m.reset();
    DUET_CHECK(m.frameSink() == &sink);
    DUET_CHECK(m.masterCycles() == 0u);
    DUET_CHECK(m.display().readDispCnt(DisplayController::kEngineA) == 0u);
    DUET_CHECK(m.display().readDispCnt(DisplayController::kEngineB) == 0u);
    for (unsigned engine = 0u; engine < 2u; ++engine) {
        for (unsigned bg = 0u; bg < 4u; ++bg) {
            DUET_CHECK(m.display().readBgCnt(engine, bg) == 0u);
            DUET_CHECK(m.display().readBgHOffset(engine, bg) == 0u);
            DUET_CHECK(m.display().readBgVOffset(engine, bg) == 0u);
        }
        for (unsigned affine = 0u; affine < 2u; ++affine) {
            for (unsigned param = 0u; param < 4u; ++param) {
                DUET_CHECK(m.display().readBgParam(engine, affine, param) == 0u);
            }
            DUET_CHECK(m.display().readBgRefX(engine, affine) == 0u);
            DUET_CHECK(m.display().readBgRefY(engine, affine) == 0u);
        }
        for (unsigned window = 0u; window < 2u; ++window) {
            DUET_CHECK(m.display().readWinH(engine, window) == 0u);
            DUET_CHECK(m.display().readWinV(engine, window) == 0u);
        }
        DUET_CHECK(m.display().readWinIn(engine) == 0u);
        DUET_CHECK(m.display().readWinOut(engine) == 0u);
        DUET_CHECK(m.display().readMosaic(engine) == 0u);
        DUET_CHECK(m.display().readBldCnt(engine) == 0u);
        DUET_CHECK(m.display().readBldAlpha(engine) == 0u);
        DUET_CHECK(m.display().readBldY(engine) == 0u);
        DUET_CHECK(m.display().readMasterBright(engine) == 0u);
    }
    DUET_CHECK(vm.readBankControl(0u) == 0u);
    DUET_CHECK(vm.readBankControl(1u) == 0u);
    DUET_CHECK(vm.readBankControl(2u) == 0u);
    DUET_CHECK(vm.bgPaletteColor(0u, 1u) == 0x001Fu);  // palette persists
    m.runMasterCycles(vblankCycle);
    DUET_CHECK(sink.frames == 1u);
    m.stepMasterCycle();
    DUET_CHECK(sink.frames == 2u);
    DUET_CHECK(sink.lastPixel == FrameBuffer::kWhite);
    DUET_CHECK(m.frameBuffer().at(0u, 0u) == FrameBuffer::kWhite);
    DUET_CHECK(m.engineBFrameBuffer().at(0u, 0u) == FrameBuffer::kWhite);
}

// ---------------------------------------------------------------------------
// Milestone 8: sound hardware integration
// ---------------------------------------------------------------------------

using duet::audio::AudioSink;
using duet::audio::SoundUnit;
using duet::audio::StereoFrame;

constexpr std::uint32_t kM8ChannelBase = 0x04000400u;
constexpr std::uint32_t kM8SoundCnt = 0x04000500u;
constexpr std::uint32_t kM8SoundBias = 0x04000504u;

constexpr std::uint32_t m8ChannelReg(unsigned channel, std::uint32_t offset) {
    return kM8ChannelBase + channel * 0x10u + offset;
}

class M8RecordingAudioSink final : public AudioSink {
public:
    void onAudioFrame(const StereoFrame& frame) override {
        frames.push_back(frame);
    }
    std::vector<StereoFrame> frames;
};

void testM8SoundRegistersThroughSystemBus() {
    Machine m;
    SystemBus& bus = m.bus();
    std::uint32_t word = 0u;
    std::uint16_t half = 0u;
    std::uint8_t byte = 0u;

    // All 16 channel banks are mapped; SAD/TMR/PNT/LEN are write-only.
    for (unsigned channel = 0u; channel < SoundUnit::kChannelCount; ++channel) {
        DUET_CHECK(bus.read32(kArm7, m8ChannelReg(channel, 0u), word));
        DUET_CHECK(word == 0u);
        DUET_CHECK(!bus.read32(kArm7, m8ChannelReg(channel, 4u), word));
        DUET_CHECK(!bus.read16(kArm7, m8ChannelReg(channel, 8u), half));
        DUET_CHECK(!bus.read16(kArm7, m8ChannelReg(channel, 10u), half));
        DUET_CHECK(!bus.read32(kArm7, m8ChannelReg(channel, 12u), word));
        DUET_CHECK(bus.read32(kArm9, m8ChannelReg(channel, 0u), word));
        DUET_CHECK(word == 0u);
        DUET_CHECK(bus.write32(kArm9, m8ChannelReg(channel, 0u), 0xFFFFFFFFu));
        DUET_CHECK(bus.read32(kArm7, m8ChannelReg(channel, 0u), word));
        DUET_CHECK(word == 0u);
    }

    // CNT: writable mask 0xFF7F837F with bit 31 reading live busy state.
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(0u, 0u), 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(0u, 0u), word));
    DUET_CHECK(word == 0xFF7F837Fu);
    DUET_CHECK(m.audio().channelBusy(0u));

    // Byte and halfword CNT accesses merge with the preserved fields.
    DUET_CHECK(bus.write16(kArm7, m8ChannelReg(0u, 0u), 0x0000u));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(0u, 0u), word));
    DUET_CHECK(word == 0xFF7F0000u);  // busy unchanged, low half cleared
    // Byte +1 covers CNT bits 8-15; only bits 8, 9 and 15 survive the mask.
    DUET_CHECK(bus.write8(kArm7, m8ChannelReg(0u, 1u), 0x83u));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(0u, 0u), word));
    DUET_CHECK(word == 0xFF7F8300u);
    DUET_CHECK(bus.read16(kArm7, m8ChannelReg(0u, 0u), half));
    DUET_CHECK(half == 0x8300u);
    DUET_CHECK(bus.read8(kArm7, m8ChannelReg(0u, 3u), byte));
    DUET_CHECK(byte == 0xFFu);
    // Clearing bit 31 through the upper halfword stops the channel.
    DUET_CHECK(bus.write16(kArm7, m8ChannelReg(0u, 2u), 0x0000u));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(0u, 0u), word));
    DUET_CHECK(word == 0x00008300u);
    DUET_CHECK(!m.audio().channelBusy(0u));

    // The same partial-access path exists on the last channel bank.
    DUET_CHECK(bus.write8(kArm7, m8ChannelReg(15u, 3u), 0xFFu));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(15u, 0u), word));
    DUET_CHECK(word == 0xFF000000u);
    DUET_CHECK(m.audio().channelBusy(15u));
    DUET_CHECK(bus.write8(kArm7, m8ChannelReg(15u, 3u), 0u));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(15u, 0u), word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(!m.audio().channelBusy(15u));

    // Write-only channel registers reject unsupported widths on ARM7. The
    // wrong-CPU (ARM9) path is ignored by hardware and must not abort.
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(0u, 4u), 0xFFFFFFFFu));
    DUET_CHECK(bus.write16(kArm7, m8ChannelReg(0u, 8u), 0x1234u));
    DUET_CHECK(bus.write16(kArm7, m8ChannelReg(0u, 10u), 0xFFFFu));
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(0u, 12u), 0xFFFFFFFFu));
    DUET_CHECK(bus.write32(kArm9, m8ChannelReg(0u, 4u), 0u));
    DUET_CHECK(bus.write16(kArm9, m8ChannelReg(0u, 8u), 0u));
    DUET_CHECK(bus.write16(kArm9, m8ChannelReg(0u, 10u), 0u));
    DUET_CHECK(bus.write32(kArm9, m8ChannelReg(0u, 12u), 0u));
    // Pokemon HeartGold ARM9 code clears SOUND4SAD/SOUND5SAD with word stores
    // at 0x04000444/0x04000454; on DS these wrong-CPU stores are ignored.
    DUET_CHECK(bus.write32(kArm9, 0x04000444u, 0u));
    DUET_CHECK(bus.write32(kArm9, 0x04000454u, 0u));
    DUET_CHECK(bus.read32(kArm9, 0x04000444u, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, 0x04000454u, word) && word == 0u);
    DUET_CHECK(!bus.write32(kArm9, 0x04000508u, 0u));
    DUET_CHECK(!bus.write32(kArm9, 0x04000445u, 0u));
    DUET_CHECK(!bus.write16(kArm7, m8ChannelReg(0u, 4u), 0u));
    DUET_CHECK(!bus.write8(kArm7, m8ChannelReg(0u, 4u), 0u));
    DUET_CHECK(!bus.write32(kArm7, m8ChannelReg(0u, 8u), 0u));
    DUET_CHECK(!bus.write8(kArm7, m8ChannelReg(0u, 8u), 0u));
    DUET_CHECK(!bus.write32(kArm7, m8ChannelReg(0u, 10u), 0u));
    DUET_CHECK(!bus.write8(kArm7, m8ChannelReg(0u, 10u), 0u));
    DUET_CHECK(!bus.write16(kArm7, m8ChannelReg(0u, 12u), 0u));
    DUET_CHECK(!bus.write8(kArm7, m8ChannelReg(0u, 12u), 0u));
    // Unaligned and unsupported CNT widths.
    DUET_CHECK(!bus.read32(kArm7, m8ChannelReg(0u, 1u), word));
    DUET_CHECK(!bus.write32(kArm7, m8ChannelReg(0u, 2u), 0u));

    // SOUNDCNT: ARM7 read/write, mask 0xBF7F, byte/halfword/word paths.
    DUET_CHECK(bus.read16(kArm7, kM8SoundCnt, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm7, kM8SoundCnt, half));
    DUET_CHECK(half == 0xBF7Fu);
    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0u));
    DUET_CHECK(bus.write8(kArm7, kM8SoundCnt, 0xFFu));
    DUET_CHECK(bus.read16(kArm7, kM8SoundCnt, half));
    DUET_CHECK(half == 0x007Fu);
    DUET_CHECK(bus.write8(kArm7, kM8SoundCnt + 1u, 0xFFu));
    DUET_CHECK(bus.read16(kArm7, kM8SoundCnt, half));
    DUET_CHECK(half == 0xBF7Fu);
    DUET_CHECK(bus.read8(kArm7, kM8SoundCnt, byte));
    DUET_CHECK(byte == 0x7Fu);
    DUET_CHECK(bus.read8(kArm7, kM8SoundCnt + 1u, byte));
    DUET_CHECK(byte == 0xBFu);
    DUET_CHECK(bus.write32(kArm7, kM8SoundCnt, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm7, kM8SoundCnt, word));
    DUET_CHECK(word == 0x0000BF7Fu);
    DUET_CHECK(!bus.write16(kArm7, kM8SoundCnt + 2u, 0u));
    DUET_CHECK(!bus.write8(kArm7, kM8SoundCnt + 2u, 0u));
    DUET_CHECK(bus.read16(kArm9, kM8SoundCnt, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(bus.write16(kArm9, kM8SoundCnt, 0xFFFFu));
    DUET_CHECK(bus.read32(kArm9, kM8SoundCnt, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(bus.write32(kArm9, kM8SoundCnt, 0xFFFFFFFFu));
    DUET_CHECK(m.audio().readSoundCnt() == 0xBF7Fu);

    // SOUNDBIAS: resets to 0x200, mask 0x03FF, 16/32-bit accepted.
    DUET_CHECK(bus.read16(kArm7, kM8SoundBias, half));
    DUET_CHECK(half == 0x0200u);
    DUET_CHECK(bus.write16(kArm7, kM8SoundBias, 0xFFFFu));
    DUET_CHECK(bus.read16(kArm7, kM8SoundBias, half));
    DUET_CHECK(half == 0x03FFu);
    DUET_CHECK(bus.write32(kArm7, kM8SoundBias, 0xFFFFFFFFu));
    DUET_CHECK(bus.read32(kArm7, kM8SoundBias, word));
    DUET_CHECK(word == 0x000003FFu);
    DUET_CHECK(!bus.write8(kArm7, kM8SoundBias, 0u));
    DUET_CHECK(!bus.write16(kArm7, kM8SoundBias + 2u, 0u));
    DUET_CHECK(bus.read16(kArm9, kM8SoundBias, half));
    DUET_CHECK(half == 0u);
    DUET_CHECK(bus.write16(kArm9, kM8SoundBias, 0u));
    DUET_CHECK(bus.read32(kArm9, kM8SoundBias, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.audio().readSoundBias() == 0x03FFu);

    // Capture units 0x04000508-0x0400051F are deliberately not implemented.
    const std::uint32_t captureAddresses[4] = {0x04000508u, 0x04000510u,
                                               0x04000518u, 0x0400051Cu};
    for (std::uint32_t address : captureAddresses) {
        DUET_CHECK(!bus.read32(kArm7, address, word));
        DUET_CHECK(!bus.write32(kArm7, address, 0u));
        DUET_CHECK(!bus.read16(kArm7, address, half));
        DUET_CHECK(!bus.write16(kArm7, address, 0u));
    }

    // reset() restores the documented power-on register values.
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(7u, 0u), 0x8000007Fu));
    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0x807Fu));
    DUET_CHECK(bus.write16(kArm7, kM8SoundBias, 0x0000u));
    m.reset();
    DUET_CHECK(!m.audio().channelBusy(7u));
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(7u, 0u), word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.audio().readSoundCnt() == 0u);
    DUET_CHECK(m.audio().readSoundBias() == SoundUnit::kDefaultBias);
    DUET_CHECK(bus.read16(kArm7, kM8SoundBias, half));
    DUET_CHECK(half == 0x0200u);
}

void m8ConfigurePcm8(Machine& m, unsigned channel, std::uint32_t sad,
                     unsigned loopWords, unsigned lengthWords,
                     unsigned repeat) {
    SystemBus& bus = m.bus();
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(channel, 4u), sad));
    DUET_CHECK(bus.write16(kArm7, m8ChannelReg(channel, 8u), 0xFE00u));
    DUET_CHECK(bus.write16(kArm7, m8ChannelReg(channel, 10u),
                           static_cast<std::uint16_t>(loopWords)));
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(channel, 12u), lengthWords));
    const std::uint32_t cnt =
        (1u << 31) | ((repeat & 0x3u) << 27) | (64u << 16) | 127u;
    DUET_CHECK(bus.write32(kArm7, m8ChannelReg(channel, 0u), cnt));
}

void testM8SoundPlaybackThroughMachine() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
    SystemBus& bus = m.bus();
    M8RecordingAudioSink sink;

    DUET_CHECK(m.audioSink() == nullptr);
    m.setAudioSink(&sink);
    DUET_CHECK(m.audioSink() == &sink);

    // 16 bytes of PCM8 data in main RAM: four 0x40 (+64) then four 0xC0 (-64),
    // repeated twice.
    const std::uint32_t data = 0x02000000u;
    const std::uint8_t pcm[16] = {
        0x40u, 0x40u, 0x40u, 0x40u, 0xC0u, 0xC0u, 0xC0u, 0xC0u,
        0x40u, 0x40u, 0x40u, 0x40u, 0xC0u, 0xC0u, 0xC0u, 0xC0u};
    for (unsigned i = 0u; i < 16u; i += 4u) {
        const std::uint32_t word =
            static_cast<std::uint32_t>(pcm[i]) |
            (static_cast<std::uint32_t>(pcm[i + 1u]) << 8) |
            (static_cast<std::uint32_t>(pcm[i + 2u]) << 16) |
            (static_cast<std::uint32_t>(pcm[i + 3u]) << 24);
        DUET_CHECK(bus.write32(kArm7, data + i, word));
    }

    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0x807Fu));
    m8ConfigurePcm8(m, 0u, data, 0u, 4u, 2u);  // one-shot, 16 bytes
    std::uint32_t reg = 0u;
    DUET_CHECK(bus.read32(kArm7, m8ChannelReg(0u, 0u), reg));
    DUET_CHECK(reg == ((1u << 31) | (2u << 27) | (64u << 16) | 127u));
    DUET_CHECK(m.audio().channelBusy(0u));

    // Samples are delivered on the 1024-cycle grid as the machine ticks; the
    // sink is called synchronously from the emulation thread.
    m.runMasterCycles(1023u);
    DUET_CHECK(sink.frames.empty());
    m.runMasterCycles(1u);
    DUET_CHECK(sink.frames.size() == 1u);
    DUET_CHECK(sink.frames[0].left == 0 && sink.frames[0].right == 0);
    DUET_CHECK(m.audio().samplesProduced() == 1u);

    // Frames 3..18 carry bytes 0..15; one-shot busy clears in frame 18.
    m.runMasterCycles(23u * SoundUnit::kMixIntervalCycles);
    DUET_CHECK(sink.frames.size() == 24u);
    DUET_CHECK(m.audio().samplesProduced() == 24u);
    const std::int16_t expected[16] = {
        8192, 8192, 8192, 8192, -8192, -8192, -8192, -8192,
        8192, 8192, 8192, 8192, -8192, -8192, -8192, -8192};
    DUET_CHECK(sink.frames[1].left == 0 && sink.frames[1].right == 0);
    for (unsigned i = 0u; i < 16u; ++i) {
        DUET_CHECK(sink.frames[2u + i].left == expected[i]);
        DUET_CHECK(sink.frames[2u + i].right == expected[i]);
    }
    for (std::size_t i = 18u; i < sink.frames.size(); ++i) {
        DUET_CHECK(sink.frames[i].left == 0);
        DUET_CHECK(sink.frames[i].right == 0);
    }
    DUET_CHECK(!m.audio().channelBusy(0u));
    std::uint64_t refillBursts = m.audio().refillBursts();
    DUET_CHECK(refillBursts == 1u);
    DUET_CHECK(m.audio().fifoUnderruns() == 0u);

    // Determinism across scheduler chunk sizes: one big run vs. irregular
    // chunks of the same total length produce identical frames and state.
    const std::uint64_t total = 30u * SoundUnit::kMixIntervalCycles;
    m.reset();
    DUET_CHECK(m.audioSink() == &sink);
    DUET_CHECK(!m.audio().channelBusy(0u));
    DUET_CHECK(m.audio().readSoundCnt() == 0u);
    DUET_CHECK(m.audio().readSoundBias() == SoundUnit::kDefaultBias);
    DUET_CHECK(m.audio().samplesProduced() == 0u);
    DUET_CHECK(m.audio().refillBursts() == 0u);
    sink.frames.clear();
    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0x807Fu));
    m8ConfigurePcm8(m, 0u, data, 0u, 4u, 2u);
    m.runMasterCycles(total);
    const std::vector<StereoFrame> reference = sink.frames;
    DUET_CHECK(reference.size() == 30u);
    DUET_CHECK(m.masterCycles() == total);

    m.reset();
    sink.frames.clear();
    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0x807Fu));
    m8ConfigurePcm8(m, 0u, data, 0u, 4u, 2u);
    const std::uint64_t chunks[8] = {1u, 1023u, 2u, 1022u,
                                     7u, 511u, 513u, 4096u};
    std::uint64_t remaining = total;
    std::size_t chunkIndex = 0u;
    while (remaining > 0u) {
        const std::uint64_t step =
            chunks[chunkIndex % 8u] < remaining ? chunks[chunkIndex % 8u]
                                                : remaining;
        m.runMasterCycles(step);
        remaining -= step;
        ++chunkIndex;
    }
    DUET_CHECK(m.masterCycles() == total);
    DUET_CHECK(sink.frames.size() == reference.size());
    for (std::size_t i = 0u; i < reference.size() && i < sink.frames.size(); ++i) {
        DUET_CHECK(sink.frames[i].left == reference[i].left);
        DUET_CHECK(sink.frames[i].right == reference[i].right);
    }
    DUET_CHECK(m.audio().samplesProduced() == 30u);
    DUET_CHECK(m.audio().refillBursts() == 1u);

    // Audio runs alongside the M7 display cadence without disturbing it:
    // 560190 master cycles contain 547 complete 1024-cycle audio samples.
    m.reset();
    sink.frames.clear();
    DUET_CHECK(bus.write16(kArm7, kM8SoundCnt, 0x807Fu));
    m8ConfigurePcm8(m, 0u, data, 0u, 4u, 2u);
    m.runMasterCycles(Machine::kDisplayFrameCycles);
    DUET_CHECK(m.masterCycles() == Machine::kDisplayFrameCycles);
    DUET_CHECK(m.display().vcount() == 262u);  // last physical line
    m.stepMasterCycle();
    DUET_CHECK(m.display().vcount() == 0u);  // next tick wraps to line 0
    DUET_CHECK(sink.frames.size() ==
               Machine::kDisplayFrameCycles / SoundUnit::kMixIntervalCycles);
    DUET_CHECK(sink.frames.size() == 547u);

    // Detaching the sink stops delivery while the sound hardware keeps
    // producing samples and advancing.
    m.setAudioSink(nullptr);
    DUET_CHECK(m.audioSink() == nullptr);
    const std::size_t delivered = sink.frames.size();
    const std::uint64_t produced = m.audio().samplesProduced();
    m.runMasterCycles(4u * SoundUnit::kMixIntervalCycles);
    DUET_CHECK(sink.frames.size() == delivered);
    DUET_CHECK(m.audio().samplesProduced() == produced + 4u);
}

// ---------------------------------------------------------------------------
// M9: Game Card hardware through SystemBus / Machine
// ---------------------------------------------------------------------------

namespace cart = duet::cart;

constexpr std::uint32_t kCardAuxSpiCnt = cart::GameCardController::kAuxSpiCntAddress;
constexpr std::uint32_t kCardAuxSpiData = cart::GameCardController::kAuxSpiDataAddress;
constexpr std::uint32_t kCardRomCtrl = cart::GameCardController::kRomCtrlAddress;
constexpr std::uint32_t kCardCommand = cart::GameCardController::kCommandAddress;
constexpr std::uint32_t kCardSeed0Low = cart::GameCardController::kSeed0LowAddress;
constexpr std::uint32_t kCardSeed1Low = cart::GameCardController::kSeed1LowAddress;
constexpr std::uint32_t kCardSeed0High = cart::GameCardController::kSeed0HighAddress;
constexpr std::uint32_t kCardSeed1High = cart::GameCardController::kSeed1HighAddress;
constexpr std::uint32_t kCardData = cart::GameCardController::kDataAddress;
constexpr std::uint32_t kExmemCnt = cart::GameCardController::kExmemCntAddress;

class SystemTestBackup final : public cart::BackupMemory {
public:
    int resets = 0;
    bool selected = false;
    std::size_t transfers = 0u;
    std::uint8_t responseXor = 0xAAu;

    void reset() noexcept override {
        ++resets;
        selected = false;
    }

    void setChipSelect(bool value) noexcept override { selected = value; }

    std::uint8_t transfer(std::uint8_t out) noexcept override {
        ++transfers;
        return static_cast<std::uint8_t>(out ^ responseXor);
    }
};

class SystemTestCartridge final : public cart::Cartridge {
public:
    std::vector<std::uint8_t> rom;
    SystemTestBackup backup;
    int resets = 0;
    bool withBackup = true;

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
        return cartWord(rom, 0x60u);
    }

    void reset() noexcept override { ++resets; }

    cart::BackupMemory* backupMemory() noexcept override {
        return withBackup ? &backup : nullptr;
    }

    static std::uint32_t cartWord(const std::vector<std::uint8_t>& bytes,
                                  std::size_t offset) {
        std::uint32_t value = 0u;
        for (unsigned b = 0u; b < 4u; ++b) {
            const std::size_t index = offset + b;
            const std::uint8_t byte = index < bytes.size() ? bytes[index] : 0xFFu;
            value |= static_cast<std::uint32_t>(byte) << (b * 8u);
        }
        return value;
    }
};

void fillGameCardTestRom(std::vector<std::uint8_t>& rom,
                         std::size_t size = 0x10000u) {
    rom.resize(size);
    for (std::size_t i = 0u; i < size; ++i) {
        rom[i] = static_cast<std::uint8_t>(
            (i * 29u + (i >> 8) * 7u + 3u) & 0xFFu);
    }
    if (size > 0x14u) {
        rom[0x0Cu] = 0x41u;  // "ABCD" gamecode
        rom[0x0Du] = 0x42u;
        rom[0x0Eu] = 0x43u;
        rom[0x0Fu] = 0x44u;
        rom[0x13u] = 0x05u;  // seed table index 5
    }
    if (size > 0x64u) {
        rom[0x60u] = 0x78u;  // chip ID 0x12345678
        rom[0x61u] = 0x56u;
        rom[0x62u] = 0x34u;
        rom[0x63u] = 0x12u;
    }
}

void programCardCommand(Machine& m, CpuModel cpu,
                        const std::array<std::uint8_t, 8>& command) {
    for (unsigned i = 0u; i < 8u; ++i) {
        DUET_CHECK(m.bus().write8(cpu, kCardCommand + i, command[i]));
    }
}

bool stepUntilCardReady(Machine& m, unsigned slot,
                        std::uint32_t maxCycles = 100000u) {
    for (std::uint32_t i = 0u; i < maxCycles; ++i) {
        if (m.gameCard().dataReady(slot)) {
            return true;
        }
        m.stepMasterCycle();
    }
    return m.gameCard().dataReady(slot);
}

const std::array<std::uint8_t, 8> kSystemCmdHeaderZero = {
    0x00u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
const std::array<std::uint8_t, 8> kSystemCmdHeader10 = {
    0x00u, 0u, 0u, 0u, 0x10u, 0u, 0u, 0u};
const std::array<std::uint8_t, 8> kSystemCmd90 = {
    0x90u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};

void testGameCardRegistersThroughSystemBus() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));

    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // AUXSPICNT has 16-bit and byte-lane access at +0/+1; AUXSPIDATA also
    // accepts halfword access at 0x040001A2 (low byte is the transfer byte).
    // The 32-bit AUXSPICNT view and the other Game Card register widths
    // remain rejected.
    DUET_CHECK(!m.bus().read32(kArm9, kCardAuxSpiCnt, word));
    DUET_CHECK(!m.bus().write32(kArm9, kCardAuxSpiCnt, 0u));
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiData, half) && half == 0u);
    DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiData, 0u));
    DUET_CHECK(!m.bus().read32(kArm9, kCardAuxSpiData, word));
    DUET_CHECK(!m.bus().write32(kArm9, kCardAuxSpiData, 0u));
    DUET_CHECK(!m.bus().read16(kArm9, kCardRomCtrl, half));
    DUET_CHECK(!m.bus().write16(kArm9, kCardRomCtrl, 0u));
    DUET_CHECK(!m.bus().read16(kArm9, kCardCommand, half));
    DUET_CHECK(!m.bus().write16(kArm9, kCardCommand, 0u));
    DUET_CHECK(!m.bus().read8(kArm9, kCardSeed0Low, byte));
    DUET_CHECK(!m.bus().read32(kArm9, kCardSeed0High, word));
    DUET_CHECK(!m.bus().read16(kArm9, kCardData, half));
    DUET_CHECK(!m.bus().write16(kArm9, kCardData, 0u));

    // Command bytes are write-only and read back as zero.
    for (unsigned i = 0u; i < 8u; ++i) {
        DUET_CHECK(m.bus().write8(kArm9, kCardCommand + i,
                                  static_cast<std::uint8_t>(0xA0u + i)));
    }
    for (unsigned i = 0u; i < 8u; ++i) {
        DUET_CHECK(m.bus().read8(kArm9, kCardCommand + i, byte));
        DUET_CHECK(byte == 0u);
    }

    // AUXSPICNT byte lanes merge into the 16-bit register and preserve the
    // other byte; each CPU keeps its own copy. HeartGold writes 0xC0 to
    // the high byte at +1 during card setup.
    DUET_CHECK(m.bus().read8(kArm9, kCardAuxSpiCnt, byte) && byte == 0u);
    DUET_CHECK(m.bus().read8(kArm9, kCardAuxSpiCnt + 1u, byte) && byte == 0u);
    DUET_CHECK(m.bus().write8(kArm9, kCardAuxSpiCnt + 1u, 0xC0u));
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiCnt, half) && half == 0xC000u);
    DUET_CHECK(m.bus().read8(kArm9, kCardAuxSpiCnt, byte) && byte == 0u);
    DUET_CHECK(m.bus().read8(kArm9, kCardAuxSpiCnt + 1u, byte) && byte == 0xC0u);
    DUET_CHECK(m.bus().write8(kArm9, kCardAuxSpiCnt, 0xFFu));
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiCnt, half) && half == 0xC043u);
    DUET_CHECK(m.bus().write8(kArm9, kCardAuxSpiCnt + 1u, 0xFFu));
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiCnt, half) && half == 0xE043u);
    DUET_CHECK(m.bus().read8(kArm9, kCardAuxSpiCnt + 1u, byte) && byte == 0xE0u);
    DUET_CHECK(m.bus().read16(kArm7, kCardAuxSpiCnt, half) && half == 0u);
    DUET_CHECK(m.bus().write8(kArm7, kCardAuxSpiCnt + 1u, 0x80u));
    DUET_CHECK(m.bus().read16(kArm7, kCardAuxSpiCnt, half) && half == 0x8000u);
    DUET_CHECK(m.bus().read8(kArm7, kCardAuxSpiCnt, byte) && byte == 0u);
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiCnt, half) && half == 0xE043u);

    // Both CPUs have private copies of AUXSPICNT/AUXSPIDATA/ROMCTRL/seeds.
    DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiCnt, 0xFFFFu));
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiCnt, half));
    DUET_CHECK(half == 0xE043u);
    DUET_CHECK(m.bus().write16(kArm7, kCardAuxSpiCnt, 0x8001u));
    DUET_CHECK(m.bus().read16(kArm7, kCardAuxSpiCnt, half));
    DUET_CHECK(half == 0x8001u);
    DUET_CHECK(m.bus().read16(kArm9, kCardAuxSpiCnt, half));
    DUET_CHECK(half == 0xE043u);

    DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl, 0xFFFFFFFFu));
    DUET_CHECK(m.bus().read32(kArm9, kCardRomCtrl, word));
    DUET_CHECK(word == 0x7F7F7FFFu);  // Bit 15 is write-only, bit 31 idle, mask applied.
    DUET_CHECK(m.bus().read32(kArm7, kCardRomCtrl, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.bus().write32(kArm7, kCardRomCtrl, 0x00000000u));
    DUET_CHECK(m.bus().read32(kArm9, kCardRomCtrl, word));
    DUET_CHECK(word == 0x7F7F7FFFu);

    DUET_CHECK(m.bus().write32(kArm9, kCardSeed0Low, 0x12345678u));
    DUET_CHECK(m.bus().write32(kArm9, kCardSeed1Low, 0x9ABCDEF0u));
    DUET_CHECK(m.bus().read32(kArm9, kCardSeed0Low, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(m.bus().read32(kArm9, kCardSeed1Low, word));
    DUET_CHECK(word == 0x9ABCDEF0u);
    DUET_CHECK(m.bus().read32(kArm7, kCardSeed0Low, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.bus().write16(kArm9, kCardSeed0High, 0xFFFFu));
    DUET_CHECK(m.bus().write16(kArm9, kCardSeed1High, 0x0081u));
    DUET_CHECK(m.bus().read16(kArm9, kCardSeed0High, half));
    DUET_CHECK(half == 0x007Fu);
    DUET_CHECK(m.bus().read16(kArm9, kCardSeed1High, half));
    DUET_CHECK(half == 0x0001u);
    DUET_CHECK(m.bus().read16(kArm7, kCardSeed0High, half));
    DUET_CHECK(half == 0u);

    // EXMEMCNT: low local bits of each CPU, upper shared bits owned by ARM9.
    DUET_CHECK(m.bus().read16(kArm9, kExmemCnt, half));
    DUET_CHECK(half == 0x6000u);
    DUET_CHECK(m.bus().read16(kArm7, kExmemCnt, half));
    DUET_CHECK(half == 0x6000u);
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0xFFFFu));
    DUET_CHECK(m.bus().read16(kArm9, kExmemCnt, half));
    DUET_CHECK(half == 0xE8FFu);
    DUET_CHECK(m.bus().read16(kArm7, kExmemCnt, half));
    DUET_CHECK(half == 0xE880u);
    DUET_CHECK(m.bus().write16(kArm7, kExmemCnt, 0x0055u));
    DUET_CHECK(m.bus().read16(kArm7, kExmemCnt, half));
    DUET_CHECK(half == 0xE8D5u);
    DUET_CHECK(m.bus().read16(kArm9, kExmemCnt, half));
    DUET_CHECK(half == 0xE8FFu);
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x0000u));
    DUET_CHECK(m.bus().read16(kArm9, kExmemCnt, half));
    DUET_CHECK(half == 0x6000u);
    DUET_CHECK(m.bus().read16(kArm7, kExmemCnt, half));
    DUET_CHECK(half == 0x6055u);

    // No transfer active: data reads are open-bus 0xFFFFFFFF and writes are ignored.
    DUET_CHECK(m.bus().read32(kArm9, kCardData, word));
    DUET_CHECK(word == 0xFFFFFFFFu);
    DUET_CHECK(m.bus().read32(kArm7, kCardData, word));
    DUET_CHECK(word == 0xFFFFFFFFu);
    DUET_CHECK(m.bus().write32(kArm9, kCardData, 0xDEADBEEFu));
    DUET_CHECK(m.bus().read32(kArm9, kCardData, word));
    DUET_CHECK(word == 0xFFFFFFFFu);
}

// Regression for Pokemon HeartGold's ARM9 GBA-slot presence check: after
// configuring EXMEMCNT for 18-cycle GBA ROM timing it reads header byte 0xB2
// (the fixed GBA value 0x96) at 0x080000B2. With no GBA cartridge inserted the
// slot must return the documented open-bus values instead of a data abort.
void testGbaSlotOpenBusThroughSystemBus() {
    Machine m;
    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // Reset EXMEMCNT is 0x6000 (ARM9 owns the GBA slot, 10-cycle ROM timing).
    // Program 6-cycle timing (bits 2-3 = 2, bit 4 = 0): open bus is address/2.
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x6008u));
    DUET_CHECK(m.bus().read16(kArm9, 0x08000004u, half));
    DUET_CHECK(half == 0x0002u);
    DUET_CHECK(m.bus().read8(kArm9, 0x08000004u, byte));
    DUET_CHECK(byte == 0x02u);
    DUET_CHECK(m.bus().read8(kArm9, 0x08000005u, byte));
    DUET_CHECK(byte == 0x00u);
    DUET_CHECK(m.bus().read32(kArm9, 0x08000000u, word));
    DUET_CHECK(word == 0x00010000u);
    // Deselected ARM7 reads zero from the same address.
    DUET_CHECK(m.bus().read8(kArm7, 0x08000000u, byte));
    DUET_CHECK(byte == 0u);
    DUET_CHECK(m.bus().read32(kArm7, 0x08000000u, word));
    DUET_CHECK(word == 0u);

    // 18-cycle timing (bits 2-3 = 3): selected CPU sees High-Z 0xFF/0xFFFF.
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x600Cu));
    DUET_CHECK(m.bus().read8(kArm9, 0x080000B2u, byte));
    DUET_CHECK(byte == 0xFFu);
    DUET_CHECK(m.bus().read16(kArm9, 0x080000B2u, half));
    DUET_CHECK(half == 0xFFFFu);
    DUET_CHECK(m.bus().read32(kArm9, 0x08000000u, word));
    DUET_CHECK(word == 0xFFFFFFFFu);

    // Bit 7 switches GBA-slot ownership to ARM7; local timing is per CPU.
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x608Cu));
    DUET_CHECK(m.bus().write16(kArm7, kExmemCnt, 0x000Cu));
    DUET_CHECK(m.bus().read16(kArm7, kExmemCnt, half));
    DUET_CHECK(half == 0x608Cu);
    DUET_CHECK(m.bus().read16(kArm7, 0x08000000u, half));
    DUET_CHECK(half == 0xFFFFu);
    DUET_CHECK(m.bus().read16(kArm9, 0x08000000u, half));
    DUET_CHECK(half == 0u);

    // GBA-slot SRAM window: 0xFF when selected, 0x00 when deselected.
    DUET_CHECK(m.bus().read8(kArm7, 0x0A000000u, byte));
    DUET_CHECK(byte == 0xFFu);
    DUET_CHECK(m.bus().read32(kArm7, 0x0A000000u, word));
    DUET_CHECK(word == 0xFFFFFFFFu);
    DUET_CHECK(m.bus().read8(kArm9, 0x0A000000u, byte));
    DUET_CHECK(byte == 0u);
    DUET_CHECK(m.bus().read32(kArm9, 0x0A000000u, word));
    DUET_CHECK(word == 0u);

    // Writes to the ROM and SRAM windows are accepted and ignored.
    DUET_CHECK(m.bus().write32(kArm7, 0x08000000u, 0x00000000u));
    DUET_CHECK(m.bus().write16(kArm7, 0x080000B2u, 0x0000u));
    DUET_CHECK(m.bus().write8(kArm7, 0x0A000000u, 0x00u));
    DUET_CHECK(m.bus().read16(kArm7, 0x080000B2u, half));
    DUET_CHECK(half == 0xFFFFu);
    DUET_CHECK(m.bus().read8(kArm7, 0x0A000000u, byte));
    DUET_CHECK(byte == 0xFFu);

    // Misaligned halfword/word reads and addresses past the windows fail.
    DUET_CHECK(!m.bus().read16(kArm7, 0x08000001u, half));
    DUET_CHECK(!m.bus().read32(kArm7, 0x08000002u, word));
    DUET_CHECK(!m.bus().read32(kArm9, 0x0B000000u, word));
    DUET_CHECK(!m.bus().read8(kArm9, 0x0B000000u, byte));
}

void testGameCardInterruptsMountAndOwnershipThroughMachine() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));

    SystemTestCartridge cart;
    fillGameCardTestRom(cart.rom);
    DUET_CHECK(!m.gameCard().mounted());

    // Mount raises media-change IRQ20 on both CPUs and resets the cartridge.
    m.gameCard().mount(&cart);
    DUET_CHECK(m.gameCard().mounted());
    DUET_CHECK(m.gameCard().cartridge() == &cart);
    DUET_CHECK(cart.resets == 1);
    DUET_CHECK(cart.backup.resets == 1);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 20));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 20));
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 20));
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 20));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // ARM9 owns the card after reset. A 4-byte header read raises IRQ19 only
    // when the owning CPU enabled AUXSPICNT bit 14.
    DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiCnt, 0xC000u));
    programCardCommand(m, kArm9, kSystemCmdHeaderZero);
    DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                               0x20000000u | 0x80000000u | (7u << 24u)));
    DUET_CHECK(m.gameCard().transferBusy());
    DUET_CHECK(m.bus().read32(kArm9, kCardRomCtrl, word));
    DUET_CHECK((word & 0x80000000u) != 0u);
    DUET_CHECK(stepUntilCardReady(m, 0u));
    DUET_CHECK(m.bus().read32(kArm9, kCardData, word));
    DUET_CHECK(word == SystemTestCartridge::cartWord(cart.rom, 0u));
    DUET_CHECK(!m.gameCard().transferBusy());
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 19));
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 19));

    // With bit 14 clear, completion still finishes but raises no IRQ.
    DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiCnt, 0x8000u));
    programCardCommand(m, kArm9, kSystemCmdHeader10);
    DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                               0x20000000u | 0x80000000u | (7u << 24u)));
    DUET_CHECK(stepUntilCardReady(m, 0u));
    DUET_CHECK(m.bus().read32(kArm9, kCardData, word));
    DUET_CHECK(word == SystemTestCartridge::cartWord(cart.rom, 0x10u));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.arm7Interrupts().pending() == 0u);

    // Hand the card to ARM7 through EXMEMCNT bit 11. ARM9 sees no data and
    // cannot start a transfer; ARM7 owns IRQ19 and the data port.
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x6800u));
    DUET_CHECK(m.gameCard().slotOwnsCard(1u));
    DUET_CHECK(!m.gameCard().slotOwnsCard(0u));
    DUET_CHECK(m.bus().write16(kArm7, kCardAuxSpiCnt, 0xC000u));
    programCardCommand(m, kArm7, kSystemCmd90);
    DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                               0x20000000u | 0x80000000u | (7u << 24u)));
    DUET_CHECK(!m.gameCard().transferBusy());
    DUET_CHECK(m.bus().write32(kArm7, kCardRomCtrl,
                               0x20000000u | 0x80000000u | (7u << 24u)));
    DUET_CHECK(m.gameCard().transferBusy());
    DUET_CHECK(!m.gameCard().dataReady(0u));
    DUET_CHECK(m.bus().read32(kArm9, kCardData, word));
    DUET_CHECK(word == 0xFFFFFFFFu);
    DUET_CHECK(stepUntilCardReady(m, 1u));
    DUET_CHECK(m.bus().read32(kArm7, kCardData, word));
    DUET_CHECK(word == 0x12345678u);  // Chip ID bytes repeat every four bytes.
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 19));
    DUET_CHECK(m.arm9Interrupts().pending() == 0u);
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 19));

    // Unmount raises IRQ20 on both CPUs and reaches both CPU IRQ lines.
    DUET_CHECK(m.bus().write16(kArm9, kIme, 1u));
    DUET_CHECK(m.bus().write16(kArm7, kIme, 1u));
    DUET_CHECK(m.bus().write32(kArm9, kIe, 1u << 20));
    DUET_CHECK(m.bus().write32(kArm7, kIe, 1u << 20));
    const int cartResetsBefore = cart.resets;
    const int backupResetsBefore = cart.backup.resets;
    m.gameCard().unmount();
    DUET_CHECK(!m.gameCard().mounted());
    DUET_CHECK(m.gameCard().cartridge() == nullptr);
    DUET_CHECK(cart.resets == cartResetsBefore + 1);
    DUET_CHECK(cart.backup.resets == backupResetsBefore + 1);
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 20));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 20));
    DUET_CHECK(m.arm9().irqLine());
    DUET_CHECK(m.arm7().irqLine());
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 20));
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 20));
    DUET_CHECK(!m.arm9().irqLine());
    DUET_CHECK(!m.arm7().irqLine());

    // Mounting again after unmount works and does not require a reset.
    m.gameCard().mount(&cart);
    DUET_CHECK(m.gameCard().mounted());
    DUET_CHECK(m.arm9Interrupts().pending() == (1u << 20));
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 20));
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 20));
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 20));
    (void)half;
}

void testGameCardDmaIntegrationThroughMachine() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();
    Machine m;
    DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
    DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));

    SystemTestCartridge cart;
    fillGameCardTestRom(cart.rom);
    m.gameCard().mount(&cart);
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 20));
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 20));

    std::uint32_t word = 0u;

    // --- ARM9 DMA1 drains a full 0x200-byte header read (128 DRQ passes) ---
    constexpr std::uint32_t kArm9Dest = 0x02001000u;
    DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiCnt, 0xC000u));
    programCardCommand(m, kArm9, kSystemCmdHeaderZero);
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 0u), kCardData));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 4u), kArm9Dest));
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u),
                               1u | kDmaSrcFixed | kDmaRepeat | kDmaUnit32 |
                                   kDmaArm9DsCart | kDmaEnable));
    DUET_CHECK(m.arm9Dma().enabled(1u));
    DUET_CHECK(!m.arm9Dma().busy());
    // ROMCTRL N=1 -> 0x200 bytes, RESB released, start.
    DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                               0x20000000u | 0x80000000u | (1u << 24u)));
    DUET_CHECK(m.gameCard().transferBusy());
    bool completed = false;
    for (unsigned i = 0u; i < 10000u; ++i) {
        if (!m.gameCard().transferBusy()) {
            completed = true;
            break;
        }
        m.stepMasterCycle();
    }
    DUET_CHECK(completed);
    DUET_CHECK(m.arm9Dma().enabled(1u));  // Repeat keeps the channel armed.
    DUET_CHECK(!m.arm9Dma().busy());
    DUET_CHECK((m.arm9Interrupts().pending() & (1u << 19)) != 0u);
    for (unsigned i = 0u; i < 128u; ++i) {
        DUET_CHECK(m.bus().read32(kArm9, kArm9Dest + i * 4u, word));
        DUET_CHECK(word == SystemTestCartridge::cartWord(cart.rom, i * 4u));
    }
    DUET_CHECK(m.bus().read32(kArm9, kArm9Dest + 128u * 4u, word));
    DUET_CHECK(word == 0u);  // No overrun past the final word.
    DUET_CHECK(m.bus().read32(kArm9, dmaReg(1u, 8u), word));
    DUET_CHECK(word == (1u | kDmaSrcFixed | kDmaRepeat | kDmaUnit32 |
                        kDmaArm9DsCart | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 19));
    // Disable DMA1 before reusing it.
    DUET_CHECK(m.bus().write32(kArm9, dmaReg(1u, 8u), 0u));
    DUET_CHECK(!m.arm9Dma().enabled(1u));

    // --- ARM7 DMA2 drains a 4-byte chip-ID read ---
    DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x6800u));
    constexpr std::uint32_t kArm7Dest = 0x02002000u;
    DUET_CHECK(m.bus().write16(kArm7, kCardAuxSpiCnt, 0xC000u));
    programCardCommand(m, kArm7, kSystemCmd90);
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 0u), kCardData));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 4u), kArm7Dest));
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 8u),
                               1u | kDmaSrcFixed | kDmaRepeat | kDmaUnit32 |
                                   kDmaArm7DsCart | kDmaEnable));
    DUET_CHECK(m.bus().write32(kArm7, kCardRomCtrl,
                               0x20000000u | 0x80000000u | (7u << 24u)));
    completed = false;
    for (unsigned i = 0u; i < 1000u; ++i) {
        if (!m.gameCard().transferBusy()) {
            completed = true;
            break;
        }
        m.stepMasterCycle();
    }
    DUET_CHECK(completed);
    DUET_CHECK(m.bus().read32(kArm7, kArm7Dest, word));
    DUET_CHECK(word == 0x12345678u);
    DUET_CHECK(m.arm7Dma().enabled(2u));
    DUET_CHECK(m.arm7Dma().busy() == false);
    // A repeat cartridge DMA channel moves nothing while no word is ready.
    m.runMasterCycles(100u);
    DUET_CHECK(m.bus().read32(kArm7, kArm7Dest + 4u, word));
    DUET_CHECK(word == 0u);
    DUET_CHECK(m.bus().write32(kArm7, dmaReg(2u, 8u), 0u));

    // --- A higher-priority pass pauses cartridge DMA on a lower channel ---
    // Fresh machine: ARM9 DMA1 is armed for cartridge DRQ and DMA0 (higher
    // priority) starts a two-word immediate pass just before the first card
    // word becomes due. DMA0 holds the controller for cycles 60-61, so the
    // ready word is not copied until cycle 62 even though DRQ is asserted.
    {
        Machine p;
        SystemTestCartridge priorityCart;
        DUET_CHECK(p.memory().loadArm9Bios(spin9.data(), spin9.size()));
        DUET_CHECK(p.memory().loadArm7Bios(spin7.data(), spin7.size()));
        fillGameCardTestRom(priorityCart.rom);
        p.gameCard().mount(&priorityCart);
        DUET_CHECK(p.bus().write32(kArm9, kIf, 1u << 20));
        DUET_CHECK(p.bus().write16(kArm9, kCardAuxSpiCnt, 0xC000u));
        programCardCommand(p, kArm9, kSystemCmdHeaderZero);
        DUET_CHECK(p.bus().write32(kArm9, 0x02000500u, 0x11223344u));
        DUET_CHECK(p.bus().write32(kArm9, 0x02000504u, 0x55667788u));
        DUET_CHECK(p.bus().write32(kArm9, 0x02000600u, 0u));
        DUET_CHECK(p.bus().write32(kArm9, 0x02000604u, 0u));
        DUET_CHECK(p.bus().write32(kArm9, 0x02001000u, 0u));
        DUET_CHECK(p.bus().write32(kArm9, 0x02001004u, 0u));
        // DMA1: cartridge DRQ, count 1, fixed source, repeat, 32-bit.
        DUET_CHECK(p.bus().write32(kArm9, dmaReg(1u, 0u), kCardData));
        DUET_CHECK(p.bus().write32(kArm9, dmaReg(1u, 4u), 0x02001000u));
        DUET_CHECK(p.bus().write32(kArm9, dmaReg(1u, 8u),
                                   1u | kDmaSrcFixed | kDmaRepeat | kDmaUnit32 |
                                       kDmaArm9DsCart | kDmaEnable));
        // Length 4 (N=7), RESB released, start. Start cycle is 0 (no tick yet),
        // first word is due at cycle 60.
        DUET_CHECK(p.bus().write32(kArm9, kCardRomCtrl,
                                   0x20000000u | 0x80000000u | (7u << 24u)));
        p.runMasterCycles(58u);  // Ticks 0..57; DMA current cycle is 57.
        // DMA0: count 2, 32-bit, immediate. Start due at cycle 59.
        DUET_CHECK(p.bus().write32(kArm9, dmaReg(0u, 0u), 0x02000500u));
        DUET_CHECK(p.bus().write32(kArm9, dmaReg(0u, 4u), 0x02000600u));
        DUET_CHECK(p.bus().write32(kArm9, dmaReg(0u, 8u),
                                   2u | kDmaUnit32 | kDmaEnable));
        std::uint32_t value = 0u;
        p.stepMasterCycle();  // Cycle 58: DMA0 start pending.
        DUET_CHECK(p.bus().read32(kArm9, 0x02000600u, value));
        DUET_CHECK(value == 0u);
        p.stepMasterCycle();  // Cycle 59: DMA0 unit 1; next unit due at 61.
        DUET_CHECK(p.bus().read32(kArm9, 0x02000600u, value));
        DUET_CHECK(value == 0x11223344u);
        DUET_CHECK(p.bus().read32(kArm9, 0x02000604u, value));
        DUET_CHECK(value == 0u);
        p.stepMasterCycle();  // Cycle 60: card word ready; DRQ starts DMA1,
                              // but DMA0 is still active and blocks it.
        DUET_CHECK(p.gameCard().dataReady(0u));
        DUET_CHECK(p.arm9Dma().channelActive(0u));
        DUET_CHECK(p.arm9Dma().channelActive(1u));
        DUET_CHECK(p.bus().read32(kArm9, 0x02001000u, value));
        DUET_CHECK(value == 0u);
        p.stepMasterCycle();  // Cycle 61: DMA0 unit 2 finishes; DMA1 still paused.
        DUET_CHECK(p.bus().read32(kArm9, 0x02000604u, value));
        DUET_CHECK(value == 0x55667788u);
        DUET_CHECK(!p.arm9Dma().channelActive(0u));
        DUET_CHECK(p.gameCard().dataReady(0u));
        DUET_CHECK(p.bus().read32(kArm9, 0x02001000u, value));
        DUET_CHECK(value == 0u);
        p.stepMasterCycle();  // Cycle 62: DMA1 runs and pops the card word.
        DUET_CHECK(p.bus().read32(kArm9, 0x02001000u, value));
        DUET_CHECK(value == SystemTestCartridge::cartWord(priorityCart.rom, 0u));
        DUET_CHECK(!p.gameCard().transferBusy());
        DUET_CHECK((p.arm9Interrupts().pending() & (1u << 19)) != 0u);
        DUET_CHECK(p.arm9Dma().enabled(1u));
        DUET_CHECK(!p.arm9Dma().busy());
    }
}

void testGameCardResetOwnershipAndSchedulerDeterminism() {
    auto spin9 = makeArm9SpinBios();
    auto spin7 = makeArm7SpinBios();

    auto makeMachine = [&](Machine& m, SystemTestCartridge& cart) {
        DUET_CHECK(m.memory().loadArm9Bios(spin9.data(), spin9.size()));
        DUET_CHECK(m.memory().loadArm7Bios(spin7.data(), spin7.size()));
        fillGameCardTestRom(cart.rom);
        m.gameCard().mount(&cart);
        DUET_CHECK(m.bus().write32(kArm9, kIf, 1u << 20));
        DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 20));
    };

    // --- Ownership change mid-transfer cancels the transfer without IRQ19 ---
    {
        Machine m;
        SystemTestCartridge cart;
        makeMachine(m, cart);
        DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiCnt, 0xC000u));
        programCardCommand(m, kArm9, kSystemCmdHeaderZero);
        DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                                   0x20000000u | 0x80000000u | (1u << 24u)));
        DUET_CHECK(m.gameCard().transferBusy());
        DUET_CHECK(m.bus().write16(kArm9, kExmemCnt, 0x6800u));
        DUET_CHECK(!m.gameCard().transferBusy());
        DUET_CHECK(!m.gameCard().dataReady(0u));
        DUET_CHECK(m.arm9Interrupts().pending() == 0u);
        std::uint32_t romCtrl = 0u;
        DUET_CHECK(m.bus().read32(kArm9, kCardRomCtrl, romCtrl));
        DUET_CHECK((romCtrl & 0x80000000u) == 0u);
    }

    // --- Machine reset cancels transfers, retains cartridge/key table and
    // resets the mounted cartridge and backup ---
    {
        Machine m;
        SystemTestCartridge cart;
        makeMachine(m, cart);
        const std::array<std::uint8_t, cart::GameCardController::kKeyTableSize>
            keyTable{};
        DUET_CHECK(m.bus().write16(kArm9, kCardAuxSpiCnt, 0xC000u));
        programCardCommand(m, kArm9, kSystemCmdHeaderZero);
        DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                                   0x20000000u | 0x80000000u | (1u << 24u)));
        DUET_CHECK(m.gameCard().transferBusy());
        const int cartResetsBefore = cart.resets;
        const int backupResetsBefore = cart.backup.resets;
        m.reset();
        DUET_CHECK(!m.gameCard().transferBusy());
        DUET_CHECK(m.gameCard().mounted());
        DUET_CHECK(m.gameCard().cartridge() == &cart);
        DUET_CHECK(cart.resets == cartResetsBefore + 1);
        DUET_CHECK(cart.backup.resets == backupResetsBefore + 1);
        DUET_CHECK(m.bus().write32(kArm9, kCardRomCtrl,
                                   0x20000000u | 0x80000000u | (1u << 24u)));
        // After reset, slot registers (including enabled) are clear.
        DUET_CHECK(!m.gameCard().transferBusy());
        DUET_CHECK(m.gameCard().readAuxSpiCnt(0u) == 0u);
        DUET_CHECK(m.gameCard().readAuxSpiCnt(1u) == 0u);
        // Key table API accepts only 0x1048 bytes and survives reset.
        const auto* raw = reinterpret_cast<const std::uint8_t*>(keyTable.data());
        DUET_CHECK(m.gameCard().loadKeyTable(raw, keyTable.size()));
        m.reset();
        DUET_CHECK(m.gameCard().hasKeyTable());
        m.gameCard().clearKeyTable();
        DUET_CHECK(!m.gameCard().hasKeyTable());
    }

    // --- Split-scheduler determinism: one-shot vs varied chunks with DMA ---
    {
        SystemTestCartridge cartA;
        SystemTestCartridge cartB;
        Machine a;
        Machine b;
        makeMachine(a, cartA);
        makeMachine(b, cartB);
        for (Machine* m : {&a, &b}) {
            DUET_CHECK(m->bus().write16(kArm9, kCardAuxSpiCnt, 0xC000u));
            programCardCommand(*m, kArm9, kSystemCmdHeaderZero);
            DUET_CHECK(m->bus().write32(kArm9, dmaReg(2u, 0u), kCardData));
            DUET_CHECK(m->bus().write32(kArm9, dmaReg(2u, 4u), 0x02003000u));
            DUET_CHECK(m->bus().write32(kArm9, dmaReg(2u, 8u),
                                        1u | kDmaSrcFixed | kDmaRepeat |
                                            kDmaUnit32 | kDmaArm9DsCart |
                                            kDmaEnable));
            DUET_CHECK(m->bus().write32(kArm9, kCardRomCtrl,
                                        0x20000000u | 0x80000000u | (1u << 24u)));
        }
        const std::uint64_t total = 3200u;
        a.runMasterCycles(total);
        const std::uint64_t chunks[] = {1u,   2u,   7u,   13u,  64u,  127u,
                                        256u, 333u, 512u, 777u, 1000u, 8u};
        std::uint64_t remaining = total;
        for (std::uint64_t chunk : chunks) {
            const std::uint64_t step = chunk < remaining ? chunk : remaining;
            b.runMasterCycles(step);
            remaining -= step;
            if (remaining == 0u) {
                break;
            }
        }
        if (remaining > 0u) {
            b.runMasterCycles(remaining);
        }
        DUET_CHECK(a.masterCycles() == total);
        DUET_CHECK(b.masterCycles() == total);
        DUET_CHECK(a.gameCard().transferBusy() == b.gameCard().transferBusy());
        DUET_CHECK(!a.gameCard().transferBusy());
        DUET_CHECK(a.arm9Interrupts().pending() == b.arm9Interrupts().pending());
        DUET_CHECK((a.arm9Interrupts().pending() & (1u << 19)) != 0u);
        DUET_CHECK(a.arm9().pc() == b.arm9().pc());
        DUET_CHECK(a.arm9().cpsr() == b.arm9().cpsr());
        DUET_CHECK(a.arm7().pc() == b.arm7().pc());
        DUET_CHECK(a.arm7().cpsr() == b.arm7().cpsr());
        for (unsigned i = 0u; i < 128u; ++i) {
            std::uint32_t wa = 0u;
            std::uint32_t wb = 0u;
            DUET_CHECK(a.bus().read32(kArm9, 0x02003000u + i * 4u, wa));
            DUET_CHECK(b.bus().read32(kArm9, 0x02003000u + i * 4u, wb));
            DUET_CHECK(wa == wb);
            DUET_CHECK(wa == SystemTestCartridge::cartWord(cartA.rom, i * 4u));
        }
        std::uint32_t overrunA = 0u;
        std::uint32_t overrunB = 0u;
        DUET_CHECK(a.bus().read32(kArm9, 0x02003000u + 128u * 4u, overrunA));
        DUET_CHECK(b.bus().read32(kArm9, 0x02003000u + 128u * 4u, overrunB));
        DUET_CHECK(overrunA == 0u);
        DUET_CHECK(overrunB == 0u);
    }
}

std::uint16_t readTouchChannel(Touchscreen& ts, std::uint8_t control) {
    ts.transfer(control);
    const std::uint8_t hi = ts.transfer(0u);
    const std::uint8_t lo = ts.transfer(0u);
    return static_cast<std::uint16_t>(((hi & 0x7Fu) << 5) | ((lo >> 3) & 0x1Fu));
}

void testTouchscreenController() {
    Touchscreen ts;
    DUET_CHECK(!ts.touchActive());
    DUET_CHECK(ts.touchX() == 0u && ts.touchY() == 0u);
    DUET_CHECK(ts.touchPressure() == 128u);
    DUET_CHECK(!ts.chipSelected());
    DUET_CHECK(!ts.conversionPending());
    DUET_CHECK(ts.controlByte() == 0u);
    DUET_CHECK(!ts.penDown());
    DUET_CHECK(ts.extKeyIn() == Touchscreen::kExtKeyInIdleValue);
    DUET_CHECK(Touchscreen::kExtKeyInIdleValue == 0x007Fu);
    DUET_CHECK(Touchscreen::kExtKeyInPenDownMask == 0x0040u);

    // A deselected part returns 0xFF and ignores commands.
    DUET_CHECK(ts.transfer(0xD1u) == 0xFFu);
    DUET_CHECK(!ts.conversionPending());
    ts.setChipSelect(true);
    DUET_CHECK(ts.chipSelected());
    DUET_CHECK(ts.transfer(0xFFu) == 0x00u);
    DUET_CHECK(ts.conversionPending());
    DUET_CHECK(ts.controlByte() == 0xFFu);
    // Deselecting aborts the reply sequence; a fresh command is required.
    ts.setChipSelect(false);
    DUET_CHECK(!ts.chipSelected());
    DUET_CHECK(!ts.conversionPending());
    ts.setChipSelect(true);
    DUET_CHECK(ts.transfer(0x00u) == 0x00u);

    // Host clamping and pressure minimum.
    ts.setTouch(true, 300u, 400u, 0u);
    DUET_CHECK(ts.touchActive());
    DUET_CHECK(ts.touchX() == 255u);
    DUET_CHECK(ts.touchY() == 191u);
    DUET_CHECK(ts.touchPressure() == 1u);
    ts.setTouch(true, 100u, 50u, 128u);
    DUET_CHECK(ts.touchX() == 100u && ts.touchY() == 50u);
    DUET_CHECK(ts.touchPressure() == 128u);
    ts.setTouch(true, 100u, 50u, 255u);
    DUET_CHECK(ts.touchPressure() == 255u);
    ts.setTouch(false, 0u, 0u, 200u);
    DUET_CHECK(!ts.touchActive());
    DUET_CHECK(ts.touchPressure() == 200u);  // stored even while inactive

    // /PENIRQ and EXTKEYIN follow the touch state and the power-down mode.
    ts.reset();
    ts.setTouch(true, 10u, 20u, 100u);
    DUET_CHECK(ts.penDown());
    DUET_CHECK(ts.extKeyIn() == 0x003Fu);
    DUET_CHECK((ts.extKeyIn() & Touchscreen::kExtKeyInPenDownMask) == 0u);
    ts.setChipSelect(true);
    ts.transfer(0xD3u);  // mode 3: pen interrupt disabled
    DUET_CHECK(!ts.penDown());
    DUET_CHECK(ts.extKeyIn() == 0x007Fu);
    ts.transfer(0xD1u);  // mode 1: disabled
    DUET_CHECK(!ts.penDown());
    DUET_CHECK(ts.extKeyIn() == 0x007Fu);
    ts.transfer(0xD2u);  // mode 2: enabled
    DUET_CHECK(ts.penDown());
    DUET_CHECK(ts.extKeyIn() == 0x003Fu);
    ts.transfer(0xD0u);  // mode 0: enabled
    DUET_CHECK(ts.penDown());
    DUET_CHECK(ts.extKeyIn() == 0x003Fu);
    ts.setTouch(false, 0u, 0u);
    DUET_CHECK(!ts.penDown());
    DUET_CHECK(ts.extKeyIn() == 0x007Fu);

    // Channel conversions while touching (X=100, Y=50, pressure=128).
    ts.reset();
    ts.setChipSelect(true);
    ts.setTouch(true, 100u, 50u, 128u);
    constexpr std::uint8_t kSE = 0x04u;  // single-ended
    const auto read = [&](std::uint8_t control) {
        return readTouchChannel(ts, control);
    };
    DUET_CHECK(read(0x80u | (5u << 4) | kSE) == (100u << 4));  // X
    DUET_CHECK(read(0x80u | (1u << 4) | kSE) == (50u << 4));   // Y
    DUET_CHECK(read(0x80u | (2u << 4) | kSE) == 0u);           // battery grounded
    DUET_CHECK(read(0x80u | (0u << 4) | kSE) == 0u);           // temp 0
    DUET_CHECK(read(0x80u | (7u << 4) | kSE) == 0u);           // temp 1
    DUET_CHECK(read(0x80u | (6u << 4) | kSE) == 0x800u);       // AUX single-ended
    DUET_CHECK(read(0x80u | (6u << 4)) == 0xFFFu);             // differential AUX

    // Pressure model: Z1 follows X (minimum 0x100), Z2 moves from Z1 towards
    // full scale as contact pressure drops.
    const std::uint32_t z1 = 100u * 16u;
    DUET_CHECK(read(0x80u | (3u << 4) | kSE) == z1);
    const std::uint16_t z2 = static_cast<std::uint16_t>(
        z1 + ((0xFFFu - z1) * (256u - 128u)) / 255u);
    DUET_CHECK(z2 == 0xB24u);
    DUET_CHECK(read(0x80u | (4u << 4) | kSE) == z2);
    // Strongest pressure keeps Z2 close to Z1; the lightest contact
    // (pressure 1, and 0 clamped to 1) reaches full scale.
    ts.setTouch(true, 100u, 50u, 255u);
    DUET_CHECK(read(0x80u | (4u << 4) | kSE) ==
               static_cast<std::uint16_t>(z1 + ((0xFFFu - z1) * 1u) / 255u));
    ts.setTouch(true, 100u, 50u, 1u);
    DUET_CHECK(read(0x80u | (4u << 4) | kSE) == 0xFFFu);
    ts.setTouch(true, 100u, 50u, 0u);
    DUET_CHECK(read(0x80u | (4u << 4) | kSE) == 0xFFFu);
    ts.setTouch(true, 0u, 0u, 128u);  // X=0 clamps the Z1 base to 0x100
    DUET_CHECK(read(0x80u | (3u << 4) | kSE) == 0x100u);

    // 8-bit conversions keep the reply framing with the low nibble masked.
    ts.setTouch(true, 100u, 50u, 128u);
    DUET_CHECK((z2 & 0x0Fu) != 0u);
    DUET_CHECK(read(0x80u | (4u << 4) | kSE | 0x08u) == (z2 & 0xFF0u));
    DUET_CHECK(read(0x80u | (1u << 4) | kSE | 0x08u) == ((50u << 4) & 0xFF0u));

    // A command sent while a reply is pending still clocks out the remaining
    // bits of the previous conversion first.
    ts.transfer(0x80u | (5u << 4) | kSE);  // X
    DUET_CHECK(ts.transfer(0x80u | (1u << 4) | kSE) ==
               static_cast<std::uint8_t>((1600u >> 5) & 0x7Fu));  // X high
    DUET_CHECK(ts.transfer(0u) ==
               static_cast<std::uint8_t>((800u >> 5) & 0x7Fu));   // Y high
    DUET_CHECK(ts.transfer(0u) ==
               static_cast<std::uint8_t>((800u << 3) & 0xFFu));   // Y low
    DUET_CHECK(ts.transfer(0u) == 0u);
    ts.transfer(0x80u | (5u << 4) | kSE);  // X
    DUET_CHECK(ts.transfer(0u) ==
               static_cast<std::uint8_t>((1600u >> 5) & 0x7Fu));  // X high
    DUET_CHECK(ts.transfer(0x80u | (1u << 4) | kSE) ==
               static_cast<std::uint8_t>((1600u << 3) & 0xFFu));  // X low
    DUET_CHECK(ts.transfer(0u) ==
               static_cast<std::uint8_t>((800u >> 5) & 0x7Fu));   // Y high

    // Released readings.
    ts.setTouch(false, 0u, 0u);
    DUET_CHECK(read(0x80u | (5u << 4) | kSE) == 0x000u);
    DUET_CHECK(read(0x80u | (1u << 4) | kSE) == 0xFFFu);
    DUET_CHECK(read(0x80u | (3u << 4) | kSE) == 0xFFFu);
    DUET_CHECK(read(0x80u | (4u << 4) | kSE) == 0xFFFu);
    DUET_CHECK(read(0x80u | (2u << 4) | kSE) == 0u);
    DUET_CHECK(read(0x80u | (5u << 4) | kSE | 0x08u) == 0x000u);
    DUET_CHECK(read(0x80u | (1u << 4) | kSE | 0x08u) == 0xFF0u);

    // X/Y/DEBUG are active-low EXTKEYIN bits; hinge closed sets bit 7.
    DUET_CHECK(ts.extKeyIn() == 0x007Fu);
    ts.setXButton(true);
    DUET_CHECK(ts.xButtonPressed());
    DUET_CHECK(ts.extKeyIn() == 0x007Eu);
    ts.setYButton(true);
    DUET_CHECK(ts.yButtonPressed());
    DUET_CHECK(ts.extKeyIn() == 0x007Cu);
    ts.setDebugButton(true);
    DUET_CHECK(ts.debugButtonPressed());
    DUET_CHECK(ts.extKeyIn() == 0x0074u);
    ts.setHingeClosed(true);
    DUET_CHECK(ts.hingeClosed());
    DUET_CHECK(ts.extKeyIn() == 0x00F4u);
    ts.setExtraButtons(false, true, false, false);
    DUET_CHECK(!ts.xButtonPressed() && ts.yButtonPressed());
    DUET_CHECK(!ts.debugButtonPressed() && !ts.hingeClosed());
    DUET_CHECK(ts.extKeyIn() == 0x007Du);
    ts.setExtraButtons(true, true, true, true);
    DUET_CHECK(ts.extKeyIn() == 0x00F4u);

    // Reset clears touch, extra host inputs, selection and protocol state.
    ts.setTouch(true, 100u, 50u, 77u);
    ts.reset();
    DUET_CHECK(!ts.touchActive());
    DUET_CHECK(ts.touchX() == 0u && ts.touchY() == 0u);
    DUET_CHECK(ts.touchPressure() == 128u);
    DUET_CHECK(!ts.chipSelected());
    DUET_CHECK(!ts.conversionPending());
    DUET_CHECK(ts.controlByte() == 0u);
    DUET_CHECK(!ts.penDown());
    DUET_CHECK(!ts.xButtonPressed());
    DUET_CHECK(!ts.yButtonPressed());
    DUET_CHECK(!ts.debugButtonPressed());
    DUET_CHECK(!ts.hingeClosed());
    DUET_CHECK(ts.extKeyIn() == 0x007Fu);
}

void testPowermanDevice() {
    Powerman pm;
    DUET_CHECK(pm.consoleModel() == Powerman::ConsoleModel::OldDs);
    DUET_CHECK(!pm.chipSelected());
    DUET_CHECK(pm.transfer(0x80u) == 0xFFu);  // deselected
    DUET_CHECK(pm.readRegister(0u) == 0u);
    DUET_CHECK(pm.readRegister(1u) == 0u);
    DUET_CHECK(pm.readRegister(2u) == 0u);
    DUET_CHECK(pm.readRegister(3u) == 0u);
    DUET_CHECK(!pm.soundAmplifierEnabled());
    DUET_CHECK(!pm.soundMuted());
    DUET_CHECK(!pm.lowerBacklightEnabled());
    DUET_CHECK(!pm.upperBacklightEnabled());
    DUET_CHECK(!pm.powerLedBlinking());
    DUET_CHECK(!pm.powerLedFastBlink());
    DUET_CHECK(!pm.shutdownRequested());
    DUET_CHECK(!pm.microphoneAmplifierEnabled());
    DUET_CHECK(pm.microphoneGain() == 0u);
    DUET_CHECK(Powerman::microphoneGainMultiplier(0u) == 20u);
    DUET_CHECK(Powerman::microphoneGainMultiplier(1u) == 40u);
    DUET_CHECK(Powerman::microphoneGainMultiplier(2u) == 80u);
    DUET_CHECK(Powerman::microphoneGainMultiplier(3u) == 160u);

    // Old-DS register 0 write: bit 7 is dropped, mute (bit 1) is kept.
    pm.setChipSelect(true);
    DUET_CHECK(pm.transfer(0x00u) == 0xFFu);  // index: write register 0
    DUET_CHECK(pm.transfer(0xFFu) == 0xFFu);
    pm.setChipSelect(false);
    DUET_CHECK(pm.readRegister(0u) == 0x7Fu);
    DUET_CHECK(pm.soundAmplifierEnabled());
    DUET_CHECK(pm.soundMuted());
    DUET_CHECK(pm.lowerBacklightEnabled());
    DUET_CHECK(pm.upperBacklightEnabled());
    DUET_CHECK(pm.powerLedBlinking());
    DUET_CHECK(pm.powerLedFastBlink());
    DUET_CHECK(pm.shutdownRequested());

    // Sequential write of registers 2 and 3; the index auto-increments.
    pm.setChipSelect(true);
    (void)pm.transfer(0x02u);
    (void)pm.transfer(0x01u);  // mic amplifier enable
    (void)pm.transfer(0xFFu);  // gain masked to bits 0-1
    pm.setChipSelect(false);
    DUET_CHECK(pm.readRegister(2u) == 0x01u);
    DUET_CHECK(pm.readRegister(3u) == 0x03u);
    DUET_CHECK(pm.microphoneAmplifierEnabled());
    DUET_CHECK(pm.microphoneGain() == 3u);

    // Sequential read across registers 0..3 with a host-supplied battery state.
    pm.setBatteryLow(true);
    pm.setExternalPower(true);
    pm.setChipSelect(true);
    DUET_CHECK(pm.transfer(0x80u) == 0xFFu);  // index: read register 0
    DUET_CHECK(pm.transfer(0xFFu) == 0x7Fu);
    DUET_CHECK(pm.transfer(0xFFu) == 0x01u);  // battery low
    DUET_CHECK(pm.transfer(0xFFu) == 0x01u);
    DUET_CHECK(pm.transfer(0xFFu) == 0x03u);
    // Old-DS registers 4..7F mirror registers 0..3.
    DUET_CHECK(pm.transfer(0xFFu) == 0x7Fu);
    DUET_CHECK(pm.transfer(0xFFu) == 0x01u);
    pm.setChipSelect(false);
    DUET_CHECK(pm.batteryLow());
    DUET_CHECK(pm.externalPower());

    // Battery-status register is read-only; writing register 1 is ignored.
    pm.setChipSelect(true);
    (void)pm.transfer(0x01u);
    (void)pm.transfer(0x00u);
    pm.setChipSelect(false);
    DUET_CHECK(pm.readRegister(1u) == 0x01u);

    // Deselecting resets the protocol; the next byte is a new index.
    pm.setBatteryLow(false);
    pm.setChipSelect(true);
    DUET_CHECK(pm.transfer(0x83u) == 0xFFu);  // read register 3
    DUET_CHECK(pm.transfer(0xFFu) == 0x03u);
    DUET_CHECK(pm.transfer(0xFFu) == 0x7Fu);  // reg 4 mirrors old-DS reg 0
    pm.setChipSelect(false);

    // Reset clears the register file and protocol but keeps host inputs.
    pm.reset();
    DUET_CHECK(!pm.chipSelected());
    DUET_CHECK(pm.readRegister(0u) == 0u);
    DUET_CHECK(pm.readRegister(2u) == 0u);
    DUET_CHECK(pm.readRegister(3u) == 0u);
    DUET_CHECK(!pm.batteryLow());
    DUET_CHECK(pm.externalPower());

    // DS-Lite mapping and register 4 (brightness/power source).
    Powerman lite(Powerman::ConsoleModel::DsLite);
    DUET_CHECK(lite.consoleModel() == Powerman::ConsoleModel::DsLite);
    lite.writeRegister(0u, 0xFFu);
    DUET_CHECK(lite.readRegister(0u) == 0x7Du);  // bit 1 mute forced zero
    DUET_CHECK(!lite.soundMuted());
    DUET_CHECK(lite.shutdownRequested());
    lite.writeRegister(4u, 0xFFu);  // only bits 0-2 writable
    lite.setExternalPower(false);
    DUET_CHECK(lite.readRegister(4u) == 0x47u);
    DUET_CHECK(lite.brightness() == 3u);
    DUET_CHECK(lite.forceMaxBrightness());
    lite.writeRegister(4u, 0x02u);
    DUET_CHECK(lite.readRegister(4u) == 0x42u);
    DUET_CHECK(lite.brightness() == 2u);
    lite.writeRegister(4u, 0x05u);  // force max + brightness low
    DUET_CHECK(lite.brightness() == 1u);  // no external power yet
    lite.setExternalPower(true);
    DUET_CHECK(lite.brightness() == 3u);
    DUET_CHECK(lite.readRegister(4u) == 0x4Fu);
    // Registers 5..7 mirror register 4; registers 8..7F mirror 0..7.
    DUET_CHECK(lite.readRegister(5u) == 0x4Fu);
    DUET_CHECK(lite.readRegister(7u) == 0x4Fu);
    DUET_CHECK(lite.readRegister(8u) == lite.readRegister(0u));
    DUET_CHECK(lite.readRegister(9u) == lite.readRegister(1u));
    DUET_CHECK(lite.readRegister(0x0Au) == lite.readRegister(2u));
    DUET_CHECK(lite.readRegister(0x0Bu) == lite.readRegister(3u));
    DUET_CHECK(lite.readRegister(0x0Cu) == lite.readRegister(4u));
    DUET_CHECK(lite.readRegister(0x0Fu) == lite.readRegister(4u));
}

void testPowermanSpiThroughMachine() {
    constexpr std::uint32_t kSpiCnt = SpiController::kSpiCntAddress;
    constexpr std::uint32_t kSpiData = SpiController::kSpiDataAddress;
    Machine m;
    DUET_CHECK(m.spi().powerman() == &m.powerman());
    DUET_CHECK(m.spi().powerman()->consoleModel() ==
               Powerman::ConsoleModel::OldDs);
    DUET_CHECK(!m.powerman().chipSelected());
    DUET_CHECK(!m.spi().powermanSelected());

    std::uint8_t value8 = 0u;
    constexpr std::uint16_t kPowermanSpiCnt =
        SpiController::kSpiCntEnable | (0u << 8) | 0x0800u;
    const auto exchange = [&](std::uint8_t out) {
        DUET_CHECK(m.bus().write8(kArm7, kSpiData, out));
        DUET_CHECK(m.spi().busy());
        std::uint64_t guard = 0u;
        while (m.spi().busy() && guard < 100u) {
            m.stepMasterCycle();
            ++guard;
        }
        DUET_CHECK(!m.spi().busy());
        DUET_CHECK(guard <= 66u);
        DUET_CHECK(m.spi().powermanSelected());
        DUET_CHECK(m.powerman().chipSelected());
        DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
        return value8;
    };
    const auto endTransaction = [&]() {
        DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, 0u));
        DUET_CHECK(!m.spi().powermanSelected());
        DUET_CHECK(!m.powerman().chipSelected());
    };

    // Write control register 0: sound amp, both backlights, LED blink.
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kPowermanSpiCnt));
    DUET_CHECK(!m.spi().powermanSelected());
    DUET_CHECK(exchange(0x00u) == 0xFFu);
    DUET_CHECK(exchange(0x1Du) == 0xFFu);  // 0x01|0x04|0x08|0x10
    endTransaction();
    DUET_CHECK(m.powerman().readRegister(0u) == 0x1Du);
    DUET_CHECK(m.powerman().soundAmplifierEnabled());
    DUET_CHECK(!m.powerman().soundMuted());
    DUET_CHECK(m.powerman().lowerBacklightEnabled());
    DUET_CHECK(m.powerman().upperBacklightEnabled());
    DUET_CHECK(m.powerman().powerLedBlinking());
    DUET_CHECK(!m.powerman().shutdownRequested());

    // Write microphone amplifier and gain (registers 2 and 3) sequentially.
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kPowermanSpiCnt));
    (void)exchange(0x02u);
    (void)exchange(0x01u);
    (void)exchange(0x02u);  // gain 80x
    endTransaction();
    DUET_CHECK(m.powerman().microphoneAmplifierEnabled());
    DUET_CHECK(m.powerman().microphoneGain() == 2u);
    DUET_CHECK(Powerman::microphoneGainMultiplier(
                   m.powerman().microphoneGain()) == 80u);

    // Read status register 1 with battery low, then control register 0.
    m.powerman().setBatteryLow(true);
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kPowermanSpiCnt));
    DUET_CHECK(exchange(0x81u) == 0xFFu);
    DUET_CHECK(exchange(0xFFu) == 0x01u);
    DUET_CHECK(exchange(0xFFu) == 0x01u);
    endTransaction();
    DUET_CHECK(m.powerman().batteryLow());

    // Selecting the firmware device deselects the powerman device.
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kPowermanSpiCnt));
    DUET_CHECK(exchange(0x80u) == 0xFFu);
    DUET_CHECK(m.spi().powermanSelected());
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt,
                               SpiController::kSpiCntEnable | (1u << 8)));
    DUET_CHECK(!m.spi().powermanSelected());
    DUET_CHECK(!m.powerman().chipSelected());

    // Reset clears registered state and selection but keeps host battery input.
    m.reset();
    DUET_CHECK(m.spi().powerman() == &m.powerman());
    DUET_CHECK(!m.spi().powermanSelected());
    DUET_CHECK(!m.powerman().chipSelected());
    DUET_CHECK(m.powerman().readRegister(0u) == 0u);
    DUET_CHECK(m.powerman().microphoneGain() == 0u);
    DUET_CHECK(m.powerman().batteryLow());
    m.powerman().setBatteryLow(false);
}

// Regression for Pokemon HeartGold's ARM7 SPI flash driver, which writes
// SPIDATA at 0x040001C2 with a 16-bit STRH. The low byte starts the exchange
// and the unused upper byte is ignored; rejecting the halfword store raised a
// data abort during early boot.
void testSpiDataHalfwordAccessThroughSystemBus() {
    constexpr std::uint32_t kSpiCnt = SpiController::kSpiCntAddress;
    constexpr std::uint32_t kSpiData = SpiController::kSpiDataAddress;
    Machine m;
    std::uint16_t value16 = 0u;
    std::uint8_t value8 = 0u;
    DUET_CHECK(m.bus().read16(kArm7, kSpiData, value16));
    DUET_CHECK(value16 == 0u);
    DUET_CHECK(!m.bus().read16(kArm9, kSpiData, value16));
    DUET_CHECK(!m.bus().write16(kArm9, kSpiData, 0x0001u));
    DUET_CHECK(!m.bus().write32(kArm7, kSpiData, 0x00000001u));

    // Enable device 2 (touchscreen) with CS hold and select x=40.
    m.touchscreen().setTouch(true, 40u, 30u, 100u);
    constexpr std::uint16_t kTouchSpiCnt =
        SpiController::kSpiCntEnable | (2u << 8) | 0x0800u;
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kTouchSpiCnt));

    // Read-X command (0xD4). High byte 0xAB must be ignored.
    DUET_CHECK(m.bus().write16(kArm7, kSpiData, 0xABD4u));
    DUET_CHECK(m.spi().busy());
    std::uint64_t guard = 0u;
    while (m.spi().busy() && guard < 100u) {
        m.stepMasterCycle();
        ++guard;
    }
    DUET_CHECK(!m.spi().busy());
    DUET_CHECK(m.spi().touchscreenSelected());
    DUET_CHECK(m.bus().read16(kArm7, kSpiData, value16));
    DUET_CHECK(value16 == 0u);
    DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
    DUET_CHECK(value8 == 0u);

    // Dummy byte 0x00 with a non-zero upper byte clocks the reply. x=40
    // maps to 640; the first reply byte is (640 >> 5) & 0x7F = 0x14.
    DUET_CHECK(m.bus().write16(kArm7, kSpiData, 0xCD00u));
    DUET_CHECK(m.spi().busy());
    guard = 0u;
    while (m.spi().busy() && guard < 100u) {
        m.stepMasterCycle();
        ++guard;
    }
    DUET_CHECK(!m.spi().busy());
    DUET_CHECK(m.bus().read16(kArm7, kSpiData, value16));
    DUET_CHECK(value16 == 0x0014u);
    DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
    DUET_CHECK(value8 == 0x14u);
}

// Regression for Pokemon HeartGold's ARM7 code issuing a 16-bit STRH to
// AUXSPIDATA at 0x040001A2. The low byte is the transfer byte, the unused
// upper byte (0x040001A3) is ignored, and a halfword access must not raise a
// data abort. Each CPU still has its own slot register copy and register
// ownership rules apply.
void testAuxSpiDataHalfwordAccessThroughSystemBus() {
    constexpr std::uint32_t kAuxSpiCnt = cart::GameCardController::kAuxSpiCntAddress;
    constexpr std::uint32_t kAuxSpiData = cart::GameCardController::kAuxSpiDataAddress;
    Machine m;
    std::uint16_t value16 = 0u;
    std::uint32_t value32 = 0u;
    std::uint8_t value8 = 0u;

    // 32-bit access remains rejected; halfword reads are zero-extended.
    DUET_CHECK(!m.bus().read32(kArm9, kAuxSpiData, value32));
    DUET_CHECK(!m.bus().write32(kArm9, kAuxSpiData, 0x00000001u));
    DUET_CHECK(m.bus().read16(kArm9, kAuxSpiData, value16));
    DUET_CHECK(value16 == 0u);

    // Enable SPI mode on ARM9 with the card owned by ARM9 (reset default).
    DUET_CHECK(m.bus().write16(kArm9, kAuxSpiCnt, 0xA000u));
    DUET_CHECK(m.bus().read16(kArm9, kAuxSpiCnt, value16) && value16 == 0xA000u);

    // Halfword write: low byte 0xD4 is stored/transferred, high byte 0xAB
    // ignored. The halfword read returns the stored byte zero-extended.
    DUET_CHECK(m.bus().write16(kArm9, kAuxSpiData, 0xABD4u));
    DUET_CHECK(m.bus().read16(kArm9, kAuxSpiData, value16) && value16 == 0x00D4u);
    DUET_CHECK(m.bus().read8(kArm9, kAuxSpiData, value8) && value8 == 0xD4u);
    std::uint64_t guard = 0u;
    while (m.gameCard().spiBusy(0u) && guard < 1000u) {
        m.stepMasterCycle();
        ++guard;
    }
    DUET_CHECK(!m.gameCard().spiBusy(0u));

    // The completed transfer with no cartridge returned 0xFF into ARM9's
    // register. ARM7's register copy is private and ARM7 does not own the
    // card here, so its halfword write is accepted (no abort) but does not
    // transfer and does not disturb ARM9's value.
    DUET_CHECK(m.bus().read16(kArm9, kAuxSpiData, value16) && value16 == 0x00FFu);
    DUET_CHECK(m.bus().read16(kArm7, kAuxSpiData, value16) && value16 == 0u);
    DUET_CHECK(m.bus().write16(kArm7, kAuxSpiData, 0xFF55u));
    DUET_CHECK(m.bus().read16(kArm7, kAuxSpiData, value16) && value16 == 0u);
    DUET_CHECK(m.bus().read16(kArm9, kAuxSpiData, value16) && value16 == 0x00FFu);
}

void testTouchscreenSpiAndExtKeyInThroughMachine() {
    constexpr std::uint32_t kExtKeyIn = Touchscreen::kExtKeyInAddress;
    constexpr std::uint32_t kSpiCnt = SpiController::kSpiCntAddress;
    constexpr std::uint32_t kSpiData = SpiController::kSpiDataAddress;
    Machine m;
    DUET_CHECK(m.spi().touchscreen() == &m.touchscreen());
    DUET_CHECK(!m.touchscreen().chipSelected());

    std::uint16_t value16 = 0u;
    std::uint8_t value8 = 0u;
    // EXTKEYIN is an ARM7-only halfword register; idle reads 0x7F.
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x007Fu);
    DUET_CHECK(!m.bus().read16(kArm9, kExtKeyIn, value16));
    DUET_CHECK(!m.bus().read8(kArm7, kExtKeyIn, value8));
    DUET_CHECK(!m.bus().write8(kArm7, kExtKeyIn, 0x00u));
    DUET_CHECK(m.bus().write16(kArm7, kExtKeyIn, 0x0000u));
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x007Fu);

    // Pen down drives bit 6 low immediately.
    m.touchscreen().setTouch(true, 40u, 30u, 100u);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x003Fu);
    DUET_CHECK((value16 & Touchscreen::kExtKeyInPenDownMask) == 0u);

    // X/Y/DEBUG host inputs clear bits 0/1/3; hinge closed sets bit 7.
    m.touchscreen().setExtraButtons(true, false, false, false);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x003Eu);
    m.touchscreen().setExtraButtons(false, true, false, false);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x003Du);
    m.touchscreen().setExtraButtons(false, false, true, false);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x0037u);
    m.touchscreen().setExtraButtons(false, false, false, true);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x00BFu);
    m.touchscreen().setExtraButtons(false, false, false, false);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x003Fu);

    // Select device 2 with CS hold and clock a complete command/reply on the
    // shared SPI timeline.
    constexpr std::uint16_t kTouchSpiCnt =
        SpiController::kSpiCntEnable | (2u << 8) | 0x0800u;
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kTouchSpiCnt));
    DUET_CHECK(m.bus().read16(kArm7, kSpiCnt, value16));
    DUET_CHECK(value16 == kTouchSpiCnt);
    DUET_CHECK(!m.spi().touchscreenSelected());

    const auto spiExchange = [&](std::uint8_t out) {
        DUET_CHECK(m.bus().write8(kArm7, kSpiData, out));
        DUET_CHECK(m.spi().busy());
        std::uint64_t guard = 0u;
        while (m.spi().busy() && guard < 100u) {
            m.stepMasterCycle();
            ++guard;
        }
        DUET_CHECK(!m.spi().busy());
        DUET_CHECK(guard <= 66u);
        DUET_CHECK(m.spi().touchscreenSelected());
        DUET_CHECK(m.touchscreen().chipSelected());
        DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
        return value8;
    };

    constexpr std::uint8_t kReadX = 0x80u | (5u << 4) | 0x04u;
    constexpr std::uint8_t kReadY = 0x80u | (1u << 4) | 0x04u;
    constexpr std::uint8_t kReadZ2 = 0x80u | (4u << 4) | 0x04u;
    DUET_CHECK(spiExchange(kReadX) == 0u);
    DUET_CHECK(spiExchange(0u) == static_cast<std::uint8_t>((640u >> 5) & 0x7Fu));
    DUET_CHECK(spiExchange(0u) == static_cast<std::uint8_t>((640u << 3) & 0xFFu));

    DUET_CHECK(spiExchange(kReadY) == 0u);
    DUET_CHECK(spiExchange(0u) == static_cast<std::uint8_t>((480u >> 5) & 0x7Fu));
    DUET_CHECK(spiExchange(0u) == static_cast<std::uint8_t>((480u << 3) & 0xFFu));

    // Z2 reflects the host pressure (x=40 -> base 640, pressure 100).
    const std::uint16_t z2 = static_cast<std::uint16_t>(
        640u + ((0xFFFu - 640u) * (256u - 100u)) / 255u);
    DUET_CHECK(z2 == 0xAC1u);
    DUET_CHECK(spiExchange(kReadZ2) == 0u);
    DUET_CHECK(spiExchange(0u) == static_cast<std::uint8_t>((z2 >> 5) & 0x7Fu));
    DUET_CHECK(spiExchange(0u) == static_cast<std::uint8_t>((z2 << 3) & 0xFFu));

    // Lowest contact pressure makes Z2 full-scale (0xFFF -> hi 0x7F, lo 0xF8).
    m.touchscreen().setTouch(true, 40u, 30u, 1u);
    DUET_CHECK(spiExchange(kReadZ2) == 0u);
    DUET_CHECK(spiExchange(0u) == 0x7Fu);
    DUET_CHECK(spiExchange(0u) == 0xF8u);

    // Releasing the pen updates EXTKEYIN and the released readings.
    m.touchscreen().setTouch(false, 0u, 0u);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x007Fu);
    DUET_CHECK(spiExchange(kReadX) == 0u);
    DUET_CHECK(spiExchange(0u) == 0u);
    DUET_CHECK(spiExchange(0u) == 0u);
    DUET_CHECK(spiExchange(kReadY) == 0u);
    DUET_CHECK(spiExchange(0u) == 0x7Fu);
    DUET_CHECK(spiExchange(0u) == 0xF8u);

    // Disabling the SPI host releases the touchscreen chip select.
    DUET_CHECK(m.spi().touchscreenSelected());
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, 0u));
    DUET_CHECK(!m.spi().touchscreenSelected());
    DUET_CHECK(!m.touchscreen().chipSelected());
    DUET_CHECK(!m.touchscreen().conversionPending());
    DUET_CHECK(!m.spi().busy());
    // SPIDATA reads are zero while disabled and writes are ignored.
    DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
    DUET_CHECK(value8 == 0x00u);
    m.bus().write8(kArm7, kSpiData, 0x80u);
    DUET_CHECK(!m.spi().busy());
    DUET_CHECK(!m.spi().touchscreenSelected());

    // Without CS hold, the chip is deselected when the transfer completes, so
    // each byte needs a fresh selection and no reply crosses transfers.
    constexpr std::uint16_t kTouchSpiNoHold =
        SpiController::kSpiCntEnable | (2u << 8);
    m.touchscreen().setTouch(true, 40u, 30u, 100u);
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kTouchSpiNoHold));
    DUET_CHECK(m.bus().write8(kArm7, kSpiData, kReadX));
    std::uint64_t guard = 0u;
    while (m.spi().busy() && guard < 100u) {
        m.stepMasterCycle();
        ++guard;
    }
    DUET_CHECK(!m.spi().busy());
    DUET_CHECK(!m.spi().touchscreenSelected());
    DUET_CHECK(!m.touchscreen().chipSelected());
    DUET_CHECK(!m.touchscreen().conversionPending());
    DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
    DUET_CHECK(value8 == 0x00u);
    // The next byte starts a new command and still returns 0 for it.
    DUET_CHECK(m.bus().write8(kArm7, kSpiData, 0x00u));
    guard = 0u;
    while (m.spi().busy() && guard < 100u) {
        m.stepMasterCycle();
        ++guard;
    }
    DUET_CHECK(m.bus().read8(kArm7, kSpiData, value8));
    DUET_CHECK(value8 == 0x00u);

    // Selecting another device deselects the touchscreen.
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt, kTouchSpiCnt));
    (void)spiExchange(kReadX);
    DUET_CHECK(m.spi().touchscreenSelected());
    DUET_CHECK(m.bus().write16(kArm7, kSpiCnt,
                               SpiController::kSpiCntEnable | (1u << 8)));
    DUET_CHECK(!m.spi().touchscreenSelected());
    DUET_CHECK(!m.touchscreen().chipSelected());

    // Machine reset clears touch and extra inputs, selection and EXTKEYIN.
    m.touchscreen().setTouch(true, 12u, 34u, 200u);
    m.touchscreen().setExtraButtons(true, true, true, true);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x00B4u);
    m.reset();
    DUET_CHECK(m.spi().touchscreen() == &m.touchscreen());
    DUET_CHECK(!m.touchscreen().touchActive());
    DUET_CHECK(!m.touchscreen().xButtonPressed());
    DUET_CHECK(!m.touchscreen().yButtonPressed());
    DUET_CHECK(!m.touchscreen().debugButtonPressed());
    DUET_CHECK(!m.touchscreen().hingeClosed());
    DUET_CHECK(!m.touchscreen().chipSelected());
    DUET_CHECK(!m.spi().touchscreenSelected());
    DUET_CHECK(m.touchscreen().touchPressure() == 128u);
    DUET_CHECK(m.bus().read16(kArm7, kExtKeyIn, value16));
    DUET_CHECK(value16 == 0x007Fu);
}

void testArm9MathThroughSystemBus() {
    Machine m;
    SystemBus& bus = m.bus();
    constexpr std::uint32_t kBase = Arm9Math::kBaseAddress;
    constexpr std::uint32_t kDivCnt = kBase + 0x00u;
    constexpr std::uint32_t kDivNumer = kBase + 0x10u;
    constexpr std::uint32_t kDivDenom = kBase + 0x18u;
    constexpr std::uint32_t kDivResult = kBase + 0x20u;
    constexpr std::uint32_t kDivRem = kBase + 0x28u;
    constexpr std::uint32_t kSqrtCnt = kBase + 0x30u;
    constexpr std::uint32_t kSqrtResult = kBase + 0x34u;
    constexpr std::uint32_t kSqrtParam = kBase + 0x38u;

    std::uint32_t word = 0u;
    std::uint32_t high = 0u;
    std::uint16_t half = 0u;

    // Reset state: everything zero, neither unit busy.
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivNumer, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivDenom, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0u);
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kSqrtResult, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kSqrtParam, word) && word == 0u);

    // ARM9-only: ARM7 accesses are rejected without changing state.
    DUET_CHECK(!bus.read32(kArm7, kDivNumer, word));
    DUET_CHECK(!bus.read16(kArm7, kDivCnt, half));
    DUET_CHECK(!bus.write32(kArm7, kDivNumer, 0x12345678u));
    DUET_CHECK(!bus.write16(kArm7, kDivCnt, 1u));
    DUET_CHECK(bus.read32(kArm9, kDivNumer, word) && word == 0u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 0u);

    // Result registers are read-only.
    DUET_CHECK(!bus.write32(kArm9, kDivResult, 0xDEADBEEFu));
    DUET_CHECK(!bus.write32(kArm9, kDivResult + 4u, 0xDEADBEEFu));
    DUET_CHECK(!bus.write32(kArm9, kDivRem, 0xDEADBEEFu));
    DUET_CHECK(!bus.write32(kArm9, kSqrtResult, 0xDEADBEEFu));
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0u);

    // 32/32 signed division: -7 / 2 = -3 remainder -1, sign-extended to 64.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 0u));
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half));
    DUET_CHECK(half == Arm9Math::kDivBusy);
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0xFFFFFFF9u));  // -7
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 2u));
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == Arm9Math::kDivBusy);
    m.runMasterCycles(17u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == Arm9Math::kDivBusy);
    // Results stay at the previous value while busy.
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0u);
    m.runMasterCycles(1u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0xFFFFFFFDu);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0xFFFFFFFFu);

    // Narrower reads of the 64-bit operand/result words work too (the
    // HeartGold fault used a word LDMIA beginning at DIV_NUMER; libnds-style
    // code also uses halfword and byte loads).
    DUET_CHECK(bus.read16(kArm9, kDivNumer, half) && half == 0xFFF9u);
    DUET_CHECK(bus.read16(kArm9, kDivNumer + 2u, half) && half == 0xFFFFu);
    DUET_CHECK(bus.read16(kArm9, kDivNumer + 4u, half) && half == 0u);
    DUET_CHECK(bus.read16(kArm9, kDivNumer + 6u, half) && half == 0u);
    std::uint8_t byte = 0u;
    DUET_CHECK(bus.read8(kArm9, kDivResult, byte) && byte == 0xFDu);
    DUET_CHECK(bus.read8(kArm9, kDivResult + 7u, byte) && byte == 0xFFu);
    // Byte-lane write: low byte of numerator becomes 0x05, high bytes keep
    // 0xFFFFFF so the value is still -7.
    DUET_CHECK(bus.write8(kArm9, kDivNumer, 0x05u));
    m.runMasterCycles(18u);
    DUET_CHECK(bus.read32(kArm9, kDivNumer, word) && word == 0xFFFFFF05u);

    // INT32_MIN / -1 clamps to INT32_MIN with the 32-bit overflow upper-word
    // complement (GBATEK/melonDS): 0x0000000080000000, remainder 0.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0x80000000u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 0xFFFFFFFFu));
    m.runMasterCycles(18u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0x80000000u);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0u);

    // Divide by zero, positive numerator: quotient -1, remainder = numerator,
    // DIVCNT bit 14 set.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 5u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 0u));
    m.runMasterCycles(18u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) &&
               half == Arm9Math::kDivByZero);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 5u);
    DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0u);

    // Divide by zero, negative numerator: quotient has upper word inverted.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0xFFFFFFFBu));  // -5
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 0u));
    m.runMasterCycles(18u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) &&
               half == Arm9Math::kDivByZero);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 1u);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0xFFFFFFFBu);
    DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0xFFFFFFFFu);

    // 64/32 mode (1, and its reserved alias 3): (1 << 32) / 2 = 1 << 31.
    for (std::uint16_t mode : {std::uint16_t{1u}, std::uint16_t{3u}}) {
        DUET_CHECK(bus.write16(kArm9, kDivCnt, mode));
        DUET_CHECK(bus.write32(kArm9, kDivNumer, 0u));
        DUET_CHECK(bus.write32(kArm9, kDivNumer + 4u, 1u));
        DUET_CHECK(bus.write32(kArm9, kDivDenom, 2u));
        DUET_CHECK(bus.read16(kArm9, kDivCnt, half) &&
                   (half & 0x3FFFu) == mode &&
                   (half & Arm9Math::kDivBusy) != 0u);
        m.runMasterCycles(33u);
        DUET_CHECK(bus.read16(kArm9, kDivCnt, half) &&
                   (half & 0x3FFFu) == mode &&
                   (half & Arm9Math::kDivBusy) != 0u);
        m.runMasterCycles(1u);
        DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == mode);
        DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0x80000000u);
        DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0u);
        DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0u);
        DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0u);
    }

    // 64/64 mode: -9 / 4 = -2 remainder -1.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 2u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0xFFFFFFF7u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer + 4u, 0xFFFFFFFFu));
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 4u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom + 4u, 0u));
    m.runMasterCycles(34u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 2u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0xFFFFFFFEu);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0xFFFFFFFFu);

    // 64/64 INT64_MIN / -1 clamps to INT64_MIN, remainder 0.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 2u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer + 4u, 0x80000000u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 0xFFFFFFFFu));
    DUET_CHECK(bus.write32(kArm9, kDivDenom + 4u, 0xFFFFFFFFu));
    m.runMasterCycles(34u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0x80000000u);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem + 4u, high) && high == 0u);

    // 64/64 uses the full 64-bit denominator: (1 << 32) / (1 << 32) = 1.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 2u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer + 4u, 1u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom + 4u, 1u));
    m.runMasterCycles(34u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 1u);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0u);

    // In 64/32 mode only the low denominator word is used, but the DIV0 flag
    // tests the full 64-bit denominator (so a zero low word with non-zero high
    // produces the divide-by-zero result without setting bit 14).
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 1u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 5u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer + 4u, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom, 0u));
    DUET_CHECK(bus.write32(kArm9, kDivDenom + 4u, 1u));
    m.runMasterCycles(34u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 1u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivResult + 4u, high) && high == 0xFFFFFFFFu);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 5u);

    // A 32-bit write to DIVCNT sets the mode from the low bits; the busy bit
    // reads back in the upper 16 bits of a word load.
    DUET_CHECK(bus.write32(kArm9, kDivCnt, 0x00000002u));
    DUET_CHECK(bus.read32(kArm9, kDivCnt, word));
    DUET_CHECK(word == 0x00008002u);
    m.runMasterCycles(34u);
    DUET_CHECK(bus.read32(kArm9, kDivCnt, word) && word == 2u);

    // Square root, 32-bit mode: sqrt(144) = 12, busy for 13 clocks.
    DUET_CHECK(bus.write16(kArm9, kSqrtCnt, 0u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam, 144u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam + 4u, 0u));
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) &&
               half == Arm9Math::kSqrtBusy);
    m.runMasterCycles(12u);
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) &&
               half == Arm9Math::kSqrtBusy);
    m.runMasterCycles(1u);
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kSqrtResult, word) && word == 12u);
    DUET_CHECK(bus.read16(kArm9, kSqrtResult, half) && half == 12u);
    DUET_CHECK(bus.read16(kArm9, kSqrtResult + 2u, half) && half == 0u);

    // 32-bit mode ignores the high parameter word.
    DUET_CHECK(bus.write16(kArm9, kSqrtCnt, 0u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam, 100u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam + 4u, 0xFFFFFFFFu));
    m.runMasterCycles(13u);
    DUET_CHECK(bus.read32(kArm9, kSqrtResult, word) && word == 10u);

    // 64-bit mode: sqrt(1 << 62) = 1 << 31, sqrt(UINT64_MAX) = UINT32_MAX.
    DUET_CHECK(bus.write16(kArm9, kSqrtCnt, 1u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam, 0u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam + 4u, 0x40000000u));
    m.runMasterCycles(13u);
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) && half == 1u);
    DUET_CHECK(bus.read32(kArm9, kSqrtResult, word) && word == 0x80000000u);
    DUET_CHECK(bus.write32(kArm9, kSqrtParam, 0xFFFFFFFFu));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam + 4u, 0xFFFFFFFFu));
    m.runMasterCycles(13u);
    DUET_CHECK(bus.read32(kArm9, kSqrtResult, word) && word == 0xFFFFFFFFu);

    // Reset aborts in-flight work and clears operands, results and flags.
    DUET_CHECK(bus.write16(kArm9, kDivCnt, 1u));
    DUET_CHECK(bus.write32(kArm9, kDivNumer, 0x11111111u));
    DUET_CHECK(bus.write16(kArm9, kSqrtCnt, 1u));
    DUET_CHECK(bus.write32(kArm9, kSqrtParam, 0x22222222u));
    m.reset();
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivNumer, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivDenom, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivResult, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kDivRem, word) && word == 0u);
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) && half == 0u);
    DUET_CHECK(bus.read32(kArm9, kSqrtResult, word) && word == 0u);
    DUET_CHECK(bus.read32(kArm9, kSqrtParam, word) && word == 0u);
    m.runMasterCycles(40u);
    DUET_CHECK(bus.read16(kArm9, kDivCnt, half) && half == 0u);
    DUET_CHECK(bus.read16(kArm9, kSqrtCnt, half) && half == 0u);

    // Unmapped/unaligned lanes still reject (SQRTCNT upper bytes are not a
    // register lane at 0x040002B2).
    DUET_CHECK(!bus.read16(kArm9, kBase + 0x02u, half));
    DUET_CHECK(!bus.read16(kArm9, kDivNumer + 1u, half));
    DUET_CHECK(!bus.read32(kArm9, kDivNumer + 2u, word));
}


// ---------------------------------------------------------------------------

constexpr std::uint32_t kRtc = Rtc::kRtcAddress;

// Bit-bangs an RTC transaction exactly like the game's ARM7 driver: CS low
// between transactions, CS+SCK high to start one, then each byte is shifted
// LSB-first with a falling SCK edge per bit.
void rtcBegin(Machine& m) {
    DUET_CHECK(m.bus().write16(kArm7, kRtc, 0x0000u));
    DUET_CHECK(m.bus().write16(kArm7, kRtc, 0x0006u));
}

void rtcEnd(Machine& m) {
    DUET_CHECK(m.bus().write16(kArm7, kRtc, 0x0000u));
}

void rtcSendByte(Machine& m, std::uint8_t value) {
    for (unsigned bit = 0u; bit < 8u; ++bit) {
        const std::uint16_t low = static_cast<std::uint16_t>(
            0x0014u | ((value >> bit) & 1u));  // CS, data write, SIO
        DUET_CHECK(m.bus().write16(kArm7, kRtc, low));
        DUET_CHECK(m.bus().write16(kArm7, kRtc,
                                   static_cast<std::uint16_t>(low | 0x0002u)));
    }
}

std::uint8_t rtcReceiveByte(Machine& m) {
    std::uint8_t value = 0u;
    for (unsigned bit = 0u; bit < 8u; ++bit) {
        DUET_CHECK(m.bus().write16(kArm7, kRtc, 0x0004u));  // CS, data read, SCK low
        std::uint16_t port = 0u;
        DUET_CHECK(m.bus().read16(kArm7, kRtc, port));
        if ((port & 0x0001u) != 0u) {
            value = static_cast<std::uint8_t>(value | (1u << bit));
        }
        DUET_CHECK(m.bus().write16(kArm7, kRtc, 0x0006u));  // SCK high
    }
    return value;
}

void rtcWriteCommand(Machine& m, std::uint8_t command,
                     const std::uint8_t* data, unsigned count) {
    rtcBegin(m);
    rtcSendByte(m, command);
    for (unsigned i = 0u; i < count; ++i) {
        rtcSendByte(m, data[i]);
    }
    rtcEnd(m);
}

void rtcReadCommand(Machine& m, std::uint8_t command, std::uint8_t* data,
                    unsigned count) {
    rtcBegin(m);
    rtcSendByte(m, command);
    for (unsigned i = 0u; i < count; ++i) {
        data[i] = rtcReceiveByte(m);
    }
    rtcEnd(m);
}

void testRtcPortOwnershipAndLanes() {
    Machine m;
    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // ARM7-only 16-bit port with byte lanes; 32-bit and ARM9 accesses reject.
    DUET_CHECK(!m.bus().read32(kArm7, kRtc, word));
    DUET_CHECK(!m.bus().write32(kArm7, kRtc, 0u));
    DUET_CHECK(!m.bus().read16(kArm9, kRtc, half));
    DUET_CHECK(!m.bus().write16(kArm9, kRtc, 0u));
    DUET_CHECK(!m.bus().read8(kArm9, kRtc, byte));
    DUET_CHECK(!m.bus().write8(kArm9, kRtc, 0u));
    DUET_CHECK(m.bus().read16(kArm7, kRtc, half) && half == 0u);

    // Byte writes merge into the 16-bit latch (no clock edges: CS low).
    DUET_CHECK(m.bus().write8(kArm7, kRtc, 0x10u));
    DUET_CHECK(m.bus().write8(kArm7, kRtc + 1u, 0x80u));
    DUET_CHECK(m.bus().read16(kArm7, kRtc, half) && half == 0x8010u);
    DUET_CHECK(m.bus().read8(kArm7, kRtc, byte) && byte == 0x10u);
    DUET_CHECK(m.bus().read8(kArm7, kRtc + 1u, byte) && byte == 0x80u);
    DUET_CHECK(m.bus().write8(kArm7, kRtc, 0x11u));
    DUET_CHECK(m.bus().read16(kArm7, kRtc, half) && half == 0x8011u);
    DUET_CHECK(m.bus().write16(kArm7, kRtc, 0u));

    // Reset clears protocol and latch state.
    m.rtc().writePort(0xFFFFu);
    m.reset();
    DUET_CHECK(m.bus().read16(kArm7, kRtc, half) && half == 0u);
}

void testRtcBitBangReadsWritesAndRollover() {
    Machine m;
    std::uint8_t data[7] = {};

    // Deterministic power-on state: 2024-01-01 (Monday), 00:00:00, 24h mode.
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x02u);
    rtcReadCommand(m, 0xC6u, data, 1u);
    DUET_CHECK(data[0] == 0x00u);
    rtcReadCommand(m, 0xA6u, data, 7u);
    DUET_CHECK(data[0] == 0x24u);
    DUET_CHECK(data[1] == 0x01u);
    DUET_CHECK(data[2] == 0x01u);
    DUET_CHECK(data[3] == 0x01u);
    DUET_CHECK(data[4] == 0x00u);
    DUET_CHECK(data[5] == 0x00u);
    DUET_CHECK(data[6] == 0x00u);

    // Bit-reversed command encoding is accepted as well: the byte 0x61 is
    // the reverse of the status-1 read command 0x86.
    rtcReadCommand(m, 0x61u, data, 1u);
    DUET_CHECK(data[0] == 0x02u);

    // Free register and clock-adjust register round-trip.
    const std::uint8_t freeValue[1] = {0x5Au};
    rtcWriteCommand(m, 0x76u, freeValue, 1u);
    rtcReadCommand(m, 0xF6u, data, 1u);
    DUET_CHECK(data[0] == 0x5Au);
    const std::uint8_t adjustValue[1] = {0x33u};
    rtcWriteCommand(m, 0x36u, adjustValue, 1u);
    rtcReadCommand(m, 0xB6u, data, 1u);
    DUET_CHECK(data[0] == 0x33u);

    // Alarm1 time write/read in 3-byte mode (status2 bit 2).
    const std::uint8_t status2[1] = {0x04u};
    rtcWriteCommand(m, 0x46u, status2, 1u);
    const std::uint8_t alarm1[3] = {0x10u, 0x20u, 0x30u};
    rtcWriteCommand(m, 0x16u, alarm1, 3u);
    data[0] = data[1] = data[2] = 0u;
    rtcReadCommand(m, 0x96u, data, 3u);
    DUET_CHECK(data[0] == 0x10u && data[1] == 0x20u && data[2] == 0x30u);
    // Reversed command encodings still use LSB-first payload bytes: write
    // alarm1 through 0x68 and read it via normal 0x96, then write via 0x16
    // and read through reversed 0x69.
    const std::uint8_t alarm1Reversed[3] = {0x11u, 0x21u, 0x31u};
    rtcWriteCommand(m, 0x68u, alarm1Reversed, 3u);
    data[0] = data[1] = data[2] = 0u;
    rtcReadCommand(m, 0x96u, data, 3u);
    DUET_CHECK(data[0] == 0x11u && data[1] == 0x21u && data[2] == 0x31u);
    rtcWriteCommand(m, 0x16u, alarm1, 3u);
    data[0] = data[1] = data[2] = 0u;
    rtcReadCommand(m, 0x69u, data, 3u);
    DUET_CHECK(data[0] == 0x10u && data[1] == 0x20u && data[2] == 0x30u);
    const std::uint8_t alarm2[3] = {0x40u, 0x50u, 0x56u};
    rtcWriteCommand(m, 0x56u, alarm2, 3u);
    data[0] = data[1] = data[2] = 0u;
    rtcReadCommand(m, 0xD6u, data, 3u);
    DUET_CHECK(data[0] == 0x40u && data[1] == 0x50u && data[2] == 0x56u);

    // Invalid BCD is sanitized to the register minimum on write.
    const std::uint8_t badTime[3] = {0x29u, 0x60u, 0x75u};
    rtcWriteCommand(m, 0x66u, badTime, 3u);
    rtcReadCommand(m, 0xE6u, data, 3u);
    DUET_CHECK(data[0] == 0x00u && data[1] == 0x00u && data[2] == 0x00u);

    // Set 2024-01-01 23:59:58; one second advances to 23:59:59, the next
    // rolls over to 2024-01-02 (Tuesday, weekday 2) 00:00:00.
    const std::uint8_t dateTime[7] = {0x24u, 0x01u, 0x01u, 0x01u,
                                      0x23u, 0x59u, 0x58u};
    rtcWriteCommand(m, 0x26u, dateTime, 7u);
    rtcReadCommand(m, 0xE6u, data, 3u);
    DUET_CHECK(data[0] == 0x63u && data[1] == 0x59u && data[2] == 0x58u);
    // Advance through Machine's scheduler rather than ticking the RTC
    // directly, so rollover also covers the stepMasterCycle() wiring.
    m.runMasterCycles(Rtc::kMasterClockHz);
    rtcReadCommand(m, 0xE6u, data, 3u);
    DUET_CHECK(data[0] == 0x63u && data[1] == 0x59u && data[2] == 0x59u);
    m.runMasterCycles(Rtc::kMasterClockHz);
    rtcReadCommand(m, 0xA6u, data, 7u);
    DUET_CHECK(data[0] == 0x24u && data[1] == 0x01u && data[2] == 0x02u);
    DUET_CHECK(data[3] == 0x02u && data[4] == 0x00u && data[5] == 0x00u);
    DUET_CHECK(data[6] == 0x00u);

    // Machine reset restores the deterministic power-on epoch and registers.
    m.reset();
    rtcReadCommand(m, 0xA6u, data, 7u);
    DUET_CHECK(data[0] == 0x24u && data[1] == 0x01u && data[2] == 0x01u);
    DUET_CHECK(data[3] == 0x01u && data[4] == 0x00u && data[5] == 0x00u);
    DUET_CHECK(data[6] == 0x00u);
    rtcReadCommand(m, 0x76u, data, 1u);
    DUET_CHECK(data[0] == 0x00u);
    rtcReadCommand(m, 0x46u, data, 1u);
    DUET_CHECK(data[0] == 0x00u);
}

void testRtcLeapYearAndStatusReset() {
    Rtc rtc;
    std::uint8_t out[7] = {};

    auto writeDateTime = [&rtc](const std::uint8_t values[7]) {
        auto sendByte = [&rtc](std::uint8_t value) {
            for (unsigned bit = 0u; bit < 8u; ++bit) {
                const std::uint16_t low = static_cast<std::uint16_t>(
                    0x0014u | ((value >> bit) & 1u));
                rtc.writePort(low);
                rtc.writePort(static_cast<std::uint16_t>(low | 0x0002u));
            }
        };
        rtc.writePort(0x0000u);
        rtc.writePort(0x0006u);
        sendByte(0x26u);
        for (unsigned i = 0u; i < 7u; ++i) {
            sendByte(values[i]);
        }
        rtc.writePort(0x0000u);
    };
    auto readDateTime = [&rtc](std::uint8_t values[7]) {
        auto sendByte = [&rtc](std::uint8_t value) {
            for (unsigned bit = 0u; bit < 8u; ++bit) {
                const std::uint16_t low = static_cast<std::uint16_t>(
                    0x0014u | ((value >> bit) & 1u));
                rtc.writePort(low);
                rtc.writePort(static_cast<std::uint16_t>(low | 0x0002u));
            }
        };
        rtc.writePort(0x0000u);
        rtc.writePort(0x0006u);
        sendByte(0xA6u);
        for (unsigned i = 0u; i < 7u; ++i) {
            std::uint8_t value = 0u;
            for (unsigned bit = 0u; bit < 8u; ++bit) {
                rtc.writePort(0x0004u);
                if ((rtc.readPort() & 1u) != 0u) {
                    value = static_cast<std::uint8_t>(value | (1u << bit));
                }
                rtc.writePort(0x0006u);
            }
            values[i] = value;
        }
        rtc.writePort(0x0000u);
    };
    auto advanceSecond = [&rtc]() {
        for (std::uint32_t i = 0u; i < Rtc::kMasterClockHz; ++i) {
            rtc.tickMasterCycle();
        }
    };

    // Leap year: 2024-02-28 23:59:59 -> 2024-02-29 00:00:00.
    const std::uint8_t leap[7] = {0x24u, 0x02u, 0x28u, 0x03u,
                                  0x23u, 0x59u, 0x59u};
    writeDateTime(leap);
    advanceSecond();
    readDateTime(out);
    DUET_CHECK(out[0] == 0x24u && out[1] == 0x02u && out[2] == 0x29u);
    DUET_CHECK(out[3] == 0x04u && out[4] == 0x00u && out[5] == 0x00u);
    DUET_CHECK(out[6] == 0x00u);

    // Non-leap year: 2023-02-28 23:59:59 -> 2023-03-01 00:00:00.
    const std::uint8_t nonLeap[7] = {0x23u, 0x02u, 0x28u, 0x02u,
                                     0x23u, 0x59u, 0x59u};
    writeDateTime(nonLeap);
    advanceSecond();
    readDateTime(out);
    DUET_CHECK(out[0] == 0x23u && out[1] == 0x03u && out[2] == 0x01u);
    DUET_CHECK(out[3] == 0x03u && out[4] == 0x00u && out[5] == 0x00u);
    DUET_CHECK(out[6] == 0x00u);

    // Status-1 write with reset bit restores hardware-reset register values,
    // then stores the 24-hour mode bit.
    rtc.writePort(0x0000u);
    rtc.writePort(0x0006u);
    auto sendByte = [&rtc](std::uint8_t value) {
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            const std::uint16_t low = static_cast<std::uint16_t>(
                0x0014u | ((value >> bit) & 1u));
            rtc.writePort(low);
            rtc.writePort(static_cast<std::uint16_t>(low | 0x0002u));
        }
    };
    sendByte(0x06u);
    sendByte(0x03u);  // reset + 24-hour mode
    rtc.writePort(0x0000u);
    // Month/day reset to 1, all other date/time fields zero.
    readDateTime(out);
    DUET_CHECK(out[0] == 0x00u && out[1] == 0x01u && out[2] == 0x01u);
    DUET_CHECK(out[3] == 0x00u && out[4] == 0x00u && out[5] == 0x00u);
    DUET_CHECK(out[6] == 0x00u);
}


void testRtcAlarmsFlagsAndIrq() {
    Machine m;
    std::uint8_t data[7] = {};

    // Alarm 1: Monday 00:01 (all fields compared). Alarm 2: every day at
    // 00:02 (day compare disabled, hour and minute compared). Status 2
    // selects alarm-1 mode (bits 0-3 = 4) and enables INT2 (bit 6).
    const std::uint8_t status2[1] = {0x44u};
    rtcWriteCommand(m, 0x46u, status2, 1u);
    const std::uint8_t alarm1[3] = {0x81u, 0x80u, 0x81u};
    rtcWriteCommand(m, 0x16u, alarm1, 3u);
    const std::uint8_t alarm2[3] = {0x00u, 0x80u, 0x82u};
    rtcWriteCommand(m, 0x56u, alarm2, 3u);
    const std::uint8_t start[7] = {0x24u, 0x01u, 0x01u, 0x01u,
                                   0x00u, 0x00u, 0x59u};
    rtcWriteCommand(m, 0x26u, start, 7u);

    // RCNT resets to 0x8000: general-purpose mode with the SI interrupt
    // disabled, so the alarm sets its flag and asserts /INT without IRQ 7.
    DUET_CHECK(m.keypad().rcnt() == 0x8000u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 00:01:00
    DUET_CHECK(m.rtc().interruptAsserted());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) == 0u);
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x12u);  // 24-hour mode + interrupt 1 flag
    DUET_CHECK(!m.rtc().interruptAsserted());
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x02u);  // flag auto-cleared by the read

    // Arm the SI interrupt in general-purpose mode (RCNT = 0x8144) and
    // move to the minute before alarm 2.
    DUET_CHECK(m.bus().write16(kArm7, Keypad::kRcntAddress, 0x8144u));
    const std::uint8_t beforeAlarm2[7] = {0x24u, 0x01u, 0x01u, 0x01u,
                                          0x00u, 0x01u, 0x59u};
    rtcWriteCommand(m, 0x26u, beforeAlarm2, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 00:02:00
    // Alarm 1 did not match (minute compared, 01 != 02); alarm 2 did.
    DUET_CHECK(m.rtc().interruptAsserted());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) != 0u);
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x22u);  // 24-hour mode + interrupt 2 flag
    DUET_CHECK(!m.rtc().interruptAsserted());
    DUET_CHECK(m.bus().write32(kArm7, kIf, 1u << 7));
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) == 0u);

    // Alarm 1 with every compare bit disabled fires every minute.
    m.reset();
    const std::uint8_t status2Alarm1[1] = {0x04u};
    rtcWriteCommand(m, 0x46u, status2Alarm1, 1u);
    const std::uint8_t alarmEveryMinute[3] = {0x00u, 0x00u, 0x00u};
    rtcWriteCommand(m, 0x16u, alarmEveryMinute, 3u);
    // JOY BUS mode (RCNT bits 15:14 = 11) must not deliver IRQ 7.
    DUET_CHECK(m.bus().write16(kArm7, Keypad::kRcntAddress, 0xC144u));
    std::uint8_t everyMinute[7] = {0x24u, 0x01u, 0x01u, 0x01u,
                                   0x00u, 0x10u, 0x59u};
    rtcWriteCommand(m, 0x26u, everyMinute, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 00:11:00
    DUET_CHECK(m.rtc().interruptAsserted());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) == 0u);
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x12u);
    DUET_CHECK(!m.rtc().interruptAsserted());

    // General-purpose mode but SI interrupt disabled: still no IRQ 7.
    DUET_CHECK(m.bus().write16(kArm7, Keypad::kRcntAddress, 0x8000u));
    everyMinute[5] = 0x11u;
    everyMinute[6] = 0x59u;
    rtcWriteCommand(m, 0x26u, everyMinute, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 00:12:00
    DUET_CHECK(m.rtc().interruptAsserted());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) == 0u);

    // Enabling the SI interrupt while /INT is already low creates no edge.
    DUET_CHECK(m.bus().write16(kArm7, Keypad::kRcntAddress, 0x8144u));
    m.runMasterCycles(100u);
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) == 0u);
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x12u);
    DUET_CHECK(!m.rtc().interruptAsserted());

    // A new alarm edge with the interrupt armed raises IRQ 7.
    everyMinute[5] = 0x12u;
    everyMinute[6] = 0x59u;
    rtcWriteCommand(m, 0x26u, everyMinute, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 00:13:00
    DUET_CHECK(m.rtc().interruptAsserted());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) != 0u);

    // Clear the pending flag, then check status-1 general-purpose bits 2-3
    // survive reads while interrupt flags auto-clear on read.
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x12u);
    const std::uint8_t status1Gp[1] = {0x0Eu};  // 24-hour mode + GP2/GP3
    rtcWriteCommand(m, 0x06u, status1Gp, 1u);
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x0Eu);
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x0Eu);
    DUET_CHECK(!m.rtc().interruptAsserted());

    // Reset clears flags, alarms and the RTC interrupt edge memory.
    m.reset();
    DUET_CHECK(!m.rtc().interruptAsserted());
    DUET_CHECK((m.arm7Interrupts().pending() & (1u << 7)) == 0u);
    rtcReadCommand(m, 0x46u, data, 1u);
    DUET_CHECK(data[0] == 0x00u);
    rtcReadCommand(m, 0xC6u, data, 3u);
    DUET_CHECK(data[0] == 0x00u && data[1] == 0x00u && data[2] == 0x00u);

    // 24-hour mode: 13:00 stores PM=1 in the hour register bit 6, so an alarm
    // hour with PM=0 must not match while the same hour with PM=1 does.
    const std::uint8_t status2Alarm1Only[1] = {0x04u};
    rtcWriteCommand(m, 0x46u, status2Alarm1Only, 1u);
    const std::uint8_t alarm1PmOff[3] = {0x00u, 0x93u, 0x80u};  // 13:00, PM=0
    rtcWriteCommand(m, 0x16u, alarm1PmOff, 3u);
    const std::uint8_t beforeOnePm[7] = {0x24u, 0x01u, 0x01u, 0x01u,
                                         0x12u, 0x59u, 0x59u};
    rtcWriteCommand(m, 0x26u, beforeOnePm, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 13:00:00
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x02u);  // no INT1 flag: PM bit differs
    DUET_CHECK(!m.rtc().interruptAsserted());

    const std::uint8_t alarm1PmOn[3] = {0x00u, 0xD3u, 0x80u};  // 13:00, PM=1
    rtcWriteCommand(m, 0x16u, alarm1PmOn, 3u);
    rtcWriteCommand(m, 0x26u, beforeOnePm, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 13:00:00
    DUET_CHECK(m.rtc().interruptAsserted());
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x12u);  // 24-hour mode + INT1 flag
    DUET_CHECK(!m.rtc().interruptAsserted());

    // 12-hour mode compares PM too: 2 PM matches 0xC2 but not 0x82.
    m.reset();
    const std::uint8_t status1TwelveHour[1] = {0x00u};
    rtcWriteCommand(m, 0x06u, status1TwelveHour, 1u);
    rtcWriteCommand(m, 0x46u, status2Alarm1Only, 1u);
    const std::uint8_t alarm1TwoPm[3] = {0x00u, 0xC2u, 0x80u};  // 2 PM
    rtcWriteCommand(m, 0x16u, alarm1TwoPm, 3u);
    const std::uint8_t beforeTwoPm[7] = {0x24u, 0x01u, 0x01u, 0x01u,
                                         0x41u, 0x59u, 0x59u};  // 1:59:59 PM
    rtcWriteCommand(m, 0x26u, beforeTwoPm, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 2:00:00 PM
    DUET_CHECK(m.rtc().interruptAsserted());
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x10u);  // 12-hour mode (bit 1 clear) + INT1 flag
    DUET_CHECK(!m.rtc().interruptAsserted());

    const std::uint8_t alarm1TwoAm[3] = {0x00u, 0x82u, 0x80u};  // 2 AM
    rtcWriteCommand(m, 0x16u, alarm1TwoAm, 3u);
    rtcWriteCommand(m, 0x26u, beforeTwoPm, 7u);
    m.runMasterCycles(Rtc::kMasterClockHz);  // 2:00:00 PM
    rtcReadCommand(m, 0x86u, data, 1u);
    DUET_CHECK(data[0] == 0x00u);  // PM bit differs: no flag
    DUET_CHECK(!m.rtc().interruptAsserted());
}

// ---------------------------------------------------------------------------

constexpr std::uint32_t kArm7HaltReg = Arm7Halt::kAddress;

void testArm7HaltRegisterThroughSystemBus() {
    Machine m;
    std::uint8_t byte = 0u;
    std::uint16_t half = 0u;
    std::uint32_t word = 0u;

    // 0x04000301 is an ARM7-only byte command register and reads as zero.
    DUET_CHECK(m.bus().read8(kArm7, kArm7HaltReg, byte) && byte == 0u);
    DUET_CHECK(!m.bus().read8(kArm9, kArm7HaltReg, byte));
    DUET_CHECK(!m.bus().write8(kArm9, kArm7HaltReg, 0x80u));
    DUET_CHECK(!m.bus().read16(kArm7, kArm7HaltReg, half));
    DUET_CHECK(!m.bus().write16(kArm7, kArm7HaltReg, 0x0080u));
    DUET_CHECK(!m.bus().read32(kArm7, kArm7HaltReg, word));
    DUET_CHECK(!m.bus().write32(kArm7, kArm7HaltReg, 0x00000080u));

    // Only masked value 0x80 latches HALT; 0x40 (GBA mode) and 0xC0 (sleep)
    // are accepted as unimplemented no-ops, and the low six bits are ignored.
    DUET_CHECK(m.bus().write8(kArm7, kArm7HaltReg, 0x00u));
    DUET_CHECK(!m.arm7Halt().halted());
    DUET_CHECK(m.bus().write8(kArm7, kArm7HaltReg, 0x40u));
    DUET_CHECK(!m.arm7Halt().halted());
    DUET_CHECK(m.bus().write8(kArm7, kArm7HaltReg, 0xC0u));
    DUET_CHECK(!m.arm7Halt().halted());
    DUET_CHECK(m.bus().write8(kArm7, kArm7HaltReg, 0x3Fu));
    DUET_CHECK(!m.arm7Halt().halted());
    DUET_CHECK(m.bus().write8(kArm7, kArm7HaltReg, 0xBFu));
    DUET_CHECK(m.arm7Halt().halted());
    DUET_CHECK(m.bus().read8(kArm7, kArm7HaltReg, byte) && byte == 0u);
    // Writing another command while halted does not clear the latch.
    DUET_CHECK(m.bus().write8(kArm7, kArm7HaltReg, 0x40u));
    DUET_CHECK(m.arm7Halt().halted());

    m.reset();
    DUET_CHECK(!m.arm7Halt().halted());
}

void testArm7HaltStopsAndWakesOnEnabledInterrupt() {
    // Synthetic, non-copyrighted ARM7 BIOS image:
    //   0x00 LDR  r0, [pc, #24]   ; literal at 0x20 = 0x04000301
    //   0x04 MOV  r1, #0x80
    //   0x08 STRB r1, [r0]        ; request HALT
    //   0x0C LDR  r2, [pc, #16]   ; literal at 0x24 = 0x02000004
    //   0x10 LDR  r3, [r2]
    //   0x14 ADD  r3, r3, #1
    //   0x18 STR  r3, [r2]
    //   0x1C B    0x10
    //   0x20 .word 0x04000301
    //   0x24 .word 0x02000004
    std::vector<std::uint8_t> arm7Image(duet::memory::MemoryBus::kArm7BiosSize, 0u);
    auto put = [&arm7Image](std::uint32_t address, std::uint32_t word) {
        arm7Image[address + 0u] = static_cast<std::uint8_t>(word & 0xFFu);
        arm7Image[address + 1u] = static_cast<std::uint8_t>((word >> 8) & 0xFFu);
        arm7Image[address + 2u] = static_cast<std::uint8_t>((word >> 16) & 0xFFu);
        arm7Image[address + 3u] = static_cast<std::uint8_t>((word >> 24) & 0xFFu);
    };
    put(0x00u, armLdrLiteral(0u, 24u));
    put(0x04u, armMovImm(1u, 0x80u));
    put(0x08u, armStrbReg(1u, 0u));
    put(0x0Cu, armLdrLiteral(2u, 16u));
    put(0x10u, armLdrReg(3u, 2u));
    put(0x14u, armAddImm(3u, 3u, 1u));
    put(0x18u, armStrReg(3u, 2u));
    put(0x1Cu, armB(-5));
    put(0x20u, Arm7Halt::kAddress);
    put(0x24u, kMainCountArm7);

    Machine m;
    auto arm9Image = makeCounterBios<duet::memory::MemoryBus::kArm9BiosSize>(kMainCountArm9);
    DUET_CHECK(m.memory().loadArm9Bios(arm9Image.data(), arm9Image.size()));
    DUET_CHECK(m.memory().loadArm7Bios(arm7Image.data(), arm7Image.size()));

    // One ARM7 slot per master tick: LDR, MOV, STRB. The fetch after the
    // store is deferred while the CPU is halted.
    m.runMasterCycles(3u);
    DUET_CHECK(m.arm7Halt().halted());
    DUET_CHECK(m.arm7().pc() == 0x0Cu);
    std::uint32_t word = 0u;
    DUET_CHECK(m.bus().read32(kArm7, kMainCountArm7, word) && word == 0u);

    // Timer 0 (IRQ bit 3) overflows every tick but IE is clear: pending alone
    // must not wake the halted ARM7.
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase, 0xFFFFu));
    DUET_CHECK(m.bus().write16(kArm7, kTimerBase + 2u, 0x00C0u));
    m.runMasterCycles(5u);
    DUET_CHECK(m.arm7Interrupts().pending() == (1u << 3));
    DUET_CHECK(!m.arm7Interrupts().line());
    DUET_CHECK(m.arm7Halt().halted());
    DUET_CHECK(m.arm7().pc() == 0x0Cu);
    DUET_CHECK(m.bus().read32(kArm7, kMainCountArm7, word) && word == 0u);

    // Enabling IE bit 3 creates a pending enabled interrupt. IME is still 0
    // and CPSR.I stays set, so the ARM7 wakes and resumes at 0x0C without
    // taking an IRQ.
    DUET_CHECK(m.bus().write32(kArm7, kIe, 1u << 3));
    DUET_CHECK(!m.arm7Interrupts().line());
    m.runMasterCycles(1u);
    DUET_CHECK(!m.arm7Halt().halted());
    DUET_CHECK(m.arm7().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm7().pc() == 0x10u);
    m.runMasterCycles(3u);  // LDR r3, ADD, STR
    DUET_CHECK(m.bus().read32(kArm7, kMainCountArm7, word) && word == 1u);
    DUET_CHECK(m.arm7().pc() == 0x1Cu);

    // Halt again without a machine tick, then enable IME and unmask IRQ.
    // The already-pending enabled timer interrupt wakes the ARM7 and is taken
    // on the first resumed slot.
    DUET_CHECK(m.bus().write8(kArm7, Arm7Halt::kAddress, 0x80u));
    DUET_CHECK(m.arm7Halt().halted());
    m.arm7().setCpsr(0x13u);  // Supervisor, ARM, IRQ/FIQ unmasked.
    DUET_CHECK(m.bus().write32(kArm7, kIme, 1u));
    DUET_CHECK(m.arm7Interrupts().line());
    DUET_CHECK(m.arm7().irqLine());
    m.runMasterCycles(1u);
    DUET_CHECK(!m.arm7Halt().halted());
    DUET_CHECK(m.arm7().mode() == ProcessorMode::Irq);
    DUET_CHECK(m.arm7().pc() == 0x00000018u);
    DUET_CHECK((m.arm7().cpsr() & 0x80u) != 0u);
    // No counter progress happened on the IRQ entry slot.
    DUET_CHECK(m.bus().read32(kArm7, kMainCountArm7, word) && word == 1u);
}

}  // namespace

int main() {
    testSchedulerCadenceAndChunking();
    testTimersRunAlongsideCpuExecution();
    testMmioTableValidationAndOwnership();
    testMmioAccessRulesThroughSystemBus();
    testSystemBusMemoryFallbackAndWramCnt();
    testInterruptMaskingAndWriteOneToClear();
    testIrqEntryAtInstructionBoundaryAndHandlerAck();
    testIrqMaskedByCpsrAndImeToggle();
    testTimerPrescalersExact();
    testTimerReloadStartStopAndReads();
    testTimerOverflowBoundariesAndLargeChunks();
    testTimerPerCpuIndependenceAndNoDrift();
    testKeypadRegistersAndIrqConditions();
    testKeypadThroughSystemBus();
    testMachineResetClearsNewComponents();
    testDmaRegistersAndOwnership();
    testDmaImmediateTransferModes();
    testDmaRepeatTriggersAndPriorities();
    testIpcRegistersSyncAndFifos();
    testIpcAndDmaThroughMachineBusAndReset();
    testMachineResetClearsDmaAndIpc();
    testM7VramBankControlsPalettesAndOam();
    testM7VramMappingOverlapAndWindowRules();
    testM7DisplayRegistersAndTiming();
    testPowerControlRegistersThroughSystemBus();
    testGeometryStatusRegisterStub();
    testM7DisplayVBlankHBlankAndVCountIrqs();
    testM7VCountSyncAndM6DmaRegression();
    testM7RendererTextBackgrounds();
    testM7RendererSpritesAndPriority();
    testM7FrameDeliveryThroughMachine();
    testM11DisplayRegistersAndExtendedPalettes();
    testM11BackgroundModesAndTransforms();
    testM11SpritesAffineBitmapAndPriority();
    testM11WindowsEffectsAndBlending();
    testM11FrameIntegrationResetAndDeterminism();
    testM8SoundRegistersThroughSystemBus();
    testM8SoundPlaybackThroughMachine();
    testGameCardRegistersThroughSystemBus();
    testAuxSpiDataHalfwordAccessThroughSystemBus();
    testGbaSlotOpenBusThroughSystemBus();
    testGameCardInterruptsMountAndOwnershipThroughMachine();
    testGameCardDmaIntegrationThroughMachine();
    testGameCardResetOwnershipAndSchedulerDeterminism();
    testTouchscreenController();
    testPowermanDevice();
    testSpiDataHalfwordAccessThroughSystemBus();
    testPowermanSpiThroughMachine();
    testTouchscreenSpiAndExtKeyInThroughMachine();
    testArm9MathThroughSystemBus();
    testRtcPortOwnershipAndLanes();
    testRtcBitBangReadsWritesAndRollover();
    testRtcLeapYearAndStatusReset();
    testRtcAlarmsFlagsAndIrq();
    testArm7HaltRegisterThroughSystemBus();
    testArm7HaltStopsAndWakesOnEnabledInterrupt();

    std::printf("duet_system_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
