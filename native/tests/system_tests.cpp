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
        0x04000134u,  // after KEYCNT
        0x04000140u,
        0x0400020Cu,  // before IME
        0x04000218u,  // IE2 would be DSi7-only; not on original DS
        0x0400021Cu,  // IF2 would be DSi7-only
        0x04000240u,
        0x04000244u,
        0x04000248u,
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

    // The old 0x04000000/0x04000004 addresses are not the DS interrupt
    // controller; they stay unmapped.
    DUET_CHECK(!m.bus().read32(kArm9, 0x04000000u, value));
    DUET_CHECK(!m.bus().read32(kArm7, 0x04000004u, value));
    DUET_CHECK(!m.bus().write32(kArm9, 0x04000000u, 0xFFFFFFFFu));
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
    m.keypad().setButton(Keypad::Button::A, true);
    DUET_CHECK(m.bus().write32(kArm9, 0x02000010u, 0xCAFEBABEu));

    // Let the CPU counters and timers run for a while (CPUs will execute the
    // loop code; IF bits accumulate and keypad IRQ is pending).
    m.runMasterCycles(7u);
    DUET_CHECK(m.masterCycles() != 0u);
    DUET_CHECK(m.arm9Interrupts().pending() != 0u);
    DUET_CHECK(m.arm7Interrupts().pending() != 0u);

    m.reset();

    DUET_CHECK(m.masterCycles() == 0u);
    DUET_CHECK(m.arm9().pc() == 0xFFFF0000u);
    DUET_CHECK(m.arm7().pc() == 0x00000000u);
    DUET_CHECK(m.arm9().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm7().mode() == ProcessorMode::Supervisor);
    DUET_CHECK(m.arm9().cpsr() == 0xD3u);
    DUET_CHECK(m.arm7().cpsr() == 0xD3u);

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

    std::printf("duet_system_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
