#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "duet/cpu/cpu.h"

namespace duet::video {

// DS video memory: the nine bankable VRAM blocks A-I (656 KiB total), the
// VRAMCNT bank-control registers, standard palette RAM for both engines, and
// OAM for both engines.
//
// Bank sizes and VRAMCNT registers (ARM9 only; 8-bit registers, with wider
// bus accesses in SystemBus decomposing across the addressed bytes):
//
//   A 128K 0x04000240 mask 0x9B    B 128K 0x04000241 mask 0x9B
//   C 128K 0x04000242 mask 0x9F    D 128K 0x04000243 mask 0x9F
//   E  64K 0x04000244 mask 0x87    F  16K 0x04000245 mask 0x9F
//   G  16K 0x04000246 mask 0x9F    H  32K 0x04000248 mask 0x83
//   I  16K 0x04000249 mask 0x83    (0x04000247 is WRAMCNT, not VRAM)
//
// VRAMCNT layout: bits 0-2 mode (MST), bits 3-4 OFS, bit 7 enable. GBATEK
// documents VRAMCNT as write-only; Duet stores the masked last-written value
// and returns it on reads as a documented emulator convention (melonDS does
// the same).
//
// CPU address windows:
//   0x05000000-0x05FFFFFF  standard palettes (2 KiB mirrored every 2 KiB)
//                          ARM9 only; 16/32-bit writes, 8-bit writes ignored
//   0x06000000-0x061FFFFF  Engine A BG VRAM (512 KiB, mirrored every 512 KiB)
//   0x06200000-0x063FFFFF  Engine B BG VRAM (128 KiB, mirrored every 128 KiB)
//   0x06400000-0x065FFFFF  Engine A OBJ VRAM (256 KiB, mirrored every 256 KiB)
//   0x06600000-0x067FFFFF  Engine B OBJ VRAM (128 KiB, mirrored every 128 KiB)
//   0x06800000-0x06FFFFFF  LCDC/plain view (banks at fixed offsets; holes and
//                          the region above 0x068A3FFF read zero / ignore
//                          writes)
//   0x07000000-0x07FFFFFF  OAM (2 KiB mirrored every 2 KiB), ARM9 only
//
// ARM7 sees only C and D when enabled with mode 2 (ARM7 work RAM) at
// 0x06000000 + OFS.0 * 128 KiB; the window 0x06000000-0x0603FFFF reads zero /
// ignores writes where no bank is mapped. Unlike other VRAM writes, ARM7
// work-RAM writes accept 8-bit accesses.
//
// ARM9 writes to VRAM, palette RAM, and OAM must be 16 or 32 bits; 8-bit
// writes are accepted and ignored. Reads accept 8, 16, and 32 bits.
//
// Bank placement within the 512 KiB Engine A BG / 256 KiB Engine A OBJ /
// 128 KiB Engine B BG / 128 KiB Engine B OBJ windows follows GBATEK and the
// melonDS slot layout. Slots are 16 KiB. F and G each occupy the two slots
// (base, base+2) selected by OFS in the Engine A BG/OBJ window with bank
// offset 0. H maps its two 16 KiB halves to Engine B BG slots 0/1 and 4/5
// (mirrored at 0 and 64 KiB); I maps its 16 KiB to Engine B BG slots
// 2/3/6/7, or mirrors it across Engine B OBJ.
//
// Prohibited bank modes and prohibited OFS encodings (A/B OBJ OFS bit 1 set,
// C/D ARM7 OFS bit 1 set) are treated as unmapped: reads return zero, writes
// are ignored. When two banks are mapped to the same slot, Duet uses the
// melonDS-compatible deterministic convention: reads are the bitwise OR of all
// mapped banks and writes are broadcast to all of them. Real hardware does not
// guarantee behavior for overlapping mappings.
//
// Extended palettes are resolved from the VRAM bank backing store even though
// the CPU cannot address them directly in extended-palette modes:
//   E mode 4      Engine A BG extended slots 0-3 (lower 32 KiB used)
//   F/G mode 4    Engine A BG extended slots 2*OFS.0 and 2*OFS.0+1
//   F/G mode 5    Engine A OBJ extended slot 0
//   H mode 2      Engine B BG extended slots 0-3
//   I mode 3      Engine B OBJ extended slot 0
// Each extended slot is 8 KiB (4096 BGR555 entries); overlapping sources
// follow the same OR-read convention as ordinary VRAM slots. Texture
// allocations and CPU access to extended-palette modes remain unmapped.
// Bank contents, palettes, and OAM persist across remaps and across reset();
// reset() clears only VRAMCNT. Backing stores start zeroed, which is a
// deterministic emulator choice (power-on contents are undefined on hardware).
class VideoMemory {
public:
    static constexpr unsigned kEngineA = 0u;
    static constexpr unsigned kEngineB = 1u;

    enum class Bank : std::uint8_t {
        A = 0, B = 1, C = 2, D = 3, E = 4, F = 5, G = 6, H = 7, I = 8,
    };
    static constexpr unsigned kBankCount = 9u;

    static constexpr std::uint32_t kVramSize = 656u * 1024u;
    static constexpr std::uint32_t kBankSizes[kBankCount] = {
        128u * 1024u, 128u * 1024u, 128u * 1024u, 128u * 1024u,
        64u * 1024u, 16u * 1024u, 16u * 1024u, 32u * 1024u, 16u * 1024u,
    };
    static constexpr std::uint32_t kBankOffsets[kBankCount] = {
        0x00000u, 0x20000u, 0x40000u, 0x60000u, 0x80000u,
        0x90000u, 0x94000u, 0x98000u, 0xA0000u,
    };
    static constexpr std::uint8_t kBankMasks[kBankCount] = {
        0x9Bu, 0x9Bu, 0x9Fu, 0x9Fu, 0x87u, 0x9Fu, 0x9Fu, 0x83u, 0x83u,
    };
    static constexpr std::uint32_t kBankControlAddresses[kBankCount] = {
        0x04000240u, 0x04000241u, 0x04000242u, 0x04000243u, 0x04000244u,
        0x04000245u, 0x04000246u, 0x04000248u, 0x04000249u,
    };

    static constexpr std::uint32_t kVramControlBase = 0x04000240u;
    static constexpr std::uint32_t kVramStatAddress = 0x04000240u;  // ARM7
    static constexpr std::uint32_t kPaletteBase = 0x05000000u;
    static constexpr std::uint32_t kVramBase = 0x06000000u;
    static constexpr std::uint32_t kVramEnd = 0x07000000u;
    static constexpr std::uint32_t kOamBase = 0x07000000u;
    static constexpr std::uint32_t kOamEnd = 0x08000000u;

    static constexpr std::uint32_t kPaletteMirrorSize = 0x800u;
    static constexpr std::uint32_t kOamMirrorSize = 0x800u;
    static constexpr std::uint32_t kLcdcBase = 0x06800000u;
    static constexpr std::uint32_t kLcdcSize = 0xA4000u;

    VideoMemory() noexcept;

    // Clears every VRAMCNT value to 0 (all banks disabled, no mapping) but
    // keeps VRAM, palette, and OAM contents.
    void reset() noexcept;

    static bool isBankControlAddress(std::uint32_t address) noexcept;
    static unsigned bankForControlAddress(std::uint32_t address) noexcept;

    // ARM9 8-bit VRAMCNT access. bank is 0..8 (A..I). Values are masked to the
    // implemented bits for that bank and the window mapping is rebuilt.
    void writeBankControl(unsigned bank, std::uint8_t value) noexcept;
    std::uint8_t readBankControl(unsigned bank) const noexcept;

    bool bankEnabled(unsigned bank) const noexcept;
    unsigned bankMode(unsigned bank) const noexcept;
    unsigned bankOffset(unsigned bank) const noexcept;

    // ARM7 VRAMSTAT: bit 0 = C enabled in mode 2, bit 1 = D enabled in mode 2.
    std::uint8_t vramStat() const noexcept;

    // CPU bus access. Each returns true when the address belongs to a video
    // memory window for that CPU (even if the access was an ignored 8-bit
    // write or hit an unmapped hole); false means the address is not video
    // memory and the caller should try another bus.
    bool read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const noexcept;
    bool read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const noexcept;
    bool read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const noexcept;
    bool write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) noexcept;
    bool write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) noexcept;
    bool write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) noexcept;

    // Video-engine read helpers. Offsets are logical offsets into the
    // engine's BG (512 KiB / 128 KiB) or OBJ (256 KiB / 128 KiB) space and are
    // masked/wrapped to that space. Unmapped slots read as zero.
    std::uint8_t readBgByte(unsigned engine, std::uint32_t offset) const noexcept;
    std::uint8_t readObjByte(unsigned engine, std::uint32_t offset) const noexcept;

    // Standard palette entries (raw BGR555 halfwords). Index is masked to
    // 0..255.
    std::uint16_t bgPaletteColor(unsigned engine, unsigned index) const noexcept;
    std::uint16_t objPaletteColor(unsigned engine, unsigned index) const noexcept;

    // Extended palette entries (BGR555). BG slots are 0..3 (8 KiB each);
    // OBJ has one 8 KiB slot per engine. index is masked to 0..4095.
    static constexpr unsigned kExtBgSlotCount = 4u;
    static constexpr unsigned kExtObjSlotCount = 1u;
    static constexpr std::uint32_t kExtSlotSize = 0x2000u;
    std::uint16_t extBgPaletteColor(unsigned engine, unsigned slot,
                                    unsigned index) const noexcept;
    std::uint16_t extObjPaletteColor(unsigned engine, unsigned index) const noexcept;

    // Raw OAM halfword at byte offset 0..1023 within an engine's OAM.
    std::uint16_t oamHalfword(unsigned engine, std::uint32_t byteOffset) const noexcept;

private:
    struct Source {
        std::uint8_t bank = 0u;
        std::uint32_t offset = 0u;
    };
    struct Slot {
        Source sources[kBankCount]{};
        std::uint8_t count = 0u;
    };

    static constexpr unsigned kABgSlots = 32u;   // 512 KiB
    static constexpr unsigned kAObjSlots = 16u;  // 256 KiB
    static constexpr unsigned kBbgSlots = 8u;    // 128 KiB
    static constexpr unsigned kBObjSlots = 8u;   // 128 KiB
    static constexpr std::uint32_t kSlotSize = 0x4000u;

    void clearSlots() noexcept;
    void rebuildMapping() noexcept;
    static void addSource(Slot* slots, unsigned slotCount, unsigned slot,
                          unsigned bank, std::uint32_t bankOffset) noexcept;
    void mapBank(unsigned bank, bool enabled, unsigned mode, unsigned ofs) noexcept;

    bool readPaletteByte(std::uint32_t address, std::uint8_t& value) const noexcept;
    bool readOamByte(std::uint32_t address, std::uint8_t& value) const noexcept;
    bool readArm9VramByte(std::uint32_t address, std::uint8_t& value) const noexcept;
    bool readArm7VramByte(std::uint32_t address, std::uint8_t& value) const noexcept;

    bool writePaletteByte(std::uint32_t address, std::uint8_t value) noexcept;
    bool writeOamByte(std::uint32_t address, std::uint8_t value) noexcept;
    bool writeArm9VramByte(std::uint32_t address, std::uint8_t value) noexcept;
    bool writeArm7VramByte(std::uint32_t address, std::uint8_t value) noexcept;

    static bool locatePlainBank(std::uint32_t logical, unsigned& bank) noexcept;

    // Large buffers are heap-backed so the value object stays small and can
    // live inside Machine on modest stacks.
    std::unique_ptr<std::uint8_t[]> vram_;
    std::unique_ptr<std::uint8_t[]> palette_;  // A BG, A OBJ, B BG, B OBJ
    std::unique_ptr<std::uint8_t[]> oam_;      // A OAM, B OAM
    std::array<std::uint8_t, kBankCount> bankControl_{};
    std::array<Slot, kABgSlots> aBgSlots_{};
    std::array<Slot, kAObjSlots> aObjSlots_{};
    std::array<Slot, kBbgSlots> bBgSlots_{};
    std::array<Slot, kBObjSlots> bObjSlots_{};
    std::array<Slot, kExtBgSlotCount> aBgExtSlots_{};
    std::array<Slot, kExtObjSlotCount> aObjExtSlots_{};
    std::array<Slot, kExtBgSlotCount> bBgExtSlots_{};
    std::array<Slot, kExtObjSlotCount> bObjExtSlots_{};
};

}  // namespace duet::video
