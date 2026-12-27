#pragma once

#include <cstdint>
#include <cstdio>
#include <map>

#include "duet/cpu/cpu.h"

namespace duet::test {

inline int checks = 0;
inline int failures = 0;

inline void reportCheck(bool ok, const char* expression, const char* file, int line) {
    ++checks;
    if (!ok) {
        ++failures;
        std::fprintf(stderr, "%s:%d: check failed: %s\n", file, line, expression);
    }
}

// Minimal word-addressed fetch fake for the instruction tests. It never
// fails a bus call and returns zero for untouched locations, so it is not
// suitable for load/store or memory-map tests; those use RecordingBus or
// duet::memory::MemoryBus instead.
class TestBus final : public cpu::Bus {
public:
    // Preload helpers (not part of cpu::Bus).
    void write32(std::uint32_t address, std::uint32_t value) {
        memory_[address & ~3u] = value;
    }

    void write16(std::uint32_t address, std::uint16_t value) {
        const std::uint32_t aligned = address & ~3u;
        std::uint32_t word = 0u;
        const auto it = memory_.find(aligned);
        if (it != memory_.end()) {
            word = it->second;
        }

        const std::uint32_t half = value;
        if ((address & 2u) != 0u) {
            word = (word & 0x0000FFFFu) | (half << 16);
        } else {
            word = (word & 0xFFFF0000u) | (half & 0xFFFFu);
        }
        memory_[aligned] = word;
    }

    bool fetch16(cpu::CpuModel, std::uint32_t address, std::uint16_t& value) const override {
        value = readHalf(address);
        return true;
    }

    bool fetch32(cpu::CpuModel, std::uint32_t address, std::uint32_t& value) const override {
        value = readWord(address);
        return true;
    }

    bool read8(cpu::CpuModel, std::uint32_t address, std::uint8_t& value) const override {
        value = static_cast<std::uint8_t>(readWord(address) >> ((address & 3u) * 8u));
        return true;
    }

    bool read16(cpu::CpuModel, std::uint32_t address, std::uint16_t& value) const override {
        value = readHalf(address);
        return true;
    }

    bool read32(cpu::CpuModel, std::uint32_t address, std::uint32_t& value) const override {
        value = readWord(address);
        return true;
    }

    bool write8(cpu::CpuModel, std::uint32_t address, std::uint8_t value) override {
        const std::uint32_t aligned = address & ~3u;
        const unsigned shift = (address & 3u) * 8u;
        const std::uint32_t mask = 0xFFu << shift;
        const std::uint32_t word = (readWord(aligned) & ~mask) |
                                   (static_cast<std::uint32_t>(value) << shift);
        memory_[aligned] = word;
        return true;
    }

    bool write16(cpu::CpuModel, std::uint32_t address, std::uint16_t value) override {
        const std::uint32_t aligned = address & ~3u;
        const std::uint32_t half = value;
        const std::uint32_t word =
            (address & 2u) != 0u ? ((readWord(aligned) & 0x0000FFFFu) | (half << 16))
                                 : ((readWord(aligned) & 0xFFFF0000u) | (half & 0xFFFFu));
        memory_[aligned] = word;
        return true;
    }

    bool write32(cpu::CpuModel, std::uint32_t address, std::uint32_t value) override {
        memory_[address & ~3u] = value;
        return true;
    }

private:
    std::uint16_t readHalf(std::uint32_t address) const {
        const std::uint32_t word = readWord(address);
        return static_cast<std::uint16_t>((address & 2u) != 0u ? (word >> 16)
                                                                : (word & 0xFFFFu));
    }

    std::uint32_t readWord(std::uint32_t address) const {
        const auto it = memory_.find(address & ~3u);
        return it == memory_.end() ? 0u : it->second;
    }

    std::map<std::uint32_t, std::uint32_t> memory_;
};

}  // namespace duet::test

#define DUET_CHECK(expression) \
    ::duet::test::reportCheck(static_cast<bool>(expression), #expression, __FILE__, __LINE__)
