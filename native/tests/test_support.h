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

class TestBus final : public cpu::Bus {
public:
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

    std::uint16_t read16(std::uint32_t address) const override {
        const auto it = memory_.find(address & ~3u);
        const std::uint32_t word = it == memory_.end() ? 0u : it->second;
        return static_cast<std::uint16_t>((address & 2u) != 0u ? (word >> 16)
                                                                : (word & 0xFFFFu));
    }

    std::uint32_t read32(std::uint32_t address) const override {
        const auto it = memory_.find(address & ~3u);
        return it == memory_.end() ? 0u : it->second;
    }

private:
    std::map<std::uint32_t, std::uint32_t> memory_;
};

}  // namespace duet::test

#define DUET_CHECK(expression) \
    ::duet::test::reportCheck(static_cast<bool>(expression), #expression, __FILE__, __LINE__)
