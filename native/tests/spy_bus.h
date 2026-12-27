#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "duet/cpu/cpu.h"
#include "duet/memory/memory_bus.h"

namespace duet::test {

// One call observed by SpyBus. Fetches and data transfers share a single
// ordered log so tests can also assert ordering between fills and
// write-backs. `value` is the value fetched/loaded or stored (0 on failure).
struct SpyAccess {
    enum class Kind : std::uint8_t {
        Fetch16,
        Fetch32,
        Read8,
        Read16,
        Read32,
        Write8,
        Write16,
        Write32,
    };

    Kind kind;
    std::uint32_t address;
    std::uint32_t value;
    bool ok;
};

// Counting, fault-injecting wrapper around MemoryBus. It lets cache and TCM
// tests observe exactly which accesses reach the underlying memory: a cache
// or TCM hit produces no entry at all, a line fill shows up as the accesses
// the fill issues, and a write-back shows up as stores to the victim line.
//
// Failures injected with failFetchAt/failReadAt/failWriteAt are answered
// before MemoryBus is consulted, exactly as if the address were unmapped.
class SpyBus final : public cpu::Bus {
public:
    SpyBus() = default;

    memory::MemoryBus& memory() noexcept { return memory_; }
    const memory::MemoryBus& memory() const noexcept { return memory_; }

    // Fault injection (exact address match, any width).
    void failFetchAt(std::uint32_t address) { failFetch_.push_back(address); }
    void failReadAt(std::uint32_t address) { failRead_.push_back(address); }
    void failWriteAt(std::uint32_t address) { failWrite_.push_back(address); }
    void failFetchLineAt(std::uint32_t lineBase) {
        for (std::uint32_t offset = 0u; offset < 32u; offset += 4u) {
            failFetchAt(lineBase + offset);
        }
    }
    void failReadLineAt(std::uint32_t lineBase) {
        for (std::uint32_t offset = 0u; offset < 32u; offset += 4u) {
            failReadAt(lineBase + offset);
        }
    }
    void failWriteLineAt(std::uint32_t lineBase) {
        for (std::uint32_t offset = 0u; offset < 32u; offset += 4u) {
            failWriteAt(lineBase + offset);
        }
    }
    void clearFaults() {
        failFetch_.clear();
        failRead_.clear();
        failWrite_.clear();
    }

    const std::vector<SpyAccess>& accesses() const noexcept { return accesses_; }
    void clearLog() noexcept { accesses_.clear(); }
    // Clears the log and all counters.
    void clear() noexcept {
        accesses_.clear();
        totalCalls_ = 0u;
        fetchCount_ = 0u;
        dataCount_ = 0u;
        writeCount_ = 0u;
    }
    std::size_t callCount() const noexcept { return totalCalls_; }

    std::size_t fetchCount() const noexcept { return fetchCount_; }
    std::size_t dataCount() const noexcept { return dataCount_; }
    std::size_t writeCount() const noexcept { return writeCount_; }

    // Number of logged calls of any kind at an exact address.
    std::size_t callCountAt(std::uint32_t address) const noexcept {
        std::size_t count = 0u;
        for (const SpyAccess& access : accesses_) {
            if (access.address == address) {
                ++count;
            }
        }
        return count;
    }

    // Number of logged writes (any width) at an exact address.
    std::size_t writeCountAt(std::uint32_t address) const noexcept {
        std::size_t count = 0u;
        for (const SpyAccess& access : accesses_) {
            if (isWrite(access.kind) && access.address == address) {
                ++count;
            }
        }
        return count;
    }

    static bool isFetch(SpyAccess::Kind kind) noexcept {
        return kind == SpyAccess::Kind::Fetch16 || kind == SpyAccess::Kind::Fetch32;
    }
    static bool isWrite(SpyAccess::Kind kind) noexcept {
        return kind == SpyAccess::Kind::Write8 || kind == SpyAccess::Kind::Write16 ||
               kind == SpyAccess::Kind::Write32;
    }

    bool fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override {
        if (isFault(failFetch_, address)) {
            push(SpyAccess::Kind::Fetch16, address, 0u, false);
            return false;
        }
        const bool ok = memory_.fetch16(cpu, address, value);
        push(SpyAccess::Kind::Fetch16, address, ok ? static_cast<std::uint32_t>(value) : 0u, ok);
        return ok;
    }

    bool fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override {
        if (isFault(failFetch_, address)) {
            push(SpyAccess::Kind::Fetch32, address, 0u, false);
            return false;
        }
        const bool ok = memory_.fetch32(cpu, address, value);
        push(SpyAccess::Kind::Fetch32, address, ok ? value : 0u, ok);
        return ok;
    }

    bool read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const override {
        if (isFault(failRead_, address)) {
            push(SpyAccess::Kind::Read8, address, 0u, false);
            return false;
        }
        const bool ok = memory_.read8(cpu, address, value);
        push(SpyAccess::Kind::Read8, address, ok ? static_cast<std::uint32_t>(value) : 0u, ok);
        return ok;
    }

    bool read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override {
        if (isFault(failRead_, address)) {
            push(SpyAccess::Kind::Read16, address, 0u, false);
            return false;
        }
        const bool ok = memory_.read16(cpu, address, value);
        push(SpyAccess::Kind::Read16, address, ok ? static_cast<std::uint32_t>(value) : 0u, ok);
        return ok;
    }

    bool read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override {
        if (isFault(failRead_, address)) {
            push(SpyAccess::Kind::Read32, address, 0u, false);
            return false;
        }
        const bool ok = memory_.read32(cpu, address, value);
        push(SpyAccess::Kind::Read32, address, ok ? value : 0u, ok);
        return ok;
    }

    bool write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) override {
        if (isFault(failWrite_, address)) {
            push(SpyAccess::Kind::Write8, address, value, false);
            return false;
        }
        const bool ok = memory_.write8(cpu, address, value);
        push(SpyAccess::Kind::Write8, address, value, ok);
        return ok;
    }

    bool write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) override {
        if (isFault(failWrite_, address)) {
            push(SpyAccess::Kind::Write16, address, value, false);
            return false;
        }
        const bool ok = memory_.write16(cpu, address, value);
        push(SpyAccess::Kind::Write16, address, value, ok);
        return ok;
    }

    bool write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) override {
        if (isFault(failWrite_, address)) {
            push(SpyAccess::Kind::Write32, address, value, false);
            return false;
        }
        const bool ok = memory_.write32(cpu, address, value);
        push(SpyAccess::Kind::Write32, address, value, ok);
        return ok;
    }

private:
    static bool isFault(const std::vector<std::uint32_t>& faults,
                        std::uint32_t address) noexcept {
        for (const std::uint32_t candidate : faults) {
            if (candidate == address) {
                return true;
            }
        }
        return false;
    }

    void push(SpyAccess::Kind kind, std::uint32_t address, std::uint32_t value,
              bool ok) const noexcept {
        ++totalCalls_;
        if (isFetch(kind)) {
            ++fetchCount_;
        } else {
            ++dataCount_;
            if (isWrite(kind)) {
                ++writeCount_;
            }
        }
        accesses_.push_back({kind, address, value, ok});
    }

    memory::MemoryBus memory_;
    std::vector<std::uint32_t> failFetch_;
    std::vector<std::uint32_t> failRead_;
    std::vector<std::uint32_t> failWrite_;
    mutable std::vector<SpyAccess> accesses_;
    mutable std::size_t totalCalls_ = 0u;
    mutable std::size_t fetchCount_ = 0u;
    mutable std::size_t dataCount_ = 0u;
    mutable std::size_t writeCount_ = 0u;
};

}  // namespace duet::test
