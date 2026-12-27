#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "duet/cpu/cpu.h"
#include "duet/memory/memory_bus.h"

namespace duet::test {

struct DataAccess {
    enum class Kind {
        Read,
        Write,
    };

    Kind kind;
    std::uint32_t width;  // 1, 2, or 4 bytes
    std::uint32_t address;
    std::uint32_t value;  // loaded value or stored value
    bool ok;
};

// Recording wrapper around duet::memory::MemoryBus for CPU load/store tests.
// It logs every data access (including failed ones), tracks instruction
// fetches separately, rejects misaligned calls instead of masking them, and
// flags calls that name a different CPU than the one under test.
class RecordingBus final : public cpu::Bus {
public:
    explicit RecordingBus(cpu::CpuModel expectedCpu) : expectedCpu_(expectedCpu) {}

    memory::MemoryBus& memory() noexcept { return memory_; }
    const memory::MemoryBus& memory() const noexcept { return memory_; }

    const std::vector<DataAccess>& dataAccesses() const noexcept { return data_; }
    std::size_t dataAccessCount() const noexcept { return data_.size(); }

    // True once any data call arrived with an address not naturally aligned
    // for its width. The CPU must pre-align or reject, so this stays false.
    bool misalignedDataCall() const noexcept { return misalignedData_; }
    // True if a fetch used an address not aligned to the fetch width.
    bool misalignedFetchCall() const noexcept { return misalignedFetch_; }
    // True if a call named a CPU other than expectedCpu_.
    bool cpuMismatch() const noexcept { return cpuMismatch_; }
    std::size_t fetchCount() const noexcept { return fetchCount_; }

    void clearAccesses() noexcept { data_.clear(); }

    bool fetch16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override {
        ++fetchCount_;
        checkCpu(cpu);
        if ((address & 1u) != 0u) {
            misalignedFetch_ = true;
            return false;
        }
        return memory_.fetch16(cpu, address, value);
    }

    bool fetch32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override {
        ++fetchCount_;
        checkCpu(cpu);
        if ((address & 3u) != 0u) {
            misalignedFetch_ = true;
            return false;
        }
        return memory_.fetch32(cpu, address, value);
    }

    bool read8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t& value) const override {
        checkCpu(cpu);
        const bool ok = memory_.read8(cpu, address, value);
        pushRead(1u, address, ok ? static_cast<std::uint32_t>(value) : 0u, ok);
        return ok;
    }

    bool read16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t& value) const override {
        checkCpu(cpu);
        if ((address & 1u) != 0u) {
            misalignedData_ = true;
            pushRead(2u, address, 0u, false);
            return false;
        }
        const bool ok = memory_.read16(cpu, address, value);
        pushRead(2u, address, ok ? static_cast<std::uint32_t>(value) : 0u, ok);
        return ok;
    }

    bool read32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t& value) const override {
        checkCpu(cpu);
        if ((address & 3u) != 0u) {
            misalignedData_ = true;
            pushRead(4u, address, 0u, false);
            return false;
        }
        const bool ok = memory_.read32(cpu, address, value);
        pushRead(4u, address, ok ? value : 0u, ok);
        return ok;
    }

    bool write8(cpu::CpuModel cpu, std::uint32_t address, std::uint8_t value) override {
        checkCpu(cpu);
        const bool ok = memory_.write8(cpu, address, value);
        data_.push_back({DataAccess::Kind::Write, 1u, address, value, ok});
        return ok;
    }

    bool write16(cpu::CpuModel cpu, std::uint32_t address, std::uint16_t value) override {
        checkCpu(cpu);
        if ((address & 1u) != 0u) {
            misalignedData_ = true;
            data_.push_back({DataAccess::Kind::Write, 2u, address, value, false});
            return false;
        }
        const bool ok = memory_.write16(cpu, address, value);
        data_.push_back({DataAccess::Kind::Write, 2u, address, value, ok});
        return ok;
    }

    bool write32(cpu::CpuModel cpu, std::uint32_t address, std::uint32_t value) override {
        checkCpu(cpu);
        if ((address & 3u) != 0u) {
            misalignedData_ = true;
            data_.push_back({DataAccess::Kind::Write, 4u, address, value, false});
            return false;
        }
        const bool ok = memory_.write32(cpu, address, value);
        data_.push_back({DataAccess::Kind::Write, 4u, address, value, ok});
        return ok;
    }

private:
    void checkCpu(cpu::CpuModel cpu) const noexcept {
        if (cpu != expectedCpu_) {
            cpuMismatch_ = true;
        }
    }

    void pushRead(std::uint32_t width, std::uint32_t address, std::uint32_t value,
                  bool ok) const {
        data_.push_back({DataAccess::Kind::Read, width, address, value, ok});
    }

    cpu::CpuModel expectedCpu_;
    memory::MemoryBus memory_;
    mutable std::vector<DataAccess> data_;
    mutable std::size_t fetchCount_ = 0u;
    mutable bool misalignedData_ = false;
    mutable bool misalignedFetch_ = false;
    mutable bool cpuMismatch_ = false;
};

}  // namespace duet::test
