#pragma once

#include <cstdint>

namespace duet::system {

// Minimal deterministic Seiko S-35180-class real-time clock on the ARM7
// port at 0x04000138.
//
// The guest bit-bangs a 3-wire bus through a 16-bit GPIO-style latch:
//   bit 0 SIO (data I/O)       bit 4 data direction (0 = RTC drives)
//   bit 1 SCK (clock)          bit 5 clock direction
//   bit 2 CS  (active high)    bit 6 select direction
// Other direction/latch bits are stored and read back unchanged.
//
// Commands and parameter bytes are LSB-first. Both LSB-first commands
// (fixed low nibble 0x6) and bit-reversed, MSB-first commands (fixed high
// nibble 0x6) are accepted, matching the two transfer orders described by
// GBATEK. The implemented command set is status register 1, status register
// 2, date/time (7 bytes), time (3 bytes), alarm 1, alarm 2, clock
// adjustment and the free register. Date/time and alarm registers are BCD;
// invalid writes are sanitized to the register minimum.
//
// The clock starts at a fixed, valid epoch (2024-01-01 00:00:00, 24-hour
// mode, Sunday=0 so Monday=1) and advances one second per 33,513,982 master
// cycles. This is intentionally deterministic rather than host-clock based.
//
// Alarm 1 fires when status register 2 selects alarm-1 mode (bits 0-3 = 4)
// and the alarm-1 day/hour/minute registers match; alarm 2 fires when status
// register 2 bit 6 is set and the alarm-2 registers match. Each alarm field
// has a compare-enable bit 7. Matches set the interrupt flags in status
// register 1 bits 4 and 5 (read-to-clear) and assert the active-low /INT pin,
// exposed through interruptAsserted(). The other INT1 frequency/per-minute
// modes, oscillator adjustment timing, DSi extended commands and battery
// persistence are not modeled. The clock-adjustment byte is stored but does
// not change the tick rate. The port accepts ARM7 byte and halfword accesses
// (SystemBus rejects word accesses, which are not used by DS software).
class Rtc {
public:
    static constexpr std::uint32_t kRtcAddress = 0x04000138u;
    static constexpr std::uint32_t kMasterClockHz = 33513982u;
    static constexpr std::uint32_t kRegisterCount = 7u;

    Rtc();

    // Returns the port to its power-on deterministic state and restarts the
    // protocol and sub-second counter. Machine::reset() calls this.
    void reset() noexcept;

    // Advances the deterministic clock by one 33.513982 MHz master cycle.
    void tickMasterCycle() noexcept;

    // True while the shared /INT pin is asserted low by a pending enabled
    // alarm flag. Reading status register 1 clears the flags and releases it.
    bool interruptAsserted() const noexcept;

    // Current 16-bit GPIO latch/pin view. Bit 0 reflects the RTC-driven data
    // bit after a read-mode falling clock edge.
    std::uint16_t readPort() const noexcept { return io_; }

    // Writes the full 16-bit port latch. Data-bit writes are honored only
    // when bit 4 selects host output; in read mode bit 0 is preserved.
    // A rising CS starts a transaction; a falling SCK while CS is high
    // shifts one bit (sample in write mode, drive in read mode).
    void writePort(std::uint16_t value) noexcept;

    // Byte-lane access: offset 0 is the low byte, offset 1 is the high byte.
    // Writes merge into the current 16-bit latch before applying side effects.
    std::uint8_t readByte(unsigned offset) const noexcept;
    void writeByte(unsigned offset, std::uint8_t value) noexcept;

private:
    static constexpr std::uint16_t kSio = 1u << 0;
    static constexpr std::uint16_t kSck = 1u << 1;
    static constexpr std::uint16_t kCs = 1u << 2;
    static constexpr std::uint16_t kDataWrite = 1u << 4;

    void beginTransaction() noexcept;
    void clockLow(std::uint16_t& next) noexcept;
    void byteIn(std::uint8_t value) noexcept;
    void cmdRead() noexcept;
    void cmdWrite(std::uint8_t value) noexcept;
    void resetState() noexcept;

    static std::uint8_t toBcd(unsigned value) noexcept;
    static unsigned fromBcd(std::uint8_t value) noexcept;
    static std::uint8_t bcdIncrement(std::uint8_t value) noexcept;
    static std::uint8_t bcdSanitize(std::uint8_t value, std::uint8_t minimum,
                                    std::uint8_t maximum) noexcept;

    std::uint8_t daysInMonth() const noexcept;
    void checkEndOfMonth() noexcept;
    void countYear() noexcept;
    void countMonth() noexcept;
    void countDay() noexcept;
    void countHour() noexcept;
    void countMinute() noexcept;
    void countSecond() noexcept;
    void writeDateTime(unsigned index, std::uint8_t value) noexcept;
    void applyStatus1Write(std::uint8_t value) noexcept;
    bool alarmMatches(const std::uint8_t alarm[3]) const noexcept;
    void evaluateAlarms() noexcept;

    std::uint16_t io_ = 0u;
    std::uint8_t input_ = 0u;
    unsigned inputBit_ = 0u;
    unsigned inputPos_ = 0u;
    std::uint8_t output_[kRegisterCount]{};
    unsigned outputBit_ = 0u;
    unsigned outputPos_ = 0u;
    std::uint8_t curCmd_ = 0u;

    // 0 = 24-hour mode/no flags (bit 1 set) for the deterministic power-on
    // state; status2 and the remaining registers start at zero.
    std::uint8_t status1_ = 0u;
    std::uint8_t status2_ = 0u;
    std::uint8_t dateTime_[kRegisterCount]{};  // year, month, day, weekday, hour, minute, second
    std::uint8_t alarm1_[3]{};
    std::uint8_t alarm2_[3]{};
    std::uint8_t clockAdjust_ = 0u;
    std::uint8_t free_ = 0u;

    std::uint32_t subsecond_ = 0u;
};

}  // namespace duet::system
