#include "duet/system/rtc.h"

namespace duet::system {

Rtc::Rtc() {
    reset();
}

void Rtc::reset() noexcept {
    io_ = 0u;
    beginTransaction();
    subsecond_ = 0u;
    resetState();

    // Deterministic, valid power-on epoch: 2024-01-01 (Monday), 00:00:00,
    // 24-hour mode, power OK and no interrupt flags.
    status1_ = 0x02u;
    dateTime_[0] = 0x24u;  // year
    dateTime_[1] = 0x01u;  // month
    dateTime_[2] = 0x01u;  // day
    dateTime_[3] = 0x01u;  // day of week (0 = Sunday)
    dateTime_[4] = 0x00u;  // hour, AM
    dateTime_[5] = 0x00u;  // minute
    dateTime_[6] = 0x00u;  // second
}

void Rtc::resetState() noexcept {
    // Hardware-reset register state: all registers zero, month/day = 1.
    status1_ = 0u;
    status2_ = 0u;
    for (std::uint8_t& value : dateTime_) {
        value = 0u;
    }
    dateTime_[1] = 0x01u;
    dateTime_[2] = 0x01u;
    for (std::uint8_t& value : alarm1_) {
        value = 0u;
    }
    for (std::uint8_t& value : alarm2_) {
        value = 0u;
    }
    clockAdjust_ = 0u;
    free_ = 0u;
}

void Rtc::beginTransaction() noexcept {
    input_ = 0u;
    inputBit_ = 0u;
    inputPos_ = 0u;
    for (std::uint8_t& value : output_) {
        value = 0u;
    }
    outputBit_ = 0u;
    outputPos_ = 0u;
    curCmd_ = 0u;
}

std::uint8_t Rtc::readByte(unsigned offset) const noexcept {
    const std::uint16_t port = readPort();
    return static_cast<std::uint8_t>((port >> ((offset & 1u) * 8u)) & 0xFFu);
}

void Rtc::writeByte(unsigned offset, std::uint8_t value) noexcept {
    const std::uint16_t current = io_;
    if ((offset & 1u) == 0u) {
        writePort(static_cast<std::uint16_t>((current & 0xFF00u) | value));
    } else {
        writePort(static_cast<std::uint16_t>((current & 0x00FFu) |
                                             (static_cast<std::uint16_t>(value) << 8u)));
    }
}

void Rtc::writePort(std::uint16_t value) noexcept {
    const std::uint16_t old = io_;
    // When data direction is "read", the RTC owns bit 0 and the host write
    // must not replace it.
    std::uint16_t next = (value & kDataWrite) != 0u
                             ? value
                             : static_cast<std::uint16_t>((io_ & kSio) | (value & ~kSio));

    if ((next & kCs) != 0u) {
        if ((old & kCs) == 0u) {
            beginTransaction();
        } else if ((old & kSck) != 0u && (next & kSck) == 0u) {
            clockLow(next);
        }
    }
    io_ = next;
}

void Rtc::clockLow(std::uint16_t& next) noexcept {
    if ((next & kDataWrite) != 0u) {
        // Host -> RTC: SIO is already presented on this falling edge.
        if ((next & kSio) != 0u) {
            input_ = static_cast<std::uint8_t>(input_ | (1u << inputBit_));
        }
        ++inputBit_;
        if (inputBit_ >= 8u) {
            const std::uint8_t value = input_;
            input_ = 0u;
            inputBit_ = 0u;
            byteIn(value);
            ++inputPos_;
        }
    } else {
        // RTC -> host: the next output bit appears on the falling edge, so
        // the host can read SIO while SCK is low or after it returns high.
        const std::uint8_t bit = static_cast<std::uint8_t>(
            (output_[outputPos_] >> outputBit_) & 1u);
        next = static_cast<std::uint16_t>((next & ~kSio) | bit);
        ++outputBit_;
        if (outputBit_ >= 8u) {
            outputBit_ = 0u;
            if (outputPos_ + 1u < kRegisterCount) {
                ++outputPos_;
            }
        }
    }
}

void Rtc::byteIn(std::uint8_t value) noexcept {
    if (inputPos_ == 0u) {
        // Accept the LSB-first command form (fixed low nibble 0x6) and the
        // bit-reversed MSB-first form (fixed high nibble 0x6).
        if ((value & 0xF0u) == 0x60u) {
            static constexpr std::uint8_t kReversed[16] = {
                0x06u, 0x86u, 0x46u, 0xC6u, 0x26u, 0xA6u, 0x66u, 0xE6u,
                0x16u, 0x96u, 0x56u, 0xD6u, 0x36u, 0xB6u, 0x76u, 0xF6u,
            };
            curCmd_ = kReversed[value & 0x0Fu];
        } else {
            curCmd_ = value;
        }
        if ((curCmd_ & 0x80u) != 0u) {
            cmdRead();
        }
        return;
    }
    cmdWrite(value);
}

void Rtc::cmdRead() noexcept {
    for (std::uint8_t& value : output_) {
        value = 0u;
    }
    if ((curCmd_ & 0x0Fu) != 0x06u) {
        return;  // DSi extended/unknown command: output stays zero.
    }
    switch (curCmd_ & 0x70u) {
    case 0x00u:  // status register 1
        output_[0] = status1_;
        status1_ = static_cast<std::uint8_t>(status1_ & 0x0Fu);  // clear auto-clear flags
        break;
    case 0x40u:  // status register 2
        output_[0] = status2_;
        break;
    case 0x20u:  // date and time
        for (unsigned i = 0u; i < kRegisterCount; ++i) {
            output_[i] = dateTime_[i];
        }
        break;
    case 0x60u:  // time only
        output_[0] = dateTime_[4];
        output_[1] = dateTime_[5];
        output_[2] = dateTime_[6];
        break;
    case 0x10u:  // alarm 1 / frequency duty
        if ((status2_ & 0x0Fu) == 0x04u) {
            output_[0] = alarm1_[0];
            output_[1] = alarm1_[1];
            output_[2] = alarm1_[2];
        } else {
            output_[0] = alarm1_[2];
        }
        break;
    case 0x50u:  // alarm 2
        output_[0] = alarm2_[0];
        output_[1] = alarm2_[1];
        output_[2] = alarm2_[2];
        break;
    case 0x30u:  // clock adjustment
        output_[0] = clockAdjust_;
        break;
    case 0x70u:  // free register
        output_[0] = free_;
        break;
    default:
        break;
    }
}

void Rtc::cmdWrite(std::uint8_t value) noexcept {
    if ((curCmd_ & 0x0Fu) != 0x06u) {
        return;
    }
    switch (curCmd_ & 0x70u) {
    case 0x00u:
        if (inputPos_ == 1u) {
            applyStatus1Write(value);
        }
        break;
    case 0x40u:
        if (inputPos_ == 1u) {
            status2_ = value;
        }
        break;
    case 0x20u:
        if (inputPos_ >= 1u && inputPos_ <= 7u) {
            writeDateTime(inputPos_, value);
        }
        break;
    case 0x60u:
        if (inputPos_ >= 1u && inputPos_ <= 3u) {
            writeDateTime(inputPos_ + 4u, value);
        }
        break;
    case 0x10u:
        if ((status2_ & 0x0Fu) == 0x04u) {
            if (inputPos_ >= 1u && inputPos_ <= 3u) {
                alarm1_[inputPos_ - 1u] = value;
            }
        } else if (inputPos_ == 1u) {
            alarm1_[2] = value;
        }
        break;
    case 0x50u:
        if (inputPos_ >= 1u && inputPos_ <= 3u) {
            alarm2_[inputPos_ - 1u] = value;
        }
        break;
    case 0x30u:
        if (inputPos_ == 1u) {
            clockAdjust_ = value;
        }
        break;
    case 0x70u:
        if (inputPos_ == 1u) {
            free_ = value;
        }
        break;
    default:
        break;
    }
}

void Rtc::applyStatus1Write(std::uint8_t value) noexcept {
    const std::uint8_t old = status1_;
    if ((value & 0x01u) != 0u) {
        resetState();
    }
    status1_ = static_cast<std::uint8_t>((status1_ & 0xF0u) | (value & 0x0Eu));
    if (((status1_ ^ old) & 0x02u) != 0u) {
        // Convert the hour field when switching between 12- and 24-hour
        // representation. Bit 6 is AM/PM in 12-hour mode and a read-only PM
        // indicator in 24-hour mode.
        std::uint8_t hour = static_cast<std::uint8_t>(dateTime_[4] & 0x3Fu);
        std::uint8_t pm = static_cast<std::uint8_t>(dateTime_[4] & 0x40u);
        if ((status1_ & 0x02u) != 0u) {
            if (pm != 0u) {
                hour = static_cast<std::uint8_t>(hour + 0x12u);
                if ((hour & 0x0Fu) >= 0x0Au) {
                    hour = static_cast<std::uint8_t>(hour + 0x06u);
                }
            }
            hour = bcdSanitize(hour, 0x00u, 0x23u);
            pm = hour >= 0x12u ? 0x40u : 0x00u;
        } else {
            if (hour >= 0x12u) {
                pm = 0x40u;
                hour = static_cast<std::uint8_t>(hour - 0x12u);
                if ((hour & 0x0Fu) >= 0x0Au) {
                    hour = static_cast<std::uint8_t>(hour - 0x06u);
                }
            } else {
                pm = 0u;
            }
            hour = bcdSanitize(hour, 0x00u, 0x11u);
        }
        dateTime_[4] = static_cast<std::uint8_t>(hour | pm);
    }
}

std::uint8_t Rtc::toBcd(unsigned value) noexcept {
    return static_cast<std::uint8_t>((value % 10u) | ((value / 10u) << 4u));
}

unsigned Rtc::fromBcd(std::uint8_t value) noexcept {
    return static_cast<unsigned>(value & 0x0Fu) + (static_cast<unsigned>(value >> 4u) * 10u);
}

std::uint8_t Rtc::bcdIncrement(std::uint8_t value) noexcept {
    ++value;
    if ((value & 0x0Fu) >= 0x0Au) {
        value = static_cast<std::uint8_t>(value + 0x06u);
    }
    if ((value & 0xF0u) >= 0xA0u) {
        value = static_cast<std::uint8_t>(value + 0x60u);
    }
    return value;
}

std::uint8_t Rtc::bcdSanitize(std::uint8_t value, std::uint8_t minimum,
                              std::uint8_t maximum) noexcept {
    if (value < minimum || value > maximum || (value & 0x0Fu) >= 0x0Au ||
        (value & 0xF0u) >= 0xA0u) {
        return minimum;
    }
    return value;
}

void Rtc::writeDateTime(unsigned index, std::uint8_t value) noexcept {
    switch (index) {
    case 1u:  // year
        dateTime_[0] = bcdSanitize(value, 0x00u, 0x99u);
        break;
    case 2u:  // month
        dateTime_[1] = bcdSanitize(static_cast<std::uint8_t>(value & 0x1Fu), 0x01u, 0x12u);
        break;
    case 3u:  // day
        dateTime_[2] = bcdSanitize(static_cast<std::uint8_t>(value & 0x3Fu), 0x01u, 0x31u);
        checkEndOfMonth();
        break;
    case 4u:  // day of week
        dateTime_[3] = bcdSanitize(static_cast<std::uint8_t>(value & 0x07u), 0x00u, 0x06u);
        break;
    case 5u: {  // hour
        std::uint8_t hour = static_cast<std::uint8_t>(value & 0x3Fu);
        std::uint8_t pm = static_cast<std::uint8_t>(value & 0x40u);
        if ((status1_ & 0x02u) != 0u) {
            hour = bcdSanitize(hour, 0x00u, 0x23u);
            pm = hour >= 0x12u ? 0x40u : 0x00u;
        } else {
            hour = bcdSanitize(hour, 0x00u, 0x11u);
        }
        dateTime_[4] = static_cast<std::uint8_t>(hour | pm);
        break;
    }
    case 6u:  // minute
        dateTime_[5] = bcdSanitize(static_cast<std::uint8_t>(value & 0x7Fu), 0x00u, 0x59u);
        break;
    case 7u:  // second
        dateTime_[6] = bcdSanitize(static_cast<std::uint8_t>(value & 0x7Fu), 0x00u, 0x59u);
        break;
    default:
        break;
    }
}

std::uint8_t Rtc::daysInMonth() const noexcept {
    switch (dateTime_[1]) {
    case 0x01u:
    case 0x03u:
    case 0x05u:
    case 0x07u:
    case 0x08u:
    case 0x10u:
    case 0x12u:
        return 0x31u;
    case 0x04u:
    case 0x06u:
    case 0x09u:
    case 0x11u:
        return 0x30u;
    case 0x02u: {
        const unsigned year = fromBcd(dateTime_[0]);
        return (year & 3u) == 0u ? 0x29u : 0x28u;
    }
    default:
        return 0u;
    }
}

void Rtc::checkEndOfMonth() noexcept {
    if (dateTime_[2] > daysInMonth()) {
        dateTime_[2] = 0x01u;
        countMonth();
    }
}

void Rtc::countYear() noexcept {
    dateTime_[0] = bcdIncrement(dateTime_[0]);
}

void Rtc::countMonth() noexcept {
    dateTime_[1] = bcdIncrement(dateTime_[1]);
    if (dateTime_[1] > 0x12u) {
        dateTime_[1] = 0x01u;
        countYear();
    }
}

void Rtc::countDay() noexcept {
    ++dateTime_[3];
    if (dateTime_[3] >= 7u) {
        dateTime_[3] = 0u;
    }
    dateTime_[2] = bcdIncrement(dateTime_[2]);
    checkEndOfMonth();
}

void Rtc::countHour() noexcept {
    std::uint8_t hour = bcdIncrement(static_cast<std::uint8_t>(dateTime_[4] & 0x3Fu));
    std::uint8_t pm = static_cast<std::uint8_t>(dateTime_[4] & 0x40u);
    if ((status1_ & 0x02u) != 0u) {
        if (hour >= 0x24u) {
            hour = 0u;
            countDay();
        }
        pm = hour >= 0x12u ? 0x40u : 0x00u;
    } else {
        if (hour >= 0x12u) {
            hour = 0u;
            if (pm != 0u) {
                countDay();
            }
            pm ^= 0x40u;
        }
    }
    dateTime_[4] = static_cast<std::uint8_t>(hour | pm);
}

void Rtc::countMinute() noexcept {
    dateTime_[5] = bcdIncrement(dateTime_[5]);
    if (dateTime_[5] >= 0x60u) {
        dateTime_[5] = 0u;
        countHour();
    }
}

void Rtc::countSecond() noexcept {
    dateTime_[6] = bcdIncrement(dateTime_[6]);
    if (dateTime_[6] >= 0x60u) {
        dateTime_[6] = 0u;
        countMinute();
    }
}

bool Rtc::interruptAsserted() const noexcept {
    const bool int1 = (status2_ & 0x0Fu) == 0x04u &&
                      (status1_ & 0x10u) != 0u;
    const bool int2 = (status2_ & 0x40u) != 0u &&
                      (status1_ & 0x20u) != 0u;
    return int1 || int2;
}

bool Rtc::alarmMatches(const std::uint8_t alarm[3]) const noexcept {
    // Each field's bit 7 is its compare enable; disabled fields match any
    // value. The hour comparison includes the AM/PM bit in 24-hour mode.
    if ((alarm[0] & 0x80u) != 0u &&
        (alarm[0] & 0x07u) != (dateTime_[3] & 0x07u)) {
        return false;
    }
    if ((alarm[1] & 0x80u) != 0u) {
        if ((alarm[1] & 0x3Fu) != (dateTime_[4] & 0x3Fu) ||
            (alarm[1] & 0x40u) != (dateTime_[4] & 0x40u)) {
            return false;
        }
    }
    if ((alarm[2] & 0x80u) != 0u &&
        (alarm[2] & 0x7Fu) != (dateTime_[5] & 0x7Fu)) {
        return false;
    }
    return true;
}

void Rtc::evaluateAlarms() noexcept {
    // Alarms are evaluated at the minute boundary (second == 00).
    if (dateTime_[6] != 0x00u) {
        return;
    }
    if ((status2_ & 0x0Fu) == 0x04u && alarmMatches(alarm1_)) {
        status1_ = static_cast<std::uint8_t>(status1_ | 0x10u);
    }
    if ((status2_ & 0x40u) != 0u && alarmMatches(alarm2_)) {
        status1_ = static_cast<std::uint8_t>(status1_ | 0x20u);
    }
}

void Rtc::tickMasterCycle() noexcept {
    ++subsecond_;
    if (subsecond_ >= kMasterClockHz) {
        subsecond_ = 0u;
        countSecond();
        evaluateAlarms();
    }
}

}  // namespace duet::system
