#include "duet/audio/sound.h"

namespace duet::audio {

namespace {

constexpr std::int8_t kAdpcmIndexTable[8] = {-1, -1, -1, -1, 2, 4, 6, 8};

constexpr std::uint16_t kAdpcmTable[89] = {
    0x0007, 0x0008, 0x0009, 0x000A, 0x000B, 0x000C, 0x000D, 0x000E,
    0x0010, 0x0011, 0x0013, 0x0015, 0x0017, 0x0019, 0x001C, 0x001F,
    0x0022, 0x0025, 0x0029, 0x002D, 0x0032, 0x0037, 0x003C, 0x0042,
    0x0049, 0x0050, 0x0058, 0x0061, 0x006B, 0x0076, 0x0082, 0x008F,
    0x009D, 0x00AD, 0x00BE, 0x00D1, 0x00E6, 0x00FD, 0x0117, 0x0133,
    0x0151, 0x0173, 0x0198, 0x01C1, 0x01EE, 0x0220, 0x0256, 0x0292,
    0x02D4, 0x031C, 0x036C, 0x03C3, 0x0424, 0x048E, 0x0502, 0x0583,
    0x0610, 0x06AB, 0x0756, 0x0812, 0x08E0, 0x09C3, 0x0ABD, 0x0BD0,
    0x0CFF, 0x0E4C, 0x0FBA, 0x114C, 0x1307, 0x14EE, 0x1706, 0x1954,
    0x1BDC, 0x1EA5, 0x21B6, 0x2515, 0x28CA, 0x2CDF, 0x315B, 0x364B,
    0x3BB9, 0x41B2, 0x4844, 0x4F7E, 0x5771, 0x602F, 0x69CE, 0x7462,
    0x7FFF};

constexpr std::int16_t kPsgTable[8][8] = {
    {-0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, 0x7FFF},
    {-0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, 0x7FFF, 0x7FFF},
    {-0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF},
    {-0x7FFF, -0x7FFF, -0x7FFF, -0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF},
    {-0x7FFF, -0x7FFF, -0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF},
    {-0x7FFF, -0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF},
    {-0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF},
    {0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF},
};

constexpr std::uint32_t kMasterEnableBit = 1u << 15;
constexpr std::uint32_t kStartBit = 1u << 31;

// Bit widths of the channel volume divider: 0=/1, 1=/2, 2=/4, 3=/16.
constexpr unsigned kVolumeShiftTable[4] = {4u, 3u, 2u, 0u};

std::int16_t clampSample(std::int64_t value) noexcept {
    if (value > 32767) {
        return 32767;
    }
    if (value < -32768) {
        return -32768;
    }
    return static_cast<std::int16_t>(value);
}

}  // namespace

SoundUnit::SoundUnit() noexcept { reset(); }

void SoundUnit::reset() noexcept {
    channels_ = {};
    soundCnt_ = 0u;
    soundBias_ = kDefaultBias;
    masterPhase_ = 0u;
    samplesProduced_ = 0u;
    refillBursts_ = 0u;
    fifoUnderruns_ = 0u;
}

SoundUnit::Format SoundUnit::formatOf(const Channel& channel) const noexcept {
    return static_cast<Format>((channel.cnt >> 29) & 0x3u);
}

std::uint32_t SoundUnit::totalLength(const Channel& channel) const noexcept {
    return channel.loopPos + channel.length;
}

// 0 = PCM8, 1 = PCM16, 2 = ADPCM, 3 = PSG square (8-13) or noise (14-15),
// 4 = format 3 on channels 0-7 (unsupported, silent).
unsigned SoundUnit::channelType(const Channel& channel) const noexcept {
    const auto format = formatOf(channel);
    if (format != Format::Psg) {
        return static_cast<unsigned>(format);
    }
    const unsigned index = static_cast<unsigned>(&channel - channels_.data());
    if (index >= 14u) {
        return 4u;
    }
    if (index >= 8u) {
        return 3u;
    }
    return 5u;
}

std::uint32_t SoundUnit::repeatMode(const Channel& channel) const noexcept {
    return (channel.cnt >> 27) & 0x3u;
}

std::uint32_t SoundUnit::readChannelCnt(unsigned channel) const noexcept {
    if (channel >= kChannelCount) {
        return 0u;
    }
    const Channel& ch = channels_[channel];
    return (ch.cnt & kChannelCntMask) | (ch.busy ? kStartBit : 0u);
}

void SoundUnit::writeChannelCnt(unsigned channel, std::uint32_t value) noexcept {
    if (channel >= kChannelCount) {
        return;
    }
    Channel& ch = channels_[channel];
    const bool startBit = (value & kStartBit) != 0u;
    const bool wasActive = ch.busy;
    ch.cnt = value & (kChannelCntMask & ~kStartBit);

    if (startBit && !wasActive) {
        // 0 -> 1 start edge. Playback state is initialised lazily on the next
        // sound clock (matching the hardware start delay).
        ch.busy = true;
        ch.keyOn = true;
        ch.ending = false;
    } else if (!startBit) {
        ch.busy = false;
        ch.keyOn = false;
        ch.ending = false;
        ch.currentSample = 0;
    }
}

void SoundUnit::writeChannelSad(unsigned channel, std::uint32_t value) noexcept {
    if (channel < kChannelCount) {
        channels_[channel].sad = value & kChannelSadMask;
    }
}

void SoundUnit::writeChannelTimer(unsigned channel, std::uint16_t value) noexcept {
    if (channel < kChannelCount) {
        channels_[channel].timer = value;
    }
}

void SoundUnit::writeChannelLoop(unsigned channel, std::uint16_t value) noexcept {
    if (channel < kChannelCount) {
        channels_[channel].loopPos = static_cast<std::uint32_t>(value) << 2;
    }
}

void SoundUnit::writeChannelLength(unsigned channel, std::uint32_t value) noexcept {
    if (channel < kChannelCount) {
        channels_[channel].length =
            (value & kChannelLengthMask) << 2;
    }
}

void SoundUnit::writeSoundCnt(std::uint16_t value) noexcept {
    soundCnt_ = static_cast<std::uint16_t>(value & kSoundCntMask);
}

void SoundUnit::writeSoundBias(std::uint16_t value) noexcept {
    soundBias_ = static_cast<std::uint16_t>(value & kSoundBiasMask);
}

bool SoundUnit::channelBusy(unsigned channel) const noexcept {
    return channel < kChannelCount && channels_[channel].busy;
}

std::uint32_t SoundUnit::channelFifoLevel(unsigned channel) const noexcept {
    return channel < kChannelCount ? channels_[channel].fifoLevel : 0u;
}

void SoundUnit::tickMasterCycle() noexcept {
    ++masterPhase_;
    if ((masterPhase_ & 1u) == 0u) {
        advanceSoundClock();
    }
    if (masterPhase_ >= kMixIntervalCycles) {
        masterPhase_ = 0u;
        mixSample();
    }
}

void SoundUnit::advanceSoundClock() noexcept {
    if ((soundCnt_ & kMasterEnableBit) == 0u) {
        return;
    }

    for (unsigned index = 0u; index < kChannelCount; ++index) {
        Channel& ch = channels_[index];
        const unsigned type = channelType(ch);

        // Format 3 on channels 0-7 produces no output and does not run.
        if (type == 5u) {
            continue;
        }
        // PCM/ADPCM regions must be at least four words (16 bytes). Smaller
        // totals leave the busy bit set but produce no output.
        if (type < 3u && totalLength(ch) < 16u) {
            continue;
        }

        if (ch.keyOn) {
            startChannel(ch);
            ch.keyOn = false;
        }

        if (!ch.busy && !ch.ending) {
            continue;
        }

        ch.timerAccum += 1u;
        while (ch.timerAccum >= 0x10000u) {
            ch.timerAccum = ch.timer + (ch.timerAccum - 0x10000u);
            if (ch.ending) {
                // The one-shot last sample has finished its period.
                ch.currentSample = 0;
                ch.ending = false;
                break;
            }
            advanceSample(ch);
            if (!ch.busy) {
                break;
            }
        }
    }
}

void SoundUnit::startChannel(Channel& channel) noexcept {
    const unsigned type = channelType(channel);
    channel.timerAccum = channel.timer;
    channel.pos = (type >= 3u) ? -1 : -3;
    channel.noise = 0x7FFFu;
    channel.currentSample = 0;
    channel.adpcmVal = 0;
    channel.adpcmIndex = 0;
    channel.adpcmValLoop = 0;
    channel.adpcmIndexLoop = 0;
    channel.adpcmByte = 0u;
    channel.fifoReadPos = 0u;
    channel.fifoWritePos = 0u;
    channel.fifoReadOffset = 0u;
    channel.fifoLevel = 0u;

    // PCM/ADPCM preload two 16-byte bursts (32 bytes) on start. PSG/noise
    // channels do not use the sample FIFO or sound DMA.
    if (type < 3u) {
        bufferFifoData(channel);
        bufferFifoData(channel);
    }
}

void SoundUnit::bufferFifoData(Channel& channel) noexcept {
    const std::uint32_t total = totalLength(channel);
    if (channel.fifoReadOffset >= total) {
        const std::uint32_t repeat = repeatMode(channel);
        if ((repeat & 1u) != 0u) {
            channel.fifoReadOffset = channel.loopPos;
        } else if ((repeat & 2u) != 0u) {
            return;  // one-shot: no more data
        } else {
            return;  // manual mode: stop feeding; output zero after the end
        }
    }

    std::uint32_t burstLength = 16u;
    if (channel.fifoReadOffset + burstLength > total) {
        burstLength = total - channel.fifoReadOffset;
    }
    if (burstLength == 0u) {
        return;
    }

    ++refillBursts_;
    for (std::uint32_t i = 0u; i < burstLength; i += 4u) {
        std::uint32_t word = 0u;
        const std::uint32_t address = channel.sad + channel.fifoReadOffset;
        // Internal sound DMA cannot read the ARM7 BIOS region.
        if (address >= 0x00004000u && memoryRead_ != nullptr) {
            if (!memoryRead_(memoryContext_, address, word)) {
                word = 0u;
            }
        }
        for (std::uint32_t byte = 0u; byte < 4u; ++byte) {
            channel.fifo[(channel.fifoWritePos + byte) &
                         (kChannelFifoSize - 1u)] =
                static_cast<std::uint8_t>((word >> (byte * 8u)) & 0xFFu);
        }
        channel.fifoWritePos = (channel.fifoWritePos + 4u) &
                               (kChannelFifoSize - 1u);
        channel.fifoReadOffset += 4u;
    }
    channel.fifoLevel += burstLength;
}

bool SoundUnit::readFifoByte(Channel& channel, std::uint8_t& value) noexcept {
    if (channel.fifoLevel < 1u) {
        ++fifoUnderruns_;
        value = 0u;
        return false;
    }
    value = channel.fifo[channel.fifoReadPos & (kChannelFifoSize - 1u)];
    channel.fifoReadPos = (channel.fifoReadPos + 1u) & (kChannelFifoSize - 1u);
    --channel.fifoLevel;
    if (channel.fifoLevel <= kFifoRefillThreshold) {
        bufferFifoData(channel);
    }
    return true;
}

bool SoundUnit::readFifoHalf(Channel& channel, std::uint16_t& value) noexcept {
    if (channel.fifoLevel < 2u) {
        ++fifoUnderruns_;
        value = 0u;
        return false;
    }
    const std::uint8_t low = channel.fifo[channel.fifoReadPos &
                                           (kChannelFifoSize - 1u)];
    const std::uint8_t high = channel.fifo[(channel.fifoReadPos + 1u) &
                                            (kChannelFifoSize - 1u)];
    channel.fifoReadPos = (channel.fifoReadPos + 2u) & (kChannelFifoSize - 1u);
    channel.fifoLevel -= 2u;
    if (channel.fifoLevel <= kFifoRefillThreshold) {
        bufferFifoData(channel);
    }
    value = static_cast<std::uint16_t>(low) |
            (static_cast<std::uint16_t>(high) << 8);
    return true;
}

bool SoundUnit::readFifoWord(Channel& channel, std::uint32_t& value) noexcept {
    if (channel.fifoLevel < 4u) {
        ++fifoUnderruns_;
        value = 0u;
        return false;
    }
    std::uint32_t result = 0u;
    for (std::uint32_t i = 0u; i < 4u; ++i) {
        const std::uint8_t byte =
            channel.fifo[(channel.fifoReadPos + i) & (kChannelFifoSize - 1u)];
        result |= static_cast<std::uint32_t>(byte) << (i * 8u);
    }
    channel.fifoReadPos = (channel.fifoReadPos + 4u) & (kChannelFifoSize - 1u);
    channel.fifoLevel -= 4u;
    if (channel.fifoLevel <= kFifoRefillThreshold) {
        bufferFifoData(channel);
    }
    value = result;
    return true;
}

bool SoundUnit::isLastSample(const Channel& channel) const noexcept {
    const std::uint32_t total = totalLength(channel);
    switch (formatOf(channel)) {
    case Format::Pcm8:
        return channel.pos >= 0 &&
               static_cast<std::uint32_t>(channel.pos) + 1u == total;
    case Format::Pcm16:
        return channel.pos >= 0 &&
               (static_cast<std::uint32_t>(channel.pos) + 1u) * 2u == total;
    case Format::Adpcm:
        return channel.pos >= 0 &&
               (static_cast<std::uint32_t>(channel.pos >> 1) + 1u) == total &&
               (channel.pos & 1) == 1;
    case Format::Psg:
        break;
    }
    return false;
}

void SoundUnit::advanceSample(Channel& channel) noexcept {
    const unsigned type = channelType(channel);
    switch (type) {
    case 0u:
        nextPcm8(channel);
        break;
    case 1u:
        nextPcm16(channel);
        break;
    case 2u:
        nextAdpcm(channel);
        break;
    case 3u:
        nextPsg(channel);
        break;
    case 4u:
        nextNoise(channel);
        break;
    default:
        break;
    }

    // One-shot: the busy bit clears at the beginning of the last sample
    // period while the last sample is still output for one period (GBATEK).
    if (channel.busy && type < 3u && repeatMode(channel) == 2u &&
        isLastSample(channel)) {
        channel.busy = false;
        channel.ending = true;
    }
}

void SoundUnit::nextPcm8(Channel& channel) noexcept {
    ++channel.pos;
    if (channel.pos < 0) {
        return;
    }
    const std::uint32_t total = totalLength(channel);
    if (static_cast<std::uint32_t>(channel.pos) >= total) {
        const std::uint32_t repeat = repeatMode(channel);
        if ((repeat & 1u) != 0u) {
            channel.pos = static_cast<std::int32_t>(channel.loopPos);
        } else if ((repeat & 2u) != 0u) {
            channel.currentSample = 0;
            channel.busy = false;
            channel.ending = false;
            return;
        } else {
            // Manual mode: no refill and no output after the region. Stop
            // advancing the position so it cannot overflow over long runs.
            channel.currentSample = 0;
            channel.pos = static_cast<std::int32_t>(total);
            return;
        }
    }
    std::uint8_t raw = 0u;
    (void)readFifoByte(channel, raw);
    // Multiply rather than left-shifting a negative signed value (UB before
    // C++20). The result always fits in int16_t (-128 * 256 = -32768).
    channel.currentSample = static_cast<std::int16_t>(
        static_cast<std::int32_t>(static_cast<std::int8_t>(raw)) * 256);
}

void SoundUnit::nextPcm16(Channel& channel) noexcept {
    ++channel.pos;
    if (channel.pos < 0) {
        return;
    }
    const std::uint32_t total = totalLength(channel);
    if ((static_cast<std::uint32_t>(channel.pos) << 1) >= total) {
        const std::uint32_t repeat = repeatMode(channel);
        if ((repeat & 1u) != 0u) {
            channel.pos = static_cast<std::int32_t>(channel.loopPos >> 1);
        } else if ((repeat & 2u) != 0u) {
            channel.currentSample = 0;
            channel.busy = false;
            channel.ending = false;
            return;
        } else {
            channel.currentSample = 0;
            channel.pos = static_cast<std::int32_t>(total >> 1);
            return;
        }
    }
    std::uint16_t bits = 0u;
    if (!readFifoHalf(channel, bits)) {
        channel.currentSample = 0;
        return;
    }
    channel.currentSample = static_cast<std::int16_t>(bits);
}

void SoundUnit::nextAdpcm(Channel& channel) noexcept {
    ++channel.pos;
    if (channel.pos < 8) {
        if (channel.pos == 0) {
            std::uint32_t header = 0u;
            (void)readFifoWord(channel, header);
            channel.adpcmVal = static_cast<std::int32_t>(
                static_cast<std::int16_t>(header & 0xFFFFu));
            channel.adpcmIndex = static_cast<std::int32_t>((header >> 16) & 0x7Fu);
            if (channel.adpcmIndex > 88) {
                channel.adpcmIndex = 88;
            }
            channel.adpcmValLoop = channel.adpcmVal;
            channel.adpcmIndexLoop = channel.adpcmIndex;
        }
        return;
    }

    const std::uint32_t total = totalLength(channel);
    if ((static_cast<std::uint32_t>(channel.pos) >> 1) >= total) {
        const std::uint32_t repeat = repeatMode(channel);
        if ((repeat & 1u) != 0u) {
            channel.pos = static_cast<std::int32_t>(channel.loopPos << 1);
            channel.adpcmVal = channel.adpcmValLoop;
            channel.adpcmIndex = channel.adpcmIndexLoop;
            std::uint8_t byte = 0u;
            (void)readFifoByte(channel, byte);
            channel.adpcmByte = byte;
        } else if ((repeat & 2u) != 0u) {
            channel.currentSample = 0;
            channel.busy = false;
            channel.ending = false;
            return;
        } else {
            channel.currentSample = 0;
            channel.pos = static_cast<std::int32_t>(total << 1);
            return;
        }
        channel.currentSample = static_cast<std::int16_t>(channel.adpcmVal);
        return;
    }

    if ((channel.pos & 1) == 0) {
        std::uint8_t byte = 0u;
        (void)readFifoByte(channel, byte);
        channel.adpcmByte = byte;
    } else {
        channel.adpcmByte = static_cast<std::uint8_t>(channel.adpcmByte >> 4);
    }

    const std::uint32_t step =
        kAdpcmTable[static_cast<unsigned>(channel.adpcmIndex)];
    std::uint32_t diff = step >> 3;
    if ((channel.adpcmByte & 0x1u) != 0u) {
        diff += step >> 2;
    }
    if ((channel.adpcmByte & 0x2u) != 0u) {
        diff += step >> 1;
    }
    if ((channel.adpcmByte & 0x4u) != 0u) {
        diff += step;
    }
    if ((channel.adpcmByte & 0x8u) != 0u) {
        channel.adpcmVal -= static_cast<std::int32_t>(diff);
        if (channel.adpcmVal < -0x7FFF) {
            channel.adpcmVal = -0x7FFF;
        }
    } else {
        channel.adpcmVal += static_cast<std::int32_t>(diff);
        if (channel.adpcmVal > 0x7FFF) {
            channel.adpcmVal = 0x7FFF;
        }
    }

    channel.adpcmIndex += kAdpcmIndexTable[channel.adpcmByte & 0x7u];
    if (channel.adpcmIndex < 0) {
        channel.adpcmIndex = 0;
    } else if (channel.adpcmIndex > 88) {
        channel.adpcmIndex = 88;
    }

    if (static_cast<std::uint32_t>(channel.pos) == (channel.loopPos << 1)) {
        channel.adpcmValLoop = channel.adpcmVal;
        channel.adpcmIndexLoop = channel.adpcmIndex;
    }

    channel.currentSample = static_cast<std::int16_t>(channel.adpcmVal);
}

void SoundUnit::nextPsg(Channel& channel) noexcept {
    // The PSG position only selects a duty step; keep it wrapped in 0..7 so
    // long-running channels never overflow the signed counter.
    channel.pos = (channel.pos + 1) & 7;
    const unsigned duty = (channel.cnt >> 24) & 0x7u;
    channel.currentSample = kPsgTable[duty][static_cast<unsigned>(channel.pos)];
}

void SoundUnit::nextNoise(Channel& channel) noexcept {
    if ((channel.noise & 0x1u) != 0u) {
        channel.noise = static_cast<std::uint16_t>((channel.noise >> 1) ^ 0x6000u);
        channel.currentSample = -0x7FFF;
    } else {
        channel.noise = static_cast<std::uint16_t>(channel.noise >> 1);
        channel.currentSample = 0x7FFF;
    }
}

void SoundUnit::mixSample() noexcept {
    const bool enabled = (soundCnt_ & kMasterEnableBit) != 0u;

    std::int64_t leftMix = 0;
    std::int64_t rightMix = 0;
    std::int64_t rawChannel[4] = {0, 0, 0, 0};

    if (enabled) {
        for (unsigned index = 0u; index < kChannelCount; ++index) {
            const Channel& ch = channels_[index];
            const unsigned type = channelType(ch);
            if (type == 5u) {
                continue;
            }
            const unsigned volumeField = ch.cnt & 0x7Fu;
            const std::int64_t volume =
                (volumeField == 127u) ? 128 : static_cast<std::int64_t>(volumeField);
            const unsigned shift =
                kVolumeShiftTable[(ch.cnt >> 8) & 0x3u];
            const std::int64_t raw =
                static_cast<std::int64_t>(ch.currentSample) *
                static_cast<std::int64_t>(1u << shift) * volume;
            if (index < 4u) {
                rawChannel[index] = raw;
            }

            const unsigned panField = (ch.cnt >> 16) & 0x7Fu;
            const std::int64_t pan =
                (panField == 127u) ? 128 : static_cast<std::int64_t>(panField);

            // Channels 1 and 3 can be excluded from the mixers with SOUNDCNT
            // bits 12 and 13 (0 = included).
            if (index == 1u && (soundCnt_ & (1u << 12)) != 0u) {
                continue;
            }
            if (index == 3u && (soundCnt_ & (1u << 13)) != 0u) {
                continue;
            }

            leftMix += (raw * (128 - pan)) >> 10;
            rightMix += (raw * pan) >> 10;
        }
    }

    const unsigned leftSource = (soundCnt_ >> 8) & 0x3u;
    const unsigned rightSource = (soundCnt_ >> 10) & 0x3u;

    auto channelPan = [&](unsigned index, bool left) -> std::int64_t {
        const Channel& ch = channels_[index];
        const unsigned panField = (ch.cnt >> 16) & 0x7Fu;
        const std::int64_t pan =
            (panField == 127u) ? 128 : static_cast<std::int64_t>(panField);
        return left ? (rawChannel[index] * (128 - pan)) >> 10
                    : (rawChannel[index] * pan) >> 10;
    };

    std::int64_t selectedLeft = 0;
    switch (leftSource) {
    case 0u:
        selectedLeft = leftMix;
        break;
    case 1u:
        selectedLeft = channelPan(1u, true);
        break;
    case 2u:
        selectedLeft = channelPan(3u, true);
        break;
    default:
        selectedLeft = channelPan(1u, true) + channelPan(3u, true);
        break;
    }

    std::int64_t selectedRight = 0;
    switch (rightSource) {
    case 0u:
        selectedRight = rightMix;
        break;
    case 1u:
        selectedRight = channelPan(1u, false);
        break;
    case 2u:
        selectedRight = channelPan(3u, false);
        break;
    default:
        selectedRight = channelPan(1u, false) + channelPan(3u, false);
        break;
    }

    const unsigned masterField = soundCnt_ & 0x7Fu;
    const std::int64_t master =
        (masterField == 127u) ? 128 : static_cast<std::int64_t>(masterField);

    // Fixed-point pipeline per GBATEK: the mixer sum is 16.8; master volume
    // applies N/128/64 and drops the 8 fractional bits, yielding a signed
    // 10-bit DAC code. Then SOUNDBIAS is added and the result is clipped to
    // the unsigned 10-bit range 0..0x3FF. The output is presented as signed
    // PCM16 centred on the default bias 0x200 (one DAC code = 64 units).
    const std::int64_t signedLeft = (selectedLeft * master) >> 21;
    const std::int64_t signedRight = (selectedRight * master) >> 21;
    const std::int64_t bias = soundBias_;

    auto toOutput = [bias](std::int64_t signedCode) -> std::int16_t {
        std::int64_t code = signedCode + bias;
        if (code < 0) {
            code = 0;
        } else if (code > 0x3FF) {
            code = 0x3FF;
        }
        // Multiply rather than left-shifting a possibly negative signed value.
        return clampSample((code - 0x200) * 64);
    };

    StereoFrame frame;
    frame.left = toOutput(signedLeft);
    frame.right = toOutput(signedRight);

    ++samplesProduced_;
    if (sink_ != nullptr) {
        sink_->onAudioFrame(frame);
    }
}

}  // namespace duet::audio
