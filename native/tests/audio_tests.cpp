#include "duet/audio/sound.h"

#include <cstdint>
#include <vector>

#include "test_support.h"

namespace {

using namespace duet::audio;

constexpr std::uint32_t kMemoryBase = 0x02000000u;

// 1 MiB byte memory backing the SoundUnit's internal sound-DMA read callback.
// Reads outside the window or unaligned reads fail, matching an unmapped bus.
struct FakeMemory {
    static constexpr std::uint32_t kSize = 0x00100000u;
    std::vector<std::uint8_t> bytes = std::vector<std::uint8_t>(kSize, 0u);
    std::uint64_t readCount = 0u;
    std::uint32_t lastAddress = 0u;

    static bool read(void* context, std::uint32_t address,
                     std::uint32_t& value) noexcept {
        FakeMemory* self = static_cast<FakeMemory*>(context);
        self->readCount++;
        self->lastAddress = address;
        if (address < kMemoryBase || address + 4u > kMemoryBase + kSize ||
            (address & 3u) != 0u) {
            return false;
        }
        const std::uint32_t offset = address - kMemoryBase;
        value = static_cast<std::uint32_t>(self->bytes[offset]) |
                (static_cast<std::uint32_t>(self->bytes[offset + 1u]) << 8) |
                (static_cast<std::uint32_t>(self->bytes[offset + 2u]) << 16) |
                (static_cast<std::uint32_t>(self->bytes[offset + 3u]) << 24);
        return true;
    }
};

// Always-succeeding reader used to prove the SoundUnit itself refuses reads
// below 0x00004000 without consulting the callback.
struct AnyMemory {
    static std::uint64_t calls;
    static bool read(void*, std::uint32_t, std::uint32_t& value) noexcept {
        ++calls;
        value = 0x70707070u;
        return true;
    }
};
std::uint64_t AnyMemory::calls = 0u;

struct RejectingMemory {
    static bool read(void*, std::uint32_t, std::uint32_t& value) noexcept {
        value = 0xFFFFFFFFu;
        return false;
    }
};

struct RecordingSink final : AudioSink {
    std::vector<StereoFrame> frames;
    void onAudioFrame(const StereoFrame& frame) override { frames.push_back(frame); }
};

// Master enabled, master volume 127 (treated as 128), mixer on both sides.
constexpr std::uint16_t kMasterMix = 0x807Fu;

constexpr std::uint32_t makeCnt(unsigned format, unsigned repeat, unsigned volume,
                                unsigned pan, unsigned divider, bool start,
                                unsigned duty = 0u) {
    return (static_cast<std::uint32_t>(volume) & 0x7Fu) |
           ((static_cast<std::uint32_t>(divider) & 0x3u) << 8) |
           ((static_cast<std::uint32_t>(pan) & 0x7Fu) << 16) |
           ((static_cast<std::uint32_t>(duty) & 0x7u) << 24) |
           ((static_cast<std::uint32_t>(repeat) & 0x3u) << 27) |
           ((static_cast<std::uint32_t>(format) & 0x3u) << 29) |
           (start ? (1u << 31) : 0u);
}

void runCycles(SoundUnit& sound, std::uint64_t cycles) {
    for (std::uint64_t i = 0u; i < cycles; ++i) {
        sound.tickMasterCycle();
    }
}

void runFrames(SoundUnit& sound, std::uint64_t frames) {
    runCycles(sound, frames * SoundUnit::kMixIntervalCycles);
}

// With TMR = 0xFE00 the channel timer overflows once per 512 sound clocks,
// i.e. once per mixer frame. Start happens on sound clock 1; the first
// overflow is on sound clock 512 (frame 1), so PCM/ADPCM dummy positions
// (-3) make the first PCM byte/sample audible on frame 3 and the first ADPCM
// nibble on frame 11.
constexpr std::uint16_t kPerFrameTimer = 0xFE00u;

void configurePcm8(SoundUnit& sound, unsigned channel, FakeMemory& memory,
                   std::uint32_t sad, unsigned loopWords, unsigned lengthWords,
                   unsigned repeat, unsigned volume = 127u, unsigned pan = 64u,
                   unsigned divider = 0u) {
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeChannelSad(channel, sad);
    sound.writeChannelTimer(channel, kPerFrameTimer);
    sound.writeChannelLoop(channel, static_cast<std::uint16_t>(loopWords));
    sound.writeChannelLength(channel, lengthWords);
    sound.writeChannelCnt(channel, makeCnt(0u, repeat, volume, pan, divider, true));
}

// Expected output for a signed 16-bit channel sample on the mixer path with
// channel volume 127, divider 0 (/1), pan 64 and master volume 127.
// The fixed-point pipeline floors sample/128 to a signed 10-bit DAC code and
// maps one code to 64 PCM16 units.
std::int16_t refMixed(std::int16_t sample) {
    const std::int32_t s = sample;
    const std::int32_t code = (s >= 0) ? (s / 128) : -(((-s) + 127) / 128);
    return static_cast<std::int16_t>(code * 64);
}

// ---------------------------------------------------------------------------
// Register behaviour and reset
// ---------------------------------------------------------------------------

void testAudioRegisterMasksAndReset() {
    SoundUnit sound;
    DUET_CHECK(sound.readSoundCnt() == 0u);
    DUET_CHECK(sound.readSoundBias() == SoundUnit::kDefaultBias);
    DUET_CHECK(SoundUnit::kDefaultBias == 0x0200u);
    DUET_CHECK(sound.samplesProduced() == 0u);
    DUET_CHECK(sound.refillBursts() == 0u);
    DUET_CHECK(sound.fifoUnderruns() == 0u);
    DUET_CHECK(sound.sink() == nullptr);
    for (unsigned channel = 0u; channel < SoundUnit::kChannelCount; ++channel) {
        DUET_CHECK(sound.readChannelCnt(channel) == 0u);
        DUET_CHECK(!sound.channelBusy(channel));
        DUET_CHECK(sound.channelFifoLevel(channel) == 0u);
    }

    // Channel CNT writable mask, with bit 31 reflecting live busy state.
    sound.writeChannelCnt(0u, 0xFFFFFFFFu);
    DUET_CHECK(sound.readChannelCnt(0u) == SoundUnit::kChannelCntMask);
    DUET_CHECK(SoundUnit::kChannelCntMask == 0xFF7F837Fu);
    DUET_CHECK(sound.channelBusy(0u));
    // Writing again with bit 31 still set must not restart or clear busy.
    sound.writeChannelCnt(0u, 0xFFFFFFFFu);
    DUET_CHECK(sound.channelBusy(0u));
    sound.writeChannelCnt(0u, 0u);
    DUET_CHECK(sound.readChannelCnt(0u) == 0u);
    DUET_CHECK(!sound.channelBusy(0u));

    // Bit 31 is read-only busy: writing control fields without it keeps the
    // channel stopped even when every other field is set.
    constexpr std::uint32_t kFieldsNoStart = 0x7F7F837Fu;
    sound.writeChannelCnt(3u, kFieldsNoStart);
    DUET_CHECK(!sound.channelBusy(3u));
    DUET_CHECK(sound.readChannelCnt(3u) == kFieldsNoStart);

    // Out-of-range channels are ignored and read as zero.
    sound.writeChannelCnt(16u, 0xFFFFFFFFu);
    sound.writeChannelSad(16u, 0x02000000u);
    sound.writeChannelTimer(16u, 0x1234u);
    sound.writeChannelLoop(16u, 0x1234u);
    sound.writeChannelLength(16u, 0x1234u);
    DUET_CHECK(sound.readChannelCnt(16u) == 0u);
    DUET_CHECK(!sound.channelBusy(16u));
    DUET_CHECK(sound.channelFifoLevel(16u) == 0u);

    // Global register masks.
    sound.writeSoundCnt(0xFFFFu);
    DUET_CHECK(sound.readSoundCnt() == 0xBF7Fu);
    DUET_CHECK(sound.readSoundCnt() == SoundUnit::kSoundCntMask);
    sound.writeSoundCnt(0x0000u);
    DUET_CHECK(sound.readSoundCnt() == 0u);

    sound.writeSoundBias(0xFFFFu);
    DUET_CHECK(sound.readSoundBias() == 0x03FFu);
    DUET_CHECK(sound.readSoundBias() == SoundUnit::kSoundBiasMask);
    sound.writeSoundBias(0u);
    DUET_CHECK(sound.readSoundBias() == 0u);

    // reset() restores registers, phase and counters, and clears playback.
    RecordingSink sink;
    sound.setSink(&sink);
    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 64u; ++i) {
        memory.bytes[i] = 0x10u;
    }
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeSoundCnt(kMasterMix);
    sound.writeChannelSad(0u, kMemoryBase);
    sound.writeChannelTimer(0u, kPerFrameTimer);
    sound.writeChannelLength(0u, 4u);
    sound.writeChannelCnt(0u, makeCnt(0u, 1u, 127u, 64u, 0u, true));
    runFrames(sound, 3u);
    DUET_CHECK(sound.channelBusy(0u));
    DUET_CHECK(sound.channelFifoLevel(0u) > 0u);
    DUET_CHECK(sound.refillBursts() > 0u);
    DUET_CHECK(sound.samplesProduced() == 3u);
    DUET_CHECK(sink.frames.size() == 3u);

    sound.reset();
    DUET_CHECK(sound.readSoundCnt() == 0u);
    DUET_CHECK(sound.readSoundBias() == 0x0200u);
    DUET_CHECK(!sound.channelBusy(0u));
    DUET_CHECK(sound.readChannelCnt(0u) == 0u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 0u);
    DUET_CHECK(sound.samplesProduced() == 0u);
    DUET_CHECK(sound.refillBursts() == 0u);
    DUET_CHECK(sound.fifoUnderruns() == 0u);
    // Sink survives reset.
    DUET_CHECK(sound.sink() == &sink);

    // Phase restarts: the first sample after reset arrives at cycle 1024.
    const std::size_t before = sink.frames.size();
    runCycles(sound, 1023u);
    DUET_CHECK(sink.frames.size() == before);
    runCycles(sound, 1u);
    DUET_CHECK(sink.frames.size() == before + 1u);
    DUET_CHECK(sound.samplesProduced() == 1u);

    // The attached memory reader also survives reset.
    const std::uint64_t readsBefore = memory.readCount;
    sound.writeSoundCnt(kMasterMix);
    sound.writeChannelSad(1u, kMemoryBase);
    sound.writeChannelTimer(1u, kPerFrameTimer);
    sound.writeChannelLength(1u, 4u);
    sound.writeChannelCnt(1u, makeCnt(0u, 2u, 127u, 64u, 0u, true));
    runFrames(sound, 1u);
    DUET_CHECK(memory.readCount > readsBefore);
}

void testAudioSinkDeliveryAndCounters() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);
    DUET_CHECK(sound.sink() == &sink);

    // Master disabled: frames are still produced at the fixed grid and carry
    // the BIAS-centred silence value.
    runCycles(sound, 1023u);
    DUET_CHECK(sink.frames.empty());
    DUET_CHECK(sound.samplesProduced() == 0u);
    runCycles(sound, 1u);
    DUET_CHECK(sink.frames.size() == 1u);
    DUET_CHECK(sound.samplesProduced() == 1u);
    DUET_CHECK(sink.frames[0].left == 0);
    DUET_CHECK(sink.frames[0].right == 0);

    runFrames(sound, 511u);
    DUET_CHECK(sink.frames.size() == 512u);
    DUET_CHECK(sound.samplesProduced() == 512u);

    // One display frame is 560190 master cycles: floor(560190 / 1024) = 547
    // samples with 182 cycles left over, which carry into the next frame.
    runCycles(sound, 560190u - 512u * 1024u);
    DUET_CHECK(sink.frames.size() == 560190u / 1024u);
    DUET_CHECK(sound.samplesProduced() == 560190u / 1024u);

    sound.setSink(nullptr);
    DUET_CHECK(sound.sink() == nullptr);
    const std::size_t captured = sink.frames.size();
    runFrames(sound, 4u);
    DUET_CHECK(sink.frames.size() == captured);
    DUET_CHECK(sound.samplesProduced() == 560190u / 1024u + 4u);
}

// ---------------------------------------------------------------------------
// PCM8 and PCM16
// ---------------------------------------------------------------------------

void testPcm8OneShotTimingAndDummyDelay() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        memory.bytes[0x20u + i] =
            (i == 15u) ? 0xFFu : static_cast<std::uint8_t>(i + 1u);
    }

    sound.writeSoundCnt(kMasterMix);
    // 4 words = 16 bytes, one-shot, SAD written unaligned to test masking.
    configurePcm8(sound, 0u, memory, kMemoryBase + 0x23u, 0u, 4u, 2u);

    // Start is lazy: busy reads set immediately, while the first burst fetch
    // and channel state initialisation happen on the next sound clock.
    DUET_CHECK(sound.channelBusy(0u));
    DUET_CHECK(sound.refillBursts() == 0u);
    runCycles(sound, 1u);
    DUET_CHECK(sound.refillBursts() == 0u);
    runCycles(sound, 1u);  // sound clock 1: start, one 16-byte burst
    DUET_CHECK(sound.refillBursts() == 1u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 16u);
    // SAD low bits are masked: the burst read from the word-aligned address.
    DUET_CHECK(memory.lastAddress == kMemoryBase + 0x20u + 12u);

    // Frames 1 and 2 lie inside the PCM8 dummy delay and output zero.
    runFrames(sound, 2u);
    DUET_CHECK(sink.frames.size() == 2u);
    DUET_CHECK(sink.frames[0].left == 0 && sink.frames[0].right == 0);
    DUET_CHECK(sink.frames[1].left == 0 && sink.frames[1].right == 0);

    // Frames 3..17 play bytes 0..14.
    for (std::uint32_t i = 0u; i < 15u; ++i) {
        runFrames(sound, 1u);
        const std::int16_t expected = refMixed(
            static_cast<std::int16_t>(static_cast<std::int8_t>(i + 1u)) * 256);
        DUET_CHECK(sink.frames.back().left == expected);
        DUET_CHECK(sink.frames.back().right == expected);
        DUET_CHECK(sound.channelBusy(0u));
    }

    // Frame 18: last sample (0xFF = -256). Busy clears at the beginning of the
    // last sample period, while the last sample still plays for one period.
    runFrames(sound, 1u);
    DUET_CHECK(!sound.channelBusy(0u));
    DUET_CHECK(sink.frames.back().left == refMixed(-256));
    DUET_CHECK(sink.frames.back().right == refMixed(-256));

    // Frame 19: the last sample period has ended; output drops to silence.
    runFrames(sound, 1u);
    DUET_CHECK(sink.frames.back().left == 0);
    DUET_CHECK(sink.frames.back().right == 0);
    DUET_CHECK(sound.readChannelCnt(0u) ==
               makeCnt(0u, 2u, 127u, 64u, 0u, false));

    // No further FIFO activity once a one-shot channel has ended.
    const std::uint64_t bursts = sound.refillBursts();
    runFrames(sound, 8u);
    DUET_CHECK(sound.refillBursts() == bursts);
    for (std::size_t i = sink.frames.size() - 8u; i < sink.frames.size(); ++i) {
        DUET_CHECK(sink.frames[i].left == 0);
        DUET_CHECK(sink.frames[i].right == 0);
    }
}

void testPcm8LoopAndRepeatModes() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 24u; ++i) {
        memory.bytes[i] = static_cast<std::uint8_t>(i + 1u);  // 1..24
    }
    auto expectByte = [&](std::uint32_t byteIndex) {
        const std::int16_t sample = static_cast<std::int16_t>(byteIndex + 1u) * 256;
        const std::int16_t expected = refMixed(sample);
        DUET_CHECK(sink.frames.back().left == expected);
        DUET_CHECK(sink.frames.back().right == expected);
    };

    // Loop mode 1: PNT = 2 words (8 bytes), LEN = 4 words (16 bytes), total
    // 24 bytes; playback wraps to byte 8 after byte 23.
    sound.writeSoundCnt(kMasterMix);
    configurePcm8(sound, 0u, memory, kMemoryBase, 2u, 4u, 1u);
    runFrames(sound, 2u);  // dummy delay
    for (std::uint32_t i = 0u; i < 24u; ++i) {
        runFrames(sound, 1u);
        expectByte(i);
        DUET_CHECK(sound.channelBusy(0u));
    }
    for (std::uint32_t i = 8u; i < 24u; ++i) {
        runFrames(sound, 1u);
        expectByte(i);
    }
    runFrames(sound, 1u);
    expectByte(8u);
    DUET_CHECK(sound.channelBusy(0u));
    DUET_CHECK(sound.fifoUnderruns() == 0u);

    // Repeat field 3 also loops because bit 0 is the loop enable.
    sound.reset();
    sound.setSink(&sink);
    sink.frames.clear();
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeSoundCnt(kMasterMix);
    configurePcm8(sound, 0u, memory, kMemoryBase, 0u, 4u, 3u);
    runFrames(sound, 2u);
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        runFrames(sound, 1u);
        expectByte(i);
    }
    runFrames(sound, 1u);
    expectByte(0u);  // wrapped
    DUET_CHECK(sound.channelBusy(0u));

    // Repeat field 0 (manual) stops feeding after the region; the implemented
    // behaviour holds silence and keeps the busy bit set.
    sound.reset();
    sound.setSink(&sink);
    sink.frames.clear();
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeSoundCnt(kMasterMix);
    configurePcm8(sound, 0u, memory, kMemoryBase, 0u, 4u, 0u);
    runFrames(sound, 2u);
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        runFrames(sound, 1u);
        expectByte(i);
    }
    runFrames(sound, 1u);
    DUET_CHECK(sink.frames.back().left == 0);
    DUET_CHECK(sink.frames.back().right == 0);
    DUET_CHECK(sound.channelBusy(0u));
}

void testPcm16PrefixLoopAndByteOrder() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    FakeMemory memory;
    // Samples 0..3 (bytes 0..7) are the one-time prefix, samples 4..11
    // (bytes 8..23) are the loop region. Stored little-endian.
    const std::int16_t samples[12] = {
        0x0100, -0x0100, 0x7F00, -0x7F00, 0x0002, 0x0004,
        -0x0002, 0x1234, -0x1234, 0x0400, -0x0400, 0x0080,
    };
    for (std::uint32_t i = 0u; i < 12u; ++i) {
        const std::uint16_t bits = static_cast<std::uint16_t>(samples[i]);
        memory.bytes[i * 2u] = static_cast<std::uint8_t>(bits & 0xFFu);
        memory.bytes[i * 2u + 1u] = static_cast<std::uint8_t>(bits >> 8);
    }

    sound.writeSoundCnt(kMasterMix);
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeChannelSad(0u, kMemoryBase);
    sound.writeChannelTimer(0u, kPerFrameTimer);
    sound.writeChannelLoop(0u, 2u);   // 8 bytes
    sound.writeChannelLength(0u, 4u); // 16 bytes, total 24 bytes
    sound.writeChannelCnt(0u, makeCnt(1u, 1u, 127u, 64u, 0u, true));

    runFrames(sound, 2u);  // start + PCM16 dummy delay
    DUET_CHECK(sink.frames.back().left == 0);

    for (std::uint32_t i = 0u; i < 12u; ++i) {
        runFrames(sound, 1u);
        const std::int16_t expected = refMixed(samples[i]);
        DUET_CHECK(sink.frames.back().left == expected);
        DUET_CHECK(sink.frames.back().right == expected);
    }
    // Wrap to the loop region (sample 4), not sample 0.
    for (std::uint32_t i = 4u; i < 12u; ++i) {
        runFrames(sound, 1u);
        const std::int16_t expected = refMixed(samples[i]);
        DUET_CHECK(sink.frames.back().left == expected);
        DUET_CHECK(sink.frames.back().right == expected);
    }
    DUET_CHECK(sound.channelBusy(0u));
    DUET_CHECK(sound.fifoUnderruns() == 0u);
}

// ---------------------------------------------------------------------------
// FIFO and sound-DMA refill engine
// ---------------------------------------------------------------------------

void testFifoRefillBurstsBiosRuleAndRejectedReads() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 64u; ++i) {
        memory.bytes[i] = static_cast<std::uint8_t>((i % 60u) + 1u);
    }

    // 16 words = 64 bytes, one-shot. Start prefetches two 16-byte bursts.
    sound.writeSoundCnt(kMasterMix);
    configurePcm8(sound, 0u, memory, kMemoryBase, 0u, 16u, 2u);
    runCycles(sound, 2u);
    DUET_CHECK(sound.refillBursts() == 2u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 32u);
    DUET_CHECK(memory.readCount == 8u);  // 2 bursts x 4 words

    // Byte reads start on frame 3. After 16 byte reads (frame 18) the level
    // reaches 16 and one 16-byte burst is appended (level 32, bursts 3).
    runFrames(sound, 16u);  // frames 1..16: 14 reads, level 18
    DUET_CHECK(sound.refillBursts() == 2u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 18u);
    runFrames(sound, 2u);   // frames 17..18: reads 15, 16 -> refill
    DUET_CHECK(sound.refillBursts() == 3u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 32u);

    // 16 more reads (frame 34) trigger the fourth and final burst.
    runFrames(sound, 14u);  // frames 19..32: level 18
    DUET_CHECK(sound.refillBursts() == 3u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 18u);
    runFrames(sound, 2u);   // frames 33..34: read 32 -> refill
    DUET_CHECK(sound.refillBursts() == 4u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 32u);

    // Reads 33..48 (frame 50) hit the end of the region: the one-shot refill
    // request returns without fetching, leaving level 16.
    runFrames(sound, 16u);  // frames 35..50
    DUET_CHECK(sound.refillBursts() == 4u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 16u);

    // The last 16 bytes are consumed by frame 66; the channel ends at the last
    // sample and no further burst or underrun occurs.
    runFrames(sound, 16u);  // frames 51..66
    DUET_CHECK(sound.channelFifoLevel(0u) == 0u);
    DUET_CHECK(sound.refillBursts() == 4u);
    DUET_CHECK(sound.fifoUnderruns() == 0u);
    DUET_CHECK(!sound.channelBusy(0u));
    runFrames(sound, 20u);
    DUET_CHECK(sound.refillBursts() == 4u);
    DUET_CHECK(sound.fifoUnderruns() == 0u);

    // A loop region never underruns across many wraps.
    sound.reset();
    sound.setSink(&sink);
    sink.frames.clear();
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeSoundCnt(kMasterMix);
    configurePcm8(sound, 0u, memory, kMemoryBase, 1u, 4u, 1u);  // 20 bytes total
    runFrames(sound, 200u);
    DUET_CHECK(sound.fifoUnderruns() == 0u);
    DUET_CHECK(sound.refillBursts() > 10u);

    // Reads below 0x00004000 (ARM7 BIOS) do not reach the callback and read
    // as zero: the FIFO fills with zeros so the one-shot channel still plays
    // and ends normally without underruns.
    AnyMemory::calls = 0u;
    SoundUnit biosSound;
    RecordingSink biosSink;
    biosSound.setSink(&biosSink);
    biosSound.attachMemory(&AnyMemory::read, nullptr);
    biosSound.writeSoundCnt(kMasterMix);
    biosSound.writeChannelSad(0u, 0x00002000u);
    biosSound.writeChannelTimer(0u, kPerFrameTimer);
    biosSound.writeChannelLength(0u, 4u);
    biosSound.writeChannelCnt(0u, makeCnt(0u, 2u, 127u, 64u, 0u, true));
    runFrames(biosSound, 1u);
    DUET_CHECK(AnyMemory::calls == 0u);
    DUET_CHECK(biosSound.refillBursts() == 1u);
    for (std::uint32_t i = 0u; i < 20u; ++i) {
        runFrames(biosSound, 1u);
    }
    DUET_CHECK(biosSound.fifoUnderruns() == 0u);
    DUET_CHECK(biosSound.refillBursts() == 1u);
    DUET_CHECK(!biosSound.channelBusy(0u));
    for (std::size_t i = 0u; i < biosSink.frames.size(); ++i) {
        DUET_CHECK(biosSink.frames[i].left == 0);
        DUET_CHECK(biosSink.frames[i].right == 0);
    }

    // A callback that rejects a read contributes zeroes, not the callback's
    // output value.
    SoundUnit rejectSound;
    RecordingSink rejectSink;
    rejectSound.setSink(&rejectSink);
    rejectSound.attachMemory(&RejectingMemory::read, nullptr);
    rejectSound.writeSoundCnt(kMasterMix);
    rejectSound.writeChannelSad(0u, kMemoryBase);
    rejectSound.writeChannelTimer(0u, kPerFrameTimer);
    rejectSound.writeChannelLength(0u, 4u);
    rejectSound.writeChannelCnt(0u, makeCnt(0u, 2u, 127u, 64u, 0u, true));
    runFrames(rejectSound, 20u);
    DUET_CHECK(rejectSound.refillBursts() == 1u);
    DUET_CHECK(rejectSound.fifoUnderruns() == 0u);
    DUET_CHECK(!rejectSound.channelBusy(0u));
    for (const StereoFrame& frame : rejectSink.frames) {
        DUET_CHECK(frame.left == 0);
        DUET_CHECK(frame.right == 0);
    }
}

void testFifoUnderrunDeterminism() {
    // A loop with LEN = 0 words and PNT = 4 words gives total length 16 bytes
    // (so playback starts) but a zero-length loop region: the initial 16-byte
    // prefetch plays, then every subsequent read underruns deterministically.
    auto run = [](std::uint32_t frames, std::vector<StereoFrame>& out,
                  std::uint64_t& bursts, std::uint64_t& underruns) {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        for (std::uint32_t i = 0u; i < 16u; ++i) {
            memory.bytes[i] = static_cast<std::uint8_t>(i + 1u);
        }
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(kMasterMix);
        configurePcm8(sound, 0u, memory, kMemoryBase, 4u, 0u, 1u);
        runFrames(sound, frames);
        out = sink.frames;
        bursts = sound.refillBursts();
        underruns = sound.fifoUnderruns();
    };

    std::vector<StereoFrame> framesA;
    std::vector<StereoFrame> framesB;
    std::uint64_t burstsA = 0u, burstsB = 0u, underA = 0u, underB = 0u;
    run(40u, framesA, burstsA, underA);
    run(40u, framesB, burstsB, underB);

    DUET_CHECK(framesA.size() == 40u);
    DUET_CHECK(framesA.size() == framesB.size());
    for (std::size_t i = 0u; i < framesA.size(); ++i) {
        DUET_CHECK(framesA[i].left == framesB[i].left);
        DUET_CHECK(framesA[i].right == framesB[i].right);
    }
    DUET_CHECK(burstsA == 1u);
    DUET_CHECK(burstsA == burstsB);
    // Frames 3..18 play the 16 prefetched bytes; frames 19..40 (22 frames)
    // each read an empty FIFO once.
    DUET_CHECK(underA == 22u);
    DUET_CHECK(underA == underB);
    for (std::uint32_t i = 18u; i < 40u; ++i) {
        DUET_CHECK(framesA[i].left == 0);
        DUET_CHECK(framesA[i].right == 0);
    }
}

void testFifoAtomicHalfwordReadAndThreshold() {
    // PCM16 consumes 2 bytes per sample; loop start 1 word (4 bytes), length
    // 5 words (20 bytes), total 24 bytes => 12 samples. Start prefetches
    // 16 + 8 = 24 bytes (level 24, bursts 2). Each halfword read lowers the
    // level by 2; the 4th read (sample index 3, frame 6) takes it to 16 and
    // triggers a 16-byte loop refill from byte 4 (level 32, bursts 3).
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);
    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 24u; ++i) {
        memory.bytes[i] = static_cast<std::uint8_t>(i + 1u);
    }
    sound.writeSoundCnt(kMasterMix);
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeChannelSad(0u, kMemoryBase);
    sound.writeChannelTimer(0u, kPerFrameTimer);
    sound.writeChannelLoop(0u, 1u);   // 4-byte loop point
    sound.writeChannelLength(0u, 5u); // 20 bytes
    sound.writeChannelCnt(0u, makeCnt(1u, 1u, 127u, 64u, 0u, true));

    runCycles(sound, 2u);
    DUET_CHECK(sound.refillBursts() == 2u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 24u);

    runFrames(sound, 5u);  // frames 1..5: dummy (2) + samples 0..2 (3 reads)
    DUET_CHECK(sound.refillBursts() == 2u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 18u);
    runFrames(sound, 1u);  // frame 6: sample 3, level 18 -> 16 -> refill +16
    DUET_CHECK(sound.refillBursts() == 3u);
    DUET_CHECK(sound.channelFifoLevel(0u) == 32u);
    DUET_CHECK(sound.fifoUnderruns() == 0u);
}

// ---------------------------------------------------------------------------
// ADPCM
// ---------------------------------------------------------------------------

void testAdpcmHeaderDelayAndDecode() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    // 16-byte region: header word (initial sample 0x4000, index 40 -> step
    // 0x0151 = 337; bytes 00 40 28 00), then nibbles 4, 0, 7, 0 in bytes 4-5
    // (low nibble first).
    //   nibble 4: diff = 42 + 337 = 379 -> sample 16763, index 42
    //   nibble 0: step 0x198 = 408, diff = 51 -> sample 16814, index 41
    //   nibble 7: sign bit clear (+), step 0x173 = 371,
    //             diff = 46+92+185+371 = 694 -> sample 17508, index 49
    //   nibble 0: step 0x31C = 796, diff = 99 -> sample 17607, index 48
    FakeMemory memory;
    memory.bytes[0] = 0x00u;
    memory.bytes[1] = 0x40u;
    memory.bytes[2] = 0x28u;
    memory.bytes[3] = 0x00u;
    memory.bytes[4] = 0x04u;
    memory.bytes[5] = 0x07u;

    sound.writeSoundCnt(kMasterMix);
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeChannelSad(0u, kMemoryBase);
    sound.writeChannelTimer(0u, kPerFrameTimer);
    sound.writeChannelLoop(0u, 0u);
    sound.writeChannelLength(0u, 4u);  // 16 bytes
    sound.writeChannelCnt(0u, makeCnt(2u, 2u, 127u, 64u, 0u, true));

    runCycles(sound, 2u);
    DUET_CHECK(sound.refillBursts() == 1u);  // one-shot, 16 bytes
    DUET_CHECK(sound.channelFifoLevel(0u) == 16u);

    std::vector<std::int16_t> lefts;
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        runFrames(sound, 1u);
        lefts.push_back(sink.frames.back().left);
    }
    // Frames 1..10 are the ADPCM startup delay; the first nibble is decoded
    // on the 11th tick (frame 11).
    for (std::uint32_t i = 0u; i < 10u; ++i) {
        DUET_CHECK(lefts[i] == 0);
    }
    DUET_CHECK(lefts[10] == refMixed(16763));
    DUET_CHECK(lefts[11] == refMixed(16814));
    DUET_CHECK(lefts[12] == refMixed(17508));
    DUET_CHECK(lefts[13] == refMixed(17607));
    DUET_CHECK(sound.channelBusy(0u));

    // 24 nibbles at positions 8..31: the last nibble is decoded on frame
    // 11 + 23 = 34, where busy clears; frame 35 drops to silence.
    runFrames(sound, 34u - 16u);
    DUET_CHECK(!sound.channelBusy(0u));
    runFrames(sound, 1u);
    DUET_CHECK(sink.frames.back().left == 0);
    DUET_CHECK(sink.frames.back().right == 0);
    DUET_CHECK(sound.fifoUnderruns() == 0u);
}

void testAdpcmLoopRestoresSnapshot() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    // Header: initial 0x4000, index 40 (step 337). Loop region starts at
    // 1 word (4 bytes): nibble 0 of byte 4 is decoded at pos 8 and its result
    // (sample 16763, index 42) becomes the loop snapshot at frame 11.
    FakeMemory memory;
    memory.bytes[1] = 0x40u;
    memory.bytes[2] = 0x28u;
    memory.bytes[4] = 0x04u;  // low nibble 4, high nibble 0

    sound.writeSoundCnt(kMasterMix);
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeChannelSad(0u, kMemoryBase);
    sound.writeChannelTimer(0u, kPerFrameTimer);
    sound.writeChannelLoop(0u, 1u);    // 4 bytes
    sound.writeChannelLength(0u, 4u);  // 16 bytes, total 20
    sound.writeChannelCnt(0u, makeCnt(2u, 1u, 127u, 64u, 0u, true));

    std::vector<std::int16_t> outputs;
    for (std::uint32_t i = 0u; i < 50u; ++i) {
        runFrames(sound, 1u);
        outputs.push_back(sink.frames.back().left);
    }
    DUET_CHECK(sound.channelBusy(0u));
    DUET_CHECK(sound.fifoUnderruns() == 0u);

    // 32 nibbles (16 bytes) at positions 8..39: frame 11 + 31 = 42 is the
    // last live nibble; frame 43 wraps and outputs the restored snapshot
    // (16763) once without decoding, skipping the low nibble; frame 44 then
    // decodes the high nibble of byte 4 (0) from the restored index 42:
    // step 408, diff 51 -> 16814 (matches the documented melonDS-compatible
    // loop behaviour).
    DUET_CHECK(outputs[10] == refMixed(16763));
    DUET_CHECK(outputs[42] == refMixed(16763));  // snapshot restored at wrap
    DUET_CHECK(outputs[43] == refMixed(16814));  // high nibble decoded
}

// ---------------------------------------------------------------------------
// PSG square and noise
// ---------------------------------------------------------------------------

void testPsgDutySequencesAndNoise() {
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);

    const std::int16_t pos = refMixed(0x7FFF);
    const std::int16_t neg = refMixed(static_cast<std::int16_t>(-0x7FFF));
    DUET_CHECK(pos == 16320);
    DUET_CHECK(neg == -16384);

    // Channel 8, format 3 => PSG square. Duty 0 = 12.5% high (7 low, 1 high),
    // and the table starts low. With TMR=0xFE00 the PSG sample advances on
    // every frame, including the start frame.
    sound.writeSoundCnt(kMasterMix);
    sound.writeChannelTimer(8u, kPerFrameTimer);
    sound.writeChannelCnt(8u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 0u));

    runFrames(sound, 1u);  // frame 1: table[0] = low
    DUET_CHECK(sink.frames.back().left == neg);
    DUET_CHECK(sink.frames.back().right == neg);

    std::vector<std::int16_t> pattern;
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        runFrames(sound, 1u);
        pattern.push_back(sink.frames.back().left);
    }
    bool sawPositive = false;
    bool sawNegative = false;
    std::uint32_t highCount = 0u;
    for (std::int16_t value : pattern) {
        DUET_CHECK(value == pos || value == neg);
        if (value == pos) {
            sawPositive = true;
            ++highCount;
        } else {
            sawNegative = true;
        }
    }
    DUET_CHECK(sawPositive);
    DUET_CHECK(sawNegative);
    DUET_CHECK(highCount == 2u);  // 16 frames = two 8-sample duty cycles

    // Duty 6 = 87.5% high (1 low, 7 high): count highs over 16 frames.
    sound.reset();
    sound.setSink(&sink);
    sink.frames.clear();
    sound.writeSoundCnt(kMasterMix);
    sound.writeChannelTimer(8u, kPerFrameTimer);
    sound.writeChannelCnt(8u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 6u));
    runFrames(sound, 16u);
    std::uint32_t high6 = 0u;
    for (const StereoFrame& frame : sink.frames) {
        DUET_CHECK(frame.left == pos || frame.left == neg);
        if (frame.left == pos) {
            ++high6;
        }
    }
    DUET_CHECK(high6 == 14u);

    // Duty 7 = 100% high: constant positive DC while running.
    sound.reset();
    sound.setSink(&sink);
    sink.frames.clear();
    sound.writeSoundCnt(kMasterMix);
    sound.writeChannelTimer(8u, kPerFrameTimer);
    sound.writeChannelCnt(8u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 7u));
    runFrames(sound, 10u);
    for (const StereoFrame& frame : sink.frames) {
        DUET_CHECK(frame.left == pos);
        DUET_CHECK(frame.right == pos);
    }

    // Stopping clears busy and silences the channel.
    sound.writeChannelCnt(8u, makeCnt(3u, 0u, 127u, 64u, 0u, false, 7u));
    DUET_CHECK(!sound.channelBusy(8u));
    runFrames(sound, 1u);
    DUET_CHECK(sink.frames.back().left == 0);
    DUET_CHECK(sink.frames.back().right == 0);

    // Channels 0-7 with format 3 are silent and do not run: busy stays set as
    // written, no FIFO bursts, no output.
    SoundUnit silent;
    RecordingSink silentSink;
    silent.setSink(&silentSink);
    silent.writeSoundCnt(kMasterMix);
    silent.writeChannelTimer(0u, kPerFrameTimer);
    silent.writeChannelCnt(0u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 0u));
    runFrames(silent, 20u);
    DUET_CHECK(silent.refillBursts() == 0u);
    for (const StereoFrame& frame : silentSink.frames) {
        DUET_CHECK(frame.left == 0);
        DUET_CHECK(frame.right == 0);
    }

    // Noise on channel 14, format 3: deterministic LFSR, starts negative,
    // produces both signs and never uses the sample FIFO.
    SoundUnit noise;
    RecordingSink noiseSink;
    noise.setSink(&noiseSink);
    noise.writeSoundCnt(kMasterMix);
    noise.writeChannelTimer(14u, kPerFrameTimer);
    noise.writeChannelCnt(14u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 0u));
    runFrames(noise, 1u);
    DUET_CHECK(noiseSink.frames.back().left == neg);
    std::uint32_t noiseHigh = 0u;
    std::uint32_t noiseLow = 0u;
    for (std::uint32_t i = 0u; i < 64u; ++i) {
        runFrames(noise, 1u);
        const std::int16_t value = noiseSink.frames.back().left;
        DUET_CHECK(value == pos || value == neg);
        if (value == pos) {
            ++noiseHigh;
        } else {
            ++noiseLow;
        }
    }
    DUET_CHECK(noiseHigh > 0u);
    DUET_CHECK(noiseLow > 0u);
    DUET_CHECK(noise.channelBusy(14u));
    DUET_CHECK(noise.refillBursts() == 0u);

    // Channel 13 is the last PSG square channel (channels 8-13), so it
    // follows the duty table with the same duty 0 pattern; noise starts on
    // channels 14-15.
    SoundUnit ch13;
    RecordingSink ch13Sink;
    ch13.setSink(&ch13Sink);
    ch13.writeSoundCnt(kMasterMix);
    ch13.writeChannelTimer(13u, kPerFrameTimer);
    ch13.writeChannelCnt(13u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 0u));
    runFrames(ch13, 8u);
    std::uint32_t ch13High = 0u;
    for (const StereoFrame& frame : ch13Sink.frames) {
        if (frame.left == pos) {
            ++ch13High;
        }
    }
    DUET_CHECK(ch13High == 1u);
    DUET_CHECK(ch13.refillBursts() == 0u);
}

// ---------------------------------------------------------------------------
// Volume, divider, pan, mixer, output stage
// ---------------------------------------------------------------------------

void testVolumeDividerPanAndMasterScaling() {
    auto makeConstantChannel = [](SoundUnit& sound, FakeMemory& memory,
                                  unsigned volume, unsigned divider,
                                  unsigned pan, unsigned master) {
        for (std::uint32_t i = 0u; i < 16u; ++i) {
            memory.bytes[i] = 0x10u;  // PCM8 sample 0x1000 = 4096
        }
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(static_cast<std::uint16_t>(0x8000u | (master & 0x7Fu)));
        sound.writeChannelSad(0u, kMemoryBase);
        sound.writeChannelTimer(0u, kPerFrameTimer);
        sound.writeChannelLength(0u, 4u);
        sound.writeChannelCnt(0u, makeCnt(0u, 1u, volume, pan, divider, true));
    };

    // Reference: volume 127 (->128), divider 0 (/1), pan 64, master 127.
    // sample 4096 -> raw = 4096*16*128; left = raw/16; code = 32 -> 2048.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        makeConstantChannel(sound, memory, 127u, 0u, 64u, 127u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 2048);
        DUET_CHECK(sink.frames.back().right == 2048);
    }

    // Volume is linear; field 127 is promoted to 128, so 126 gives 31.5
    // floored to code 31 (1984) rather than 127/126 of 2048.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        makeConstantChannel(sound, memory, 64u, 0u, 64u, 127u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 1024);

        sound.reset();
        sound.setSink(&sink);
        sink.frames.clear();
        makeConstantChannel(sound, memory, 126u, 0u, 64u, 127u);
        runFrames(sound, 3u);
        const std::int16_t v126 = sink.frames.back().left;
        sound.reset();
        sound.setSink(&sink);
        sink.frames.clear();
        makeConstantChannel(sound, memory, 127u, 0u, 64u, 127u);
        runFrames(sound, 3u);
        const std::int16_t v127 = sink.frames.back().left;
        DUET_CHECK(v126 == 1984);
        DUET_CHECK(v127 == 2048);
    }

    // Divider table: /1 (0), /2 (1), /4 (2), /16 (3).
    {
        const std::int16_t expected[4] = {2048, 1024, 512, 128};
        for (unsigned divider = 0u; divider < 4u; ++divider) {
            SoundUnit sound;
            RecordingSink sink;
            sound.setSink(&sink);
            FakeMemory memory;
            makeConstantChannel(sound, memory, 127u, divider, 64u, 127u);
            runFrames(sound, 3u);
            DUET_CHECK(sink.frames.back().left == expected[divider]);
            DUET_CHECK(sink.frames.back().right == expected[divider]);
        }
    }

    // Master volume scales linearly; field 127 is promoted to 128.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        makeConstantChannel(sound, memory, 127u, 0u, 64u, 64u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 1024);
        DUET_CHECK(sink.frames.back().right == 1024);
    }
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        makeConstantChannel(sound, memory, 127u, 0u, 64u, 126u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 1984);
    }

    // Panning: pan 0 = hard left, pan 127 = treated as 128 = hard right,
    // pan 32 = 1/4 right and 3/4 left.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        makeConstantChannel(sound, memory, 127u, 0u, 0u, 127u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 4096);
        DUET_CHECK(sink.frames.back().right == 0);

        sound.reset();
        sound.setSink(&sink);
        sink.frames.clear();
        makeConstantChannel(sound, memory, 127u, 0u, 127u, 127u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 0);
        DUET_CHECK(sink.frames.back().right == 4096);

        sound.reset();
        sound.setSink(&sink);
        sink.frames.clear();
        makeConstantChannel(sound, memory, 127u, 0u, 32u, 127u);
        runFrames(sound, 3u);
        DUET_CHECK(sink.frames.back().left == 3072);   // 3/4 of 4096
        DUET_CHECK(sink.frames.back().right == 1024);  // 1/4 of 4096
    }

    // Master enable gates channel clocks and the mixer, but frames are still
    // delivered (BIAS-centred silence).
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        for (std::uint32_t i = 0u; i < 16u; ++i) {
            memory.bytes[i] = 0x10u;
        }
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(0x807Fu & ~0x8000u);  // disabled
        sound.writeChannelSad(0u, kMemoryBase);
        sound.writeChannelTimer(0u, kPerFrameTimer);
        sound.writeChannelLength(0u, 4u);
        sound.writeChannelCnt(0u, makeCnt(0u, 1u, 127u, 64u, 0u, true));
        runFrames(sound, 10u);
        DUET_CHECK(sound.refillBursts() == 0u);  // channel never started
        DUET_CHECK(sound.channelBusy(0u));       // busy bit stays as written
        DUET_CHECK(sink.frames.size() == 10u);
        for (const StereoFrame& frame : sink.frames) {
            DUET_CHECK(frame.left == 0);
            DUET_CHECK(frame.right == 0);
        }
        // Enabling the master starts the pending channel on the next clock.
        sound.writeSoundCnt(0x807Fu);
        runFrames(sound, 3u);
        DUET_CHECK(sound.refillBursts() == 2u);  // loop mode: 16 + 16 bytes
        DUET_CHECK(sink.frames.back().left != 0);
    }

    // SOUNDBIAS shifts the 10-bit code before the 0..0x3FF clip; the default
    // 0x200 centres silence at signed zero.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        makeConstantChannel(sound, memory, 127u, 0u, 64u, 127u);
        sound.writeSoundBias(0x0000u);
        runFrames(sound, 3u);
        // code = 32 + 0 -> (32 - 512) << 6 = -30720.
        DUET_CHECK(sink.frames.back().left == -30720);
        DUET_CHECK(sink.frames.back().right == -30720);
        sound.writeSoundBias(0x03FFu);
        runFrames(sound, 1u);
        // code = 32 + 1023 = 1055 clipped to 1023 -> 511 << 6 = 32704.
        DUET_CHECK(sink.frames.back().left == 32704);
        DUET_CHECK(sink.frames.back().right == 32704);
    }
}

void testMixerSumClippingAndDirectOutput() {
    // Two full-scale positive PCM16 channels sum before the master stage:
    // combined code 511 (not 2 x 255 = 510), output 32704.
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);
    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        memory.bytes[i * 2u] = 0xFFu;
        memory.bytes[i * 2u + 1u] = 0x7Fu;  // +0x7FFF
    }
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeSoundCnt(kMasterMix);
    for (unsigned channel = 0u; channel < 2u; ++channel) {
        sound.writeChannelSad(channel, kMemoryBase);
        sound.writeChannelTimer(channel, kPerFrameTimer);
        sound.writeChannelLength(channel, 8u);  // 32 bytes
        sound.writeChannelCnt(channel, makeCnt(1u, 1u, 127u, 64u, 0u, true));
    }
    runFrames(sound, 3u);
    DUET_CHECK(sink.frames.back().left == 32704);
    DUET_CHECK(sink.frames.back().right == 32704);

    // Negative full-scale (-32768) with BIAS 0 clips at DAC code 0 ->
    // PCM16 -32768.
    {
        SoundUnit neg;
        RecordingSink negSink;
        neg.setSink(&negSink);
        FakeMemory negMemory;
        for (std::uint32_t i = 0u; i < 16u; ++i) {
            negMemory.bytes[i * 2u] = 0x00u;
            negMemory.bytes[i * 2u + 1u] = 0x80u;  // -32768
        }
        neg.attachMemory(&FakeMemory::read, &negMemory);
        neg.writeSoundBias(0x0000u);
        neg.writeSoundCnt(kMasterMix);
        neg.writeChannelSad(0u, kMemoryBase);
        neg.writeChannelTimer(0u, kPerFrameTimer);
        neg.writeChannelLength(0u, 8u);
        neg.writeChannelCnt(0u, makeCnt(1u, 1u, 127u, 64u, 0u, true));
        runFrames(neg, 3u);
        DUET_CHECK(negSink.frames.back().left == -32768);
        DUET_CHECK(negSink.frames.back().right == -32768);
    }

    // Direct channel routing: SOUNDCNT bits 8-9 (left) and 10-11 (right).
    // ch0 = +0x7FFF, ch1 = -0x7FFF, ch3 = +0x7FFF.
    auto setupDirect = [](SoundUnit& unit, RecordingSink& out, FakeMemory& mem) {
        unit.setSink(&out);
        for (std::uint32_t i = 0u; i < 16u; ++i) {
            mem.bytes[i * 2u] = 0xFFu;
            mem.bytes[i * 2u + 1u] = 0x7Fu;       // +0x7FFF at 0..31
            mem.bytes[32u + i * 2u] = 0x01u;
            mem.bytes[32u + i * 2u + 1u] = 0x80u;  // -0x7FFF at 32..63
        }
        unit.attachMemory(&FakeMemory::read, &mem);
        unit.writeSoundCnt(kMasterMix);
        const unsigned channels[3] = {0u, 1u, 3u};
        const std::uint32_t addresses[3] = {
            kMemoryBase, kMemoryBase + 32u, kMemoryBase};
        for (unsigned i = 0u; i < 3u; ++i) {
            const unsigned ch = channels[i];
            unit.writeChannelSad(ch, addresses[i]);
            unit.writeChannelTimer(ch, kPerFrameTimer);
            unit.writeChannelLength(ch, 8u);
            unit.writeChannelCnt(ch, makeCnt(1u, 1u, 127u, 64u, 0u, true));
        }
        runFrames(unit, 3u);
    };

    {
        SoundUnit unit;
        RecordingSink out;
        FakeMemory mem;
        setupDirect(unit, out, mem);
        // Both sides from channel 1 (negative).
        unit.writeSoundCnt(static_cast<std::uint16_t>(0x8000u | 127u |
                                                       (1u << 8) | (1u << 10)));
        runFrames(unit, 1u);
        DUET_CHECK(out.frames.back().left == refMixed(-32767));
        DUET_CHECK(out.frames.back().right == refMixed(-32767));
    }
    {
        SoundUnit unit;
        RecordingSink out;
        FakeMemory mem;
        setupDirect(unit, out, mem);
        // Left = channel 3 (+), right = ch1 + ch3 (- + + = 0).
        unit.writeSoundCnt(static_cast<std::uint16_t>(0x8000u | 127u |
                                                       (2u << 8) | (3u << 10)));
        runFrames(unit, 1u);
        DUET_CHECK(out.frames.back().left == refMixed(32767));
        DUET_CHECK(out.frames.back().right == 0);
    }
    {
        SoundUnit unit;
        RecordingSink out;
        FakeMemory mem;
        setupDirect(unit, out, mem);
        // Mixer exclusion bits 12 (ch1) and 13 (ch3): the mixer sum contains
        // only channel 0 (+full-scale).
        unit.writeSoundCnt(static_cast<std::uint16_t>(kMasterMix |
                                                       (1u << 12) | (1u << 13)));
        runFrames(unit, 1u);
        DUET_CHECK(out.frames.back().left == refMixed(32767));
        DUET_CHECK(out.frames.back().right == refMixed(32767));
    }
}

// ---------------------------------------------------------------------------
// Timer-driven playback and scheduler determinism
// ---------------------------------------------------------------------------

void testTimerDrivenMultiSamplePerTick() {
    // Timer reload 0xFFFF gives a period of one sound clock. Each sound clock
    // is two master cycles, so all 16 PCM8 samples (including the dummy
    // positions) are consumed within the first 40 master cycles, long before
    // the first mixer frame at cycle 1024. The channel is silent and finished
    // by frame 1.
    SoundUnit sound;
    RecordingSink sink;
    sound.setSink(&sink);
    FakeMemory memory;
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        memory.bytes[i] = 0x7Fu;
    }
    sound.attachMemory(&FakeMemory::read, &memory);
    sound.writeSoundCnt(kMasterMix);
    sound.writeChannelSad(0u, kMemoryBase);
    sound.writeChannelTimer(0u, 0xFFFFu);
    sound.writeChannelLength(0u, 4u);
    sound.writeChannelCnt(0u, makeCnt(0u, 2u, 127u, 64u, 0u, true));
    runFrames(sound, 1u);
    DUET_CHECK(!sound.channelBusy(0u));
    DUET_CHECK(sink.frames[0].left == 0);
    DUET_CHECK(sink.frames[0].right == 0);
    DUET_CHECK(sound.refillBursts() == 1u);

    // Timer reload 0x0000 gives the longest period, 65536 sound clocks =
    // 131072 master cycles = 128 mixer frames per advance. With the 3-position
    // PCM8 dummy delay the first byte is audible on frame 384, the second on
    // frame 512.
    SoundUnit slow;
    RecordingSink slowSink;
    slow.setSink(&slowSink);
    FakeMemory slowMemory;
    for (std::uint32_t i = 0u; i < 16u; ++i) {
        slowMemory.bytes[i] = static_cast<std::uint8_t>(1u + i);
    }
    slow.attachMemory(&FakeMemory::read, &slowMemory);
    slow.writeSoundCnt(kMasterMix);
    slow.writeChannelSad(0u, kMemoryBase);
    slow.writeChannelTimer(0u, 0x0000u);
    slow.writeChannelLength(0u, 4u);
    slow.writeChannelCnt(0u, makeCnt(0u, 1u, 127u, 64u, 0u, true));

    runFrames(slow, 383u);
    DUET_CHECK(slowSink.frames.size() == 383u);
    DUET_CHECK(slowSink.frames.back().left == 0);
    runFrames(slow, 1u);  // frame 384
    DUET_CHECK(slowSink.frames.back().left == refMixed(256));
    DUET_CHECK(slowSink.frames.back().right == refMixed(256));
    runFrames(slow, 127u);  // frames 385..511 hold the first sample
    DUET_CHECK(slowSink.frames.back().left == refMixed(256));
    runFrames(slow, 1u);  // frame 512
    DUET_CHECK(slowSink.frames.back().left == refMixed(512));
    DUET_CHECK(slowSink.frames.back().right == refMixed(512));
    DUET_CHECK(slow.channelBusy(0u));
}

void testSchedulerChunkDeterminism() {
    auto run = [](const std::vector<std::uint64_t>& chunks,
                  std::vector<StereoFrame>& out, std::uint64_t& bursts,
                  std::uint64_t& underruns, std::uint64_t& produced) {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        for (std::uint32_t i = 0u; i < 64u; ++i) {
            memory.bytes[i] = static_cast<std::uint8_t>(i + 1u);
        }
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(kMasterMix);
        sound.writeChannelSad(0u, kMemoryBase);
        sound.writeChannelTimer(0u, kPerFrameTimer);
        sound.writeChannelLoop(0u, 1u);
        sound.writeChannelLength(0u, 8u);
        sound.writeChannelCnt(0u, makeCnt(0u, 1u, 127u, 64u, 0u, true));
        sound.writeChannelSad(1u, kMemoryBase);
        sound.writeChannelTimer(1u, kPerFrameTimer);
        sound.writeChannelLength(1u, 4u);
        sound.writeChannelCnt(1u, makeCnt(1u, 1u, 100u, 32u, 1u, true));
        sound.writeChannelTimer(8u, 0xFC00u);
        sound.writeChannelCnt(8u, makeCnt(3u, 0u, 127u, 64u, 0u, true, 3u));
        for (std::uint64_t chunk : chunks) {
            runCycles(sound, chunk);
        }
        out = sink.frames;
        bursts = sound.refillBursts();
        underruns = sound.fifoUnderruns();
        produced = sound.samplesProduced();
    };

    // One display frame (560190 master cycles) split three ways.
    const std::vector<std::uint64_t> chunksA = {560190u};
    std::vector<std::uint64_t> chunksB;
    for (std::uint32_t i = 0u; i < 560190u; i += 1024u) {
        chunksB.push_back((560190u - i < 1024u) ? (560190u - i) : 1024u);
    }
    std::vector<std::uint64_t> chunksC;
    std::uint32_t remaining = 560190u;
    const std::uint32_t pattern[5] = {1u, 7u, 512u, 1023u, 2049u};
    unsigned p = 0u;
    while (remaining > 0u) {
        const std::uint32_t next =
            (remaining < pattern[p % 5u]) ? remaining : pattern[p % 5u];
        chunksC.push_back(next);
        remaining -= next;
        ++p;
    }

    std::vector<StereoFrame> framesA, framesB, framesC;
    std::uint64_t burstsA = 0u, burstsB = 0u, burstsC = 0u;
    std::uint64_t underA = 0u, underB = 0u, underC = 0u;
    std::uint64_t producedA = 0u, producedB = 0u, producedC = 0u;
    run(chunksA, framesA, burstsA, underA, producedA);
    run(chunksB, framesB, burstsB, underB, producedB);
    run(chunksC, framesC, burstsC, underC, producedC);

    DUET_CHECK(producedA == 560190u / 1024u);
    DUET_CHECK(producedA == producedB);
    DUET_CHECK(producedA == producedC);
    DUET_CHECK(framesA.size() == 547u);
    DUET_CHECK(framesB.size() == framesA.size());
    DUET_CHECK(framesC.size() == framesA.size());
    DUET_CHECK(burstsA == burstsB);
    DUET_CHECK(burstsA == burstsC);
    DUET_CHECK(underA == underB);
    DUET_CHECK(underA == underC);
    for (std::size_t i = 0u; i < framesA.size(); ++i) {
        DUET_CHECK(framesA[i].left == framesB[i].left);
        DUET_CHECK(framesA[i].left == framesC[i].left);
        DUET_CHECK(framesA[i].right == framesB[i].right);
        DUET_CHECK(framesA[i].right == framesC[i].right);
    }

    bool sawNonZero = false;
    for (const StereoFrame& frame : framesA) {
        if (frame.left != 0 || frame.right != 0) {
            sawNonZero = true;
            break;
        }
    }
    DUET_CHECK(sawNonZero);

    // Splitting across a sample boundary must not change the first frames
    // either: compare an uninterrupted 8-frame run with 1-cycle stepping.
    std::vector<StereoFrame> stepFrames, wholeFrames;
    std::uint64_t b1 = 0u, b2 = 0u, u1 = 0u, u2 = 0u, p1 = 0u, p2 = 0u;
    std::vector<std::uint64_t> ones(8u * 1024u, 1u);
    run(ones, stepFrames, b1, u1, p1);
    run(std::vector<std::uint64_t>{8u * 1024u}, wholeFrames, b2, u2, p2);
    DUET_CHECK(stepFrames.size() == wholeFrames.size());
    DUET_CHECK(b1 == b2 && u1 == u2 && p1 == p2);
    for (std::size_t i = 0u; i < stepFrames.size(); ++i) {
        DUET_CHECK(stepFrames[i].left == wholeFrames[i].left);
        DUET_CHECK(stepFrames[i].right == wholeFrames[i].right);
    }
}

void testRemainingEdgeCases() {
    // 22-bit SOUNDnLEN word mask: bit 21 must be retained (8,388,608 bytes),
    // unlike a 21-bit mask which would leave a zero-length region and no
    // start preload bursts.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(kMasterMix);
        sound.writeChannelSad(0u, kMemoryBase);
        sound.writeChannelTimer(0u, kPerFrameTimer);
        sound.writeChannelLoop(0u, 0u);
        sound.writeChannelLength(0u, 0x00200000u);
        sound.writeChannelCnt(0u, makeCnt(0u, 1u, 127u, 64u, 0u, true));
        runFrames(sound, 1u);
        DUET_CHECK(SoundUnit::kChannelLengthMask == 0x003FFFFFu);
        DUET_CHECK(sound.refillBursts() == 2u);
        DUET_CHECK(sound.channelFifoLevel(0u) == 32u);
    }

    // Non-default SOUNDBIAS still shifts and clips while master enable bit 15
    // is clear: channels stay silent, but the output stage keeps running.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        sound.writeSoundBias(0x0000u);
        runFrames(sound, 1u);
        DUET_CHECK(sound.readSoundCnt() == 0u);
        DUET_CHECK(sink.frames.back().left == -32768);
        DUET_CHECK(sink.frames.back().right == -32768);
        sound.writeSoundBias(0x03FFu);
        runFrames(sound, 1u);
        DUET_CHECK(sink.frames.back().left == 32704);
        DUET_CHECK(sink.frames.back().right == 32704);
    }

    // PCM16 one-shot: 16 bytes = 8 samples. Frames 1-2 are dummy periods,
    // samples 1-7 play on frames 3-9, and the last sample plays on frame 10
    // after the busy bit has already cleared at the start of its period.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        for (std::uint32_t i = 0u; i < 8u; ++i) {
            memory.bytes[i * 2u] = 0x00u;
            memory.bytes[i * 2u + 1u] = static_cast<std::uint8_t>(i + 1u);
        }
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(kMasterMix);
        sound.writeChannelSad(0u, kMemoryBase);
        sound.writeChannelTimer(0u, kPerFrameTimer);
        sound.writeChannelLength(0u, 4u);
        sound.writeChannelCnt(0u, makeCnt(1u, 2u, 127u, 64u, 0u, true));
        runFrames(sound, 9u);
        DUET_CHECK(sink.frames.size() == 9u);
        DUET_CHECK(sink.frames[8].left == refMixed(static_cast<std::int16_t>(0x0700)));
        DUET_CHECK(sink.frames[8].right == refMixed(static_cast<std::int16_t>(0x0700)));
        DUET_CHECK(sound.channelBusy(0u));
        runFrames(sound, 1u);
        DUET_CHECK(sink.frames[9].left == refMixed(static_cast<std::int16_t>(0x0800)));
        DUET_CHECK(sink.frames[9].right == refMixed(static_cast<std::int16_t>(0x0800)));
        DUET_CHECK(!sound.channelBusy(0u));
        runFrames(sound, 1u);
        DUET_CHECK(sink.frames[10].left == 0);
        DUET_CHECK(sink.frames[10].right == 0);
    }

    // Direct channel 1/3 output ignores the mixer mute bits and applies each
    // channel's own non-centre pan value.
    {
        SoundUnit unit;
        RecordingSink out;
        FakeMemory mem;
        // ch0 = +0x7FFF, ch1 = -0x7FFF, ch3 = +0x7FFF.
        for (std::uint32_t i = 0u; i < 16u; ++i) {
            mem.bytes[i * 2u] = 0xFFu;
            mem.bytes[i * 2u + 1u] = 0x7Fu;
            mem.bytes[32u + i * 2u] = 0x01u;
            mem.bytes[32u + i * 2u + 1u] = 0x80u;
        }
        unit.setSink(&out);
        unit.attachMemory(&FakeMemory::read, &mem);
        unit.writeSoundCnt(kMasterMix);
        const unsigned channels[3] = {0u, 1u, 3u};
        const std::uint32_t addresses[3] = {
            kMemoryBase, kMemoryBase + 32u, kMemoryBase};
        const unsigned pans[3] = {64u, 32u, 96u};
        for (unsigned i = 0u; i < 3u; ++i) {
            const unsigned ch = channels[i];
            unit.writeChannelSad(ch, addresses[i]);
            unit.writeChannelTimer(ch, kPerFrameTimer);
            unit.writeChannelLength(ch, 8u);
            unit.writeChannelCnt(
                ch, makeCnt(1u, 1u, 127u, pans[i], 0u, true));
        }
        runFrames(unit, 3u);
        auto expectedDirect = [](std::int16_t sample, unsigned pan,
                                 bool left) -> std::int16_t {
            const std::int64_t raw =
                static_cast<std::int64_t>(sample) * 16 * 128;
            const std::int64_t p = static_cast<std::int64_t>(pan);
            const std::int64_t side = left ? (raw * (128 - p)) >> 10
                                           : (raw * p) >> 10;
            const std::int64_t code = (side * 128) >> 21;
            return static_cast<std::int16_t>(code * 64);
        };
        // Left source = channel 1 only, right source = channel 3 only, with
        // both mixer mute bits set (direct output bypasses them).
        unit.writeSoundCnt(static_cast<std::uint16_t>(
            0x8000u | 127u | (1u << 8) | (2u << 10) | (1u << 12) |
            (1u << 13)));
        runFrames(unit, 1u);
        DUET_CHECK(out.frames.back().left ==
                   expectedDirect(static_cast<std::int16_t>(-32767), 32u, true));
        DUET_CHECK(out.frames.back().right ==
                   expectedDirect(static_cast<std::int16_t>(32767), 96u, false));
    }

    // ADPCM consumes its header word from the FIFO at frame 3 (position 0)
    // while still outputting silence; a 16-byte one-shot region was preloaded
    // with one 16-byte burst, so the level drops to 12 with no underrun.
    {
        SoundUnit sound;
        RecordingSink sink;
        sound.setSink(&sink);
        FakeMemory memory;
        memory.bytes[0] = 0x00u;
        memory.bytes[1] = 0x10u;  // initial sample 0x1000
        memory.bytes[2] = 0x00u;  // index 0
        memory.bytes[3] = 0x00u;
        sound.attachMemory(&FakeMemory::read, &memory);
        sound.writeSoundCnt(kMasterMix);
        sound.writeChannelSad(0u, kMemoryBase);
        sound.writeChannelTimer(0u, kPerFrameTimer);
        sound.writeChannelLength(0u, 4u);
        sound.writeChannelCnt(0u, makeCnt(2u, 2u, 127u, 64u, 0u, true));
        runFrames(sound, 2u);
        DUET_CHECK(sound.channelFifoLevel(0u) == 16u);
        DUET_CHECK(sound.refillBursts() == 1u);
        runFrames(sound, 1u);
        DUET_CHECK(sound.channelFifoLevel(0u) == 12u);
        DUET_CHECK(sound.fifoUnderruns() == 0u);
        DUET_CHECK(sink.frames.back().left == 0);
        DUET_CHECK(sink.frames.back().right == 0);
    }
}

}  // namespace

int main() {
    testAudioRegisterMasksAndReset();
    testAudioSinkDeliveryAndCounters();
    testPcm8OneShotTimingAndDummyDelay();
    testPcm8LoopAndRepeatModes();
    testPcm16PrefixLoopAndByteOrder();
    testFifoRefillBurstsBiosRuleAndRejectedReads();
    testFifoUnderrunDeterminism();
    testFifoAtomicHalfwordReadAndThreshold();
    testAdpcmHeaderDelayAndDecode();
    testAdpcmLoopRestoresSnapshot();
    testPsgDutySequencesAndNoise();
    testVolumeDividerPanAndMasterScaling();
    testMixerSumClippingAndDirectOutput();
    testTimerDrivenMultiSamplePerTick();
    testSchedulerChunkDeterminism();
    testRemainingEdgeCases();

    std::printf("duet_audio_tests: %d checks, %d failures\n",
                duet::test::checks, duet::test::failures);
    return duet::test::failures == 0 ? 0 : 1;
}
