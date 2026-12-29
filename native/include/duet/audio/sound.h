#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace duet::audio {

// One stereo output sample, signed 16-bit, zero centred at the default
// SOUNDBIAS value 0x200.
struct StereoFrame {
    std::int16_t left = 0;
    std::int16_t right = 0;
};

// Receives output samples synchronously on the emulator thread. Implementations
// must not block and must not retain the frame data; a typical host adapter
// copies frames into a bounded ring buffer and plays them on another thread.
class AudioSink {
public:
    virtual ~AudioSink() = default;
    virtual void onAudioFrame(const StereoFrame& frame) = 0;
};

// Nintendo DS sound hardware (ARM7 I/O 0x04000400-0x04000507).
//
// Implements the 16 sound channels, each with independent 16-bit reload timer
// clocked at half the 33.513982 MHz master clock, PCM8/PCM16/IMA-ADPCM playback
// through a private 32-byte sample FIFO fed by 16-byte internal sound-DMA
// bursts, PSG square (channels 8-13) and noise (channels 14-15), the SOUNDCNT
// mixer/master/output routing and SOUNDBIAS output stage.
//
// Timing: Machine calls tickMasterCycle() once per 33.513982 MHz master cycle.
// Every second master cycle advances all channel timers by one 16.756991 MHz
// sound clock. Every 1024 master cycles one stereo sample is mixed and
// delivered. This is 33,513,982 / 1024 = 32,728.498... Hz, the bus-clocked
// mixer grid used by melonDS; the nominal 32,768 Hz figure in the manual is
// not an integer division of the master clock. No second scheduler, wall
// clock, or host sample-rate conversion lives in this component.
//
// "Direct Sound": native NDS mode has no GBA Direct Sound A/B registers or
// FIFO_A/FIFO_B ports (those exist only in GBA mode). The direct-from-memory
// sample channels are sound channels 0-15, each with the private FIFO and
// sound-DMA refill engine described above. Channels 0 and 1 are ordinary
// channels; channel 1 (and 3) additionally have direct output and mixer mute
// routing in SOUNDCNT. The internal sound-DMA fetch engine is not the ARM7
// general-purpose DMA controller and does not consume ARM7 DMA channels; it
// reads through the same ARM7 bus path supplied by attachMemory().
//
// Access policy: registers are ARM7-only (SystemBus rejects ARM9 accesses).
// Channel CNT is read/write with mask 0xFF7F837F and live busy bit 31.
// SAD/TMR/PNT/LEN are write-only (reads return zero). SOUNDCNT and SOUNDBIAS
// are read/write with masks 0xBF7F and 0x03FF. Capture units at
// 0x04000508-0x0400051F are not implemented in this milestone.
class SoundUnit {
public:
    static constexpr unsigned kChannelCount = 16u;
    static constexpr std::uint32_t kMasterClockHz = 33513982u;
    static constexpr std::uint32_t kSoundClockHz = kMasterClockHz / 2u;
    static constexpr std::uint32_t kMixIntervalCycles = 1024u;
    static constexpr std::uint32_t kNominalOutputRateHz = 32768u;

    static constexpr std::uint32_t kChannelBaseAddress = 0x04000400u;
    static constexpr std::uint32_t kChannelStride = 0x10u;
    static constexpr std::uint32_t kSoundCntAddress = 0x04000500u;
    static constexpr std::uint32_t kSoundBiasAddress = 0x04000504u;

    static constexpr std::uint32_t kChannelCntMask = 0xFF7F837Fu;
    static constexpr std::uint32_t kChannelSadMask = 0x07FFFFFCu;
    static constexpr std::uint32_t kChannelLengthMask = 0x003FFFFFu;  // 22 bits per GBATEK
    static constexpr std::uint16_t kSoundCntMask = 0xBF7Fu;
    static constexpr std::uint16_t kSoundBiasMask = 0x03FFu;
    static constexpr std::uint16_t kDefaultBias = 0x0200u;

    static constexpr std::uint32_t kChannelFifoSize = 32u;
    static constexpr std::uint32_t kFifoRefillThreshold = 16u;

    // Internal sound-DMA 32-bit ARM7 memory read. Returns true on a completed
    // bus read; the unit treats a rejected read as zero and reads below
    // 0x00004000 (ARM7 BIOS) as zero without calling the callback.
    using MemoryRead = bool (*)(void* context, std::uint32_t address,
                                std::uint32_t& value);

    SoundUnit() noexcept;
    SoundUnit(const SoundUnit&) = delete;
    SoundUnit& operator=(const SoundUnit&) = delete;
    SoundUnit(SoundUnit&&) = delete;
    SoundUnit& operator=(SoundUnit&&) = delete;

    // Clears all registers, channel/FIFO/timer/mixer state, phase and output
    // counters. Attached sink and memory reader are retained (matching the
    // frame sink convention). SOUNDBIAS is initialised to 0x200.
    void reset() noexcept;

    // Non-owning output sink, retained across reset().
    void setSink(AudioSink* sink) noexcept { sink_ = sink; }
    AudioSink* sink() const noexcept { return sink_; }

    // Non-owning ARM7 memory reader, retained across reset().
    void attachMemory(MemoryRead read, void* context) noexcept {
        memoryRead_ = read;
        memoryContext_ = context;
    }

    // Advances the sound hardware by exactly one master cycle.
    void tickMasterCycle() noexcept;

    // Channel register access (ARM7 only; the bus enforces ownership).
    std::uint32_t readChannelCnt(unsigned channel) const noexcept;
    void writeChannelCnt(unsigned channel, std::uint32_t value) noexcept;
    void writeChannelSad(unsigned channel, std::uint32_t value) noexcept;
    void writeChannelTimer(unsigned channel, std::uint16_t value) noexcept;
    void writeChannelLoop(unsigned channel, std::uint16_t value) noexcept;
    void writeChannelLength(unsigned channel, std::uint32_t value) noexcept;

    // Global registers.
    std::uint16_t readSoundCnt() const noexcept { return soundCnt_; }
    void writeSoundCnt(std::uint16_t value) noexcept;
    std::uint16_t readSoundBias() const noexcept { return soundBias_; }
    void writeSoundBias(std::uint16_t value) noexcept;

    // State and diagnostics.
    bool channelBusy(unsigned channel) const noexcept;
    std::uint32_t channelFifoLevel(unsigned channel) const noexcept;
    std::uint64_t samplesProduced() const noexcept { return samplesProduced_; }
    std::uint64_t refillBursts() const noexcept { return refillBursts_; }
    std::uint64_t fifoUnderruns() const noexcept { return fifoUnderruns_; }

private:
    enum class Format : std::uint8_t { Pcm8 = 0, Pcm16 = 1, Adpcm = 2, Psg = 3 };

    struct Channel {
        std::uint32_t cnt = 0u;          // control fields, bit 31 kept clear
        std::uint32_t sad = 0u;
        std::uint16_t timer = 0u;
        std::uint32_t loopPos = 0u;      // bytes
        std::uint32_t length = 0u;       // bytes

        bool busy = false;               // read-back bit 31
        bool keyOn = false;              // pending start edge
        bool ending = false;             // last one-shot sample is playing

        std::uint32_t timerAccum = 0u;
        std::int32_t pos = 0;            // bytes (PCM8), samples (PCM16), nibbles (ADPCM)
        std::int16_t currentSample = 0;

        std::uint16_t noise = 0x7FFFu;
        std::int32_t adpcmVal = 0;
        std::int32_t adpcmIndex = 0;
        std::int32_t adpcmValLoop = 0;
        std::int32_t adpcmIndexLoop = 0;
        std::uint8_t adpcmByte = 0u;

        std::array<std::uint8_t, kChannelFifoSize> fifo{};
        std::uint32_t fifoReadPos = 0u;
        std::uint32_t fifoWritePos = 0u;
        std::uint32_t fifoReadOffset = 0u;
        std::uint32_t fifoLevel = 0u;
    };

    Format formatOf(const Channel& channel) const noexcept;
    std::uint32_t totalLength(const Channel& channel) const noexcept;
    unsigned channelType(const Channel& channel) const noexcept;
    std::uint32_t repeatMode(const Channel& channel) const noexcept;

    void advanceSoundClock() noexcept;
    void startChannel(Channel& channel) noexcept;
    void bufferFifoData(Channel& channel) noexcept;
    bool readFifoByte(Channel& channel, std::uint8_t& value) noexcept;
    bool readFifoHalf(Channel& channel, std::uint16_t& value) noexcept;
    bool readFifoWord(Channel& channel, std::uint32_t& value) noexcept;
    void advanceSample(Channel& channel) noexcept;
    void nextPcm8(Channel& channel) noexcept;
    void nextPcm16(Channel& channel) noexcept;
    void nextAdpcm(Channel& channel) noexcept;
    void nextPsg(Channel& channel) noexcept;
    void nextNoise(Channel& channel) noexcept;
    bool isLastSample(const Channel& channel) const noexcept;

    void mixSample() noexcept;

    std::array<Channel, kChannelCount> channels_{};
    std::uint16_t soundCnt_ = 0u;
    std::uint16_t soundBias_ = kDefaultBias;
    std::uint32_t masterPhase_ = 0u;
    std::uint64_t samplesProduced_ = 0u;
    std::uint64_t refillBursts_ = 0u;
    std::uint64_t fifoUnderruns_ = 0u;

    AudioSink* sink_ = nullptr;
    MemoryRead memoryRead_ = nullptr;
    void* memoryContext_ = nullptr;
};

}  // namespace duet::audio
