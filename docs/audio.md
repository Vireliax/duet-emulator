# Sound hardware (Milestone 8)

This document describes the platform-neutral DS sound layer added by Milestone 8: the 16 sound channels, their private sample FIFOs and internal sound-DMA refill, PSG square/noise generators, the mixer/output stage, timing inside the existing master clock, and the Android playback adapter. It is a focused hardware model, not a claim of full Nintendo DS audio compatibility; supported and deferred features, and the places where behavior is implementation-defined, are listed below.

## Boundaries and libraries

- `duet_audio` is a static library built from `sound.cpp`. It has no Android, JNI, OS, or system-layer dependencies.
- `duet::audio::SoundUnit` owns the 16 channels, FIFO/timer/mixer state, and output stage. It advances only through `tickMasterCycle()`, so it has no thread, wall clock, or scheduler of its own.
- Output is delivered through the `duet::audio::AudioSink` interface: `onAudioFrame(const StereoFrame&)` is called synchronously on the emulation thread with signed 16-bit left/right samples. Sinks must not block or retain the frame data.
- `Machine` owns a `SoundUnit`, attaches an ARM7 bus reader for sample fetches, advances it once per master cycle, and exposes `audio()`, `setAudioSink()`, and `audioSink()`. No second timing scheduler exists.
- The Android adapter (`native/src/jni.cpp` and `MainActivity.kt`) is the only Android-specific audio code. It pushes samples into a fixed lock-free ring on the emulation thread and plays them through `AudioTrack` on a separate thread.

## "Direct Sound" terminology

The Milestone 8 request refers to "both Direct Sound channels" with FIFO buffering, timer selection, volume control, and DMA refill requests. On native Nintendo DS hardware there are no GBA Direct Sound A/B control registers, no `FIFO_A`/`FIFO_B` ports at `0x040000A0`/`0x040000A4`, and no DMA1/DMA2 sound-FIFO mode; those exist only in GBA mode.

In DS mode, direct-from-memory sample playback is performed by the 16 sound channels at `0x04000400-0x040004FF`. Each channel has its own 16-bit timer and a private 32-byte sample FIFO that is refilled in 16-byte bursts by an internal sound-DMA engine. Channels 0 and 1 are ordinary channels; channel 1 (and channel 3) also have direct-output and mixer-mute routing in `SOUNDCNT`. That is what Duet implements:

- Channels 0-15 all support PCM8, PCM16, and IMA-ADPCM from memory, each with independent timer, volume, panning, looping, repeat mode, and FIFO.
- The internal sound-DMA engine reads 32-bit words through the attached ARM7 memory-read callback. It is not the ARM7 general-purpose DMA controller, does not use ARM7 DMA channels, and does not contend with M6 DMA scheduling. It sees the same ARM7 address space and access rules (for example, rejected reads become zero and addresses below `0x00004000` return zero without a bus read).
- There are no separate GBA-mode Direct Sound registers to implement, and none are emulated.

## Register map

All sound registers are ARM7-only; `SystemBus` rejects ARM9 accesses and unsupported widths without changing state.

| Address | Register | Access |
|---|---|---|
| `0x04000400 + n*0x10` | `SOUNDnCNT` (`n` = 0-15) | ARM7 read/write, 8/16/32-bit partial accesses; writable mask `0xFF7F837F`; bit 31 reads live busy state |
| `+0x04` | `SOUNDnSAD` | ARM7 32-bit write-only; mask `0x07FFFFFC` (word-aligned ARM7 address) |
| `+0x08` | `SOUNDnTMR` | ARM7 16-bit write-only; timer reload value |
| `+0x0A` | `SOUNDnPNT` | ARM7 16-bit write-only; loop position in words (stored as bytes, `<< 2`) |
| `+0x0C` | `SOUNDnLEN` | ARM7 32-bit write-only; length in words, 22-bit mask `0x003FFFFF` (stored as bytes) |
| `0x04000500` | `SOUNDCNT` | ARM7 read/write, 8-bit at `+0`/`+1`, 16-bit, and 32-bit (low 16 bits); mask `0xBF7F` |
| `0x04000504` | `SOUNDBIAS` | ARM7 read/write, 16-bit and 32-bit (low half); mask `0x03FF`; reset `0x0200` |
| `0x04000508-0x0400051F` | Sound capture units | Deliberately unimplemented; every access is rejected |

Write-only channel registers reject reads. `SOUNDnCNT` fields are: volume bits 0-6 (127 is treated as 128), volume multiplier bits 8-9 (divider shift 4/3/2/0 for values 0-3), pan bits 16-22 (127 is treated as 128), duty bits 24-26 (PSG/noise), repeat bits 27-28, format bits 29-30 (0 PCM8, 1 PCM16, 2 ADPCM, 3 PSG square on channels 8-13 / noise on channels 14-15), and start/busy bit 31. Bit 15 (hold) is stored and read back but has no effect on playback; bit 7 (unused) is outside the mask and reads zero.

`SOUNDCNT` fields are: master volume bits 0-6 (127 treated as 128), left output source bits 8-9, right output source bits 10-11 (0 mix, 1 channel 1, 2 channel 3, 3 channels 1+3), channel 1 mixer mute bit 12, channel 3 mixer mute bit 13, and master enable bit 15. Bits 14 and 7 (`BOOST`) are outside the `0xBF7F` mask: writes to them are ignored and they read as zero.

## Channels, timing, and sample formats

- **Channel timer:** each channel has a private 16-bit up-counter clocked at half the master clock (16,756,991 Hz). Its period is `65536 - TMR` sound clocks. The first advance occurs `65536 - TMR` sound clocks after the start sound clock, and writing TMR does not restart a running channel.
- **Start:** writing bit 31 from 0 to 1 sets busy immediately (so the bit reads back set at once) and queues a start for the next sound clock. Writing bit 31 as 0 clears busy and playback state. Writing bit 31 as 1 while already busy does not restart the channel. The master enable gates all channel stepping and mixing; while disabled, frames continue to be produced on the output grid as silence and pending starts wait.
- **Startup delay:** PCM and ADPCM channels begin with three dummy sample periods, matching the documented startup delay: the first real PCM8/PCM16 byte/sample becomes audible on the third channel-timer tick after start. ADPCM then consumes its 4-byte header word from the FIFO at position 0 (still outputting zero) and stays silent through positions 1-7; the first ADPCM nibble is decoded on the 11th channel-timer tick after start. PSG and noise channels use one dummy period.
- **Minimum region size:** PCM and ADPCM regions whose total length (loop position + length) is below 16 bytes produce no output and leave the busy bit set, matching the hardware requirement for at least four words.
- **PCM8:** sample bytes are interpreted as signed 8-bit two's-complement values and scaled by 256 (`0x40` becomes `+0x4000`, `0xC0` becomes `-0x4000`). Reads consume one FIFO byte per tick.
- **PCM16:** little-endian signed 16-bit samples, consumed as one FIFO halfword per tick.
- **IMA-ADPCM:** the first word is a header: signed 16-bit initial sample in bits 0-15 and 7-bit step index in bits 16-22 (clamped to 88). After the three-tick delay and the header-processing positions (first nibble on the 11th channel-timer tick), one nibble is decoded per tick; the low nibble of a byte plays first, then the high nibble. The standard IMA step and index tables are used with clamping to `[-0x7FFF, +0x7FFF]` and index 0..88.
- **PSG square (channels 8-13):** duty value `N` selects one of eight 8-step rows; step 0 is low, then `N + 1` high steps followed by `7 - N` low steps. Output is `+0x7FFF` high and `-0x7FFF` low. Volume is applied by the mixer, not by bit depth reduction.
- **PSG noise (channels 14-15):** a 15-bit LFSR initialised to `0x7FFF`. Each channel-timer tick shifts right by one bit; when the shifted-out bit was 1, the tapped bits `0x6000` are XORed in and the output is `-0x7FFF`, otherwise `+0x7FFF`. The duty/noise-divider field (bits 24-26) is stored but does not subdivide the noise clock.
- **Format 3 on channels 0-7:** unsupported; the channel does not run and produces no output.
- **One-shot end (repeat field 2):** following GBATEK, the busy bit clears at the beginning of the last sample period while the last sample is still output for that period; output becomes zero on the following period. The hold bit (bit 15) does not retain the last sample.
- **Looping (repeat bit 0 set):** when the position reaches `loopPos + length`, playback continues at `loopPos`. Repeat field 3 also loops because bit 0 is set. Repeat field 0 (manual) is implementation-defined here: FIFO refills stop after the region, output becomes zero and the busy bit stays set until software clears start.

## FIFO and internal sound-DMA refill

Each channel has a private 32-byte FIFO. Reading data pops 1, 2, or 4 bytes atomically for PCM8, PCM16, or ADPCM respectively.

- On start, PCM/ADPCM channels prefetch two 16-byte bursts (32 bytes). The second burst is skipped when it would fetch past a one-shot region.
- After an atomic read, if the FIFO level is at or below 16 bytes, one burst of up to 16 bytes is fetched and appended. Bursts clamp to the end of the region; a looping channel wraps its fetch offset to `loopPos`. A one-shot channel stops fetching once the region is exhausted.
- Each burst issues 32-bit ARM7 reads at consecutive word-aligned addresses. Reads below `0x00004000` (ARM7 BIOS) return zero without invoking the memory callback; a rejected bus read yields zero for that word.
- A read attempted when the FIFO lacks enough bytes returns zero, increments the underrun counter, and does not call the memory callback. A channel that is not enabled does not consume FIFO data; PCM8/PCM16 consume nothing during their three dummy periods, while ADPCM consumes its header word at position 0 and no further FIFO data until the first nibble at position 8.
- `refillBursts()` counts fetch bursts; `fifoUnderruns()` counts failed FIFO reads. These diagnostics are reset with the unit.

## Mixing and output stage

The mixer follows the GBATEK fixed-point description for each stereo sample:

1. Per channel, `sample * shift * volume` where `shift` is `1<<4`, `1<<3`, `1<<2`, or `1` for the volume divider field 0-3 and volume is the field value with 127 treated as 128.
2. Pan: left contribution is `(raw * (128 - pan)) >> 10`, right is `(raw * pan) >> 10`, with pan 127 treated as 128. Both use arithmetic shifts.
3. Channels 1 and 3 are excluded from the mix sum when `SOUNDCNT` bits 12 and 13 are set. Their per-channel pan values are still available to the direct output sources.
4. `SOUNDCNT` bits 8-9 select the left source and bits 10-11 the right source: 0 = mixer sum, 1 = channel 1 only, 2 = channel 3 only, 3 = channels 1+3. Direct outputs bypass the mixer mute bits.
5. The selected sum is multiplied by the master volume (127 treated as 128) and shifted right by 21, yielding a signed 10-bit DAC code. `SOUNDBIAS` is added, the result is clipped to `0..0x3FF`, and the final signed PCM16 sample is `(code - 0x200) << 6`. At the default bias `0x200`, silence is zero; one DAC step is 64 PCM16 units.

This output policy is deterministic and platform-neutral. It emulates the DAC's 10-bit code plus bias and exposes a centred signed 16-bit stream rather than the raw unsigned DAC code. It does not model analog filtering, output amplification, or speaker/headphone mixing.

## Output timing

- `Machine::stepMasterCycle()` advances the sound unit once per master cycle before timers, display/DMA, and CPU slots.
- Every second master cycle (16,756,991 Hz) advances all channel timers by one sound clock.
- Every 1024 master cycles (33,513,982 / 1024 = 32,728.498... Hz) the mixer produces one stereo frame and calls the sink. This is the bus-clocked mixer grid used by melonDS. The nominal 32,768 Hz figure is not an integer division of the DS master clock, so the effective frame rate is 32,728.498 Hz; each 560,190-cycle display frame contains 547 or 548 output frames (547 for the first display frame after reset), because the 182-cycle remainder is carried into the next display frame. Splitting a run into arbitrary `runMasterCycles()` chunks produces identical frames and state.
- The first frame after reset arrives on master cycle 1024. Host sample-rate conversion, resampling, and output-device buffering are outside the core.

## State and reset

`SoundUnit::reset()` clears all channel registers, playback state, FIFOs, timers, mixer phase, and diagnostics; `SOUNDCNT` becomes 0, `SOUNDBIAS` becomes `0x200`, and `samplesProduced()`, `refillBursts()`, and `fifoUnderruns()` return to zero. The attached `AudioSink` and memory reader are retained, matching the frame-sink convention. `Machine::reset()` also retains the audio sink. Register writes without a start edge leave a channel stopped even when all other control fields are set.

## Android playback adapter

- `EmulatorSession` (Milestone 12, see [docs/execution.md](execution.md)) implements both `FrameSink` and `AudioSink`; its `Impl` attaches itself to the `Machine` in the constructor and detaches in the destructor. The worker thread calls `onAudioFrame()` and pushes into a fixed 16,384-frame (power-of-two) single-producer/single-consumer ring using atomics. If the audio thread falls behind and the ring is full, the newest frame is dropped and counted by `droppedAudioFrames()`; the emulation worker never blocks, locks, or allocates on this path.
- `drainAudio()` (exposed through `nativeReadAudio(handle, short[], maxFrames)`) drains interleaved signed 16-bit stereo samples for the Android audio thread. All JNI handle calls are serialised by the adapter's mutex, which the emulation worker never takes; if the session has already been destroyed, `nativeReadAudio` returns 0 instead of touching freed memory.
- `MainActivity` owns an `AudioTrack` in streaming mode on a dedicated daemon thread, with a reusable 512-frame `ShortArray` chunk and no per-frame allocation. It requests 32,728 Hz (the closest integer rate to the core's 32,728.498 Hz grid); if the device rejects that rate, or the track cannot be built/initialised/started at it, the adapter retries once at 32,768 Hz, which runs slightly faster than the core produces samples. Playback starts after a successful Start/Resume on the background `duet-ops` executor; the reader sleeps briefly when no frames are available (safe underrun) and writes with blocking mode. Before pause, stop, or destroy, `duet-ops` stops/flushes/pauses the track to unblock a pending write, interrupts and joins the reader thread (2 s timeout), and releases the track; only then does it call `nativePause`/`nativeStop`/`nativeClearAudio`/`nativeDestroySession`, so ring clearing never races an active drain. Backgrounding auto-pauses and stops audio; returning to the foreground restarts playback after resume.
- Audio/video timing remains tied to machine execution: the worker paces the existing master timeline and the audio thread is only a consumer. If the device cannot keep up, the ring drops newest frames; if it asks for samples before any exist, the reader sleeps and the track plays out or waits rather than stalling emulation.

## Supported, deferred, and accuracy limitations

Supported: ARM7-only channel and global registers with documented masks and width rules; PCM8, PCM16, and IMA-ADPCM playback with timers, looping, one-shot, volume, panning, and FIFO refill; PSG square on channels 8-13 and noise on channels 14-15; one-shot busy timing; mixer mute and direct channel 1/3 output routing; master volume, SOUNDBIAS, 10-bit clipping, and centred PCM16 output; deterministic split-run behavior; synchronous non-blocking sink delivery; reset; Android non-blocking ring + `AudioTrack` adapter.

Deferred: sound capture units (`0x04000508-0x0400051F`); GBA-mode Direct Sound A/B compatibility; microphone capture (the TSC2046 AUX/microphone channel reads a fixed centre value); analogue output modelling and host resampling; per-channel sound DMA start timing relative to the mixer tick beyond the documented start/preload rule; and any game compatibility claim. Powerman's microphone amplifier/gain and audio power bits exist only as stored register state and do not gate or scale `SoundUnit` output yet.

Known implementation-defined behavior and uncertainties:

- **ADPCM loop snapshot:** looping restores the saved sample/index at the loop point and re-reads the byte at the loop start, which skips the low nibble of that byte on wrap. This follows melonDS behavior; exact hardware nibble alignment on loop wrap is not independently verified.
- **Repeat field 0 and 3:** both are implementation-defined. Field 3 loops because bit 0 is set; field 0 stops FIFO feeding after the region while leaving the busy bit set and outputting zero (no refill requests are issued).
- **Length width:** `SOUNDnLEN` uses a 22-bit word mask (`0x003FFFFF`) per GBATEK, while melonDS masks 21 bits; the difference is only in the largest encodable region.
- **`SOUNDCNT` bit 7 (`BOOST`) and bit 14:** outside the `0xBF7F` mask, so writes are ignored and they read as zero.
- **Channel hold bit 15:** stored and read back, but not modelled; one-shot output becomes zero after the last sample period.
- **PSG/noise timer divide:** the channel timer reload value determines the effective rate; the noise duty/divider field is stored but does not scale the LFSR clock.
- **Output grid:** 1024 master cycles per sample (32,728.498 Hz) follows the melonDS bus-clocked grid rather than a 32,768 Hz audio clock; this slightly under-runs the nominal rate.
- **One-shot busy clear:** GBATEK places the busy clear at the start of the last sample period; other implementations may clear at a different point.
- **Master disable:** while `SOUNDCNT` bit 15 is clear, channel timers do not step, pending starts wait, and frames are output as bias-centred silence; the bias and clipping stage still run.
