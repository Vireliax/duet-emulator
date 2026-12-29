#include <android/bitmap.h>
#include <jni.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <new>
#include <string>

#include "duet/audio/sound.h"
#include "duet/system/machine.h"
#include "duet/version.h"
#include "duet/video/frame_buffer.h"

namespace {

using duet::audio::AudioSink;
using duet::audio::StereoFrame;
using duet::system::Machine;
using duet::video::FrameBuffer;
using duet::video::FrameSink;

// Power-of-two stereo frame ring drained by the Android audio thread. 16384
// frames is about half a second at the 32728 Hz hardware output grid, leaving
// plenty of slack for scheduling jitter without unbounded latency.
constexpr std::uint32_t kAudioRingFrames = 1u << 14u;
constexpr std::uint32_t kAudioRingMask = kAudioRingFrames - 1u;

// Serialises nativeReadAudio() against session creation/destruction so the
// audio thread can never dereference a freed AndroidFrameSession. The
// emulation thread's onAudioFrame() path does not take this lock; the sample
// ring itself is lock-free.
std::mutex gSessionMutex;

// The core stores pixels as host uint32_t 0xAARRGGBB (bytes B,G,R,A on a
// little-endian device). Android's ARGB_8888 Bitmap expects bytes R,G,B,A, so
// the adapter swaps the red and blue channels while copying once into the
// locked bitmap memory. No intermediate frame buffer is allocated.
constexpr std::uint32_t swapRedBlue(std::uint32_t argb) noexcept {
    return (argb & 0xFF00FF00u) |
           ((argb & 0x00FF0000u) >> 16) |
           ((argb & 0x000000FFu) << 16);
}

// Owns one emulated machine for the Android frontend. It is both the frame
// sink and the presentation driver: Machine renders a completed frame into
// its reused FrameBuffer at VBlank, calls onFrame(), and this adapter copies
// that frame into the locked Android Bitmap supplied by the caller. It is
// also the audio sink: onAudioFrame() pushes stereo samples into a lock-free
// single-producer/single-consumer ring and the Java audio thread drains it
// into AudioTrack, so the emulation thread never blocks or allocates for
// audio.
class AndroidFrameSession final : public FrameSink, public AudioSink {
public:
    AndroidFrameSession() {
        machine_.setFrameSink(this);
        machine_.setAudioSink(this);
    }

    ~AndroidFrameSession() override {
        machine_.setAudioSink(nullptr);
        machine_.setFrameSink(nullptr);
    }

    void onAudioFrame(const StereoFrame& frame) override {
        const std::uint32_t write =
            writeIndex_.load(std::memory_order_relaxed);
        const std::uint32_t read =
            readIndex_.load(std::memory_order_acquire);
        if (write - read >= kAudioRingFrames) {
            droppedFrames_.fetch_add(1u, std::memory_order_relaxed);
            return;
        }
        ring_[write & kAudioRingMask] = frame;
        writeIndex_.store(write + 1u, std::memory_order_release);
    }

    // Drains up to maxFrames stereo frames as interleaved L,R 16-bit samples.
    // Called from the Java audio thread only; returns the frame count copied.
    std::uint32_t drainAudio(std::int16_t* destination,
                             std::uint32_t maxFrames) noexcept {
        if (destination == nullptr || maxFrames == 0u) {
            return 0u;
        }
        std::uint32_t read = readIndex_.load(std::memory_order_relaxed);
        const std::uint32_t write =
            writeIndex_.load(std::memory_order_acquire);
        std::uint32_t count = 0u;
        while (read != write && count < maxFrames) {
            const StereoFrame& frame = ring_[read & kAudioRingMask];
            destination[count * 2u] = frame.left;
            destination[count * 2u + 1u] = frame.right;
            ++read;
            ++count;
        }
        readIndex_.store(read, std::memory_order_release);
        return count;
    }

    void onFrame(const FrameBuffer& frame) override {
        if (destination_ == nullptr || stride_ < FrameBuffer::kWidth) {
            return;
        }
        const FrameBuffer::Pixel* source = frame.data();
        for (std::uint32_t y = 0u; y < FrameBuffer::kHeight; ++y) {
            std::uint32_t* row = destination_ +
                static_cast<std::size_t>(y) * stride_;
            const FrameBuffer::Pixel* sourceRow = source +
                static_cast<std::size_t>(y) * FrameBuffer::kWidth;
            for (std::uint32_t x = 0u; x < FrameBuffer::kWidth; ++x) {
                row[x] = swapRedBlue(sourceRow[x]);
            }
        }
        delivered_ = true;
    }

    // Runs exactly one emulated frame and copies the completed frame into
    // the caller's locked bitmap memory. Returns true if a frame was
    // delivered during the run.
    bool present(void* pixels, std::uint32_t stridePixels) noexcept {
        destination_ = static_cast<std::uint32_t*>(pixels);
        stride_ = stridePixels;
        delivered_ = false;
        machine_.runMasterCycles(Machine::kDisplayFrameCycles);
        destination_ = nullptr;
        stride_ = 0u;
        return delivered_;
    }

private:
    Machine machine_;
    std::uint32_t* destination_ = nullptr;
    std::uint32_t stride_ = 0u;
    bool delivered_ = false;

    std::array<StereoFrame, kAudioRingFrames> ring_{};
    std::atomic<std::uint32_t> writeIndex_{0u};
    std::atomic<std::uint32_t> readIndex_{0u};
    std::atomic<std::uint32_t> droppedFrames_{0u};
};

// The frontend owns one session at a time; nativeReadAudio() only drains the
// session that is currently registered.
AndroidFrameSession* gSession = nullptr;

}  // namespace

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeVersion(JNIEnv* env, jobject /* activity */) {
    const std::string value(duet::version());
    return env->NewStringUTF(value.c_str());
}

extern "C" JNIEXPORT jlong JNICALL
Java_dev_duet_emulator_MainActivity_nativeCreateFrameSession(
    JNIEnv* /* env */, jobject /* activity */) {
    AndroidFrameSession* session = new (std::nothrow) AndroidFrameSession();
    if (session != nullptr) {
        std::lock_guard<std::mutex> lock(gSessionMutex);
        gSession = session;
    }
    return reinterpret_cast<jlong>(session);
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeDestroyFrameSession(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    AndroidFrameSession* session = reinterpret_cast<AndroidFrameSession*>(handle);
    if (session == nullptr) {
        return;
    }
    // Wait for any in-flight nativeReadAudio() to finish before deleting.
    std::lock_guard<std::mutex> lock(gSessionMutex);
    if (gSession == session) {
        gSession = nullptr;
    }
    delete session;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_dev_duet_emulator_MainActivity_nativePresentFrame(
    JNIEnv* env, jobject /* activity */, jlong handle, jobject bitmap) {
    AndroidFrameSession* session = reinterpret_cast<AndroidFrameSession*>(handle);
    if (session == nullptr || bitmap == nullptr) {
        return JNI_FALSE;
    }

    AndroidBitmapInfo info{};
    if (AndroidBitmap_getInfo(env, bitmap, &info) != ANDROID_BITMAP_RESULT_SUCCESS) {
        return JNI_FALSE;
    }
    if (info.format != ANDROID_BITMAP_FORMAT_RGBA_8888 ||
        info.width != FrameBuffer::kWidth ||
        info.height != FrameBuffer::kHeight ||
        (info.stride % 4u) != 0u) {
        return JNI_FALSE;
    }

    void* pixels = nullptr;
    if (AndroidBitmap_lockPixels(env, bitmap, &pixels) != ANDROID_BITMAP_RESULT_SUCCESS ||
        pixels == nullptr) {
        return JNI_FALSE;
    }

    const bool delivered = session->present(pixels, info.stride / 4u);
    AndroidBitmap_unlockPixels(env, bitmap);
    return delivered ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeReadAudio(
    JNIEnv* env, jobject /* activity */, jlong handle, jshortArray buffer,
    jint maxFrames) {
    AndroidFrameSession* session = reinterpret_cast<AndroidFrameSession*>(handle);
    if (session == nullptr || buffer == nullptr || maxFrames <= 0) {
        return 0;
    }
    const jsize length = env->GetArrayLength(buffer);
    if (length < 2) {
        return 0;
    }
    jint frames = maxFrames;
    if (frames > length / 2) {
        frames = length / 2;
    }
    jshort* destination = env->GetShortArrayElements(buffer, nullptr);
    if (destination == nullptr) {
        return 0;
    }
    std::uint32_t copied = 0u;
    {
        // If the session has already been destroyed (or replaced), return
        // silence instead of touching freed memory.
        std::lock_guard<std::mutex> lock(gSessionMutex);
        if (gSession == session) {
            copied = session->drainAudio(
                reinterpret_cast<std::int16_t*>(destination),
                static_cast<std::uint32_t>(frames));
        }
    }
    env->ReleaseShortArrayElements(buffer, destination, 0);
    return static_cast<jint>(copied);
}

