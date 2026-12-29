#include <android/bitmap.h>
#include <jni.h>

#include <cstddef>
#include <cstdint>
#include <new>
#include <string>

#include "duet/system/machine.h"
#include "duet/version.h"
#include "duet/video/frame_buffer.h"

namespace {

using duet::system::Machine;
using duet::video::FrameBuffer;
using duet::video::FrameSink;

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
// that frame into the locked Android Bitmap supplied by the caller.
class AndroidFrameSession final : public FrameSink {
public:
    AndroidFrameSession() { machine_.setFrameSink(this); }

    ~AndroidFrameSession() override { machine_.setFrameSink(nullptr); }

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
};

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
    return reinterpret_cast<jlong>(session);
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeDestroyFrameSession(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    delete reinterpret_cast<AndroidFrameSession*>(handle);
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
