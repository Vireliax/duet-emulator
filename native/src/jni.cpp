#include <jni.h>

#include <android/bitmap.h>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <new>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "duet/cart/game_card.h"
#include "duet/system/machine.h"
#include "duet/system/session.h"
#include "duet/version.h"
#include "duet/video/frame_buffer.h"

namespace {

using duet::system::BootError;
using duet::system::BootMode;
using duet::system::BootStage;
using duet::system::EmulatorSession;
using duet::system::SessionError;

// One session owns one Machine and one worker thread. The JNI layer keeps a
// single process-wide native session (the activity enforces one loaded game
// at a time) and serialises handle lookup against destroy/read/copy calls so
// the audio and UI threads can never dereference freed native memory. The
// emulation worker itself never takes this mutex.
std::mutex gSessionMutex;

struct NativeSession {
    EmulatorSession* session = nullptr;
    // ROM storage: an mmap of the SAF file descriptor when possible,
    // otherwise a single heap copy used as fallback. The session's cartridge
    // is a non-owning view over this storage.
    void* romMapping = nullptr;
    std::size_t romMappingSize = 0u;
    std::vector<std::uint8_t> romStorage;

    ~NativeSession() { releaseRomStorage(); }

    void releaseRomStorage() noexcept {
        if (romMapping != nullptr) {
            munmap(romMapping, romMappingSize);
            romMapping = nullptr;
            romMappingSize = 0u;
        }
        romStorage.clear();
        romStorage.shrink_to_fit();
    }
};

NativeSession* gSession = nullptr;

NativeSession* lookup(jlong handle) noexcept {
    NativeSession* native = reinterpret_cast<NativeSession*>(handle);
    if (native == nullptr || native != gSession) {
        return nullptr;
    }
    return native;
}

SessionError loadRomFromFd(NativeSession& native, int fd) noexcept {
    EmulatorSession* session = native.session;
    if (session == nullptr) return SessionError::IoError;
    if (session->state() != EmulatorSession::State::Idle) return SessionError::Busy;
    if (fd < 0) return SessionError::IoError;

    struct stat st{};
    const bool regular =
        fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 0;
    if (regular) {
        const std::uint64_t size = static_cast<std::uint64_t>(st.st_size);
        if (size > 0x20000000ull) return SessionError::TooLarge;
        void* mapping = mmap(nullptr, static_cast<std::size_t>(size),
                             PROT_READ, MAP_PRIVATE, fd, 0);
        if (mapping != MAP_FAILED) {
            const SessionError error = session->loadRom(
                static_cast<const std::uint8_t*>(mapping),
                static_cast<std::size_t>(size));
            if (error != SessionError::None) {
                munmap(mapping, static_cast<std::size_t>(size));
                return error;
            }
            native.releaseRomStorage();
            native.romMapping = mapping;
            native.romMappingSize = static_cast<std::size_t>(size);
            return SessionError::None;
        }
    }

    // Fallback for providers that cannot be mapped: read once into an owned
    // buffer. The view is only created after validation succeeds.
    std::vector<std::uint8_t> data;
    constexpr std::size_t kMaxRomBytes = 0x20000000u;
    if (lseek(fd, 0, SEEK_SET) < 0) {
        // Non-seekable descriptor: read from the current position.
    }
    std::uint8_t chunk[65536];
    while (true) {
        const ssize_t got = read(fd, chunk, sizeof(chunk));
        if (got < 0) {
            if (errno == EINTR) continue;
            return SessionError::IoError;
        }
        if (got == 0) break;
        if (data.size() + static_cast<std::size_t>(got) > kMaxRomBytes) {
            return SessionError::TooLarge;
        }
        data.insert(data.end(), chunk, chunk + got);
    }
    if (data.empty()) return SessionError::EmptyData;

    // Validate once before replacing the previous owned storage. The session
    // is Idle here (enforced by loadRom), so the temporary view into `data`
    // is never observed by a worker.
    SessionError error = session->loadRom(data.data(), data.size());
    if (error != SessionError::None) return error;
    native.releaseRomStorage();
    native.romStorage = std::move(data);
    // Vector move keeps the buffer address; repoint the view explicitly at the
    // owned storage before the local vector leaves scope.
    error = session->loadRom(native.romStorage.data(), native.romStorage.size());
    if (error != SessionError::None) {
        session->clearRom();
        native.romStorage.clear();
        native.romStorage.shrink_to_fit();
    }
    return error;
}

bool readAllFromFd(int fd, std::size_t maxBytes, std::vector<std::uint8_t>& out,
                   SessionError& error) noexcept {
    out.clear();
    error = SessionError::None;
    if (fd < 0) {
        error = SessionError::IoError;
        return false;
    }
    struct stat st{};
    if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size >= 0) {
        const std::uint64_t size = static_cast<std::uint64_t>(st.st_size);
        if (size > maxBytes) {
            error = SessionError::TooLarge;
            return false;
        }
        out.resize(static_cast<std::size_t>(size));
        std::size_t done = 0u;
        while (done < out.size()) {
            const ssize_t got = pread(fd, out.data() + done,
                                      out.size() - done,
                                      static_cast<off_t>(done));
            if (got < 0) {
                if (errno == EINTR) continue;
                out.clear();
                error = SessionError::IoError;
                return false;
            }
            if (got == 0) break;
            done += static_cast<std::size_t>(got);
        }
        out.resize(done);
        return true;
    }
    if (lseek(fd, 0, SEEK_SET) < 0) {
        // Non-seekable descriptor: read from the current position.
    }
    std::uint8_t chunk[16384];
    while (true) {
        const ssize_t got = read(fd, chunk, sizeof(chunk));
        if (got < 0) {
            if (errno == EINTR) continue;
            out.clear();
            error = SessionError::IoError;
            return false;
        }
        if (got == 0) break;
        if (out.size() + static_cast<std::size_t>(got) > maxBytes) {
            out.clear();
            error = SessionError::TooLarge;
            return false;
        }
        out.insert(out.end(), chunk, chunk + got);
    }
    return true;
}

SessionError loadBinaryFromFd(EmulatorSession& session, int fd,
                              std::size_t expectedSize,
                              SessionError wrongSizeError) noexcept {
    if (fd < 0) return SessionError::IoError;
    std::vector<std::uint8_t> data;
    SessionError readError = SessionError::None;
    if (!readAllFromFd(fd, expectedSize, data, readError)) {
        return readError == SessionError::TooLarge ? wrongSizeError : readError;
    }
    if (data.size() != expectedSize) return wrongSizeError;
    switch (wrongSizeError) {
    case SessionError::FirmwareWrongSize:
        return session.loadFirmware(data.data(), data.size());
    case SessionError::Bios7WrongSize:
        return session.loadArm7Bios(data.data(), data.size());
    case SessionError::Bios9WrongSize:
        return session.loadArm9Bios(data.data(), data.size());
    case SessionError::KeyTableWrongSize:
        return session.loadKeyTable(data.data(), data.size());
    default:
        return SessionError::IoError;
    }
}

}  // namespace

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeVersion(JNIEnv* env, jobject /* activity */) {
    const std::string value(duet::version());
    return env->NewStringUTF(value.c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeErrorName(JNIEnv* env,
                                                    jobject /* activity */,
                                                    jint code) {
    const char* name = duet::system::sessionErrorName(
        static_cast<SessionError>(code));
    return env->NewStringUTF(name);
}

extern "C" JNIEXPORT jlong JNICALL
Java_dev_duet_emulator_MainActivity_nativeCreateSession(
    JNIEnv* /* env */, jobject /* activity */) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    if (gSession != nullptr) {
        return 0;
    }
    NativeSession* native = new (std::nothrow) NativeSession();
    if (native == nullptr) {
        return 0;
    }
    native->session = new (std::nothrow) EmulatorSession();
    if (native->session == nullptr) {
        delete native;
        return 0;
    }
    gSession = native;
    return reinterpret_cast<jlong>(native);
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeDestroySession(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) {
        return;
    }
    gSession = nullptr;
    delete native->session;   // stops/joins the worker and detaches sinks
    native->session = nullptr;
    delete native;            // unmaps ROM after no worker can read it
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeLoadRom(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint fd) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::IoError);
    return static_cast<jint>(loadRomFromFd(*native, fd));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeLoadFirmware(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint fd) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::IoError);
    return static_cast<jint>(loadBinaryFromFd(
        *native->session, fd, duet::firmware::kImageSize,
        SessionError::FirmwareWrongSize));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeLoadBios7(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint fd) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::IoError);
    return static_cast<jint>(loadBinaryFromFd(
        *native->session, fd, duet::memory::MemoryBus::kArm7BiosSize,
        SessionError::Bios7WrongSize));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeLoadBios9(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint fd) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::IoError);
    return static_cast<jint>(loadBinaryFromFd(
        *native->session, fd, duet::memory::MemoryBus::kArm9BiosSize,
        SessionError::Bios9WrongSize));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeLoadKeyTable(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint fd) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::IoError);
    return static_cast<jint>(loadBinaryFromFd(
        *native->session, fd, duet::cart::GameCardController::kKeyTableSize,
        SessionError::KeyTableWrongSize));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeAssetMask(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;
    const EmulatorSession& session = *native->session;
    jint mask = 0;
    if (session.hasRom()) mask |= 1;
    if (session.hasFirmware()) mask |= 2;
    if (session.hasArm7Bios()) mask |= 4;
    if (session.hasArm9Bios()) mask |= 8;
    if (session.hasKeyTable()) mask |= 16;
    return mask;
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeBuiltinMask(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;
    const EmulatorSession& session = *native->session;
    jint mask = 0;
    // Effective auto-boot origin: a missing asset will be supplied by Duet's
    // built-in fallback, and an already-loaded built-in stays reported as such.
    // User-supplied assets always report 0 here.
    if (!session.hasFirmware() || session.firmwareBuiltIn()) mask |= 1;
    if (!session.hasArm7Bios() || session.arm7BiosBuiltIn()) mask |= 2;
    if (!session.hasArm9Bios() || session.arm9BiosBuiltIn()) mask |= 4;
    return mask;
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeCheckBoot(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::BootFailed);
    return static_cast<jint>(native->session->checkBoot(BootMode::Auto));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeStart(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::BootFailed);
    return static_cast<jint>(native->session->start(BootMode::Auto));
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativePause(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::NotRunning);
    return static_cast<jint>(native->session->pause());
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeResume(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::NotRunning);
    return static_cast<jint>(native->session->resume());
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeStop(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return static_cast<jint>(SessionError::None);
    return static_cast<jint>(native->session->stop());
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeState(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;
    return static_cast<jint>(native->session->state());
}

extern "C" JNIEXPORT jlong JNICALL
Java_dev_duet_emulator_MainActivity_nativeFrameSequence(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;
    return static_cast<jlong>(native->session->frameSequence());
}

extern "C" JNIEXPORT jboolean JNICALL
Java_dev_duet_emulator_MainActivity_nativeCopyFrame(
    JNIEnv* env, jobject /* activity */, jlong handle, jint engine,
    jobject bitmap) {
    if (bitmap == nullptr) return JNI_FALSE;
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return JNI_FALSE;

    AndroidBitmapInfo info{};
    if (AndroidBitmap_getInfo(env, bitmap, &info) !=
        ANDROID_BITMAP_RESULT_SUCCESS) {
        return JNI_FALSE;
    }
    if (info.format != ANDROID_BITMAP_FORMAT_RGBA_8888 ||
        info.width != duet::video::FrameBuffer::kWidth ||
        info.height != duet::video::FrameBuffer::kHeight ||
        (info.stride % 4u) != 0u) {
        return JNI_FALSE;
    }
    void* pixels = nullptr;
    if (AndroidBitmap_lockPixels(env, bitmap, &pixels) !=
            ANDROID_BITMAP_RESULT_SUCCESS ||
        pixels == nullptr) {
        return JNI_FALSE;
    }
    const unsigned selected =
        engine == static_cast<jint>(duet::video::Renderer::kEngineB)
            ? duet::video::Renderer::kEngineB
            : duet::video::Renderer::kEngineA;
    const bool delivered = native->session->copyFrame(
        selected, static_cast<std::uint32_t*>(pixels), info.stride / 4u, true);
    AndroidBitmap_unlockPixels(env, bitmap);
    return delivered ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeReadAudio(
    JNIEnv* env, jobject /* activity */, jlong handle, jshortArray buffer,
    jint maxFrames) {
    if (buffer == nullptr || maxFrames <= 0) return 0;
    const jsize length = env->GetArrayLength(buffer);
    if (length < 2) return 0;
    jint frames = maxFrames;
    if (frames > length / 2) frames = length / 2;

    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;

    jshort* destination = env->GetShortArrayElements(buffer, nullptr);
    if (destination == nullptr) return 0;
    const std::uint32_t copied = native->session->drainAudio(
        reinterpret_cast<std::int16_t*>(destination),
        static_cast<std::uint32_t>(frames));
    env->ReleaseShortArrayElements(buffer, destination, 0);
    return static_cast<jint>(copied);
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeClearAudio(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native != nullptr) {
        native->session->clearAudio();
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeDroppedAudioFrames(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;
    return static_cast<jint>(native->session->droppedAudioFrames());
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeSetButtons(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint pressedMask) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native != nullptr) {
        native->session->setButtons(static_cast<std::uint16_t>(pressedMask & 0x03FF));
    }
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeSetExtraInputs(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jint mask) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native != nullptr) {
        native->session->setExtraInputs(static_cast<std::uint8_t>(
            mask & EmulatorSession::kExtraInputMask));
    }
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeSetTouch(
    JNIEnv* /* env */, jobject /* activity */, jlong handle, jboolean active,
    jint x, jint y, jint pressure) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native != nullptr) {
        const std::uint16_t clampedX = static_cast<std::uint16_t>(
            x < 0 ? 0 : (x > 255 ? 255 : x));
        const std::uint16_t clampedY = static_cast<std::uint16_t>(
            y < 0 ? 0 : (y > 191 ? 191 : y));
        const std::uint8_t clampedPressure = static_cast<std::uint8_t>(
            pressure < 1 ? 1 : (pressure > 255 ? 255 : pressure));
        native->session->setTouch(active == JNI_TRUE, clampedX, clampedY,
                                  clampedPressure);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_dev_duet_emulator_MainActivity_nativeReleaseInputs(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native != nullptr) {
        native->session->releaseInputs();
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeKeyInput(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0x03FF;
    return static_cast<jint>(native->session->keyInput());
}

extern "C" JNIEXPORT jint JNICALL
Java_dev_duet_emulator_MainActivity_nativeFirmwareError(
    JNIEnv* /* env */, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    if (native == nullptr) return 0;
    return static_cast<jint>(native->session->lastFirmwareError());
}

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeBootStageName(
    JNIEnv* env, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    const BootStage stage = native != nullptr
        ? native->session->bootStage() : BootStage::Idle;
    return env->NewStringUTF(duet::system::bootStageName(stage));
}

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeBootErrorName(
    JNIEnv* env, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    const BootError error = native != nullptr
        ? native->session->bootError() : BootError::None;
    return env->NewStringUTF(duet::system::bootErrorName(error));
}

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeFirmwareErrorName(
    JNIEnv* env, jobject /* activity */, jlong handle) {
    std::lock_guard<std::mutex> lock(gSessionMutex);
    NativeSession* native = lookup(handle);
    const duet::firmware::FirmwareError error = native != nullptr
        ? native->session->lastFirmwareError()
        : duet::firmware::FirmwareError::MissingImage;
    return env->NewStringUTF(duet::firmware::firmwareErrorName(error));
}
