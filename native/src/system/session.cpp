#include "duet/system/session.h"

#ifdef _WIN32
// The stripped host libc++ used by the local test build does not ship the C
// library wrapper headers; the MSVC/UCRT entry points are declared directly.
extern "C" {
void* malloc(__SIZE_TYPE__ bytes);
void* calloc(__SIZE_TYPE__ count, __SIZE_TYPE__ size);
void free(void* pointer);
}
#else
#include <stdlib.h>
#endif
#include <cstring>

#include "duet/cart/cartridge.h"
#include "duet/system/machine.h"

#ifdef _WIN32
// Minimal Win32 kernel declarations so the session compiles without the full
// Windows SDK headers (the stripped local host toolchain only ships the C++
// wrapper headers). Layouts match the documented x64 ABI: SRWLOCK and
// CONDITION_VARIABLE are single pointer-sized objects.
extern "C" {
typedef unsigned long duet_dword;
typedef int duet_bool;
typedef void* duet_handle;
typedef long long duet_large_integer;
struct duet_srwlock { void* ptr; };
struct duet_condvar { void* ptr; };
void AcquireSRWLockExclusive(duet_srwlock* lock);
void ReleaseSRWLockExclusive(duet_srwlock* lock);
void InitializeConditionVariable(duet_condvar* variable);
duet_bool SleepConditionVariableSRW(duet_condvar* variable,
                                    duet_srwlock* lock,
                                    duet_dword milliseconds,
                                    unsigned long flags);
void WakeAllConditionVariable(duet_condvar* variable);
duet_handle CreateThread(void* attributes, __SIZE_TYPE__ stackSize,
                         unsigned long (*start)(void*), void* parameter,
                         duet_dword flags, duet_dword* threadId);
duet_dword WaitForSingleObject(duet_handle handle, duet_dword milliseconds);
duet_bool CloseHandle(duet_handle handle);
duet_bool QueryPerformanceFrequency(duet_large_integer* value);
duet_bool QueryPerformanceCounter(duet_large_integer* value);
}
#else
#include <errno.h>
#include <pthread.h>
#include <time.h>
#endif

namespace duet::system {

namespace {

// --- Small portable OS primitives ------------------------------------------
// The core avoids <thread>/<mutex>/<atomic> so it builds with the same
// stripped host toolchains used for the native test executables while still
// using the platform's native threads.

struct OsMutex {
#ifdef _WIN32
    duet_srwlock lock_;
    OsMutex() noexcept : lock_{nullptr} {}
    ~OsMutex() = default;
    void lock() noexcept { AcquireSRWLockExclusive(&lock_); }
    void unlock() noexcept { ReleaseSRWLockExclusive(&lock_); }
#else
    pthread_mutex_t mutex;
    OsMutex() noexcept { pthread_mutex_init(&mutex, nullptr); }
    ~OsMutex() { pthread_mutex_destroy(&mutex); }
    void lock() noexcept { pthread_mutex_lock(&mutex); }
    void unlock() noexcept { pthread_mutex_unlock(&mutex); }
#endif
    OsMutex(const OsMutex&) = delete;
    OsMutex& operator=(const OsMutex&) = delete;
};

struct OsCond {
#ifdef _WIN32
    duet_condvar cv;
    OsCond() noexcept : cv{nullptr} { InitializeConditionVariable(&cv); }
    ~OsCond() = default;
    void wait(OsMutex& mutex) noexcept {
        (void)SleepConditionVariableSRW(&cv, &mutex.lock_, 0xFFFFFFFFul, 0ul);
    }
    void waitFor(OsMutex& mutex, std::uint64_t milliseconds) noexcept {
        if (milliseconds > 0xFFFFFFFFull) {
            milliseconds = 0xFFFFFFFFull;
        }
        (void)SleepConditionVariableSRW(&cv, &mutex.lock_,
                                        static_cast<duet_dword>(milliseconds), 0ul);
    }
    void notifyAll() noexcept { WakeAllConditionVariable(&cv); }
#else
    pthread_cond_t cond;
    OsCond() noexcept { pthread_cond_init(&cond, nullptr); }
    ~OsCond() { pthread_cond_destroy(&cond); }
    void wait(OsMutex& mutex) noexcept { pthread_cond_wait(&cond, &mutex.mutex); }
    void waitFor(OsMutex& mutex, std::uint64_t milliseconds) noexcept {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += static_cast<time_t>(milliseconds / 1000u);
        ts.tv_nsec += static_cast<long>((milliseconds % 1000u) * 1000000ull);
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec += 1;
            ts.tv_nsec -= 1000000000L;
        }
        (void)pthread_cond_timedwait(&cond, &mutex.mutex, &ts);
    }
    void notifyAll() noexcept { pthread_cond_broadcast(&cond); }
#endif
    OsCond(const OsCond&) = delete;
    OsCond& operator=(const OsCond&) = delete;
};

struct LockGuard {
    OsMutex& mutex;
    explicit LockGuard(OsMutex& m) noexcept : mutex(m) { mutex.lock(); }
    ~LockGuard() { mutex.unlock(); }
    LockGuard(const LockGuard&) = delete;
    LockGuard& operator=(const LockGuard&) = delete;
};

struct OsThread {
    OsThread() noexcept = default;
    void (*fn)(void*) = nullptr;
    void* context = nullptr;
    bool started = false;
#ifdef _WIN32
    duet_handle handle = nullptr;
    static unsigned long entry(void* arg) {
        OsThread* self = static_cast<OsThread*>(arg);
        self->fn(self->context);
        return 0ul;
    }
    bool start(void (*function)(void*), void* arg) noexcept {
        fn = function;
        context = arg;
        handle = CreateThread(nullptr, 0u, entry, this, 0u, nullptr);
        started = handle != nullptr;
        return started;
    }
    void join() noexcept {
        if (handle != nullptr) {
            WaitForSingleObject(handle, 0xFFFFFFFFul);
            CloseHandle(handle);
            handle = nullptr;
        }
        started = false;
    }
#else
    pthread_t thread{};
    static void* entry(void* arg) {
        OsThread* self = static_cast<OsThread*>(arg);
        self->fn(self->context);
        return nullptr;
    }
    bool start(void (*function)(void*), void* arg) noexcept {
        fn = function;
        context = arg;
        started = pthread_create(&thread, nullptr, entry, this) == 0;
        return started;
    }
    void join() noexcept {
        if (started) {
            pthread_join(thread, nullptr);
            started = false;
        }
    }
#endif
    OsThread(const OsThread&) = delete;
    OsThread& operator=(const OsThread&) = delete;
};

std::int64_t nowNanoseconds() noexcept {
#ifdef _WIN32
    duet_large_integer frequency{};
    duet_large_integer counter{};
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&counter);
    return static_cast<std::int64_t>(
        static_cast<double>(counter) * 1000000000.0 /
        static_cast<double>(frequency));
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::int64_t>(ts.tv_sec) * 1000000000ll +
           static_cast<std::int64_t>(ts.tv_nsec);
#endif
}

template <typename T>
T atomicLoad(const T& value, int order = __ATOMIC_SEQ_CST) noexcept {
    return __atomic_load_n(&value, order);
}

template <typename T>
void atomicStore(T& value, T next, int order = __ATOMIC_SEQ_CST) noexcept {
    __atomic_store_n(&value, next, order);
}

constexpr std::uint32_t kPixelCount =
    static_cast<std::uint32_t>(video::FrameBuffer::kWidth) *
    static_cast<std::uint32_t>(video::FrameBuffer::kHeight);
constexpr unsigned kEngineCount = 2u;

// Short execution slice: about 2 ms of emulated master time. The worker
// applies input and notices pause/stop between slices, while all machine
// timers, display edges, audio mixing and frame delivery stay on the single
// existing master timeline inside runMasterCycles().
constexpr std::uint64_t kSliceCycles = Machine::kMasterClockHz / 500u;
constexpr std::int64_t kSliceNanoseconds =
    static_cast<std::int64_t>(
        (static_cast<std::uint64_t>(kSliceCycles) * 1000000000ull) /
        Machine::kMasterClockHz);
constexpr std::int64_t kMaxLagNanoseconds = 100000000ll;  // 100 ms catch-up cap

std::uint32_t swapRedBlue(std::uint32_t argb) noexcept {
    return (argb & 0xFF00FF00u) |
           ((argb & 0x00FF0000u) >> 16) |
           ((argb & 0x000000FFu) << 16);
}

}  // namespace

const char* sessionErrorName(SessionError error) noexcept {
    switch (error) {
    case SessionError::None: return "none";
    case SessionError::NullData: return "null-data";
    case SessionError::EmptyData: return "empty-data";
    case SessionError::TooLarge: return "too-large";
    case SessionError::IoError: return "io-error";
    case SessionError::RomTooSmall: return "rom-too-small";
    case SessionError::RomHeaderCrc: return "rom-header-crc";
    case SessionError::RomLayout: return "rom-layout";
    case SessionError::FirmwareWrongSize: return "firmware-wrong-size";
    case SessionError::FirmwareInvalid: return "firmware-invalid";
    case SessionError::Bios7WrongSize: return "bios7-wrong-size";
    case SessionError::Bios9WrongSize: return "bios9-wrong-size";
    case SessionError::KeyTableWrongSize: return "key-table-wrong-size";
    case SessionError::Busy: return "busy";
    case SessionError::NotRunning: return "not-running";
    case SessionError::NotPaused: return "not-paused";
    case SessionError::InvalidBootMode: return "invalid-boot-mode";
    case SessionError::MissingFirmware: return "missing-firmware";
    case SessionError::MissingBios: return "missing-bios";
    case SessionError::MissingRom: return "missing-rom";
    case SessionError::InvalidCartridge: return "invalid-cartridge";
    case SessionError::BootFailed: return "boot-failed";
    case SessionError::ThreadCreateFailed: return "thread-create-failed";
    case SessionError::FirmwareBootUnsupported: return "firmware-boot-unsupported";
    }
    return "unknown-session-error";
}

struct EmulatorSession::Impl {
    Machine machine;

    // Boot assets (ROM is a non-owning view; firmware/BIOS live in Machine).
    const std::uint8_t* romData = nullptr;
    std::size_t romSize = 0u;
    cart::RomImage romView;

    // Control and worker synchronization.
    OsMutex syncMutex;
    OsCond syncCond;
    OsThread worker;

    std::uint8_t state = static_cast<std::uint8_t>(State::Idle);
    std::uint8_t stopRequested = 0u;
    std::uint8_t pauseRequested = 0u;
    std::uint8_t workerExited = 0u;
    std::uint8_t resetPacing = 0u;
    // Pause handshake. pause() increments pauseEpoch under syncMutex and waits
    // for the worker to record at least that epoch in parkedEpoch; resume()
    // clears pauseRequested. If a new pause arrives before the worker wakes
    // from a resume, the worker sees pauseRequested still set and records the
    // newer epoch, so the second pause cannot lose its acknowledgement.
    std::uint64_t pauseEpoch = 0u;
    std::uint64_t parkedEpoch = 0u;

    // Pending input written by control callers, applied by the worker.
    std::uint16_t pendingButtons = 0u;
    std::uint8_t pendingTouchActive = 0u;
    std::uint16_t pendingTouchX = 0u;
    std::uint16_t pendingTouchY = 0u;
    std::uint8_t pendingTouchPressure = 128u;
    std::uint8_t pendingExtraInputs = 0u;
    std::uint16_t appliedButtons = 0u;
    std::uint8_t appliedTouchActive = 0u;
    std::uint16_t appliedTouchX = 0u;
    std::uint16_t appliedTouchY = 0u;
    std::uint8_t appliedTouchPressure = 128u;
    std::uint8_t appliedExtraInputs = 0u;

    // Frame staging (two engines, one snapshot buffer each).
    OsMutex frameMutex;
    std::uint32_t* framePixels[kEngineCount] = {nullptr, nullptr};
    bool frameValid = false;
    std::uint64_t frameSequence = 0u;

    // Lock-free SPSC audio ring: worker writes, audio thread reads.
    audio::StereoFrame ring[kAudioRingFrames]{};
    std::uint32_t writeIndex = 0u;
    std::uint32_t readIndex = 0u;
    std::uint32_t droppedFrames = 0u;

    explicit Impl(EmulatorSession* owner) noexcept {
        for (unsigned engine = 0u; engine < kEngineCount; ++engine) {
            framePixels[engine] = static_cast<std::uint32_t*>(
                calloc(kPixelCount, sizeof(std::uint32_t)));
        }
        machine.setFrameSink(owner);
        machine.setAudioSink(owner);
    }

    ~Impl() {
        machine.setFrameSink(nullptr);
        machine.setAudioSink(nullptr);
        for (unsigned engine = 0u; engine < kEngineCount; ++engine) {
            free(framePixels[engine]);
            framePixels[engine] = nullptr;
        }
    }

    bool framesAllocated() const noexcept {
        return framePixels[0] != nullptr && framePixels[1] != nullptr;
    }

    void applyPendingInput() noexcept {
        const std::uint16_t mask = static_cast<std::uint16_t>(
            atomicLoad(pendingButtons, __ATOMIC_ACQUIRE) & 0x03FFu);
        machine.keypad().setPressedMask(mask);
        atomicStore(appliedButtons, mask, __ATOMIC_RELEASE);

        const bool active = atomicLoad(pendingTouchActive, __ATOMIC_ACQUIRE) != 0u;
        if (active) {
            std::uint16_t x = atomicLoad(pendingTouchX, __ATOMIC_ACQUIRE);
            std::uint16_t y = atomicLoad(pendingTouchY, __ATOMIC_ACQUIRE);
            std::uint8_t pressure = atomicLoad(pendingTouchPressure, __ATOMIC_ACQUIRE);
            if (x >= video::FrameBuffer::kWidth) x = video::FrameBuffer::kWidth - 1u;
            if (y >= video::FrameBuffer::kHeight) y = video::FrameBuffer::kHeight - 1u;
            if (pressure == 0u) pressure = 1u;
            machine.touchscreen().setTouch(true, x, y, pressure);
            atomicStore(appliedTouchActive, static_cast<std::uint8_t>(1u), __ATOMIC_RELEASE);
            atomicStore(appliedTouchX, x, __ATOMIC_RELEASE);
            atomicStore(appliedTouchY, y, __ATOMIC_RELEASE);
            atomicStore(appliedTouchPressure, pressure, __ATOMIC_RELEASE);
        } else {
            machine.touchscreen().setTouch(false, 0u, 0u);
            atomicStore(appliedTouchActive, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
        }

        const std::uint8_t extra = static_cast<std::uint8_t>(
            atomicLoad(pendingExtraInputs, __ATOMIC_ACQUIRE) &
            EmulatorSession::kExtraInputMask);
        machine.touchscreen().setExtraButtons(
            (extra & EmulatorSession::kExtraInputX) != 0u,
            (extra & EmulatorSession::kExtraInputY) != 0u,
            (extra & EmulatorSession::kExtraInputDebug) != 0u,
            (extra & EmulatorSession::kExtraInputHingeClosed) != 0u);
        atomicStore(appliedExtraInputs, extra, __ATOMIC_RELEASE);
    }

    void clearMachineInput() noexcept {
        machine.keypad().setPressedMask(0u);
        machine.touchscreen().setTouch(false, 0u, 0u);
        machine.touchscreen().setExtraButtons(false, false, false, false);
        atomicStore(appliedButtons, static_cast<std::uint16_t>(0u), __ATOMIC_RELEASE);
        atomicStore(appliedTouchActive, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
        atomicStore(appliedExtraInputs, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    }

    void waitUntil(std::int64_t deadlineNanoseconds) noexcept {
        LockGuard lock(syncMutex);
        while (!atomicLoad(stopRequested, __ATOMIC_ACQUIRE) &&
               !atomicLoad(pauseRequested, __ATOMIC_ACQUIRE)) {
            const std::int64_t remaining = deadlineNanoseconds - nowNanoseconds();
            if (remaining <= 0) {
                break;
            }
            std::uint64_t milliseconds =
                static_cast<std::uint64_t>((remaining + 999999ll) / 1000000ll);
            if (milliseconds > 100u) {
                milliseconds = 100u;
            }
            syncCond.waitFor(syncMutex, milliseconds);
        }
    }

    void park() noexcept {
        clearMachineInput();
        {
            LockGuard lock(syncMutex);
            while (atomicLoad(pauseRequested, __ATOMIC_ACQUIRE) &&
                   !atomicLoad(stopRequested, __ATOMIC_ACQUIRE)) {
                parkedEpoch = pauseEpoch;
                syncCond.notifyAll();
                syncCond.wait(syncMutex);
            }
        }
    }

    void runWorker() noexcept {
        std::int64_t nextDeadline = nowNanoseconds() + kSliceNanoseconds;
        while (true) {
            if (atomicLoad(pauseRequested, __ATOMIC_ACQUIRE)) {
                park();
                if (atomicLoad(stopRequested, __ATOMIC_ACQUIRE)) {
                    break;
                }
                nextDeadline = nowNanoseconds() + kSliceNanoseconds;
                continue;
            }
            if (atomicLoad(stopRequested, __ATOMIC_ACQUIRE)) {
                break;
            }
            if (__atomic_exchange_n(&resetPacing, static_cast<std::uint8_t>(0u),
                                    __ATOMIC_ACQ_REL) != 0u) {
                nextDeadline = nowNanoseconds() + kSliceNanoseconds;
            }

            applyPendingInput();
            if (atomicLoad(stopRequested, __ATOMIC_ACQUIRE) ||
                atomicLoad(pauseRequested, __ATOMIC_ACQUIRE)) {
                continue;
            }
            machine.runMasterCycles(kSliceCycles);
            if (atomicLoad(stopRequested, __ATOMIC_ACQUIRE) ||
                atomicLoad(pauseRequested, __ATOMIC_ACQUIRE)) {
                continue;
            }

            const std::int64_t now = nowNanoseconds();
            if (now < nextDeadline) {
                waitUntil(nextDeadline);
            } else if (now - nextDeadline > kMaxLagNanoseconds) {
                nextDeadline = now;
            }
            nextDeadline += kSliceNanoseconds;
        }
        clearMachineInput();
        {
            LockGuard lock(syncMutex);
            atomicStore(workerExited, static_cast<std::uint8_t>(1u), __ATOMIC_RELEASE);
            syncCond.notifyAll();
        }
    }

    static void workerEntry(void* context) noexcept {
        static_cast<Impl*>(context)->runWorker();
    }
};

EmulatorSession::EmulatorSession() noexcept : impl_(nullptr) {
    void* storage = malloc(sizeof(Impl));
    if (storage != nullptr) {
        impl_ = new (storage) Impl(this);
    }
}

EmulatorSession::~EmulatorSession() {
    if (impl_ == nullptr) {
        return;
    }
    (void)stop();
    impl_->machine.setAudioSink(nullptr);
    impl_->machine.setFrameSink(nullptr);
    impl_->~Impl();
    free(impl_);
    impl_ = nullptr;
}

EmulatorSession::State EmulatorSession::state() const noexcept {
    if (impl_ == nullptr) {
        return State::Idle;
    }
    return static_cast<State>(atomicLoad(impl_->state, __ATOMIC_ACQUIRE));
}

SessionError EmulatorSession::loadRom(const std::uint8_t* data,
                                      std::size_t size) noexcept {
    if (impl_ == nullptr) return SessionError::NullData;
    if (state() != State::Idle) return SessionError::Busy;
    if (data == nullptr) return SessionError::NullData;
    if (size == 0u) return SessionError::EmptyData;
    if (size > 0x20000000u) return SessionError::TooLarge;

    cart::RomImage view;
    view.setImage(data, size);
    switch (validateCartridgeForBoot(&view)) {
    case CartridgeIssue::None: break;
    case CartridgeIssue::Missing: return SessionError::MissingRom;
    case CartridgeIssue::TooSmall: return SessionError::RomTooSmall;
    case CartridgeIssue::HeaderCrc: return SessionError::RomHeaderCrc;
    case CartridgeIssue::Layout: return SessionError::RomLayout;
    }

    impl_->romData = data;
    impl_->romSize = size;
    impl_->romView.setImage(data, size);
    return SessionError::None;
}

void EmulatorSession::clearRom() noexcept {
    if (impl_ == nullptr || state() != State::Idle) return;
    impl_->romData = nullptr;
    impl_->romSize = 0u;
    impl_->romView.clear();
    impl_->machine.gameCard().unmount();
}

SessionError EmulatorSession::loadFirmware(const std::uint8_t* data,
                                           std::size_t size) noexcept {
    if (impl_ == nullptr) return SessionError::NullData;
    if (state() != State::Idle) return SessionError::Busy;
    if (data == nullptr) return SessionError::NullData;
    if (size != firmware::kImageSize) return SessionError::FirmwareWrongSize;
    const firmware::FirmwareError result =
        impl_->machine.firmware().load(data, size);
    if (result == firmware::FirmwareError::None) {
        return SessionError::None;
    }
    if (result == firmware::FirmwareError::InvalidSize) {
        return SessionError::FirmwareWrongSize;
    }
    return SessionError::FirmwareInvalid;
}

void EmulatorSession::clearFirmware() noexcept {
    if (impl_ == nullptr || state() != State::Idle) return;
    impl_->machine.firmware().clear();
}

SessionError EmulatorSession::loadArm7Bios(const std::uint8_t* data,
                                           std::size_t size) noexcept {
    if (impl_ == nullptr) return SessionError::NullData;
    if (state() != State::Idle) return SessionError::Busy;
    if (data == nullptr) return SessionError::NullData;
    if (size != memory::MemoryBus::kArm7BiosSize) {
        return SessionError::Bios7WrongSize;
    }
    if (!impl_->machine.memory().loadArm7Bios(data, size)) {
        return SessionError::Bios7WrongSize;
    }
    return SessionError::None;
}

SessionError EmulatorSession::loadArm9Bios(const std::uint8_t* data,
                                           std::size_t size) noexcept {
    if (impl_ == nullptr) return SessionError::NullData;
    if (state() != State::Idle) return SessionError::Busy;
    if (data == nullptr) return SessionError::NullData;
    if (size != memory::MemoryBus::kArm9BiosSize) {
        return SessionError::Bios9WrongSize;
    }
    if (!impl_->machine.memory().loadArm9Bios(data, size)) {
        return SessionError::Bios9WrongSize;
    }
    return SessionError::None;
}

SessionError EmulatorSession::loadKeyTable(const std::uint8_t* data,
                                           std::size_t size) noexcept {
    if (impl_ == nullptr) return SessionError::NullData;
    if (state() != State::Idle) return SessionError::Busy;
    if (data == nullptr) return SessionError::NullData;
    if (size != cart::GameCardController::kKeyTableSize) {
        return SessionError::KeyTableWrongSize;
    }
    if (!impl_->machine.gameCard().loadKeyTable(data, size)) {
        return SessionError::KeyTableWrongSize;
    }
    return SessionError::None;
}

void EmulatorSession::clearKeyTable() noexcept {
    if (impl_ == nullptr || state() != State::Idle) return;
    impl_->machine.gameCard().clearKeyTable();
}

bool EmulatorSession::hasRom() const noexcept {
    return impl_ != nullptr && impl_->romData != nullptr;
}

bool EmulatorSession::hasFirmware() const noexcept {
    return impl_ != nullptr && impl_->machine.firmware().loaded();
}

bool EmulatorSession::hasArm7Bios() const noexcept {
    return impl_ != nullptr && impl_->machine.memory().hasArm7Bios();
}

bool EmulatorSession::hasArm9Bios() const noexcept {
    return impl_ != nullptr && impl_->machine.memory().hasArm9Bios();
}

bool EmulatorSession::hasKeyTable() const noexcept {
    return impl_ != nullptr && impl_->machine.gameCard().hasKeyTable();
}

bool EmulatorSession::firmwareBuiltIn() const noexcept {
    return impl_ != nullptr && impl_->machine.firmware().isBuiltIn();
}

bool EmulatorSession::arm7BiosBuiltIn() const noexcept {
    return impl_ != nullptr &&
           impl_->machine.memory().arm7BiosOrigin() == memory::BiosOrigin::BuiltIn;
}

bool EmulatorSession::arm9BiosBuiltIn() const noexcept {
    return impl_ != nullptr &&
           impl_->machine.memory().arm9BiosOrigin() == memory::BiosOrigin::BuiltIn;
}

firmware::FirmwareError EmulatorSession::lastFirmwareError() const noexcept {
    if (impl_ == nullptr) return firmware::FirmwareError::MissingImage;
    return impl_->machine.firmware().validationError();
}

SessionError EmulatorSession::checkBoot(BootMode mode) const noexcept {
    if (impl_ == nullptr) return SessionError::BootFailed;
    const bool autoMode = mode == BootMode::Auto;
    if (mode != BootMode::Firmware && mode != BootMode::Direct && !autoMode) {
        return SessionError::InvalidBootMode;
    }
    if (autoMode) {
        if (impl_->romData == nullptr) {
            return SessionError::MissingRom;
        }
        cart::RomImage view;
        view.setImage(impl_->romData, impl_->romSize);
        if (validateCartridgeForBoot(&view) != CartridgeIssue::None) {
            return SessionError::InvalidCartridge;
        }
        return SessionError::None;
    }
    if (!impl_->machine.firmware().loaded()) {
        return SessionError::MissingFirmware;
    }
    if (mode == BootMode::Firmware) {
        // Built-in firmware/BIOS are direct-boot helpers, not a complete
        // firmware boot implementation. Firmware boot stays available only
        // for an authentic user-supplied set.
        if (impl_->machine.firmware().origin() !=
            firmware::FirmwareOrigin::User) {
            return SessionError::FirmwareBootUnsupported;
        }
        if (!impl_->machine.memory().hasArm7Bios() ||
            !impl_->machine.memory().hasArm9Bios()) {
            return SessionError::MissingBios;
        }
        if (impl_->machine.memory().arm7BiosOrigin() !=
                memory::BiosOrigin::User ||
            impl_->machine.memory().arm9BiosOrigin() !=
                memory::BiosOrigin::User) {
            return SessionError::FirmwareBootUnsupported;
        }
        if (impl_->romData != nullptr) {
            cart::RomImage view;
            view.setImage(impl_->romData, impl_->romSize);
            if (validateCartridgeForBoot(&view) != CartridgeIssue::None) {
                return SessionError::InvalidCartridge;
            }
        }
        return SessionError::None;
    }
    if (impl_->romData == nullptr) {
        return SessionError::MissingRom;
    }
    cart::RomImage view;
    view.setImage(impl_->romData, impl_->romSize);
    if (validateCartridgeForBoot(&view) != CartridgeIssue::None) {
        return SessionError::InvalidCartridge;
    }
    return SessionError::None;
}

SessionError EmulatorSession::start(BootMode mode) noexcept {
    if (impl_ == nullptr) return SessionError::BootFailed;
    if (state() != State::Idle) return SessionError::Busy;
    if (!impl_->framesAllocated()) return SessionError::ThreadCreateFailed;

    const SessionError check = checkBoot(mode);
    if (check != SessionError::None) return check;

    if (mode == BootMode::Auto) {
        // ROM-only auto boot: fill only what the user did not supply. Any
        // user-loaded firmware/BIOS image keeps precedence and identity.
        if (!impl_->machine.firmware().loaded()) {
            if (impl_->machine.firmware().loadDefault() !=
                firmware::FirmwareError::None) {
                return SessionError::FirmwareInvalid;
            }
        }
        if (!impl_->machine.memory().hasArm7Bios() &&
            !impl_->machine.memory().loadBuiltinArm7Bios()) {
            return SessionError::BootFailed;
        }
        if (!impl_->machine.memory().hasArm9Bios() &&
            !impl_->machine.memory().loadBuiltinArm9Bios()) {
            return SessionError::BootFailed;
        }
    }

    if (impl_->romData != nullptr) {
        impl_->romView.setImage(impl_->romData, impl_->romSize);
        impl_->machine.gameCard().mount(&impl_->romView);
    } else {
        impl_->machine.gameCard().unmount();
    }

    // Auto resolves to the reliable ROM-only direct-boot path; built-in
    // FreeBIOS vectors/SWIs remain mapped for guest service calls.
    const bool booted = (mode == BootMode::Firmware)
                            ? impl_->machine.bootFirmware()
                            : impl_->machine.bootDirect();
    if (!booted) {
        const BootError error = impl_->machine.boot().error();
        if (error == BootError::FirmwareMissing) return SessionError::MissingFirmware;
        if (error == BootError::FirmwareInvalid) return SessionError::FirmwareInvalid;
        if (error == BootError::BiosMissing) return SessionError::MissingBios;
        if (error == BootError::CartridgeMissing) return SessionError::MissingRom;
        if (error == BootError::CartridgeInvalid) return SessionError::InvalidCartridge;
        return SessionError::BootFailed;
    }

    releaseInputs();
    atomicStore(impl_->appliedButtons, static_cast<std::uint16_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->appliedTouchActive, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->appliedTouchPressure, static_cast<std::uint8_t>(128u), __ATOMIC_RELEASE);
    atomicStore(impl_->appliedExtraInputs, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    clearAudio();

    {
        LockGuard lock(impl_->frameMutex);
        impl_->frameValid = false;
        atomicStore(impl_->frameSequence, static_cast<std::uint64_t>(0u), __ATOMIC_RELEASE);
    }

    atomicStore(impl_->stopRequested, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->pauseRequested, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    impl_->pauseEpoch = 0u;
    impl_->parkedEpoch = 0u;
    atomicStore(impl_->workerExited, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->resetPacing, static_cast<std::uint8_t>(1u), __ATOMIC_RELEASE);
    atomicStore(impl_->state, static_cast<std::uint8_t>(State::Running), __ATOMIC_RELEASE);

    if (!impl_->worker.start(&Impl::workerEntry, impl_)) {
        atomicStore(impl_->state, static_cast<std::uint8_t>(State::Idle), __ATOMIC_RELEASE);
        impl_->machine.reset();
        return SessionError::ThreadCreateFailed;
    }
    return SessionError::None;
}

SessionError EmulatorSession::pause() noexcept {
    if (impl_ == nullptr) return SessionError::NotRunning;
    const State current = state();
    if (current == State::Paused) return SessionError::None;
    if (current != State::Running) return SessionError::NotRunning;

    releaseInputs();
    {
        LockGuard lock(impl_->syncMutex);
        ++impl_->pauseEpoch;
        const std::uint64_t targetEpoch = impl_->pauseEpoch;
        atomicStore(impl_->pauseRequested, static_cast<std::uint8_t>(1u), __ATOMIC_RELEASE);
        impl_->syncCond.notifyAll();
        while (impl_->parkedEpoch < targetEpoch &&
               atomicLoad(impl_->workerExited, __ATOMIC_ACQUIRE) == 0u) {
            impl_->syncCond.wait(impl_->syncMutex);
        }
    }
    atomicStore(impl_->state, static_cast<std::uint8_t>(State::Paused), __ATOMIC_RELEASE);
    return SessionError::None;
}

SessionError EmulatorSession::resume() noexcept {
    if (impl_ == nullptr) return SessionError::NotRunning;
    const State current = state();
    if (current == State::Running) return SessionError::None;
    if (current != State::Paused) return SessionError::NotRunning;

    {
        LockGuard lock(impl_->syncMutex);
        atomicStore(impl_->resetPacing, static_cast<std::uint8_t>(1u), __ATOMIC_RELEASE);
        atomicStore(impl_->pauseRequested, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
        atomicStore(impl_->state, static_cast<std::uint8_t>(State::Running), __ATOMIC_RELEASE);
        impl_->syncCond.notifyAll();
    }
    return SessionError::None;
}

SessionError EmulatorSession::stop() noexcept {
    if (impl_ == nullptr) return SessionError::None;
    if (state() == State::Idle && !impl_->worker.started) {
        return SessionError::None;
    }

    releaseInputs();
    atomicStore(impl_->stopRequested, static_cast<std::uint8_t>(1u), __ATOMIC_RELEASE);
    atomicStore(impl_->pauseRequested, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    {
        LockGuard lock(impl_->syncMutex);
        impl_->syncCond.notifyAll();
    }
    impl_->worker.join();

    atomicStore(impl_->stopRequested, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->pauseRequested, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    impl_->pauseEpoch = 0u;
    impl_->parkedEpoch = 0u;
    atomicStore(impl_->workerExited, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->state, static_cast<std::uint8_t>(State::Idle), __ATOMIC_RELEASE);
    impl_->machine.reset();
    {
        LockGuard lock(impl_->frameMutex);
        impl_->frameValid = false;
        atomicStore(impl_->frameSequence, static_cast<std::uint64_t>(0u),
                    __ATOMIC_RELEASE);
    }
    return SessionError::None;
}

BootMode EmulatorSession::bootMode() const noexcept {
    return impl_ == nullptr ? BootMode::None : impl_->machine.boot().mode();
}

BootStage EmulatorSession::bootStage() const noexcept {
    return impl_ == nullptr ? BootStage::Idle : impl_->machine.boot().stage();
}

BootError EmulatorSession::bootError() const noexcept {
    return impl_ == nullptr ? BootError::None : impl_->machine.boot().error();
}

void EmulatorSession::onFrame(const video::FrameBuffer& frame) {
    if (impl_ == nullptr || !impl_->framesAllocated()) return;
    {
        LockGuard lock(impl_->frameMutex);
        std::memcpy(impl_->framePixels[video::Renderer::kEngineA],
                    frame.data(), kPixelCount * sizeof(std::uint32_t));
        std::memcpy(impl_->framePixels[video::Renderer::kEngineB],
                    impl_->machine.engineBFrameBuffer().data(),
                    kPixelCount * sizeof(std::uint32_t));
        impl_->frameValid = true;
        const std::uint64_t next =
            atomicLoad(impl_->frameSequence, __ATOMIC_RELAXED) + 1u;
        atomicStore(impl_->frameSequence, next, __ATOMIC_RELEASE);
    }
}

std::uint64_t EmulatorSession::frameSequence() const noexcept {
    if (impl_ == nullptr) return 0u;
    return atomicLoad(impl_->frameSequence, __ATOMIC_ACQUIRE);
}

bool EmulatorSession::copyFrame(unsigned engine, std::uint32_t* dest,
                                std::uint32_t destStridePixels,
                                bool convertToAndroidRgba) noexcept {
    if (impl_ == nullptr || dest == nullptr ||
        destStridePixels < video::FrameBuffer::kWidth ||
        engine >= kEngineCount) {
        return false;
    }
    LockGuard lock(impl_->frameMutex);
    if (!impl_->frameValid) {
        return false;
    }
    const std::uint32_t* source = impl_->framePixels[engine];
    for (std::uint32_t y = 0u; y < video::FrameBuffer::kHeight; ++y) {
        std::uint32_t* row = dest +
            static_cast<std::size_t>(y) * destStridePixels;
        const std::uint32_t* sourceRow = source +
            static_cast<std::size_t>(y) * video::FrameBuffer::kWidth;
        if (convertToAndroidRgba) {
            for (std::uint32_t x = 0u; x < video::FrameBuffer::kWidth; ++x) {
                row[x] = swapRedBlue(sourceRow[x]);
            }
        } else {
            std::memcpy(row, sourceRow,
                        video::FrameBuffer::kWidth * sizeof(std::uint32_t));
        }
    }
    return true;
}

void EmulatorSession::onAudioFrame(const audio::StereoFrame& frame) {
    if (impl_ == nullptr) return;
    const std::uint32_t write = atomicLoad(impl_->writeIndex, __ATOMIC_RELAXED);
    const std::uint32_t read = atomicLoad(impl_->readIndex, __ATOMIC_ACQUIRE);
    if (write - read >= kAudioRingFrames) {
        __atomic_fetch_add(&impl_->droppedFrames, 1u, __ATOMIC_RELAXED);
        return;
    }
    impl_->ring[write & (kAudioRingFrames - 1u)] = frame;
    atomicStore(impl_->writeIndex, write + 1u, __ATOMIC_RELEASE);
}

std::uint32_t EmulatorSession::drainAudio(std::int16_t* dest,
                                          std::uint32_t maxFrames) noexcept {
    if (impl_ == nullptr || dest == nullptr || maxFrames == 0u) return 0u;
    std::uint32_t read = atomicLoad(impl_->readIndex, __ATOMIC_RELAXED);
    const std::uint32_t write = atomicLoad(impl_->writeIndex, __ATOMIC_ACQUIRE);
    std::uint32_t count = 0u;
    while (read != write && count < maxFrames) {
        const audio::StereoFrame& frame =
            impl_->ring[read & (kAudioRingFrames - 1u)];
        dest[count * 2u] = frame.left;
        dest[count * 2u + 1u] = frame.right;
        ++read;
        ++count;
    }
    atomicStore(impl_->readIndex, read, __ATOMIC_RELEASE);
    return count;
}

void EmulatorSession::clearAudio() noexcept {
    if (impl_ == nullptr) return;
    atomicStore(impl_->writeIndex, 0u, __ATOMIC_RELEASE);
    atomicStore(impl_->readIndex, 0u, __ATOMIC_RELEASE);
    atomicStore(impl_->droppedFrames, 0u, __ATOMIC_RELEASE);
}

std::uint32_t EmulatorSession::droppedAudioFrames() const noexcept {
    if (impl_ == nullptr) return 0u;
    return atomicLoad(impl_->droppedFrames, __ATOMIC_ACQUIRE);
}

void EmulatorSession::setButtons(std::uint16_t pressedMask) noexcept {
    if (impl_ == nullptr) return;
    atomicStore(impl_->pendingButtons,
                static_cast<std::uint16_t>(pressedMask & 0x03FFu),
                __ATOMIC_RELEASE);
}

void EmulatorSession::setTouch(bool active, std::uint16_t x,
                               std::uint16_t y,
                               std::uint8_t pressure) noexcept {
    if (impl_ == nullptr) return;
    atomicStore(impl_->pendingTouchActive,
                static_cast<std::uint8_t>(active ? 1u : 0u), __ATOMIC_RELEASE);
    if (active) {
        if (x >= video::FrameBuffer::kWidth) x = video::FrameBuffer::kWidth - 1u;
        if (y >= video::FrameBuffer::kHeight) y = video::FrameBuffer::kHeight - 1u;
        if (pressure == 0u) pressure = 1u;
        atomicStore(impl_->pendingTouchX, x, __ATOMIC_RELEASE);
        atomicStore(impl_->pendingTouchY, y, __ATOMIC_RELEASE);
        atomicStore(impl_->pendingTouchPressure, pressure, __ATOMIC_RELEASE);
    }
}

void EmulatorSession::setExtraInputs(std::uint8_t mask) noexcept {
    if (impl_ == nullptr) return;
    atomicStore(impl_->pendingExtraInputs,
                static_cast<std::uint8_t>(mask & kExtraInputMask),
                __ATOMIC_RELEASE);
}

void EmulatorSession::releaseInputs() noexcept {
    if (impl_ == nullptr) return;
    atomicStore(impl_->pendingButtons, static_cast<std::uint16_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->pendingTouchActive, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
    atomicStore(impl_->pendingExtraInputs, static_cast<std::uint8_t>(0u), __ATOMIC_RELEASE);
}

std::uint16_t EmulatorSession::keyInput() const noexcept {
    if (impl_ == nullptr) return 0x03FFu;
    const std::uint16_t pressed = atomicLoad(impl_->appliedButtons, __ATOMIC_ACQUIRE);
    return static_cast<std::uint16_t>(~pressed & 0x03FFu);
}

bool EmulatorSession::touchActive() const noexcept {
    return impl_ != nullptr &&
           atomicLoad(impl_->appliedTouchActive, __ATOMIC_ACQUIRE) != 0u;
}

std::uint16_t EmulatorSession::touchX() const noexcept {
    return impl_ == nullptr ? 0u : atomicLoad(impl_->appliedTouchX, __ATOMIC_ACQUIRE);
}

std::uint16_t EmulatorSession::touchY() const noexcept {
    return impl_ == nullptr ? 0u : atomicLoad(impl_->appliedTouchY, __ATOMIC_ACQUIRE);
}

std::uint8_t EmulatorSession::touchPressure() const noexcept {
    return impl_ == nullptr ? 128u
                            : atomicLoad(impl_->appliedTouchPressure, __ATOMIC_ACQUIRE);
}

std::uint8_t EmulatorSession::extraInputs() const noexcept {
    return impl_ == nullptr ? 0u
                            : atomicLoad(impl_->appliedExtraInputs, __ATOMIC_ACQUIRE);
}

}  // namespace duet::system
