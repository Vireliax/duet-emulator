#pragma once

#include <cstddef>
#include <cstdint>

#include "duet/audio/sound.h"
#include "duet/system/boot.h"
#include "duet/video/frame_buffer.h"

namespace duet::system {

// Result codes shared by the platform-neutral session loader and the Android
// adapter. Names are stable lowercase identifiers for tests and diagnostics.
enum class SessionError : std::uint8_t {
    None,
    NullData,
    EmptyData,
    TooLarge,
    IoError,
    RomTooSmall,
    RomHeaderCrc,
    RomLayout,
    FirmwareWrongSize,
    FirmwareInvalid,
    Bios7WrongSize,
    Bios9WrongSize,
    Busy,
    NotRunning,
    NotPaused,
    InvalidBootMode,
    MissingFirmware,
    MissingBios,
    MissingRom,
    InvalidCartridge,
    BootFailed,
    ThreadCreateFailed,
    KeyTableWrongSize,
    // Explicit Firmware boot was requested but at least one loaded asset is
    // Duet's built-in fallback (or otherwise not a user-supplied authentic
    // image). Built-ins only support the direct-boot path.
    FirmwareBootUnsupported,
};

const char* sessionErrorName(SessionError error) noexcept;

// A continuous emulator session around one Machine.
//
// The session does not add a second scheduler: its worker thread repeatedly
// calls Machine::runMasterCycles() in short fixed slices and only paces the
// host wall clock around that existing master timeline. All emulation state,
// including input application, is touched only by the worker thread or while
// the worker is stopped/parked. Asset loading and boot validation happen
// before the worker starts; failed loads/boots leave the machine unchanged.
// ROMs are mounted as a non-owning view (the caller keeps the bytes alive
// until clearRom()/destruction), while firmware and BIOS images are copied
// once into the existing Machine-owned storage.
//
// The session is both the FrameSink and AudioSink. onFrame() snapshots both
// Engine A and Engine B into reusable staging buffers for non-blocking UI
// copies; onAudioFrame() pushes into a lock-free SPSC ring drained by the
// platform audio thread. The worker never calls into Android/JNI.
class EmulatorSession final : public video::FrameSink, public audio::AudioSink {
public:
    static constexpr std::uint32_t kAudioRingFrames = 1u << 14u;

    enum class State : std::uint8_t {
        Idle,
        Running,
        Paused,
    };

    EmulatorSession() noexcept;
    ~EmulatorSession() override;

    EmulatorSession(const EmulatorSession&) = delete;
    EmulatorSession& operator=(const EmulatorSession&) = delete;
    EmulatorSession(EmulatorSession&&) = delete;
    EmulatorSession& operator=(EmulatorSession&&) = delete;

    // --- User-supplied assets (only while Idle) ----------------------------
    // ROM is validated (size, header CRC, boot layout) before it replaces the
    // current view. The bytes must outlive the view; no ROM copy is made.
    SessionError loadRom(const std::uint8_t* data, std::size_t size) noexcept;
    void clearRom() noexcept;

    // Firmware/BIOS validation is performed before the Machine-owned copy is
    // touched; a rejected image leaves any previous image in place.
    SessionError loadFirmware(const std::uint8_t* data, std::size_t size) noexcept;
    void clearFirmware() noexcept;
    SessionError loadArm7Bios(const std::uint8_t* data, std::size_t size) noexcept;
    SessionError loadArm9Bios(const std::uint8_t* data, std::size_t size) noexcept;

    // User-supplied KEY1 key table (exactly 0x1048 bytes). Used to decrypt
    // KEY1 commands and the secure area during direct boot.
    SessionError loadKeyTable(const std::uint8_t* data, std::size_t size) noexcept;
    void clearKeyTable() noexcept;

    bool hasRom() const noexcept;
    bool hasFirmware() const noexcept;
    bool hasArm7Bios() const noexcept;
    bool hasArm9Bios() const noexcept;
    bool hasKeyTable() const noexcept;
    // True only when the loaded asset is Duet's built-in replacement. User
    // uploads always take precedence and report false here.
    bool firmwareBuiltIn() const noexcept;
    bool arm7BiosBuiltIn() const noexcept;
    bool arm9BiosBuiltIn() const noexcept;
    firmware::FirmwareError lastFirmwareError() const noexcept;

    // --- Boot and continuous execution -------------------------------------
    // Validates the requirements for the selected path without changing any
    // machine state. Auto requires a validated ROM and resolves to direct boot
    // with built-in firmware/BIOS fallback. Direct requires a loaded firmware
    // image (user or built-in) and a validated ROM. Firmware requires loaded
    // user-supplied firmware and both user-supplied BIOS images.
    SessionError checkBoot(BootMode mode) const noexcept;

    // Boots using the existing Machine/BootController path and starts the
    // continuous worker thread. For Auto, missing firmware/BIOS images are
    // filled from Duet's built-ins before booting direct; user-supplied
    // assets are left untouched. Explicit Firmware rejects built-in assets
    // with FirmwareBootUnsupported. On failure no thread is left running and
    // the machine is not left in a partially booted state.
    SessionError start(BootMode mode) noexcept;

    // Parks the worker between slices and releases all held inputs in the
    // Machine before returning. Safe to call only when not already Idle.
    SessionError pause() noexcept;
    SessionError resume() noexcept;

    // Stops and joins the worker, releases inputs, and resets the machine to
    // its idle state while retaining loaded assets and sinks.
    SessionError stop() noexcept;

    State state() const noexcept;
    bool isRunning() const noexcept { return state() == State::Running; }

    // --- Boot diagnostics ---------------------------------------------------
    BootMode bootMode() const noexcept;
    BootStage bootStage() const noexcept;
    BootError bootError() const noexcept;

    // --- Video --------------------------------------------------------------
    // FrameSink entry point: runs synchronously on the worker thread at the
    // existing VBlank point. Copies Engine A (the supplied primary frame) and
    // Engine B into reusable staged buffers; no per-frame allocation.
    void onFrame(const video::FrameBuffer& frame) override;

    // Number of completed frames snapshotted since start(). Atomic snapshot
    // for UI frame pacing.
    std::uint64_t frameSequence() const noexcept;

    // Copies the latest staged frame for Renderer::kEngineA or kEngineB into
    // dest with the given stride in 32-bit pixels. When swapRedBlue is true
    // the host 0xAARRGGBB pixels are converted to Android RGBA byte order.
    // Returns false when no frame has been captured since start().
    bool copyFrame(unsigned engine, std::uint32_t* dest,
                   std::uint32_t destStridePixels, bool swapRedBlue) noexcept;

    // --- Audio --------------------------------------------------------------
    // AudioSink entry point: pushes one stereo frame into the fixed ring on
    // the worker thread, dropping the newest frame when full.
    void onAudioFrame(const audio::StereoFrame& frame) override;

    // Drains up to maxFrames stereo frames as interleaved signed L/R samples.
    // Called from the platform audio thread; single consumer only.
    std::uint32_t drainAudio(std::int16_t* dest, std::uint32_t maxFrames) noexcept;

    // Discards queued audio. Call only while no drain and no producer (paused
    // or stopped) are active.
    void clearAudio() noexcept;
    std::uint32_t droppedAudioFrames() const noexcept;

    // --- Input --------------------------------------------------------------
    // Bit i set means button i is held (Keypad::Button A=0..L=9). The worker
    // applies the mask at its next safe slice boundary; Keypad keeps its
    // active-low KEYINPUT encoding.
    void setButtons(std::uint16_t pressedMask) noexcept;
    // Pressure is a 1..255 contact-strength hint (0 becomes 1 while active)
    // used for the emulated touchscreen's Z2 reading (Z1 depends only on X);
    // it does not affect the X/Y coordinates or pen-down state.
    void setTouch(bool active, std::uint16_t x, std::uint16_t y,
                  std::uint8_t pressure = 128u) noexcept;
    // Extra ARM7 EXTKEYIN inputs carried as a bit mask (see kExtraInput*).
    // Bits are host flags: bit 0 X pressed, bit 1 Y pressed, bit 2 DEBUG
    // pressed, bit 3 hinge closed. Applied by the worker at a slice boundary.
    static constexpr std::uint8_t kExtraInputX = 1u << 0u;
    static constexpr std::uint8_t kExtraInputY = 1u << 1u;
    static constexpr std::uint8_t kExtraInputDebug = 1u << 2u;
    static constexpr std::uint8_t kExtraInputHingeClosed = 1u << 3u;
    static constexpr std::uint8_t kExtraInputMask = 0x0Fu;
    void setExtraInputs(std::uint8_t mask) noexcept;
    void releaseInputs() noexcept;

    // Applied input state observed by the worker (test/diagnostic helpers).
    std::uint16_t keyInput() const noexcept;
    bool touchActive() const noexcept;
    std::uint16_t touchX() const noexcept;
    std::uint16_t touchY() const noexcept;
    std::uint8_t touchPressure() const noexcept;
    std::uint8_t extraInputs() const noexcept;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace duet::system
