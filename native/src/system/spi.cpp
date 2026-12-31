#include "duet/system/spi.h"

namespace duet::system {

void SpiController::attachPowerman(Powerman* powerman) noexcept {
    if (powerman_ != nullptr && powermanSelected_) {
        releasePowerman();
    }
    powerman_ = powerman;
}

void SpiController::attachFirmware(firmware::Firmware* firmware) noexcept {
    if (firmware_ != nullptr && firmwareSelected_) {
        releaseFirmware();
    }
    firmware_ = firmware;
}

void SpiController::attachTouchscreen(Touchscreen* touchscreen) noexcept {
    if (touchscreen_ != nullptr && touchscreenSelected_) {
        releaseTouchscreen();
    }
    touchscreen_ = touchscreen;
}

void SpiController::attachIrq(IrqCallback callback, void* context) noexcept {
    irqCallback_ = callback;
    irqContext_ = context;
}

void SpiController::releasePowerman() noexcept {
    if (powerman_ != nullptr && powermanSelected_) {
        powerman_->setChipSelect(false);
    }
    powermanSelected_ = false;
}

void SpiController::releaseFirmware() noexcept {
    if (firmware_ != nullptr && firmwareSelected_) {
        firmware_->setChipSelect(false);
    }
    firmwareSelected_ = false;
}

void SpiController::releaseTouchscreen() noexcept {
    if (touchscreen_ != nullptr && touchscreenSelected_) {
        touchscreen_->setChipSelect(false);
    }
    touchscreenSelected_ = false;
}

void SpiController::reset() noexcept {
    if (powerman_ != nullptr) {
        powerman_->reset();
    }
    if (firmware_ != nullptr) {
        firmware_->resetFlashDevice();
    }
    if (touchscreen_ != nullptr) {
        touchscreen_->reset();
    }
    powermanSelected_ = false;
    firmwareSelected_ = false;
    touchscreenSelected_ = false;
    cnt_ = 0u;
    busy_ = false;
    transferDevice_ = 0u;
    lastReceived_ = 0u;
    currentCycle_ = 0u;
    busyUntil_ = 0u;
}

void SpiController::writeSpiCnt(std::uint16_t value) noexcept {
    const std::uint16_t next = static_cast<std::uint16_t>(value & kSpiCntWriteMask);
    cnt_ = static_cast<std::uint16_t>((cnt_ & kSpiCntBusy) | next);

    // Disabling the host or selecting a different device deselects an idle
    // chip so any held command is committed. Merely clearing the hold bit
    // while idle does not immediately deselect it.
    if (!busy_) {
        const bool enabled = (cnt_ & kSpiCntEnable) != 0u;
        if (powermanSelected_ && (!enabled || device() != kPowermanDevice)) {
            releasePowerman();
        }
        if (firmwareSelected_ && (!enabled || device() != kFirmwareDevice)) {
            releaseFirmware();
        }
        if (touchscreenSelected_ &&
            (!enabled || device() != kTouchscreenDevice)) {
            releaseTouchscreen();
        }
    }
}

std::uint8_t SpiController::readSpiData() const noexcept {
    if ((cnt_ & kSpiCntEnable) == 0u || busy_) {
        return 0u;
    }
    return lastReceived_;
}

void SpiController::writeSpiData(std::uint8_t value) noexcept {
    if ((cnt_ & kSpiCntEnable) == 0u || busy_) {
        return;
    }

    busy_ = true;
    transferDevice_ = static_cast<std::uint8_t>(device());
    lastReceived_ = 0xFFu;

    const std::uint32_t delay = 64u << (cnt_ & 0x3u);
    busyUntil_ = currentCycle_ + delay;

    if (transferDevice_ == kPowermanDevice && powerman_ != nullptr) {
        if (!powermanSelected_ || !powerman_->chipSelected()) {
            powerman_->setChipSelect(true);
            powermanSelected_ = true;
        }
        lastReceived_ = powerman_->transfer(value);
    } else if (transferDevice_ == kFirmwareDevice && firmware_ != nullptr &&
        firmware_->loaded()) {
        if (!firmwareSelected_ || !firmware_->chipSelected()) {
            firmware_->setChipSelect(true);
            firmwareSelected_ = true;
        }
        lastReceived_ = firmware_->transfer(value);
    } else if (transferDevice_ == kTouchscreenDevice &&
               touchscreen_ != nullptr) {
        if (!touchscreenSelected_ || !touchscreen_->chipSelected()) {
            touchscreen_->setChipSelect(true);
            touchscreenSelected_ = true;
        }
        lastReceived_ = touchscreen_->transfer(value);
    }
}

void SpiController::tick(std::uint64_t cycle) noexcept {
    currentCycle_ = cycle;
    if (!busy_ || cycle < busyUntil_) {
        return;
    }
    busy_ = false;

    const bool enabled = (cnt_ & kSpiCntEnable) != 0u;
    const bool hold = (cnt_ & 0x0800u) != 0u;

    if (powermanSelected_) {
        const bool sameDevice =
            device() == kPowermanDevice && transferDevice_ == kPowermanDevice;
        if (!enabled || !hold || !sameDevice) {
            releasePowerman();
        }
    }
    if (firmwareSelected_) {
        const bool sameDevice =
            device() == kFirmwareDevice && transferDevice_ == kFirmwareDevice;
        if (!enabled || !hold || !sameDevice) {
            releaseFirmware();
        }
    }
    if (touchscreenSelected_) {
        const bool sameDevice = device() == kTouchscreenDevice &&
                                transferDevice_ == kTouchscreenDevice;
        if (!enabled || !hold || !sameDevice) {
            releaseTouchscreen();
        }
    }

    if ((cnt_ & 0x4000u) != 0u && irqCallback_ != nullptr) {
        irqCallback_(irqContext_);
    }
}

}  // namespace duet::system
