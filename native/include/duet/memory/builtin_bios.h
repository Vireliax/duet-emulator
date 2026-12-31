#pragma once

#include <cstddef>
#include <cstdint>

namespace duet::memory {

// Provenance of the BIOS image currently loaded into MemoryBus.
enum class BiosOrigin : std::uint8_t {
    None,
    User,
    BuiltIn,
};

// Built-in BIOS helper images: FreeBIOS NTR ARM9/ARM7 (BSD-2-Clause,
// Copyright (c) 2013 Gilead Kutnick), zero-padded to the exact 4 KiB / 16 KiB
// sizes mapped by Duet's MemoryBus. See THIRD_PARTY_NOTICES.md and the header
// of native/src/memory/builtin_bios.cpp. These are helper BIOS services, not a
// complete firmware-boot replacement.
inline constexpr std::size_t kBuiltinBiosArm9ImageLength = 1876u;
inline constexpr std::size_t kBuiltinBiosArm7ImageLength = 8240u;

const std::uint8_t* builtinArm9Bios() noexcept;
const std::uint8_t* builtinArm7Bios() noexcept;

}  // namespace duet::memory
