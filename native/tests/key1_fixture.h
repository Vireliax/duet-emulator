#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "duet/cart/game_card.h"

// Test-side KEY1 helpers used to build encrypted secure-area fixtures.
// This is a separate copy of the documented published KEY1 schedule, not a
// cryptographically independent oracle: round-trip tests exercise the
// decryption path (ID check, block order, game-code handling, schedule
// preservation) against separately written call sites, while the test vectors
// in cart_tests anchor the schedule itself to external values.
namespace duet::test::key1 {

using KeyTable = std::array<std::uint8_t,
                            duet::cart::GameCardController::kKeyTableSize>;

inline std::uint32_t testLoadLe32(const std::uint8_t* bytes) {
    return static_cast<std::uint32_t>(bytes[0]) |
           (static_cast<std::uint32_t>(bytes[1]) << 8) |
           (static_cast<std::uint32_t>(bytes[2]) << 16) |
           (static_cast<std::uint32_t>(bytes[3]) << 24);
}

inline void testStoreLe32(std::uint8_t* bytes, std::uint32_t value) {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
    bytes[2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
    bytes[3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
}

inline std::uint32_t testByteSwap(std::uint32_t value) {
    return (value >> 24) | ((value >> 8) & 0xFF00u) |
           ((value << 8) & 0xFF0000u) | (value << 24);
}

inline void testKey1EncryptBlock(std::array<std::uint32_t, 0x412>& schedule,
                                 std::uint32_t words[2]) {
    std::uint32_t y = words[0];
    std::uint32_t x = words[1];
    for (unsigned i = 0u; i <= 0xFu; ++i) {
        const std::uint32_t z = schedule[i] ^ x;
        std::uint32_t nx = schedule[0x012u + ((z >> 24) & 0xFFu)];
        nx += schedule[0x112u + ((z >> 16) & 0xFFu)];
        nx ^= schedule[0x212u + ((z >> 8) & 0xFFu)];
        nx += schedule[0x312u + (z & 0xFFu)];
        nx ^= y;
        y = z;
        x = nx;
    }
    words[0] = x ^ schedule[0x10u];
    words[1] = y ^ schedule[0x11u];
}

inline void testKey1ApplyKeycode(std::array<std::uint32_t, 0x412>& schedule,
                                 std::uint32_t keycode[3], unsigned modulo) {
    testKey1EncryptBlock(schedule, &keycode[1]);
    testKey1EncryptBlock(schedule, &keycode[0]);
    for (unsigned i = 0u; i < 0x12u; ++i) {
        schedule[i] ^= testByteSwap(keycode[i % modulo]);
    }
    std::uint32_t scratch[2] = {0u, 0u};
    for (unsigned block = 0u; block < (0x1048u / 8u); ++block) {
        testKey1EncryptBlock(schedule, scratch);
        schedule[block * 2u] = scratch[1];
        schedule[block * 2u + 1u] = scratch[0];
    }
}

inline std::array<std::uint32_t, 0x412> testKey1Schedule(
    const KeyTable& table, std::uint32_t gameCode, bool level3) {
    std::array<std::uint32_t, 0x412> schedule{};
    for (std::size_t i = 0u; i < schedule.size(); ++i) {
        schedule[i] = testLoadLe32(table.data() + i * 4u);
    }
    std::uint32_t keycode[3] = {gameCode, gameCode / 2u, gameCode * 2u};
    testKey1ApplyKeycode(schedule, keycode, 2u);
    testKey1ApplyKeycode(schedule, keycode, 2u);
    if (level3) {
        keycode[1] *= 2u;
        keycode[2] /= 2u;
        testKey1ApplyKeycode(schedule, keycode, 2u);
    }
    return schedule;
}

inline std::array<std::uint8_t, 0x800> makePlainSecureArea() {
    std::array<std::uint8_t, 0x800> plain{};
    static constexpr std::uint8_t kId[8] = {
        'e', 'n', 'c', 'r', 'y', 'O', 'b', 'j'};
    std::memcpy(plain.data(), kId, sizeof(kId));
    for (std::size_t i = 8u; i < plain.size(); ++i) {
        plain[i] = static_cast<std::uint8_t>(
            (i * 37u + (i >> 8) * 11u + 1u) & 0xFFu);
    }
    return plain;
}

inline std::array<std::uint8_t, 0x800> encryptSecureArea(
    const std::array<std::uint8_t, 0x800>& plain, std::uint32_t gameCode,
    const KeyTable& table) {
    std::array<std::uint8_t, 0x800> encrypted{};
    auto schedule2 = testKey1Schedule(table, gameCode, false);
    {
        std::uint32_t words[2] = {testLoadLe32(plain.data()),
                                  testLoadLe32(plain.data() + 4u)};
        testKey1EncryptBlock(schedule2, words);
        testStoreLe32(encrypted.data(), words[0]);
        testStoreLe32(encrypted.data() + 4u, words[1]);
    }
    auto schedule3 = testKey1Schedule(table, gameCode, true);
    for (std::size_t offset = 8u; offset < plain.size(); offset += 8u) {
        std::uint32_t words[2] = {testLoadLe32(plain.data() + offset),
                                  testLoadLe32(plain.data() + offset + 4u)};
        testKey1EncryptBlock(schedule3, words);
        testStoreLe32(encrypted.data() + offset, words[0]);
        testStoreLe32(encrypted.data() + offset + 4u, words[1]);
    }
    return encrypted;
}

inline std::array<std::uint8_t, 0x800> makeEncryptedSecureArea(
    std::uint32_t gameCode, const KeyTable& table) {
    return encryptSecureArea(makePlainSecureArea(), gameCode, table);
}

}  // namespace duet::test::key1
