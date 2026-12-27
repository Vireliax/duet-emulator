#pragma once

#include <cstdint>

namespace duet::test {

// ARM CP15 MRC/MCR encoding (ARM ARM A4.1.20/A4.1.29):
//   cond(31:28) 1110(27:24) opcode_1(23:21) L(20) CRn(19:16) Rd(15:12)
//   1111(11:8) opcode_2(7:5) 1(4) CRm(3:0)
// L = 1 reads the coprocessor into Rd (MRC); L = 0 writes Rd to it (MCR).
constexpr std::uint32_t cp15Transfer(std::uint32_t cond, bool read, std::uint32_t opcode1,
                                     std::uint32_t rd, std::uint32_t crn, std::uint32_t crm,
                                     std::uint32_t opcode2) {
    return (cond << 28) | 0x0E000010u | ((opcode1 & 7u) << 21) | (read ? (1u << 20) : 0u) |
           ((crn & 0xFu) << 16) | ((rd & 0xFu) << 12) | (15u << 8) | ((opcode2 & 7u) << 5) |
           (crm & 0xFu);
}

constexpr std::uint32_t mrcP15(std::uint32_t rd, std::uint32_t crn, std::uint32_t crm,
                               std::uint32_t opcode2, std::uint32_t cond = 0xEu,
                               std::uint32_t opcode1 = 0u) {
    return cp15Transfer(cond, true, opcode1, rd, crn, crm, opcode2);
}

constexpr std::uint32_t mcrP15(std::uint32_t rd, std::uint32_t crn, std::uint32_t crm,
                               std::uint32_t opcode2, std::uint32_t cond = 0xEu,
                               std::uint32_t opcode1 = 0u) {
    return cp15Transfer(cond, false, opcode1, rd, crn, crm, opcode2);
}

// Generic coprocessor MRC/MCR for any coprocessor number (to test that only
// CP15 is decoded as the system control coprocessor).
constexpr std::uint32_t coprocessorTransfer(std::uint32_t cond, bool read, std::uint32_t opcode1,
                                            std::uint32_t rd, std::uint32_t crn,
                                            std::uint32_t coprocessor, std::uint32_t crm,
                                            std::uint32_t opcode2) {
    return (cond << 28) | 0x0E000010u | ((opcode1 & 7u) << 21) | (read ? (1u << 20) : 0u) |
           ((crn & 0xFu) << 16) | ((rd & 0xFu) << 12) | ((coprocessor & 0xFu) << 8) |
           ((opcode2 & 7u) << 5) | (crm & 0xFu);
}

}  // namespace duet::test
