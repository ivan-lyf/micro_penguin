// SPDX-License-Identifier: MIT
#pragma once
#include <cstddef>
#include <cstdint>
namespace penguin {
// Same result as Python's zlib.crc32.
inline uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; ++i) c = c >> 1 ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}
inline uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c = uint16_t(c ^ uint16_t(*p++ << 8));
    for (int i = 0; i < 8; ++i) c = uint16_t(c & 0x8000 ? c << 1 ^ 0x1021 : c << 1);
  }
  return c;
}
}  // namespace penguin
