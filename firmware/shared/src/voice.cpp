// SPDX-License-Identifier: MIT
// File: "PGVC", u16 version (1), u16 number of lines, then for each line u32 sound,
// u32 where it starts, u32 samples. Then the packed sound, 16 kHz, low half-byte first.
#include <cstring>

#include "penguin/brain.h"

namespace penguin {
namespace {
constexpr int kSteps[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408,
    449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};
constexpr int kMove[8] = {-1, -1, -1, -1, 2, 4, 6, 8};
uint32_t le32(const uint8_t* p) {
  return p[0] | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
}  // namespace

bool Voice::load(const uint8_t* f, size_t size) {
  file_ = nullptr;
  count_ = 0;
  left_ = 0;
  if (size < 8 || memcmp(f, "PGVC\x01", 6)) return false;  // the version's high byte is 0
  const int n = f[6] | f[7] << 8;
  if (size < size_t(8 + 12 * n)) return false;
  for (int i = 0; i < n; ++i) {
    const uint32_t at = le32(f + 12 + 12 * i), samples = le32(f + 16 + 12 * i);
    if (at > size || (uint64_t(samples) + 1) / 2 > size - at) return false;
  }
  file_ = f;
  count_ = n;
  return true;
}

bool Voice::start(Sound s) {
  left_ = 0;
  for (int i = 0; i < count_; ++i) {
    const uint8_t* e = file_ + 8 + 12 * i;
    if (le32(e) != uint32_t(s)) continue;
    data_ = file_ + le32(e + 4);
    left_ = le32(e + 8);
    sample_ = step_ = 0;
    high_ = false;
    return left_ > 0;
  }
  return false;
}

void Voice::fill(int16_t* out, int n, float volume) {
  volume = volume > 1 ? 1 : volume > 0 ? volume : 0;
  for (int i = 0; i < n; ++i) {
    if (!left_) { out[i] = 0; continue; }
    const int code = high_ ? *data_++ >> 4 : *data_ & 15;
    high_ = !high_;
    --left_;
    const int step = kSteps[step_];
    int d = step >> 3;
    if (code & 4) d += step;
    if (code & 2) d += step >> 1;
    if (code & 1) d += step >> 2;
    sample_ += code & 8 ? -d : d;
    sample_ = sample_ > 32767 ? 32767 : sample_ < -32768 ? -32768 : sample_;
    step_ += kMove[code & 7];
    step_ = step_ < 0 ? 0 : step_ > 88 ? 88 : step_;
    out[i] = int16_t(float(sample_) * volume);
  }
}

}  // namespace penguin
