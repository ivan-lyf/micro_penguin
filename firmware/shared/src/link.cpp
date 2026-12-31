// SPDX-License-Identifier: MIT
#include "penguin/link.h"

#include <cmath>
#include <cstring>

#include "penguin/crc.h"

namespace penguin {
namespace {
enum : uint8_t { kTypeCommand = 1, kTypeStatus = 2 };
constexpr size_t kCommandLen = 9, kStatusLen = 10;

void put16(uint8_t* p, int v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
int get16(const uint8_t* p) { return int16_t(p[0] | p[1] << 8); }
int milli(float v) {
  if (!std::isfinite(v)) return 0;
  v *= 1000.f;
  return int(v > 32767.f ? 32767.f : v < -32767.f ? -32767.f : v);
}
size_t finish(uint8_t type, size_t n, uint8_t* o) {
  o[0] = 0xA5; o[1] = 0x5A; o[2] = type; o[3] = uint8_t(n);
  put16(o + 4 + n, crc16(o + 2, n + 2));
  return n + 6;
}
}  // namespace

size_t encode(const Command& c, uint8_t* o) {
  uint8_t* d = o + 4;
  d[0] = uint8_t(c.mode);
  put16(d + 1, milli(c.forward));
  put16(d + 3, milli(c.turn));
  put16(d + 5, milli(c.head));
  d[7] = uint8_t(c.gesture);
  d[8] = c.gesture_seq;
  return finish(kTypeCommand, kCommandLen, o);
}

size_t encode(const Status& s, uint8_t* o) {
  uint8_t* d = o + 4;
  d[0] = uint8_t(s.state);
  put16(d + 1, s.faults);
  put16(d + 3, milli(s.volts));
  put16(d + 5, milli(s.tilt));
  put16(d + 7, int(s.hottest * 10));
  d[9] = uint8_t(s.battery_low | s.has_policy << 1);
  return finish(kTypeStatus, kStatusLen, o);
}

LinkParser::Kind LinkParser::feed(uint8_t byte) {
  b_[n_++] = byte;
  // Drop bytes until what we hold could be the start of a message. Dropping one at
  // a time means a real message inside a damaged one is still found.
  for (;;) {
    const bool bad = (n_ > 0 && b_[0] != 0xA5) || (n_ > 1 && b_[1] != 0x5A) ||
                     (n_ > 3 && !((b_[2] == kTypeCommand && b_[3] == kCommandLen) ||
                                  (b_[2] == kTypeStatus && b_[3] == kStatusLen)));
    if (!bad) {
      if (n_ < 4 || n_ < b_[3] + 6u) return kNothing;
      const size_t len = b_[3];
      if (uint16_t(get16(b_ + 4 + len)) == crc16(b_ + 2, len + 2)) {
        const uint8_t* d = b_ + 4;
        const Kind kind = b_[2] == kTypeCommand ? kCommand : kStatus;
        n_ = 0;
        if (kind == kCommand) {
          if (d[0] > uint8_t(Mode::kRest) || d[7] > uint8_t(Gesture::kWiggle)) return kNothing;
          cmd_ = {Mode(d[0]), get16(d + 1) / 1000.f, get16(d + 3) / 1000.f,
                  get16(d + 5) / 1000.f, Gesture(d[7]), d[8]};
        } else {
          if (d[0] > uint8_t(State::kStopped)) return kNothing;
          status_.state = State(d[0]);
          status_.faults = uint16_t(get16(d + 1));
          status_.volts = get16(d + 3) / 1000.f;
          status_.tilt = get16(d + 5) / 1000.f;
          status_.hottest = get16(d + 7) / 10.f;
          status_.battery_low = d[9] & 1;
          status_.has_policy = d[9] & 2;
        }
        return kind;
      }
    }
    memmove(b_, b_ + 1, --n_);
    if (n_ == 0) return kNothing;
  }
}

}  // namespace penguin
