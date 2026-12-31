// SPDX-License-Identifier: MIT
#include "penguin/servo_bus.h"

#include <cmath>
#include <cstring>

#include "penguin_config.h"

namespace penguin {
namespace scs {
namespace {
enum : uint8_t { kPing = 1, kRead = 2, kWrite = 3, kSyncWrite = 0x83 };

uint8_t checksum(const uint8_t* p, size_t n) {
  uint8_t s = 0;
  while (n--) s = uint8_t(s + *p++);
  return uint8_t(~s);
}

size_t frame(uint8_t id, uint8_t inst, const uint8_t* data, size_t n, uint8_t* out) {
  out[0] = out[1] = 0xFF;
  out[2] = id;
  out[3] = uint8_t(n + 2);
  out[4] = inst;
  if (n) memcpy(out + 5, data, n);
  out[5 + n] = checksum(out + 2, n + 3);
  return n + 6;
}
}  // namespace

void put16(const cfg::ServoType& type, int value, uint8_t* out) {
  out[type.low_byte_first ? 0 : 1] = uint8_t(value);
  out[type.low_byte_first ? 1 : 0] = uint8_t(value >> 8);
}
int get16(const cfg::ServoType& type, const uint8_t* p) {
  return type.low_byte_first ? p[1] << 8 | p[0] : p[0] << 8 | p[1];
}

const cfg::ServoType& type_of(uint8_t id) {
  for (const auto& j : cfg::kJoints)
    if (j.id == id) return j.type;
  return cfg::kLegServo;
}

size_t ping(uint8_t id, uint8_t* out) { return frame(id, kPing, nullptr, 0, out); }

size_t read(uint8_t id, uint8_t reg, uint8_t count, uint8_t* out) {
  const uint8_t d[2] = {reg, count};
  return frame(id, kRead, d, 2, out);
}

size_t write(uint8_t id, uint8_t reg, const uint8_t* data, uint8_t count, uint8_t* out) {
  uint8_t d[32];
  if (count > sizeof d - 1) return 0;
  d[0] = reg;
  memcpy(d + 1, data, count);
  return frame(id, kWrite, d, count + 1u, out);
}

// Only the position is sent, not a time or speed: on some servos speed 0 means "as fast
// as possible" and on others it means "stop". Each servo picks out its own two bytes, so
// both byte orders fit in one message.
size_t sync_goals(const int* joints, const int* steps, int n, uint8_t* out) {
  uint8_t d[kMaxPacket - 6];
  if (n < 1 || size_t(2 + 3 * n) > sizeof d) return 0;
  d[0] = kRegGoal;
  d[1] = 2;
  for (int i = 0; i < n; ++i) {
    const auto& j = cfg::kJoints[joints[i]];
    d[2 + 3 * i] = j.id;
    put16(j.type, steps[i], d + 3 + 3 * i);
  }
  return frame(kBroadcast, kSyncWrite, d, 2u + 3u * n, out);
}

size_t sync_torque(const uint8_t* ids, const bool* on, int n, uint8_t* out) {
  uint8_t d[kMaxPacket - 6];
  if (n < 1 || size_t(2 + 2 * n) > sizeof d) return 0;
  d[0] = kRegTorque;
  d[1] = 1;
  for (int i = 0; i < n; ++i) {
    d[2 + 2 * i] = ids[i];
    d[3 + 2 * i] = on[i];
  }
  return frame(kBroadcast, kSyncWrite, d, 2u + 2u * n, out);
}

bool parse_reply(const uint8_t* b, size_t len, uint8_t id, uint8_t* data, size_t count,
                 uint8_t* error) {
  if (len != reply_size(count) || b[0] != 0xFF || b[1] != 0xFF || b[2] != id ||
      b[3] != count + 2 || b[len - 1] != checksum(b + 2, len - 3))
    return false;
  if (error) *error = b[4];
  if (count) memcpy(data, b + 5, count);
  return true;
}

bool parse_feedback(const uint8_t* buf, size_t len, uint8_t id, const cfg::ServoType& type,
                    Feedback* out) {
  uint8_t d[kFeedbackLen], err;
  if (!parse_reply(buf, len, id, d, kFeedbackLen, &err)) return false;
  const int pos = get16(type, d), load = get16(type, d + 4);
  if (pos > type.last_step) return false;
  out->position = pos;
  out->load = float(load & 0x3FF) / 1000.f * (load & 0x400 ? -1.f : 1.f);
  out->volts = d[6] * 0.1f;
  out->celsius = d[7];
  out->error = err | d[9];  // the maker only promises the bits in the second one
  return true;
}

const char* parse_protection(const uint8_t d[3], uint8_t switches, Protection* out) {
  *out = {(switches & 32) != 0, d[2] * 0.01f, d[1] * 10, d[0] * 0.01f};
  if (!out->on) return "is off";
  if (d[2] < 20 || d[2] > 100 || d[1] < 20 || d[1] == 255 || d[0] > 100) return "can't be right";
  return nullptr;
}

static float fix[cfg::kNumServos];
void set_fix(int j, float rad) {
  fix[j] = !(rad > -cfg::kMaxFlipperFix) ? -cfg::kMaxFlipperFix : rad > cfg::kMaxFlipperFix ? cfg::kMaxFlipperFix : rad;
}

int to_steps(int j, float rad) {
  const auto& s = cfg::kJoints[j];
  if (!(rad > s.reach_min)) rad = s.reach_min;  // written this way so NaN is caught too
  if (rad > s.reach_max) rad = s.reach_max;
  const float v = s.type.centre + s.dir * (rad + s.trim - fix[j]) * s.type.steps_per_rad;
  const int steps = int(lroundf(v));
  return steps < 0 ? 0 : steps > s.type.last_step ? s.type.last_step : steps;
}

float to_rad(int j, int steps) {
  const auto& s = cfg::kJoints[j];
  return s.dir * float(steps - s.type.centre) / s.type.steps_per_rad - s.trim + fix[j];
}

}  // namespace scs
}  // namespace penguin
