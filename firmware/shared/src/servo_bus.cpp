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
// This servo family sends the high byte first.
int be16(const uint8_t* p) { return p[0] << 8 | p[1]; }
}  // namespace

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

size_t sync_goals(const uint8_t* ids, const int* steps, int n, uint8_t* out) {
  uint8_t d[kMaxPacket - 6];
  if (n < 1 || size_t(2 + 7 * n) > sizeof d) return 0;
  d[0] = kRegGoal;
  d[1] = 6;  // position, time, speed: two bytes each
  for (int i = 0; i < n; ++i) {
    uint8_t* p = d + 2 + 7 * i;
    p[0] = ids[i];
    p[1] = uint8_t(steps[i] >> 8);
    p[2] = uint8_t(steps[i]);
    p[3] = p[4] = p[5] = p[6] = 0;  // time 0, speed 0: as fast as possible
  }
  return frame(kBroadcast, kSyncWrite, d, 2u + 7u * n, out);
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

bool parse_feedback(const uint8_t* buf, size_t len, uint8_t id, Feedback* out) {
  uint8_t d[kFeedbackLen], err;
  if (!parse_reply(buf, len, id, d, kFeedbackLen, &err)) return false;
  const int pos = be16(d), load = be16(d + 4);
  if (pos > 1023) return false;
  out->position = pos;
  out->load = float(load & 0x3FF) / 1000.f * (load & 0x400 ? -1.f : 1.f);
  out->volts = d[6] * 0.1f;
  out->celsius = d[7];
  out->error = err;
  return true;
}

int to_steps(int j, float rad) {
  const auto& s = cfg::kJoints[j];
  if (!(rad > s.min)) rad = s.min;  // written this way so NaN is caught too
  if (rad > s.max) rad = s.max;
  const float v = cfg::kServoCentre + s.dir * (rad + s.trim) * cfg::kServoStepsPerRad;
  const int steps = int(lroundf(v));
  return steps < 0 ? 0 : steps > 1023 ? 1023 : steps;
}

float to_rad(int j, int steps) {
  const auto& s = cfg::kJoints[j];
  return s.dir * float(steps - cfg::kServoCentre) / cfg::kServoStepsPerRad - s.trim;
}

}  // namespace scs
}  // namespace penguin
