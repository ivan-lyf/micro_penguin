// SPDX-License-Identifier: MIT
#include "penguin/attitude.h"

#include <cmath>

namespace penguin {
namespace {
constexpr float kCalSeconds = 1.0f;   // must lie still for this long at start-up
constexpr float kCalMove = 0.05f;     // rad/s of wobble allowed meanwhile
constexpr float kMaxBias = 0.5f;      // the sensor's resting error should be below this
// 1/s: how fast the accelerometer corrects. Footsteps push it about, and at 1.0 that
// tilted the estimate by up to 10 degrees and made the trained walk fall over in
// simulation. When everything is still it can be trusted more.
constexpr float kPull = 0.2f, kPullStill = 2.0f;
// 1/s^2: how fast a steady disagreement is blamed on the gyro. Its resting error wanders
// as the chip warms up, and would otherwise look like a lean of a few degrees.
constexpr float kLearnBias = 0.02f;
float len(Vec3 v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }
}  // namespace

void Attitude::update(Vec3 g, Vec3 a, float dt) {
  const float an = len(a);
  if (!std::isfinite(an) || !std::isfinite(len(g))) return;
  if (!calibrated_) {
    if (n_ == 0) first_ = g;
    const Vec3 d{g.x - first_.x, g.y - first_.y, g.z - first_.z};
    if (len(d) > kCalMove || len(g) > kMaxBias || an < 0.8f || an > 1.2f) {
      n_ = 0;
      t_ = 0;
      sum_ = {0, 0, 0};
      return;
    }
    sum_ = {sum_.x + g.x, sum_.y + g.y, sum_.z + g.z};
    ++n_;
    t_ += dt;
    if (t_ >= kCalSeconds) {
      bias_ = {sum_.x / n_, sum_.y / n_, sum_.z / n_};
      up_ = {a.x / an, a.y / an, a.z / an};
      calibrated_ = true;
    }
    return;
  }
  gyro_ = {g.x - bias_.x, g.y - bias_.y, g.z - bias_.z};
  const Vec3 w = gyro_, u = up_;
  Vec3 v{u.x + (u.y * w.z - u.z * w.y) * dt,   // up seen from the turning body
         u.y + (u.z * w.x - u.x * w.z) * dt,
         u.z + (u.x * w.y - u.y * w.x) * dt};
  if (an > 0.7f && an < 1.3f) {  // ignore it during hard knocks
    const bool still = len(w) < 0.03f && an > 0.97f && an < 1.03f;
    const float k = (still ? kPullStill : kPull) * dt;
    const Vec3 m{a.x / an, a.y / an, a.z / an};
    const float learn = kLearnBias * dt;
    bias_.x -= learn * (m.y * v.z - m.z * v.y);
    bias_.y -= learn * (m.z * v.x - m.x * v.z);
    bias_.z -= learn * (m.x * v.y - m.y * v.x);
    v.x += k * (a.x / an - v.x);
    v.y += k * (a.y / an - v.y);
    v.z += k * (a.z / an - v.z);
  }
  const float n = len(v);
  if (n > 0.1f) up_ = {v.x / n, v.y / n, v.z / n};
}

float Attitude::tilt() const {
  const float c = up_.z > 1.f ? 1.f : up_.z < -1.f ? -1.f : up_.z;
  return acosf(c);
}

}  // namespace penguin
