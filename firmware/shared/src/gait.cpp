// SPDX-License-Identifier: MIT
#include "penguin/gait.h"

#include <cmath>

namespace penguin {
namespace {
constexpr float kTwoPi = 6.2831853f;
constexpr float kHz = 1.80283f;
constexpr float kRoll = 0.08503f, kOff = 0.0584f;           // side to side rocking
constexpr float kStride = 0.13749f, kStridePhase = 3.12226f;  // legs swinging
constexpr float kAnkle = -0.09805f, kAnklePhase = -2.40289f;
constexpr float kLean = -0.19716f, kTrim = -0.24083f;       // posture while walking
constexpr float kStandLean = -0.17959f, kStandTrim = -0.24579f;
constexpr float kTurnStride = -0.06473f, kTurnLean = -0.26677f;
constexpr float kTurnRoll = 0.19621f, kTurnAnkle = -0.08204f;
// Balance: how hard to push back against a lean, and against tipping speed.
constexpr float kPitchP = -0.76584f, kPitchD = 0.04978f;
constexpr float kRollP = -0.56794f, kRollD = -0.02394f;
}  // namespace

void Gait::step(float forward, float turn, Vec3 up, Vec3 gyro, float dt, float* q) {
  const bool move = forward != 0 || turn != 0;
  if (move) { forward_ = forward; turn_ = turn; }  // remembered while slowing down
  const float a = amount_, w = kTwoPi * kHz * t_;
  const float s = sinf(w), h = sinf(w + kStridePhase);
  const float ankle = a * kAnkle * sinf(w + kAnklePhase);
  const float hl = a * (kStride * forward_ + kTurnStride * turn_) * h;
  const float hr = -a * (kStride * forward_ - kTurnStride * turn_) * h;
  const float lean = kStandLean + a * (kLean - kStandLean);
  const float trim = kStandTrim + a * (kTrim - kStandTrim);
  const float ds = a * kTurnLean * turn_, da = a * kTurnAnkle * turn_;
  const float push = kPitchP * up.x + kPitchD * gyro.y;
  const float roll = a * (kRoll * s + kTurnRoll * turn_) + kRollP * up.y + kRollD * gyro.x;
  q[0] = roll + kOff;
  q[1] = -hl + lean + ds;
  q[2] = hl + ankle + trim - lean - ds + da + push;
  q[3] = roll - kOff;
  q[4] = -hr + lean - ds;
  q[5] = hr - ankle + trim - lean + ds - da + push;
  t_ += dt;
  amount_ += move ? dt : -dt;  // one second to start or stop
  if (amount_ > 1) amount_ = 1;
  if (amount_ <= 0) amount_ = t_ = 0;
}
}  // namespace penguin
