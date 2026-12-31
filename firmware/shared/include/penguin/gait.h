// SPDX-License-Identifier: MIT
// A built-in waddle, for testing the robot before there is a trained policy.
//
// It repeats a fixed motion and adds a little balance: lean one way and the ankles
// and hips push back. The numbers came from a computer search in simulation. It is
// slow and careful. The trained policy should do much better.
#pragma once
#include "penguin/attitude.h"
namespace penguin {
class Gait {
 public:
  void reset() { t_ = 0; amount_ = 0; }
  // forward is 0 or 1. turn is -1 (right) to 1 (left). Both 0 means come to rest,
  // then stand and balance. Writes six joint angles.
  void step(float forward, float turn, Vec3 up, Vec3 gyro, float dt, float* target);
 private:
  float t_ = 0, amount_ = 0, forward_ = 0, turn_ = 0;
};
}  // namespace penguin
