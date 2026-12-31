// SPDX-License-Identifier: MIT
// Which way is up?
//
// The gyro is smooth but drifts. The accelerometer knows "down" on average, but
// every footstep shakes it. So we turn our idea of "up" with the gyro, and let
// the accelerometer pull it back slowly. This is a complementary filter.
#pragma once
namespace penguin {

struct Vec3 { float x, y, z; };

class Attitude {
 public:
  // gyro in rad/s and accel in g, both in the body frame.
  void update(Vec3 gyro, Vec3 accel, float dt);
  bool ready() const { return calibrated_; }
  Vec3 up() const { return up_; }              // unit vector, body frame
  Vec3 gyro() const { return gyro_; }          // resting offset removed
  float tilt() const;                          // rad from upright
  void reset() { *this = Attitude(); }

 private:
  Vec3 up_{0, 0, 1}, gyro_{0, 0, 0}, bias_{0, 0, 0}, sum_{0, 0, 0}, first_{0, 0, 0};
  int n_ = 0;
  float t_ = 0;
  bool calibrated_ = false;
};

}  // namespace penguin
