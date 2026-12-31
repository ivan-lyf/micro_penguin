// SPDX-License-Identifier: MIT
#include "penguin/tilt_check.h"

#include <cmath>

namespace penguin {

void TiltCheck::step(Vec3 up) {
  if (stage_ >= kPassed) return;
  // Which position is this? 0 means none of them clearly.
  enum { kUnclear, kIsFlat, kIsFront, kIsLeft, kIsOther };
  const float x = std::fabs(up.x), y = std::fabs(up.y);
  int now = kUnclear;
  if (up.z < -0.5f) now = kIsOther;                          // upside down
  else if (x < 0.15f && y < 0.15f) now = kIsFlat;
  else if (x > 0.25f && y < x / 2) now = up.x > 0 ? kIsFront : kIsOther;
  else if (y > 0.25f && x < y / 2) now = up.y > 0 ? kIsLeft : kIsOther;
  held_ = now == seen_ ? held_ + 1 : 0;
  seen_ = now;
  if (now == kUnclear || held_ < 50) return;  // hold it for a second

  if (now == kIsFlat) {
    was_flat_ = true;
    if (stage_ == kFlat) stage_ = kFront;
  } else if (stage_ == kFlat) {
    stage_ = kWrong;
  } else if (was_flat_) {  // the penguin was put down since the last step
    const bool right = now == (stage_ == kFront ? kIsFront : kIsLeft);
    stage_ = !right ? kWrong : stage_ == kFront ? kLeft : kPassed;
    was_flat_ = false;
  }
}

}  // namespace penguin
