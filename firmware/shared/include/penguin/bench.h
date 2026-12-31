// SPDX-License-Identifier: MIT
// Slow, watched movements for building the penguin. The rest of it is limp meanwhile.
//   kMiddle    one flipper servo goes to its middle and holds, so its horn can be fitted
//   kStraight  all legs go straight and hold, so the penguin can be balanced
//   kFlippers  each flipper goes slowly to both ends and back, to see that nothing is in the way
#pragma once
#include "penguin/body.h"

namespace penguin {

class Bench {
 public:
  enum Kind { kNone, kMiddle, kStraight, kFlippers };
  enum Result { kBusy, kPassed, kTimeUp, kBlocked, kNoAnswer, kNotReady, kTooHot };
  void start(Kind kind, int joint = 0);
  void stop() { kind_ = kNone; }
  bool busy() const { return kind_ != kNone; }
  // Call once per cycle while busy. When the result isn't kBusy it is over and all is limp.
  Result step(const BodyInput& in, BodyOutput* out);
  int joint() const { return joint_; }      // the one it was moving, or that caused trouble
  float angle() const { return angle_; }    // where that one was, rad

 private:
  Result end(Result r) { kind_ = kNone; return r; }
  bool mine(int j) const;
  Kind kind_ = kNone;
  int joint_ = 0, stage_ = 0, behind_ = 0, there_ = 0, lost_ = 0;
  bool begun_ = false;
  uint32_t since_ = 0;
  float angle_ = 0, target_[cfg::kNumServos] = {};
};

}  // namespace penguin
