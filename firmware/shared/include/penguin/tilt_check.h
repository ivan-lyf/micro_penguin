// SPDX-License-Identifier: MIT
// A one-time check, done by a person, that the balance sensor points the right way:
// flat, then the front lifted, then the left side lifted. Call step() 50 times a second.
#pragma once
#include "penguin/attitude.h"

namespace penguin {

class TiltCheck {
 public:
  enum Stage { kFlat, kFront, kLeft, kPassed, kWrong };
  Stage stage() const { return stage_; }
  void step(Vec3 up);
 private:
  Stage stage_ = kFlat;
  int seen_ = 0, held_ = 0;
  bool was_flat_ = false;
};

}  // namespace penguin
