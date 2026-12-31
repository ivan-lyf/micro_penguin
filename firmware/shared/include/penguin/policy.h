// SPDX-License-Identifier: MIT
// A trained network: the walk, or getting up and sitting. The file format is in ../../policy-format.md.
//
// The walk is a function: 29 numbers describing the robot go in, 6 numbers saying
// how to move the legs come out. Each layer multiplies by a table of weights, adds
// a bias and bends the result (ELU, tanh or ReLU). Training chose the weights.
#pragma once
#include <cstddef>
#include <cstdint>

namespace penguin {

constexpr int kObs = 29, kAct = 6;            // the walk
constexpr int kMoveObs = 39, kMoveAct = 8;    // getting up and sitting: also both flippers

class Policy {
 public:
  explicit Policy(int inputs = kObs, int outputs = kAct) : inputs_(inputs), outputs_(outputs) {}
  // `data` must stay valid and 4-byte aligned: weights are used where they are.
  // Returns nullptr if all is well, or the reason it was refused.
  const char* load(const uint8_t* data, size_t size);
  bool ok() const { return layers_ > 0; }
  // Marked as ready for a real robot. Without the mark it is for simulation only.
  bool cleared() const { return ok() && cleared_; }
  // Raw observation in, action clipped to [-1, 1] out. False if not a number.
  bool run(const float* obs, float* act) const;

  float gait_hz() const { return gait_hz_; }
  const float* action_scale() const { return scale_; }
  const float* default_pose() const { return pose_; }

 private:
  static constexpr int kMaxLayers = 4, kMaxWidth = 256;
  struct Layer { int in, out; const float *w, *b; };
  Layer layer_[kMaxLayers];
  int inputs_, outputs_, layers_ = 0, activation_ = 0;
  bool cleared_ = false;
  float gait_hz_ = 0;
  const float *scale_ = nullptr, *pose_ = nullptr, *mean_ = nullptr, *std_ = nullptr;
  mutable float buf_[2][kMaxWidth];  // not on the stack, so tasks stay small
};

}  // namespace penguin
