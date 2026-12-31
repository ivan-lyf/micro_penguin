// SPDX-License-Identifier: MIT
#include "penguin/bench.h"

#include <cmath>

#include "penguin/servo_bus.h"

namespace penguin {
using namespace cfg;

void Bench::start(Kind kind, int joint) {
  *this = Bench();
  kind_ = kind;
  joint_ = kind == kFlippers ? int(kLFlipper) : kind == kStraight ? 0 : joint;
}

bool Bench::mine(int j) const { return kind_ == kStraight ? j < kNumLegs : j == joint_; }

Bench::Result Bench::step(const BodyInput& in, BodyOutput* out) {
  *out = BodyOutput();
  out->power = true;
  out->read_flippers = true;
  if (kind_ == kStraight && !in.servos_set) return end(kNotReady);  // no drive limit yet
  if (in.volts < kBattLimp) return end(kNotReady);

  bool all = true;
  for (int j = 0; j < kNumServos; ++j)
    if (mine(j) && !in.servo[j].ok) { all = false; if (lost_ + 1 >= kBenchBlockedTicks) joint_ = j; }
  lost_ = all ? 0 : lost_ + 1;
  if (lost_ >= kBenchBlockedTicks) return end(kNoAnswer);
  if (!begun_) {
    if (!all) return kBusy;
    begun_ = true;  // begin where the joints are now
    since_ = in.now_ms;
    for (int j = 0; j < kNumServos; ++j) target_[j] = in.servo[j].angle;
  }

  bool behind = false, there = true;
  int worst = joint_;
  for (int j = 0; j < kNumServos; ++j) {
    if (!mine(j)) continue;
    const auto& s = kJoints[j];
    float goal = 0;
    if (kind_ == kMiddle) goal = scs::to_rad(j, s.type.centre);
    if (kind_ == kFlippers) goal = stage_ == 1 ? s.reach_min : stage_ == 2 ? s.reach_max : 0;
    const float step = kBenchSpeed * kTickS, d = goal - target_[j];
    target_[j] += d > step ? step : d < -step ? -step : d;
    there &= target_[j] == goal;
    out->hold[j] = true;
    out->target[j] = target_[j];
    if (!in.servo[j].ok) continue;
    if (in.servo[j].celsius >= kHotRest) { joint_ = j; return end(kTooHot); }
    if (std::fabs(in.servo[j].angle - target_[j]) > kBenchError || std::fabs(in.servo[j].load) > s.type.strain) {
      behind = true;
      worst = j;
    }
  }
  behind_ = behind ? behind_ + 1 : 0;
  if (behind_ >= kBenchBlockedTicks) {
    joint_ = worst;
    angle_ = in.servo[worst].angle;
    *out = BodyOutput();
    out->power = true;
    return end(kBlocked);
  }
  out->torque = true;

  if (kind_ != kFlippers) {
    if (in.now_ms - since_ < uint32_t(kBenchHoldMs)) return kBusy;
    *out = BodyOutput();
    out->power = true;
    return end(kTimeUp);
  }
  // Wait half a second at each stop, so that a flipper pressing on something is noticed.
  there_ = there && !behind ? there_ + 1 : 0;
  if (there_ < kBenchBlockedTicks) return kBusy;
  there_ = 0;
  if (++stage_ < 4) return kBusy;
  *out = BodyOutput();
  out->power = true;
  if (joint_ == kRFlipper) return end(kPassed);
  joint_ = kRFlipper;
  stage_ = 0;
  begun_ = false;
  return kBusy;
}

}  // namespace penguin
