// SPDX-License-Identifier: MIT
#include "penguin/body.h"

#include <cmath>
#include <cstring>

namespace penguin {
using namespace cfg;
namespace {
float clamp(float v, float lo, float hi) { return !(v > lo) ? lo : v > hi ? hi : v; }
float toward(float v, float goal, float step) { return v + clamp(goal - v, -step, step); }
}  // namespace

void keep_legs_clear(float* q) {
  for (int leg = 0; leg < kNumLegs; leg += 3) {  // the ankle gives way
    const float pitch = q[leg + kLPitch];
    float& ankle = q[leg + kLAnkle];
    ankle = clamp(pitch + ankle, -kMaxPitchPlusAnkle, kMaxPitchPlusAnkle) - pitch;
  }
  const float extra = q[kRRoll] - q[kLRoll] - kMaxInwardRoll;
  if (extra > 0) {  // half each, so a lean shared by both legs is kept
    q[kLRoll] += extra / 2;
    q[kRRoll] -= extra / 2;
  }
}

// Three ways to stop, gentlest first:
//   stand still  the motion ends but the legs keep holding
//   rest()       stand still and warn for a few seconds, then motors off
//   stop_now()   motors off immediately. Used when moving would do damage
void Body::enter(State s) {
  state_ = s;
  entered_ = now_;
}

void Body::stop_now(uint16_t why) {
  faults_ |= why;
  out_.torque = false;
  if (state_ != State::kStopped) enter(State::kStopped);
}

void Body::rest(uint16_t why, int grace_ms) {
  faults_ |= why;
  if (state_ == State::kStandingUp || state_ == State::kStanding || state_ == State::kWalking) {
    grace_ms_ = grace_ms;
    enter(State::kResting);
  }
}

void Body::set_balance(float mm) {
  const bool trained = policy_ && policy_->ok();
  lean_ = trained ? clamp(mm, -kMaxBalance, kMaxBalance) / kBalanceHeight : 0;
  memcpy(stand_, trained ? policy_->default_pose() : kStandPose, sizeof stand_);
  stand_[kLAnkle] += lean_;  // toes down on both feet leans the body back
  stand_[kRAnkle] += lean_;
}

bool Body::can_walk() const { return (policy_ && policy_->ok()) || kAllowBuiltInGait; }

bool Body::may_stand(const BodyInput& in) const {
  for (int i = 0; i < kNumLegs; ++i)
    if (!in.servo[i].ok) return false;
  return in.imu_ok && in.tilt_checked && in.servos_set && tilt_ < kStandUpTilt && now_ - still_since_ >= 1000 &&
         hottest_ < kCoolEnough && !(faults_ & kFaultHot) && !battery_low_ && volts_ > kBattWarn;
}

void Body::check(const BodyInput& in) {
  const bool active = state_ == State::kStandingUp || state_ == State::kStanding ||
                      state_ == State::kWalking || state_ == State::kResting;
  // Balance sensor
  imu_lost_ = in.imu_ok ? 0 : imu_lost_ + 1;
  if (in.imu_ok) {
    tilt_ = acosf(clamp(in.up.z, -1.f, 1.f));
    const float w = sqrtf(in.gyro.x * in.gyro.x + in.gyro.y * in.gyro.y + in.gyro.z * in.gyro.z);
    if (w > kStillGyro) still_since_ = now_;
    fell_ = tilt_ > kFallTilt ? fell_ + 1 : 0;
  } else {
    still_since_ = now_;
  }
  if (active && fell_ >= kFallTicks) return stop_now(kFaultFell);
  if (active && imu_lost_ >= kImuLostTicks) rest(kFaultImu, kRestAskedMs);

  // Battery. Motors make the voltage dip for a moment, so judge the average.
  if (std::isfinite(in.volts)) {
    volts_ = volts_ == 0 ? in.volts : volts_ + (in.volts - volts_) * (kTickS / 2.0f);
    if (volts_ > kBattAbsent && volts_ < kBattRest) battery_low_ = true;
  }
  if (active && volts_ < kBattLimp) return stop_now(kFaultBattery);
  if (battery_low_) rest(kFaultBattery, kRestBatteryMs);

  // Servos
  float hot = 0, hardest = 0;
  bool any = false;
  for (int i = 0; i < kNumLegs; ++i) {
    const auto& s = in.servo[i];
    lost_[i] = s.ok ? 0 : lost_[i] + 1;
    if (active && lost_[i] >= kServoLostTicks) return stop_now(kFaultServoLost);
    if (!s.ok) continue;
    any = true;
    if (s.celsius > hot) hot = s.celsius;
    const float work = std::isfinite(s.load) ? s.load / kJoints[i].type.rated : 0;
    effort_[i] += (work * work - effort_[i]) * (kTickS / kEffortSeconds);
    if (effort_[i] > hardest) hardest = effort_[i];
    // Count up while straining and down while not, so brief pushes are forgiven.
    const auto& type = kJoints[i].type;
    const float unexplained = std::fabs(s.load) - std::fabs(speed_[i]) / type.top_speed;
    strain_[i] = unexplained > type.strain ? strain_[i] + 1 : (strain_[i] > 0 ? strain_[i] - 1 : 0);
    if (active && strain_[i] >= kOverloadLimpTicks) return stop_now(kFaultOverload);
    if (state_ == State::kWalking && strain_[i] >= kOverloadStopTicks) {
      faults_ |= kFaultOverload;
      enter(State::kStanding);
    }
  }
  if (any) hottest_ = hot;
  if (active && hottest_ >= kHotLimp) return stop_now(kFaultHot);
  const float effort = sqrtf(hardest);
  if (hottest_ >= kWarm || (active && effort >= kEffortWarn)) faults_ |= kFaultWarm;
  if (hottest_ >= kHotStop) faults_ |= kFaultHot;
  if (hottest_ < kCoolEnough && effort < 1) faults_ &= uint16_t(~(kFaultHot | kFaultWarm));
  if (active && (hottest_ >= kHotRest || effort >= kEffortRest)) rest(kFaultHot, kRestHotMs);
  if (faults_ & kFaultHot && state_ == State::kWalking) enter(State::kStanding);

  // Timing
  late_ = in.late ? late_ + 1 : 0;
  if (late_ >= kLateTicks && state_ == State::kWalking) {
    faults_ |= kFaultLate;
    enter(State::kStanding);
  }
}

const BodyOutput& Body::tick(const BodyInput& in) {
  now_ = in.now_ms;

  for (int i = 0; i < kNumServos; ++i)
    if (in.servo[i].ok && std::isfinite(in.servo[i].angle)) {
      angle_[i] = in.servo[i].angle;
      if (i >= kNumLegs) { seen_[i] = true; continue; }
      // lost_ counts readings missed since the last good one.
      speed_[i] = seen_[i] ? (angle_[i] - prev_[i]) / (kTickS * float(lost_[i] + 1)) : 0;
      prev_[i] = angle_[i];
      seen_[i] = true;
    }

  // Orders. Only a change of mode counts as a request to stand, so a repeated
  // "walk" message can't make the penguin get up again after a fall.
  if (in.has_command) {
    if (in.command.mode != last_mode_ &&
        (in.command.mode == Mode::kStand || in.command.mode == Mode::kWalk) &&
        (state_ == State::kRelaxed || state_ == State::kStopped)) {
      stand_asked_ = true;
      asked_at_ = now_;
    }
    last_mode_ = in.command.mode;
    cmd_ = in.command;
    last_command_ = now_;
    linked_ = true;
    faults_ &= uint16_t(~kFaultLink);
    if (cmd_.gesture != Gesture::kNone && cmd_.gesture_seq != gesture_seq_) {
      gesture_seq_ = cmd_.gesture_seq;
      gesture_ = cmd_.gesture;
      gesture_start_ = now_;
    }
  }
  if (linked_ && now_ - last_command_ > uint32_t(kLinkTimeoutMs)) {
    linked_ = false;  // stop walking, keep standing
    if (cmd_.mode == Mode::kWalk) { cmd_.mode = Mode::kStand; faults_ |= kFaultLink; }
    cmd_.forward = cmd_.turn = 0;
  }
  if (cmd_.mode == Mode::kRelax || cmd_.mode == Mode::kRest || now_ - asked_at_ > 3000)
    stand_asked_ = false;  // don't jump up long after being asked

  check(in);

  // Supply on once the chip is running. After an emergency stop it is cut for a
  // second, because a servo that lost its wire can't hear "let go". Servos start
  // limp when power returns. With an empty battery it stays off.
  const bool idle = state_ == State::kRelaxed || state_ == State::kStopped;
  out_.power = !(battery_low_ && idle) &&
               !(state_ == State::kStopped && now_ - entered_ < 1000);

  switch (state_) {
    case State::kStarting:
      out_.torque = false;
      if (in.imu_ok) enter(State::kRelaxed);
      break;

    case State::kRelaxed:
    case State::kStopped:
      out_.torque = false;
      if (in.tilt_checked) faults_ &= uint16_t(~kFaultNotChecked);
      else if (stand_asked_) { faults_ |= kFaultNotChecked; stand_asked_ = false; }
      if (stand_asked_ && may_stand(in)) {
        stand_asked_ = false;
        faults_ &= kFaultWarm;
        memset(strain_, 0, sizeof strain_);
        memcpy(from_, angle_, sizeof from_);  // begin where the legs are now
        memcpy(out_.target, angle_, sizeof angle_);
        out_.torque = true;
        enter(State::kStandingUp);
      }
      break;

    case State::kStandingUp: {
      go(stand_, kStandUpSeconds);
      if (now_ - entered_ > uint32_t(kStandUpSeconds * 1000) + 300) {
        for (int i = 0; i < kNumLegs; ++i)
          if (std::fabs(angle_[i] - stand_[i]) > kPoseErrorLimit) {
            stop_now(kFaultPose);
            break;
          }
        if (state_ == State::kStandingUp) enter(State::kStanding);
      }
      if (cmd_.mode == Mode::kRest || cmd_.mode == Mode::kRelax) rest(0, kRestAskedMs);
      break;
    }

    case State::kStanding:
      if (cmd_.mode == Mode::kRest || cmd_.mode == Mode::kRelax) { rest(0, kRestAskedMs); break; }
      // After a warning, walking needs a new request: let go of "walk" first.
      if (cmd_.mode != Mode::kWalk) faults_ &= uint16_t(~(kFaultOverload | kFaultLate));
      if (cmd_.mode == Mode::kWalk && can_walk() && !(faults_ & (kFaultOverload | kFaultLate | kFaultHot)))
        enter(State::kWalking);
      walk_or_balance(in, state_ == State::kWalking);
      break;

    case State::kWalking:
      if (cmd_.mode == Mode::kRest || cmd_.mode == Mode::kRelax) { rest(0, kRestAskedMs); break; }
      if (cmd_.mode != Mode::kWalk) enter(State::kStanding);
      walk_or_balance(in, state_ == State::kWalking);
      break;

    case State::kResting:
      walk_or_balance(in, false);
      if (cmd_.mode == Mode::kStand && !battery_low_ && imu_lost_ == 0 && !(faults_ & kFaultHot)) {
        enter(State::kStanding);  // changed their mind
      } else if (now_ - entered_ > uint32_t(grace_ms_)) {
        out_.torque = false;
        enter(State::kRelaxed);
      }
      break;
  }
  for (int i = 0; i < kNumLegs; ++i)
    out_.target[i] = clamp(out_.target[i], kJoints[i].min, kJoints[i].max);
  move_extras(in);
  return out_;
}

void Body::go(const float* pose, float seconds) {
  float s = clamp((now_ - entered_) / (seconds * 1000.f), 0.f, 1.f);
  s = s * s * (3 - 2 * s);  // starts and ends gently
  for (int i = 0; i < kNumLegs; ++i)
    out_.target[i] = toward(out_.target[i], from_[i] + (pose[i] - from_[i]) * s, kMaxStepPerTick);
  memset(action_, 0, sizeof action_);
  phase_ = 0;
  gait_.reset();
}

void Body::walk_or_balance(const BodyInput& in, bool walk) {
  const float fwd = walk ? clamp(cmd_.forward, -kMaxBackward, kMaxForward) : 0;
  float turn = walk ? clamp(cmd_.turn, -kMaxTurn, kMaxTurn) : 0;
  float want[kNumLegs];
  if (policy_ && policy_->ok()) {
    // The policy can't remember how far it has turned, so add that up here.
    if (walk && hold_course_ && turn == asked_turn_) {
      off_course_ += (in.gyro.x * in.up.x + in.gyro.y * in.up.y + in.gyro.z * in.up.z - turn) * kTickS;
      const float ask = turn - kCourseGain * off_course_;
      const float steer = clamp(ask, -kCourseMaxTurn, kCourseMaxTurn);
      off_course_ += (ask - steer) / kCourseGain;  // forget what it can't make up for
      turn = steer;
    } else {
      asked_turn_ = turn;
      off_course_ = 0;
    }
    const float* pose = stand_;
    // What the sensor would say if the lean were upright.
    const auto level = [this](Vec3 v) { return Vec3{v.x - lean_ * v.z, v.y, v.z + lean_ * v.x}; };
    const Vec3 gyro = level(in.gyro), up = level(in.up);
    if (!walk) phase_ = 0;
    const float o[kObs] = {
        gyro.x, gyro.y, gyro.z, -up.x, -up.y, -up.z,
        fwd, turn, walk ? 1.f : 0.f,
        angle_[0] - pose[0], angle_[1] - pose[1], angle_[2] - pose[2],
        angle_[3] - pose[3], angle_[4] - pose[4], angle_[5] - pose[5],
        speed_[0], speed_[1], speed_[2], speed_[3], speed_[4], speed_[5],
        action_[0], action_[1], action_[2], action_[3], action_[4], action_[5],
        sinf(phase_), cosf(phase_)};
    if (!policy_->run(o, action_)) return stop_now(kFaultPolicy);
    for (int i = 0; i < kNumLegs; ++i)
      want[i] = pose[i] + policy_->action_scale()[i] * action_[i];
    if (walk) phase_ = fmodf(phase_ + 6.2831853f * policy_->gait_hz() * kTickS, 6.2831853f);
  } else {
    // The built-in gait has one forward speed and can't go backwards. It either
    // walks or turns: doing both at once turned the wrong way in simulation.
    const float t = std::fabs(turn) > 0.3f * kMaxTurn ? turn / kMaxTurn : 0;
    gait_.step(fwd > 0.005f && t == 0 ? 1.f : 0.f, t, in.up, in.gyro, kTickS, want);
  }
  for (int i = 0; i < kNumLegs; ++i)
    want[i] = clamp(want[i], kJoints[i].min, kJoints[i].max);
  keep_legs_clear(want);
  // Every joint has the same step limit, so if the last target and this one keep the
  // legs clear, all the steps between them do too.
  for (int i = 0; i < kNumLegs; ++i)
    out_.target[i] = toward(out_.target[i], want[i], kMaxStepPerTick);
}

// Head and flippers. They are for show, so a fault here never stops the legs: a
// blocked, hot or missing one just goes limp.
void Body::move_extras(const BodyInput& in) {
  bool leg_strains = false;
  for (int i = 0; i < kNumLegs; ++i) {
    out_.hold[i] = out_.torque;
    leg_strains |= strain_[i] >= kStrainHoldTicks;
  }
  float goal[kNumServos] = {};
  goal[kHead] = cmd_.head;
  const float t = (now_ - gesture_start_) / 1000.f;
  if (gesture_ != Gesture::kNone) {
    const float beat = 0.5f - 0.5f * cosf(6.2831853f * 1.5f * t);  // 0 to 1 and back
    if (gesture_ == Gesture::kFlap) goal[kLFlipper] = goal[kRFlipper] = 1.0f * beat;
    if (gesture_ == Gesture::kWave) goal[kRFlipper] = 0.4f + 0.6f * beat;
    if (gesture_ == Gesture::kWiggle) goal[kHead] = 0.15f * sinf(6.2831853f * 1.5f * t);
    if (t > 2.0f) gesture_ = Gesture::kNone;
  }
  for (int i = kNumLegs; i < kNumServos; ++i) {
    const auto& s = in.servo[i];
    if (s.ok) {
      strain_[i] = std::fabs(s.load) > kJoints[i].type.strain ? strain_[i] + 1 : 0;
      if (strain_[i] >= kExtraStrainReads || s.celsius >= kHotStop) {
        strain_[i] = 0;
        limp_until_[i] = now_ + kExtraOffMs;
        if (!limp_until_[i]) limp_until_[i] = 1;
      }
    }
    if (limp_until_[i] && int32_t(now_ - limp_until_[i]) >= 0) limp_until_[i] = 0;
    const bool was = out_.hold[i];
    out_.hold[i] = out_.torque && seen_[i] && !limp_until_[i];
    if (!was) out_.target[i] = angle_[i];  // begin where it is now
    // Legs and extras share the 6 V supply. A straining leg needs it more.
    if (!out_.hold[i] || leg_strains) continue;
    const float speed = i == kHead ? kHeadSpeed : kFlipperSpeed;
    out_.target[i] = toward(out_.target[i], clamp(goal[i], kJoints[i].min, kJoints[i].max),
                            speed * kTickS);
  }
}

float Body::effort(int leg) const { return sqrtf(effort_[leg]); }

Status Body::status() const {
  Status s;
  s.state = state_;
  s.faults = faults_;
  s.volts = volts_;
  s.tilt = tilt_;
  s.hottest = hottest_;
  s.battery_low = battery_low_ || (volts_ > kBattAbsent && volts_ < kBattWarn);
  s.has_policy = policy_ && policy_->ok();
  return s;
}

}  // namespace penguin
