// SPDX-License-Identifier: MIT
// The body chip's decisions, once every 20 ms. No hardware code in here, so the
// same file runs on the robot, in the unit tests and inside the simulator.
#pragma once
#include "penguin/attitude.h"
#include "penguin/gait.h"
#include "penguin/link.h"
#include "penguin/policy.h"
#include "penguin_config.h"

namespace penguin {

struct ServoReading {
  bool ok = false;        // answered this time
  float angle = 0;        // rad
  float load = 0;         // -1 to 1
  float celsius = 0;
};

struct BodyInput {
  uint32_t now_ms = 0;
  bool imu_ok = false;    // fresh reading, and the resting offset is measured
  bool servos_set = true;     // every leg servo confirmed its settings since power came on
  bool tilt_checked = false;  // someone has done the direction check, see tilt_check.h
  bool flippers_checked = false;  // both reached their ends freely, see bench.h
  Vec3 up{0, 0, 1}, gyro{0, 0, 0};
  // Legs are read every time. Head and flippers take turns, so ok is often false.
  ServoReading servo[cfg::kNumServos];
  float volts = 0;        // battery, one reading
  bool late = false;      // the previous cycle overran its 20 ms
  bool has_command = false;
  Command command;        // the newest one, if has_command
};

struct BodyOutput {
  bool power = false;     // 6 V supply for the servos
  bool torque = false;    // legs hold their position. False means everything is limp
  bool hold[cfg::kNumServos] = {};  // the same for each servo
  float target[cfg::kNumServos] = {};
  bool read_flippers = false;     // read both flippers every time, not in turns
};

// Changes six leg angles, already inside their own limits, so that the feet can't hit
// the body or each other. Training does exactly the same.
void keep_legs_clear(float* q, float lowest = -cfg::kMaxPitchPlusAnkle, float highest = cfg::kMaxPitchPlusAnkle);

class Body {
 public:
  // `policy` walks, `moves` gets up and sits. Either may be missing. They must outlive this object.
  void begin(const Policy* policy, const Policy* moves = nullptr) {
    policy_ = policy;
    moves_ = moves;
    set_balance(0);
  }
  // How many mm the weight sits too far forward (+) or back (-). Corrected with the ankles,
  // while the trained walk is told that this lean is upright. Only while the motors are off.
  void set_balance(float mm);
  // A flipper servo cuts its own strength above `level` of full drive for `ms`. Lets go before that.
  // This can only make the limits in the config file stricter, never looser.
  void set_protection(int joint, float level, int ms);
  int push_limit_ms(int joint) const { return push_ticks_[joint - cfg::kNumLegs] * cfg::kTickMs; }
  // Correct the walk's speed and turning. On by default, off only to compare with the training code.
  void correct_walk(bool on) { correct_walk_ = on; }
  const BodyOutput& tick(const BodyInput& in);
  Status status() const;
  State state() const { return state_; }
  uint16_t faults() const { return faults_; }
  float effort(int leg) const;  // average, 1 = the most the servo can keep up for long

 private:
  void check(const BodyInput& in);
  void enter(State s);
  void stop_now(uint16_t why);
  void rest(uint16_t why, int grace_ms);
  bool may_stand(const BodyInput& in) const;
  bool can_walk() const;
  void go(const float* pose, float seconds);      // move there smoothly
  void walk_or_balance(const BodyInput& in, bool walk);
  bool moving() const { return state_ == State::kGettingUp || state_ == State::kSittingDown; }
  bool may_move(const BodyInput& in) const;       // may the second network run?
  void start_move(State s);
  void run_moves(const BodyInput& in, float sit);
  void let_go(State s);                           // limp, in a pose it can stay in
  void move_extras(const BodyInput& in);          // head and flippers

  const Policy *policy_ = nullptr, *moves_ = nullptr;
  State state_ = State::kStarting;
  uint16_t faults_ = 0;
  BodyOutput out_;
  uint32_t now_ = 0, entered_ = 0, last_command_ = 0, asked_at_ = 0;
  int grace_ms_ = 0;
  bool linked_ = false;
  Command cmd_;
  Mode last_mode_ = Mode::kRelax;
  bool stand_asked_ = false;

  float volts_ = 0;                // smoothed
  bool battery_low_ = false;       // stays set until the penguin is switched off
  int fell_ = 0, late_ = 0, imu_lost_ = 0;
  int lost_[cfg::kNumServos] = {}, strain_[cfg::kNumServos] = {}, pushing_[cfg::kNumServos] = {};
  int push_ticks_[cfg::kNumServos - cfg::kNumLegs] = {cfg::kMovePushTicks, cfg::kMovePushTicks, cfg::kMovePushTicks};
  float push_level_[cfg::kNumServos - cfg::kNumLegs] = {1, 1, 1};  // counts from here, or from ServoType::strain if lower
  uint32_t limp_until_[cfg::kNumServos] = {};  // head and flippers only
  float effort_[cfg::kNumLegs] = {};  // squared, because heat grows with the square
  float hottest_ = 0, tilt_ = 0, spin_ = 0;
  uint32_t still_since_ = 0;

  float from_[cfg::kNumLegs] = {}, angle_[cfg::kNumServos] = {}, prev_[cfg::kNumServos] = {};
  bool seen_[cfg::kNumServos] = {};
  float speed_[cfg::kNumServos] = {};
  float action_[kAct] = {};
  float phase_ = 0;
  float move_action_[kMoveAct] = {};
  int tries_ = 0;
  uint32_t good_since_ = 0, up_at_ = 0;
  float lean_ = 0;                                // rad, added to both ankles
  float stand_[cfg::kNumLegs] = {};               // standing pose, lean included
  bool correct_walk_ = true;
  float off_course_ = 0, asked_turn_ = 0;         // rad and rad/s, left positive
  Gait gait_;

  Gesture gesture_ = Gesture::kNone;
  uint8_t gesture_seq_ = 0;
  uint32_t gesture_start_ = 0;
};

}  // namespace penguin
