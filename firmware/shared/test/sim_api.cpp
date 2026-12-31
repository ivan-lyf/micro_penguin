// SPDX-License-Identifier: MIT
// Lets the Python simulator test run the real body code, including rounding joint
// angles to servo steps as the real servos do.
#include "penguin/body.h"
#include "penguin/servo_bus.h"

using namespace penguin;

static Body* body;
static Attitude attitude;
static Policy policy, moves(kMoveObs, kMoveAct);

extern "C" {
const char* pg_begin(const uint8_t* file, size_t size) {
  delete body;
  body = new Body;
  attitude.reset();
  policy = Policy();
  moves = Policy(kMoveObs, kMoveAct);
  const char* why = file ? policy.load(file, size) : nullptr;
  body->begin(&policy);
  return why;
}
// The network for getting up and sitting. Call right after pg_begin.
const char* pg_moves(const uint8_t* file, size_t size) {
  const char* why = moves.load(file, size);
  body->begin(&policy, &moves);
  return why;
}
void pg_imu(const float* gyro, const float* accel, float dt) {
  attitude.update({gyro[0], gyro[1], gyro[2]}, {accel[0], accel[1], accel[2]}, dt);
}
// mode < 0 means no message from the head chip. Returns the state.
int pg_tick(uint32_t ms, const float* angle, const float* load, const float* celsius,
            int answering, float volts, int late, int mode, float forward, float turn,
            float head, int gesture, int gesture_seq,
            float* target, int* torque, int* faults) {
  BodyInput in;
  in.now_ms = ms;
  in.imu_ok = attitude.ready();
  in.tilt_checked = true;
  in.flippers_checked = moves.ok();
  in.up = attitude.up();
  in.gyro = attitude.gyro();
  for (int i = 0; i < cfg::kNumServos; ++i)
    in.servo[i] = {bool(answering >> i & 1), scs::to_rad(i, scs::to_steps(i, angle[i])),
                   load[i], celsius[i]};
  in.volts = volts;
  in.late = late;
  in.has_command = mode >= 0;
  if (mode >= 0) {
    in.command.mode = Mode(mode);
    in.command.forward = forward;
    in.command.turn = turn;
    in.command.head = head;
    in.command.gesture = Gesture(gesture);
    in.command.gesture_seq = uint8_t(gesture_seq);
  }
  const BodyOutput& out = body->tick(in);
  for (int i = 0; i < cfg::kNumServos; ++i)
    target[i] = scs::to_rad(i, scs::to_steps(i, out.target[i]));
  *torque = out.torque && out.power;
  *faults = body->faults();
  return int(body->state());
}
// One tick with the balance reading given directly, and the targets not rounded to
// servo steps. For comparing with the training code.
int pg_step(uint32_t ms, const float* gyro, const float* up, const float* angle, int mode,
            float forward, float turn, float* target) {
  body->correct_walk(false);  // the training code leaves this out
  BodyInput in;
  in.now_ms = ms;
  in.imu_ok = in.tilt_checked = true;
  in.gyro = {gyro[0], gyro[1], gyro[2]};
  in.up = {up[0], up[1], up[2]};
  for (int i = 0; i < cfg::kNumLegs; ++i) in.servo[i] = {true, angle[i], 0, 30};
  in.volts = 7.8f;
  in.has_command = true;
  in.command.mode = Mode(mode);
  in.command.forward = forward;
  in.command.turn = turn;
  const BodyOutput& out = body->tick(in);
  for (int i = 0; i < cfg::kNumLegs; ++i) target[i] = out.target[i];
  return int(body->state());
}
// The same for getting up: all nine joints, no rounding.
int pg_move_step(uint32_t ms, const float* gyro, const float* up, const float* angle, int mode, float* target) {
  BodyInput in;
  in.now_ms = ms;
  in.imu_ok = in.tilt_checked = in.flippers_checked = true;
  in.gyro = {gyro[0], gyro[1], gyro[2]};
  in.up = {up[0], up[1], up[2]};
  for (int i = 0; i < cfg::kNumServos; ++i) in.servo[i] = {true, angle[i], 0, 30};
  in.volts = 7.8f;
  in.has_command = true;
  in.command.mode = Mode(mode);
  const BodyOutput& out = body->tick(in);
  for (int i = 0; i < cfg::kNumServos; ++i) target[i] = out.target[i];
  return int(body->state());
}
void pg_balance(float mm) { body->set_balance(mm); }
float pg_drive_limit() { return cfg::kLegServo.limit ? cfg::kLegServo.limit / 1000.f : 1.f; }
float pg_effort(int leg) { return body->effort(leg); }
float pg_up_z() { return attitude.up().z; }
float pg_tilt() { return attitude.tilt(); }
}
