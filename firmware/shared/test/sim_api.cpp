// SPDX-License-Identifier: MIT
// Lets the Python simulator test run the real body code, including rounding joint
// angles to servo steps as the real servos do.
#include "penguin/body.h"
#include "penguin/servo_bus.h"

using namespace penguin;

static Body* body;
static Attitude attitude;
static Policy policy;

extern "C" {
const char* pg_begin(const uint8_t* file, size_t size) {
  delete body;
  body = new Body;
  attitude.reset();
  policy = Policy();
  const char* why = file ? policy.load(file, size) : nullptr;
  body->begin(&policy);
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
float pg_tilt() { return attitude.tilt(); }
}
