// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

#include "penguin/bench.h"
#include "penguin/tilt_check.h"
#include "penguin/body.h"
#include "penguin/brain.h"
#include "penguin/crc.h"
#include "penguin/servo_bus.h"

using namespace penguin;
using namespace cfg;

static int checks, failed;
#define CHECK(c) (++checks, (c) ? void() : (++failed, void(printf("  FAILED %s:%d  %s\n", __FILE__, __LINE__, #c))))
static bool near(float a, float b, float e) { return std::fabs(a - b) <= e; }

// ---------------------------------------------------------------- servo messages
static void servo_messages() {
  uint8_t p[scs::kMaxPacket];
  // Worked example: ping servo 1 is FF FF 01 02 01 FB.
  const uint8_t want[] = {0xFF, 0xFF, 1, 2, 1, 0xFB};
  CHECK(scs::ping(1, p) == 6 && !memcmp(p, want, 6));
  const int joints[2] = {kLAnkle, kHead}, steps[2] = {0x0123, 0x02FF};
  size_t n = scs::sync_goals(joints, steps, 2, p);
  CHECK(n == 14 && p[2] == 0xFE && p[4] == 0x83 && p[5] == 42 && p[6] == 2);
  // Each servo gets its bytes in its own order, in the same message.
  const bool low = kLegServo.low_byte_first;
  CHECK(p[7] == kJoints[kLAnkle].id && p[8] == (low ? 0x23 : 0x01) && p[9] == (low ? 0x01 : 0x23));
  CHECK(p[10] == kJoints[kHead].id && p[11] == 0x02 && p[12] == 0xFF);
  uint8_t sum = 0;
  for (size_t i = 2; i < n; ++i) sum = uint8_t(sum + p[i]);
  CHECK(sum == 0xFF);
  CHECK(scs::sync_goals(joints, steps, 60, p) == 0);
  const uint8_t ids[2] = {1, 2};
  const bool on[2] = {true, false};
  n = scs::sync_torque(ids, on, 2, p);
  CHECK(n == 12 && p[2] == 0xFE && p[3] == 8 && p[4] == 0x83 && p[5] == 40 && p[6] == 1 &&
        p[7] == ids[0] && p[8] == 1 && p[9] == ids[1] && p[10] == 0);
  const int nine[9] = {0, 1, 2, 3, 4, 5, 6, 7, 8}, mid[9] = {};
  CHECK(scs::sync_goals(nine, mid, 9, p) == 35);  // all nine fit in one message
  CHECK(&scs::type_of(kJoints[kHead].id) == &kScs0009 && &scs::type_of(1) == &kLegServo);
  for (const auto* t : {&kScs0009, &kHd1910}) {
    uint8_t b[2];
    scs::put16(*t, 500, b);
    CHECK(scs::get16(*t, b) == 500 && b[t->low_byte_first ? 1 : 0] == 1);
  }

  // position 511, speed 0, load -500/1000 (bit 10 is the sign), 6.1 V, 41 C
  uint8_t r[16] = {0xFF, 0xFF, 3, 12, 0, 0x01, 0xFF, 0, 0, 0x05, 0xF4, 61, 41, 0, 32, 0};
  sum = 0;
  for (int i = 2; i < 15; ++i) sum = uint8_t(sum + r[i]);
  r[15] = uint8_t(~sum);
  scs::Feedback f;
  CHECK(scs::parse_feedback(r, 16, 3, kScs0009, &f));
  CHECK(f.position == 511 && near(f.load, -0.5f, 1e-4f) && near(f.volts, 6.1f, 1e-4f) && f.celsius == 41 && f.overload());
  CHECK(!scs::parse_feedback(r, 16, 4, kScs0009, &f));
  CHECK(!scs::parse_feedback(r, 15, 3, kScs0009, &f));
  for (int i = 0; i < 16 * 8; ++i) {  // every single-bit error is caught
    r[i / 8] ^= uint8_t(1 << i % 8);
    CHECK(!scs::parse_feedback(r, 16, 3, kScs0009, &f));
    r[i / 8] ^= uint8_t(1 << i % 8);
  }
  // The same reading from an HD-1910, low byte first: step 3000, load -500/1000.
  uint8_t h[16] = {0xFF, 0xFF, 3, 12, 0, 0xB8, 0x0B, 0, 0, 0xF4, 0x05, 61, 41, 0, 0, 0};
  sum = 0;
  for (int i = 2; i < 15; ++i) sum = uint8_t(sum + h[i]);
  h[15] = uint8_t(~sum);
  CHECK(scs::parse_feedback(h, 16, 3, kHd1910, &f) && f.position == 3000 && near(f.load, -0.5f, 1e-4f) && !f.overload());
  CHECK(!scs::parse_feedback(h, 16, 3, kScs0009, &f));  // the wrong kind is noticed
  // How a small servo protects itself: strength left, time in 10 ms, drive.
  auto usable = [](uint8_t left, uint8_t time, uint8_t level, uint8_t switches, scs::Protection* q) {
    const uint8_t d[3] = {left, time, level};
    return scs::parse_protection(d, switches, q) == nullptr; };
  scs::Protection q;
  CHECK(usable(20, 200, 80, 37, &q) && q.ms == 2000 && near(q.level, 0.8f, 1e-6f) && near(q.left, 0.2f, 1e-6f));
  CHECK(!usable(20, 200, 80, 5, &q) && !usable(0, 0, 0, 32, &q) && !usable(255, 255, 255, 255, &q));
  CHECK(!usable(20, 5, 80, 32, &q) && !usable(20, 200, 120, 32, &q));
  for (int j = 0; j < kNumLegs; ++j) {
    CHECK(near(scs::to_rad(j, scs::to_steps(j, 0.3f)), 0.3f, 0.003f));
    CHECK(near(scs::to_rad(j, scs::to_steps(j, 9.f)), kJoints[j].reach_max, 0.003f));
    CHECK(near(scs::to_rad(j, scs::to_steps(j, NAN)), kJoints[j].reach_min, 0.003f));
  }
}

// ---------------------------------------------------------------- balance
static void balance() {
  Attitude a;
  const Vec3 bias{0.03f, -0.02f, 0.01f};
  for (int i = 0; i < 100; ++i) a.update({bias.x + 0.5f * (i & 1), bias.y, bias.z}, {0, 0, 1}, 0.005f);
  CHECK(!a.ready());  // shaken: refuses to calibrate
  for (int i = 0; i < 260; ++i) a.update(bias, {0, 0, 1}, 0.005f);
  CHECK(a.ready() && a.tilt() < 0.001f);
  // Lean forward 0.5 rad about y in half a second, with matching gravity.
  for (int i = 1; i <= 100; ++i) {
    const float t = 0.005f * i;
    a.update({bias.x, bias.y + 1.f, bias.z}, {-sinf(t), 0, cosf(t)}, 0.005f);
  }
  CHECK(near(a.tilt(), 0.5f, 0.01f) && a.up().x < -0.4f);
  // Gyro only (knocks make the accelerometer useless): still turns the right way.
  for (int i = 0; i < 100; ++i) a.update({bias.x, bias.y - 1.f, bias.z}, {0, 0, 3}, 0.005f);
  CHECK(a.tilt() < 0.02f);
  // Drift is pulled back by gravity.
  for (int i = 0; i < 2000; ++i) a.update({bias.x + 0.02f, bias.y, bias.z}, {0, 0, 1}, 0.005f);
  CHECK(a.tilt() < 0.03f);
  a.update({NAN, 0, 0}, {0, 0, 1}, 0.005f);
  CHECK(a.tilt() < 0.03f);
  // Shaken by footsteps, with a gyro that has wandered: the lean it causes fades away.
  auto wander = [&](int n) {
    float worst = 0;
    for (int i = 0; i < n; ++i) {
      const float shake = 0.1f * sinf(0.005f * i * 12);
      a.update({bias.x - 0.02f + shake, bias.y + 0.03f, bias.z}, {0.3f * shake, 0, 1}, 0.005f);
      if (i > n - 200) worst = fmaxf(worst, a.tilt());
    }
    return worst;
  };
  CHECK(wander(1000) > 0.05f && wander(12000) < 0.02f);
}

// ---------------------------------------------------------------- policy file
struct File {
  std::vector<uint32_t> words;
  uint8_t* bytes() { return reinterpret_cast<uint8_t*>(words.data()); }
  size_t size() const { return words.size() * 4; }
  void f(float v) { uint32_t w; memcpy(&w, &v, 4); words.push_back(w); }
  void h(int a, int b) { words.push_back(uint32_t(a) | uint32_t(b) << 16); }
  void seal() { words.push_back(crc32(bytes(), size())); }
};
// One layer: action[i] = gain * obs[3 + i]. Easy to work out by hand.
static File simple_policy(float gain, float test_answer) {
  File p;
  p.words.push_back(0x4C504750);  // "PGPL"
  p.h(1, kObs); p.h(kAct, 1); p.h(1, 0);
  p.f(1.6f);
  for (int i = 0; i < kAct; ++i) p.f(0.5f);
  for (int i = 0; i < kAct; ++i) p.f(kStandPose[i]);
  for (int i = 0; i < kObs; ++i) p.f(0);
  for (int i = 0; i < kObs; ++i) p.f(1);
  p.h(kObs, kAct);
  for (int o = 0; o < kAct; ++o)
    for (int i = 0; i < kObs; ++i) p.f(i == 3 + o ? gain : 0.f);
  for (int o = 0; o < kAct; ++o) p.f(0);
  for (int i = 0; i < kObs; ++i) p.f(0.5f);
  for (int o = 0; o < kAct; ++o) p.f(test_answer);
  p.seal();
  return p;
}
static void policy_file() {
  Policy p;
  File good = simple_policy(1, 0.5f);
  CHECK(p.load(good.bytes(), good.size()) == nullptr && p.ok());
  float obs[kObs] = {}, act[kAct];
  obs[3] = 0.25f; obs[4] = -7;
  CHECK(p.run(obs, act) && near(act[0], 0.25f, 1e-6f) && act[1] == -1.f);
  obs[3] = NAN;
  CHECK(!p.run(obs, act));
  CHECK(!p.cleared());  // files are for simulation only until somebody marks them
  File ready = simple_policy(1, 0.5f);
  ready.words.pop_back(); ready.words[3] = 1 | 1 << 16; ready.seal();
  CHECK(p.load(ready.bytes(), ready.size()) == nullptr && p.cleared());
  File wrong = simple_policy(1, 0.4f);
  CHECK(p.load(wrong.bytes(), wrong.size()) != nullptr && !p.ok());
  for (size_t n = 0; n < good.size(); n += 4) CHECK(p.load(good.bytes(), n) != nullptr);
  for (size_t i = 0; i < good.size(); i += 7) {
    good.bytes()[i] ^= 0x10;
    CHECK(p.load(good.bytes(), good.size()) != nullptr);
    good.bytes()[i] ^= 0x10;
  }
  std::vector<uint32_t> blank(1000, 0xFFFFFFFF);  // erased flash
  CHECK(p.load(reinterpret_cast<uint8_t*>(blank.data()), 4000) != nullptr);
}

// ---------------------------------------------------------------- head to body wire
static void link() {
  Command c;
  c.mode = Mode::kWalk; c.forward = 0.05f; c.turn = -0.4f; c.head = 0.3f;
  c.gesture = Gesture::kWave; c.gesture_seq = 9;
  uint8_t m[kLinkMax];
  const size_t n = encode(c, m);
  LinkParser p;
  int got = 0;
  const uint8_t junk[] = {0xA5, 0xA5, 0x5A, 1, 9, 0xA5, 0x5A, 7, 0};  // false starts
  for (uint8_t b : junk) p.feed(b);
  for (int k = 0; k < 3; ++k)
    for (size_t i = 0; i < n; ++i) got += p.feed(m[i]) == LinkParser::kCommand;
  CHECK(got >= 2);
  CHECK(p.command().mode == Mode::kWalk && near(p.command().turn, -0.4f, 0.001f) &&
        near(p.command().forward, 0.05f, 0.001f) && p.command().gesture_seq == 9);
  for (size_t bit = 0; bit < n * 8; ++bit) {
    LinkParser q;
    m[bit / 8] ^= uint8_t(1 << bit % 8);
    int bad = 0;
    for (size_t i = 0; i < n; ++i) bad += q.feed(m[i]) != LinkParser::kNothing;
    CHECK(bad == 0);
    m[bit / 8] ^= uint8_t(1 << bit % 8);
  }
  Status s;
  s.state = State::kStopped; s.faults = kFaultFell | kFaultPolicy; s.volts = 7.4f;
  s.battery_low = true;
  const size_t sn = encode(s, m);
  LinkParser q;
  LinkParser::Kind k = LinkParser::kNothing;
  for (size_t i = 0; i < sn; ++i) k = q.feed(m[i]);
  CHECK(k == LinkParser::kStatus && q.status().state == State::kStopped &&
        q.status().faults == s.faults && near(q.status().volts, 7.4f, 0.002f) &&
        q.status().battery_low && !q.status().has_policy);
}

// ---------------------------------------------------------------- body
struct Robot {  // perfect servos: they go where they are told
  Body body;
  BodyInput in;
  BodyOutput out;
  Mode mode = Mode::kRelax;
  float forward = 0, turn = 0;
  bool talking = true;
  float biggest_step = 0;
  explicit Robot(const Policy* p = nullptr, const Policy* moves = nullptr) {
    body.begin(p, moves);
    in.flippers_checked = moves;
    in.imu_ok = in.tilt_checked = true;
    in.volts = 7.8f;
    for (auto& s : in.servo) { s.ok = true; s.celsius = 30; s.angle = 0.1f; }
  }
  void run(float seconds, std::function<void()> each = nullptr) {
    for (int i = 0; i < int(seconds * 50 + 0.5f); ++i) {
      in.now_ms += 20;
      in.has_command = talking;
      in.command.mode = mode;
      in.command.forward = forward;
      in.command.turn = turn;
      if (each) each();
      const BodyOutput was = out;
      out = body.tick(in);
      for (int j = 0; j < kNumLegs; ++j) {
        if (was.torque && out.torque)
          biggest_step = fmaxf(biggest_step, std::fabs(out.target[j] - was.target[j]));
        // Getting up may go further than walking, and so may the first steps back from it.
        const auto& J = kJoints[j];
        CHECK(out.target[j] >= (in.flippers_checked ? J.reach_min : J.min) - 1e-5f &&
              out.target[j] <= (in.flippers_checked ? J.reach_max : J.max) + 1e-5f);
        if (out.torque && in.servo[j].ok) in.servo[j].angle = out.target[j];
      }
      for (int j : {int(kLFlipper), int(kRFlipper)})
        if (out.hold[j]) in.servo[j].angle = out.target[j];
    }
  }
  void stand() { run(1.5f); mode = Mode::kStand; run(4); CHECK(body.state() == State::kStanding); }
  void walk() { stand(); mode = Mode::kWalk; forward = 0.05f; run(2); CHECK(body.state() == State::kWalking); }
};

static void tilt_check() {
  const Vec3 flat{0, 0, 1}, front{0.5f, 0, 0.87f}, back{-0.5f, 0, 0.87f}, left{0, 0.5f, 0.87f},
      right{0, -0.5f, 0.87f}, upside_down{0, 0, -1}, corner{0.4f, 0.4f, 0.82f};
  auto hold = [](TiltCheck& c, Vec3 up, int ticks = 60) { for (int i = 0; i < ticks; ++i) c.step(up); return c.stage(); };
  using S = TiltCheck;
  { S c; CHECK(hold(c, flat) == S::kFront && hold(c, flat) == S::kFront);
    CHECK(hold(c, corner) == S::kFront);  // between two directions: wait
    CHECK(hold(c, front) == S::kLeft && hold(c, front) == S::kLeft);  // must be put down first
    CHECK(hold(c, flat) == S::kLeft && hold(c, left) == S::kPassed); }
  { S c; CHECK(hold(c, upside_down) == S::kWrong); }
  for (Vec3 v : {back, left, right}) { S c; hold(c, flat); CHECK(hold(c, v) == S::kWrong); }
  for (Vec3 v : {back, front, right}) { S c; hold(c, flat); hold(c, front); hold(c, flat); CHECK(hold(c, v) == S::kWrong); }
  { S c; hold(c, flat); for (int i = 0; i < 20; ++i) { hold(c, left, 20); hold(c, flat, 5); } CHECK(c.stage() == S::kFront); }  // a wobble
}

static void body_start() {
  Robot r;
  r.run(5);
  CHECK(r.body.state() == State::kRelaxed && !r.out.torque && r.out.power);  // never moves by itself
  r.mode = Mode::kStand;
  r.run(0.02f);
  CHECK(r.out.torque);
  for (int j = 0; j < kNumLegs; ++j) CHECK(near(r.out.target[j], 0.1f, 0.02f));  // no jump
  r.run(3);
  CHECK(r.body.state() == State::kStanding && r.body.faults() == 0);
  CHECK(r.biggest_step < 0.02f);
  r.mode = Mode::kRest;
  r.run(4);
  CHECK(r.body.state() == State::kResting && r.out.torque);  // time to take hold of it
  r.mode = Mode::kStand;
  r.run(1);
  CHECK(r.body.state() == State::kStanding);  // changed our mind
  r.mode = Mode::kRest;
  r.run(6);
  CHECK(r.body.state() == State::kRelaxed && !r.out.torque);

  auto refuses = [](std::function<void(Robot&)> spoil) {
    Robot q;
    spoil(q);
    q.run(2); q.mode = Mode::kStand; q.run(2);
    CHECK(!q.out.torque && q.body.state() != State::kStanding);
  };
  refuses([](Robot& q) { q.in.imu_ok = false; });
  refuses([](Robot& q) { q.in.tilt_checked = false; });
  refuses([](Robot& q) { q.in.servos_set = false; });
  Robot unchecked;
  unchecked.in.tilt_checked = false;
  unchecked.run(2); CHECK(unchecked.body.faults() == 0);
  unchecked.mode = Mode::kStand; unchecked.run(1); CHECK(unchecked.body.faults() == kFaultNotChecked);
  unchecked.in.tilt_checked = true; unchecked.run(4); CHECK(unchecked.body.faults() == 0 && !unchecked.out.torque);
  refuses([](Robot& q) { q.in.servo[4].ok = false; });
  refuses([](Robot& q) { q.in.servo[2].celsius = 55; });
  refuses([](Robot& q) { q.in.volts = 6.9f; });
  refuses([](Robot& q) { q.in.volts = 0; });
  refuses([](Robot& q) { q.in.up = {0.7f, 0, 0.7f}; });
  refuses([](Robot& q) { q.in.gyro = {1, 0, 0}; });  // being carried

  Robot jam;  // a joint that doesn't arrive
  jam.run(1.5f); jam.mode = Mode::kStand;
  jam.run(4, [&] { jam.in.servo[1].angle = 0.6f; });
  CHECK(jam.body.state() == State::kStopped && jam.body.faults() & kFaultPose);
}

static void body_stops() {
  { Robot r; r.walk();  // fall, then lie there with "walk" still being sent
    r.in.up = {1, 0, 0}; r.run(0.12f);
    CHECK(!r.out.torque && !r.out.power && r.body.faults() & kFaultFell);
    r.in.up = {0, 0, 1}; r.run(5);
    CHECK(!r.out.torque);  // stays down until asked
    r.talking = false; r.run(1); r.talking = true; r.run(3);
    CHECK(!r.out.torque);  // a gap in the messages is not a request
    r.mode = Mode::kRelax; r.run(0.1f); r.mode = Mode::kStand; r.run(4);
    CHECK(r.body.state() == State::kStanding && r.body.faults() == 0); }
  { Robot r; r.walk();  // a single knock is not a fall
    r.in.up = {1, 0, 0}; r.run(0.06f); r.in.up = {0, 0, 1}; r.run(1);
    CHECK(r.body.state() == State::kWalking); }
  { Robot r; r.walk();  // strain: stop first, let go if it goes on
    r.in.servo[1].load = -0.95f; r.run(0.7f);
    CHECK(r.body.state() == State::kStanding && r.out.torque);
    r.run(1.2f);
    CHECK(r.body.state() == State::kStopped && r.body.faults() & kFaultOverload); }
  { Robot r; r.walk();  // short strain, as in every step, is fine
    int i = 0;
    r.run(10, [&] { r.in.servo[1].load = ++i % 30 < 8 ? 0.95f : 0.9f * kLegServo.strain; });
    CHECK(r.body.state() == State::kWalking); }
  { Robot r; r.walk();  // hard drive while swinging fast is not strain, but the same drive while blocked is
    int i = 0;
    const float drive = kLegServo.strain * 1.1f, swing = 0.25f * kLegServo.top_speed * kTickS;
    r.run(5, [&] {
      ++i;
      r.in.servo[1].load = drive;
      r.in.servo[1].angle = r.out.target[1] + (i / 4 % 2 ? 1 : -1) * swing * (float(i % 4) - 1.5f);
    });
    CHECK(r.body.state() == State::kWalking);
    r.run(2, [&] { r.in.servo[1].angle = 0.1f; });
    CHECK(r.body.faults() & kFaultOverload); }
  { Robot r; r.walk();
    r.in.servo[5].ok = false; r.run(0.06f); CHECK(r.body.state() == State::kWalking);
    r.run(0.1f); CHECK(!r.out.torque && r.body.faults() & kFaultServoLost); }
  { Robot r; r.walk();  // getting warm: warn, stop walking, ask to be held, let go
    r.in.servo[0].celsius = 51; r.run(1);
    CHECK(r.body.state() == State::kWalking && r.body.faults() == kFaultWarm);
    r.in.servo[0].celsius = 56; r.run(1);
    CHECK(r.body.state() == State::kStanding && r.out.torque && r.body.faults() & kFaultHot);
    r.in.servo[0].celsius = 50; r.run(5); CHECK(r.body.state() == State::kStanding);
    r.in.servo[0].celsius = 44; r.run(1); CHECK(r.body.state() == State::kWalking && r.body.faults() == 0);
    r.in.servo[0].celsius = 60; r.run(1); CHECK(r.body.state() == State::kResting && r.out.torque);
    r.mode = Mode::kStand; r.run(10); CHECK(r.body.state() == State::kResting);  // no arguing
    r.run(5); CHECK(r.body.state() == State::kRelaxed && !r.out.torque);
    r.mode = Mode::kRelax; r.run(1); r.mode = Mode::kStand; r.run(4); CHECK(!r.out.torque);
    r.in.servo[0].celsius = 40; r.mode = Mode::kRelax; r.run(1); r.mode = Mode::kStand; r.run(4);
    CHECK(r.body.state() == State::kStanding && r.body.faults() == 0); }
  { Robot r; r.walk();  // the effort expected from simulation is allowed
    const float work = kLegServo.limit ? 1.1f : 1.4f;
    r.in.servo[1].load = work * kLegServo.rated; r.run(300);
    CHECK(r.body.state() == State::kWalking && r.body.faults() == 0 && near(r.body.effort(1), work, 0.01f)); }
  if (!kLegServo.limit) { Robot r; r.walk();  // harder work ends in a rest, long before the parts get hot
    r.in.servo[1].load = 0.7f; r.run(20); CHECK(r.body.state() == State::kWalking && r.body.faults() == 0);
    r.run(6); CHECK(r.body.state() == State::kWalking && r.body.faults() == kFaultWarm);
    r.run(20); CHECK(r.body.state() == State::kResting);
    r.run(15); CHECK(!r.out.torque);
    r.in.servo[1].load = 0; r.mode = Mode::kRelax; r.run(60); CHECK(r.body.faults() == 0); }
  { Robot r; r.walk(); r.in.servo[0].celsius = 69; r.run(0.02f); CHECK(!r.out.torque); }
  { Robot r; r.walk(); r.in.imu_ok = false; r.run(0.2f);
    CHECK(r.body.state() == State::kResting); r.run(6); CHECK(!r.out.torque); }
  { Robot r; r.walk();  // head chip dies: stop but stay standing
    r.talking = false; r.run(0.4f); CHECK(r.body.state() == State::kWalking);
    r.run(0.3f); CHECK(r.body.state() == State::kStanding && r.out.torque);
    r.run(20); CHECK(r.body.state() == State::kStanding); }
  { Robot r; r.walk(); r.in.late = true; r.run(0.04f); CHECK(r.body.state() == State::kWalking);
    r.run(0.04f); CHECK(r.body.state() == State::kStanding); }
}

static void body_battery() {
  Robot r; r.walk();
  int i = 0;  // footsteps pull the voltage down for a moment
  r.run(10, [&] { r.in.volts = ++i % 25 < 5 ? 6.3f : 7.3f; });
  CHECK(r.body.state() == State::kWalking && !r.body.status().battery_low);
  r.in.volts = 6.9f; r.run(8);
  CHECK(r.body.status().battery_low && r.body.state() == State::kWalking);  // warning only
  r.in.volts = 6.5f; r.run(10);
  CHECK(r.body.state() == State::kResting && r.out.torque);
  r.run(20);
  CHECK(r.body.state() == State::kRelaxed && !r.out.torque && !r.out.power);
  r.in.volts = 7.5f; r.mode = Mode::kRelax; r.run(30); r.mode = Mode::kStand; r.run(4);
  CHECK(!r.out.torque && !r.out.power);  // voltage recovers at rest: don't be fooled
}

static void body_policy() {
  File file = simple_policy(1, 0.5f);
  Policy p;
  CHECK(!p.load(file.bytes(), file.size()));
  Robot r(&p);
  r.stand();
  CHECK(r.body.status().has_policy);
  // This policy sets action 0 to obs[3], minus the x part of "up".
  r.in.up = {-0.2f, 0, 0.98f};
  r.run(1);
  CHECK(near(r.out.target[0], kStandPose[0] + 0.5f * 0.2f, 0.001f));
  CHECK(r.biggest_step <= kMaxStepPerTick + 1e-5f);
}

static void balance_trim() {
  File file = simple_policy(1, 0.5f);
  Policy p;
  CHECK(!p.load(file.bytes(), file.size()));
  Robot plain(&p), leaning(&p);
  leaning.body.set_balance(3);
  const float lean = 3 / kBalanceHeight;
  plain.stand();
  // Leaning back by this angle is "upright" now, so the walk must want the same as before.
  leaning.in.up = {lean, 0, 1};
  leaning.stand();
  leaning.run(1);
  plain.run(1);
  for (int i = 0; i < 6; ++i)
    if (i != kLAnkle)  // this policy pushes the left ankle to its limit, so it can't show the lean
      CHECK(near(leaning.out.target[i], plain.out.target[i] + (i == kRAnkle ? lean : 0), 0.002f));
  Robot far(&p);
  far.body.set_balance(50);  // a typing mistake must not fold the feet
  far.stand();
  CHECK(far.out.target[2] <= p.default_pose()[2] + kMaxBalance / kBalanceHeight + 1e-4f);
}

// A stand-in for the network that gets up and sits. Goal 0 asks for the standing pose, goal 1
// for bent hips and flippers a little back.
static File simple_moves() {
  File p;
  p.words.push_back(0x4C504750);
  p.h(1, kMoveObs); p.h(kMoveAct, 1); p.h(1, 0);
  p.f(0);
  for (int i = 0; i < kMoveAct; ++i) p.f(1);
  for (int i = 0; i < kMoveAct; ++i) p.f(i == 2 || i == 5 ? -5 * kDeg : 0);
  for (int i = 0; i < kMoveObs; ++i) p.f(0);
  for (int i = 0; i < kMoveObs; ++i) p.f(1);
  p.h(kMoveObs, kMoveAct);
  for (int o = 0; o < kMoveAct; ++o)
    for (int i = 0; i < kMoveObs; ++i) p.f(i != 30 ? 0.f : o == 1 || o == 4 ? -1.f : o >= 6 ? -0.1f : 0.f);
  for (int o = 0; o < kMoveAct; ++o) p.f(0);
  for (int i = 0; i < kMoveObs; ++i) p.f(0);
  for (int o = 0; o < kMoveAct; ++o) p.f(0);
  p.seal();
  return p;
}
static void getting_up() {
  File file = simple_moves(), walk_file = simple_policy(0, 0);
  Policy m(kMoveObs, kMoveAct), w, wrong;
  CHECK(!m.load(file.bytes(), file.size()) && !w.load(walk_file.bytes(), walk_file.size()));
  CHECK(wrong.load(file.bytes(), file.size()) && Policy(kMoveObs, kMoveAct).load(walk_file.bytes(), walk_file.size()));
  const Vec3 down{1, 0, 0}, up{0, 0, 1};
  auto fall = [&](Robot& r) { r.walk(); r.in.up = down; r.in.gyro = {3, 0, 0}; r.run(0.12f); };
  { Robot r(&w, &m); fall(r);
    CHECK(r.body.state() == State::kFallen && !r.out.torque && r.out.power && r.body.faults() & kFaultFell);
    r.run(5); CHECK(r.body.state() == State::kFallen && !r.out.torque);  // rolling or being carried: wait
    r.in.gyro = {0, 0, 0}; r.run(0.9f); CHECK(!r.out.torque);
    r.run(0.3f); CHECK(r.body.state() == State::kGettingUp && r.out.torque && r.out.read_flippers);
    CHECK(r.out.hold[kLFlipper] && r.out.hold[kRFlipper]);
    r.run(1); r.in.up = up; r.run(0.4f); CHECK(r.body.state() == State::kGettingUp);
    r.run(0.3f); CHECK(r.body.state() == State::kStanding && r.out.torque && !r.out.read_flippers);
    r.run(3); CHECK(r.body.state() == State::kStanding);  // "walk" is still being sent, but it needs a new request
    r.mode = Mode::kStand; r.run(0.1f); r.mode = Mode::kWalk; r.run(1);
    CHECK(r.body.state() == State::kWalking && r.body.faults() == 0); }
  { Robot r(&w, &m); fall(r); r.in.gyro = {0, 0, 0};  // never gets there: three tries, then ask for help
    int tries = 0; State was = r.body.state();
    r.run(40, [&] { tries += r.body.state() == State::kGettingUp && was != State::kGettingUp; was = r.body.state(); });
    CHECK(tries == kMoveTries && r.body.state() == State::kStopped && !r.out.torque);
    r.run(20); CHECK(!r.out.torque);
    r.mode = Mode::kRelax; r.run(0.1f); r.mode = Mode::kStand; r.run(0.2f);
    CHECK(r.body.state() == State::kGettingUp);  // asked to stand while lying down
    r.mode = Mode::kRelax; r.run(0.04f); CHECK(r.body.state() == State::kRelaxed && !r.out.torque); }
  { Robot r(&w, &m); fall(r); r.run(21); CHECK(r.body.state() == State::kStopped); }  // never still
  { Robot r(&w, &m); fall(r); r.mode = Mode::kRelax; r.in.gyro = {0, 0, 0}; r.run(3);
    CHECK(r.body.state() == State::kRelaxed && !r.out.torque); }
  for (int k = 0; k < 4; ++k) {  // not ready for it: motors off, as before
    Robot r(&w, &m); r.walk();
    if (k == 0) r.in.flippers_checked = false;
    if (k == 1) r.in.servo[kRFlipper].ok = false;
    if (k == 2) r.in.servo[kLRoll].celsius = 56;
    if (k == 3) r.in.volts = 6.0f;
    r.run(k == 3 ? 10 : 0.3f); r.in.up = down; r.run(0.12f);
    CHECK(!r.out.torque && r.body.state() != State::kFallen); }
  { Robot r(&w, &m); fall(r); r.in.gyro = {0, 0, 0}; r.run(1.5f); CHECK(r.body.state() == State::kGettingUp);
    r.in.servo[kLFlipper].ok = false; r.run(0.2f);
    CHECK(r.body.state() == State::kStopped && r.body.faults() & kFaultServoLost); }
  { Robot r(&w, &m); fall(r); r.in.gyro = {0, 0, 0}; r.run(1.5f);
    r.in.imu_ok = false; r.run(0.2f); CHECK(r.body.state() == State::kStopped && !r.out.torque); }
  { Robot r(&w, &m); fall(r); r.in.gyro = {0, 0, 0}; r.run(1.5f);
    r.in.servo[1].load = 0.95f; r.run(1.6f); CHECK(r.body.state() == State::kStopped && r.body.faults() & kFaultOverload); }

  // A flipper that pushes hard: let go after 1 s if blocked or pushed back, after 1.5 s if it moves on.
  for (int k = 0; k < 4; ++k) {
    Robot r(&w, &m); fall(r); r.in.gyro = {0, 0, 0}; r.run(1.5f);
    CHECK(r.body.state() == State::kGettingUp && r.out.hold[kLFlipper]);
    const float target = r.out.target[kLFlipper], step = 0.15f * kSmallServo.top_speed * kTickS;
    int n = 0, held = 0;
    r.run(2, [&] {
      const float way = k == 1 ? -2.7f + step * n : k == 2 ? -0.1f - step * n : -0.5f;
      r.in.servo[kLFlipper].angle = target + way;
      // The last one relaxes for a moment every 0.8 s, so it is never let go.
      r.in.servo[kLFlipper].load = k == 3 && n % 40 == 39 ? 0.5f : -0.9f;
      ++n; held += r.out.hold[kLFlipper]; });
    const int want[] = {kMoveStrainTicks, kMovePushTicks, kMoveStrainTicks, 100};
    CHECK(std::abs(held - want[k]) <= 2 && r.out.hold[kRFlipper] && r.body.state() == State::kGettingUp); }
  // The servo's own limits can make that stricter, never looser.
  struct { float level; int ms; float load; int ticks; } const own[] = {
      {0.8f, 2000, 0.9f, 75}, {0.8f, 2500, 0.9f, 75}, {0.8f, 1000, 0.9f, 37}, {0.6f, 1000, 0.7f, 37},
      {1.0f, 2000, 0.9f, 75}, {0.8f, 1000, 0.7f, 100}};
  for (const auto& c : own) {
    Robot r(&w, &m); r.body.set_protection(kLFlipper, c.level, c.ms);
    fall(r); r.in.gyro = {0, 0, 0}; r.run(1.5f);
    const float target = r.out.target[kLFlipper], step = 0.15f * kSmallServo.top_speed * kTickS;
    int n = 0, held = 0;
    r.run(2, [&] {
      r.in.servo[kLFlipper].angle = target - 3.3f + step * n++;
      r.in.servo[kLFlipper].load = c.load;
      held += r.out.hold[kLFlipper]; });
    CHECK(std::abs(held - c.ticks) <= 2 && r.out.hold[kRFlipper]); }

  { Robot r(&w, &m); r.walk(); r.mode = Mode::kSit; r.biggest_step = 0;
    r.run(1); CHECK(r.body.state() == State::kSittingDown);
    float worst = 0;  // the foot rule holds all the way
    r.run(1.5f, [&] { worst = std::min(worst, r.out.target[kLPitch] + r.out.target[kLAnkle]); });
    CHECK(near(r.out.target[kLPitch], -75 * kDeg, 0.02f) && near(r.out.target[kLAnkle], kMovePitchPlusAnkleMin + 75 * kDeg, 0.02f));
    CHECK(worst > kMovePitchPlusAnkleMin - 0.01f && near(r.out.target[kLFlipper], -10 * kDeg, 0.02f));
    CHECK(r.biggest_step <= kMaxStepPerTick + 1e-5f);
    r.run(2); CHECK(r.body.state() == State::kSeated && !r.out.torque && r.body.faults() == 0);
    r.run(30); CHECK(r.body.state() == State::kSeated);
    r.biggest_step = 0; r.mode = Mode::kStand; r.run(3);
    CHECK(r.body.state() == State::kStanding && r.biggest_step <= kMaxStepPerTick + 1e-5f);
    r.mode = Mode::kSit; r.run(1); r.mode = Mode::kStand; r.run(2); CHECK(r.body.state() == State::kStanding); }
  { Robot r(&w); r.walk(); r.mode = Mode::kSit; r.run(1); CHECK(r.body.state() == State::kResting && r.out.torque);
    r.run(6); CHECK(r.body.state() == State::kRelaxed); }  // can't sit: ask to be held
}

static void bench() {
  auto go = [](Bench& b, BodyInput& in, float seconds, std::function<void(BodyOutput&)> each = nullptr) {
    Bench::Result r = Bench::kBusy;
    BodyOutput out;
    for (int i = 0; i < int(seconds * 50) && b.busy(); ++i) {
      in.now_ms += 20;
      r = b.step(in, &out);
      CHECK((r == Bench::kBusy) || !out.torque);
      for (int j = 0; j < kNumServos; ++j)
        if (out.torque && out.hold[j]) in.servo[j].angle = out.target[j];
      if (each) each(out);
    }
    return r;
  };
  auto ready = [] { BodyInput in; in.volts = 7.8f; for (auto& s : in.servo) s = {true, 0.3f, 0, 30}; return in; };
  { Bench b; BodyInput in = ready(); b.start(Bench::kMiddle, kRFlipper);
    go(b, in, 5, [](BodyOutput& o) { for (int j = 0; j < kRFlipper; ++j) CHECK(!o.hold[j]); });
    CHECK(b.busy() && near(in.servo[kRFlipper].angle, kFlipperMiddle, 0.001f));
    CHECK(scs::to_steps(kRFlipper, in.servo[kRFlipper].angle) == kScs0009.centre);
    CHECK(go(b, in, 200) == Bench::kTimeUp && !b.busy()); }
  { Bench b; BodyInput in = ready(); b.start(Bench::kFlippers);
    float lo[2] = {}, hi[2] = {};
    CHECK(go(b, in, 60, [&](BodyOutput&) { for (int k = 0; k < 2; ++k) {
      lo[k] = std::min(lo[k], in.servo[kLFlipper + k].angle); hi[k] = std::max(hi[k], in.servo[kLFlipper + k].angle); } }) == Bench::kPassed);
    for (int k = 0; k < 2; ++k) CHECK(near(lo[k], -100 * kDeg, 0.01f) && near(hi[k], 180 * kDeg, 0.01f)); }
  { Bench b; BodyInput in = ready(); b.start(Bench::kFlippers);  // something is in the way at 90 degrees
    CHECK(go(b, in, 60, [&](BodyOutput&) { in.servo[kLFlipper].angle = std::min(in.servo[kLFlipper].angle, 90 * kDeg); }) == Bench::kBlocked);
    CHECK(b.joint() == kLFlipper && near(b.angle(), 90 * kDeg, 0.01f)); }
  { Bench b; BodyInput in = ready(); in.servo[kRFlipper].ok = false; b.start(Bench::kFlippers);
    CHECK(go(b, in, 60) == Bench::kNoAnswer && b.joint() == kRFlipper); }
  { Bench b; BodyInput in = ready(); b.start(Bench::kStraight); go(b, in, 3);
    CHECK(b.busy()); for (int j = 0; j < kNumLegs; ++j) CHECK(near(in.servo[j].angle, 0, 0.001f));
    b.stop(); in.servos_set = false; b.start(Bench::kStraight); CHECK(go(b, in, 1) == Bench::kNotReady); }
  scs::set_fix(kLFlipper, 5 * kDeg);  // sits 5 degrees too far forward
  CHECK(near(scs::to_rad(kLFlipper, kScs0009.centre), 45 * kDeg, 0.001f));
  for (float a : {-100.f, 0.f, 60.f, 180.f}) CHECK(near(scs::to_rad(kLFlipper, scs::to_steps(kLFlipper, a * kDeg)), a * kDeg, 0.004f));
  scs::set_fix(kLFlipper, NAN); scs::set_fix(kLFlipper, 0);
  for (int j : {int(kLFlipper), int(kRFlipper)})
    for (float a : {-100.f, 0.f, 180.f}) CHECK(near(scs::to_rad(j, scs::to_steps(j, a * kDeg)), a * kDeg, 0.004f));
}

static float too_far(const float* q) {  // how much the worst rule is broken, rad
  return std::max({std::fabs(q[1] + q[2]) - kMaxPitchPlusAnkle, std::fabs(q[4] + q[5]) - kMaxPitchPlusAnkle,
                   q[3] - q[0] - kMaxInwardRoll, 0.f});
}
static void leg_rules() {
  const float in[][6] = {{5, 0, -3, 5, 0, -3}, {-10, 0, 0, 10, 0, 0}, {0, 25, 20, 0, -30, -10}};
  const float want[][6] = {{5, 0, -3, 5, 0, -3}, {-0.5f, 0, 0, 0.5f, 0, 0}, {0, 25, 5, 0, -30, 0}};
  for (int k = 0; k < 3; ++k) {
    float q[6];
    for (int i = 0; i < 6; ++i) q[i] = in[k][i] * kDeg;
    keep_legs_clear(q);
    for (int i = 0; i < 6; ++i) CHECK(near(q[i], want[k][i] * kDeg, 1e-5f));
  }
  std::srand(1);
  auto any = [](float* q) {
    for (int i = 0; i < 6; ++i)
      q[i] = kJoints[i].min + (kJoints[i].max - kJoints[i].min) * float(std::rand()) / float(RAND_MAX);
  };
  float now[6] = {};
  for (int k = 0; k < 3000; ++k) {  // jump about, with the step limit in between
    float q[6]; any(q); keep_legs_clear(q);
    bool fine = too_far(q) < 1e-5f;
    for (int i = 0; i < 6; ++i) fine &= q[i] >= kJoints[i].min - 1e-5f && q[i] <= kJoints[i].max + 1e-5f;
    for (int t = 0; t < 4; ++t) {
      for (int i = 0; i < 6; ++i) now[i] += fmaxf(-kMaxStepPerTick, fminf(kMaxStepPerTick, q[i] - now[i]));
      fine &= too_far(now) < 1e-4f;
    }
    CHECK(fine);
  }
  // Standing up from legs left in a bad place: only ever gets better, without a jump.
  Robot r;
  const float bad[6] = {-15, 25, 20, 15, -25, -20};
  for (int i = 0; i < 6; ++i) r.in.servo[i].angle = bad[i] * kDeg;
  r.run(1.5f); r.mode = Mode::kStand;
  float was = 9;
  r.run(4, [&] { if (r.out.torque) { const float f = too_far(r.out.target); CHECK(f <= was + 1e-5f); was = f; } });
  CHECK(r.body.state() == State::kStanding && was == 0 && r.biggest_step < 0.03f);
}

static void extras() {
  Robot r; r.stand();
  CHECK(r.out.hold[kHead] && r.out.hold[kLFlipper] && r.out.hold[kRFlipper]);
  r.in.command.head = 5;
  float fastest = 0, was = r.out.target[kHead];
  r.run(2, [&] { fastest = fmaxf(fastest, std::fabs(r.out.target[kHead] - was)); was = r.out.target[kHead]; });
  CHECK(near(r.out.target[kHead], kJoints[kHead].max, 0.001f));
  CHECK(fastest <= kHeadSpeed * kTickS + 1e-5f);
  r.in.command.gesture = Gesture::kFlap; r.in.command.gesture_seq = 1;
  float top = 0;
  r.run(2, [&] { top = fmaxf(top, r.out.target[kLFlipper]); });
  r.run(1);
  CHECK(top > 0.8f && near(r.out.target[kLFlipper], 0, 0.01f));  // once, though still being sent

  // A straining leg: head stays where it is, then moves on.
  r.in.command.head = -0.5f; r.in.servo[1].load = 0.95f;
  r.run(0.12f); was = r.out.target[kHead]; r.run(0.2f);
  CHECK(r.out.target[kHead] == was && r.out.hold[kHead]);
  r.in.servo[1].load = 0; r.run(3);
  CHECK(near(r.out.target[kHead], -0.5f, 0.001f));

  // A blocked head goes limp, the legs carry on, and it starts again without a jump.
  r.in.servo[kHead].load = 0.95f; r.in.servo[kHead].angle = 0.2f;
  r.run(0.5f);
  CHECK(!r.out.hold[kHead] && r.out.torque && r.out.hold[0] && r.body.faults() == 0);
  r.in.servo[kHead].load = 0;
  float first = 9;
  r.run(12, [&] { if (r.out.hold[kHead] && first == 9) first = r.out.target[kHead]; });
  CHECK(near(first, 0.2f, 0.05f) && r.out.hold[kHead]);

  // Read one tick in three, as on the robot.
  Robot q; int n = 0;
  auto turns = [&] { ++n; for (int i = 0; i < 3; ++i) q.in.servo[kHead + i].ok = n % 3 == i; };
  q.run(1.5f, turns); q.mode = Mode::kStand; q.run(4, turns);
  CHECK(q.body.state() == State::kStanding && q.out.hold[kHead] && q.out.hold[kRFlipper]);
  q.in.servo[kLFlipper].celsius = 65; q.run(0.2f, turns);
  CHECK(!q.out.hold[kLFlipper] && q.out.hold[kRFlipper] && q.body.state() == State::kStanding);

  // Built without head and flippers: it still stands, and never drives them.
  Robot bare;
  for (int i = kNumLegs; i < kNumServos; ++i) bare.in.servo[i].ok = false;
  bare.stand();
  CHECK(!bare.out.hold[kHead] && !bare.out.hold[kLFlipper] && bare.out.hold[kRAnkle]);

  r.in.up = {1, 0, 0}; r.run(0.2f);  // a fall lets go of everything
  for (bool h : r.out.hold) CHECK(!h);
}

// ---------------------------------------------------------------- head
static void brain() {
  Brain b;
  uint32_t t = 1000;
  Status s;
  auto drain = [&] { Sound last = Sound::kNone; for (Sound x; (x = b.next_sound()) != Sound::kNone;) last = x; return last; };
  auto run = [&](uint32_t ms) { Command c; for (uint32_t e = t + ms; t < e;) { t += 100; b.on_status(s, t); c = b.tick(t); } return c; };
  s.state = State::kRelaxed;
  run(500);
  b.on_phrase(Phrase::kForward, t);
  CHECK(drain() == Sound::kStandFirst && run(100).mode == Mode::kRelax);  // must stand first
  b.on_phrase(Phrase::kStandUp, t);
  CHECK(run(500).mode == Mode::kStand);
  s.state = State::kStanding; run(2000); drain();
  b.on_phrase(Phrase::kForward, t);
  Command c = run(1000);
  CHECK(c.mode == Mode::kWalk && c.forward > 0 && b.always_listen() && drain() == Sound::kYes);
  s.state = State::kWalking;
  s.faults = kFaultWarm; run(500); CHECK(b.next_sound() == Sound::kFeelBad && drain() == Sound::kNone);
  s.faults = 0;
  c = run(5500);
  CHECK(c.mode == Mode::kStand && c.forward == 0);  // stops by itself
  b.on_phrase(Phrase::kLeft, t); c = run(200); CHECK(c.turn > 0);
  b.on_phrase(Phrase::kStop, t); c = run(200); CHECK(c.mode == Mode::kStand && c.turn == 0);
  b.on_phrase(Phrase::kBackward, t); CHECK(drain() == Sound::kNoBackward);
  s.has_policy = true; run(100);
  b.on_phrase(Phrase::kBackward, t); CHECK(run(200).forward < 0);

  b.on_phrase(Phrase::kFollowMe, t);
  CHECK(b.looking_for() == Sighting::kPerson && run(300).mode == Mode::kStand);
  Sighting p; p.what = Sighting::kPerson; p.x = 0.8f; p.size = 0.4f;
  b.on_sighting(p, t); c = run(100);
  CHECK(c.mode == Mode::kWalk && c.turn < 0 && c.forward == 0);  // on the right: turn right
  p.x = 0; b.on_sighting(p, t); c = run(100); CHECK(c.forward > 0);
  p.size = 0.9f; b.on_sighting(p, t); c = run(100); CHECK(c.mode == Mode::kStand);
  p.size = 0.4f; b.on_sighting(p, t); run(100);
  CHECK(run(2500).mode == Mode::kStand);  // lost from view
  run(30000); CHECK(b.looking_for() == Sighting::kNothing);

  s.state = State::kRelaxed; b.on_phrase(Phrase::kSitDown, t); run(500); drain();
  b.on_phrase(Phrase::kWhatDoYouSee, t); run(500);  // works while sitting
  b.on_sighting(p, t); CHECK(drain() == Sound::kSeeYou && b.looking_for() == Sighting::kNothing);

  s.state = State::kStanding; b.on_phrase(Phrase::kStandUp, t); run(500);
  b.on_phrase(Phrase::kSitDown, t); CHECK(run(200).mode == Mode::kSit);
  s.state = State::kSeated; CHECK(run(5000).mode == Mode::kSit); drain();
  b.on_phrase(Phrase::kStandUp, t); CHECK(run(3000).mode == Mode::kStand);
  CHECK(run(2000).mode == Mode::kSit && drain() == Sound::kSad);  // it couldn't get up
  s.state = State::kStanding; b.on_phrase(Phrase::kStandUp, t); run(500);
  b.on_phrase(Phrase::kForward, t); run(200); drain();
  s.state = State::kFallen; CHECK(run(200).mode == Mode::kStand && b.always_listen());
  b.on_phrase(Phrase::kStop, t); CHECK(run(200).mode == Mode::kRelax);
  s.state = State::kStanding; b.on_phrase(Phrase::kStandUp, t); run(500); drain();
  b.on_remote(9.f, 0, 60000, t);
  c = run(100); CHECK(near(c.forward, kMaxForward, 1e-6f));  // the PC can't exceed the limits
  CHECK(run(5000).mode == Mode::kStand);
  b.on_remote(NAN, 0, 1000, t); CHECK(run(100).forward == 0);
  b.on_phrase(Phrase::kForward, t); run(100);
  s.state = State::kStopped; c = run(100);
  CHECK(c.mode == Mode::kRelax && b.next_sound() == Sound::kAlarm && drain() == Sound::kHelp);
  b.on_phrase(Phrase::kStandUp, t); CHECK(b.tick(t).mode == Mode::kStand);
}

static void eyes() {
  const int w = 320, h = 240;
  std::vector<uint8_t> px(w * h * 2);
  auto paint = [&](int cx, int cy, int rad, bool bar) {
    for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
      const bool in = bar ? std::abs(y - cy) < 6 : (x - cx) * (x - cx) + (y - cy) * (y - cy) < rad * rad;
      const int v = in ? 25 << 11 | 8 << 5 | 4 : 14 << 11 | 28 << 5 | 14;
      px[2 * (y * w + x)] = uint8_t(v >> 8); px[2 * (y * w + x) + 1] = uint8_t(v);
    }
  };
  paint(240, 120, 20, false);
  Sighting s = find_red_ball(px.data(), w, h);
  CHECK(s.what == Sighting::kBall && near(s.x, 0.5f, 0.03f) && near(s.size, 40 / 240.f, 0.02f));
  paint(0, 120, 0, true);
  CHECK(find_red_ball(px.data(), w, h).what == Sighting::kNothing);  // a red shelf isn't a ball
  paint(0, 0, 0, false);
  CHECK(find_red_ball(px.data(), w, h).what == Sighting::kNothing);
}

static void voice() {
  Chirper c;
  for (int s = 1; s < int(Sound::kCount); ++s) {
    if (s == 8 || s == 9 || Sound(s) == Sound::kHoldMe || Sound(s) == Sound::kHelp) continue;
    c.start(Sound(s));
    int16_t b[160]; int blocks = 0, peak = 0, jump = 0, was = 0;
    while (c.playing() && blocks < 1000) {
      c.fill(b, 160, 0.25f); ++blocks;
      for (int v : b) { peak = std::max(peak, std::abs(v)); jump = std::max(jump, std::abs(v - was)); was = v; }
    }
    CHECK(blocks > 4 && blocks < 100 && peak > 4000 && peak <= 8000 && jump < 9000);
    c.fill(b, 160, 0.25f); CHECK(b[0] == 0 && b[159] == 0);
  }
  for (int i = 0; i < kNumPhrases; ++i)
    for (const char* p = kPhrases[i].text; *p; ++p) CHECK((*p >= 'a' && *p <= 'z') || *p == ' ');
}

static void recorded_lines() {
  // One line of four samples. The codes 7 7 F 0 were worked out by hand from the
  // IMA tables: steps 7, 16, 34, 73.
  std::vector<uint8_t> f = {'P', 'G', 'V', 'C', 1, 0, 1, 0, 14, 0, 0, 0, 20, 0, 0, 0, 4, 0, 0, 0, 0x77, 0x0F};
  Voice v;
  CHECK(v.load(f.data(), f.size()));
  CHECK(!v.start(Sound::kFish) && !v.playing());
  CHECK(v.start(Sound::kHello) && v.playing());
  int16_t b[6] = {9, 9, 9, 9, 9, 9};
  v.fill(b, 6, 1.f);
  CHECK(b[0] == 11 && b[1] == 41 && b[2] == -22 && b[3] == -13 && b[4] == 0 && b[5] == 0 && !v.playing());
  for (size_t n = 0; n < f.size(); ++n) CHECK(!v.load(f.data(), n) && !v.start(Sound::kHello));
  f[16] = 5; CHECK(!v.load(f.data(), f.size()));  // longer than the file
  const uint8_t none[8] = {'P', 'G', 'V', 'C', 1, 0, 0, 0};
  CHECK(v.load(none, 8) && !v.start(Sound::kHello));
}

int main() {
  const struct { const char* name; void (*fn)(); } all[] = {
      {"servo messages", servo_messages}, {"balance", balance}, {"policy file", policy_file},
      {"wire between chips", link}, {"direction check", tilt_check}, {"start-up", body_start}, {"emergency stops", body_stops},
      {"battery", body_battery}, {"running a policy", body_policy}, {"balance trim", balance_trim}, {"getting up and sitting", getting_up}, {"set-up by hand", bench}, {"head and flippers", extras}, {"legs keep clear", leg_rules},
      {"behaviour", brain}, {"ball spotting", eyes}, {"chirps", voice}, {"recorded lines", recorded_lines}};
  for (const auto& t : all) {
    const int was = failed;
    t.fn();
    printf("%s  %s\n", failed == was ? "ok    " : "FAILED", t.name);
  }
  printf("%d checks, %d failed\n", checks, failed);
  return failed != 0;
}
