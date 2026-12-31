// SPDX-License-Identifier: MIT
// Messages between the head chip and the body chip, over a serial wire.
//   A5 5A  type  length  data...  crc16 (low byte first)
// A damaged message fails the check and is dropped. The next one follows soon.
#pragma once
#include <cstddef>
#include <cstdint>

namespace penguin {

enum class Mode : uint8_t { kRelax = 0, kStand = 1, kWalk = 2, kRest = 3, kSit = 4 };
enum class Gesture : uint8_t { kNone = 0, kFlap = 1, kWave = 2, kWiggle = 3 };

struct Command {       // head to body, about 10 times a second
  Mode mode = Mode::kRelax;
  float forward = 0;   // m/s
  float turn = 0;      // rad/s, left positive
  float head = 0;      // rad, left positive
  Gesture gesture = Gesture::kNone;
  uint8_t gesture_seq = 0;  // changes once for each new gesture
};

enum class State : uint8_t { kStarting, kRelaxed, kStandingUp, kStanding, kWalking,
                             kResting, kStopped, kFallen, kGettingUp, kSittingDown, kSeated };

enum Fault : uint16_t {
  kFaultFell = 1, kFaultOverload = 2, kFaultServoLost = 4, kFaultImu = 8,
  kFaultHot = 16, kFaultBattery = 32, kFaultLate = 64, kFaultPose = 128,
  kFaultLink = 256, kFaultPolicy = 512, kFaultNotChecked = 1024,
  kFaultWarm = 2048,  // only a warning
};

struct Status {        // body to head, 5 times a second
  State state = State::kStarting;
  uint16_t faults = 0;
  float volts = 0, tilt = 0, hottest = 0;
  bool battery_low = false;
  bool has_policy = false;
};

constexpr size_t kLinkMax = 32;
size_t encode(const Command& c, uint8_t* out);
size_t encode(const Status& s, uint8_t* out);

class LinkParser {
 public:
  enum Kind { kNothing, kCommand, kStatus };
  Kind feed(uint8_t byte);        // call for every received byte
  const Command& command() const { return cmd_; }
  const Status& status() const { return status_; }
 private:
  uint8_t b_[kLinkMax];
  size_t n_ = 0;
  Command cmd_;
  Status status_;
};

}  // namespace penguin
