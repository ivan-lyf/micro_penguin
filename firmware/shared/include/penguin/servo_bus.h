// SPDX-License-Identifier: MIT
// Messages for Feetech bus servos. The kinds differ in byte order and addresses, see
// ServoType in penguin_config.h. Written from the published register table and
// packet layout. No GPL library code is used.
//
// All servos share one wire. Each message is
//   FF FF  id  length  instruction  data...  checksum
// and only the servo with that id answers.
#pragma once
#include <cstddef>
#include <cstdint>

#include "penguin_config.h"

namespace penguin {
namespace scs {

constexpr uint8_t kBroadcast = 0xFE;
enum Reg : uint8_t {
  kRegModel = 3, kRegId = 5, kRegTorque = 40, kRegGoal = 42, kRegPosition = 56,  // the same for all
};
constexpr int kFeedbackLen = 10;  // position, speed, load, voltage, temperature, a spare byte, status

struct Feedback {
  int position;       // steps
  float load;         // -1 to 1, share of full drive (not a true torque)
  float volts;
  float celsius;
  uint8_t error;      // bits set by the servo. The one we use:
  bool overload() const { return error & 32; }
};

// Each builder returns the number of bytes written to `out`.
size_t ping(uint8_t id, uint8_t* out);
size_t read(uint8_t id, uint8_t reg, uint8_t count, uint8_t* out);
size_t write(uint8_t id, uint8_t reg, const uint8_t* data, uint8_t count, uint8_t* out);
// One message that moves every servo at the same moment. No servo answers it.
size_t sync_goals(const int* joints, const int* steps, int n, uint8_t* out);
size_t sync_torque(const uint8_t* ids, const bool* on, int n, uint8_t* out);
constexpr size_t kMaxPacket = 128;

// Size of the answer to read(): header, id, length, error, data, checksum.
constexpr size_t reply_size(size_t count) { return count + 6; }

// Checks an answer. The chip's own echo must be removed first, because an echoed
// request looks like a valid answer.
bool parse_reply(const uint8_t* buf, size_t len, uint8_t id, uint8_t* data,
                 size_t count, uint8_t* error);
bool parse_feedback(const uint8_t* buf, size_t len, uint8_t id, const cfg::ServoType& type,
                    Feedback* out);
// How a small servo (SCS0009) protects itself: above `level` of full drive for `ms`, it cuts its
// own strength. From the maker's table for this family, not measured on an SCS0009.
struct Protection { bool on; float level; int ms; float left; };
constexpr uint8_t kRegProtection = 37, kRegProtectionOn = 19;  // three bytes, one byte
// Null if they can be used. Otherwise says why not.
const char* parse_protection(const uint8_t three[3], uint8_t switches, Protection* out);
// Two-byte numbers, in the order this kind of servo uses.
void put16(const cfg::ServoType& type, int value, uint8_t* out);
int get16(const cfg::ServoType& type, const uint8_t* p);
// The kind of servo that should have this address. Unknown addresses count as a leg.
const cfg::ServoType& type_of(uint8_t id);

// How far a joint really sits ahead of what its servo says, in rad. For flippers, whose horn
// can't be fitted at the exact angle. Limited to kMaxFlipperFix.
void set_fix(int joint, float rad);
int to_steps(int joint, float rad);
float to_rad(int joint, int steps);

}  // namespace scs
}  // namespace penguin
