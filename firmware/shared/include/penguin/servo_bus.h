// SPDX-License-Identifier: MIT
// Messages for Feetech SCS servos. Written from the published register table and
// packet layout. No GPL library code is used.
//
// All servos share one wire. Each message is
//   FF FF  id  length  instruction  data...  checksum
// and only the servo with that id answers.
#pragma once
#include <cstddef>
#include <cstdint>

namespace penguin {
namespace scs {

constexpr uint8_t kBroadcast = 0xFE;
enum Reg : uint8_t {
  kRegId = 5, kRegGain = 21, kRegDamping = 22, kRegTorque = 40, kRegGoal = 42, kRegLock = 48, kRegPosition = 56,
};
constexpr int kFeedbackLen = 8;  // position, speed, load, voltage, temperature

struct Feedback {
  int position;       // steps, 0 to 1023
  float load;         // -1 to 1, share of full drive (not a true torque)
  float volts;
  float celsius;
  uint8_t error;      // bits set by the servo: voltage, heat, overload
};

// Each builder returns the number of bytes written to `out`.
size_t ping(uint8_t id, uint8_t* out);
size_t read(uint8_t id, uint8_t reg, uint8_t count, uint8_t* out);
size_t write(uint8_t id, uint8_t reg, const uint8_t* data, uint8_t count, uint8_t* out);
// One message that moves every servo at the same moment. No servo answers it.
size_t sync_goals(const uint8_t* ids, const int* steps, int n, uint8_t* out);
size_t sync_torque(const uint8_t* ids, const bool* on, int n, uint8_t* out);
constexpr size_t kMaxPacket = 128;

// Size of the answer to read(): header, id, length, error, data, checksum.
constexpr size_t reply_size(size_t count) { return count + 6; }

// Checks an answer. The chip's own echo must be removed first, because an echoed
// request looks like a valid answer.
bool parse_reply(const uint8_t* buf, size_t len, uint8_t id, uint8_t* data,
                 size_t count, uint8_t* error);
bool parse_feedback(const uint8_t* buf, size_t len, uint8_t id, Feedback* out);

int to_steps(int joint, float rad);
float to_rad(int joint, int steps);

}  // namespace scs
}  // namespace penguin
