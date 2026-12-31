// SPDX-License-Identifier: MIT
// Everything on the body chip that touches a pin.
#pragma once
#include <cstdint>

#include "penguin/attitude.h"
#include "penguin/body.h"
#include "penguin/link.h"
#include "penguin/servo_bus.h"

namespace hw {

void power_pin_off();  // call first: servos stay off while the chip starts
void init();
void servo_power(bool on);

// ---- servo bus. Used by the control task only.
bool servo_read(uint8_t id, penguin::scs::Feedback* out);
bool servo_ping(uint8_t id);
void servo_goals(const int* steps, const bool* hold);  // those that hold, at once
void servo_torque(const bool* on);         // each servo: hold or limp
void servo_all_limp();
const cfg::ServoType* servo_kind(uint8_t id);  // asks the servo. Null if it isn't one we know
bool servo_set_id(uint8_t from, uint8_t to);
bool servo_gains(uint8_t id, uint8_t* gain, uint8_t* damping);
bool servo_set_gain(uint8_t id, uint8_t gain);  // until its power goes off. True if confirmed
// Reads how a small servo protects itself. Changes nothing. False if there was no answer.
bool servo_protection(uint8_t id, uint8_t* three, uint8_t* switches);
bool servo_prepare(uint8_t id);  // the gain and drive limit for its kind. True if confirmed

// ---- balance sensor
bool imu_start();                          // true if the sensor answered
bool imu_read(penguin::Vec3* gyro, penguin::Vec3* accel);  // rad/s and g, body frame

// ---- the rest
float battery_volts();
int link_read(uint8_t* buf, int size);     // returns at once
void link_write(const uint8_t* buf, int size);
bool tilt_check_saved();                   // passed before, with the same kImuMount
void tilt_check_save(bool passed);
// Settings typed in by the owner, kept without power. 0 if never saved.
//   "balance" mm, "fix7" and "fix8" flipper corrections in degrees, "flip_ok" 1 after the end check
float saved(const char* name);
void save(const char* name, float value);
const uint8_t* policy_data(const char* area, size_t* size);  // "policy" or "moves" in the flash

}  // namespace hw
