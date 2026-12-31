// SPDX-License-Identifier: MIT
// The one place for pins, parts and limits. Both chips and the tests use it.
//
// The body chip's pins come from the finished schematic. The board has not been made
// or tested yet, so check them against its pin map before powering anything.
#pragma once
#include <cstdint>

namespace cfg {

constexpr float kDeg = 3.14159265f / 180.0f;

// ---------------------------------------------------------------- servo types
// Everything the program has to know about a kind of servo. Both kinds below use the same
// kind of message at the same speed, so they can share one wire.
struct ServoType {
  const char* name;
  uint8_t model[2];      // what it answers at addresses 3 and 4
  bool low_byte_first;
  int centre, last_step;
  float steps_per_rad;
  uint8_t reg_lock;      // protects the stored settings
  // How hard it pushes back when off target, 1 to 254. Lower is softer. 0 leaves it alone.
  uint8_t reg_gain, gain;
  bool gain_is_stored;   // lock first, so the change only lasts until power goes off
  // Highest drive it may use, in thousandths. 0: this kind has no such setting.
  uint8_t reg_limit;
  uint16_t limit;
  float strain;          // counts as straining, as a share of full drive, when not moving
  float top_speed;       // rad/s at full drive with no load
  float rated;           // drive at the most torque it can keep up for long
};
// 1024 steps over 300 degrees, from the datasheet. Rated 0.7 of 2.3 kg.cm. Sources for the
// addresses are in README.md. The stiffness is unknown, so the gain is left alone.
inline constexpr ServoType kScs0009 = {"SCS0009", {5, 4}, false, 511, 1023, 1024 / (300 * kDeg),
                                48, 21, 0, true, 0, 0, 0.80f, 10.5f, 0.30f};
// 4096 steps in a full turn. PROVISIONAL, see hardware/servo-data.md: gain 24 should give about
// 4 N.m per rad, which is what the walk was trained for. 40 % drive, so that three stalled leg
// servos don't ask too much of their 6 V supply. It strains at 80 % of that limit. Rated
// 0.294 of the 0.85 N.m it probably pushes at standstill.
inline constexpr ServoType kHd1910 = {"HD-1910", {10, 31}, true, 2048, 4095, 4096 / (360 * kDeg),
                               55, 50, 24, false, 48, 400, 0.32f, 9.6f, 0.35f};

// The leg servo is NOT decided for good. Change this one line to go back to kScs0009.
#ifndef PENGUIN_LEG_SERVO  // the tests build the program both ways
#define PENGUIN_LEG_SERVO kHd1910
#endif
inline constexpr const ServoType& kLegServo = PENGUIN_LEG_SERVO;
inline constexpr const ServoType& kSmallServo = kScs0009;

// ---------------------------------------------------------------- joints
// Nine Feetech servos on one wire. x forward, y left, z up. A positive roll
// turns about x, a positive pitch about y, as in training/rl/penguin.toml.
// The legs come first, because the walking policy uses joints 0 to 5.
enum Joint { kLRoll, kLPitch, kLAnkle, kRRoll, kRPitch, kRAnkle,
             kHead, kLFlipper, kRFlipper, kNumServos };
constexpr int kNumLegs = 6;

struct JointServo {
  uint8_t id;      // bus address, set one servo at a time before assembly
  int8_t dir;      // +1 or -1: which way the servo turns compared with the joint
  float trim;      // rad, added so that joint angle 0 really is straight
  float min, max;  // rad, limits for walking, looking and waving
  float reach_min, reach_max;  // rad, limits for getting up and sitting. Never passed by anything
  const ServoType& type;
};
// Limits are what the body has been checked for, see mechanical/cad/README.md.
// The flippers swing 280 of the servo's 300 degrees, so the servo's middle has to be where the
// flipper points this far forward. Mount it that way: README.md, "Fit the flippers".
constexpr float kFlipperMiddle = 40 * kDeg;
// `dir` depends on how the body holds each servo, so it is unknown until then.
inline constexpr JointServo kJoints[kNumServos] = {
    {1, +1, 0.f, -20 * kDeg, 20 * kDeg, -20 * kDeg, 20 * kDeg, kLegServo},  // left hip roll
    {2, +1, 0.f, -30 * kDeg, 30 * kDeg, -75 * kDeg, 30 * kDeg, kLegServo},  // left hip pitch
    {3, +1, 0.f, -30 * kDeg, 30 * kDeg, -45 * kDeg, 45 * kDeg, kLegServo},  // left ankle pitch
    {4, +1, 0.f, -20 * kDeg, 20 * kDeg, -20 * kDeg, 20 * kDeg, kLegServo},  // right hip roll
    {5, +1, 0.f, -30 * kDeg, 30 * kDeg, -75 * kDeg, 30 * kDeg, kLegServo},  // right hip pitch
    {6, +1, 0.f, -30 * kDeg, 30 * kDeg, -45 * kDeg, 45 * kDeg, kLegServo},  // right ankle pitch
    {7, +1, 0.f, -45 * kDeg, 45 * kDeg, -45 * kDeg, 45 * kDeg, kSmallServo},  // head, left positive
    // flippers: 0 hangs down, + lifts forward
    {8, +1, -kFlipperMiddle, 0.f, 60 * kDeg, -100 * kDeg, 180 * kDeg, kSmallServo},  // left
    {9, -1, -kFlipperMiddle, 0.f, 60 * kDeg, -100 * kDeg, 180 * kDeg, kSmallServo},  // right
};
// Two rules for joints together, applied in keep_legs_clear().
constexpr float kMaxPitchPlusAnkle = 30 * kDeg;  // or the foot hits the body
constexpr float kMaxInwardRoll = 1 * kDeg;       // both legs added, or the feet touch
// Kept slow enough that waving doesn't throw the penguin off balance.
constexpr float kHeadSpeed = 1.5f, kFlipperSpeed = 5.0f;  // rad/s

constexpr int kServoBaud = 1000000;
constexpr bool kServoBusEcho = true;  // one-wire bus: the chip hears itself

// ---------------------------------------------------------------- walking
constexpr int kTickMs = 20;  // 50 Hz
constexpr float kTickS = kTickMs / 1000.0f;
constexpr float kMaxStepPerTick = 0.20f;  // rad, about the servo's top speed
constexpr float kWalkSpeed = 0.05f;       // m/s, for a spoken "walk forward" and for following
// walk-hd1910 goes slower than it is told, so it is told more. In simulation 5 cm/s wanted then
// gives about 5 on average, and little more is possible. walk-v3 needs no correction.
// Backward isn't corrected: telling it more made it fall. 5 cm/s gives about 3.
constexpr float kForwardBoost = &kLegServo == &kHd1910 ? 1.6f : 1.0f;
constexpr float kWalkMaxInput = 0.10f;    // m/s, the most a walk was trained for
constexpr float kMaxForward = kWalkMaxInput / kForwardBoost;  // m/s, the most anyone may ask for
constexpr float kMaxBackward = 0.05f;     // m/s
constexpr float kMaxTurn = 0.50f;         // rad/s
// How far a step turns the penguin depends on the floor. So for a trained walk, the gyro adds
// up how far it has turned, and the walk is asked to turn more or less to make up the difference.
constexpr float kCourseGain = 1.5f;       // rad/s of turning for each rad off course
// rad/s, the most each walk was trained for: walk-hd1910 and walk-v3
constexpr float kCourseMaxTurn = &kLegServo == &kHd1910 ? 0.9f : 0.6f;
// No two penguins balance at quite the same point. If the weight sits too far forward, leaning
// the whole body back by a small angle puts it over the feet again. Typed in as millimetres.
constexpr float kBalanceHeight = 85.f;    // mm, from the floor up to the balance point
constexpr float kMaxBalance = 6.f;        // mm
// Pose used by the built-in gait and for standing when there is no policy.
constexpr float kStandPose[kNumLegs] = {0.0584f, -0.1796f, -0.0662f,
                                        -0.0584f, -0.1796f, -0.0662f};
// Without a trained policy, use the simple gait in shared/src/gait.cpp.
constexpr bool kAllowBuiltInGait = true;

// ---------------------------------------------------------------- getting up and sitting
// A second trained network moves the legs and flippers for this, see training/moves. It is
// not finished, so every number here may still change. Nothing here runs without that network.
constexpr bool kGetUpAfterFall = true;       // false: motors off after a fall, and ask for help
// Hip pitch plus ankle. Outside this, the toes hit the belly or the heel hits the back.
constexpr float kMovePitchPlusAnkleMin = -68 * kDeg, kMovePitchPlusAnkleMax = 50 * kDeg;
constexpr float kMoveSmooth = 0.3f;          // share of the way to the new target in each tick
constexpr int kFallenStillMs = 1000;         // lie still this long first. Someone may be carrying it
constexpr int kFallenGiveUpMs = 20000;       // never still for this long: give up
constexpr int kMoveMs = 8000;                // the longest one try may take
constexpr int kMoveTries = 3;                // then motors off, and ask for help
constexpr int kForgetTriesMs = 10000;        // on its feet this long: start counting again
// Up again, so the walk may take over: nearly upright, calm and close to its standing pose.
constexpr float kUpTilt = 15 * kDeg, kUpGyro = 1.0f, kUpPoseError = 0.35f;
constexpr int kUpMs = 500;
// Seated: hips bent at least this far, and not tipped over. Then the motors go limp.
constexpr float kSeatedPitch = -35 * kDeg, kSeatedTilt = 32 * kDeg;
constexpr int kSeatedMs = 2000;
constexpr int kMoveStrainTicks = 50;         // 1 s: a flipper is blocked, let go of it
// The same for any hard push, moving or not. The SCS0009 is thought to cut its own strength
// after about 2 s. PROVISIONAL until measured: nobody has tested when it really does.
constexpr int kMovePushTicks = 75;           // 1.5 s
// The body chip asks the flipper servos for their own limits. It lets go after this share of
// their time, if that is sooner than the line above.
constexpr float kProtectionShare = 0.75f;

// ---------------------------------------------------------------- setting up by hand
constexpr float kMaxFlipperFix = 10 * kDeg;  // largest correction of a flipper's angle
constexpr float kBenchSpeed = 1.0f;          // rad/s, slow enough to watch
constexpr float kBenchError = 15 * kDeg;     // this far behind for half a second: blocked
constexpr int kBenchBlockedTicks = 25;
constexpr int kBenchHoldMs = 180000;         // let go after 3 minutes

// ---------------------------------------------------------------- safety
constexpr float kFallTilt = 50 * kDeg;       // counted as fallen
constexpr int kFallTicks = 5;                // 0.1 s
constexpr float kStandUpTilt = 25 * kDeg;    // must be this upright to stand up
constexpr float kStillGyro = 0.35f;          // rad/s
// Moving fast needs drive too, so a leg strains when the part of its drive that motion
// doesn't explain is above ServoType::strain. A blocked leg isn't moving, so it always counts.
constexpr int kOverloadStopTicks = 25;       // 0.5 s: stop walking
constexpr int kOverloadLimpTicks = 75;       // 1.5 s: motors off (servo cuts at 2 s)
// Heat. In simulation the hips work at 1.1 to 1.4 times what the servo can keep up
// for long, even when standing still, so standing doesn't cool them. Only letting go does.
// The servo switches itself off at 70 deg C, which would drop the penguin without warning.
constexpr float kWarm = 50.f;        // deg C: tell someone
constexpr float kHotStop = 55.f;     // stop walking
constexpr float kHotRest = 60.f;     // ask to be held, then motors off
constexpr float kHotLimp = 68.f;     // motors off at once
constexpr float kCoolEnough = 45.f;  // may stand up or walk again
// Average effort, 1 = ServoType::rated, the most a servo can keep up for long. It notices hard work
// before the temperature does. PROVISIONAL until measured on a real servo.
constexpr float kEffortSeconds = 30.f; // averaged over about this long
constexpr float kEffortWarn = 1.7f, kEffortRest = 2.0f;
constexpr int kStrainHoldTicks = 5;          // 0.1 s: a leg strains, so hold head and flippers still
constexpr int kExtraStrainReads = 8;         // about 0.5 s: head or flipper is blocked, let go of it
constexpr int kExtraOffMs = 10000;           // then leave it limp this long
constexpr int kServoLostTicks = 5;           // 0.1 s without an answer
constexpr int kImuLostTicks = 5;
constexpr int kLateTicks = 3;                // late cycles in a row
constexpr int kLinkTimeoutMs = 500;          // head chip silent
constexpr float kStandUpSeconds = 2.0f;
// With its motors off the penguin tips over, in every pose tried in simulation,
// because its soles are rounded. So it warns with a chirp and keeps standing for
// this long, to give someone time to take hold of it.
constexpr int kRestAskedMs = 5000;    // "sit down", or the balance sensor failed
constexpr int kRestBatteryMs = 20000;
constexpr int kRestHotMs = 15000;
constexpr float kPoseErrorLimit = 0.35f;     // rad, after standing up

// ---------------------------------------------------------------- battery, 2 cells
constexpr float kBattWarn = 7.0f;    // volts: warn, and refuse to stand up
constexpr float kBattRest = 6.6f;    // warn, then switch the motors off
constexpr float kBattLimp = 6.2f;    // motors off at once
constexpr float kBattAbsent = 4.0f;  // below this no battery is connected
constexpr float kBattDivider = 5.016f; // 100k over 24.9k

// ---------------------------------------------------------------- pins, body chip
// XIAO ESP32S3. The comment gives the name printed on the module.
namespace body {
constexpr int kServoPower = 1;    // D0, high = 6 V on. The board pulls it low
constexpr int kBattAdc = 2;       // D1, must be an ADC1 pin (GPIO 1 to 10)
constexpr int kSda = 5, kScl = 6;            // D4, D5
constexpr int kServoTx = 7, kServoRx = 8;    // D8, D9. One wire on the board
constexpr int kLinkTx = 43, kLinkRx = 44;    // D6, D7. Also prints the start-up text
// Free: GPIO 4 and 9. GPIO 3 is wired to the balance sensor's interrupt, not used here.
constexpr int kImuAddr = 0x68;
constexpr int kImuHz = 200;
// Rows give body x, y, z from the sensor's x, y, z. Set from the board's marking.
constexpr float kImuMount[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
}  // namespace body

// ---------------------------------------------------------------- pins, head chip
// XIAO ESP32S3 Sense. Camera and microphone are wired inside the module.
namespace head {
constexpr int kLinkTx = 43, kLinkRx = 44;                     // D6, D7
constexpr int kAmpBclk = 2, kAmpLrc = 4, kAmpDin = 5;         // D1, D3, D4
// The amplifier goes silent by itself when these clocks stop.
constexpr int kMicClk = 42, kMicData = 41;
constexpr int kCamXclk = 10, kCamSda = 40, kCamScl = 39;
constexpr int kCamD[8] = {15, 17, 18, 16, 14, 12, 11, 48};    // D0..D7
constexpr int kCamVsync = 38, kCamHref = 47, kCamPclk = 13;
}  // namespace head

constexpr int kLinkBaud = 115200;

// ---------------------------------------------------------------- behaviour
constexpr int kWalkPhraseMs = 6000;    // one spoken "walk forward"
constexpr int kTurnPhraseMs = 4000;
constexpr int kFollowMs = 30000;       // give up following after this
constexpr int kTargetLostMs = 2000;
constexpr float kSpeakerVolume = 0.25f;  // chirps
constexpr float kVoiceVolume = 0.6f;     // recorded lines
constexpr float kCameraFovX = 60 * kDeg;  // approximate, differs between cameras

}  // namespace cfg
