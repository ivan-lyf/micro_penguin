// SPDX-License-Identifier: MIT
// The head chip's decisions: what a phrase means, what to follow, what to say.
// No hardware code in here.
#pragma once
#include "penguin/link.h"

namespace penguin {

enum class Phrase : uint8_t {
  kNone, kStandUp, kSitDown, kStop, kForward, kBackward, kLeft, kRight, kLookLeft,
  kLookRight, kLookAhead, kFollowMe, kFindBall, kWave, kFlap, kFish, kWhatDoYouSee,
  kHowAreYou, kCount
};
struct PhraseText { Phrase id; const char* text; };
extern const PhraseText kPhrases[];  // several wordings may share one id
extern const int kNumPhrases;

// Chirps, then spoken lines. The numbers are also used in head/voice/lines.txt.
// A line without a recording falls back to a chirp.
enum class Sound : uint8_t {
  kNone, kReady, kListening, kYes, kNo, kHappy, kSad, kAlarm,
  kNotUnderstood = 10, kStandFirst, kNoBackward, kNotFound, kHello, kFish, kFeelGood,
  kFeelBad, kSeeYou, kSeeNobody, kFoundBall, kHoldMe, kHelp, kBatteryLow, kCount
};

// Something the camera found. x is -1 at the left edge and 1 at the right edge.
struct Sighting {
  enum What : uint8_t { kNothing, kPerson, kBall } what = kNothing;
  float x = 0;
  float size = 0;  // share of the picture's height
};

class Brain {
 public:
  void on_wake(uint32_t now);
  void on_phrase(Phrase p, uint32_t now);
  void on_not_understood(uint32_t now);
  void on_sighting(const Sighting& s, uint32_t now);
  void on_status(const Status& s, uint32_t now);
  // From the optional PC. Same limits and time-outs as a phrase.
  void on_remote(float forward, float turn, uint32_t ms, uint32_t now);

  Command tick(uint32_t now);
  Sound next_sound();                  // kNone if there is nothing to say
  bool always_listen() const;          // hear "stop" without the wake word
  Sighting::What looking_for() const { return seek_; }

 private:
  void say(Sound s);
  void halt();
  bool struggling() const;              // fallen, getting up or sitting down
  void move(float forward, float turn, uint32_t ms, uint32_t now);
  void gesture(Gesture g);

  Command cmd_;
  Status status_;
  bool have_status_ = false, was_low_ = false;
  uint32_t status_at_ = 0, move_until_ = 0, seek_until_ = 0, seen_at_ = 0, stand_at_ = 0;
  bool moving_ = false, answer_look_ = false;
  Sighting::What seek_ = Sighting::kNothing;
  Sighting last_;
  Sound queue_[4] = {};
  int queued_ = 0;
};

// Looks for the largest patch of saturated red. Pixels are RGB565, high byte first,
// as the camera sends them.
Sighting find_red_ball(const uint8_t* rgb565, int width, int height);

// Plays recorded lines from one file, made by tools/make_voice.py. Sound is packed
// into 4 bits per sample (IMA ADPCM): 8 kB for each second.
class Voice {
 public:
  bool load(const uint8_t* file, size_t size);  // false if damaged. Keeps the pointer
  bool start(Sound s);                          // false if there is no such recording
  bool playing() const { return left_ > 0; }
  void fill(int16_t* out, int n, float volume);
 private:
  const uint8_t* file_ = nullptr;
  const uint8_t* data_ = nullptr;
  int count_ = 0, sample_ = 0, step_ = 0;
  bool high_ = false;
  uint32_t left_ = 0;
};

// Chirps made from pitch sweeps, so no sound files are needed.
class Chirper {
 public:
  void start(Sound s);
  bool playing() const { return note_ < count_; }
  // Fills 16 kHz samples. Silence once the sound is over.
  void fill(int16_t* out, int n, float volume);
 private:
  struct Note { short from, to, ms; };
  static const Note* table(Sound s, int* count);
  const Note* notes_ = nullptr;
  int note_ = 0, count_ = 0, at_ = 0;
  float phase_ = 0;
};

}  // namespace penguin
