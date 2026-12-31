// SPDX-License-Identifier: MIT
#include "penguin/brain.h"

#include <cmath>

#include "penguin_config.h"

namespace penguin {
using namespace cfg;

// Phrases should sound different from each other. Only letters and spaces.
const PhraseText kPhrases[] = {
    {Phrase::kStandUp, "stand up"},        {Phrase::kStandUp, "wake up"},
    {Phrase::kSitDown, "sit down"},        {Phrase::kSitDown, "go to sleep"},
    {Phrase::kStop, "stop"},               {Phrase::kStop, "stop moving"},
    {Phrase::kForward, "walk forward"},    {Phrase::kForward, "go forward"},
    {Phrase::kBackward, "walk backward"},  {Phrase::kLeft, "turn left"},
    {Phrase::kRight, "turn right"},        {Phrase::kLookLeft, "look left"},
    {Phrase::kLookRight, "look right"},    {Phrase::kLookAhead, "look ahead"},
    {Phrase::kFollowMe, "follow me"},      {Phrase::kFindBall, "find the ball"},
    {Phrase::kWave, "say hello"},          {Phrase::kFlap, "flap your wings"},
    {Phrase::kFish, "do you like fish"},    {Phrase::kWhatDoYouSee, "can you see me"},
    {Phrase::kHowAreYou, "how are you"},
};
const int kNumPhrases = sizeof kPhrases / sizeof kPhrases[0];

namespace {
float clamp(float v, float lo, float hi) { return !(v > lo) ? lo : v > hi ? hi : v; }
bool before(uint32_t a, uint32_t b) { return int32_t(a - b) < 0; }  // safe on wrap
}  // namespace

void Brain::say(Sound s) {
  if (s == Sound::kAlarm) queued_ = 0;  // a warning goes first
  if (queued_ < 4) queue_[queued_++] = s;
}
Sound Brain::next_sound() {
  if (!queued_) return Sound::kNone;
  const Sound s = queue_[0];
  for (int i = 1; i < queued_; ++i) queue_[i - 1] = queue_[i];
  --queued_;
  return s;
}

void Brain::halt() {
  moving_ = false;
  seek_ = Sighting::kNothing;
  answer_look_ = false;
  cmd_.forward = cmd_.turn = 0;
  if (cmd_.mode == Mode::kWalk) cmd_.mode = Mode::kStand;
}

void Brain::gesture(Gesture g) {
  cmd_.gesture = g;
  ++cmd_.gesture_seq;
}

void Brain::move(float forward, float turn, uint32_t ms, uint32_t now) {
  const bool up = have_status_ && (status_.state == State::kStanding ||
                                   status_.state == State::kWalking);
  if (!up) { say(Sound::kStandFirst); return; }  // ask it to stand up first
  cmd_.mode = Mode::kWalk;
  cmd_.forward = clamp(forward, -kMaxBackward, kMaxForward);
  cmd_.turn = clamp(turn, -kMaxTurn, kMaxTurn);
  move_until_ = now + ms;
  moving_ = true;
}

void Brain::on_wake(uint32_t) {
  // Stand still to listen: the motors are loud and right next to the microphone.
  if (moving_ || seek_ != Sighting::kNothing) halt();
  say(Sound::kListening);
}

void Brain::on_not_understood(uint32_t) { say(Sound::kNotUnderstood); }

void Brain::on_phrase(Phrase p, uint32_t now) {
  halt();
  const int before_reply = queued_;
  switch (p) {
    case Phrase::kStandUp:
      cmd_.mode = Mode::kStand;
      stand_at_ = now;
      break;
    case Phrase::kSitDown: cmd_.mode = Mode::kSit; cmd_.head = 0; break;
    case Phrase::kStop:
      if (struggling()) cmd_.mode = Mode::kRelax;  // it lies or sits on the floor: let go at once
      break;
    case Phrase::kForward: move(kMaxForward / 2, 0, kWalkPhraseMs, now); break;
    case Phrase::kBackward:
      if (status_.has_policy) move(-kMaxBackward, 0, kWalkPhraseMs, now);
      else say(Sound::kNoBackward);  // the built-in gait only goes forwards
      break;
    case Phrase::kLeft: move(0, kMaxTurn, kTurnPhraseMs, now); break;
    case Phrase::kRight: move(0, -kMaxTurn, kTurnPhraseMs, now); break;
    case Phrase::kLookLeft: cmd_.head = 0.5f; break;
    case Phrase::kLookRight: cmd_.head = -0.5f; break;
    case Phrase::kLookAhead: cmd_.head = 0; break;
    case Phrase::kFollowMe:
    case Phrase::kFindBall:
      move(0, 0, kFollowMs, now);
      if (moving_) {
        seek_ = p == Phrase::kFollowMe ? Sighting::kPerson : Sighting::kBall;
        seek_until_ = now + kFollowMs;
        seen_at_ = now;
        last_ = Sighting();
        cmd_.head = 0;  // the head must point ahead for steering to make sense
        cmd_.mode = Mode::kStand;
      }
      break;
    case Phrase::kWave: gesture(Gesture::kWave); say(Sound::kHello); break;
    case Phrase::kFlap: gesture(Gesture::kFlap); say(Sound::kHappy); break;
    case Phrase::kFish: gesture(Gesture::kWiggle); say(Sound::kFish); break;
    case Phrase::kWhatDoYouSee:
      seek_ = Sighting::kPerson;
      answer_look_ = true;
      seek_until_ = now + 3000;
      return;  // answered by the camera
    case Phrase::kHowAreYou:
      say(!have_status_ || status_.faults || status_.battery_low ? Sound::kFeelBad : Sound::kFeelGood);
      break;
    default: say(Sound::kNo); break;
  }
  if (queued_ == before_reply) say(Sound::kYes);
}

void Brain::on_remote(float forward, float turn, uint32_t ms, uint32_t now) {
  halt();
  if (std::isfinite(forward) && std::isfinite(turn) && (forward != 0 || turn != 0))
    move(forward, turn, ms > 5000 ? 5000 : ms, now);
}

void Brain::on_sighting(const Sighting& s, uint32_t now) {
  if (seek_ == Sighting::kNothing || s.what != seek_) return;
  if (answer_look_) {
    halt();
    say(Sound::kSeeYou);
    return;
  }
  seen_at_ = now;
  last_ = s;
}

void Brain::on_status(const Status& s, uint32_t now) {
  if (s.state == State::kStopped && (!have_status_ || status_.state != State::kStopped)) {
    halt();
    cmd_.mode = Mode::kRelax;  // so that the next "stand up" is a new request
    say(Sound::kAlarm);
    say(Sound::kHelp);
  } else if (s.state == State::kRelaxed && now - stand_at_ > 1500 &&
             (cmd_.mode == Mode::kStand || cmd_.mode == Mode::kWalk)) {
    // It sat down by itself (heat, battery), or refused to stand up.
    say(Sound::kSad);
    halt();
    cmd_.mode = Mode::kRelax;
  }
  if (s.state == State::kSeated && now - stand_at_ > 4000 && cmd_.mode == Mode::kStand) {
    say(Sound::kSad);  // it couldn't get up
    cmd_.mode = Mode::kSit;
  }
  if (have_status_ && s.state != status_.state) {
    if (s.state == State::kFallen) { halt(); say(Sound::kSad); }
    if (s.state == State::kStanding && status_.state == State::kGettingUp) say(Sound::kHappy);
    if (s.state == State::kResting) { halt(); say(Sound::kAlarm); say(Sound::kHoldMe); }  // "hold me!"
    if (s.state == State::kStanding && status_.state == State::kStandingUp)
      say(Sound::kReady);  // safe to let go
  }
  if (s.faults & ~status_.faults & kFaultWarm) say(Sound::kFeelBad);
  if (s.battery_low && !was_low_) say(Sound::kBatteryLow);
  was_low_ = s.battery_low;
  status_ = s;
  have_status_ = true;
  status_at_ = now;
}

Command Brain::tick(uint32_t now) {
  if (have_status_ && now - status_at_ > 1000) {  // body chip is silent
    have_status_ = false;
    halt();
  }
  if (moving_ && !before(now, move_until_)) halt();
  if (seek_ != Sighting::kNothing && !before(now, seek_until_)) {
    const bool looking = answer_look_;
    halt();
    say(looking ? Sound::kSeeNobody : Sound::kNotFound);
  }
  if (seek_ != Sighting::kNothing && !answer_look_) {
    const float close = seek_ == Sighting::kPerson ? 0.8f : 0.35f;
    if (last_.what == Sighting::kNothing || now - seen_at_ > uint32_t(kTargetLostMs)) {
      // Not in view. Stop and wait for it, rather than walking blind.
      cmd_.mode = Mode::kStand;
      cmd_.forward = cmd_.turn = 0;
    } else if (last_.size >= close) {
      if (seek_ == Sighting::kBall) { halt(); say(Sound::kFoundBall); }
      else { cmd_.mode = Mode::kStand; cmd_.forward = cmd_.turn = 0; }
    } else {
      cmd_.mode = Mode::kWalk;
      cmd_.turn = clamp(-last_.x * kCameraFovX / 2 * 1.5f, -kMaxTurn, kMaxTurn);
      // Turn towards it first, then walk.
      cmd_.forward = std::fabs(last_.x) < 0.5f ? kMaxForward / 2 : 0;
    }
  }
  return cmd_;
}

bool Brain::struggling() const {
  return have_status_ && (status_.state == State::kFallen || status_.state == State::kGettingUp ||
                          status_.state == State::kSittingDown);
}
bool Brain::always_listen() const { return moving_ || struggling(); }

Sighting find_red_ball(const uint8_t* px, int w, int h) {
  // Count red pixels per column and row, then take the band around the busiest
  // column. Good enough for one bright ball, and needs no extra memory.
  constexpr int kMax = 640;
  static uint16_t col[kMax];
  Sighting s;
  if (w > kMax || w < 8 || h < 8) return s;
  for (int x = 0; x < w; ++x) col[x] = 0;
  auto red = [&](int x, int y) {
    const uint8_t* p = px + 2 * (y * w + x);
    const int v = p[0] << 8 | p[1];
    const int r = (v >> 11) << 3, g = (v >> 5 & 63) << 2, b = (v & 31) << 3;
    return r > 90 && r > 2 * g && r > 2 * b;
  };
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) col[x] = uint16_t(col[x] + red(x, y));
  int peak = 0;
  for (int x = 1; x < w; ++x)
    if (col[x] > col[peak]) peak = x;
  const int floor = col[peak] / 5 + 1;
  int l = peak, r = peak, area = 0;
  while (l > 0 && col[l - 1] >= floor) --l;
  while (r < w - 1 && col[r + 1] >= floor) ++r;
  for (int x = l; x <= r; ++x) area += col[x];
  const int across = r - l + 1, tall = col[peak];
  // A ball is about as wide as it is tall, and fills most of its box.
  if (tall < h / 30 + 2 || across > 2 * tall || tall > 2 * across ||
      area < across * tall / 2)
    return s;
  s.what = Sighting::kBall;
  s.x = float(l + r + 1) / float(w) - 1.f;
  s.size = float(tall) / float(h);
  return s;
}

const Chirper::Note* Chirper::table(Sound s, int* n) {
  // from Hz, to Hz, milliseconds. 0 Hz is a pause.
  static const Note ready[] = {{900, 1500, 90}, {0, 0, 40}, {1200, 2100, 140}};
  static const Note listening[] = {{1400, 1900, 90}};
  static const Note yes[] = {{1300, 1800, 70}, {0, 0, 30}, {1700, 2300, 90}};
  static const Note no[] = {{1100, 700, 160}, {0, 0, 40}, {800, 500, 200}};
  static const Note happy[] = {{1500, 2400, 70}, {0, 0, 25}, {1500, 2400, 70},
                               {0, 0, 25}, {1800, 2800, 160}};
  static const Note sad[] = {{1200, 600, 420}};
  static const Note alarm[] = {{2200, 1200, 120}, {2200, 1200, 120}, {2200, 1200, 120}};
#define P(a) *n = sizeof a / sizeof a[0]; return a
  switch (s) {
    case Sound::kReady: P(ready);
    case Sound::kListening: P(listening);
    case Sound::kYes: P(yes);
    case Sound::kNotUnderstood: case Sound::kStandFirst: case Sound::kNoBackward:
    case Sound::kNotFound: case Sound::kSeeNobody:
    case Sound::kNo: P(no);
    case Sound::kHello: case Sound::kFish: case Sound::kFeelGood: case Sound::kFoundBall:
    case Sound::kSeeYou:
    case Sound::kHappy: P(happy);
    case Sound::kFeelBad: case Sound::kBatteryLow:
    case Sound::kSad: P(sad);
    case Sound::kAlarm: P(alarm);
    default: *n = 0; return nullptr;  // kHoldMe and kHelp follow an alarm anyway
  }
#undef P
}

void Chirper::start(Sound s) {
  notes_ = table(s, &count_);
  note_ = at_ = 0;
  phase_ = 0;
}

void Chirper::fill(int16_t* out, int n, float volume) {
  constexpr int kRate = 16000;
  for (int i = 0; i < n; ++i) {
    if (!playing()) { out[i] = 0; continue; }
    const Note& k = notes_[note_];
    const int len = k.ms * kRate / 1000;
    const float t = float(at_) / float(len);
    phase_ += (k.from + (k.to - k.from) * t) / kRate;
    if (phase_ >= 1) phase_ -= 1;
    const float edge = fminf(1.f, fminf(float(at_), float(len - at_)) / 80.f);  // no clicks
    out[i] = k.from ? int16_t(32000.f * clamp(volume, 0, 1) * edge * sinf(6.2831853f * phase_)) : 0;
    if (++at_ >= len) { at_ = 0; ++note_; }
  }
}

}  // namespace penguin
