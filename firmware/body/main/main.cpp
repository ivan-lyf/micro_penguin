// SPDX-License-Identifier: MIT
// Body chip: balance, walk, stay safe.
//
//   core 1  imu_task      200 times a second   where is up?
//           control_task   50 times a second   read legs, decide, move legs
//   core 0  link_task                          talk to the head chip
//           console                            typed commands over USB
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_console.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hardware.h"
#include "penguin/bench.h"
#include "penguin/tilt_check.h"

using namespace penguin;

namespace {
const char* TAG = "body";
Policy policy, moves(kMoveObs, kMoveAct);
Body body;

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;  // guards the shared values below
struct { bool ready = false; Vec3 up{0, 0, 1}, gyro{0, 0, 0}; int64_t at = 0; } imu_now;
Command order;          // the newest order
bool order_new = false;
int64_t console_until = 0;  // orders typed over USB win until this time
Status status_now;
std::atomic<bool> tilt_checked{false}, flippers_checked{false};
std::atomic<int> bench_ask{-1};  // Bench::Kind plus 16 times the joint. Console to control task
struct Reading { ServoReading servo; float volts; uint32_t ms; float effort; uint32_t overload_ms; };  // when it last reported one, 0 is never
struct { Reading joint[cfg::kNumServos]; Vec3 up; bool imu_ok; int worst_us; int react_us; int late; } report;
const char* const kNames[cfg::kNumServos] = {
    "left hip roll", "left hip pitch", "left ankle", "right hip roll", "right hip pitch",
    "right ankle", "head", "left flipper", "right flipper"};

// Bench jobs run inside the control task, because it owns the servo bus.
struct Job { enum Kind { kScan, kSetId, kZero, kGain, kBalance, kFix } kind; int a, b; };
QueueHandle_t jobs;

int64_t us() { return esp_timer_get_time(); }

void imu_task(void*) {
  Attitude attitude;
  int bad = 0;
  bool started = hw::imu_start();
  TickType_t wake = xTaskGetTickCount();
  int64_t last = us();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / cfg::body::kImuHz));
    Vec3 g, a;
    if (started && hw::imu_read(&g, &a)) {
      bad = 0;
      const int64_t t = us();
      attitude.update(g, a, fminf(float(t - last) * 1e-6f, 0.05f));
      last = t;
      taskENTER_CRITICAL(&lock);
      imu_now.ready = attitude.ready();
      imu_now.up = attitude.up();
      imu_now.gyro = attitude.gyro();
      imu_now.at = t;
      taskEXIT_CRITICAL(&lock);
    } else if (++bad > 100) {  // half a second of silence: start the sensor again
      bad = 0;
      started = hw::imu_start();
      wake = xTaskGetTickCount();
    }
  }
}

void bench_over(const Bench& bench, Bench::Result r) {
  const char* name = kNames[bench.joint()];
  if (r == Bench::kPassed) {
    hw::save("flip_ok", 1);
    flippers_checked = true;
    printf("Passed and saved. Both flippers reached both ends.\n");
  } else if (r == Bench::kBlocked) {
    printf("STOPPED. The %s is blocked or strains at %.0f degrees. Everything is limp.\n", name, double(bench.angle() / cfg::kDeg));
  } else if (r == Bench::kNoAnswer) {
    printf("STOPPED. The %s doesn't answer.\n", name);
  } else if (r == Bench::kTooHot) {
    printf("STOPPED. The %s is too hot.\n", name);
  } else if (r == Bench::kNotReady) {
    printf("Not started, or stopped. The legs haven't confirmed their settings, or the battery is empty. Type: status\n");
  } else {
    printf("Time is up. Everything is limp.\n");
  }
}

void do_job(const Job& j) {
  if (j.kind == Job::kScan) {
    printf("Looking for servos...\n");
    for (int id = 1; id <= 20; ++id) {
      esp_task_wdt_reset();
      scs::Feedback f;
      const cfg::ServoType* kind = hw::servo_ping(uint8_t(id)) ? hw::servo_kind(uint8_t(id)) : nullptr;
      if (kind && kind != &scs::type_of(uint8_t(id))) {
        printf("  servo %d is the %s, but the config file expects the %s there\n", id, kind->name,
               scs::type_of(uint8_t(id)).name);
        continue;
      }
      if (hw::servo_read(uint8_t(id), &f))
        printf("  servo %d, %s: step %d, %.1f V, %.0f C", id, kind ? kind->name : "unknown kind", f.position, double(f.volts), double(f.celsius));
      else continue;
      uint8_t gain, damping;
      if (hw::servo_gains(uint8_t(id), &gain, &damping)) printf(", gain %d, damping %d", gain, damping);
      printf("\n");
    }
    printf("Done.\n");
  } else if (j.kind == Job::kBalance) {
    const float mm = float(j.a) / 100;
    body.set_balance(mm);
    hw::save("balance", mm);
    printf("Saved. The body will lean to correct %.1f mm. Only the trained walk uses this.\n", double(mm));
  } else if (j.kind == Job::kFix) {
    const float degrees = float(j.b) / 100;
    scs::set_fix(j.a, degrees * cfg::kDeg);
    hw::save(j.a == cfg::kLFlipper ? "fix7" : "fix8", degrees);
    hw::save("flip_ok", 0);  // its ends have moved
    flippers_checked = false;
    printf("Saved. The %s sits %.1f degrees too far forward. Now type: flippercheck\n", kNames[j.a], double(degrees));
  } else if (j.kind == Job::kGain) {
    printf(hw::servo_set_gain(uint8_t(j.a), uint8_t(j.b)) ? "Servo %d has gain %d until its power goes off.\n"
                                                          : "Servo %d did not accept gain %d.\n", j.a, j.b);
  } else if (j.kind == Job::kSetId) {
    printf(hw::servo_set_id(uint8_t(j.a), uint8_t(j.b)) ? "Servo %d is now servo %d.\n"
                                                        : "Could not change servo %d to %d.\n", j.a, j.b);
  } else {
    // Which trim makes the present position count as angle 0?
    for (int i = 0; i < cfg::kNumServos; ++i) {
      scs::Feedback f;
      if (hw::servo_read(cfg::kJoints[i].id, &f))
        printf("  %-15s trim %.4f\n", kNames[i], double(scs::to_rad(i, f.position) + cfg::kJoints[i].trim));
      else
        printf("  %-15s no answer\n", kNames[i]);
    }
  }
}

void control_task(void*) {
  ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
  TickType_t wake = xTaskGetTickCount();
  bool held[cfg::kNumServos] = {}, late = false;
  Reading joint[cfg::kNumServos] = {};
  int turn = 0, next_set = 0, protection_tries[2] = {5, 5};
  bool servo_set[cfg::kNumLegs] = {}, held_any = false;
  Bench bench;
  BodyOutput out;
  int64_t began = us();
  for (;;) {
    if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(cfg::kTickMs)) == pdFALSE) {
      late = true;                  // already past the next start time
      wake = xTaskGetTickCount();   // don't rush to catch up
    }
    esp_task_wdt_reset();
    const int64_t now = us();
    if (now - began > cfg::kTickMs * 1000 + 3000) late = true;
    began = now;

    BodyInput in;
    in.now_ms = uint32_t(now / 1000);
    in.late = late;
    late = false;
    // Each answer takes time, so read all the legs but only one of the other three. Getting up
    // needs both flippers each time.
    turn = (turn + 1) % (cfg::kNumServos - cfg::kNumLegs);
    for (int i = 0; i < cfg::kNumServos; ++i) {
      if (i >= cfg::kNumLegs && (out.read_flippers ? i == cfg::kHead : i != cfg::kNumLegs + turn)) continue;
      scs::Feedback f;
      if (hw::servo_read(cfg::kJoints[i].id, &f)) {
        in.servo[i] = {true, scs::to_rad(i, f.position), f.load, f.celsius};
        joint[i] = {in.servo[i], f.volts, in.now_ms, 0, f.overload() ? in.now_ms | 1 : joint[i].overload_ms};
      }
    }
    // While the motors are off, give the leg servos their settings, one each cycle.
    if (!held_any) {
      bool legs_set = true;  // a job for one cycle at a time, so that none runs late
      for (bool set : servo_set) legs_set &= set;
      next_set = (next_set + 1) % cfg::kNumLegs;
      if (!servo_set[next_set] && in.servo[next_set].ok)
        servo_set[next_set] = hw::servo_prepare(cfg::kJoints[next_set].id);
      // Then ask each flipper how it protects itself. If it never says, the config file's limit stays.
      const int k = turn - 1, flipper = cfg::kLFlipper + k;
      if (legs_set && k >= 0 && protection_tries[k] > 0 && in.servo[flipper].ok) {
        --protection_tries[k];
        uint8_t d[3], on;
        scs::Protection p;
        if (hw::servo_protection(cfg::kJoints[flipper].id, d, &on)) {
          protection_tries[k] = 0;
          const char* why = scs::parse_protection(d, on, &p);
          if (!why) body.set_protection(flipper, p.level, p.ms);
          ESP_LOGI(TAG, "%s: cuts its strength to %d%% above %d%% drive for %d ms%s%s. It is let go after %d ms",
                   kNames[flipper], d[0], d[2], d[1] * 10, why ? ", which " : "", why ? why : "", body.push_limit_ms(flipper));
        } else if (!protection_tries[k]) {
          ESP_LOGW(TAG, "%s: doesn't say how it protects itself. It is let go after %d ms", kNames[flipper], body.push_limit_ms(flipper));
        }
      }
    }
    for (bool set : servo_set) in.servos_set &= set;
    in.volts = hw::battery_volts();
    taskENTER_CRITICAL(&lock);
    in.imu_ok = imu_now.ready && now - imu_now.at < 15000;
    in.tilt_checked = tilt_checked;
    in.flippers_checked = flippers_checked;
    in.up = imu_now.up;
    in.gyro = imu_now.gyro;
    in.has_command = order_new;
    in.command = order;
    order_new = false;
    taskEXIT_CRITICAL(&lock);

    out = body.tick(in);
    const bool body_limp = !out.torque;
    const int ask = bench_ask.exchange(-1);
    if (ask == Bench::kNone) bench.stop();
    if (ask > 0 && body_limp && out.power) bench.start(Bench::Kind(ask % 16), ask / 16);
    if (!body_limp || !out.power) bench.stop();
    Bench::Result bench_result = Bench::kBusy;
    if (bench.busy()) bench_result = bench.step(in, &out);

    hw::servo_power(out.power);
    if (!out.power) memset(servo_set, 0, sizeof servo_set);  // servos forget it
    held_any = out.torque;
    if (out.torque) {
      int steps[cfg::kNumServos];
      bool repeat = false;
      for (int i = 0; i < cfg::kNumServos; ++i) {
        steps[i] = scs::to_steps(i, out.target[i]);
        repeat |= !out.hold[i];
      }
      hw::servo_goals(steps, out.hold);  // the goal goes first, so switching on doesn't jump
      if (repeat || memcmp(held, out.hold, sizeof held)) hw::servo_torque(out.hold);
    } else {
      hw::servo_all_limp();  // every time, in case one message is lost
    }
    const int react = int(us() - began);
    memcpy(held, out.hold, sizeof held);

    const int took = int(us() - began);
    taskENTER_CRITICAL(&lock);
    status_now = body.status();
    for (int i = 0; i < cfg::kNumLegs; ++i) joint[i].effort = body.effort(i);
    memcpy(report.joint, joint, sizeof joint);
    report.imu_ok = in.imu_ok;
    report.up = in.up;
    if (react > report.react_us) report.react_us = react;
    if (took > report.worst_us) report.worst_us = took;
    report.late += in.late;
    taskEXIT_CRITICAL(&lock);

    if (bench_result != Bench::kBusy) {
      bench_over(bench, bench_result);
      wake = xTaskGetTickCount();
      began = us();
    }
    Job j;
    if (!out.torque && xQueueReceive(jobs, &j, 0) == pdTRUE) {
      do_job(j);
      wake = xTaskGetTickCount();
      began = us();
    }
  }
}

void link_task(void*) {
  LinkParser parser;
  int64_t sent = 0;
  for (;;) {
    uint8_t b[64];
    const int n = hw::link_read(b, sizeof b);
    for (int i = 0; i < n; ++i)
      if (parser.feed(b[i]) == LinkParser::kCommand) {
        taskENTER_CRITICAL(&lock);
        if (us() > console_until) { order = parser.command(); order_new = true; }
        taskEXIT_CRITICAL(&lock);
      }
    if (us() - sent > 200000) {
      sent = us();
      taskENTER_CRITICAL(&lock);
      const Status s = status_now;
      taskEXIT_CRITICAL(&lock);
      uint8_t m[kLinkMax];
      hw::link_write(m, int(encode(s, m)));
    }
    // Repeat a typed order, just as the head chip repeats its orders.
    taskENTER_CRITICAL(&lock);
    if (console_until) {
      if (us() < console_until) order_new = true;
      else console_until = 0;
    }
    taskEXIT_CRITICAL(&lock);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------------------------------------------------------- typed commands
void type_order(Mode m, float forward, float turn, int seconds) {
  taskENTER_CRITICAL(&lock);
  order = Command();
  order.mode = m;
  order.forward = forward;
  order.turn = turn;
  order_new = true;
  console_until = us() + seconds * 1000000LL;
  taskEXIT_CRITICAL(&lock);
}

int cmd_status(int, char**) {
  taskENTER_CRITICAL(&lock);
  const Status s = status_now;
  const auto r = report;
  report.worst_us = report.react_us = 0;
  taskEXIT_CRITICAL(&lock);
  static const char* const names[] = {"starting (keep it still)", "relaxed", "standing up", "standing",
                                      "walking", "about to let go: hold it", "stopped",
                                      "fallen: waiting until it lies still", "getting up", "sitting down", "sitting"};
  static const char* const why[] = {"fell", "overload", "servo lost", "balance sensor", "hot",
                                    "battery", "too slow", "joint not in place", "head chip silent",
                                    "bad policy output",
                                    "type tiltcheck first, it has not been done yet",
                                    "legs getting warm or working hard"};
  printf("%s, using %s\n", names[int(s.state)], s.has_policy ? "the trained policy" : "the built-in gait");
  for (int i = 0; i < 12; ++i)
    if (s.faults >> i & 1) printf("  problem: %s\n", why[i]);
  printf("battery %.2f V, tilt %.1f deg, balance sensor %s\n", double(s.volts),
         double(s.tilt / cfg::kDeg), r.imu_ok ? "ok" : "not ready");
  printf("it leans %.1f deg forward and %.1f deg to its left\n", double(atan2f(-r.up.x, r.up.z) / cfg::kDeg),
         double(atan2f(-r.up.y, r.up.z) / cfg::kDeg));
  if (!moves.cleared()) printf("it can't get up or sit by itself: no cleared network for that is loaded\n");
  else if (!flippers_checked) printf("it won't get up or sit by itself until you type: flippercheck\n");
  for (int i = 0; i < cfg::kNumServos; ++i) {
    const auto& j = r.joint[i].servo;
    if (j.ok && uint32_t(us() / 1000) - r.joint[i].ms < 500)
      printf("  %-15s %6.1f deg, drive %4.0f %%, effort %.1f, %.0f C, %.1f V\n", kNames[i], double(j.angle / cfg::kDeg),
             double(j.load * 100), double(r.joint[i].effort), double(j.celsius), double(r.joint[i].volts));
    else printf("  %-15s no answer\n", kNames[i]);
    if (r.joint[i].overload_ms)
      printf("  %-15s reported an overload %u s ago\n", "", unsigned((uint32_t(us() / 1000) - r.joint[i].overload_ms) / 1000));
  }
  printf("slowest from first motor reading to new targets %d us\n", r.react_us);
  printf("slowest cycle since last time %d us of %d, %d late in total\n", r.worst_us, cfg::kTickMs * 1000, r.late);
  return 0;
}
int cmd_stand(int, char**) { type_order(Mode::kRelax, 0, 0, 1); vTaskDelay(60); type_order(Mode::kStand, 0, 0, 60); return 0; }
int cmd_rest(int, char**) { bench_ask = Bench::kNone; type_order(Mode::kRest, 0, 0, 10); return 0; }
int cmd_stop(int, char**) {
  bench_ask = Bench::kNone;
  taskENTER_CRITICAL(&lock);
  const State s = status_now.state;
  taskEXIT_CRITICAL(&lock);
  // On the floor, stopping means letting go. Relaxed must not become a request to stand.
  const bool on_feet = s == State::kStanding || s == State::kWalking || s == State::kStandingUp || s == State::kResting;
  type_order(on_feet ? Mode::kStand : Mode::kRelax, 0, 0, on_feet ? 60 : 1);
  return 0;
}
int cmd_sit(int, char**) { type_order(Mode::kSit, 0, 0, 60); return 0; }
int cmd_walk(int n, char** a) {
  if (n != 4) { printf("walk <m/s> <turn rad/s> <seconds, up to 30>\n"); return 1; }
  const int sec = atoi(a[3]);
  type_order(Mode::kWalk, strtof(a[1], nullptr), strtof(a[2], nullptr), sec < 1 ? 1 : sec > 30 ? 30 : sec);
  return 0;
}
bool motors_off() {
  taskENTER_CRITICAL(&lock);
  const State s = status_now.state;
  taskEXIT_CRITICAL(&lock);
  if (s != State::kRelaxed && s != State::kStopped && s != State::kStarting && s != State::kSeated) {
    printf("Only while the motors are off. Type: rest\n");
    return false;
  }
  return true;
}
int add_job(Job j) {
  if (!motors_off()) return 1;
  bench_ask = Bench::kNone;
  xQueueSend(jobs, &j, 0);
  return 0;
}
int cmd_scan(int, char**) { return add_job({Job::kScan, 0, 0}); }
int cmd_zero(int, char**) { return add_job({Job::kZero, 0, 0}); }
// Proves that the balance sensor's arrows point the way the code expects. If not,
// the penguin would throw itself over, so it won't stand until this has passed.
int cmd_tiltcheck(int, char**) {
  if (!motors_off()) return 1;
  tilt_checked = false;
  hw::tilt_check_save(false);
  static const char* const ask[] = {
      "Put the penguin flat, facing away from you, and let go.",
      "Good. Now lift its FRONT (the beak side) by a hand's width and hold it.",
      "Good. Put it flat again, then lift its own LEFT side and hold it."};
  TiltCheck check;
  int said = -1;
  Vec3 up;
  for (int i = 0; i < 90 * 50 && check.stage() < TiltCheck::kPassed; ++i) {
    if (check.stage() != said) printf("%s\n", ask[said = check.stage()]);
    vTaskDelay(pdMS_TO_TICKS(20));
    taskENTER_CRITICAL(&lock);
    const bool fresh = imu_now.ready && us() - imu_now.at < 15000;
    up = imu_now.up;
    taskEXIT_CRITICAL(&lock);
    if (fresh) check.step(up);
  }
  if (check.stage() == TiltCheck::kPassed) {
    hw::tilt_check_save(true);
    tilt_checked = true;
    printf("Passed and saved. The penguin may stand up now.\n");
    return 0;
  }
  if (check.stage() == TiltCheck::kWrong)
    printf("WRONG direction. The sensor says up is x %.2f, y %.2f, z %.2f.\n"
           "Compare its arrows with kImuMount in penguin_config.h, then try again.\n",
           double(up.x), double(up.y), double(up.z));
  else printf("Gave up waiting. Is the balance sensor ready? Type: status\n");
  return 1;
}
int cmd_gain(int n, char** a) {
  const int id = n == 3 ? atoi(a[1]) : 0, gain = n == 3 ? atoi(a[2]) : 0;
  if (id < 1 || id > 250 || gain < 1 || gain > 254) { printf("gain <servo> <1 to 254>. Lower is softer\n"); return 1; }
  return add_job({Job::kGain, id, gain});
}
int which_flipper(int n, char** a) {
  if (n > 1 && !strcmp(a[1], "left")) return cfg::kLFlipper;
  if (n > 1 && !strcmp(a[1], "right")) return cfg::kRFlipper;
  return -1;
}
int cmd_middle(int n, char** a) {
  const int j = which_flipper(n, a);
  if (j < 0) { printf("middle <left or right>\n"); return 1; }
  if (!motors_off()) return 1;
  bench_ask = Bench::kMiddle + 16 * j;
  printf("The %s servo goes to its middle and holds for up to 3 minutes. The flipper belongs %.0f degrees\n"
         "forward from hanging down. To let go, type: rest\n", kNames[j], double(cfg::kFlipperMiddle / cfg::kDeg));
  return 0;
}
int cmd_straight(int, char**) {
  if (!motors_off()) return 1;
  bench_ask = Bench::kStraight;
  printf("The legs go straight and hold for up to 3 minutes. It does NOT balance, so hold it. To let go, type: rest\n");
  return 0;
}
int cmd_flippercheck(int, char**) {
  if (!motors_off()) return 1;
  flippers_checked = false;
  hw::save("flip_ok", 0);
  bench_ask = Bench::kFlippers;
  printf("Hold the penguin in the air by its body, fingers clear of the flippers. First the left one, then the\n"
         "right one goes slowly 100 degrees back and 180 forward and up. To stop, type: rest\n");
  return 0;
}
int cmd_flipperfix(int n, char** a) {
  const int j = which_flipper(n, a);
  if (j < 0) { printf("flipperfix <left or right> <degrees it sits too far forward>. Now left %.1f, right %.1f\n",
                      double(hw::saved("fix7")), double(hw::saved("fix8"))); return 1; }
  const float degrees = n == 3 ? strtof(a[2], nullptr) : NAN, most = cfg::kMaxFlipperFix / cfg::kDeg;
  if (!(fabsf(degrees) <= most)) { printf("From -%.0f to %.0f degrees\n", double(most), double(most)); return 1; }
  return add_job({Job::kFix, j, int(lroundf(degrees * 100))});
}
int cmd_balance(int n, char** a) {
  if (n != 2) { printf("Now %.1f mm. To change it: balance <mm the weight sits too far forward>\n", double(hw::saved("balance"))); return 0; }
  const float mm = strtof(a[1], nullptr);
  if (!(fabsf(mm) <= cfg::kMaxBalance)) { printf("From -%.0f to %.0f mm\n", double(cfg::kMaxBalance), double(cfg::kMaxBalance)); return 1; }
  return add_job({Job::kBalance, int(lroundf(mm * 100)), 0});
}
int cmd_setid(int n, char** a) {
  if (n != 3) { printf("setid <old> <new>, with only ONE servo plugged in\n"); return 1; }
  return add_job({Job::kSetId, atoi(a[1]), atoi(a[2])});
}

void start_console() {
  esp_console_repl_t* repl;
  esp_console_repl_config_t rc = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
  rc.prompt = "penguin>";
  esp_console_dev_usb_serial_jtag_config_t dc = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&dc, &rc, &repl));
  const struct { const char *name, *help; esp_console_cmd_func_t fn; } list[] = {
      {"status", "Show everything the body chip knows", cmd_status},
      {"stand", "Stand up. Hold the penguin upright until it stands", cmd_stand},
      {"walk", "walk <m/s> <turn rad/s> <seconds>", cmd_walk},
      {"stop", "Stop walking and stand", cmd_stop},
      {"sit", "Sit down by itself, if it can. If not, the same as rest", cmd_sit},
      {"rest", "Motors off after 5 seconds. Take hold of the penguin", cmd_rest},
      {"tiltcheck", "Check the balance sensor's direction. Needed once before standing", cmd_tiltcheck},
      {"scan", "List the servos that answer", cmd_scan},
      {"setid", "setid <old> <new>. Only one servo may be plugged in", cmd_setid},
      {"gain", "gain <servo> <1 to 254>. Try a softer or stiffer servo, until power off", cmd_gain},
      {"middle", "middle <left or right>. Hold a flipper servo at its middle, to fit the flipper", cmd_middle},
      {"flipperfix", "flipperfix <left or right> <degrees it sits too far forward>", cmd_flipperfix},
      {"flippercheck", "Move both flippers slowly to both ends. Needed once before it may get up by itself", cmd_flippercheck},
      {"straight", "Hold all legs straight, to balance the penguin on a scale", cmd_straight},
      {"balance", "balance <mm>. Correct weight that sits too far forward (+) or back (-)", cmd_balance},
      {"zero", "With the legs held straight, print the trim values", cmd_zero}};
  for (const auto& c : list) {
    esp_console_cmd_t d = {};
    d.command = c.name;
    d.help = c.help;
    d.func = c.fn;
    ESP_ERROR_CHECK(esp_console_cmd_register(&d));
  }
  ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
}  // namespace

extern "C" void app_main() {
  hw::power_pin_off();
  hw::init();
  tilt_checked = hw::tilt_check_saved();
  if (!tilt_checked) ESP_LOGW(TAG, "It won't stand until you type tiltcheck and follow the steps.");

  size_t size = 0;
  const uint8_t* data = hw::policy_data("policy", &size);
  const char* why = data ? policy.load(data, size) : "no policy area in flash";
  if (why) ESP_LOGW(TAG, "No trained policy (%s). Using the built-in gait.", why);
  else if (!policy.cleared()) ESP_LOGE(TAG, "This trained walk is for SIMULATION ONLY. Using the built-in gait.");
  else ESP_LOGI(TAG, "Trained policy loaded and checked.");
  data = hw::policy_data("moves", &size);
  why = data ? moves.load(data, size) : "no area for it in flash";
  if (why) ESP_LOGW(TAG, "It can't get up or sit by itself (%s).", why);
  else if (!moves.cleared()) ESP_LOGE(TAG, "The network for getting up is for SIMULATION ONLY. Not used.");
  body.begin(policy.cleared() ? &policy : nullptr, moves.cleared() ? &moves : nullptr);
  body.set_balance(hw::saved("balance"));
  scs::set_fix(cfg::kLFlipper, hw::saved("fix7") * cfg::kDeg);
  scs::set_fix(cfg::kRFlipper, hw::saved("fix8") * cfg::kDeg);
  flippers_checked = hw::saved("flip_ok") == 1;

  jobs = xQueueCreate(2, sizeof(Job));
  xTaskCreatePinnedToCore(imu_task, "imu", 4096, nullptr, 21, nullptr, 1);
  xTaskCreatePinnedToCore(control_task, "control", 8192, nullptr, 20, nullptr, 1);
  xTaskCreatePinnedToCore(link_task, "link", 4096, nullptr, 10, nullptr, 0);
  start_console();
}
