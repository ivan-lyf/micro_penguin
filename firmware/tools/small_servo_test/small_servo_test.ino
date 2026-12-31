// SPDX-License-Identifier: MIT
// Tests one small Feetech SCS0009 servo with a XIAO ESP32S3. See README.md beside this file.
// For the HD-1910 leg servo use ../servo_test instead: its settings live at other addresses.
// It never changes the servo's number. Only `gain` changes a setting, and that should be
// forgotten when the servo's power goes off. The guide has a step to check it.

const int TX_PIN = 7, RX_PIN = 8;  // D8 through 1k and D9 through 4.7k to the signal wire
const float DEG_PER_STEP = 300.0f / 1024;
const int HOT = 62;                // deg C: stop here, before the servo's own limit of 70
const float RATED = 0.069f;        // N.m, about 0.7 kg.cm

struct State { int pos; float load, volts; int temp; };
int id = -1, pressWay = 1;
bool echoed = false;  // did the chip hear its own message?

// ------------------------------------------------------------ messages
bool ask(int to, uint8_t inst, const uint8_t* d, int n, uint8_t* reply, int count) {
  uint8_t p[24] = {0xFF, 0xFF, uint8_t(to), uint8_t(n + 2), inst}, r[40];
  uint8_t sum = p[2] + p[3] + p[4];
  for (int i = 0; i < n; i++) { p[5 + i] = d[i]; sum += d[i]; }
  p[5 + n] = ~sum;
  while (Serial1.available()) Serial1.read();
  Serial1.write(p, n + 6);
  Serial1.flush();
  // One wire: the chip hears its own message first, then the answer.
  int want = (n + 6) + (count + 6), got = 0;
  uint32_t t = micros();
  while (got < want && micros() - t < 5000)
    if (Serial1.available()) r[got++] = Serial1.read();
  echoed = got >= n + 6 && !memcmp(r, p, n + 6);
  if (got != want || !echoed) return false;
  uint8_t* a = r + n + 6;
  sum = 0;
  for (int i = 2; i < count + 5; i++) sum += a[i];
  if (a[0] != 0xFF || a[1] != 0xFF || a[2] != to || a[3] != count + 2 || a[count + 5] != uint8_t(~sum)) return false;
  if (count) memcpy(reply, a + 5, count);
  return true;
}
bool readState(State& s) {
  const uint8_t q[2] = {56, 8};
  uint8_t d[8];
  if (!ask(id, 2, q, 2, d, 8)) return false;
  s.pos = d[0] << 8 | d[1];
  int l = d[4] << 8 | d[5];
  s.load = (l & 0x3FF) / 1000.0f * (l & 0x400 ? -1 : 1);
  s.volts = d[6] * 0.1f;
  s.temp = d[7];
  return s.pos < 1024;
}
bool torque(bool on) { const uint8_t d[2] = {40, on}; return ask(id, 3, d, 2, nullptr, 0); }
bool go(int step) {
  const uint8_t d[7] = {42, uint8_t(step >> 8), uint8_t(step), 0, 0, 0, 0};
  return ask(id, 3, d, 7, nullptr, 0);
}

// How hard the servo pushes back when off target, and how much it damps the motion.
bool readGain(int& gain, int& damping) {
  const uint8_t q[2] = {21, 2};
  uint8_t d[2];
  if (!ask(id, 2, q, 2, d, 2)) return false;
  gain = d[0]; damping = d[1];
  return true;
}

// ------------------------------------------------------------ helpers
String line() {
  while (true) {
    if (Serial.available()) { String s = Serial.readStringUntil('\n'); s.trim(); return s; }
    delay(5);
  }
}
// Waits for Enter while guarding the servo. False if it got hot, went silent, or "x" was typed.
bool waitEnter(const char* what) {
  Serial.printf("%s, then press Enter (x stops)\n", what);
  while (!Serial.available()) {
    State s;
    int tries = 0;
    while (!readState(s)) if (++tries == 5) { torque(false); Serial.println("The servo stopped answering."); return false; }
    if (s.temp >= HOT) { torque(false); Serial.println("Too hot. Motor off, let it cool."); return false; }
    delay(50);
  }
  if (line() == "x") { torque(false); Serial.println("Stopped, motor off."); return false; }
  return true;
}
float average() {
  float sum = 0; int n = 0; State s;
  for (int i = 0; i < 200; i++) { if (readState(s)) { sum += s.pos; n++; } delay(5); }
  return n > 100 ? sum / n : -1;
}
bool found() {
  if (id >= 0) return true;
  Serial.println("Type scan first.");
  return false;
}
bool holdHere(State& s) {
  if (!readState(s) || !go(s.pos) || !torque(true)) { Serial.println("No answer. Type scan."); return false; }
  return true;
}

// ------------------------------------------------------------ tests
void scan() {
  id = -1;
  int n = 0;
  for (int i = 0; i < 254; i++) if (ask(i, 1, nullptr, 0, nullptr, 0)) { Serial.printf("Servo number %d answers\n", i); id = i; n++; }
  if (n != 1) { id = -1; Serial.println(n ? "Plug in only one servo." : echoed ? "The signal wire works, but no servo answers. Check the servo's power and plug." : "The chip can't hear itself. Check D8, D9 and the two resistors."); return; }
  State s;
  if (readState(s)) Serial.printf("angle step %d, %.1f V, %d C\n", s.pos, s.volts, s.temp);
  int g, d;
  if (readGain(g, d)) Serial.printf("gain %d, damping %d\n", g, d);
}
void setGain(int gain) {
  if (!found() || gain < 1 || gain > 254) { Serial.println("Use: gain <1 to 254>. Lower is softer"); return; }
  if (!torque(false)) { Serial.println("No answer. Type scan."); return; }
  const uint8_t lock[2] = {48, 1}, d[2] = {21, uint8_t(gain)};  // locked, so it isn't stored for good
  int now = -1, damping;
  if (!ask(id, 3, lock, 2, nullptr, 0)) { Serial.println("Could not lock the settings. Nothing changed."); return; }
  ask(id, 3, d, 2, nullptr, 0);
  if (readGain(now, damping) && now == gain) Serial.printf("Gain is now %d\n", now);
  else Serial.println("The servo did not accept it.");
}
void swing() {
  State s;
  if (!found() || !holdHere(s)) return;
  int mid = constrain(s.pos, 150, 873);
  const int goals[] = {mid + 100, mid - 100, mid};
  for (int g : goals) { go(g); delay(1200); readState(s); Serial.printf("asked %d, reached %d\n", g, s.pos); }
  torque(false);
}
void delayTest() {
  State s;
  if (!found() || !holdHere(s)) return;
  int mid = constrain(s.pos, 150, 873);
  go(mid); delay(800);
  float first[10], most[10];
  int n = 0;
  for (int k = 0; k < 10; k++) {
    int a, b = mid + (k % 2 ? 0 : 34);  // about 10 degrees, up then down
    if (!readState(s)) continue;
    a = s.pos;
    uint32_t t = micros();
    if (!go(b)) continue;
    float f = -1, m = -1;
    while (micros() - t < 500000) {
      if (!readState(s)) continue;
      float ms = (micros() - t) / 1000.0f;
      if (f < 0 && abs(s.pos - a) >= 2) f = ms;
      if (m < 0 && abs(s.pos - a) >= 0.63f * abs(b - a)) { m = ms; break; }
    }
    if (f > 0 && m > 0) { first[n] = f; most[n++] = m; }
    delay(600);
  }
  torque(false);
  if (n < 6) { Serial.println("Too few good readings. Try again."); return; }
  std::sort(first, first + n); std::sort(most, most + n);
  Serial.printf("RESULT delay: starts moving after %.1f ms, 63%% of the way after %.1f ms (middle of %d tries)\n", first[n / 2], most[n / 2], n);
}
void stiff(float grams, float cm) {
  State s;
  if (!found() || grams <= 0 || cm <= 0) { Serial.println("Use: stiff <grams> <cm>, for example stiff 150 5"); return; }
  float nm = grams / 1000 * 9.81f * cm / 100;
  if (nm > 1.6f * RATED) { Serial.println("Too heavy for this test."); return; }
  if (!waitEnter("Hold the arm level with no weight on it")) return;
  if (!holdHere(s)) return;
  const char* todo[4] = {"No weight. Push the arm down a little and let go", "No weight. Lift the arm a little and let go",
                         "Hang the weight. Push it down a little and let go", "Lift the weight a little and let go gently"};
  float p[4];
  for (int i = 0; i < 4; i++) { if (!waitEnter(todo[i])) return; p[i] = average(); if (p[i] < 0) { torque(false); Serial.println("Bad readings."); return; } }
  if (!waitEnter("Take the weight off")) return;
  torque(false);
  float sag = fabsf((p[2] + p[3]) / 2 - (p[0] + p[1]) / 2) * DEG_PER_STEP;
  float stick = (fabsf(p[0] - p[1]) + fabsf(p[2] - p[3])) / 4 * DEG_PER_STEP;
  if (sag < DEG_PER_STEP / 2) { Serial.println("RESULT stiffness: the arm moved too little to measure."); return; }
  float k = nm / (sag * DEG_TO_RAD);
  int g = 0, d = 0;
  readGain(g, d);
  Serial.printf("RESULT stiffness at gain %d: %.1f N.m/rad (sagged %.2f deg under %.3f N.m), friction about %.4f N.m\n", g, k, sag, nm, k * stick * DEG_TO_RAD);
}
// Presses the arm on a kitchen scale for a second and a half, so its strength can be read in grams.
void press() {
  State s;
  if (!found() || !waitEnter("Rest the arm on the scale, set the scale to zero, fingers away")) return;
  if (!holdHere(s)) return;
  int start = s.pos, n = 0;
  float volts = 99, drive = 0;
  go(constrain(start + pressWay * 137, 0, 1023));  // about 40 degrees into the scale
  Serial.println("Pressing. Read the scale now");
  uint32_t t = millis();
  while (millis() - t < 1500) if (readState(s)) {  // short of the servo's own cut-off
    n++; volts = min(volts, s.volts); drive = max(drive, fabsf(s.load));
    if (s.temp >= HOT) break;
  }
  bool moved = abs(s.pos - start) > 70;
  go(start); delay(200); torque(false);
  if (n < 100) { Serial.println("Too few good readings. Try again."); return; }
  if (moved) { Serial.println("The arm moved instead of pressing. If it went up, type flip and try again."); return; }
  Serial.printf("RESULT press: lowest %.1f V, drive %.0f%%, %d C. Write the scale's grams beside this line\n", volts, drive * 100, s.temp);
}
// Has the servo reported an overload? Bit 5 of its status.
bool overloaded() {
  const uint8_t q[2] = {65, 1};
  uint8_t d[1];
  return ask(id, 2, q, 2, d, 1) && (d[0] & 32);
}
// Watches the drive until the servo cuts its own strength. Gives the time in ms, or -1 if it didn't.
// With follow set, it sends the target again 50 times a second, as the penguin does.
int watch(int from, int to, int ramp, int ms, bool follow, bool& ok) {
  State s;
  float full = 0;
  int n = 0, cut = -1, bad = 0;
  uint32_t t = millis(), sent = 0, shown = 0;
  ok = true;
  go(ramp ? from : to);
  while (millis() - t < uint32_t(ms)) {
    uint32_t now = millis() - t;
    if ((follow || ramp) && now - sent >= 20) { go(ramp && now < uint32_t(ramp) ? from + (to - from) * int(now) / ramp : to); sent = now; }
    if (!readState(s)) { if (++bad >= 10) { ok = false; break; } continue; }
    bad = 0;
    if (s.temp >= HOT) { Serial.println("Too hot. Stopping."); ok = false; break; }
    float d = fabsf(s.load);
    if (now > 200 && now < 500) { full += d; n++; }
    if (now >= shown) { Serial.printf("%u ms, drive %.0f%%, step %d, %d C\n", unsigned(now), d * 100, s.pos, s.temp); shown += 100; }
    if (now > 600 && n && (overloaded() || d < 0.6f * full / n)) { cut = now; Serial.printf("%u ms, drive %.0f%%: strength cut\n", unsigned(now), d * 100); break; }
  }
  if (n) Serial.printf("average drive before that: %.0f%%\n", full / n * 100);
  return cut;
}
void settings() {
  if (!found()) return;
  const uint8_t q[2] = {37, 3}, u[2] = {19, 1};
  uint8_t d[3], w[1];
  if (!ask(id, 2, q, 2, d, 3) || !ask(id, 2, u, 2, w, 1)) { Serial.println("No answer. Type scan."); return; }
  Serial.printf("RESULT settings: above %d%% drive for %.2f s it drops to %d%%. Overload protection is %s (%d)\n", d[2], d[1] * 0.01f, d[0], w[0] & 32 ? "on" : "off", w[0]);
}
// protect: one command and wait. protect 1: repeat the command, as the penguin does.
// protect 0 <degrees>: press less hard, to find the drive that starts the count.
void protect(int follow, int degrees) {
  State s;
  bool ok;
  if (degrees < 1 || degrees > 40) degrees = 40;
  if (!found() || !waitEnter("Rest the arm on the scale, fingers away")) return;
  if (!holdHere(s)) return;
  int start = s.pos, to = constrain(start + pressWay * int(degrees / DEG_PER_STEP), 0, 1023);
  int cut = watch(start, to, 0, 3000, follow, ok);
  go(start); delay(200); torque(false);
  if (!ok) { Serial.println("Stopped. Let it cool, then type scan."); return; }
  if (cut < 0) Serial.printf("RESULT protect%s: no cut within 3 s\n", follow ? ", repeating" : "");
  else Serial.printf("RESULT protect%s: cut after %.1f s\n", follow ? ", repeating" : "", cut / 1000.0f);
}
void dip(int ms) {
  State s;
  bool ok;
  if (!found() || ms < 20 || ms > 1000) { Serial.println("Use: dip <20 to 1000>, the length of the pause in ms"); return; }
  if (!waitEnter("Rest the arm on the scale, fingers away")) return;
  if (!holdHere(s)) return;
  int start = s.pos, to = constrain(start + pressWay * 137, 0, 1023);
  int one = watch(start, to, 0, 1500, true, ok), two = -1;
  if (ok && one < 0) {
    go(start); delay(ms);
    Serial.println("pause over, pressing again");
    two = watch(start, to, 0, 1500, true, ok);
  }
  go(start); delay(200); torque(false);
  if (!ok) { Serial.println("Stopped. Let it cool, then type scan."); return; }
  if (one >= 0) Serial.println("RESULT dip: it cut during the first press, so this says nothing about the pause");
  else if (two >= 0) Serial.printf("RESULT dip %d ms: cut %.1f s into the second press, so the pause did not restart the count\n", ms, two / 1000.0f);
  else Serial.printf("RESULT dip %d ms: no cut, so the pause restarted the count\n", ms);
}
// Winds up a string with a bottle on it, so the servo works hard while it keeps moving.
void lift() {
  State s;
  bool ok;
  if (!found() || !holdHere(s)) return;
  int from = pressWay > 0 ? 100 : 923, to = 1023 - from;
  go(from); delay(1500);
  if (!waitEnter("Stand the bottle on a cushion, string just tight")) return;
  int cut = watch(from, to, 3000, 3000, true, ok);
  readState(s);
  int moved = abs(s.pos - from);
  for (int i = 1; i <= 50 && ok; i++) { go(s.pos + (from - s.pos) * i / 50); delay(40); }
  torque(false);
  if (!ok) { Serial.println("Stopped. Let it cool, then type scan."); return; }
  if (cut >= 0) Serial.printf("RESULT lift: cut after %.1f s, having turned %.0f degrees\n", cut / 1000.0f, moved * DEG_PER_STEP);
  else Serial.printf("RESULT lift: no cut in 3 s, turned %.0f degrees\n", moved * DEG_PER_STEP);
}
void heat(int minutes) {
  State s;
  if (!found() || minutes < 1 || minutes > 20) { Serial.println("Use: heat <minutes>, 1 to 20"); return; }
  if (!waitEnter("Hold the arm level with no weight on it")) return;
  if (!holdHere(s)) return;
  if (!waitEnter("Hang the weight just above the table")) return;
  Serial.println("minute,temperature_C,volts,drive_percent");
  uint32_t start = millis(), next = 0;
  int bad = 0, begin = -1;
  while (millis() - start < uint32_t(minutes) * 60000) {
    if (Serial.available()) { line(); torque(false); Serial.println("Stopped, motor off."); return; }
    if (!readState(s)) { if (++bad >= 10) { torque(false); Serial.println("The servo stopped answering."); return; } delay(20); continue; }
    bad = 0;
    if (begin < 0) begin = s.temp;
    uint32_t t = millis() - start;
    if (t >= next) { Serial.printf("%.1f,%d,%.1f,%.0f\n", t / 60000.0f, s.temp, s.volts, fabsf(s.load) * 100); next += 15000; }
    if (s.temp >= HOT) { torque(false); Serial.printf("RESULT heat: reached %d C after %.1f minutes. Motor off.\n", s.temp, t / 60000.0f); return; }
    delay(100);
  }
  Serial.printf("RESULT heat: %d C at the start, %d C after %d minutes\n", begin, s.temp, minutes);
  waitEnter("Take the weight off");
  torque(false);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(3000);
  Serial1.begin(1000000, SERIAL_8N1, RX_PIN, TX_PIN);
  Serial1.setRxFIFOFull(1);  // hand over each byte at once, for true timing
  delay(1500);
  Serial.println("One-servo test. Type: scan, swing, delay, stiff 150 5, gain 10, press, flip, settings, protect, dip 100, lift, heat 10, off");
}
void loop() {
  String c = line();
  float a = 0, b = 0;
  sscanf(c.c_str(), "%*s %f %f", &a, &b);
  if (c == "scan") scan();
  else if (c == "swing") swing();
  else if (c == "delay") delayTest();
  else if (c.startsWith("stiff")) stiff(a, b);
  else if (c.startsWith("gain")) setGain(int(a));
  else if (c.startsWith("heat")) heat(int(a));
  else if (c == "press") press();
  else if (c == "settings") settings();
  else if (c.startsWith("protect")) protect(int(a), int(b));
  else if (c.startsWith("dip")) dip(int(a));
  else if (c == "lift") lift();
  else if (c == "flip") { pressWay = -pressWay; Serial.println("Press direction changed."); }
  else if (c == "off") { if (found()) torque(false); }
  else if (c.length()) Serial.println("Type: scan, swing, delay, stiff 150 5, gain 10, press, flip, settings, protect, dip 100, lift, heat 10, off");
}
