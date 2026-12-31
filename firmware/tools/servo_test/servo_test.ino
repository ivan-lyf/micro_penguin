// SPDX-License-Identifier: MIT
// Tests one Feetech HD-1910-C001 servo with a XIAO ESP32S3. See README.md beside this file.
// Register addresses come from other builders' notes, so `scan` checks one before anything moves.
// It never changes the servo's number. `gain` and `limit` change working memory only, which
// should be forgotten when the servo's power goes off. The guide has a step to check it.

const int TX_PIN = 7, RX_PIN = 8;  // D8 through 1k and D9 through 4.7k to the signal wire
const float DEG_PER_STEP = 360.0f / 4096;
const int HOT = 62;                // deg C: stop here to protect the motor
const float RATED = 0.294f;        // N.m, 3.0 kg.cm at 6 V
const int LIMIT = 500;             // out of 1000: the torque limit planned for the penguin

struct State { int pos; float load, volts; int temp, amps; };
int id = -1, pushWay = 1;
bool echoed = false;  // did the chip hear its own message?

// ------------------------------------------------------------ messages
bool ask(int to, uint8_t inst, const uint8_t* d, int n, uint8_t* reply, int count) {
  uint8_t p[24] = {0xFF, 0xFF, uint8_t(to), uint8_t(n + 2), inst}, r[48];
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
  const uint8_t q[2] = {56, 15};
  uint8_t d[15];
  if (!ask(id, 2, q, 2, d, 15)) return false;
  s.pos = d[1] << 8 | d[0];  // low byte first
  int l = d[5] << 8 | d[4];
  s.load = (l & 0x3FF) / 1000.0f * (l & 0x400 ? -1 : 1);
  s.volts = d[6] * 0.1f;
  s.temp = d[7];
  s.amps = (d[14] << 8 | d[13]) & 0x7FFF;  // raw: the size of one step is not known for this servo
  return s.pos < 4096;
}
bool torque(bool on) { const uint8_t d[2] = {40, on}; return ask(id, 3, d, 2, nullptr, 0); }
bool go(int step) { const uint8_t d[3] = {42, uint8_t(step), uint8_t(step >> 8)}; return ask(id, 3, d, 3, nullptr, 0); }
int readLimit() {
  const uint8_t q[2] = {48, 2};
  uint8_t d[2];
  return ask(id, 2, q, 2, d, 2) ? d[1] << 8 | d[0] : -1;
}
bool setLimit(int v) {
  const uint8_t d[3] = {48, uint8_t(v), uint8_t(v >> 8)};
  ask(id, 3, d, 3, nullptr, 0);
  return readLimit() == v;  // this servo says yes even to commands it ignores, so read it back
}

// How hard the servo pushes back when off target, and how much it damps the motion.
bool readGain(int& gain, int& damping) {
  const uint8_t q[2] = {50, 2};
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
  if (!readState(s) || !go(s.pos) || !setLimit(LIMIT) || !torque(true)) { torque(false); Serial.println("No clear answer. Type scan."); return false; }
  return true;
}

// ------------------------------------------------------------ tests
void scan() {
  id = -1;
  int n = 0;
  for (int i = 0; i < 254; i++) if (ask(i, 1, nullptr, 0, nullptr, 0)) { Serial.printf("Servo number %d answers\n", i); id = i; n++; }
  if (n != 1) { id = -1; Serial.println(n ? "Plug in only one servo." : echoed ? "The signal wire works, but no servo answers. Check the servo's power and plug." : "The chip can't hear itself. Check D8, D9 and the two resistors."); return; }
  int lim = readLimit();
  if (lim < 0 || lim > 1000) { id = -1; Serial.printf("Unexpected settings (limit reads %d). Switch off and report this. Nothing was moved.\n", lim); return; }
  State s;
  if (readState(s)) Serial.printf("angle step %d, %.1f V, %d C, torque limit %d of 1000\n", s.pos, s.volts, s.temp, lim);
  if (s.volts < 4 || s.volts > 8.4f) { id = -1; Serial.println("The voltage looks wrong. Switch off and report this. Nothing was moved."); return; }
  int g, d;
  if (readGain(g, d)) Serial.printf("gain %d, damping %d\n", g, d);
}
void setGain(int gain) {
  if (!found() || gain < 1 || gain > 254) { Serial.println("Use: gain <1 to 254>. Lower is softer"); return; }
  if (!torque(false)) { Serial.println("No answer. Type scan."); return; }
  const uint8_t d[2] = {50, uint8_t(gain)};
  int now = -1, damping;
  ask(id, 3, d, 2, nullptr, 0);
  if (readGain(now, damping) && now == gain) Serial.printf("Gain is now %d\n", now);
  else Serial.println("The servo did not accept it.");
}
void swing() {
  State s;
  if (!found() || !holdHere(s)) return;
  int mid = constrain(s.pos, 600, 3500);
  const int goals[] = {mid + 330, mid - 330, mid};
  for (int g : goals) { go(g); delay(1200); readState(s); Serial.printf("asked %d, reached %d\n", g, s.pos); }
  torque(false);
}
void delayTest() {
  State s;
  if (!found() || !holdHere(s)) return;
  int mid = constrain(s.pos, 600, 3500);
  go(mid); delay(800);
  float first[10], most[10];
  int n = 0;
  for (int k = 0; k < 10; k++) {
    int a, b = mid + (k % 2 ? 0 : 114);  // about 10 degrees, up then down
    if (!readState(s)) continue;
    a = s.pos;
    uint32_t t = micros();
    if (!go(b)) continue;
    float f = -1, m = -1;
    while (micros() - t < 500000) {
      if (!readState(s)) continue;
      float ms = (micros() - t) / 1000.0f;
      if (f < 0 && abs(s.pos - a) >= 4) f = ms;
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
// Records a quick 5 degree move, so the moving parts' inertia can be worked out later.
void stepTest() {
  static uint16_t ms10[400], at[400];  // time in tenths of a ms, position
  State s;
  if (!found() || !holdHere(s)) return;
  int start = constrain(s.pos, 600, 3500), n = 0, g = 0, d = 0;
  go(start); delay(800);
  readGain(g, d);
  uint32_t t = micros(), next = 0;  // the command goes out right after this, in under 0.2 ms
  go(start + 57);
  while (n < 400 && micros() - t < 500000) {
    if (micros() - t < next || !readState(s)) continue;
    uint32_t now = micros() - t;
    ms10[n] = now / 100; at[n++] = s.pos;
    next = now + 1000;
  }
  go(start); delay(500); torque(false);
  if (n < 100) { Serial.println("Too few good readings. Try again."); return; }
  Serial.printf("RESULT step at gain %d, damping %d, %.1f V (0 ms = command sent)\nms,degrees\n", g, d, s.volts);
  for (int i = 0; i < n; i++) Serial.printf("%.1f,%.2f\n", ms10[i] / 10.0f, (at[i] - start) * DEG_PER_STEP);
}
void stiff(float grams, float cm) {
  State s;
  if (!found() || grams <= 0 || cm <= 0) { Serial.println("Use: stiff <grams> <cm>, for example stiff 300 5"); return; }
  float nm = grams / 1000 * 9.81f * cm / 100;
  if (nm > 0.6f * RATED) { Serial.println("Too heavy for this test."); return; }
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
// Pushes against a stop for two seconds at three torque limits, to see if the current falls with the limit.
void push() {
  State s;
  if (!found() || !waitEnter("Rest the arm on the scale, set it to zero, fingers away")) return;
  for (int lim : {250, 400, 500}) {
    if (!holdHere(s)) return;
    if (!setLimit(lim)) { torque(false); Serial.println("The torque limit was not accepted."); return; }
    int start = s.pos, most = 0, n = 0;
    float volts = 99, load = 0;
    go(constrain(start + pushWay * 230, 0, 4095));  // about 20 degrees into the scale
    uint32_t t = millis();
    while (millis() - t < 2000) if (readState(s)) { n++; most = max(most, s.amps); volts = min(volts, s.volts); load = max(load, fabsf(s.load)); }
    bool moved = abs(s.pos - start) > 115;
    go(start); delay(200); torque(false);
    if (n < 50) { Serial.println("Too few good readings. Try again."); return; }
    if (moved) { Serial.println("The arm moved instead of pushing. If it lifted off the scale, type flip and try again."); return; }
    Serial.printf("RESULT push at limit %d: current reading %d, drive %.0f%%, lowest %.1f V\n", lim, most, load * 100, volts);
    delay(3000);
  }
}
// Swings back and forth for 5 seconds at each torque limit, so the current while moving can be read.
void moveTest() {
  State s;
  if (!found() || !waitEnter("Take the arm off, fingers away")) return;
  for (int lim : {250, 400, 500}) {
    if (!holdHere(s)) return;
    if (!setLimit(lim)) { torque(false); Serial.println("The torque limit was not accepted."); return; }
    int mid = constrain(s.pos, 600, 3500), most = 0, n = 0;
    float low = 99, high = 0;
    for (int k = 0; k < 20; k++) {
      go(k % 2 ? mid - 230 : mid + 230);  // about 20 degrees each way
      uint32_t t = millis();
      while (millis() - t < 250) if (readState(s)) { n++; most = max(most, s.amps); low = min(low, s.volts); high = max(high, s.volts); }
      if (s.temp >= HOT) { torque(false); Serial.println("Too hot. Motor off, let it cool."); return; }
    }
    go(mid); delay(400); torque(false);
    if (n < 200) { Serial.println("Too few good readings. Try again."); return; }
    Serial.printf("RESULT move at limit %d: current reading %d, voltage %.1f to %.1f\n", lim, most, low, high);
    delay(3000);
  }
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
  Serial.println("One-servo test. Type: scan, swing, delay, step, stiff 300 5, gain 16, push, flip, move, heat 10, off");
}
void loop() {
  String c = line();
  float a = 0, b = 0;
  sscanf(c.c_str(), "%*s %f %f", &a, &b);
  if (c == "scan") scan();
  else if (c == "swing") swing();
  else if (c == "delay") delayTest();
  else if (c == "step") stepTest();
  else if (c.startsWith("stiff")) stiff(a, b);
  else if (c.startsWith("gain")) setGain(int(a));
  else if (c.startsWith("heat")) heat(int(a));
  else if (c == "push") push();
  else if (c == "move") moveTest();
  else if (c == "flip") { pushWay = -pushWay; Serial.println("Push direction changed."); }
  else if (c == "off") { if (found()) torque(false); }
  else if (c.length()) Serial.println("Type: scan, swing, delay, step, stiff 300 5, gain 16, push, flip, move, heat 10, off");
}
