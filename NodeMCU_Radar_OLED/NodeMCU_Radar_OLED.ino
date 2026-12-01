/*
 * NodeMCU_Radar.ino  -  ultrasonic radar with a Wi-Fi radar UI and target lock
 * =========================================================================================
 * Board: NodeMCU v1.0 (ESP8266 / ESP-12E)
 * (Rolled back to the stop-and-measure version. The smooth-sweep version is saved in
 *  ../NodeMCU_Radar_Smooth/.)
 *
 *  Wi-Fi AP     : "My_Custom_Network" / "Password123", 192.168.4.1, channel 1
 *  Radar UI     : http://192.168.4.1  - live sweep, tap a blip to lock, unlock button
 *                 (any phone / laptop on the network can watch and control it)
 *  Accuracy     : 2-3 pings per angle combined by median, distance in mm,
 *                 speed of sound corrected for air temperature (set in the UI)
 *  Range        : selectable 0.5 - 4 m in the UI. Real range depends on the HC-SR04 supply:
 *                 ~0.5-1 m on 3V3, 2-4 m on VIN (5 V, needs ECHO protection - see WIRING.md)
 *  Target lock  : servo stops full sweeps and tracks the locked object in a +-14 deg window;
 *                 buzzer beeps faster as the target gets closer (continuous under 15 cm),
 *                 slow beep if the target is lost.
 *
 * WIRING
 *   Servo SG90      : orange -> D1, red -> VIN, brown -> GND
 *   HC-SR04         : VCC -> VIN, TRIG -> D3, ECHO -> 1k -> D2 (+ 2k from D2 to GND), GND -> GND
 *   Buzzer module   : VCC -> 3V3, I/O -> D0, GND -> GND        (beeps on LOW)
 *   OLED 1.3" I2C   : GND -> G, VCC -> 3V, SCL -> D5, SDA -> D6 (optional live radar scope)
 *
 * HTTP API
 *   GET  /api/radar                                  state + 91 points (0..180 deg, 2 deg grid, mm)
 *   POST /api/lock?angle=<deg>                       lock the object nearest that angle
 *   POST /api/unlock
 *   POST /api/config?range=<cm>&temp=<C>&precise=0|1 change settings
 * =========================================================================================
 */
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Servo.h>
#include <Wire.h>
#include <U8g2lib.h>

// ------------------------------- OLED (live radar scope) -------------------------------
// 1.3" I2C OLED: GND -> G, VCC -> 3V, SCL -> D5, SDA -> D6 (D1/D2 are used by the radar).
// SH1106 driver: also works on a 0.96" SSD1306 (picture shifted 2 px); if yours is a
// 0.96" SSD1306 you can swap in U8G2_SSD1306_128X64_NONAME_F_HW_I2C for a perfect fit.
#define PIN_OLED_SCL 14   // D5
#define PIN_OLED_SDA 12   // D6
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE, PIN_OLED_SCL, PIN_OLED_SDA);
bool oledPresent = false;

// ------------------------------- configuration -------------------------------
static const char* AP_SSID = "My_Custom_Network";
static const char* AP_PASS = "Password123";

#define PIN_SERVO   5     // D1
#define PIN_TRIG    0     // D3
#define PIN_ECHO    4     // D2
#define PIN_BUZZER  16    // D0
#define BUZZER_ACTIVE_LOW true

const int      MIN_ANGLE     = 10;    // keep the SG90 away from its end stops
const int      MAX_ANGLE     = 170;
const int      GRID_DEG      = 2;     // storage / tracking resolution
const int      TRACK_WINDOW  = 14;    // +- degrees scanned around a locked target
const int      GATE_MM       = 400;   // tracking accepts echoes within +- 40 cm of the last distance
const uint32_t MIN_PING_GAP  = 55;    // ms between pings: lets the previous ping's echoes die out
const uint32_t ECHO_TIMEOUT  = 70;    // ms (no-echo pulse is ~38 ms on 5 V, ~47 ms on 3.3 V)
const uint32_t LOST_AFTER_MS = 3000;

// Settings changeable from the UI
int   rangeCm  = 300;     // display / accept range (HC-SR04 on 5 V reaches 2-4 m)
float airTempC = 28.0f;   // for the speed of sound
bool  precise  = false;   // precision mode: 2 deg steps, 3 pings per angle

// ------------------------------- state -------------------------------
ESP8266WebServer server(80);
Servo servo;

const int NPTS = 91;                  // index = angle / 2
int16_t  distMm[NPTS];                // -1 = nothing in range
uint32_t seenAt[NPTS];

enum Mode : uint8_t { SCAN = 0, TRACK = 1, LOST = 2 };
Mode mode = SCAN;
const char* MODE_NAME[] = { "scan", "track", "lost" };

int      curAngle = 90, dir = 1;
int      lockAngle = 90, lockMm = -1;
uint32_t lastSeen = 0;
int      bestAngle = -1, bestMm = -1, bestScore = 1 << 30;   // best candidate in the current tracking pass

enum Phase : uint8_t { MOVE, SETTLE, WAIT_ECHO };
Phase    phase = MOVE;
uint32_t phaseT = 0, settleMs = 300, lastPing = 0;
int16_t  samples[3];
uint8_t  pingsDone = 0;

volatile uint32_t echoRise = 0, echoWidth = 0;
volatile bool     echoHigh = false, echoDone = false;

float    echoRatePct = 0;             // moving average of pings that returned an echo
int16_t  lastReadingMm = -1;

// ------------------------------- helpers -------------------------------
void IRAM_ATTR echoISR() {
  uint32_t t = micros();
  if (GPIP(PIN_ECHO)) { echoRise = t; echoHigh = true; }
  else if (echoHigh)  { echoWidth = t - echoRise; echoHigh = false; echoDone = true; }
}

void buzzer(bool on) { digitalWrite(PIN_BUZZER, (on ^ BUZZER_ACTIVE_LOW) ? HIGH : LOW); }

int clampAngle(int a) { a = constrain(a, MIN_ANGLE, MAX_ANGLE); return a - (a % GRID_DEG); }

// Speed of sound in mm per microsecond: 331.3 + 0.606 * T  m/s
float soundMmPerUs() { return (331.3f + 0.606f * airTempC) / 1000.0f; }

int scanStep()       { return precise ? 2 : 4; }
int pingsPerAngle()  { return mode == SCAN ? (precise ? 3 : 2) : 3; }

void moveTo(int a) {
  a = clampAngle(a);
  settleMs = max<uint32_t>(40, abs(a - curAngle) * 3);   // SG90 ~1.7 ms/deg + time for vibration to stop
  curAngle = a;
  servo.write(curAngle);
  phaseT = millis();
  pingsDone = 0;
  phase = SETTLE;
}

// Combine this angle's pings. Needs a majority of valid echoes; median when 3 agree,
// average when 2 agree, and the previous sweep's value breaks ties - this rejects
// one-off reflections and missed echoes.
int16_t combine(int16_t prevMm) {
  int16_t v[3]; int n = 0;
  for (int i = 0; i < pingsDone; i++) if (samples[i] > 0) v[n++] = samples[i];
  if (n == 0) return -1;
  if (n == 1) {
    if (pingsDone == 1) return v[0];
    return (prevMm > 0 && abs(v[0] - prevMm) < 150) ? v[0] : -1;   // lone echo: only if it confirms the last sweep
  }
  if (n == 2) {
    if (abs(v[0] - v[1]) <= 50) return (v[0] + v[1]) / 2;
    if (prevMm > 0) return abs(v[0] - prevMm) <= abs(v[1] - prevMm) ? v[0] : v[1];
    return min(v[0], v[1]);
  }
  // n == 3: median
  if (v[0] > v[1]) std::swap(v[0], v[1]);
  if (v[1] > v[2]) std::swap(v[1], v[2]);
  if (v[0] > v[1]) std::swap(v[0], v[1]);
  return v[1];
}

// ------------------------------- target lock -------------------------------
void lockAt(int angle, const char* by) {
  const int req = clampAngle(angle);
  // snap to the nearest measured point within +-6 deg of the requested angle
  int target = req, best = -1, bestDa = 99;
  for (int a = max(0, req - 6); a <= min(180, req + 6); a += GRID_DEG) {
    int d = distMm[a / 2];
    if (d > 0 && abs(a - req) < bestDa) { bestDa = abs(a - req); best = d; target = clampAngle(a); }
  }
  lockAngle = target; lockMm = best; lastSeen = millis();
  mode = TRACK;
  bestAngle = -1; bestScore = 1 << 30;
  Serial.printf("[LOCK] target at %d deg, %.1f cm (by %s)\n", lockAngle, lockMm / 10.0f, by);
}

void unlock(const char* by) {
  mode = SCAN; buzzer(false);
  Serial.printf("[LOCK] released (by %s)\n", by);
}

void endTrackingPass() {
  uint32_t now = millis();
  if (bestAngle >= 0) {
    lockAngle = clampAngle((lockAngle + bestAngle + 1) / 2);   // move halfway toward the echo
    lockMm    = bestMm;
    lastSeen  = now;
    if (mode == LOST) Serial.printf("[LOCK] target re-acquired at %d deg, %.1f cm\n", lockAngle, lockMm / 10.0f);
    mode = TRACK;
  } else if (mode == TRACK && now - lastSeen > LOST_AFTER_MS) {
    mode = LOST;
    Serial.println(F("[LOCK] target lost - searching window"));
  } else if (mode == LOST && now - lastSeen > 3 * LOST_AFTER_MS) {
    lockMm = -1;   // stop gating on the old distance; take whatever appears in the window
  }
  bestAngle = -1; bestMm = -1; bestScore = 1 << 30;
}

void considerCandidate(int a, int mm) {
  if (mm <= 0) return;
  int score;
  if (lockMm > 0) {
    if (abs(mm - lockMm) > GATE_MM) return;
    score = abs(mm - lockMm) * 2 + abs(a - lockAngle) * 10;
  } else {
    score = mm * 2 + abs(a - lockAngle) * 10;   // no reference distance yet: prefer the closest
  }
  if (score < bestScore) { bestScore = score; bestAngle = a; bestMm = mm; }
}

int nextAngle() {
  int lo = MIN_ANGLE, hi = MAX_ANGLE, step = scanStep();
  if (mode != SCAN) { lo = clampAngle(lockAngle - TRACK_WINDOW); hi = clampAngle(lockAngle + TRACK_WINDOW); step = GRID_DEG; }
  if (curAngle < lo) { dir = 1;  return lo; }
  if (curAngle > hi) { dir = -1; return hi; }
  int n = curAngle + dir * step;
  if (n >= hi) { n = hi; dir = -1; if (mode != SCAN) endTrackingPass(); }
  else if (n <= lo) { n = lo; dir = 1; if (mode != SCAN) endTrackingPass(); }
  return n;
}

// ------------------------------- radar state machine -------------------------------
void record(int16_t mm) {
  int i = curAngle / 2;
  distMm[i] = mm; seenAt[i] = millis();
  if (mode != SCAN) considerCandidate(curAngle, mm);
}

void finishPing(int16_t mm) {
  samples[pingsDone++] = mm;
  echoRatePct = echoRatePct * 0.95f + (mm > 0 ? 5.0f : 0.0f);
  if (mm > 0) lastReadingMm = mm;
  if (pingsDone < pingsPerAngle()) { settleMs = 0; phaseT = millis(); phase = SETTLE; return; }
  record(combine(distMm[curAngle / 2]));
  phase = MOVE;
}

void radarStep() {
  uint32_t now = millis();
  switch (phase) {
    case MOVE:
      moveTo(nextAngle());
      break;
    case SETTLE:
      if (echoHigh && now - lastPing > 120) echoHigh = false;            // stuck-pulse guard
      if (now - phaseT >= settleMs && now - lastPing >= MIN_PING_GAP && !echoHigh) {
        echoDone = false;
        digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
        lastPing = now; phaseT = now; phase = WAIT_ECHO;
      }
      break;
    case WAIT_ECHO:
      if (echoDone) {
        uint32_t w = echoWidth;
        float mm = w * soundMmPerUs() / 2.0f;
        bool ok = w < 30000UL && mm >= 20 && mm <= rangeCm * 10;
        finishPing(ok ? (int16_t)(mm + 0.5f) : -1);
      } else if (now - phaseT > ECHO_TIMEOUT) {
        finishPing(-1);
      }
      break;
  }
}

// ------------------------------- buzzer -------------------------------
void updateBuzzer() {
  static uint32_t cycle = 0;
  uint32_t now = millis();
  if (mode == SCAN) { buzzer(false); return; }
  uint32_t period, onMs = 40;
  if (mode == LOST) { period = 1500; onMs = 70; }
  else if (lockMm > 0 && lockMm < 150) { buzzer(true); return; }          // very close: continuous
  else period = lockMm > 0 ? map(constrain(lockMm, 150, rangeCm * 10), 150, rangeCm * 10, 120, 900) : 600;
  if (now - cycle >= period) cycle = now;
  buzzer(now - cycle < onMs);
}

// ------------------------------- OLED live radar scope -------------------------------
// Only reads the radar state; never changes it.
const int SC_X = 64, SC_Y = 63, SC_R = 52;      // scope centre (bottom middle) and radius

void scopePoint(float deg, float r, int& x, int& y) {
  float t = deg * DEG_TO_RAD;
  x = SC_X + (int)lroundf(r * cosf(t));
  y = SC_Y - (int)lroundf(r * sinf(t));
}

// A ray from the centre with only every 'step'-th pixel lit: the fading sweep trail.
void dottedRay(float deg, int step) {
  float c = cosf(deg * DEG_TO_RAD), s = sinf(deg * DEG_TO_RAD);
  for (int r = 4; r <= SC_R; r += step) oled.drawPixel(SC_X + (int)lroundf(r * c), SC_Y - (int)lroundf(r * s));
}

void drawWifiIcon(int x, int y) {               // (x, y) = bottom centre of the icon
  oled.drawPixel(x, y);
  oled.drawCircle(x, y, 3, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
  oled.drawCircle(x, y, 6, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
}

void centreStr(int y, const char* s) { oled.drawStr((128 - oled.getStrWidth(s)) / 2, y, s); }

// Boot sequence: radar ping rings, then the real system info with a progress bar.
void oledBoot() {
  for (int r = 2; r <= 70; r += 4) {
    oled.clearBuffer();
    for (int k = 0; k < 3; k++) if (r - k * 14 > 0) oled.drawCircle(64, 32, r - k * 14);
    oled.drawDisc(64, 32, 2);
    oled.sendBuffer();
  }
  char l1[24], l2[24], l3[24];
  snprintf(l1, sizeof(l1), "AP  %s", AP_SSID);
  snprintf(l2, sizeof(l2), "IP  %s", WiFi.softAPIP().toString().c_str());
  snprintf(l3, sizeof(l3), "RANGE %d cm  SWEEP %d-%d", rangeCm, MIN_ANGLE, MAX_ANGLE);
  const char* lines[] = { l1, l2, l3 };
  for (int p = 0; p <= 100; p += 4) {
    oled.clearBuffer();
    oled.setFont(u8g2_font_helvB10_tr);
    centreStr(13, "RADAR SYSTEM");
    oled.setFont(u8g2_font_5x7_tr);
    for (int i = 0; i < 3 && i <= p / 34; i++) oled.drawStr(2, 27 + i * 9, lines[i]);
    oled.drawFrame(2, 56, 124, 7);
    oled.drawBox(4, 58, 120 * p / 100, 3);
    oled.sendBuffer();
    delay(30);
  }
  for (int k = 0; k < 4; k++) {                 // flashing "ONLINE"
    oled.clearBuffer();
    oled.setFont(u8g2_font_helvB10_tr);
    if (k % 2 == 0) { oled.drawBox(0, 18, 128, 26); oled.setDrawColor(0); }
    centreStr(36, "SYSTEM ONLINE");
    oled.setDrawColor(1);
    oled.sendBuffer();
    delay(180);
  }
}

void oledDraw() {
  uint32_t now = millis();
  bool blink = (now / 400) % 2;
  int range = rangeCm * 10;
  char buf[16];
  oled.clearBuffer();
  oled.setFont(u8g2_font_5x7_tr);

  // status bar: heartbeat + LIVE | mode | Wi-Fi clients
  if (blink) oled.drawDisc(3, 3, 2); else oled.drawCircle(3, 3, 2);
  oled.drawStr(8, 7, "LIVE");
  const char* m = mode == SCAN ? "SCANNING" : mode == TRACK ? "LOCKED" : "LOST";
  int mw = oled.getStrWidth(m), mx = 64 - mw / 2;
  if (mode != SCAN && blink) { oled.drawBox(mx - 2, 0, mw + 4, 8); oled.setDrawColor(0); oled.drawStr(mx, 7, m); oled.setDrawColor(1); }
  else oled.drawStr(mx, 7, m);
  drawWifiIcon(112, 7);
  snprintf(buf, sizeof(buf), "%d", WiFi.softAPgetStationNum());
  oled.drawStr(121, 7, buf);
  oled.drawHLine(0, 9, 128);

  // side readouts (outside the arc)
  snprintf(buf, sizeof(buf), "A%03d", curAngle);
  oled.drawStr(0, 18, buf);
  snprintf(buf, sizeof(buf), "E%d%%", (int)(echoRatePct + 0.5f));
  oled.drawStr(0, 27, buf);
  int shownMm = (mode != SCAN && lockMm > 0) ? lockMm : lastReadingMm;
  if (shownMm > 0) snprintf(buf, sizeof(buf), mode != SCAN ? "T%.0fcm" : "%.0fcm", shownMm / 10.0f);
  else strcpy(buf, "--");
  if (!(mode != SCAN && !blink)) oled.drawStr(127 - oled.getStrWidth(buf), 18, buf);
  snprintf(buf, sizeof(buf), "R%.1fm", rangeCm / 100.0f);
  oled.drawStr(127 - oled.getStrWidth(buf), 27, buf);

  // scope grid: outer arc, dotted range rings, baseline, 30-degree ticks
  oled.drawCircle(SC_X, SC_Y, SC_R, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
  for (int k = 1; k <= 2; k++) {
    float r = SC_R * k / 3.0f;
    for (int a = 0; a <= 180; a += 6) { int x, y; scopePoint(a, r, x, y); oled.drawPixel(x, y); }
  }
  oled.drawHLine(SC_X - SC_R, SC_Y, 2 * SC_R + 1);
  for (int a = 30; a < 180; a += 30) {
    int x1, y1, x2, y2; scopePoint(a, SC_R - 3, x1, y1); scopePoint(a, SC_R, x2, y2);
    oled.drawLine(x1, y1, x2, y2);
  }

  // tracking window edges
  if (mode != SCAN) { dottedRay(lockAngle - TRACK_WINDOW, 3); dottedRay(lockAngle + TRACK_WINDOW, 3); }

  // sweep line with a fading trail behind it
  int sx, sy; scopePoint(curAngle, SC_R, sx, sy);
  oled.drawLine(SC_X, SC_Y, sx, sy);
  dottedRay(curAngle - dir * 3, 2);
  dottedRay(curAngle - dir * 6, 3);
  dottedRay(curAngle - dir * 9, 5);

  // blips: ripple when new, solid while fresh, fading to a dot
  for (int i = 0; i < NPTS; i++) {
    int mm = distMm[i];
    if (mm <= 0 || mm > range || !seenAt[i]) continue;
    uint32_t age = now - seenAt[i];
    if (age > 8000) continue;
    int x, y; scopePoint(i * 2, (float)mm / range * SC_R, x, y);
    if (age < 300) oled.drawCircle(x, y, 2 + age / 60);
    if (age < 2000) oled.drawDisc(x, y, 2);
    else if (age < 5000) { oled.drawPixel(x, y); oled.drawPixel(x - 1, y); oled.drawPixel(x + 1, y); oled.drawPixel(x, y - 1); oled.drawPixel(x, y + 1); }
    else oled.drawPixel(x, y);
  }

  // locked target: pulsing crosshair
  if (mode != SCAN && lockMm > 0) {
    int x, y; scopePoint(lockAngle, (float)min(lockMm, range) / range * SC_R, x, y);
    int s = blink ? 6 : 4;
    oled.drawFrame(x - s, y - s, 2 * s + 1, 2 * s + 1);
    oled.drawHLine(x - s - 4, y, 4); oled.drawHLine(x + s + 1, y, 4);
    oled.drawVLine(x, y - s - 4, 4); oled.drawVLine(x, y + s + 1, 4);
  }
  oled.sendBuffer();
}

void setupOled() {
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  uint8_t addr = 0;
  for (uint8_t a : { 0x3C, 0x3D }) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { addr = a; break; } }
  if (!addr) { Serial.println(F("[OLED] not found on D5/D6 - radar runs without it")); return; }
  oled.setI2CAddress(addr * 2);
  oled.setBusClock(400000);
  oled.begin();
  oledPresent = true;
  Serial.printf("[OLED] found at 0x%02X - live scope enabled\n", addr);
  oledBoot();
}

// ------------------------------- web UI -------------------------------
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>NodeMCU Radar</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#010805;color:#bbf7d0;font-family:ui-monospace,Consolas,monospace;padding:12px}
.wrap{max-width:860px;margin:0 auto}h1{font-size:1.15rem;margin:0 0 8px;color:#4ade80;letter-spacing:.08em}
canvas{display:block;width:100%;touch-action:manipulation;cursor:crosshair;border:1px solid #14532d;border-radius:10px;background:#020b06}
.bar{display:flex;flex-wrap:wrap;gap:8px;margin:10px 0;align-items:center}
.chip{border:1px solid #14532d;border-radius:8px;padding:6px 10px;font-size:.85rem;background:#03140a}
.chip b{color:#f0fdf4}
#mode{font-weight:700;padding:6px 12px;border-radius:8px}
.scan{background:#14532d;color:#bbf7d0}.track{background:#991b1b;color:#fff;animation:p 1s infinite}.lost{background:#92400e;color:#fff}
@keyframes p{50%{opacity:.6}}
button{font:inherit;background:#052e16;color:#bbf7d0;border:1px solid #22c55e;border-radius:8px;padding:9px 14px;cursor:pointer}
button.red{border-color:#ef4444;color:#fecaca;background:#2a0a0a}
button.sel{background:#22c55e;color:#03140a;font-weight:700}
input{font:inherit;width:64px;background:#03140a;color:#f0fdf4;border:1px solid #22c55e;border-radius:8px;padding:8px}
.lbl{color:#4d7c5f;font-size:.8rem}
.hint{color:#4d7c5f;font-size:.8rem;margin:6px 0 0}
</style></head><body><div class="wrap">
<h1>&#9673; NODEMCU ULTRASONIC RADAR</h1>
<canvas id="c"></canvas>
<div class="bar">
 <span id="mode" class="scan">SCANNING</span>
 <span class="chip">Angle <b id="ang">-</b></span>
 <span class="chip">Target <b id="tgt">none</b></span>
 <span class="chip">Wi-Fi clients <b id="cl">-</b></span>
</div>
<div class="bar">
 <span class="chip">Last reading <b id="last">-</b></span>
 <span class="chip">Farthest object <b id="far">-</b></span>
 <span class="chip">Echo rate <b id="er">-</b></span>
</div>
<div class="bar">
 <button id="lockN">&#127919; Lock nearest</button>
 <button id="unlock" class="red">&#10006; Unlock</button>
 <button id="flip">&#8646; Flip view</button>
</div>
<div class="bar"><span class="lbl">Range</span><span id="ranges"></span></div>
<div class="bar">
 <button id="prec">Precision: OFF</button>
 <span class="lbl">Air temp</span><input id="temp" type="number" min="-10" max="50" step="1"><span class="lbl">&deg;C</span>
 <button id="setT">Set</button>
</div>
<p class="hint">Tap a blip to lock it. Precision mode = finer steps + 3 pings per angle (slower sweep, steadier readings).
Range beyond ~1 m needs the HC-SR04 on 5 V (see WIRING.md).</p>
</div>
<script>
const $=id=>document.getElementById(id),cv=$('c'),ctx=cv.getContext('2d');
let S=null,flip=localStorage.flip==='1',dpr=1,tempEdited=false;
const fmt=mm=>mm<0?'-':mm>=1000?(mm/1000).toFixed(2)+' m':(mm/10).toFixed(1)+' cm';
function size(){dpr=window.devicePixelRatio||1;const w=cv.clientWidth;cv.width=w*dpr;cv.height=(w*0.56)*dpr;cv.style.height=(w*0.56)+'px';draw();}
function geo(){const W=cv.width,H=cv.height,cx=W/2,cy=H-18*dpr;return{W,H,cx,cy,R:Math.min(W/2-8*dpr,cy-8*dpr)};}
function pt(a,mm,g){const t=(flip?180-a:a)*Math.PI/180,r=Math.min(mm,S.range*10)/(S.range*10)*g.R;return[g.cx+r*Math.cos(t),g.cy-r*Math.sin(t)];}
function draw(){
 if(!S)return;const g=geo(),G=v=>`rgba(74,222,128,${v})`;
 ctx.fillStyle='#020b06';ctx.fillRect(0,0,g.W,g.H);
 ctx.lineWidth=dpr;ctx.font=(11*dpr)+'px monospace';
 for(let i=1;i<=4;i++){const r=g.R*i/4;ctx.strokeStyle=G(.28);ctx.beginPath();ctx.arc(g.cx,g.cy,r,Math.PI,2*Math.PI);ctx.stroke();
  ctx.fillStyle=G(.6);ctx.fillText(fmt(S.range*10*i/4),g.cx+4*dpr,g.cy-r+12*dpr);}
 for(let a=0;a<=180;a+=30){const[x,y]=pt(a,S.range*10,g);ctx.strokeStyle=G(.2);ctx.beginPath();ctx.moveTo(g.cx,g.cy);ctx.lineTo(x,y);ctx.stroke();
  ctx.fillStyle=G(.6);ctx.fillText(a+'°',x-(x<g.cx?22:-4)*dpr,y+(a==0||a==180?-4:12)*dpr);}
 if(S.mode!=='scan'){const a1=(flip?180-(S.lock.a+S.win):S.lock.a-S.win),a2=a1+2*S.win;
  ctx.fillStyle=S.mode==='track'?'rgba(239,68,68,.12)':'rgba(245,158,11,.12)';ctx.beginPath();ctx.moveTo(g.cx,g.cy);
  ctx.arc(g.cx,g.cy,g.R,-a2*Math.PI/180,-a1*Math.PI/180);ctx.closePath();ctx.fill();}
 for(let k=8;k>=0;k--){const a=S.a-S.dir*k*1.5,[x,y]=pt(a,S.range*10,g);ctx.strokeStyle=G(k?0.05+(8-k)*0.03:.95);ctx.lineWidth=(k?3:2)*dpr;
  ctx.beginPath();ctx.moveTo(g.cx,g.cy);ctx.lineTo(x,y);ctx.stroke();}
 S.d.forEach((mm,i)=>{if(mm<0||mm>S.range*10)return;const a=i*2,al=Math.max(.12,1-S.g[i]/100),[x,y]=pt(a,mm,g);
  const inWin=S.mode!=='scan'&&Math.abs(a-S.lock.a)<=S.win;ctx.fillStyle=inWin?`rgba(248,113,113,${al})`:G(al);
  ctx.beginPath();ctx.arc(x,y,4*dpr,0,7);ctx.fill();});
 if(S.mode!=='scan'&&S.lock.d>0){const[x,y]=pt(S.lock.a,S.lock.d,g),r=13*dpr;ctx.strokeStyle=S.mode==='track'?'#ef4444':'#f59e0b';ctx.lineWidth=2*dpr;
  ctx.beginPath();ctx.arc(x,y,r,0,7);ctx.moveTo(x-r-6*dpr,y);ctx.lineTo(x+r+6*dpr,y);ctx.moveTo(x,y-r-6*dpr);ctx.lineTo(x,y+r+6*dpr);ctx.stroke();
  ctx.fillStyle='#fecaca';ctx.fillText(fmt(S.lock.d),x+r+8*dpr,y-6*dpr);}
}
function ui(){
 const m=$('mode');m.className=S.mode;m.textContent=S.mode==='scan'?'SCANNING':S.mode==='track'?'TARGET LOCKED':'TARGET LOST';
 $('ang').textContent=S.a+'°';
 $('tgt').textContent=S.mode==='scan'?'none':(S.lock.d>0?fmt(S.lock.d)+' @ '+S.lock.a+'°':'@ '+S.lock.a+'°');
 $('cl').textContent=S.clients;
 $('last').textContent=fmt(S.stats.last);$('far').textContent=fmt(S.stats.far);$('er').textContent=S.stats.echo+'%';
 $('prec').textContent='Precision: '+(S.precise?'ON':'OFF');$('prec').className=S.precise?'sel':'';
 if(!tempEdited)$('temp').value=S.temp;
 document.querySelectorAll('#ranges button').forEach(b=>b.className=(+b.dataset.r===S.range)?'sel':'');
}
async function poll(){try{S=await(await fetch('/api/radar',{cache:'no-store'})).json();ui();draw();}catch(e){$('mode').textContent='OFFLINE';$('mode').className='lost';}
 setTimeout(poll,200);}
async function post(u){await fetch(u,{method:'POST'});}
[50,100,200,300,400].forEach(r=>{const b=document.createElement('button');b.dataset.r=r;b.textContent=r<100?r+' cm':(r/100)+' m';
 b.onclick=()=>post('/api/config?range='+r);$('ranges').appendChild(b);$('ranges').append(' ');});
cv.addEventListener('click',e=>{if(!S)return;const r=cv.getBoundingClientRect(),g=geo(),x=(e.clientX-r.left)*dpr,y=(e.clientY-r.top)*dpr;
 let best=-1,bd=40*dpr;S.d.forEach((mm,i)=>{if(mm<0)return;const[px,py]=pt(i*2,mm,g),q=Math.hypot(px-x,py-y);if(q<bd){bd=q;best=i*2;}});
 let a=best;if(a<0){a=Math.round(Math.atan2(g.cy-y,x-g.cx)*180/Math.PI);if(flip)a=180-a;}
 post('/api/lock?angle='+a);});
$('lockN').onclick=()=>{if(!S)return;let best=-1,bd=1e9;S.d.forEach((mm,i)=>{if(mm>0&&mm<bd&&S.g[i]<100){bd=mm;best=i*2;}});
 if(best>=0)post('/api/lock?angle='+best);else alert('No target in range yet');};
$('unlock').onclick=()=>post('/api/unlock');
$('flip').onclick=()=>{flip=!flip;localStorage.flip=flip?'1':'0';draw();};
$('prec').onclick=()=>post('/api/config?precise='+(S&&S.precise?0:1));
$('temp').oninput=()=>tempEdited=true;
$('setT').onclick=()=>{post('/api/config?temp='+$('temp').value);tempEdited=false;};
addEventListener('resize',size);size();poll();
</script></body></html>)HTML";

void handleRoot() { server.sendHeader("Cache-Control", "no-store"); server.send_P(200, "text/html", INDEX_HTML); }

void handleRadar() {
  uint32_t now = millis();
  int16_t farMm = -1;
  for (int i = 0; i < NPTS; i++)
    if (distMm[i] > farMm && seenAt[i] && now - seenAt[i] < 15000) farMm = distMm[i];

  String j; j.reserve(1600);
  j  = F("{\"a\":"); j += curAngle;
  j += F(",\"dir\":"); j += dir;
  j += F(",\"mode\":\""); j += MODE_NAME[mode];
  j += F("\",\"lock\":{\"a\":"); j += lockAngle; j += F(",\"d\":"); j += lockMm; j += '}';
  j += F(",\"win\":"); j += TRACK_WINDOW;
  j += F(",\"range\":"); j += rangeCm;
  j += F(",\"temp\":"); j += String(airTempC, 0);
  j += F(",\"precise\":"); j += precise ? F("true") : F("false");
  j += F(",\"clients\":"); j += WiFi.softAPgetStationNum();
  j += F(",\"stats\":{\"echo\":"); j += (int)(echoRatePct + 0.5f);
  j += F(",\"far\":"); j += farMm;
  j += F(",\"last\":"); j += lastReadingMm; j += '}';
  j += F(",\"d\":[");
  for (int i = 0; i < NPTS; i++) { if (i) j += ','; j += distMm[i]; }
  j += F("],\"g\":[");                    // age of each point in 1/10 s, capped at 255
  for (int i = 0; i < NPTS; i++) { if (i) j += ','; j += seenAt[i] ? (int)min<uint32_t>(255, (now - seenAt[i]) / 100) : 255; }
  j += F("]}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

void handleLock() {
  if (!server.hasArg("angle")) { server.send(400, "application/json", F("{\"error\":\"angle required\"}")); return; }
  lockAt(server.arg("angle").toInt(), server.client().remoteIP().toString().c_str());
  server.send(200, "application/json", F("{\"ok\":true}"));
}

void handleUnlock() {
  unlock(server.client().remoteIP().toString().c_str());
  server.send(200, "application/json", F("{\"ok\":true}"));
}

void handleConfig() {
  if (server.hasArg("range"))   rangeCm  = constrain(server.arg("range").toInt(), 30, 400);
  if (server.hasArg("temp"))    airTempC = constrain(server.arg("temp").toFloat(), -10.0f, 50.0f);
  if (server.hasArg("precise")) precise  = server.arg("precise") == "1";
  Serial.printf("[CONF] range %d cm, air %.0f C (sound %.1f m/s), precision %s\n",
                rangeCm, airTempC, soundMmPerUs() * 1000.0f, precise ? "ON" : "OFF");
  server.send(200, "application/json", F("{\"ok\":true}"));
}

// ------------------------------- setup / loop -------------------------------
void setup() {
  Serial.begin(74880);
  delay(200);
  Serial.println(F("\n=== NodeMCU Radar booting ==="));

  buzzer(false); pinMode(PIN_BUZZER, OUTPUT); buzzer(false);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoISR, CHANGE);
  for (int i = 0; i < NPTS; i++) { distMm[i] = -1; seenAt[i] = 0; }

  servo.attach(PIN_SERVO, 500, 2400);
  servo.write(curAngle);

  WiFi.persistent(false);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.setOutputPower(20.5f);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  bool ap = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 8);
  Serial.printf("[WIFI] AP %s: %s  IP %s\n", AP_SSID, ap ? "OK" : "FAILED", WiFi.softAPIP().toString().c_str());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/radar", HTTP_GET, handleRadar);
  server.on("/api/lock", HTTP_POST, handleLock);
  server.on("/api/lock", HTTP_GET, handleLock);
  server.on("/api/unlock", HTTP_POST, handleUnlock);
  server.on("/api/unlock", HTTP_GET, handleUnlock);
  server.on("/api/config", HTTP_POST, handleConfig);
  server.on("/api/config", HTTP_GET, handleConfig);
  server.onNotFound([] { server.send(404, "text/plain", "Not found"); });
  server.begin();

  setupOled();                                // boot animation on the OLED, if fitted

  buzzer(true); delay(80); buzzer(false);     // startup chirp
  Serial.printf("[READY] Radar UI at http://192.168.4.1/  (range %d cm, air %.0f C)\n", rangeCm, airTempC);
  phase = MOVE;
}

void loop() {
  server.handleClient();
  radarStep();
  updateBuzzer();

  static uint32_t tOled = 0;                  // OLED scope at ~8 frames/s
  if (oledPresent && millis() - tOled >= 120) { tOled = millis(); oledDraw(); }

  static int lastClients = -1;
  static uint32_t tc = 0;
  if (millis() - tc > 500) {
    tc = millis();
    int n = WiFi.softAPgetStationNum();
    if (n != lastClients) { Serial.printf("[STA ] Wi-Fi clients: %d\n", n); lastClients = n; }
  }
  yield();
}
