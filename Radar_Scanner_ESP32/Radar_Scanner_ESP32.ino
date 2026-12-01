/*
 * Radar_Scanner_ESP32.ino  -  SCANNING STATION of the two-station nRF24 radar
 * =========================================================================================
 * Board : ESP32 DevKit (ESP32-WROOM-32)
 * Role  : sweeps an HC-SR04 on an SG90 servo, tracks a locked target, sounds the buzzer, and
 *         streams every measurement to the BASE STATION (NodeMCU) over nRF24L01+.
 *         Wi-Fi is switched OFF here: the base station hosts the network and the radar UI.
 *
 * Why the ESP32 here: its LEDC unit generates the servo pulses in hardware, so they don't
 * wobble like the ESP8266's software PWM (the cause of the earlier servo jitter).
 *
 * WIRING (see RADAR_LINK_WIRING.md)
 *   Servo SG90      : orange -> D13 (GPIO13), red -> VIN (5 V), brown -> GND
 *   HC-SR04         : VCC -> VIN, GND -> GND, TRIG -> D26, ECHO -> 1k -> D27, 2k from D27 to GND
 *   Buzzer module   : VCC -> 3V3, I/O -> D25, GND -> GND           (beeps on LOW)
 *   nRF24L01+       : VCC -> 3V3 (NEVER 5 V), GND, CE -> D4, CSN -> D5,
 *                     SCK -> D18, MOSI -> D23, MISO -> D19, IRQ -> not connected
 *                     + 10 uF capacitor across VCC/GND right at the module
 *
 * nRF24 LINK (must match Radar_Base_NodeMCU)
 *   channel 108 (2.508 GHz, above Wi-Fi), 250 kbps, CRC16, dynamic payloads + ACK payloads
 *   scanner -> base "BASE1" : TelemetryPkt   (each measured 2-deg cell + 5/s heartbeat)
 *   base -> scanner (in ACK): CommandPkt     (1 = lock angle, 2 = unlock, 3 = settings)
 *
 * Serial 115200: [SONR] sensor status and [LINK] radio status every 3 s.
 * =========================================================================================
 */
#include <WiFi.h>
#include <SPI.h>
#include <RF24.h>

// ------------------------------- pins -------------------------------
#define PIN_SERVO   13
#define PIN_TRIG    26
#define PIN_ECHO    27
#define PIN_BUZZER  25
#define PIN_NRF_CE  4
#define PIN_NRF_CSN 5
#define BUZZER_ACTIVE_LOW true

// ------------------------------- radar settings -------------------------------
const int      MIN_ANGLE     = 16;     // keep the SG90 away from its end stops
const int      MAX_ANGLE     = 164;
const int      SERVO_MIN_US  = 500;    // SG90 pulse range for 0..180 deg
const int      SERVO_MAX_US  = 2400;
const uint32_t SERVO_FRAME_MS = 20;
const float    SCAN_DEG_PER_PING    = 1.0f;   // normal sweep: 2 pings per 2-deg cell
const float    PRECISE_DEG_PER_PING = 0.67f;  // precision / tracking: 3 pings per cell
const float    SEEK_SPEED_MULT      = 3.0f;   // glide faster toward a newly locked window
const int      GRID_DEG      = 2;
const int      TRACK_WINDOW  = 14;
const int      GATE_MM       = 400;
const uint32_t MIN_PING_GAP  = 55;
const uint32_t ECHO_TIMEOUT  = 70;
const uint32_t LOST_AFTER_MS = 3000;

int   rangeCm  = 300;     // changed by the base station
float airTempC = 28.0f;
bool  precise  = false;

// ------------------------------- nRF24 link -------------------------------
RF24 radio(PIN_NRF_CE, PIN_NRF_CSN, 2000000);   // 2 MHz SPI: reliable over jumper wires
const uint8_t ADDR_BASE[6] = "BASE1";
const uint8_t NRF_CHANNEL  = 108;

struct __attribute__((packed)) TelemetryPkt {
  uint8_t  type;        // 1 = telemetry
  uint8_t  seq;         // increments every packet (base uses it to count losses)
  uint8_t  angle;       // current servo angle
  uint8_t  cellAngle;   // angle of the cell just measured, 255 = heartbeat only
  int16_t  cellMm;      // its distance in mm, -1 = nothing in range
  uint8_t  mode;        // 0 scan, 1 track, 2 lost
  uint8_t  lockAngle;
  int16_t  lockMm;
  int8_t   dir;         // sweep direction
  uint8_t  echoRate;    // % of pings that returned an echo
  uint16_t rangeCm;
  int8_t   tempC;
  uint8_t  precise;
};
struct __attribute__((packed)) CommandPkt {
  uint8_t  cmd;         // 1 lock, 2 unlock, 3 settings
  uint8_t  angle;
  uint16_t rangeCm;
  int8_t   tempC;
  uint8_t  precise;
};

bool     nrfOk = false, linkUp = false;
uint8_t  txSeq = 0;
uint32_t lastTx = 0, lastAck = 0, txCount = 0, ackCount = 0, nrfResets = 0;

// ------------------------------- radar state -------------------------------
const int NPTS = 91;
int16_t  distMm[NPTS];
enum Mode : uint8_t { SCAN = 0, TRACK = 1, LOST = 2 };
Mode mode = SCAN;
const char* MODE_NAME[] = { "scan", "track", "lost" };

float    pos = 90.0f;
int      curAngle = 90, dir = 1;
int      lockAngle = 90, lockMm = -1;
uint32_t lastSeen = 0;
int      bestAngle = -1, bestMm = -1, bestScore = 1 << 30;

uint32_t lastFrame = 0, lastPing = 0;
bool     pingActive = false;
float    pingPos = 90.0f;
int      cell = -1;
int16_t  samples[3];
uint8_t  pingsDone = 0;

volatile uint32_t echoRise = 0, echoWidth = 0;
volatile bool     echoHigh = false, echoDone = false;
float    echoRatePct = 0;
int16_t  lastReadingMm = -1;

// ------------------------------- helpers -------------------------------
void IRAM_ATTR echoISR() {
  uint32_t t = micros();
  if (digitalRead(PIN_ECHO)) { echoRise = t; echoHigh = true; }
  else if (echoHigh)         { echoWidth = t - echoRise; echoHigh = false; echoDone = true; }
}

void buzzer(bool on) { digitalWrite(PIN_BUZZER, (on ^ BUZZER_ACTIVE_LOW) ? HIGH : LOW); }
int  clampAngle(int a) { a = constrain(a, MIN_ANGLE, MAX_ANGLE); return a - (a % GRID_DEG); }
float soundMmPerUs() { return (331.3f + 0.606f * airTempC) / 1000.0f; }
float degPerPing() { return (mode == SCAN && !precise) ? SCAN_DEG_PER_PING : PRECISE_DEG_PER_PING; }

// Hardware PWM servo: 50 Hz, 16-bit duty -> 0.3 us resolution, no software jitter.
void writeServo(float deg) {
  float us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0f;
  ledcWrite(PIN_SERVO, (uint32_t)(us * 65535.0f / 20000.0f + 0.5f));
}

// Majority vote of a cell's pings: median of 3, average of 2 that agree, previous sweep breaks ties.
int16_t combine(int16_t prevMm) {
  int16_t v[3]; int n = 0;
  for (int i = 0; i < pingsDone; i++) if (samples[i] > 0) v[n++] = samples[i];
  if (n == 0) return -1;
  if (n == 1) {
    if (pingsDone == 1) return v[0];
    return (prevMm > 0 && abs(v[0] - prevMm) < 150) ? v[0] : -1;
  }
  if (n == 2) {
    if (abs(v[0] - v[1]) <= 50) return (v[0] + v[1]) / 2;
    if (prevMm > 0) return abs(v[0] - prevMm) <= abs(v[1] - prevMm) ? v[0] : v[1];
    return min(v[0], v[1]);
  }
  if (v[0] > v[1]) std::swap(v[0], v[1]);
  if (v[1] > v[2]) std::swap(v[1], v[2]);
  if (v[0] > v[1]) std::swap(v[0], v[1]);
  return v[1];
}

// ------------------------------- target lock -------------------------------
void lockAt(int angle) {
  const int req = clampAngle(angle);
  int target = req, best = -1, bestDa = 99;
  for (int a = max(0, req - 6); a <= min(180, req + 6); a += GRID_DEG) {
    int d = distMm[a / 2];
    if (d > 0 && abs(a - req) < bestDa) { bestDa = abs(a - req); best = d; target = clampAngle(a); }
  }
  lockAngle = target; lockMm = best; lastSeen = millis();
  mode = TRACK;
  bestAngle = -1; bestScore = 1 << 30;
  Serial.printf("[LOCK] target at %d deg, %.1f cm\n", lockAngle, lockMm / 10.0f);
}

void unlock() { mode = SCAN; buzzer(false); Serial.println("[LOCK] released"); }

void endTrackingPass() {
  uint32_t now = millis();
  if (bestAngle >= 0) {
    lockAngle = clampAngle((lockAngle + bestAngle + 1) / 2);
    lockMm = bestMm; lastSeen = now;
    if (mode == LOST) Serial.printf("[LOCK] re-acquired at %d deg, %.1f cm\n", lockAngle, lockMm / 10.0f);
    mode = TRACK;
  } else if (mode == TRACK && now - lastSeen > LOST_AFTER_MS) {
    mode = LOST; Serial.println("[LOCK] target lost - searching window");
  } else if (mode == LOST && now - lastSeen > 3 * LOST_AFTER_MS) {
    lockMm = -1;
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
    score = mm * 2 + abs(a - lockAngle) * 10;
  }
  if (score < bestScore) { bestScore = score; bestAngle = a; bestMm = mm; }
}

// ------------------------------- nRF24 -------------------------------
void setupNrf() {
  nrfOk = radio.begin() && radio.isChipConnected();
  if (!nrfOk) { Serial.println("[NRF ] module NOT found - check 3V3, CE=D4, CSN=D5, SCK=D18, MOSI=D23, MISO=D19"); return; }
  radio.setChannel(NRF_CHANNEL);
  radio.setDataRate(RF24_250KBPS);      // best sensitivity = longest range
  radio.setPALevel(RF24_PA_MAX);        // 0 dBm on the plain nRF24L01+ (~11 mA)
  radio.setCRCLength(RF24_CRC_16);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.setRetries(3, 5);               // 1 ms x 5 retries
  radio.openWritingPipe(ADDR_BASE);
  radio.stopListening();
  Serial.printf("[NRF ] ready: %s, ch %u, 250 kbps, sending to 'BASE1'\n",
                radio.isPVariant() ? "nRF24L01+" : "nRF24L01", NRF_CHANNEL);
}

void handleCommand(const CommandPkt& c) {
  if (c.cmd == 1) lockAt(c.angle);
  else if (c.cmd == 2) unlock();
  else if (c.cmd == 3) {
    rangeCm  = constrain((int)c.rangeCm, 30, 400);
    airTempC = constrain((int)c.tempC, -10, 50);
    precise  = c.precise != 0;
    Serial.printf("[CONF] range %d cm, air %.0f C, precision %s\n", rangeCm, airTempC, precise ? "ON" : "OFF");
  }
}

// cellAngle 255 = heartbeat. Bounded time (~15 ms worst case) even with no base station:
// RF24 1.6.2's write() can loop forever when the radio stops answering, so it is not used.
void sendTelemetry(uint8_t cellAngle, int16_t cellMm) {
  if (!nrfOk) return;
  uint32_t now = millis();
  if (!linkUp && cellAngle != 255) return;              // base absent: heartbeats only
  TelemetryPkt p = { 1, txSeq++, (uint8_t)curAngle, cellAngle, cellMm, (uint8_t)mode,
                     (uint8_t)lockAngle, (int16_t)lockMm, (int8_t)dir, (uint8_t)(echoRatePct + 0.5f),
                     (uint16_t)rangeCm, (int8_t)airTempC, (uint8_t)precise };
  radio.flush_tx();
  bool queued = radio.writeFast(&p, sizeof(p)) && radio.txStandBy(10);
  bool txOk = false, txFail = false, rxReady = false;
  radio.whatHappened(txOk, txFail, rxReady);             // TX_DS = the base really ACKed it
  bool ok = queued && txOk;
  lastTx = now; txCount++;
  if (ok) {
    ackCount++; lastAck = now;
    while (radio.available()) {                            // command riding in the ACK payload
      CommandPkt c = {0, 0, 0, 0, 0};
      uint8_t len = radio.getDynamicPayloadSize();
      radio.read(&c, min<uint8_t>(len, sizeof(c)));
      handleCommand(c);
    }
  }
  bool was = linkUp;
  linkUp = lastAck && now - lastAck < 1500;
  if (linkUp != was) Serial.printf("[LINK] base station %s\n", linkUp ? "CONNECTED" : "LOST");
}

// ------------------------------- smooth servo motion -------------------------------
void updateServo(uint32_t now) {
  if (now - lastFrame < SERVO_FRAME_MS) return;
  uint32_t dt = now - lastFrame;
  lastFrame = now;
  if (dt > 100) dt = SERVO_FRAME_MS;
  float lo = MIN_ANGLE, hi = MAX_ANGLE;
  if (mode != SCAN) { lo = clampAngle(lockAngle - TRACK_WINDOW); hi = clampAngle(lockAngle + TRACK_WINDOW); }
  float speed = degPerPing() / MIN_PING_GAP;
  bool seeking = false;
  if (pos < lo - 0.5f)      { dir = 1;  seeking = true; }
  else if (pos > hi + 0.5f) { dir = -1; seeking = true; }
  if (seeking) speed *= SEEK_SPEED_MULT;
  pos += dir * speed * dt;
  if (!seeking) {
    if (pos >= hi)      { pos = hi; dir = -1; if (mode != SCAN) endTrackingPass(); }
    else if (pos <= lo) { pos = lo; dir = 1;  if (mode != SCAN) endTrackingPass(); }
  }
  writeServo(pos);
  curAngle = (int)(pos + 0.5f);
}

// ------------------------------- sonar -------------------------------
void finalizeCell() {
  if (cell < 0 || pingsDone == 0) return;
  int16_t v = combine(distMm[cell]);
  distMm[cell] = v;
  if (mode != SCAN) considerCandidate(cell * GRID_DEG, v);
  pingsDone = 0;
  sendTelemetry((uint8_t)(cell * GRID_DEG), v);
}

void finishPing(int16_t mm) {
  pingActive = false;
  echoRatePct = echoRatePct * 0.95f + (mm > 0 ? 5.0f : 0.0f);
  if (mm > 0) lastReadingMm = mm;
  int c = constrain((int)(pingPos / GRID_DEG + 0.5f), 0, NPTS - 1);
  if (c != cell) { finalizeCell(); cell = c; }
  if (pingsDone == 3) { samples[0] = samples[1]; samples[1] = samples[2]; pingsDone = 2; }
  samples[pingsDone++] = mm;
}

void sonarStep(uint32_t now) {
  if (echoHigh && now - lastPing > 120) echoHigh = false;
  if (!pingActive) {
    if (now - lastPing >= MIN_PING_GAP && !echoHigh) {
      echoDone = false;
      digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
      lastPing = now; pingPos = pos; pingActive = true;
    }
  } else if (echoDone) {
    uint32_t w = echoWidth;
    float mm = w * soundMmPerUs() / 2.0f;
    bool ok = w < 30000UL && mm >= 20 && mm <= rangeCm * 10;
    finishPing(ok ? (int16_t)(mm + 0.5f) : -1);
  } else if (now - lastPing > ECHO_TIMEOUT) {
    finishPing(-1);
  }
}

// ------------------------------- buzzer -------------------------------
void updateBuzzer() {
  static uint32_t cycle = 0;
  uint32_t now = millis();
  if (mode == SCAN) { buzzer(false); return; }
  uint32_t period, onMs = 40;
  if (mode == LOST) { period = 1500; onMs = 70; }
  else if (lockMm > 0 && lockMm < 150) { buzzer(true); return; }
  else period = lockMm > 0 ? map(constrain(lockMm, 150, rangeCm * 10), 150, rangeCm * 10, 120, 900) : 600;
  if (now - cycle >= period) cycle = now;
  buzzer(now - cycle < onMs);
}

// ------------------------------- setup / loop -------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Radar SCANNING STATION (ESP32) booting ===");

  WiFi.mode(WIFI_OFF);                       // the base station owns the Wi-Fi network

  buzzer(false); pinMode(PIN_BUZZER, OUTPUT); buzzer(false);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoISR, CHANGE);
  for (int i = 0; i < NPTS; i++) distMm[i] = -1;

  ledcAttach(PIN_SERVO, 50, 16);              // hardware PWM: 50 Hz, 16-bit
  writeServo(pos);

  setupNrf();

  buzzer(true); delay(80); buzzer(false);
  lastFrame = millis();
  Serial.println("[READY] scanning");
}

void loop() {
  uint32_t now = millis();
  updateServo(now);
  sonarStep(now);
  updateBuzzer();

  if (nrfOk && now - lastTx > (linkUp ? 200UL : 500UL)) sendTelemetry(255, -1);   // heartbeat

  // Radio health: a supply dip resets the nRF24 to its defaults (channel 2) - restore it.
  static uint32_t tHealth = 0;
  if (nrfOk && now - tHealth > 2000) {
    tHealth = now;
    if (radio.getChannel() != NRF_CHANNEL) { nrfResets++; Serial.printf("[NRF ] module reset #%lu (supply dip) - restoring\n", nrfResets); setupNrf(); }
  }

  static uint32_t tLog = 0;
  if (now - tLog > 3000) {
    tLog = now;
    char last[16];
    if (lastReadingMm < 0) strcpy(last, "none"); else snprintf(last, sizeof(last), "%.1f cm", lastReadingMm / 10.0f);
    Serial.printf("[SONR] angle %3d  echo rate %3d%%  last %s  raw pulse %lu us  mode %s\n",
                  curAngle, (int)(echoRatePct + 0.5f), last, (unsigned long)echoWidth, MODE_NAME[mode]);
    Serial.printf("[LINK] %s  sent %lu  acked %lu  nRF resets %lu\n",
                  !nrfOk ? "NO RADIO" : linkUp ? "UP" : "searching for base", txCount, ackCount, nrfResets);
  }
}
