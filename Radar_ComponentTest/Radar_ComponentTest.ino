/*
 * Radar_ComponentTest.ino  -  test each radar component on a NodeMCU (ESP8266 / ESP-12E)
 * ==================================================================
 * WIRING (see also WIRING.md)
 *   Servo SG90 ......... signal (orange) -> D1 (GPIO5)   red -> 5V rail   brown -> GND
 *   HC-SR04 TRIG ....... D3 (GPIO0)
 *   HC-SR04 ECHO ....... D2 (GPIO4) directly - ONLY when the HC-SR04 VCC is on 3V3
 *                        (on 5 V the ECHO pulse is 5 V and needs a 1k/2k divider)
 *   HC-SR04 VCC/GND .... 3V3 / GND   (no-resistor build)
 *   Active buzzer module (VCC / I/O / GND):
 *                        VCC -> 3V3 (NOT VIN),  I/O -> D0 (GPIO16),  GND -> GND
 *                        Most modules beep when I/O is LOW (PNP driver). If yours beeps
 *                        constantly and goes quiet during the test, send "buzzinv".
 *   nRF24 base adapter . VCC -> 5V rail (NOT 3V3), GND -> GND
 *                        CE -> D4 (GPIO2)   CSN -> D8 (GPIO15)
 *                        SCK -> D5 (GPIO14) MISO -> D6 (GPIO12) MOSI -> D7 (GPIO13)
 *                        IRQ -> not connected
 *   5V rail ............ NodeMCU VIN (USB 5 V)   GND rail ... NodeMCU GND
 *
 * SERIAL COMMANDS (74880 baud, newline terminated)
 *   all          run every automatic test
 *   sonar        10 distance readings
 *   servo <deg>  move servo to 0..180
 *   sweep        servo 0 -> 180 -> 0
 *   buzz         play a 3-tone test
 *   nrf          nRF24 SPI check + register dump
 *   scan         nRF24 2.4 GHz channel scan (proves the receiver works)
 *   radar        one 0..180 sweep printing angle,distance
 *   wifi on|off  start/stop the test AP (gives the scanner a known signal)
 * ==================================================================
 */
#include <ESP8266WiFi.h>
#include <Servo.h>
#include <SPI.h>
#include <RF24.h>

#define PIN_SERVO   5    // D1
#define PIN_TRIG    0    // D3
#define PIN_ECHO    4    // D2
#define PIN_BUZZER  16   // D0
#define PIN_NRF_CE  2    // D4
#define PIN_NRF_CSN 15   // D8

Servo servo;
RF24 radio(PIN_NRF_CE, PIN_NRF_CSN);
bool nrfOk = false;

// ---------------- helpers ----------------
float readCm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000UL);   // ~5 m timeout
  return us ? us * 0.0343f / 2.0f : -1.0f;
}

void result(const char* name, bool ok, const String& detail) {
  Serial.printf("[%s] %-8s %s\n", ok ? "PASS" : "FAIL", name, detail.c_str());
}

// ---------------- tests ----------------
bool testSonar() {
  Serial.println(F("--- HC-SR04: 10 readings (point it at a wall / your hand) ---"));
  int good = 0; float minV = 1e9, maxV = 0;
  for (int i = 0; i < 10; i++) {
    float d = readCm();
    if (d > 0) { good++; minV = min(minV, d); maxV = max(maxV, d); Serial.printf("  #%d  %.1f cm\n", i + 1, d); }
    else Serial.printf("  #%d  no echo\n", i + 1);
    delay(60);
  }
  bool ok = good >= 7;
  result("SONAR", ok, ok ? String(good) + "/10 echoes, " + String(minV, 1) + "-" + String(maxV, 1) + " cm"
                         : String(good) + "/10 echoes - check VCC, TRIG=D3, ECHO=D2 (some HC-SR04s need 5 V, see WIRING.md)");
  return ok;
}

// Watch the raw ECHO pin: tells "sensor silent" apart from "pulse too long" or "pin stuck".
void sonarDiag() {
  Serial.println(F("--- HC-SR04 raw ECHO diagnostics ---"));
  Serial.printf("  ECHO idle level before trigger: %d (expect 0)\n", digitalRead(PIN_ECHO));
  for (int i = 1; i <= 5; i++) {
    digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    unsigned long t0 = micros(), rise = 0, fall = 0;
    while (micros() - t0 < 100000UL) {                 // watch for 100 ms
      int v = digitalRead(PIN_ECHO);
      if (!rise && v) rise = micros();
      else if (rise && !v) { fall = micros(); break; }
    }
    if (!rise)      Serial.printf("  #%d ECHO never went HIGH\n", i);
    else if (!fall) Serial.printf("  #%d ECHO went HIGH after %lu us and stayed HIGH\n", i, rise - t0);
    else            Serial.printf("  #%d ECHO pulse %lu us after %lu us  (= %.1f cm)\n", i, fall - rise, rise - t0, (fall - rise) * 0.0343f / 2);
    delay(80);
  }
}

// Sit on one channel and sample the Received Power Detector (> -64 dBm) for 'ms'.
uint32_t dwell(uint8_t ch, uint32_t ms) {
  radio.setChannel(ch);
  radio.startListening();
  delayMicroseconds(200);
  uint32_t hits = 0, n = 0;
  unsigned long t = millis();
  while (millis() - t < ms) {
    if (radio.testRPD()) hits++;
    delayMicroseconds(100);
    if ((++n & 63) == 0) yield();
  }
  radio.stopListening();
  return hits;
}

bool rxTest() {
  if (!nrfOk && !testNrf()) return false;
  Serial.println(F("--- nRF24 receiver: 1.5 s on Wi-Fi ch1 (nRF ch 12) vs quiet ch 115 ---"));
  radio.setAutoAck(false);
  uint32_t wifi = dwell(12, 1500), quiet = dwell(115, 1500);
  radio.setAutoAck(true); radio.setChannel(108);
  Serial.printf("  ch 12 (2412 MHz, Wi-Fi ch1): %lu hits\n  ch 115 (2515 MHz, control) : %lu hits\n", wifi, quiet);
  bool ok = wifi > 0 && wifi > quiet;
  result("NRF-RX", ok, ok ? "receiver detects the Wi-Fi signal on channel 1"
                          : "no signal detected - check antenna, 'wifi on', or try near a busy router");
  return ok;
}

void servoTo(int deg) {
  deg = constrain(deg, 0, 180);
  servo.write(deg);
  Serial.printf("  servo -> %d deg\n", deg);
}

bool testServo() {
  Serial.println(F("--- Servo: sweep 0 -> 180 -> 90 (watch it move) ---"));
  for (int a = 0; a <= 180; a += 5) { servo.write(a); delay(25); }
  for (int a = 180; a >= 90; a -= 5) { servo.write(a); delay(25); }
  result("SERVO", true, "commands sent - confirm it moved smoothly without the board resetting");
  return true;
}

// Active buzzer module: most beep on LOW (PNP driver); "buzzinv" flips it for HIGH-trigger modules.
bool buzzerActiveLow = true;
void buzzerOn()  { digitalWrite(PIN_BUZZER, buzzerActiveLow ? LOW : HIGH); }
void buzzerOff() { digitalWrite(PIN_BUZZER, buzzerActiveLow ? HIGH : LOW); }
void beep(int ms) { buzzerOn(); delay(ms); buzzerOff(); }

bool testBuzzer() {
  Serial.println(F("--- Active buzzer: short, short, long ---"));
  beep(120); delay(150); beep(120); delay(150); beep(500);
  result("BUZZER", true, "pattern sent - confirm you heard beep, beep, beeeep");
  return true;
}

bool testNrf() {
  Serial.println(F("--- nRF24L01+PA+LNA: SPI link ---"));
  nrfOk = radio.begin() && radio.isChipConnected();
  if (!nrfOk) {
    result("NRF24", false, "no SPI response - check VCC=5V on adapter, CE=D4, CSN=D8, SCK=D5, MISO=D6, MOSI=D7");
    return false;
  }
  radio.setPALevel(RF24_PA_LOW);         // PA+LNA modules saturate at close range on MAX
  radio.setDataRate(RF24_250KBPS);       // longest range
  radio.setChannel(108);                 // 2.508 GHz, above Wi-Fi
  result("NRF24", true, String("chip found, ") + (radio.isPVariant() ? "nRF24L01+ (P variant)" : "non-P variant"));
  radio.printPrettyDetails();
  return true;
}

// Listen on every channel; 'hits' means energy above -64 dBm was seen there.
bool testScan() {
  if (!nrfOk && !testNrf()) return false;
  Serial.println(F("--- nRF24 channel scan (Wi-Fi ch1 = nRF ch 1..23) ---"));
  const int CH = 126, SWEEPS = 40;
  uint8_t hits[CH] = {0};
  radio.setAutoAck(false);
  radio.stopListening();
  for (int s = 0; s < SWEEPS; s++)
    for (int c = 0; c < CH; c++) {
      radio.setChannel(c);
      radio.startListening(); delayMicroseconds(170);
      radio.stopListening();
      if (radio.testRPD()) hits[c]++;
      yield();
    }
  radio.setAutoAck(true);
  radio.setChannel(108);
  // Print as a bar graph in 6-channel bins
  int wifiBand = 0, other = 0;
  for (int c = 0; c < CH; c += 6) {
    int sum = 0; for (int k = c; k < c + 6 && k < CH; k++) sum += hits[k];
    if (c <= 18) wifiBand += sum; else other += sum;
    Serial.printf("  ch %3d-%3d (%4d MHz) |", c, min(c + 5, CH - 1), 2400 + c);
    for (int b = 0; b < min(sum, 50); b++) Serial.print('#');
    Serial.printf(" %d\n", sum);
  }
  bool ok = wifiBand > 0;
  result("NRF-RX", ok, ok ? "receiver sees activity in the Wi-Fi ch1 band (" + String(wifiBand) + " hits)"
                          : "no RF energy seen - turn 'wifi on' and rescan, check antenna is screwed on");
  return ok;
}

void radarSweep() {
  Serial.println(F("--- radar sweep: angle,distance_cm ---"));
  for (int a = 0; a <= 180; a += 3) {
    servo.write(a); delay(40);
    float d = readCm();
    Serial.printf("%d,%.1f\n", a, d);
  }
  servo.write(90);
}

void runAll() {
  Serial.println(F("\n========== AUTOMATIC COMPONENT TEST =========="));
  bool s = testSonar(), n = testNrf(), r = n ? testScan() : false;
  testServo(); testBuzzer();
  Serial.println(F("================== SUMMARY ==================="));
  Serial.printf("  HC-SR04 ultrasonic : %s\n", s ? "PASS" : "FAIL");
  Serial.printf("  nRF24 SPI link     : %s\n", n ? "PASS" : "FAIL");
  Serial.printf("  nRF24 receiver     : %s\n", r ? "PASS" : n ? "FAIL" : "skipped");
  Serial.println(F("  Servo              : check visually"));
  Serial.println(F("  Buzzer             : check by ear"));
  Serial.println(F("=============================================="));
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(74880);
  delay(300);
  Serial.println(F("\n=== Radar component tester (NodeMCU ESP8266) ==="));
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_BUZZER, HIGH); pinMode(PIN_BUZZER, OUTPUT);   // silent first, then drive
  servo.attach(PIN_SERVO, 500, 2400);   // SG90 pulse range
  servo.write(90);

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAP("My_Custom_Network", "Password123", 1);   // known signal on Wi-Fi ch 1 for the scan test

  delay(500);
  runAll();
  Serial.println(F("Type a command: all | sonar | servo <deg> | sweep | buzz | nrf | scan | radar | wifi on|off"));
}

void loop() {
  if (!Serial.available()) { delay(5); return; }
  String cmd = Serial.readStringUntil('\n'); cmd.trim(); cmd.toLowerCase();
  if (!cmd.length()) return;
  Serial.printf("> %s\n", cmd.c_str());
  if      (cmd == "all")   runAll();
  else if (cmd == "sonar") testSonar();
  else if (cmd.startsWith("servo ")) servoTo(cmd.substring(6).toInt());
  else if (cmd == "sweep") testServo();
  else if (cmd == "buzz")  testBuzzer();
  else if (cmd == "buzzinv") {
    buzzerActiveLow = !buzzerActiveLow; buzzerOff();
    Serial.printf("  buzzer now beeps on %s - testing\n", buzzerActiveLow ? "LOW" : "HIGH");
    testBuzzer();
  }
  else if (cmd == "nrf")   testNrf();
  else if (cmd == "scan")  testScan();
  else if (cmd == "rxtest") rxTest();
  else if (cmd == "sonardiag") sonarDiag();
  else if (cmd == "radar") radarSweep();
  else if (cmd == "wifi on")  { WiFi.mode(WIFI_AP); WiFi.softAP("My_Custom_Network", "Password123", 1); Serial.println(F("  AP on (ch 1)")); }
  else if (cmd == "wifi off") { WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); Serial.println(F("  AP off")); }
  else Serial.println(F("  unknown command"));
}
