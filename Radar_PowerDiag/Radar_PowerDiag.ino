/*
 * Radar_PowerDiag.ino - find what makes the nRF24 module brown out.
 * Four 10-second phases; in each, the nRF24 config register is checked every 100 ms and
 * every reset (fall back to power-on defaults) is counted.
 *   A: idle (nothing moving, no TX)        B: servo sweeping only
 *   C: nRF24 transmitting only (PA LOW)    D: servo + transmitting (like the radar)
 */
#include <ESP8266WiFi.h>
#include <Servo.h>
#include <SPI.h>
#include <RF24.h>

Servo servo;
RF24 radio(2, 15, 2000000);
const uint8_t ADDR[6] = "BASE1";

void cfg() {
  radio.begin();
  radio.setChannel(108); radio.setDataRate(RF24_250KBPS); radio.setPALevel(RF24_PA_LOW);
  radio.enableDynamicPayloads(); radio.enableAckPayload(); radio.setRetries(3, 3);
  radio.openWritingPipe(ADDR); radio.stopListening();
}

void phase(const char* name, bool moveServo, bool tx) {
  Serial.printf("\n[PHASE] %s ...\n", name);
  if (moveServo) servo.attach(5, 500, 2400); else servo.detach();
  int resets = 0, a = 10, d = 2, sends = 0;
  uint32_t t0 = millis(), tStep = 0, tTx = 0, tChk = 0;
  while (millis() - t0 < 10000) {
    uint32_t now = millis();
    if (moveServo && now - tStep >= 50) { tStep = now; a += d; if (a >= 170 || a <= 10) d = -d; servo.write(a); }
    if (tx && now - tTx >= 100) {
      tTx = now; uint8_t p[12] = {1}; radio.flush_tx();
      radio.writeFast(p, sizeof p); radio.txStandBy(8);
      bool o, f, r; radio.whatHappened(o, f, r); sends++;
    }
    if (now - tChk >= 100) { tChk = now; if (radio.getChannel() != 108) { resets++; cfg(); } }
    yield();
  }
  Serial.printf("[RESULT] %-32s nRF24 resets: %d   (packets sent: %d)\n", name, resets, sends);
}

void setup() {
  Serial.begin(74880); delay(300);
  Serial.println(F("\n=== nRF24 power diagnostic ==="));
  digitalWrite(16, HIGH); pinMode(16, OUTPUT);       // buzzer off
  WiFi.mode(WIFI_AP); WiFi.softAP("My_Custom_Network", "Password123", 1);
  cfg();
  Serial.printf("nRF24 connected: %d\n", radio.isChipConnected());
  phase("A idle", false, false);
  phase("B servo only", true, false);
  phase("C nRF24 TX only (PA LOW)", false, true);
  phase("D servo + nRF24 TX", true, true);
  servo.detach();
  Serial.println(F("\n=== done ==="));
}

void loop() { delay(1000); }
