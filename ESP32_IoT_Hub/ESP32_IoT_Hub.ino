/*
 * ESP32_IoT_Hub.ino  -  "Build Your Own Network" IoT hub
 * ==================================================================
 * The ESP32 runs its own Wi-Fi network and acts as an IoT gateway:
 *
 *   Wi-Fi AP + DHCP  : SSID "My_Custom_Network", WPA2, 192.168.4.1/24, ch 1
 *   HTTP server      : port 80 - live dashboard + REST API
 *   Sensors          : touch pad + BOOT button (built in, no wiring)
 *                      DHT11/DHT22, HC-SR04, LDR, PIR (optional, see PINOUT)
 *   Display          : SSD1306 OLED or 16x2 I2C LCD, auto-detected at boot
 *   Actuators        : onboard LED, external LED - controlled from any client
 *   IoT nodes        : any device can POST readings to /api/node
 *
 * REST API
 *   GET  /api/status                      all hub data as JSON
 *   POST /api/led?pin=onboard|external&state=on|off|toggle
 *   POST /api/node?id=<node>&key=<name>&value=<reading>   (GET also accepted)
 *
 * PINOUT (ESP32 DevKit V1)                      wire only what you have
 *   Onboard LED ........ GPIO 2   (built in)
 *   External LED ....... GPIO 23  -> 220 ohm -> LED -> GND
 *   Touch pad .......... GPIO 4   (T0) - touch the pin / a jumper wire
 *   BOOT button ........ GPIO 0   (built in)
 *   DHT11/DHT22 DATA ... GPIO 27  (VCC 3V3, GND)
 *   HC-SR04 TRIG ....... GPIO 5   (VCC 5V/VIN, GND)
 *   HC-SR04 ECHO ....... GPIO 18  !! via divider 1k (series) + 2k (to GND): ECHO is 5 V
 *   LDR ................ GPIO 34  3V3 -> LDR -> GPIO34 -> 10k -> GND
 *   PIR OUT ............ GPIO 26  (VCC 5V/VIN, GND)
 *   OLED / LCD SDA ..... GPIO 21
 *   OLED / LCD SCL ..... GPIO 22  (OLED VCC 3V3, LCD VCC 5V/VIN)
 * ==================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <DHT.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LiquidCrystal_I2C.h>
#include "esp_wifi.h"
#include "esp_netif.h"

// ======================= USER CONFIG =======================
static const char* AP_SSID     = "My_Custom_Network";
static const char* AP_PASS     = "Password123";
static const int   AP_CHANNEL  = 1;
static const int   AP_MAX_CONN = 8;

#define DHT_TYPE   DHT11       // change to DHT22 if you have the white one
#define HAS_LDR    false       // set true once an LDR divider is wired to GPIO 34
#define HAS_PIR    false       // set true once a PIR sensor is wired to GPIO 26
// DHT, HC-SR04 and the display are detected automatically.

// ======================= PINS ==============================
#define PIN_LED_ONBOARD  2
#define PIN_LED_EXTERNAL 23
#define PIN_TOUCH        T0      // GPIO 4
#define PIN_BUTTON       0
#define PIN_DHT          27
#define PIN_TRIG         5
#define PIN_ECHO         18
#define PIN_LDR          34
#define PIN_PIR          26
#define PIN_SDA          21
#define PIN_SCL          22

static const IPAddress AP_IP(192, 168, 4, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

// ======================= STATE =============================
WebServer server(80);
DHT dht(PIN_DHT, DHT_TYPE);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
LiquidCrystal_I2C* lcd = nullptr;

enum DisplayType { DISP_NONE, DISP_OLED, DISP_LCD };
DisplayType dispType = DISP_NONE;
uint8_t dispAddr = 0;

struct Readings {
  bool  dhtOk = false;  float tempC = NAN, hum = NAN;
  bool  distOk = false; float distCm = NAN;
  int   ldrRaw = 0;     int lightPct = 0;
  bool  motion = false;
  int   touchRaw = 0;   bool touched = false;
  bool  button = false;
} rd;

bool ledOnboard = false, ledExternal = false;
int  touchBaseline = 0;
int  lastClients = -1;

// IoT nodes that report to the hub over HTTP
struct NodeEntry { char id[17]; char key[17]; char value[17]; uint32_t ip; unsigned long seen; bool used; };
static const int MAX_NODES = 12;
NodeEntry nodes[MAX_NODES];

// ======================= HELPERS ===========================
// Keep only safe characters (prevents JSON/HTML injection from nodes).
void sanitize(const String& in, char* out, size_t cap) {
  size_t j = 0;
  for (size_t i = 0; i < in.length() && j < cap - 1; i++) {
    char c = in[i];
    if (isalnum((unsigned char)c) || c == '.' || c == '-' || c == '_') out[j++] = c;
  }
  out[j] = '\0';
}

String jsonNum(float v, int dec = 1) { return isnan(v) ? String("null") : String(v, dec); }

void setLed(int pin, bool& state, bool on) { state = on; digitalWrite(pin, on ? HIGH : LOW); }

void blinkOnboard(int times) {
  for (int i = 0; i < times; i++) { digitalWrite(PIN_LED_ONBOARD, HIGH); delay(60); digitalWrite(PIN_LED_ONBOARD, LOW); delay(60); }
  digitalWrite(PIN_LED_ONBOARD, ledOnboard ? HIGH : LOW);
}

bool i2cPresent(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }

// ======================= SENSORS ===========================
void readFastSensors() {
  int t = touchRead(PIN_TOUCH);
  rd.touchRaw = t;
  rd.touched  = touchBaseline > 0 && t < (touchBaseline * 6) / 10;
  rd.button   = digitalRead(PIN_BUTTON) == LOW;
  rd.motion   = HAS_PIR ? digitalRead(PIN_PIR) == HIGH : false;
  if (HAS_LDR) {
    rd.ldrRaw   = analogRead(PIN_LDR);                 // 0..4095
    rd.lightPct = map(rd.ldrRaw, 0, 4095, 0, 100);
  }
}

void readSlowSensors() {
  float t = dht.readTemperature(), h = dht.readHumidity();
  rd.dhtOk = !isnan(t) && !isnan(h);
  rd.tempC = t; rd.hum = h;

  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000UL);  // 25 ms ~ 4 m max
  rd.distOk = us > 0;
  rd.distCm = rd.distOk ? us * 0.0343f / 2.0f : NAN;
}

// ======================= DISPLAY ===========================
void detectDisplay() {
  Wire.begin(PIN_SDA, PIN_SCL);
  for (uint8_t a : { 0x3C, 0x3D }) if (i2cPresent(a)) { dispType = DISP_OLED; dispAddr = a; break; }
  if (dispType == DISP_NONE)
    for (uint8_t a : { 0x27, 0x3F }) if (i2cPresent(a)) { dispType = DISP_LCD; dispAddr = a; break; }

  if (dispType == DISP_OLED && !oled.begin(SSD1306_SWITCHCAPVCC, dispAddr)) dispType = DISP_NONE;
  if (dispType == DISP_LCD) { lcd = new LiquidCrystal_I2C(dispAddr, 16, 2); lcd->init(); lcd->backlight(); }

  Serial.printf("[DISP] %s (0x%02X)\n",
    dispType == DISP_OLED ? "SSD1306 OLED" : dispType == DISP_LCD ? "16x2 I2C LCD" : "none found", dispAddr);
}

void updateDisplay() {
  int clients = WiFi.softAPgetStationNum();
  if (dispType == DISP_OLED) {
    oled.clearDisplay();
    oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 0);
    oled.println(AP_SSID);
    oled.printf("IP %s\n", WiFi.softAPIP().toString().c_str());
    oled.printf("Clients: %d\n", clients);
    oled.drawLine(0, 26, 127, 26, SSD1306_WHITE);
    oled.setCursor(0, 30);
    if (rd.dhtOk) oled.printf("T %.1fC  H %.0f%%\n", rd.tempC, rd.hum); else oled.println("DHT: --");
    if (rd.distOk) oled.printf("Dist %.1f cm\n", rd.distCm); else oled.println("Dist: --");
    oled.printf("Touch:%s LED:%s\n", rd.touched ? "Y" : "N", ledExternal ? "ON" : "off");
    if (HAS_LDR || HAS_PIR) oled.printf("Light %d%% PIR %s", rd.lightPct, rd.motion ? "MOVE" : "-");
    oled.display();
  } else if (dispType == DISP_LCD) {
    static uint8_t page = 0; page = (page + 1) % 3;   // rotate pages every call
    char l1[17], l2[17];
    if (page == 0) { snprintf(l1, 17, "Clients: %d", clients); snprintf(l2, 17, "192.168.4.1"); }
    else if (page == 1) {
      if (rd.dhtOk) { snprintf(l1, 17, "Temp %.1f C", rd.tempC); snprintf(l2, 17, "Hum  %.0f %%", rd.hum); }
      else          { snprintf(l1, 17, "DHT sensor"); snprintf(l2, 17, "not connected"); }
    } else {
      if (rd.distOk) snprintf(l1, 17, "Dist %.1f cm", rd.distCm); else snprintf(l1, 17, "Dist: --");
      snprintf(l2, 17, "Touch:%s LED:%s", rd.touched ? "Y" : "N", ledExternal ? "ON" : "--");
    }
    lcd->clear(); lcd->setCursor(0, 0); lcd->print(l1); lcd->setCursor(0, 1); lcd->print(l2);
  }
}

// ======================= DASHBOARD HTML ====================
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 IoT Hub</title>
<style>
:root{--bg:#0f172a;--card:#1e293b;--line:#334155;--fg:#e2e8f0;--mut:#94a3b8;--ok:#22c55e;--bad:#ef4444;--acc:#38bdf8;--warn:#f59e0b}
*{box-sizing:border-box}body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--fg);padding:16px}
.wrap{max-width:960px;margin:0 auto}h1{font-size:1.4rem;margin:0}h2{font-size:.85rem;color:var(--mut);text-transform:uppercase;letter-spacing:.08em;margin:22px 0 10px}
.sub{color:var(--mut);font-size:.85rem;margin:4px 0 0}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:10px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px}
.lbl{color:var(--mut);font-size:.72rem;text-transform:uppercase;letter-spacing:.06em}
.val{font-size:1.35rem;font-weight:600;margin-top:6px}.big{font-size:2.2rem;color:var(--acc)}
.na{color:var(--mut);font-size:.95rem;font-weight:400}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px;background:var(--bad)}.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
button{background:#334155;color:var(--fg);border:1px solid #475569;border-radius:8px;padding:8px 14px;font-size:.9rem;cursor:pointer;margin-top:8px}
button.active{background:var(--warn);color:#111;border-color:var(--warn)}
table{width:100%;border-collapse:collapse;background:var(--card);border:1px solid var(--line);border-radius:12px;overflow:hidden;font-size:.85rem}
th,td{padding:8px 10px;text-align:left;border-bottom:1px solid var(--line)}th{color:var(--mut);font-weight:500;font-size:.72rem;text-transform:uppercase}
td.empty{color:var(--mut);text-align:center}code{background:#0b1220;padding:2px 6px;border-radius:4px;font-size:.8rem}
</style></head><body><div class="wrap">
<h1>&#127760; ESP32 IoT Hub</h1>
<p class="sub"><span id="dot" class="dot"></span><span id="st">Connecting&hellip;</span> &middot; <span id="ssid"></span> &middot; 192.168.4.1</p>

<h2>Network</h2>
<div class="grid">
 <div class="card"><div class="lbl">Connected clients</div><div class="val big" id="clients">&ndash;</div></div>
 <div class="card"><div class="lbl">Channel</div><div class="val" id="ch">&ndash;</div></div>
 <div class="card"><div class="lbl">Uptime</div><div class="val" id="up">&ndash;</div></div>
 <div class="card"><div class="lbl">Free heap</div><div class="val" id="heap">&ndash;</div></div>
 <div class="card"><div class="lbl">Display</div><div class="val" id="disp">&ndash;</div></div>
</div>

<h2>Sensors</h2>
<div class="grid">
 <div class="card"><div class="lbl">Temperature</div><div class="val" id="temp">&ndash;</div></div>
 <div class="card"><div class="lbl">Humidity</div><div class="val" id="hum">&ndash;</div></div>
 <div class="card"><div class="lbl">Distance</div><div class="val" id="dist">&ndash;</div></div>
 <div class="card"><div class="lbl">Light</div><div class="val" id="light">&ndash;</div></div>
 <div class="card"><div class="lbl">Motion (PIR)</div><div class="val" id="pir">&ndash;</div></div>
 <div class="card"><div class="lbl">Touch pad (GPIO4)</div><div class="val" id="touch">&ndash;</div></div>
 <div class="card"><div class="lbl">BOOT button</div><div class="val" id="btn">&ndash;</div></div>
</div>

<h2>Actuators</h2>
<div class="grid">
 <div class="card"><div class="lbl">Onboard LED (GPIO2)</div><div class="val" id="l_onboard">&ndash;</div><button id="b_onboard" onclick="led('onboard')">Toggle</button></div>
 <div class="card"><div class="lbl">External LED (GPIO23)</div><div class="val" id="l_external">&ndash;</div><button id="b_external" onclick="led('external')">Toggle</button></div>
</div>

<h2>Devices on this network</h2>
<table><thead><tr><th>#</th><th>MAC address</th><th>IP address</th><th>Signal</th></tr></thead><tbody id="sta"></tbody></table>

<h2>IoT nodes reporting to the hub</h2>
<table><thead><tr><th>Node</th><th>Reading</th><th>Value</th><th>From IP</th><th>Last seen</th></tr></thead><tbody id="nodes"></tbody></table>
<p class="sub">Send a reading from any device: <code>http://192.168.4.1/api/node?id=phone&amp;key=temp&amp;value=25.3</code></p>
</div>
<script>
const $=id=>document.getElementById(id);
const na=t=>'<span class="na">'+t+'</span>';
function fmt(s){const h=Math.floor(s/3600),m=Math.floor(s%3600/60),x=s%60;return h+'h '+String(m).padStart(2,'0')+'m '+String(x).padStart(2,'0')+'s';}
function bars(r){return r>=-55?'&#9679;&#9679;&#9679;&#9679;':r>=-65?'&#9679;&#9679;&#9679;&#9675;':r>=-75?'&#9679;&#9679;&#9675;&#9675;':'&#9679;&#9675;&#9675;&#9675;';}
async function led(pin){await fetch('/api/led?pin='+pin+'&state=toggle',{method:'POST'});tick();}
async function tick(){
 try{
  const j=await (await fetch('/api/status',{cache:'no-store'})).json(), s=j.sensors;
  $('st').textContent='Online';$('dot').className='dot on';$('ssid').textContent=j.net.ssid;
  $('clients').textContent=j.net.clients;$('ch').textContent=j.net.channel+' (2.4 GHz)';
  $('up').textContent=fmt(j.net.uptime);$('heap').textContent=(j.net.heap/1024).toFixed(0)+' KB';
  $('disp').innerHTML=j.display==='none'?na('not connected'):j.display;
  $('temp').innerHTML=s.dht.ok?s.dht.t.toFixed(1)+' &deg;C':na('DHT not connected');
  $('hum').innerHTML=s.dht.ok?s.dht.h.toFixed(0)+' %':na('DHT not connected');
  $('dist').innerHTML=s.dist.ok?s.dist.cm.toFixed(1)+' cm':na('HC-SR04 not connected');
  $('light').innerHTML=s.ldr.en?s.ldr.pct+' %':na('LDR disabled');
  $('pir').innerHTML=s.pir.en?(s.pir.motion?'&#128992; Motion':'No motion'):na('PIR disabled');
  $('touch').innerHTML=(s.touch.touched?'&#9995; Touched':'Not touched')+' <span class="na">('+s.touch.raw+')</span>';
  $('btn').textContent=s.button?'Pressed':'Released';
  for(const p of ['onboard','external']){const on=j.led[p];$('l_'+p).textContent=on?'ON':'OFF';$('b_'+p).className=on?'active':'';}
  $('sta').innerHTML=j.stations.length?j.stations.map((c,i)=>'<tr><td>'+(i+1)+'</td><td>'+c.mac+'</td><td>'+c.ip+'</td><td>'+bars(c.rssi)+' '+c.rssi+' dBm</td></tr>').join(''):'<tr><td colspan="4" class="empty">No devices</td></tr>';
  $('nodes').innerHTML=j.nodes.length?j.nodes.map(n=>'<tr><td>'+n.id+'</td><td>'+n.key+'</td><td>'+n.value+'</td><td>'+n.ip+'</td><td>'+n.age+' s ago</td></tr>').join(''):'<tr><td colspan="5" class="empty">No nodes have reported yet</td></tr>';
 }catch(e){$('st').textContent='Offline';$('dot').className='dot';}
}
tick();setInterval(tick,1000);
</script></body></html>)HTML";

// ======================= HTTP HANDLERS =====================
void handleRoot() { server.sendHeader("Cache-Control", "no-store"); server.send_P(200, "text/html", INDEX_HTML); }

void handleStatus() {
  String j; j.reserve(1800);
  j  = "{\"net\":{\"ssid\":\""; j += AP_SSID;
  j += "\",\"ip\":\""; j += WiFi.softAPIP().toString();
  j += "\",\"mac\":\""; j += WiFi.softAPmacAddress();
  j += "\",\"channel\":"; j += AP_CHANNEL;
  j += ",\"clients\":"; j += WiFi.softAPgetStationNum();
  j += ",\"uptime\":"; j += (unsigned long)(millis() / 1000UL);
  j += ",\"heap\":"; j += ESP.getFreeHeap();
  j += "},\"sensors\":{";
  j += "\"dht\":{\"ok\":"; j += rd.dhtOk ? "true" : "false";
  j += ",\"t\":"; j += jsonNum(rd.tempC); j += ",\"h\":"; j += jsonNum(rd.hum, 0); j += "},";
  j += "\"dist\":{\"ok\":"; j += rd.distOk ? "true" : "false"; j += ",\"cm\":"; j += jsonNum(rd.distCm); j += "},";
  j += "\"ldr\":{\"en\":"; j += HAS_LDR ? "true" : "false"; j += ",\"raw\":"; j += rd.ldrRaw; j += ",\"pct\":"; j += rd.lightPct; j += "},";
  j += "\"pir\":{\"en\":"; j += HAS_PIR ? "true" : "false"; j += ",\"motion\":"; j += rd.motion ? "true" : "false"; j += "},";
  j += "\"touch\":{\"raw\":"; j += rd.touchRaw; j += ",\"touched\":"; j += rd.touched ? "true" : "false"; j += "},";
  j += "\"button\":"; j += rd.button ? "true" : "false";
  j += "},\"display\":\"";
  if (dispType == DISP_OLED) j += "SSD1306 OLED"; else if (dispType == DISP_LCD) j += "16x2 LCD"; else j += "none";
  j += "\",\"led\":{\"onboard\":"; j += ledOnboard ? "true" : "false";
  j += ",\"external\":"; j += ledExternal ? "true" : "false"; j += "}";

  // Connected stations: MAC from the Wi-Fi driver, IP from the DHCP server, RSSI per station.
  j += ",\"stations\":[";
  wifi_sta_list_t sta = {};
  if (esp_wifi_ap_get_sta_list(&sta) == ESP_OK && sta.num > 0) {
    esp_netif_pair_mac_ip_t pairs[ESP_WIFI_MAX_CONN_NUM] = {};
    for (int i = 0; i < sta.num; i++) memcpy(pairs[i].mac, sta.sta[i].mac, 6);
    esp_netif_t* apIf = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (apIf) esp_netif_dhcps_get_clients_by_mac(apIf, sta.num, pairs);
    for (int i = 0; i < sta.num; i++) {
      char mac[18]; const uint8_t* m = sta.sta[i].mac;
      snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
      if (i) j += ",";
      j += "{\"mac\":\""; j += mac;
      j += "\",\"ip\":\""; j += pairs[i].ip.addr ? IPAddress(pairs[i].ip.addr).toString() : String("(DHCP pending)");
      j += "\",\"rssi\":"; j += sta.sta[i].rssi; j += "}";
    }
  }
  j += "],\"nodes\":[";
  bool first = true;
  for (auto& n : nodes) if (n.used) {
    if (!first) j += ","; first = false;
    j += "{\"id\":\""; j += n.id; j += "\",\"key\":\""; j += n.key; j += "\",\"value\":\""; j += n.value;
    j += "\",\"ip\":\""; j += IPAddress(n.ip).toString();
    j += "\",\"age\":"; j += (unsigned long)((millis() - n.seen) / 1000UL); j += "}";
  }
  j += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", j);
}

void handleLed() {
  String pin = server.arg("pin"), state = server.arg("state");
  bool* st; int gpio;
  if (pin == "onboard")       { st = &ledOnboard;  gpio = PIN_LED_ONBOARD; }
  else if (pin == "external") { st = &ledExternal; gpio = PIN_LED_EXTERNAL; }
  else { server.send(400, "application/json", "{\"error\":\"pin must be onboard or external\"}"); return; }
  bool on = state == "on" ? true : state == "off" ? false : state == "toggle" ? !*st : *st;
  setLed(gpio, *st, on);
  Serial.printf("[LED ] %s -> %s (by %s)\n", pin.c_str(), on ? "ON" : "OFF", server.client().remoteIP().toString().c_str());
  server.send(200, "application/json", String("{\"pin\":\"") + pin + "\",\"on\":" + (on ? "true" : "false") + "}");
}

void handleNode() {
  char id[17], key[17], val[17];
  sanitize(server.arg("id"), id, sizeof(id));
  sanitize(server.arg("key"), key, sizeof(key));
  sanitize(server.arg("value"), val, sizeof(val));
  if (!id[0] || !key[0] || !val[0]) {
    server.send(400, "application/json", "{\"error\":\"need id, key, value (letters, digits, . - _ ; max 16)\"}");
    return;
  }
  // Update existing (id,key) entry, else take a free slot, else replace the oldest.
  NodeEntry* slot = nullptr; NodeEntry* oldest = &nodes[0];
  for (auto& n : nodes) {
    if (n.used && !strcmp(n.id, id) && !strcmp(n.key, key)) { slot = &n; break; }
    if (!n.used && !slot) slot = &n;
    if (n.used && n.seen < oldest->seen) oldest = &n;
  }
  if (!slot) slot = oldest;
  strcpy(slot->id, id); strcpy(slot->key, key); strcpy(slot->value, val);
  slot->ip = (uint32_t)server.client().remoteIP(); slot->seen = millis(); slot->used = true;
  Serial.printf("[NODE] %s/%s = %s from %s\n", id, key, val, server.client().remoteIP().toString().c_str());
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleNotFound() { server.send(404, "text/plain", "404 Not Found: " + server.uri()); }

// ======================= SETUP / LOOP ======================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n==========================================");
  Serial.println("  ESP32 IoT Hub booting");
  Serial.println("==========================================");

  pinMode(PIN_LED_ONBOARD, OUTPUT);  digitalWrite(PIN_LED_ONBOARD, LOW);
  pinMode(PIN_LED_EXTERNAL, OUTPUT); digitalWrite(PIN_LED_EXTERNAL, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_TRIG, OUTPUT);         digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT_PULLDOWN);
  if (HAS_PIR) pinMode(PIN_PIR, INPUT_PULLDOWN);
  if (HAS_LDR) analogReadResolution(12);
  dht.begin();

  // Touch baseline (don't touch GPIO4 during boot)
  long sum = 0; for (int i = 0; i < 16; i++) { sum += touchRead(PIN_TOUCH); delay(5); }
  touchBaseline = sum / 16;
  Serial.printf("[SENS] Touch baseline: %d\n", touchBaseline);

  detectDisplay();
  if (dispType == DISP_OLED) { oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 0); oled.println("IoT Hub booting..."); oled.display(); }
  if (dispType == DISP_LCD)  { lcd->setCursor(0, 0); lcd->print("IoT Hub booting"); }

  // Clean radio start, then AP
  WiFi.persistent(false);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, AP_MAX_CONN);
  delay(100);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.setTxPower(WIFI_POWER_20_5dBm);
  Serial.printf("[WIFI] AP %s : %s  ch %d  IP %s\n", AP_SSID, apOk ? "OK" : "FAILED", AP_CHANNEL, WiFi.softAPIP().toString().c_str());
  if (!apOk) { delay(5000); ESP.restart(); }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/led", HTTP_POST, handleLed);
  server.on("/api/led", HTTP_GET, handleLed);     // allow testing from a browser bar
  server.on("/api/node", HTTP_POST, handleNode);
  server.on("/api/node", HTTP_GET, handleNode);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("[HTTP] Server on port 80 - open http://192.168.4.1/");
  Serial.println("[READY]");
  blinkOnboard(3);
}

void loop() {
  server.handleClient();
  unsigned long now = millis();

  static unsigned long tFast = 0, tSlow = 0, tDisp = 0, tLog = 0;
  if (now - tFast >= 200)  { tFast = now; readFastSensors(); }
  if (now - tSlow >= 2000) { tSlow = now; readSlowSensors(); }
  if (now - tDisp >= (dispType == DISP_LCD ? 3000UL : 1000UL)) { tDisp = now; updateDisplay(); }

  if (now - tLog >= 500) {
    tLog = now;
    int n = WiFi.softAPgetStationNum();
    if (n != lastClients) {
      Serial.printf("[STA ] Connected clients: %d\n", n);
      if (lastClients >= 0 && n > lastClients) blinkOnboard(2);   // flash on join
      lastClients = n;
    }
  }
  delay(2);
}
