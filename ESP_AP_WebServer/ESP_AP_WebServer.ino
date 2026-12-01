/*
 * ESP_AP_WebServer.ino
 * --------------------------------------------------------------
 * Stand-alone Wi-Fi Access Point + HTTP dashboard.
 * Builds for BOTH ESP8266 (NodeMCU / ESP-12E) and ESP32 — the
 * correct libraries and APIs are selected at compile time.
 *
 *   SSID      : My_Custom_Network
 *   Password  : Password123        (WPA2-PSK)
 *   AP IP     : 192.168.4.1 / 255.255.255.0
 *   Channel   : 1 (2.412 GHz)
 *   TX power  : 20.5 dBm (maximum)
 *   HTTP      : port 80
 *
 * Endpoints:
 *   GET /            -> HTML/CSS dashboard (auto-refreshes via JS)
 *   GET /api/status  -> JSON status (polled by the dashboard)
 *   anything else    -> 404
 * --------------------------------------------------------------
 */

#if defined(ESP8266)
  #include <ESP8266WiFi.h>
  #include <ESP8266WebServer.h>
  typedef ESP8266WebServer WebServerT;
  #define SERIAL_BAUD   74880      // ESP8266 ROM bootloader speed
  #define CHIP_NAME     "ESP8266"
#elif defined(ESP32)
  #include <WiFi.h>
  #include <WebServer.h>
  typedef WebServer WebServerT;
  #define SERIAL_BAUD   115200     // ESP32 ROM bootloader speed
  #define CHIP_NAME     "ESP32"
#else
  #error "This sketch supports only ESP8266 and ESP32 targets."
#endif

// ---------------- Configuration ----------------
static const char*  AP_SSID       = "My_Custom_Network";
static const char*  AP_PASS       = "Password123";      // >= 8 chars => WPA2-PSK
static const int    AP_CHANNEL    = 1;                  // 2.4 GHz channel 1
static const int    AP_HIDDEN     = 0;                  // broadcast SSID
static const int    AP_MAX_CONN   = 4;                  // simultaneous stations

static const IPAddress AP_IP     (192, 168, 4, 1);
static const IPAddress AP_GATEWAY(192, 168, 4, 1);
static const IPAddress AP_SUBNET (255, 255, 255, 0);

WebServerT server(80);
static int lastStationCount = -1;

// ---------------- Dashboard HTML (stored in flash) ----------------
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP Access Point Dashboard</title>
<style>
 :root{--bg:#0f172a;--card:#1e293b;--fg:#e2e8f0;--mut:#94a3b8;--ok:#22c55e;--bad:#ef4444;--acc:#38bdf8}
 *{box-sizing:border-box}
 body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--fg);
      min-height:100vh;display:flex;align-items:center;justify-content:center;padding:16px}
 .wrap{width:100%;max-width:720px}
 h1{font-size:1.5rem;margin:0 0 4px}
 .sub{color:var(--mut);margin:0 0 20px;font-size:.9rem}
 .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:12px}
 .card{background:var(--card);border-radius:12px;padding:16px;border:1px solid #334155}
 .lbl{color:var(--mut);font-size:.75rem;text-transform:uppercase;letter-spacing:.06em}
 .val{font-size:1.25rem;font-weight:600;margin-top:6px;word-break:break-all}
 .big{font-size:2.5rem;color:var(--acc)}
 .dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:8px;vertical-align:middle}
 .on{background:var(--ok);box-shadow:0 0 8px var(--ok)} .off{background:var(--bad)}
 footer{color:var(--mut);font-size:.75rem;margin-top:16px;text-align:center}
</style></head>
<body><div class="wrap">
 <h1>&#128225; ESP Wi-Fi Access Point</h1>
 <p class="sub">Live dashboard &middot; updates every 2&nbsp;s</p>
 <div class="grid">
  <div class="card"><div class="lbl">Network name (SSID)</div><div class="val" id="ssid">&ndash;</div></div>
  <div class="card"><div class="lbl">Server IP</div><div class="val" id="ip">&ndash;</div></div>
  <div class="card"><div class="lbl">Status</div><div class="val"><span id="dot" class="dot off"></span><span id="status">Connecting&hellip;</span></div></div>
  <div class="card"><div class="lbl">Connected clients</div><div class="val big" id="clients">&ndash;</div></div>
  <div class="card"><div class="lbl">Channel / TX power</div><div class="val" id="rf">&ndash;</div></div>
  <div class="card"><div class="lbl">AP MAC (BSSID)</div><div class="val" id="mac">&ndash;</div></div>
  <div class="card"><div class="lbl">Chip / free heap</div><div class="val" id="chip">&ndash;</div></div>
  <div class="card"><div class="lbl">Uptime</div><div class="val" id="up">&ndash;</div></div>
 </div>
 <footer>Served by the ESP over HTTP on port 80</footer>
</div>
<script>
function fmt(s){const d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60),x=s%60;
 return (d?d+'d ':'')+String(h).padStart(2,'0')+':'+String(m).padStart(2,'0')+':'+String(x).padStart(2,'0');}
const $=id=>document.getElementById(id);
async function tick(){
 try{
  const r=await fetch('/api/status',{cache:'no-store'}); const j=await r.json();
  $('ssid').textContent=j.ssid; $('ip').textContent=j.ip;
  $('clients').textContent=j.clients;
  $('rf').textContent='Ch '+j.channel+' · '+j.txPower+' dBm';
  $('mac').textContent=j.mac; $('chip').textContent=j.chip+' · '+(j.heap/1024).toFixed(1)+' KB';
  $('up').textContent=fmt(j.uptime);
  $('status').textContent='Online'; $('dot').className='dot on';
 }catch(e){ $('status').textContent='Offline'; $('dot').className='dot off'; }
}
tick(); setInterval(tick,2000);
</script></body></html>)HTML";

// ---------------- HTTP handlers ----------------
void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  String json;
  json.reserve(256);
  json  = F("{\"ssid\":\"");     json += AP_SSID;
  json += F("\",\"ip\":\"");     json += WiFi.softAPIP().toString();
  json += F("\",\"mac\":\"");    json += WiFi.softAPmacAddress();
  json += F("\",\"clients\":");  json += WiFi.softAPgetStationNum();
  json += F(",\"channel\":");    json += AP_CHANNEL;
  json += F(",\"txPower\":20.5");
  json += F(",\"chip\":\"");     json += CHIP_NAME;
  json += F("\",\"heap\":");     json += ESP.getFreeHeap();
  json += F(",\"uptime\":");     json += (unsigned long)(millis() / 1000UL);
  json += F(",\"status\":\"online\"}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleNotFound() {
  server.send(404, "text/plain", "404 Not Found: " + server.uri());
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println();
  Serial.println(F("=========================================="));
  Serial.printf ("  %s Access Point + Web Server booting\n", CHIP_NAME);
  Serial.println(F("=========================================="));

  // Clean radio start: don't read/write Wi-Fi creds from flash,
  // drop any previous STA/AP association left by older firmware.
  WiFi.persistent(false);
  WiFi.disconnect(true);
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(100);
  WiFi.mode(WIFI_AP);

#if defined(ESP8266)
  WiFi.setOutputPower(20.5f);                // must be set before AP start on ESP8266
  bool cfgOk = WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
  bool apOk  = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, AP_HIDDEN, AP_MAX_CONN);
#else
  bool apOk  = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, AP_HIDDEN, AP_MAX_CONN);
  delay(100);                                // let the AP netif come up
  bool cfgOk = WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
  WiFi.setTxPower(WIFI_POWER_20_5dBm);       // must be set after AP start on ESP32
#endif

  Serial.printf("[WIFI] softAPConfig : %s\n", cfgOk ? "OK" : "FAILED");
  Serial.printf("[WIFI] softAP start : %s\n", apOk  ? "OK" : "FAILED");
  if (!apOk) {
    Serial.println(F("[FATAL] Access Point failed to start - rebooting in 5 s"));
    delay(5000);
    ESP.restart();
  }

  Serial.printf("[WIFI] SSID        : %s\n", AP_SSID);
  Serial.printf("[WIFI] Security    : WPA2-PSK\n");
  Serial.printf("[WIFI] Channel     : %d (2.4 GHz)\n", AP_CHANNEL);
  Serial.printf("[WIFI] TX power    : 20.5 dBm\n");
  Serial.printf("[WIFI] AP IP       : %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("[WIFI] AP MAC      : %s\n", WiFi.softAPmacAddress().c_str());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.onNotFound(handleNotFound);
  server.begin();

  Serial.println(F("[HTTP] Server started on port 80"));
  Serial.printf ("[HTTP] Open http://%s/\n", WiFi.softAPIP().toString().c_str());
  Serial.println(F("[READY] Waiting for clients..."));
}

// ---------------- Loop ----------------
void loop() {
  server.handleClient();

  // Log station join/leave events to the serial console (checked every 500 ms).
  static unsigned long lastPoll = 0;
  if (millis() - lastPoll >= 500UL) {
    lastPoll = millis();
    int n = WiFi.softAPgetStationNum();
    if (n != lastStationCount) {
      Serial.printf("[STA ] Connected clients: %d\n", n);
      lastStationCount = n;
    }
  }
  delay(2);   // yield to the Wi-Fi stack
}
