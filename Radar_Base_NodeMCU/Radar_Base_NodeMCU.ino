/*
 * Radar_Base_NodeMCU.ino  -  BASE STATION of the two-station nRF24 radar
 * =========================================================================================
 * Board : NodeMCU (ESP8266 / ESP-12E)
 * Role  : - runs the Wi-Fi network "My_Custom_Network" (192.168.4.1) and the radar web UI
 *         - receives the scanner's measurements over nRF24L01+ and draws them
 *         - sends LOCK / UNLOCK / settings to the scanner inside the nRF24 ACK packets
 *         Needs no 5 V at all: the nRF24 runs from the 3V3 pin.
 *
 * WIRING (see RADAR_LINK_WIRING.md)
 *   nRF24L01+ : VCC -> 3V (NEVER 5 V / VIN), GND -> G, CE -> D4, CSN -> D8,
 *               SCK -> D5, MISO -> D6, MOSI -> D7, IRQ -> not connected
 *               + 104 (100 nF) capacitor across VCC/GND right at the module
 *   D1 / D2 are left free for an OLED (I2C) later.
 *
 * nRF24 LINK (must match Radar_Scanner_ESP32)
 *   channel 108, 250 kbps, CRC16, dynamic payloads + ACK payloads, listens on "BASE1"
 *
 * HTTP API  (same as NodeMCU_Radar, plus a "link" object)
 *   GET  /api/radar   POST /api/lock?angle=   POST /api/unlock
 *   POST /api/config?range=<cm>&temp=<C>&precise=0|1
 *
 * Serial 74880: [LINK] packets/s, loss %, scanner state every 3 s.
 * =========================================================================================
 */
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <SPI.h>
#include <RF24.h>

static const char* AP_SSID = "My_Custom_Network";
static const char* AP_PASS = "Password123";

#define PIN_NRF_CE  2     // D4
#define PIN_NRF_CSN 15    // D8

RF24 radio(PIN_NRF_CE, PIN_NRF_CSN, 2000000);
const uint8_t ADDR_BASE[6] = "BASE1";
const uint8_t NRF_CHANNEL  = 108;

struct __attribute__((packed)) TelemetryPkt {
  uint8_t  type; uint8_t seq; uint8_t angle; uint8_t cellAngle; int16_t cellMm;
  uint8_t  mode; uint8_t lockAngle; int16_t lockMm; int8_t dir; uint8_t echoRate;
  uint16_t rangeCm; int8_t tempC; uint8_t precise;
};
struct __attribute__((packed)) CommandPkt {
  uint8_t cmd; uint8_t angle; uint16_t rangeCm; int8_t tempC; uint8_t precise;
};

ESP8266WebServer server(80);

// ------------------------------- radar picture (built from telemetry) -------------------------------
const int NPTS = 91;
int16_t  distMm[NPTS];
uint32_t seenAt[NPTS];
const char* MODE_NAME[] = { "scan", "track", "lost" };
TelemetryPkt S = { 1, 0, 90, 255, -1, 0, 90, -1, 1, 0, 300, 28, 0 };   // latest scanner state
int16_t  lastReadingMm = -1;

// ------------------------------- link statistics -------------------------------
bool     nrfOk = false, haveSeq = false, cmdLoaded = false;
uint8_t  lastSeq = 0;
uint32_t lastRx = 0, rxTotal = 0, lostTotal = 0, nrfResets = 0;
uint32_t winRx = 0, winLost = 0, winStart = 0;
float    pps = 0, lossPct = 0;

bool linkUp() { return lastRx && millis() - lastRx < 1500; }

void setupNrf() {
  nrfOk = radio.begin() && radio.isChipConnected();
  if (!nrfOk) { Serial.println(F("[NRF ] module NOT found - check 3V, CE=D4, CSN=D8, SCK=D5, MISO=D6, MOSI=D7")); return; }
  radio.setChannel(NRF_CHANNEL);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX);
  radio.setCRCLength(RF24_CRC_16);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.openReadingPipe(1, ADDR_BASE);
  radio.startListening();
  cmdLoaded = false;
  Serial.printf("[NRF ] ready: %s, ch %u, 250 kbps, listening on 'BASE1'\n",
                radio.isPVariant() ? "nRF24L01+" : "nRF24L01", NRF_CHANNEL);
}

// The command is loaded into the radio's ACK FIFO; it reaches the scanner inside the ACK of
// the scanner's next packet (within ~200 ms).
void queueCommand(const CommandPkt& c) {
  if (!nrfOk) return;
  radio.flush_tx();
  radio.writeAckPayload(1, &c, sizeof(c));
  cmdLoaded = true;
  Serial.printf("[CMD ] queued cmd %u (angle %u, range %u, temp %d, precise %u)\n", c.cmd, c.angle, c.rangeCm, c.tempC, c.precise);
}

void pollRadio() {
  if (!nrfOk) return;
  uint8_t pipe;
  while (radio.available(&pipe)) {
    uint8_t len = radio.getDynamicPayloadSize();
    if (len < 1) { radio.flush_rx(); break; }               // corrupt length: drop
    TelemetryPkt p;
    memset(&p, 0, sizeof(p));
    radio.read(&p, min<uint8_t>(len, sizeof(p)));
    if (cmdLoaded) { cmdLoaded = false; Serial.println(F("[CMD ] delivered to scanner")); }
    if (p.type != 1) continue;

    uint32_t now = millis();
    if (haveSeq) {
      uint8_t gap = (uint8_t)(p.seq - lastSeq - 1);
      if (gap < 50) { lostTotal += gap; winLost += gap; }
    }
    haveSeq = true; lastSeq = p.seq;
    rxTotal++; winRx++; lastRx = now;

    S = p;
    if (p.cellAngle != 255 && p.cellAngle <= 180) {
      int i = p.cellAngle / 2;
      distMm[i] = p.cellMm; seenAt[i] = now;
      if (p.cellMm > 0) lastReadingMm = p.cellMm;
    }
  }
}

// ------------------------------- web UI -------------------------------
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Radar Base Station</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#010805;color:#bbf7d0;font-family:ui-monospace,Consolas,monospace;padding:12px}
.wrap{max-width:860px;margin:0 auto}h1{font-size:1.15rem;margin:0 0 8px;color:#4ade80;letter-spacing:.08em}
canvas{display:block;width:100%;touch-action:manipulation;cursor:crosshair;border:1px solid #14532d;border-radius:10px;background:#020b06}
.bar{display:flex;flex-wrap:wrap;gap:8px;margin:10px 0;align-items:center}
.chip{border:1px solid #14532d;border-radius:8px;padding:6px 10px;font-size:.85rem;background:#03140a}
.chip b{color:#f0fdf4}
#mode{font-weight:700;padding:6px 12px;border-radius:8px}
.scan{background:#14532d;color:#bbf7d0}.track{background:#991b1b;color:#fff;animation:p 1s infinite}.lost{background:#92400e;color:#fff}
.off{background:#3f3f46;color:#e4e4e7}
@keyframes p{50%{opacity:.6}}
button{font:inherit;background:#052e16;color:#bbf7d0;border:1px solid #22c55e;border-radius:8px;padding:9px 14px;cursor:pointer}
button.red{border-color:#ef4444;color:#fecaca;background:#2a0a0a}
button.sel{background:#22c55e;color:#03140a;font-weight:700}
input{font:inherit;width:64px;background:#03140a;color:#f0fdf4;border:1px solid #22c55e;border-radius:8px;padding:8px}
.lbl{color:#4d7c5f;font-size:.8rem}
.hint{color:#4d7c5f;font-size:.8rem;margin:6px 0 0}
</style></head><body><div class="wrap">
<h1>&#9673; RADAR BASE STATION <span class="lbl">(NodeMCU &larr; nRF24 &larr; ESP32 scanner)</span></h1>
<canvas id="c"></canvas>
<div class="bar">
 <span id="mode" class="off">WAITING</span>
 <span class="chip">nRF24 link <b id="link">-</b></span>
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
<p class="hint">Tap a blip to lock it. Commands travel to the scanner over the nRF24 radio link (2.508 GHz).</p>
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
 if(S.link.up)for(let k=8;k>=0;k--){const a=S.a-S.dir*k*1.5,[x,y]=pt(a,S.range*10,g);ctx.strokeStyle=G(k?0.05+(8-k)*0.03:.95);ctx.lineWidth=(k?3:2)*dpr;
  ctx.beginPath();ctx.moveTo(g.cx,g.cy);ctx.lineTo(x,y);ctx.stroke();}
 S.d.forEach((mm,i)=>{if(mm<0||mm>S.range*10)return;const a=i*2,al=Math.max(.12,1-S.g[i]/100),[x,y]=pt(a,mm,g);
  const inWin=S.mode!=='scan'&&Math.abs(a-S.lock.a)<=S.win;ctx.fillStyle=inWin?`rgba(248,113,113,${al})`:G(al);
  ctx.beginPath();ctx.arc(x,y,4*dpr,0,7);ctx.fill();});
 if(S.mode!=='scan'&&S.lock.d>0){const[x,y]=pt(S.lock.a,S.lock.d,g),r=13*dpr;ctx.strokeStyle=S.mode==='track'?'#ef4444':'#f59e0b';ctx.lineWidth=2*dpr;
  ctx.beginPath();ctx.arc(x,y,r,0,7);ctx.moveTo(x-r-6*dpr,y);ctx.lineTo(x+r+6*dpr,y);ctx.moveTo(x,y-r-6*dpr);ctx.lineTo(x,y+r+6*dpr);ctx.stroke();
  ctx.fillStyle='#fecaca';ctx.fillText(fmt(S.lock.d),x+r+8*dpr,y-6*dpr);}
}
function ui(){
 const m=$('mode');
 if(!S.link.up){m.className='off';m.textContent=S.link.radio?'SCANNER OFFLINE':'BASE RADIO MISSING';}
 else{m.className=S.mode;m.textContent=S.mode==='scan'?'SCANNING':S.mode==='track'?'TARGET LOCKED':'TARGET LOST';}
 $('link').textContent=!S.link.radio?'no radio':S.link.up?(S.link.pps.toFixed(1)+' pkt/s, '+S.link.loss.toFixed(0)+'% loss'):'no signal ('+(S.link.age<0?'never':(S.link.age/1000).toFixed(0)+' s ago')+')';
 $('ang').textContent=S.a+'°';
 $('tgt').textContent=S.mode==='scan'?'none':(S.lock.d>0?fmt(S.lock.d)+' @ '+S.lock.a+'°':'@ '+S.lock.a+'°');
 $('cl').textContent=S.clients;
 $('last').textContent=fmt(S.stats.last);$('far').textContent=fmt(S.stats.far);$('er').textContent=S.stats.echo+'%';
 $('prec').textContent='Precision: '+(S.precise?'ON':'OFF');$('prec').className=S.precise?'sel':'';
 if(!tempEdited)$('temp').value=S.temp;
 document.querySelectorAll('#ranges button').forEach(b=>b.className=(+b.dataset.r===S.range)?'sel':'');
}
async function poll(){try{S=await(await fetch('/api/radar',{cache:'no-store'})).json();ui();draw();}catch(e){$('mode').textContent='BASE OFFLINE';$('mode').className='off';}
 setTimeout(poll,250);}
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

  String j; j.reserve(1700);
  j  = F("{\"a\":"); j += S.angle;
  j += F(",\"dir\":"); j += S.dir;
  j += F(",\"mode\":\""); j += MODE_NAME[S.mode < 3 ? S.mode : 0];
  j += F("\",\"lock\":{\"a\":"); j += S.lockAngle; j += F(",\"d\":"); j += S.lockMm; j += '}';
  j += F(",\"win\":14");
  j += F(",\"range\":"); j += S.rangeCm;
  j += F(",\"temp\":"); j += S.tempC;
  j += F(",\"precise\":"); j += S.precise ? F("true") : F("false");
  j += F(",\"clients\":"); j += WiFi.softAPgetStationNum();
  j += F(",\"stats\":{\"echo\":"); j += S.echoRate;
  j += F(",\"far\":"); j += farMm;
  j += F(",\"last\":"); j += lastReadingMm; j += '}';
  j += F(",\"link\":{\"radio\":"); j += nrfOk ? F("true") : F("false");
  j += F(",\"up\":"); j += linkUp() ? F("true") : F("false");
  j += F(",\"pps\":"); j += String(pps, 1);
  j += F(",\"loss\":"); j += String(lossPct, 1);
  j += F(",\"age\":"); j += lastRx ? (long)(now - lastRx) : -1L; j += '}';
  j += F(",\"d\":[");
  for (int i = 0; i < NPTS; i++) { if (i) j += ','; j += distMm[i]; }
  j += F("],\"g\":[");
  for (int i = 0; i < NPTS; i++) { if (i) j += ','; j += seenAt[i] ? (int)min<uint32_t>(255, (now - seenAt[i]) / 100) : 255; }
  j += F("]}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

CommandPkt settingsCmd() { CommandPkt c = { 3, 0, S.rangeCm, S.tempC, S.precise }; return c; }

void handleLock() {
  if (!server.hasArg("angle")) { server.send(400, "application/json", F("{\"error\":\"angle required\"}")); return; }
  CommandPkt c = { 1, (uint8_t)constrain(server.arg("angle").toInt(), 0, 180), 0, 0, 0 };
  queueCommand(c);
  server.send(200, "application/json", F("{\"ok\":true}"));
}

void handleUnlock() {
  CommandPkt c = { 2, 0, 0, 0, 0 };
  queueCommand(c);
  server.send(200, "application/json", F("{\"ok\":true}"));
}

void handleConfig() {
  CommandPkt c = settingsCmd();
  if (server.hasArg("range"))   c.rangeCm = constrain(server.arg("range").toInt(), 30, 400);
  if (server.hasArg("temp"))    c.tempC   = constrain(server.arg("temp").toInt(), -10, 50);
  if (server.hasArg("precise")) c.precise = server.arg("precise") == "1";
  queueCommand(c);
  server.send(200, "application/json", F("{\"ok\":true}"));
}

// ------------------------------- setup / loop -------------------------------
void setup() {
  Serial.begin(74880);
  delay(200);
  Serial.println(F("\n=== Radar BASE STATION (NodeMCU) booting ==="));
  for (int i = 0; i < NPTS; i++) { distMm[i] = -1; seenAt[i] = 0; }

  WiFi.persistent(false);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.setOutputPower(20.5f);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  bool ap = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 8);
  Serial.printf("[WIFI] AP %s: %s  IP %s\n", AP_SSID, ap ? "OK" : "FAILED", WiFi.softAPIP().toString().c_str());

  setupNrf();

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
  winStart = millis();
  Serial.println(F("[READY] Radar UI at http://192.168.4.1/ - waiting for the scanner"));
}

void loop() {
  server.handleClient();
  pollRadio();
  uint32_t now = millis();

  if (now - winStart >= 2000) {                 // link quality over the last 2 s
    float secs = (now - winStart) / 1000.0f;
    pps = winRx / secs;
    lossPct = (winRx + winLost) ? 100.0f * winLost / (winRx + winLost) : 0;
    winRx = winLost = 0; winStart = now;
  }

  static uint32_t tHealth = 0;                  // restore the radio if a supply dip reset it
  if (nrfOk && now - tHealth > 2000) {
    tHealth = now;
    if (radio.getChannel() != NRF_CHANNEL) { nrfResets++; Serial.printf("[NRF ] module reset #%lu - restoring\n", nrfResets); setupNrf(); }
  }

  static uint32_t tLog = 0;
  if (now - tLog > 3000) {
    tLog = now;
    Serial.printf("[LINK] %s  %.1f pkt/s  loss %.0f%%  received %lu  lost %lu | scanner: angle %u mode %s echo %u%%\n",
                  !nrfOk ? "NO RADIO" : linkUp() ? "UP" : "waiting for scanner",
                  pps, lossPct, rxTotal, lostTotal, S.angle, MODE_NAME[S.mode < 3 ? S.mode : 0], S.echoRate);
  }
  yield();
}
