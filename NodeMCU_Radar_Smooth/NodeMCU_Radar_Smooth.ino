/*
 * NodeMCU_Radar.ino  -  ultrasonic radar with a Wi-Fi radar UI and target lock
 * =========================================================================================
 * Board: NodeMCU v1.0 (ESP8266 / ESP-12E)
 *
 *  Wi-Fi AP     : "My_Custom_Network" / "Password123", 192.168.4.1, channel 1
 *  Radar UI     : http://192.168.4.1  - live sweep, tap a blip to lock, unlock button
 *                 (any phone / laptop on the network can watch and control it)
 *  Motion       : servo glides continuously (sub-degree updates every 20 ms) and the sonar
 *                 pings on the fly - no stop/start jolts, so no vibration
 *  Accuracy     : 2-3 pings per 2-deg cell combined by median, distance in mm,
 *                 speed of sound corrected for air temperature (set in the UI)
 *  Range        : selectable 0.5 - 4 m in the UI. Real range depends on the HC-SR04 supply:
 *                 ~0.5-1 m on 3V3, 2-4 m on VIN (5 V, needs ECHO protection - see WIRING.md)
 *  Target lock  : servo stops full sweeps and tracks the locked object in a +-14 deg window;
 *                 buzzer beeps faster as the target gets closer (continuous under 15 cm),
 *                 slow beep if the target is lost.
 *
 * WIRING
 *   Servo SG90      : orange -> D1, red -> VIN, brown -> GND
 *   HC-SR04         : VCC -> 3V3 (or VIN + ECHO protection), TRIG -> D3, ECHO -> D2, GND -> GND
 *   Buzzer module   : VCC -> 3V3, I/O -> D0, GND -> GND        (beeps on LOW)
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

// ------------------------------- configuration -------------------------------
static const char* AP_SSID = "My_Custom_Network";
static const char* AP_PASS = "Password123";

#define PIN_SERVO   5     // D1
#define PIN_TRIG    0     // D3
#define PIN_ECHO    4     // D2
#define PIN_BUZZER  16    // D0
#define BUZZER_ACTIVE_LOW true

const int      MIN_ANGLE     = 16;    // keep the SG90 well away from its end stops (stalling there heats it)
const int      MAX_ANGLE     = 164;
const int      SERVO_MIN_US  = 500;   // SG90 pulse range for 0..180 deg
const int      SERVO_MAX_US  = 2400;
const uint32_t SERVO_FRAME_MS = 20;   // servo position updated every PWM frame -> smooth glide
const float    SCAN_DEG_PER_PING    = 1.0f;    // normal sweep: ~18 deg/s, 2 pings per 2-deg cell
const float    PRECISE_DEG_PER_PING = 0.67f;   // precision / tracking: ~12 deg/s, 3 pings per cell
const float    SEEK_SPEED_MULT      = 3.0f;    // glide faster toward a newly locked target window
const int      GRID_DEG      = 2;     // storage / tracking resolution
const int      TRACK_WINDOW  = 14;    // +- degrees scanned around a locked target
const int      GATE_MM       = 400;   // tracking accepts echoes within +- 40 cm of the last distance
const uint32_t MIN_PING_GAP  = 55;    // ms between pings: lets the previous ping's echoes die out
const uint32_t ECHO_TIMEOUT  = 70;    // ms (no-echo pulse is ~38 ms on 5 V, ~47 ms on 3.3 V)
const uint32_t LOST_AFTER_MS = 3000;

// Settings changeable from the UI
int   rangeCm  = 300;     // display / accept range (HC-SR04 on 5 V reaches 2-4 m)
float airTempC = 28.0f;   // for the speed of sound
bool  precise  = false;   // precision mode: slower sweep, 3 pings per 2-deg cell

// ------------------------------- state -------------------------------
ESP8266WebServer server(80);
Servo servo;

const int NPTS = 91;                  // index = angle / 2
int16_t  distMm[NPTS];                // -1 = nothing in range
uint32_t seenAt[NPTS];

enum Mode : uint8_t { SCAN = 0, TRACK = 1, LOST = 2 };
Mode mode = SCAN;
const char* MODE_NAME[] = { "scan", "track", "lost" };

float    pos = 90.0f;                 // servo position in degrees (fractional -> smooth motion)
int      curAngle = 90, dir = 1;      // rounded position for the UI, sweep direction
int      lockAngle = 90, lockMm = -1;
uint32_t lastSeen = 0;
int      bestAngle = -1, bestMm = -1, bestScore = 1 << 30;   // best candidate in the current tracking pass

uint32_t lastFrame = 0, lastPing = 0;
bool     pingActive = false;
float    pingPos = 90.0f;             // servo angle when the current ping was sent
int      cell = -1;                   // 2-deg cell the collected samples belong to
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

// Sweep speed is tied to the ping rate, so every 2-deg cell gets 2 (or 3) pings.
float degPerPing() { return (mode == SCAN && !precise) ? SCAN_DEG_PER_PING : PRECISE_DEG_PER_PING; }

// Sub-degree pulse width: 1900 us / 180 deg = ~10.6 us per degree.
void writeServo(float deg) {
  servo.writeMicroseconds(SERVO_MIN_US + (int)((SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0f + 0.5f));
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

// ------------------------------- smooth servo motion -------------------------------
// The servo glides continuously at constant speed: its position is advanced a fraction of a
// degree every 20 ms PWM frame. No stop/start, no braking jolts, no wake-up twitches.
void updateServo(uint32_t now) {
  if (now - lastFrame < SERVO_FRAME_MS) return;
  uint32_t dt = now - lastFrame;
  lastFrame = now;
  if (dt > 100) dt = SERVO_FRAME_MS;                 // after a long web request, don't leap

  float lo = MIN_ANGLE, hi = MAX_ANGLE;
  if (mode != SCAN) { lo = clampAngle(lockAngle - TRACK_WINDOW); hi = clampAngle(lockAngle + TRACK_WINDOW); }

  float speed = degPerPing() / MIN_PING_GAP;          // deg per ms
  bool seeking = false;                               // outside the window (just locked): glide there faster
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

// ------------------------------- sonar (pings on the fly) -------------------------------
// Pings are assigned to the 2-deg cell the sensor pointed at; when the sweep moves on to the
// next cell, that cell's 2-3 pings are combined (median) and stored.
void finalizeCell() {
  if (cell < 0 || pingsDone == 0) return;
  int16_t v = combine(distMm[cell]);
  distMm[cell] = v; seenAt[cell] = millis();
  if (mode != SCAN) considerCandidate(cell * GRID_DEG, v);
  pingsDone = 0;
}

void finishPing(int16_t mm) {
  pingActive = false;
  echoRatePct = echoRatePct * 0.95f + (mm > 0 ? 5.0f : 0.0f);
  if (mm > 0) lastReadingMm = mm;
  int c = constrain((int)(pingPos / GRID_DEG + 0.5f), 0, NPTS - 1);
  if (c != cell) { finalizeCell(); cell = c; }
  if (pingsDone == 3) { samples[0] = samples[1]; samples[1] = samples[2]; pingsDone = 2; }   // keep newest 3
  samples[pingsDone++] = mm;
}

void sonarStep(uint32_t now) {
  if (echoHigh && now - lastPing > 120) echoHigh = false;              // stuck-pulse guard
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

void radarStep() {
  uint32_t now = millis();
  updateServo(now);
  sonarStep(now);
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
<p class="hint">Tap a blip to lock it. Precision mode = slower sweep with 3 pings per 2&deg; (steadier readings).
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

  servo.write(curAngle);
  servo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);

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

  buzzer(true); delay(80); buzzer(false);     // startup chirp
  Serial.printf("[READY] Radar UI at http://192.168.4.1/  (range %d cm, air %.0f C)\n", rangeCm, airTempC);
  lastFrame = millis();
}

void loop() {
  server.handleClient();
  radarStep();
  updateBuzzer();

  static int lastClients = -1;
  static uint32_t tc = 0;
  if (millis() - tc > 500) {
    tc = millis();
    int n = WiFi.softAPgetStationNum();
    if (n != lastClients) { Serial.printf("[STA ] Wi-Fi clients: %d\n", n); lastClients = n; }
  }
  yield();
}
