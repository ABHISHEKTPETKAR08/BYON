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

const int      MIN_ANGLE     = 10;    // keep the SG90 away from its end stops
const int      MAX_ANGLE     = 170;
const int      GRID_DEG      = 2;     // storage / tracking resolution
const int      TRACK_WINDOW  = 14;    // +- degrees scanned around a locked target
const int      GATE_MM       = 400;   // tracking accepts echoes within +- 40 cm of the last distance
const uint32_t MIN_PING_GAP  = 55;    // ms between pings: lets the previous ping's echoes die out
const uint32_t ECHO_TIMEOUT  = 70;    // ms (no-echo pulse is ~38 ms on 5 V, ~47 ms on 3.3 V)
const uint32_t LOST_AFTER_MS = 3000;

// Settings changeable from the UI
int   rangeCm  = 400;     // display / accept range: up to 4 m (HC-SR04 must be on 5 V)
const int MIN_DIST_MM = 500;   // ignore anything closer than 50 cm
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

// Motion detection
const int     MOVE_MM      = 250;     // change vs background that counts as movement
const uint8_t ADOPT_SWEEPS = 4;       // a change that persists this many sweeps joins the background
const uint8_t LEARN_SWEEPS = 3;       // sweeps spent learning the room after boot / reset
int16_t  bgMm[NPTS];                  // learned background distance per cell (-1 = empty)
uint8_t  bgDiff[NPTS];
uint32_t movingUntil[NPTS];
uint8_t  learnSweeps = 0;
uint32_t alertUntil = 0, lastAlert = 0;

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

// 6-deg steps (the beam is ~15 deg wide, so nothing is missed) and 3 pings everywhere:
// "2 out of 3 agree" catches weak, patchy echoes from people and far walls.
int scanStep()       { return precise ? 2 : 6; }
int pingsPerAngle()  { return 3; }

// The servo's current spikes stop the HC-SR04 answering, so the servo only gets its signal
// while moving: it is switched off before every ping and back on for the next move.
uint32_t quietSince = 0;
const uint32_t QUIET_MS = 20;       // wait after switching the servo off, before pinging

void moveTo(int a) {
  a = clampAngle(a);
  settleMs = max<uint32_t>(60, abs(a - curAngle) * 4);   // time to arrive (SG90 ~1.7 ms/deg) + margin
  curAngle = a;
  servo.write(curAngle);                                  // remembered while detached
  if (!servo.attached()) servo.attach(PIN_SERVO, 500, 2400);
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
  bool turned = false;
  if (n >= hi) { n = hi; dir = -1; turned = true; if (mode != SCAN) endTrackingPass(); }
  else if (n <= lo) { n = lo; dir = 1; turned = true; if (mode != SCAN) endTrackingPass(); }
  if (turned && mode == SCAN && learnSweeps < LEARN_SWEEPS) learnSweeps++;   // background learning progress
  return n;
}

// ------------------------------- motion detection (people) -------------------------------
// The radar learns the room (walls, furniture) during its first sweeps. Afterwards anything that
// appears where it was empty, or is >25 cm away from the background, is flagged as MOVING.
// Something that stays put for 4 sweeps becomes part of the background again.
void updateMotion(int i, int16_t v) {
  if (mode != SCAN) return;                         // learn / compare only during normal sweeps
  int16_t b = bgMm[i];
  uint32_t now = millis();
  if (learnSweeps < LEARN_SWEEPS) { if (v > 0) bgMm[i] = (b > 0) ? (b + v) / 2 : v; return; }
  bool changed = (v > 0 && b > 0 && abs(v - b) > MOVE_MM)   // something closer / further than before
              || (v > 0 && b < 0);                          // something where it used to be empty
  if (!changed) { if (v > 0 && b > 0) bgMm[i] = (b * 7 + v) / 8; bgDiff[i] = 0; return; }
  if (++bgDiff[i] >= ADOPT_SWEEPS) { bgMm[i] = v; bgDiff[i] = 0; return; }   // stayed: part of the room now
  movingUntil[i] = now + 4000;
  if (now - lastAlert > 3000) {
    lastAlert = now; alertUntil = now + 450;
    Serial.printf("[MOVE] movement at %d deg, %.1f cm\n", i * 2, v / 10.0f);
  }
}

void resetBackground() {
  for (int i = 0; i < NPTS; i++) { bgMm[i] = -1; bgDiff[i] = 0; movingUntil[i] = 0; }
  learnSweeps = 0;
  Serial.println(F("[MOVE] relearning the room background"));
}

// ------------------------------- radar state machine -------------------------------
void record(int16_t mm) {
  int i = curAngle / 2;
  distMm[i] = mm; seenAt[i] = millis();
  if (mode != SCAN) considerCandidate(curAngle, mm);
  updateMotion(i, mm);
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
      if (now - phaseT >= settleMs && servo.attached()) { servo.detach(); quietSince = millis(); }   // arrived: servo off
      if (now - phaseT >= settleMs && !servo.attached() && millis() - quietSince >= QUIET_MS &&
          now - lastPing >= MIN_PING_GAP && !echoHigh) {
        echoDone = false;
        digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
        lastPing = now; phaseT = now; phase = WAIT_ECHO;
      }
      break;
    case WAIT_ECHO:
      if (echoDone) {
        uint32_t w = echoWidth;
        float mm = w * soundMmPerUs() / 2.0f;
        bool ok = w < 30000UL && mm >= MIN_DIST_MM && mm <= rangeCm * 10;   // 50 cm .. range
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
  if (mode == SCAN) { buzzer(false); return; }               // silent while scanning (no movement chirp)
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
.alert{background:#7c2d12;border-color:#f97316;color:#fff;animation:p .6s infinite}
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
 <span class="chip" id="mvc">Motion <b id="mv">-</b></span>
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
 <button id="bgr">&#8635; Relearn room</button>
</div>
<div class="bar"><span class="lbl">Range</span><span id="ranges"></span></div>
<div class="bar">
 <button id="prec">Precision: OFF</button>
 <span class="lbl">Air temp</span><input id="temp" type="number" min="-10" max="50" step="1"><span class="lbl">&deg;C</span>
 <button id="setT">Set</button>
</div>
<p class="hint">Orange blips = MOVING (person / object that wasn't there). Tap a blip to lock it; "Lock nearest" prefers moving targets.
The first 3 sweeps learn the room - press "Relearn room" after moving the radar. Precision mode = finer steps (slower sweep).</p>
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
  const inWin=S.mode!=='scan'&&Math.abs(a-S.lock.a)<=S.win;
  if(S.m[i]){ctx.fillStyle='rgba(251,146,60,.95)';ctx.beginPath();ctx.arc(x,y,6*dpr,0,7);ctx.fill();   // moving target
   ctx.strokeStyle='rgba(251,146,60,.6)';ctx.lineWidth=dpr;ctx.beginPath();ctx.arc(x,y,(10+4*Math.sin(Date.now()/150))*dpr,0,7);ctx.stroke();return;}
  ctx.fillStyle=inWin?`rgba(248,113,113,${al})`:G(al);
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
 $('mv').textContent=S.learning?'learning room...':S.moving>0?(S.moving+' MOVING'):'none';
 $('mvc').className='chip'+(S.moving>0?' alert':'');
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
$('lockN').onclick=()=>{if(!S)return;let best=-1,bd=1e9,mv=S.m.some(x=>x);   // prefer moving targets
 S.d.forEach((mm,i)=>{if(mm>0&&mm<bd&&S.g[i]<100&&(!mv||S.m[i])){bd=mm;best=i*2;}});
 if(best>=0)post('/api/lock?angle='+best);else alert('No target in range yet');};
$('bgr').onclick=()=>post('/api/bgreset');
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
  int movingCount = 0;
  for (int i = 0; i < NPTS; i++) if (movingUntil[i] > now) movingCount++;
  j += F(",\"learning\":"); j += learnSweeps < LEARN_SWEEPS ? F("true") : F("false");
  j += F(",\"moving\":"); j += movingCount;
  j += F(",\"m\":[");                     // 1 = moving target in this cell
  for (int i = 0; i < NPTS; i++) { if (i) j += ','; j += movingUntil[i] > now ? '1' : '0'; }
  j += ']';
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
  resetBackground();                          // start learning the room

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
  server.on("/api/bgreset", [] { resetBackground(); server.send(200, "application/json", F("{\"ok\":true}")); });
  server.onNotFound([] { server.send(404, "text/plain", "Not found"); });
  server.begin();

  buzzer(true); delay(80); buzzer(false);     // startup chirp
  Serial.printf("[READY] Radar UI at http://192.168.4.1/  (range %d cm, air %.0f C)\n", rangeCm, airTempC);
  phase = MOVE;
}

void loop() {
  server.handleClient();
  radarStep();
  updateBuzzer();

  static uint32_t tLog = 0;                   // sensor status on USB serial every 3 s
  if (millis() - tLog > 3000) {
    tLog = millis();
    int mv = 0; for (int i = 0; i < NPTS; i++) if (movingUntil[i] > millis()) mv++;
    Serial.printf("[SONR] angle %3d  echo rate %3d%%  last %.1f cm  mode %s  %s  moving %d  raw %lu us\n",
                  curAngle, (int)(echoRatePct + 0.5f), lastReadingMm / 10.0f, MODE_NAME[mode],
                  learnSweeps < LEARN_SWEEPS ? "learning" : "watching", mv, (unsigned long)echoWidth);
  }

  static int lastClients = -1;
  static uint32_t tc = 0;
  if (millis() - tc > 500) {
    tc = millis();
    int n = WiFi.softAPgetStationNum();
    if (n != lastClients) { Serial.printf("[STA ] Wi-Fi clients: %d\n", n); lastClients = n; }
  }
  yield();
}
