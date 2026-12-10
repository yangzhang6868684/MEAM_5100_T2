/*
  MEAM 5100 Final Project - Team 2 simple right-wall follower
  Derived from M7_30cm (web page, TopHat, IR, ToF, safety and CSV unchanged).
  Navigation: SimpleWall.h only. No map, no pose estimate; encoders give
  local heading and travel for straight holds, corners and backups.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include "TopHatState.h"
#include "TofSensors.h"
#include "SimpleWall.h"
#include "ViveNav.h"
#include "Encoders.h"
#include "RouteLog.h"
#include "ControlLink.h"
#include "ViveReceiver.h"
#include "ViveCollectionPage.h"
#include "FieldMapPage.h"
#include "WhiskerServos.h"
#include <esp_random.h>
#include <lwip/sockets.h>
#include <errno.h>

// A ToF sample usable by the route: an echo or a valid "open" return, at most 350 ms old.
// Defined before any function so Arduino's generated prototypes can name it.
struct Range {
  int mm;
  uint32_t stamp;
  bool echoOrOpen;
  bool ready(uint32_t now) const {return echoOrOpen && now-stamp<=350;}
};

// --- Wi-Fi & Network Settings ---
const bool USE_AP_MODE = true;                // true = ESP32 hosts its own Wi-Fi AP
// true: local test SP controls motion (physical TopHat still receives its reports).
// false: the physical TopHat SP controls motion (competition rules).
constexpr bool AUTONOMOUS_BENCH_TEST = false;
// TEMPORARY, testing only: true = SP never stops the car (TopHat still gets its reports).
// Set back to false before the competition.
constexpr bool UNLIMITED_SP = false;
// What is reported to the TopHat as Wi-Fi use (team decision 2026-12-09): the driver's own operations only.
// One count per change of driving direction, servo command, STOP and Enable control. Nothing counts for:
// requests that only read the state (the page polls it all the time), repeats of the same direction, and
// everything automated: started runs (/goto, /lap) and the commands a page macro sends by itself (beacon
// find / read / score, grab and high-goal macros), which the page marks with a last "&auto=1".
// false: every HTTP request counts.
constexpr bool SP_COUNTS_ACTIONS_ONLY = true;
// TopHat link lost (team decision 2026-12-09, after an evening of a TopHat connector that came and went):
// the car keeps driving. It stops only when the TopHat itself says SP 0, and then serves the 15 s bench.
// With the link up this is the normal rule; with the link down the counts wait in pendingReport and are
// reported when the TopHat answers again. false: no fresh SP reply means no driving.
constexpr bool DRIVE_WITHOUT_TOPHAT = false;
const IPAddress STA_IP(192, 168, 1, 169);     // static IP for Yang Zhang
const IPAddress STA_GATEWAY(192, 168, 1, 1);
const IPAddress STA_SUBNET(255, 255, 255, 0);

#include "wifi_secrets.h"

// --- Motor Pins & Timing Parameters ---
// GPIO4 and GPIO21 are left unused for the wheel encoders
const int L_PWM = 18, L_IN1 = 16, L_IN2 = 17;
const int R_PWM = 14, R_IN1 = 12, R_IN2 = 13;
const bool L_IN1_HIGH_FOR_FORWARD = true;
const bool R_IN1_HIGH_FOR_FORWARD = false;

const int MAX_PWM = 255;
const int MAX_DUTY_PERCENT = MAX_PWM * 100 / 255;
const uint32_t PWM_FREQUENCY = 10000;
const uint32_t COMMAND_TIMEOUT_MS = 700;     // stop if no fresh /drive request arrives
const uint32_t MOTOR_STEP_MS = 10;
const int PWM_STEP = 4;                      // ramp step per tick for soft start
const uint32_t REVERSE_PAUSE_MS = 250;       // brief pause at 0 before flipping direction
const uint32_t HTTP_TIMEOUT_MS = 350;

// --- IR Beacon Detection (GPIO38) ---
constexpr int IR_PIN = 38;
constexpr uint32_t IR_TIMEOUT_US = 100000;
constexpr uint32_t IR_CLASSIFICATION_VALID_US = 150000;
constexpr uint8_t IR_CONFIRM_PERIODS = 3;
constexpr uint32_t IR_GLITCH_GAP_US = 300;
volatile uint32_t irLastEdgeUs = 0, irPeriodStartUs = 0;
volatile uint32_t irPeriodSumUs = 0, irConfirmedPeriodUs = 0;
volatile uint32_t irLastConfirmedUs = 0;
volatile bool irHaveEdge = false;
volatile uint16_t irCandidateHz = 0, irConfirmedHz = 0;
volatile uint16_t irSeenHz = 0;   // last confirmed beacon, kept after it is out of view (beacon search while turning)
volatile uint8_t irConsecutive = 0;

void ARDUINO_ISR_ATTR expireIRClassification(uint32_t now){
  if(irConfirmedHz && now - irLastConfirmedUs >= IR_CLASSIFICATION_VALID_US){
    irConfirmedHz = 0;
    irConsecutive = 0;
  }
}

void ARDUINO_ISR_ATTR onIREdge(){
  const uint32_t now = micros();
  const uint32_t rawGap = now - irLastEdgeUs;
  irLastEdgeUs = now;
  // Keep the first edge of a burst. Compare with the previous RAW edge so
  // sustained high-frequency chatter cannot be divided down into a beacon.
  if(irHaveEdge && rawGap < IR_GLITCH_GAP_US) return;
  const uint32_t period = now - irPeriodStartUs;
  irPeriodStartUs = now;
  if(!irHaveEdge || period >= IR_TIMEOUT_US){
    irHaveEdge = true;
    irCandidateHz = 0;
    irConfirmedHz = 0;
    irConsecutive = 0;
    return;
  }
  expireIRClassification(now);
  // Frequency tolerance is +/-5%. Round 1e6/f inward to whole microseconds.
  uint16_t hz = 0;
  if(period >= 38096 && period <= 42105) hz = 25;       // 23.75 to 26.25 Hz
  else if(period >= 1439 && period <= 1590) hz = 662;   // 628.9 to 695.1 Hz
  if(hz != irCandidateHz){
    irCandidateHz = hz;
    irConsecutive = 0;
  }
  if(!irConsecutive) irPeriodSumUs = 0;
  irPeriodSumUs = irPeriodSumUs + period;
  irConsecutive = irConsecutive + 1;
  if(irConsecutive == IR_CONFIRM_PERIODS){
    irConfirmedHz = hz;
    if(hz){
      irLastConfirmedUs = now;
      irSeenHz = hz;
      irConfirmedPeriodUs = (irPeriodSumUs + IR_CONFIRM_PERIODS/2) / IR_CONFIRM_PERIODS;
    }
    irConsecutive = 0;
  }
}

uint16_t readBeaconHz(uint32_t &periodUs, bool &hasEdges){
  // Safely read ISR state and clear it if the signal has timed out
  noInterrupts();
  const uint32_t now = micros();
  if(irHaveEdge && now - irLastEdgeUs >= IR_TIMEOUT_US){
    irHaveEdge = false;
    irConfirmedHz = 0;
  }
  expireIRClassification(now);
  hasEdges = irHaveEdge;
  periodUs = irConfirmedHz ? irConfirmedPeriodUs : 0;
  const uint16_t hz = irConfirmedHz;
  interrupts();
  return hz;
}

// --- Web Control Interface ---
const char body[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Team 2 - Final Project</title>
<style>
body{font-family:Arial,sans-serif;max-width:520px;margin:20px auto;padding:16px;line-height:1.5}
button{font:inherit;padding:15px;border:1px solid #aaa;border-radius:6px;touch-action:none;user-select:none}
.grid{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px;margin:18px 0}
#stop{background:#a51515;color:white;font-weight:bold}button:active{filter:brightness(.85)}
input{width:100%}#state{white-space:pre-wrap;background:#f1f1f1;padding:12px}
.note{font-size:.9em;color:#555}
</style></head><body>
<h2>Team 2 - Final Project Driving</h2>
<p><b>Open-loop PWM duty, not measured RPM.</b></p>
<p id="connection">Connecting...</p>
<button id="arm" disabled>Enable control</button>
<label><p>Requested duty: <b id="dutyLabel">25%</b></p>
<input id="duty" type="range" min="0" max="100" value="25"></label>
<div class="grid"><span></span><button data-dir="F">Forward</button><span></span>
<button data-dir="L">Turn left</button><button id="stop">STOP</button>
<button data-dir="R">Turn right</button><span></span>
<button data-dir="B">Backward</button><span></span></div>
<p>Hold a direction button to drive. Release to stop.</p>
<p>Xbox left stick: press down (L3) = Enable control; up / down / left / right = Forward / Backward / Turn left / Turn right, diagonals = curve (inner wheel at half speed), released = stop.
Buttons: see the controller map at the bottom of this page. Duty from the slider.<br><strong id="pad">Waiting for controller</strong></p>
<select id="route" aria-label="Reverse start route"><option value="lap">Simple right wall</option></select>
<button id="lap" disabled>Start selected route</button>
<span id="lapState">Idle</span>
<p class="note">Simple right wall. Front, right-front and right-rear ToF plus wheel encoders. All route PWM 255/255 (100% duty), wall target 150 mm, runs until STOP. Manual duty applies to the arrow buttons.</p>
<p id="testNote" class="note" hidden>Autonomous test: a started route continues on board if Wi-Fi disconnects. Web STOP requires a connection. USB serial STOP: s.</p>
<p><a href="/route-log.csv" download>Download last run (CSV)</a> · Save after stopping, before the next route or reset.</p>
<button id="refresh">Refresh status</button>
<span id="updated">Waiting for board status</span>
<p id="telemetry" role="status">Connecting to live sensors...</p>
<p id="beaconMark" style="font-weight:bold;font-size:1.2em;padding:6px;background:#eee">Beacon: not identified yet</p>
<p><button id="beaconFind" type="button">1 Find beacon (by Vive to the find point, then one turn, stop when identified)</button>
<button id="beaconRead" type="button">2 Read beacon (standing still, 2 s)</button>
<button id="beaconGo" type="button">3 Score (25 Hz: low goal. 662 Hz: C3-C4 point, square up, high goal)</button></p>
<p>IR beacon: <strong id="beacon" aria-live="polite">Connecting...</strong>
<span id="irMeasured"></span></p>
<p>Vive position (GPIO10): <strong id="vive">Waiting for reading</strong></p>
<canvas id="fieldMap" width="480" height="226" style="max-width:100%;border:1px solid #ccc"></canvas>
<p>Field position: <strong id="fieldPos">Waiting for Vive</strong>
<button id="fitEdit" type="button">Set Vive fit</button>
<a href="/map" target="_blank" rel="noopener">Full field map</a></p>
<p>Vive target: X <input id="navX" type="number" min="1000" max="8000" style="width:6em">
Y <input id="navY" type="number" min="1000" max="8000" style="width:6em"> us
<button id="navGo" type="button">Go to Vive target</button>
<br>
Go to a goal by Vive, then GPIO8 lower (−70°, grip opens). Low goals: the lift (GPIO3) stays as you set it. High goals: the lift goes to GPIO3 upper (90°, held) for the climb and to GPIO3 lower (30°) only on the ramp top between the two high goals.
<br>Start (which way the nose points, not where the car stands): <select id="startHeading"><option value="goal">auto: car square, nose along its first straight (the first 20 cm by Vive settle which way)</option><option value="-90">midfield, nose to the red end (near wall C1–C2)</option><option value="90">midfield, nose to the blue end (far wall C3–C4)</option><option value="-90">nose to the near wall (C1–C2)</option><option value="90">nose to the far wall (C3–C4)</option><option value="180">nose to the ramp side</option><option value="0">nose to the right long wall</option><option value="">unknown (it drives to find out, and goes round things)</option></select>
<button id="scoreRed" type="button">Red low goal</button>
<button id="scoreBlue" type="button">Blue low goal</button>
<button id="scoreRedHigh" type="button">Red high goal</button>
<button id="scoreBlueHigh" type="button">Blue high goal</button><br>
<label><input id="wallHigh" type="checkbox" checked> high goals by wall following: right side on the wall, along the far wall, up the ramp; Vive stops the car at the goal</label><br>
<label><input id="wallLow" type="checkbox"> low goals by wall following: right side on the end wall of the goal; Vive stops the car at the goal</label><br>
Beacon: put the car near a low goal with its nose up the field. It drives to midfield (right lane), turns on the spot (up to 20 s) until the IR beacon is read, and stops. With “then score” it goes on to that kind of goal (662 Hz: high, 25 Hz: low), pushes in and opens the grip. Put the lift at GPIO3 upper (90°) before starting: for a low goal it stays there, for a high goal it goes to GPIO3 lower (30°) on the ramp top between the two high goals.
<label><input id="beaconStart" type="checkbox" checked> read the beacon at the start: put the car on the blue side, square, nose to the near wall (C1–C2), nothing within 30 cm ahead. Put the lift low by hand first (a raised lift hides the IR receiver). The car drives straight on at 80% into the area beside the beacon, then turns slowly on the spot (up to 20 s); the first beacon reading at any moment ends that. Then the lift goes to GPIO3 upper and the car scores by Vive (not by wall following): 25 Hz low goal, 662 Hz high goal</label><br>
Goal: <select id="beaconSide"><option value="red">red</option><option value="blue">blue</option><option value="near">nearer one</option></select>
<label><input id="beaconScore" type="checkbox" checked> then score</label>
<button id="beaconRun" type="button">Beacon: find, read, score</button><br>
<span id="navState" class="note">Enable control, type the target Vive reading, press Go. Floor only (no ramp): path at 100% duty, final correction at 50%.</span></p>
<p><a href="/vive-collect" target="_blank" rel="noopener">Vive sampling · points 1–7</a></p>
<p>Front ToF (GPIO6): <strong id="tof6">Waiting...</strong><br>
Right-rear ToF (GPIO15): <strong id="tof15">Waiting...</strong><br>
Right-front ToF (GPIO7): <strong id="tof7">Waiting...</strong></p>
<fieldset id="servos" class="servos" disabled><legend>Gripper servos</legend>
<p>Lift (GPIO3): <button data-servo="2" data-fixed="90">GPIO3 upper (90°)</button>
<button data-servo="2" data-fixed="30">GPIO3 lower (30°)</button></p>
<p>Grip (GPIO8): <button data-servo="1" data-fixed="-20">GPIO8 upper (−20°)</button>
<button data-servo="1" data-fixed="-70">GPIO8 lower (−70°)</button>
<button data-servo="1" data-fixed="-20" data-hold="1">GPIO8 keep torque (−20°, PWM stays on)</button></p>
<p><button id="highGoal" type="button">High goal: release, lift down, spin one turn</button></p>
<p class="note">Xbox: Y = GPIO3 upper (90°), A = GPIO3 lower (30°), X = GPIO8 lower (−70°), B = GPIO8 upper (−20°, the pulse ends after the move),
press the right stick (R3) = GPIO8 keep torque: −20° with the pulse left on (also through STOP) until GPIO8 upper or lower is pressed.
On the board GPIO3 is limited to 30…90° and GPIO8 to −70…−20°.</p>
</fieldset>
<fieldset id="whiskers" class="servos" disabled><legend>Whisker servos</legend>
<label for="whiskerAngle">Target angle: <output id="whiskerLabel" for="whiskerAngle">0°</output></label>
<input id="whiskerAngle" type="range" min="-90" max="90" step="1" value="0">
<p>Apply angle to <button data-servo="4" data-angle="whiskerAngle">Left (GPIO9)</button>
<button data-servo="8" data-angle="whiskerAngle">Right (GPIO11)</button></p>
<p class="note">Xbox: LT = GPIO9 +90°, LB = GPIO9 −90°, RT = GPIO11 +90°, RB = GPIO11 −90°</p>
</fieldset>
<p id="servoResult" aria-live="polite"></p>
<p>TopHat: <strong id="hat">Waiting for first report</strong></p>
<p id="testSpRow" hidden>Local test SP: <strong id="testSp"></strong>
<button id="resetSp" type="button">Reset test SP to 100</button></p>
<p id="traffic">Waiting for packet count...</p>
<pre id="state">Waiting for board state...</pre>
<p class="note">Manual turns pivot in place with the wheels spinning in opposite directions.
After a timeout or STOP, explicitly enable control again. Use one controller tab only.</p>
<h3>Xbox controller map</h3>
<svg viewBox="0 76 600 292" width="100%" role="img" aria-label="Xbox controller map: LT GPIO9 +90, LB GPIO9 -90, RT GPIO11 +90, RB GPIO11 -90, Y lift 90, A lift 30, X grip -70, B grip -20, left stick drive, L3 enable, R3 grip keep torque, D-pad up pick macro" font-family="Arial,sans-serif" font-size="13">
<g fill="none" stroke="#999">
<path d="M150,94H170M150,126H160M450,94H430M450,126H440M188,185H80M80,224L196,201M410,156L485,148M433,180L485,170M411,210L485,214M377,196L380,236H485M345,257V340M255,252V320"/>
</g>
<rect x="170" y="88" width="60" height="28" rx="8" fill="#ccc" stroke="#555"/>
<rect x="370" y="88" width="60" height="28" rx="8" fill="#ccc" stroke="#555"/>
<rect x="160" y="120" width="80" height="12" rx="6" fill="#ddd" stroke="#555"/>
<rect x="360" y="120" width="80" height="12" rx="6" fill="#ddd" stroke="#555"/>
<path d="M190,140Q300,120 410,140Q460,148 472,200L495,290Q502,325 470,328Q445,330 428,300L400,260Q300,248 200,260L172,300Q155,330 130,328Q98,325 105,290L128,200Q140,148 190,140Z" fill="#eee" stroke="#555" stroke-width="2"/>
<circle cx="210" cy="185" r="22" fill="#bbb" stroke="#555"/>
<circle cx="345" cy="235" r="22" fill="#bbb" stroke="#555"/>
<path d="M248,220h14v8h8v14h-8v8h-14v-8h-8v-14h8z" fill="#bbb" stroke="#555"/>
<circle cx="275" cy="170" r="6" fill="#ccc" stroke="#555"/>
<circle cx="325" cy="170" r="6" fill="#ccc" stroke="#555"/>
<g stroke="#333" font-weight="bold" text-anchor="middle" font-size="12">
<circle cx="400" cy="162" r="11" fill="#e5b800"/><circle cx="377" cy="185" r="11" fill="#2a6fdb"/>
<circle cx="423" cy="185" r="11" fill="#d33"/><circle cx="400" cy="208" r="11" fill="#2a9d3a"/>
<g fill="#fff" stroke="none"><text x="400" y="166">Y</text><text x="377" y="189">X</text><text x="423" y="189">B</text><text x="400" y="212">A</text></g>
</g>
<text x="20" y="98">LT: GPIO9 +90°</text>
<text x="20" y="130">LB: GPIO9 −90°</text>
<text x="580" y="98" text-anchor="end">RT: GPIO11 +90°</text>
<text x="580" y="130" text-anchor="end">RB: GPIO11 −90°</text>
<text x="8" y="182">Left stick:</text>
<text x="8" y="198">drive, 8 ways</text>
<text x="8" y="218">Press (L3):</text>
<text x="8" y="234">Enable</text>
<text x="488" y="152">Y: lift 90°</text>
<text x="488" y="180">B: grip −20°</text>
<text x="488" y="218">A: lift 30°</text>
<text x="488" y="240">X: grip −70°</text>
<text x="255" y="334" text-anchor="middle">D-pad up: pick (clamp, lift up)</text>
<text x="380" y="356" text-anchor="middle">Press right stick (R3): grip keep torque</text>
</svg>
<p class="note">Standard browser Gamepad mapping. Lift = GPIO3 (limited to 30…90°), grip = GPIO8 (limited to −70…−20°). D-pad up runs the pick macro (grip −20°, then lift 30° hold, 0.6 s apart; start with the open grip around the cube). D-pad down runs the high-goal macro (grip −70°, lift 90°, then one turn to the left on the spot, measured by the wheel encoders). View, Menu and the other D-pad directions are unused. Servo buttons work only after Enable control.</p>
<script>
const $=id=>document.getElementById(id);
let token=0, seq=0, servoSeq=0, direction='S', pointer=null;
const DRIVE_REPEAT_MS=300;
let driveTimer;
let lastRenderedDriveSeq=0;
let uiGeneration=0;
let arming=false;
let testMode=false, routeRunning=false;
$('duty').oninput=()=>{$('dutyLabel').textContent=$('duty').value+'%';};
$('whiskerAngle').oninput=()=>{$('whiskerLabel').textContent=$('whiskerAngle').value+'\u00b0';};
let servoMaskReady=0;
const setServos=disabled=>document.querySelectorAll('.servos').forEach(f=>f.disabled=disabled);
async function request(url, method='GET') {
  const r=await fetch(url,{method,cache:'no-store'});
  const text=await r.text();
  if(!r.ok) throw new Error(text || ('HTTP '+r.status));
  return text;
}
function emergencyStop(message='Stopped and disarmed', manual=false, windowLeft=false) {
  clearInterval(driveTimer);
  uiGeneration++; token=0; direction='S'; pointer=null;
  setServos(true);
  $('lap').disabled=true;
  $('connection').textContent=message;
  // Notify the board; ESP32 command timeout acts as backup
  const generation=uiGeneration;
  fetch(manual?'/user-stop':windowLeft?'/window-left':'/stop',{method:'POST',cache:'no-store',keepalive:true})
    .then(r=>r.ok?r.json():null).then(s=>{
      if(s && generation===uiGeneration && !token && !arming)renderState(s);
    }).catch(()=>{});
}
$('arm').onclick=async()=>{
  if(token || arming) return;
  arming=true;
  const generation=uiGeneration;
  try {
    const data=JSON.parse(await request('/arm','POST'));
    if(generation!==uiGeneration) { emergencyStop(); return; }
    token=data.token; seq=0; servoSeq=0; lastRenderedDriveSeq=0;
    $('arm').disabled=true;
    setServos(false);
    $('lap').disabled=false;
    $('connection').textContent='Control enabled. Hold a direction button.';
  } catch(e) { $('connection').textContent='Enable failed: '+e.message; }
  finally { arming=false; }
};
$('lap').onclick=async()=>{
  if (!token || pointer!==null) return;
  const generation=uiGeneration;
  $('lap').disabled=true;
  try {
    const result=await request('/'+$('route').value+'?t='+token,'POST');
    if (generation===uiGeneration) renderState(JSON.parse(result));
  } catch(e) {
    if (generation===uiGeneration) { await refreshState(); $('connection').textContent=e.message; }
  }
};
// angle null = release (no pulse); suffix '&h=1' = hold the pulse until a release
async function sendServo(mask,angle,label,suffix=''){
  if(!token)return;
  const myToken=token, mySeq=++servoSeq;
  try {
    const result=await request('/servo?t='+myToken+'&q='+mySeq+'&i='+mask+
                               (angle===null?'':'&a='+angle)+suffix+(macroRunning?'&auto=1':''),'POST');
    if(token===myToken && mySeq===servoSeq){
      renderState(JSON.parse(result));
      $('servoResult').textContent='Last command: '+label+(angle===null?'':' '+angle+'\u00b0');
    }
  } catch(e) {
    if(token===myToken && mySeq===servoSeq)$('servoResult').textContent='Servo: '+e.message;
  }
}
document.querySelectorAll('[data-servo]').forEach(button=>{
  // data-fixed: a button for one set angle (data-hold keeps the pulse on); data-angle: angle from a slider
  const fixed=button.dataset.fixed;
  button.onclick=()=>fixed!==undefined
    ? sendServo(button.dataset.servo,fixed,'GPIO'+(button.dataset.servo==='1'?8:3),button.dataset.hold?'&h=1':'')
    : sendServo(button.dataset.servo,$(button.dataset.angle).value,button.textContent);
});
// One /drive request at a time: the board serves one HTTP client at a time, and requests that
// pile up time out and disarm the page. A newer direction waits and goes out next (latest wins).
let driveBusy=false, drivePending=null;
// Manual driving (team, 2026-12-09): the slider goes up to MANUAL_MAX_PERCENT (100: full duty), and a turn on the spot
// (L, R: buttons, keys and gamepad) always runs at MANUAL_TURN_PERCENT, whatever the slider says.
const MANUAL_MAX_PERCENT=100, MANUAL_TURN_PERCENT=80;
async function sendDirection(d, percent=null) {   // percent: duty; null = manual (slider, turns at 80%)
  if(percent===null)percent=d==='L' || d==='R' ? Math.min(MANUAL_TURN_PERCENT,+$('duty').max) : $('duty').value;
  if(!token) return;
  if(driveBusy){drivePending=[d,percent];return;}
  driveBusy=true;
  const myToken=token, mySeq=++seq, generation=uiGeneration;
  try {
    const result=await request('/drive?t='+myToken+'&q='+mySeq+'&d='+d+
                               '&p='+(d==='S'?0:percent)+(macroRunning?'&auto=1':''),'POST');
    if(generation===uiGeneration && token===myToken && mySeq>lastRenderedDriveSeq){
      renderState(JSON.parse(result));
      lastRenderedDriveSeq=mySeq;
    }
  } catch(e) {
    // Ignore errors from older requests if a newer command already went out
    if(generation===uiGeneration && token===myToken && seq===mySeq) emergencyStop('Command failed: '+e.message);
  } finally {
    driveBusy=false;
    const next=drivePending;
    drivePending=null;
    if(next!==null && token)sendDirection(...next);
  }
}
function release() {
  clearInterval(driveTimer);
  if(direction==='S') return;
  direction='S'; pointer=null; sendDirection('S');
}
document.querySelectorAll('[data-dir]').forEach(button=>{
  button.onpointerdown=e=>{
    e.preventDefault();
    if(!token || pointer!==null) return;
    pointer=e.pointerId; direction=button.dataset.dir;
    button.setPointerCapture(e.pointerId); sendDirection(direction);
    driveTimer=setInterval(()=>sendDirection(direction),DRIVE_REPEAT_MS);
  };
  button.onpointerup=release;
  button.onpointercancel=release;
  button.onlostpointercapture=release;
});
$('stop').onclick=()=>emergencyStop('Stopped and disarmed',true);
function stopBrowserOnExit(){
  if((token || arming) && !(testMode && routeRunning))emergencyStop('Window left: stopped',false,true);
}
window.addEventListener('blur',stopBrowserOnExit);
window.addEventListener('pagehide',stopBrowserOnExit);
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopBrowserOnExit();});
window.addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();if(!e.repeat)emergencyStop('Stopped and disarmed',true);}});
// Xbox controller (browser Gamepad API): left stick in 8 directions -> F/B/L/R and diagonals Q/E/Z/C
// through the same /drive commands as the buttons; stick released -> stop at once.
// After enabling control the stick must pass through centre before it drives.
// Pressing the left stick down (L3) is the same as the Enable control button.
// Face buttons and bumpers/triggers move the servos once per press (standard mapping indices).
const PAD_DEADZONE=0.35;
let padDir='S';
const PAD_SERVO=[ // [button index, servo mask, angle (null = release), name, query suffix]
  [3,2,90,'Y (GPIO3)'],[0,2,30,'A (GPIO3)'],[2,1,-70,'X (GPIO8)'],[1,1,-20,'B (GPIO8)'],
  [11,1,-20,'R3 (GPIO8, keep torque)','&h=1'],
  [6,4,90,'LT (GPIO9)'],[4,4,-90,'LB (GPIO9)'],[7,8,90,'RT (GPIO11)'],[5,8,-90,'RB (GPIO11)']];
const padHeld=PAD_SERVO.map(()=>false);
const PAD_ENABLE=10;  // press the left stick (L3) = Enable control
let padEnableHeld=false;
// D-pad up: pick macro, with the open grip already around the cube. Clamp (-20), then lift up (30, hold).
// The grip pulse ends after the move (team, 2026-12-08: the grip stays tight without it).
const PAD_MACRO=12, MACRO_STEP_MS=600;
const PICK_STEPS=[[1,-20,'Macro: clamp'],[2,30,'Macro: lift up','&h=1']];
let padMacroHeld=false, macroRunning=false;
async function runPickMacro(){
  if(macroRunning || !token || $('servos').disabled || (servoMaskReady & 3)!==3)return;
  macroRunning=true;
  try {
    for(const [mask,angle,name,suffix] of PICK_STEPS){
      if(!token)break;  // STOP or disarm aborts the rest
      await sendServo(mask,angle,name,suffix);
      await new Promise(r=>setTimeout(r,MACRO_STEP_MS));
    }
  } finally { macroRunning=false; }
}
// D-pad down or the page button: high-goal macro, with the car at the goal on the ramp top.
// Open the grip, lower the lift to the bottom, then turn once on the spot (left) to sweep the cube off.
// One turn by the wheel encoders: (right - left) signed edges = 360 deg x 200 mm effective track
// / 80 mm wheel x 823.1 edges per wheel turn. SPIN_MAX_MS ends it if the wheels cannot turn.
const PAD_HIGH=13, SPIN_EDGES=4115, SPIN_PERCENT=70, SPIN_MAX_MS=8000;
let padHighHeld=false;
async function runHighGoalMacro(){
  if(macroRunning || !token || $('servos').disabled || (servoMaskReady & 3)!==3)return;
  macroRunning=true;
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  try {
    await sendServo(1,-70,'High goal: open grip'); await wait(MACRO_STEP_MS);
    if(token){await sendServo(2,90,'High goal: lift down'); await wait(MACRO_STEP_MS);}
    const percent=Math.min(SPIN_PERCENT,+$('duty').max), end=Date.now()+SPIN_MAX_MS;
    let first=null;
    while(token && Date.now()<end){   // STOP or disarm ends it
      sendDirection('L',percent);
      try {
        const c=JSON.parse(await request('/m7-state')).signed_counts, turn=c[1]-c[0];
        if(first===null)first=turn;
        else if(Math.abs(turn-first)>=SPIN_EDGES)break;
      } catch(e) {}
      await wait(150);
    }
    if(token)sendDirection('S');
  } finally { macroRunning=false; }
}
$('highGoal').onclick=runHighGoalMacro;
function pollPadServos(pad){
  const enableBtn=pad.buttons[PAD_ENABLE], enableDown=!!enableBtn && enableBtn.pressed;
  if(enableDown && !padEnableHeld && !token && !arming && !$('arm').disabled)$('arm').onclick();
  padEnableHeld=enableDown;
  const macroBtn=pad.buttons[PAD_MACRO], macroDown=!!macroBtn && macroBtn.pressed;
  if(macroDown && !padMacroHeld)runPickMacro();
  padMacroHeld=macroDown;
  const highBtn=pad.buttons[PAD_HIGH], highDown=!!highBtn && highBtn.pressed;
  if(highDown && !padHighHeld)runHighGoalMacro();
  padHighHeld=highDown;
  PAD_SERVO.forEach(([b,mask,angle,name,suffix],k)=>{
    const btn=pad.buttons[b], down=!!btn && (btn.pressed || btn.value>0.5);
    if(down && !padHeld[k] && token && !$('servos').disabled && (servoMaskReady & mask)===mask)
      sendServo(mask,angle,name,suffix);
    padHeld[k]=down;
  });
}
// 8 directions of 45 deg each. Diagonals: Q forward-left, E forward-right, Z back-left, C back-right
// (the board runs the inner wheel at half duty). Each change of sector is one /drive request.
const PAD_DIRS=['R','E','F','Q','L','Z','B','C'];
function padDirection(x,y){
  if(Math.max(Math.abs(x),Math.abs(y))<PAD_DEADZONE)return 'S';
  const deg=Math.atan2(-y,x)*180/Math.PI;  // 0 = right, 90 = up
  return PAD_DIRS[(Math.round(deg/45)+8)%8];
}
function pollPad(){
  let pad=null;
  try{pad=Array.from(navigator.getGamepads()).find(p=>p&&p.connected)||null;}
  catch(e){$('pad').textContent='Gamepad not available on this page';}
  const d=pad?padDirection(pad.axes[0]||0,pad.axes[1]||0):'S';
  if(pad)$('pad').textContent=(pad.id.split('(')[0].trim()||'Controller')+' | stick '+d+(token?'':' | enable control first');
  else if(navigator.getGamepads)$('pad').textContent='No controller: plug it in, then press any button';
  if(pad)pollPadServos(pad);
  if(d===padDir)return;
  padDir=d;
  if(!token || pointer!==null || routeRunning)return;
  clearInterval(driveTimer);
  direction=d;
  sendDirection(d);
  if(d!=='S')driveTimer=setInterval(()=>sendDirection(direction),DRIVE_REPEAT_MS);
}
setInterval(pollPad,50);
let statusBusy=false;
async function refreshState(){
  if(statusBusy || document.hidden) return;
  statusBusy=true;
  const polledToken=token, generation=uiGeneration;
  try {
    const s=JSON.parse(await request('/state'));
    if(generation!==uiGeneration || polledToken!==token)return;
    if(token && !s.armed){
      clearInterval(driveTimer);
      uiGeneration++; token=0; direction='S'; pointer=null;
    }
    renderState(s);
  } catch(e){ $('connection').textContent='Connection lost: '+e.message; $('vive').textContent='Connection lost'; setServos(true); $('arm').disabled=true; $('hat').textContent='Connection lost'; $('traffic').textContent=''; }
  finally{statusBusy=false;}
}
function renderState(s){
    testMode=s.benchTest;
    $('testSpRow').hidden=!testMode;
    if(testMode)showTestSp(s.testSp,s.armed);
    $('testNote').hidden=!testMode;
    routeRunning=s.lap;
    $('lap').disabled=!token || !s.armed || s.lap || !s.hatReady;
    showLap(s.routeLeg,s.lapCorners,s.reason,s.turnMs);
    document.querySelectorAll('[data-dir]').forEach(b=>b.disabled=s.lap);
    $('arm').disabled=!s.hatReady || s.armed;
    setServos(!token || !s.armed || !s.hatReady);
    servoMaskReady=s.servoMask;
    document.querySelectorAll('[data-servo]').forEach(b=>{
      const mask=Number(b.dataset.servo);
      b.disabled=(s.servoMask & mask)!==mask;
    });
    $('vive').textContent=s.viveX && s.viveY ? 'X '+s.viveX+' / Y '+s.viveY : 'No lock';
    showCar(s.viveX,s.viveY);
    $('updated').textContent='Last reading: '+new Date().toLocaleTimeString();
    $('hat').textContent='SP '+(s.sp===null?'unknown':s.sp)+' | '+s.hatStatus+
      (s.hatWireError?' (Wire '+s.hatWireError+')':'')+
      (s.benchMs?' ('+Math.ceil(s.benchMs/1000)+' s)':'');
    $('traffic').textContent='Last 500 ms: '+s.actions+' driver actions, '+s.rx+' HTTP requests | TopHat report: '+
      (s.report===null?'no confirmed write':s.report)+
      (s.pendingReport?' | Pending: '+s.pendingReport:'')+
      (s.uncertainTotal?' | Delivery uncertain since boot: '+s.uncertainTotal:'');
    $('duty').max=Math.min(s.maxPercent,MANUAL_MAX_PERCENT);
    $('state').textContent='Armed: '+s.armed+'\nRequested PWM L/R: '+s.targetL+' / '+s.targetR+
      '\nApplied PWM L/R: '+s.left+' / '+s.right+'\nState: '+s.reason;
    if(!token) $('connection').textContent='Connected. '+s.reason;
}
$('refresh').onclick=refreshState;
function showTestSp(points,armed){
  $('testSp').textContent=points;
  if(!armed && token){
    clearInterval(driveTimer);
    uiGeneration++; token=0; direction='S'; pointer=null;
    setServos(true);
    $('lap').disabled=true;
    $('connection').textContent='Disarmed. Enable control to drive.';
  }
  $('arm').disabled=armed || !points || arming;
}
$('resetSp').onclick=async()=>{
  $('resetSp').disabled=true;
  try { renderState(JSON.parse(await request('/reset-test-sp','POST'))); }
  catch(e){ $('connection').textContent='Reset failed: '+e.message; }
  finally{ $('resetSp').disabled=false; }
};
refreshState();
const irEvents = new EventSource('/drive-events');
irEvents.addEventListener('test-sp',event=>{
  const [points,armed]=JSON.parse(event.data);
  if(testMode)showTestSp(points,Boolean(armed));
});
// TopHat state pushed by the board on change. Frames on the open stream are not HTTP requests,
// so this costs no SP; it re-enables the page when SP comes back without a refresh.
irEvents.addEventListener('hat',event=>{
  const [sp,ready,armed,benchS,status]=JSON.parse(event.data);
  if(token && !armed){
    clearInterval(driveTimer);
    uiGeneration++; token=0; direction='S'; pointer=null;
    $('connection').textContent='Disarmed. Enable control to drive.';
  }
  $('hat').textContent='SP '+(sp<0?'unknown':sp)+' | '+status+(benchS?' ('+benchS+' s)':'');
  if(!testMode)$('arm').disabled=!ready || armed || arming;
  $('lap').disabled=!token || !armed || routeRunning || !ready;
  setServos(!token || !armed || !ready);
});
irEvents.onopen=()=>{ $('telemetry').textContent='Live sensor connection open'; refreshState(); };
irEvents.addEventListener('vive',event=>{
  const [x,y]=JSON.parse(event.data);
  $('vive').textContent=x && y ? 'X '+x+' / Y '+y+' us' : 'No lock';
  showCar(x,y);
});
// --- Live field map (top-down). Team frame in metres: u from the outer wall, v from the near wall.
// The fit maps tan(sweep angle) to the floor; it changes when the base station is moved. Take the 9
// numbers of "H" from ViveCalibration/data/vive_floor_fit_latest.json; "Set Vive fit" stores them in
// this browser, so a new fit needs no flashing.
const FIELD_W=1.524, FIELD_L=3.6576, RAMP_U=0.55, RAMP_V0=0.34, RAMP_V1=3.25;
let fitH=[0.014779,1.603686,0.890377,-1.598017,-0.041208,1.585213,-0.011614,-0.041938,1];  // 2026-12-10 10:34, four OUT corners read again
try{const saved=JSON.parse(localStorage.getItem('viveFit20261210a'));if(saved && saved.length===9)fitH=saved;}catch(e){}
let carPos=null, carFar=0, carTrail=[], navTarget=null;
function fieldOf(x,y){
  const a=Math.tan((x-4067)*Math.PI/8333.3), b=Math.tan((y-4067)*Math.PI/8333.3), w=fitH[6]*a+fitH[7]*b+fitH[8];
  return [(fitH[0]*a+fitH[1]*b+fitH[2])/w,(fitH[3]*a+fitH[4]*b+fitH[5])/w];
}
const mapScale=(480-44)/FIELD_L, mapXY=(u,v)=>[22+v*mapScale,22+u*mapScale];
function drawMap(){
  const c=$('fieldMap').getContext('2d'), [x0,y0]=mapXY(0,0), [x1,y1]=mapXY(FIELD_W,FIELD_L);
  c.clearRect(0,0,480,226);
  c.fillStyle='#f4f1ea';c.fillRect(x0,y0,x1-x0,y1-y0);
  const [rx0,ry0]=mapXY(0,RAMP_V0), [rx1,ry1]=mapXY(RAMP_U,RAMP_V1);
  c.fillStyle='#ddd5c3';c.fillRect(rx0,ry0,rx1-rx0,ry1-ry0);
  c.fillStyle='#c9a24a';   // high goals beside the rail: the car cannot pass them
  for(const [v0,v1] of [[1.35,1.70],[1.95,2.29]]){const [gx0,gy0]=mapXY(RAMP_U,v0),[gx1,gy1]=mapXY(0.93,v1);c.fillRect(gx0,gy0,gx1-gx0,gy1-gy0);}
  c.strokeStyle='#333';c.lineWidth=2;c.strokeRect(x0,y0,x1-x0,y1-y0);
  c.fillStyle='#333';c.font='11px sans-serif';
  c.textAlign='left';c.fillText('C1',x0,y0-6);c.fillText('C2',x0,y1+14);
  c.textAlign='right';c.fillText('C4',x1,y0-6);c.fillText('C3',x1,y1+14);
  c.textAlign='center';c.fillText('ramp',(rx0+rx1)/2,(ry0+ry1)/2+4);c.fillText('outer wall',(x0+x1)/2,y0-6);
  if(carTrail.length>1){
    c.strokeStyle='rgba(214,69,122,.5)';c.lineWidth=1.5;c.beginPath();
    carTrail.forEach((p,i)=>{const q=mapXY(p[0],p[1]);if(i)c.lineTo(q[0],q[1]);else c.moveTo(q[0],q[1]);});
    c.stroke();
  }
  if(navTarget){
    const q=mapXY(navTarget[0],navTarget[1]);
    c.strokeStyle='#1b6fd6';c.lineWidth=2;c.beginPath();c.moveTo(q[0]-6,q[1]-6);c.lineTo(q[0]+6,q[1]+6);
    c.moveTo(q[0]-6,q[1]+6);c.lineTo(q[0]+6,q[1]-6);c.stroke();
  }
  if(carPos){
    const q=mapXY(carPos[0],carPos[1]);
    c.beginPath();c.arc(q[0],q[1],6,0,7);c.fillStyle='#d6457a';c.fill();c.strokeStyle='#fff';c.stroke();
  }
}
function showCar(x,y){
  if(!x || !y){$('fieldPos').textContent='No Vive lock';drawMap();return;}
  const p=fieldOf(x,y);
  if(p[0]<-0.05 || p[0]>FIELD_W+0.05 || p[1]<-0.05 || p[1]>FIELD_L+0.05){  // chip sees the station from outside
    carPos=null;carTrail=[];carFar=0;$('fieldPos').textContent='Car is not on the field';drawMap();return;
  }
  // One far-off reading is an x/y swap; three in a row mean the car really moved.
  if(carPos && Math.hypot(p[0]-carPos[0],p[1]-carPos[1])>0.3 && carFar<2){carFar++;return;}
  carPos=p;carFar=0;
  carTrail.push(p);if(carTrail.length>400)carTrail.shift();
  const onRamp=p[0]<RAMP_U && p[1]>RAMP_V0 && p[1]<RAMP_V1;
  $('fieldPos').textContent='u '+p[0].toFixed(2)+' m, v '+p[1].toFixed(2)+' m'+(onRamp?' (ramp side: rough)':'');
  drawMap();
}
$('fitEdit').onclick=()=>{
  const text=prompt('Vive fit: 9 numbers of H, row by row',fitH.join(', '));
  if(text===null)return;
  const numbers=(text.match(/-?\d+\.?\d*(e-?\d+)?/gi)||[]).map(Number);
  if(numbers.length!==9){alert('Need exactly 9 numbers');return;}
  fitH=numbers;localStorage.setItem('viveFit20261210a',JSON.stringify(fitH));carPos=null;carTrail=[];drawMap();
};
// --- Vive navigation: the board plans and drives; the page only sends the target (and the fit).
function showTarget(){
  const x=Number($('navX').value), y=Number($('navY').value);
  navTarget=x>=1000 && y>=1000 ? fieldOf(x,y) : null;
  drawMap();
}
try{const t=JSON.parse(localStorage.getItem('navTarget'));if(t){$('navX').value=t[0];$('navY').value=t[1];}}catch(e){}
$('navX').oninput=$('navY').oninput=showTarget;
$('navGo').onclick=async()=>{
  if(!token){$('navState').textContent='Enable control first';return;}
  const x=Math.round($('navX').value), y=Math.round($('navY').value);
  localStorage.setItem('navTarget',JSON.stringify([x,y]));
  try {
    await request('/fit?h='+fitH.slice(0,8).map(n=>(n/fitH[8]).toFixed(6)).join(','),'POST');
    renderState(JSON.parse(await request('/goto?t='+token+'&x='+x+'&y='+y,'POST')));
    $('navState').textContent='Started';
  } catch(e){ $('navState').textContent=e.message; }
};
// Score: drive to the measured pose of a goal by Vive (low goals: in front of the opening, face the
// wall, push in; high goals: to the ramp end, up the ramp, face the rail, push in). At the goal the
// board opens the gripper (GPIO8 -70). The cube is loaded and the lift is set by hand beforehand.
[['scoreRed',0],['scoreBlue',1],['scoreRedHigh',2],['scoreBlueHigh',3]].forEach(([id,goal])=>{$(id).onclick=async()=>{
  if(!token){$('navState').textContent='Enable control first';return;}
  try {
    await request('/fit?h='+fitH.slice(0,8).map(n=>(n/fitH[8]).toFixed(6)).join(','),'POST');
    // Known start heading: straight legs, no heading search, no going round. Default: the nose points
    // down the field to the end wall of the goal (car test 2026-12-09: the box said the other end wall
    // and the car first backed 40 cm the wrong way).
    let head=$('startHeading').value;
    if(head==='goal')head=goal%2 ? 90 : -90;
    const wallRun=$(goal>=2?'wallHigh':'wallLow').checked;
    renderState(JSON.parse(await request('/goto?t='+token+'&g='+goal+(wallRun?'&w=1':head===''?'':'&h='+head),'POST')));
    $('navState').textContent=wallRun?'Started: wall following, Vive stops it at the goal':'Started';
  } catch(e){ $('navState').textContent=e.message; }
};});
// Beacon run (team decision 2026-12-09): the car is put down near a low goal with its nose up the field.
// It drives to the midfield point (board: /goto m=1), turns left on the spot at the usual spin duty for up
// to BEACON_SPIN_MS, listening all the time, and stops as soon as the IR receiver reads the beacon. The
// board keeps the last confirmed frequency, so a beacon passed while turning is not missed between two
// reads. 662 Hz: the high goals are live; 25 Hz: the low goals. With "then score" ticked it goes on to
// that goal: the red or blue one chosen on the page, or the nearer one. The heading is carried on: the
// board's heading at midfield plus the turn by the wheel encoders, so the goal run needs no heading search.
// The lift starts up (set by hand). Low goal: it is not moved. High goal: the board lowers it in the lift
// zone on the ramp top.
const BEACON_SPIN_MS=20000, BEACON_MID=[1.27,1.90], BEACON_NEAR_M=0.30, BEACON_DRIVE_MS=40000;
const wrapDeg=d=>((d+180)%360+360)%360-180;
// Beacon read at the start: the beacon's place on the floor (BEACON_LISTEN_MS is no longer used)
// (from the team's photos: between the trays, its middle about 6 cm out from their faces).
const BEACON_LISTEN_MS=2000, BEACON_AT=[0.99,1.83];
// Beacon run, first part (team, 2026-12-09): straight on at 80% duty, listening all the way, until the car
// is in the area beside the beacon: Vive v within BEACON_ZONE_M of the beacon's (the car comes from the blue
// side). It also stops for something within BEACON_FRONT_MM of the front ToF, or after BEACON_FWD_MS (no
// Vive lock). Returns 662, 25 or 0; any reading on the way ends the drive at once.
const BEACON_FWD_MS=5000, BEACON_FWD_PERCENT=80, BEACON_ZONE_M=0.62, BEACON_FRONT_MM=300;
// Then a slow turn on the spot. If the wheels have not turned the car after BEACON_SPIN_CHECK_MS at this
// duty, the usual spin duty is used.
const BEACON_SPIN_PERCENT=70, BEACON_SPIN_CHECK_MS=1500, BEACON_SPIN_MIN_EDGES=100;   // team: 70% turns it
// Beacon find, first part (team, 2026-12-10): by Vive to BEACON_FIND_UV (the board drives: /goto u v h,
// straight legs from the placed heading), then one full turn on the spot. The point is kept as a place on
// the field in mm (team frame): the team gave it as the Vive reading 3500 / 4250 under the fit of 2026-12-09
// 20:30, which is (1.064, 1.918) m. A Vive reading means another place after every new fit; this does not. The page listens all
// the way; a beacon reading at any moment stops the car at once (/run-stop on the way) and is reported in
// the banner. Returns {hz, head}: head = the board's heading (deg) where the car stopped, null if unknown.
const BEACON_FIND_UV=[1064,1918], BEACON_TURN_DEG=360;
async function gotoListen(placed){
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  const start=Date.now();
  let hz=0;
  let st=JSON.parse(await request('/goto?t='+token+'&u='+BEACON_FIND_UV[0]+'&v='+BEACON_FIND_UV[1]+'&h='+placed,'POST'));
  renderState(st);
  $('navState').textContent='Beacon: driving by Vive to the find point and listening';
  while(token && st.lap && Date.now()-start<BEACON_DRIVE_MS){
    await wait(100);
    st=JSON.parse(await request('/state'));
    if(st.beaconHz)hz=st.beaconHz;
    else if(st.beaconSeenHz && st.beaconAgeMs<Date.now()-start)hz=st.beaconSeenHz;
    if(hz)break;
  }
  if(!token)return {hz:0,head:null};
  if(st.lap)st=JSON.parse(await request('/run-stop?t='+token,'POST'));   // beacon identified, or the time limit
  await wait(MACRO_STEP_MS);   // the wheels are at rest
  st=JSON.parse(await request('/state'));
  if(!hz){
    if(st.beaconHz)hz=st.beaconHz;
    $('navState').textContent='Beacon: at the point ('+st.reason+'), turning once';
  }
  return {hz,head:st.navTh===1000 ? null : st.navTh};
}
// Beacon score, 662 Hz: the point at the C3-C4 wall (team: Vive reading 1727 / 4233 under the fit of 2026-12-09
// 20:30 = (1.002, 3.481) m; kept in mm on the field like the find point) and the heading there: -90, nose to
// the near wall, square to C3-C4.
const BEACON_HIGH_UV=[1002,3481], BEACON_HIGH_HEAD=-90, BEACON_LEG_MS=62000, TURN_COAST_DEG=10;
// Turns on the spot by the wheel encoders: deg > 0 left. Stops TURN_COAST_DEG early (the car coasts on).
async function turnBy(deg){
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  const counts=async()=>{const c=JSON.parse(await request('/m7-state')).signed_counts;return c[1]-c[0];};
  const need=Math.abs(deg)-TURN_COAST_DEG, dir=deg>0?'L':'R', percent=Math.min(BEACON_SPIN_PERCENT,+$('duty').max);
  if(need<=0)return 0;
  const start=Date.now(), first=await counts();
  while(token && Date.now()-start<SPIN_MAX_MS && Math.abs(await counts()-first)/SPIN_EDGES*360<need){
    sendDirection(dir,percent);
    await wait(40);
  }
  if(!token)return 0;
  sendDirection('S');
  await wait(MACRO_STEP_MS);   // the wheels are at rest
  return (await counts()-first)/SPIN_EDGES*360;
}
function markBeacon(hz){
  const m=$('beaconMark');
  m.textContent=hz ? 'BEACON IDENTIFIED: '+hz+' Hz ('+(hz===662?'high':'low')+' goal) at '+new Date().toLocaleTimeString() : 'Beacon: searching...';
  m.style.background=hz ? '#2e7d32' : '#eee'; m.style.color=hz ? '#fff' : '#000';
}
async function forwardListen(){
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  const percent=Math.min(BEACON_FWD_PERCENT,+$('duty').max), start=Date.now();
  const onField=p=>p[0]>=0 && p[0]<=FIELD_W && p[1]>=0 && p[1]<=FIELD_L;
  let hz=0, why='the time limit';
  $('navState').textContent='Beacon: driving on at '+percent+'% and listening';
  while(token && Date.now()-start<BEACON_FWD_MS){
    const st=JSON.parse(await request('/state'));
    if(st.beaconHz)hz=st.beaconHz;
    else if(st.beaconSeenHz && st.beaconAgeMs<Date.now()-start)hz=st.beaconSeenHz;
    if(hz)break;
    if(st.viveX && st.viveY){
      let p=fieldOf(st.viveX,st.viveY);
      if(!onField(p))p=fieldOf(st.viveY,st.viveX);   // the decoder sometimes exchanges X and Y
      if(onField(p) && p[1]<=BEACON_AT[1]+BEACON_ZONE_M){why='the beacon area';break;}
    }
    const front=JSON.parse(await request('/calib-state')).tof[0];
    if(front>0 && front<BEACON_FRONT_MM){why='something '+front+' mm ahead';break;}
    sendDirection('F',percent);
    await wait(40);
  }
  if(!token)return 0;
  sendDirection('S');
  await wait(MACRO_STEP_MS);   // the wheels are at rest
  if(!hz)$('navState').textContent='Beacon: stopped at '+why+', turning slowly';
  return hz;
}
// Returns {hz: 662, 25, or 0 (no beacon found, or stopped), turned: degrees turned to the left}.
// dir: 'L' or 'R', the way to turn.
async function findBeacon(dir='L', slow=false, maxDeg=0){   // maxDeg: stop after this much turn (0: time limit only)
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  const counts=async()=>{const c=JSON.parse(await request('/m7-state')).signed_counts;return c[1]-c[0];};
  const start=Date.now(), first=await counts();
  let percent=Math.min(slow?BEACON_SPIN_PERCENT:SPIN_PERCENT,+$('duty').max), checked=!slow;
  let hz=0, full=false;
  $('navState').textContent='Beacon: turning '+(slow?'slowly ':'')+'and listening';
  while(token && !hz && Date.now()-start<BEACON_SPIN_MS){
    const st=JSON.parse(await request('/state'));
    if(st.beaconHz)hz=st.beaconHz;
    else if(st.beaconSeenHz && st.beaconAgeMs<Date.now()-start)hz=st.beaconSeenHz;   // seen since this search began
    if(hz)break;
    if(!checked && Date.now()-start>=BEACON_SPIN_CHECK_MS){
      checked=true;
      if(Math.abs(await counts()-first)<BEACON_SPIN_MIN_EDGES)percent=Math.min(SPIN_PERCENT,+$('duty').max);
    }
    if(maxDeg && Math.abs(await counts()-first)/SPIN_EDGES*360>=maxDeg){full=true;break;}
    sendDirection(dir,percent);
    await wait(60);
  }
  if(!token)return {hz:0,turned:0};
  sendDirection('S');
  await wait(MACRO_STEP_MS);   // the wheels are at rest
  const turned=(await counts()-first)/SPIN_EDGES*360;
  $('navState').textContent=hz ? 'Beacon found: '+hz+' Hz ('+(hz===662?'high':'low')+' goals). Stopped.'
                               : 'Beacon: no 25 Hz or 662 Hz signal in '+(full?'one full turn':BEACON_SPIN_MS/1000+' s of turning');
  return {hz,turned};
}
// The beacon run in three parts, as buttons beside the banner (team, 2026-12-09). Find: drive on and turn
// until the beacon is identified, then stop. Read: listen standing still. Score: go to the goal of the
// frequency kept from Find or Read (the car must not have been moved by hand in between: the heading told
// to the board is the placed one plus the turn made by Find). The button further down does all of it.
let beaconPart='all', beaconKeptHz=0, beaconKeptTurn=0, beaconKeptHead=null;   // head: board heading (deg) where the Vive drive of Find ended
[['beaconFind','find'],['beaconRead','read'],['beaconGo','score']].forEach(([id,part])=>{$(id).onclick=()=>{
  if(macroRunning)return;
  $('beaconStart').checked=true;beaconPart=part;$('beaconRun').click();
};});
$('beaconRun').onclick=async()=>{
  const part=beaconPart;beaconPart='all';
  if(!token){$('navState').textContent='Enable control first';$('beaconMark').textContent='Beacon: enable control first';return;}
  if(macroRunning)return;
  macroRunning=true;
  const wait=ms=>new Promise(r=>setTimeout(r,ms));
  try {
    await request('/fit?h='+fitH.slice(0,8).map(n=>(n/fitH[8]).toFixed(6)).join(','),'POST');
    // Start heading from the box. Default: the nose points up the field, towards midfield.
    const box=$('startHeading').value;
    // Beacon read at the start (team decision 2026-12-09): the beacon stands on the floor between the two
    // high-goal trays. The car is put down about half a metre from it with its nose at it and the lift down
    // (GPIO3 lower: a raised lift hides the IR receiver). The car listens standing still; if it reads
    // nothing it turns on the spot and listens. One reading is enough. Then the lift goes up (GPIO3 upper)
    // and the car scores by Vive: 662 Hz high goal, 25 Hz low goal. The nose points at the beacon when it is
    // read, so the heading told to the board is the bearing from the car to the beacon. The wall-following
    // boxes do not apply: the car does not start on a wall.
    if($('beaconStart').checked){
      // The lift is not moved at the start: the team puts the car down with it low already (2026-12-09).
      // No standing wait (team, 2026-12-09): straight on at 80% into the beacon area, then a slow turn on
      // the spot. A beacon reading at any moment, also before the first move, starts the goal run at once.
      let turned=beaconKeptTurn, hz=beaconKeptHz, base=beaconKeptHead;
      if(part!=='score'){
        markBeacon(0);
        turned=0;hz=0;base=null;beaconKeptHz=0;beaconKeptTurn=0;beaconKeptHead=null;
        if(part==='read'){
          const begin=Date.now();
          $('navState').textContent='Beacon: listening';
          while(token && !hz && Date.now()-begin<BEACON_LISTEN_MS){
            const st=JSON.parse(await request('/state'));
            if(st.beaconHz)hz=st.beaconHz;
            else if(st.beaconSeenHz && st.beaconAgeMs<Date.now()-begin)hz=st.beaconSeenHz;
            if(!hz)await wait(100);
          }
        } else {
          // The car starts on the blue side, nose to the near wall (-90) unless the box says otherwise.
          const gone=await gotoListen(box==='' || box==='goal' ? -90 : +box);
          hz=gone.hz;base=gone.head;
          if(token && !hz){const found=await findBeacon('L',true,BEACON_TURN_DEG);hz=found.hz;turned=found.turned;}
        }
        if(!token)return;
        if(!hz){$('beaconMark').textContent='Beacon: no 25 Hz or 662 Hz signal'+(part==='read'?' in 2 s standing still':' found');return;}
        markBeacon(hz);   // task one (find the beacon signal) is done here
        beaconKeptHz=hz;beaconKeptTurn=turned;beaconKeptHead=base;
      } else if(!hz){
        $('beaconMark').textContent='Beacon: nothing identified yet. Press Find or Read first';
        $('navState').textContent='Score: find or read the beacon first';
        return;
      }
      const high=hz===662, side=$('beaconSide').value;
      const blue=side==='blue' || (side==='near' && !!carPos && carPos[1]>FIELD_L/2), goal=(high?2:0)+(blue?1:0);
      if(part==='find' || part==='read' || (part==='all' && !$('beaconScore').checked)){$('navState').textContent='Beacon read: '+hz+' Hz ('+(high?'high':'low')+' goals). Not moving.';return;}
      await sendServo(2,90,'Beacon: lift up');
      await wait(MACRO_STEP_MS);
      if(!token)return;
      // Task two (team, 2026-12-10): by Vive alone. After the turn that finds the beacon the heading is not
      // known well enough, so none is told and the board finds it from the Vive track (simulation from the
      // find point: a told heading after a turn ran the car into the trays, Vive alone arrived). Only a car
      // that has not turned since it was put down or since its Vive drive keeps the known heading.
      const placed=base!==null ? base : box==='' ? null : box==='goal' ? -90 : +box;
      const known=placed!==null && Math.abs(turned)<5 ? Math.round(wrapDeg(placed+turned)) : null;
      if(!high){
        // 25 Hz: to the stopping point in front of the low goal, then the low-goal run (line up, run in, push,
        // open the grip): the board's scoring run does both.
        renderState(JSON.parse(await request('/goto?t='+token+'&g='+goal+(known===null?'':'&h='+known),'POST')));
        $('navState').textContent='Beacon 25 Hz: going to the '+(blue?'blue':'red')+' low goal by Vive';
        return;
      }
      // 662 Hz: by Vive to the point at the C3-C4 wall, there square to that wall (nose to the near wall),
      // then the high-goal run from the C3-C4 ramp end (&e=1).
      let st=JSON.parse(await request('/goto?t='+token+'&u='+BEACON_HIGH_UV[0]+'&v='+BEACON_HIGH_UV[1],'POST'));
      renderState(st);
      $('navState').textContent='Beacon 662 Hz: lift up, going to the C3-C4 point by Vive';
      const end=Date.now()+BEACON_LEG_MS;
      while(token && st.lap && Date.now()<end){await wait(300);st=JSON.parse(await request('/state'));}
      if(!token)return;
      if(st.lap || !/arrived/.test(st.reason)){$('navState').textContent='Beacon 662 Hz: did not reach the C3-C4 point ('+st.reason+'). Stopped.';if(st.lap)await request('/run-stop?t='+token,'POST');return;}
      await wait(MACRO_STEP_MS);
      const at=st.navTh===1000 ? null : st.navTh;
      if(at!==null){$('navState').textContent='Beacon 662 Hz: squaring to the C3-C4 wall';await turnBy(wrapDeg(BEACON_HIGH_HEAD-at));}
      if(!token)return;
      renderState(JSON.parse(await request('/goto?t='+token+'&g='+goal+(at===null?'':'&h='+BEACON_HIGH_HEAD)+'&e=1','POST')));
      $('navState').textContent='Beacon 662 Hz: going to the '+(blue?'blue':'red')+' high goal by the C3-C4 ramp end';
      return;
    }
    let head=box==='' ? null : box==='goal' ? (carPos ? (carPos[1]>FIELD_L/2 ? -90 : 90) : null) : +box;
    if(!carPos || Math.hypot(carPos[0]-BEACON_MID[0],carPos[1]-BEACON_MID[1])>BEACON_NEAR_M){
      renderState(JSON.parse(await request('/goto?t='+token+'&m=1'+(head===null?'':'&h='+head),'POST')));
      $('navState').textContent='Beacon: driving to midfield';
      const end=Date.now()+BEACON_DRIVE_MS;
      let st;
      do { await wait(300); st=JSON.parse(await request('/state')); } while(token && st.lap && Date.now()<end);
      if(!token || st.lap)return;
      head=st.navTh===1000 ? null : st.navTh;
      await wait(MACRO_STEP_MS);
    }
    // The beacon stands in the middle of the field: turn the short way towards it. (Simulation 2026-12-09:
    // from the blue low goal a left turn took 280 deg and left the carried heading about 50 deg wrong.)
    let dir='L';
    if(head!==null && carPos && wrapDeg(Math.atan2(FIELD_L/2-carPos[1],FIELD_W/2-carPos[0])*180/Math.PI-head)<0)dir='R';
    const found=await findBeacon(dir);
    if(!found.hz || !token || !$('beaconScore').checked)return;
    const hz=found.hz, high=hz===662, side=$('beaconSide').value;
    const blue=side==='blue' || (side==='near' && !!carPos && carPos[1]>FIELD_L/2);
    if(head!==null)head=Math.round(wrapDeg(head+found.turned));
    // The lift is put up by hand before the run. Low goal: it stays up. High goal: the board holds
    // it up for the climb and lowers it on the ramp top by itself.
    renderState(JSON.parse(await request('/goto?t='+token+'&g='+((high?2:0)+(blue?1:0))+(head===null?'':'&h='+head),'POST')));
    $('navState').textContent='Beacon '+hz+' Hz: going to the '+(blue?'blue':'red')+(high?' high':' low')+' goal';
  } catch(e){ $('navState').textContent=e.message; }
  finally { macroRunning=false; }
};
showTarget();
function showLap(leg,corners,reason,ms){
  $('lapState').textContent=(leg || 'Corners '+corners)+' | '+reason+' | Current turn state: '+((ms||0)/1000).toFixed(2)+' s';
}
irEvents.addEventListener('lap',event=>{
  const [active,corners,reason,leg,ms]=JSON.parse(event.data);
  routeRunning=Boolean(active);
  showLap(leg,corners,reason,ms);
  if (!active && token && $('lap').disabled) refreshState();
});
irEvents.addEventListener('nav',event=>{
  const [active,status,u,v,deg]=JSON.parse(event.data);
  $('navState').textContent=status+(active?' | estimate u '+u.toFixed(2)+' v '+v.toFixed(2)+' m, heading '+deg+'\u00b0':'');
});
irEvents.addEventListener('tof',event=>{
  const [rightFront,rightRear,front,rawRightFront,rawRightRear,rawFront]=JSON.parse(event.data);
  function label(control,[mm,status]){
    if(control===-2)return 'Offline';
    if(mm<0){
      if(status===2)return 'Weak return';
      if(status===4)return 'Out of range';
      return 'No valid reading';
    }
    const distance=(mm/10).toFixed(1)+' cm';
    if(status===2)return distance+' (weak)';
    return status===0 ? distance : distance+' (status '+status+')';
  }
  $('tof7').textContent=label(rightFront,rawRightFront);
  $('tof15').textContent=label(rightRear,rawRightRear);
  $('tof6').textContent=label(front,rawFront);
});
irEvents.onmessage=event=>{
  const [hz, tenths, hasEdges]=JSON.parse(event.data);
  $('beacon').textContent=hz ? hz+' Hz' : hasEdges ? 'Unclassified' : 'No signal';
  $('irMeasured').textContent=tenths ? ' (measured '+(tenths/10).toFixed(1)+' Hz)' : '';
};
irEvents.onerror=()=>{
  $('telemetry').textContent='Live connection lost. Sensor readings below may be stale. Reconnecting...';
};
</script></body></html>
)HTML";

// --- Motor Control & Safety State ---
const int pwmPins[2] = {L_PWM, R_PWM};
const int in1Pins[2] = {L_IN1, R_IN1}, in2Pins[2] = {L_IN2, R_IN2};
const bool forwardHigh[2] = {L_IN1_HIGH_FOR_FORWARD, R_IN1_HIGH_FOR_FORWARD};
int targetPWM[2] = {0,0}, appliedPWM[2] = {0,0}, lastDirection[2] = {0,0};
uint32_t zeroSince[2] = {0,0};
bool motorReady=false, networkStarted=false, runActive=false, fatalFault=false;
uint32_t sessionToken=0, lastSequence=0, lastCommandMs=0, lastStepMs=0;
const char* stateReason="Boot";
const char* routeLeg="Simple";

// Board-side route bookkeeping around SimpleWall::Controller.
constexpr uint32_t ROUTE_TIMEOUT_MS=600000, ROUTE_STEP_MS=20, ROUTE_DEADLINE_MS=350, ENCODER_SILENT_MS=650;
// A wheel under this PWM may stall on a low battery without the encoder being at fault (2026-12-08: the
// left wheel stalled at 70 and at 90 and "left encoder silent" ended two laps). Was 65.
constexpr int ENCODER_CHECK_PWM=130, NAV_RANGE_MM=300;
// A driven wheel with no encoder edges is first taken as the car pushing against something: back up and
// pivot. Only the third time in a row (no edge in between) is it an encoder fault and the lap stops.
constexpr int STALL_BACKUPS=2;
struct Route {
  bool active=false;
  const char* status="Idle";
  uint32_t startMs=0, lastStepMs=0, frontStamp=0, worstUs=0;
  uint32_t lastMotion[2]={0,0};
  int32_t prevCount[2]={0,0};
  uint8_t stalls[2]={0,0};   // driven wheel stood still this many times in a row (see STALL_BACKUPS)
} route;
SimpleWall::Controller wall;
// Vive go-to-target (ViveNav.h) shares the route bookkeeping; navMode tells which controller runs.
ViveNav::Controller nav;
bool navMode=false;
bool navStayArmed=false;   // beacon find: this Vive run ends with control still enabled (the page turns the car next)
// Scoring run: lift angle (GPIO3) to set once the car is in front of the goal; NAV_LIFT_NONE = leave the lift.
// High goals always: lift up (30, held) for the climb, down (90) in the lift zone on the ramp top.
constexpr int NAV_LIFT_NONE=-1000;
int navLift=NAV_LIFT_NONE;
uint32_t navFrames=0;
// Vive reading for driving, the map and the log: sweeps the decoder exchanged are exchanged back.
void viveSnapshot(uint16_t& x,uint16_t& y){ViveReceiver::snapshot(x,y);ViveNav::unswap(x,y);}
// Wall + Vive scoring run (team decision 2026-12-09 after the Vive-only runs kept turning on the spot and
// losing the heading): the right-wall follower drives, as in the lap; Vive only tells where the car is.
// Along the wall that leads past the goal the car slows WALL_GOAL_SLOW_M before the stop line and stops
// on it; then ViveNav turns it to the goal, runs in and the gripper opens. Stop lines (chip, the turn is
// about the axle 4 cm ahead): high goals on the ramp, outer wall on the right, coming from the far end;
// red low along the near wall; blue low along the far wall.
constexpr double WALL_GOAL_SLOW_M=0.35, WALL_GOAL_LEAD_M=0.03, WALL_GOAL_SLOW=0.55;
struct WallGoal {
  int goal=-1;            // 0..3 while the wall follower drives a scoring run
  bool have=false, liftDone=false;
  double u=0,v=0,cu=0,cv=0;   // accepted Vive position and a candidate (m)
  int agree=0;
  // One Vive reading. A reading far from the last accepted one counts only when three in a row agree.
  void fix(double nu,double nv){
    if(have && hypot(nu-u,nv-v)<0.20){u=nu;v=nv;agree=0;return;}
    if(agree && hypot(nu-cu,nv-cv)<0.10)++agree; else agree=1;
    cu=nu;cv=nv;
    if(agree>=(have?3:2)){u=nu;v=nv;have=true;agree=0;}
  }
  // Metres still to go along the wall to the stop line; 9 = not on the goal's wall (or already past it).
  double left() const {
    if(!have)return 9;
    double d=9;
    if(goal>=2){if(u<ViveNav::RAMP_U+0.05)d=v-(ViveNav::HIGH_GOALS[goal-2].v+ViveNav::CHIP_BACK_M);}
    else if(goal==0){if(v<0.50)d=ViveNav::LOW_GOALS[0].u-ViveNav::CHIP_BACK_M-u;}
    else if(v>ViveNav::FIELD_L-0.50)d=u-(ViveNav::LOW_GOALS[1].u+ViveNav::CHIP_BACK_M);
    return d>-0.25 && d<1.0?d:9;
  }
} wallGoal;
// Dead point (team decision 2026-12-09): the wall follower drives forward but the Vive position stays put
// (the wheels slip, so the encoders cannot tell). When every Vive fix for DEAD_MS lies within DEAD_M of a
// remembered point, the follower backs up 15 cm and pivots 45 deg (SimpleWall deadPoint). A second point
// more than DEAD_SAME_M away is remembered too: the decoder hands out windows with x and y exchanged,
// which read as another fixed place. The third dead point within DEAD_SAME_M and DEAD_AGAIN_MS of the
// last one stops the run. Without a Vive lock nothing happens.
constexpr double DEAD_M=0.06, DEAD_SAME_M=0.30;
constexpr uint32_t DEAD_MS=2000, DEAD_GAP_MS=300, DEAD_AGAIN_MS=20000;
struct DeadPoint {
  double pu[2]={0,0}, pv[2]={0,0}, du=0, dv=0;   // remembered points; place of the last dead point
  int n=0, away=0, count=0;
  uint32_t since=0, lastMs=0, deadMs=0;
  void restart(uint32_t ms){n=0;away=0;since=ms;}
  // One Vive fix while the follower drives forward; true = the car has not moved for DEAD_MS.
  bool fix(double u,double v,uint32_t ms){
    if(ms-lastMs>DEAD_GAP_MS)restart(ms);   // Vive was away: no judgement across the gap
    lastMs=ms;
    for(int i=0;i<n;++i)if(hypot(u-pu[i],v-pv[i])<DEAD_M){away=0;return ms-since>=DEAD_MS;}
    if(!n){pu[0]=u;pv[0]=v;n=1;since=ms;return false;}
    if(n==1 && hypot(u-pu[0],v-pv[0])>DEAD_SAME_M){pu[1]=u;pv[1]=v;n=2;away=0;return false;}
    if(++away>=2){pu[0]=u;pv[0]=v;n=1;away=0;since=ms;}   // two fixes somewhere else: the car moves
    return false;
  }
} dead;
// Ramp (2026-12-09 lap): on the way down the nose points at the floor and the front ToF reads it at 210..250 mm,
// 0.9 m before the end wall. The follower took it for a wall and arced left on the slope. The ramp is a fixed
// part of the field: while Vive places the car on it, more than RAMP_END_M from both ramp ends, a front reading
// does not start a turn. Readings under FRONT_NEAR_MM still pass (something really is there: back up).
// Two fixes in a row must agree (single wrong fixes do occur) and the rule holds RAMP_KEEP_MS after the
// last one (Vive drops out for 0.3..0.4 s on the ramp). Without Vive the front ToF works as before.
constexpr double RAMP_END_M=0.40, RAMP_PAIR_M=0.30;
constexpr uint32_t RAMP_PAIR_MS=300, RAMP_KEEP_MS=500;
struct RampWatch {
  double u=0,v=0;
  uint32_t fixMs=0,onMs=0;
  bool haveFix=false,on=false;
  void reset(){haveFix=on=false;}
  void fix(double fu,double fv,uint32_t ms){
    if(fu>=ViveNav::RAMP_U || fv<=ViveNav::RAMP_V0+RAMP_END_M || fv>=ViveNav::RAMP_V1-RAMP_END_M)return;
    if(haveFix && ms-fixMs<=RAMP_PAIR_MS && hypot(fu-u,fv-v)<=RAMP_PAIR_M){on=true;onMs=ms;}
    u=fu;v=fv;fixMs=ms;haveFix=true;
  }
  bool ignoreFront(uint32_t ms)const{return on && ms-onMs<=RAMP_KEEP_MS;}
} rampWatch;
void finishRoute(const char* why){route.active=false;route.status=why;wallGoal.goal=-1;}
uint32_t turnMs(){
  const bool turning=wall.state==SimpleWall::State::Corner || wall.state==SimpleWall::State::Nudge;
  return route.active && turning ? millis()-wall.stateMs : 0u;
}

void sampleRouteLog(bool terminal){
  if(!RouteLog::active)return;
  const uint32_t now=millis();
  if(!terminal && (now-RouteLog::sampleMs<100 || RouteLog::count>=RouteLog::CAPACITY-1))return;
  uint16_t vx=0,vy=0;viveSnapshot(vx,vy);
  RouteLog::rows[RouteLog::count++]={now-RouteLog::startMs,now-TofSensors::lastSampleMs[TofSensors::FRONT],
    now-TofSensors::lastSampleMs[TofSensors::RIGHT_REAR],int16_t(TofSensors::distanceMm[TofSensors::FRONT]),int16_t(TofSensors::distanceMm[TofSensors::RIGHT_REAR]),
    int16_t(appliedPWM[0]),int16_t(appliedPWM[1]),routeLeg,stateReason,
    int16_t(TofSensors::distanceMm[TofSensors::RIGHT_FRONT]),now-TofSensors::lastSampleMs[TofSensors::RIGHT_FRONT],
    vx,vy,int16_t(lround((navMode?nav.pu:wallGoal.u)*1000)),int16_t(lround((navMode?nav.pv:wallGoal.v)*1000)),
    int16_t(navMode?lround(ViveNav::wrap(nav.th)*57.29578):lround(ViveNav::wrap(wall.heading)*57.29578)),
    int16_t(lround(nav.tu*1000)),int16_t(lround(nav.tv*1000))};
  RouteLog::sampleMs=now;
  if(terminal)RouteLog::active=false;
}

int signOf(int value){return (value>0)-(value<0);}

void stopOutputs() {
  if(motorReady){
    bool okL=ledcWrite(L_PWM,0), okR=ledcWrite(R_PWM,0);
    if(!okL || !okR)fatalFault=true;
  }
  for(int i=0;i<2;++i){
    digitalWrite(in1Pins[i],LOW);
    digitalWrite(in2Pins[i],LOW);
    if(appliedPWM[i]!=0)zeroSince[i]=millis();
    targetPWM[i]=appliedPWM[i]=0;
  }
  runActive=false;
}

// keepHold: a servo on hold (grip on keep torque, lift held up) keeps its pulse through STOP,
// route end, Wi-Fi loss and SP stops, so the cube is not dropped. Only GPIO8 lower / release ends it.
void disarm(const char* reason, bool keepHold=true) {
  if(route.active)finishRoute(reason);
  for(auto &servo : WhiskerServos::arms)if(!(keepHold && servo.holding))servo.stop();
  stopOutputs(); sessionToken=0; lastSequence=0; stateReason=reason;
  sampleRouteLog(true);
}
// Ends a run with control still enabled: the wheels stop, the session stays.
void endRunArmed(const char* reason){
  if(route.active)finishRoute(reason);
  stopOutputs();stateReason=reason;lastCommandMs=millis();
  sampleRouteLog(true);
}

// --- TopHat I2C & Stamina Tracking ---
constexpr int TOPHAT_SDA = 1, TOPHAT_SCL = 2;
constexpr uint8_t TOPHAT_ADDRESS = 0x28;
TopHatState hat;
TestStamina testStamina;
bool wireReady=false, reportAttempted=false;
uint32_t windowStart=0, requestsThisWindow=0, lastRequests=0;
DriveActions driveActions;
uint32_t lastActions=0;
uint8_t lastReport=0;
uint8_t lastHatWireError=0;
const char* lastHatWriteStatus="I2C write failed";
uint64_t pendingReport=0, uncertainTotal=0;
uint8_t traceWindows=0;
bool viveTrace=false;  // serial 'v': print the Vive reading every 100 ms (same values the page gets)

void printVive(){
  static uint32_t last=0;
  if(!viveTrace || millis()-last<100)return;
  last=millis();
  const int s=ViveReceiver::status();
  uint16_t x,y;
  viveSnapshot(x,y);
  Serial.printf("%lu %s %u %u\n",(unsigned long)last,
                s==ViveReceiver::RECEIVING?"RECEIVING":s==ViveReceiver::SYNC_ONLY?"SYNC_ONLY":"NO_SIGNAL",x,y);
}

bool topHatReady(){
  if(UNLIMITED_SP)return true;
  if(AUTONOMOUS_BENCH_TEST)return testStamina.points > 0;
  const uint32_t now=millis();
  if(DRIVE_WITHOUT_TOPHAT)return !hat.stoppedBySp(now);   // SP 0 from the TopHat = STOP, then the 15 s bench
  return hat.permitsDrive(now);
}

const char* topHatStatus(){
  if(!wireReady)return "I2C initialization failed";
  if(!reportAttempted)return "Waiting for first I2C report";
  if(!hat.writeOK)return lastHatWriteStatus;
  if(hat.sp<0)return "No SP reply";
  if(hat.bench)return hat.remainingMs(millis()) ? "Benched" : "Waiting for positive SP";
  return hat.permitsDrive(millis()) ? "Ready" : "SP report expired";
}

const char* driveSpStatus(){
  return AUTONOMOUS_BENCH_TEST ? "Test SP exhausted" : topHatStatus();
}

bool writeTopHatReport(){
  lastReport=packetReportByte(pendingReport);
  lastHatWireError=0;
  if(lastReport>0 && reportAttempted && !hat.writeOK && hat.sp<0){
    // Probe only during recovery after BOTH directions failed. While offline
    // keep unsent counts queued. A successful SP read exits recovery.
    Wire.beginTransmission(TOPHAT_ADDRESS);
    lastHatWireError=Wire.endTransmission(true);
    if(lastHatWireError){lastHatWriteStatus="I2C recovery probe failed";return false;}
  }
  Wire.beginTransmission(TOPHAT_ADDRESS);
  const size_t written=Wire.write(lastReport);
  lastHatWireError=Wire.endTransmission(true);
  if(written!=1){lastHatWriteStatus="I2C byte not queued";return false;}

  // ESP32 Wire can return the same error for different transfer stages. Once
  // the byte was submitted, replay could charge the same packets a second time.
  pendingReport-=lastReport;
  if(lastHatWireError){
    uncertainTotal+=lastReport;
    lastHatWriteStatus="I2C report write failed";
    return false;
  }
  return true;
}

// Report received HTTP requests to TopHat and read back stamina (SP).
void serviceTopHat(){
  const uint32_t now=millis(), elapsed=now-windowStart;
  if(elapsed<TOPHAT_PERIOD_MS)return;
  windowStart += elapsed - elapsed % TOPHAT_PERIOD_MS;
  lastRequests=requestsThisWindow;
  requestsThisWindow=0;
  lastActions=driveActions.takeWindow();
  pendingReport+=SP_COUNTS_ACTIONS_ONLY ? lastActions : lastRequests;
  bool sent=false;
  int received=-1;
  if(wireReady){
    Wire.setClock(40000); // Keep the tested TopHat transaction speed on the shared bus.
    sent=writeTopHatReport();
    if(Wire.requestFrom(TOPHAT_ADDRESS,static_cast<size_t>(1),true)==1)
      received=Wire.read();
    Wire.setClock(TofSensors::BUS_HZ);
  }
  reportAttempted=true;
  hat.observe(millis(),sent,received);
  if(!topHatReady() && sessionToken)disarm(driveSpStatus(),true);
  if(traceWindows){
    --traceWindows;
    Serial.printf("HTTP_RX=%lu actions=%lu report=%u write=%s pending=%llu SP=%d\n",
                  (unsigned long)lastRequests,(unsigned long)lastActions,unsigned(lastReport),
                  sent?"OK":"unconfirmed",(unsigned long long)pendingReport,received);
  }
}

bool networkOK(){
  return networkStarted && (USE_AP_MODE ? WiFi.softAPgetStationNum()>0 : WiFi.status()==WL_CONNECTED);
}

// Check TopHat permission, Wi-Fi link, servo move timeouts, and drive watchdog
void serviceSafety(){
  if(sessionToken && !topHatReady()){disarm(driveSpStatus(),true);return;}
  if(sessionToken && !(AUTONOMOUS_BENCH_TEST && route.active)
      && (ControlLink::lost() || !networkOK())){disarm("WiFi lost");return;}
  for(auto &servo : WhiskerServos::arms){
    if(!servo.active || servo.holding)continue;  // a hold lasts until release or disarm
    if(millis()-servo.started>=WhiskerServos::MOVE_MS)servo.stop();
  }
  if(!runActive || route.active)return;
  const uint32_t now=millis();
  if(now-lastCommandMs>=COMMAND_TIMEOUT_MS)disarm("Command timeout");
}

Range wallRange(TofSensors::Position i){
  using namespace TofSensors;
  int mm=distanceMm[i];
  int quality=raw[i].status;
  bool open=mm==NO_READING && (quality==0 || quality==2 || quality==4);
  return {mm,lastSampleMs[i],mm>0 || open};
}
int navRange(int mm){return mm>0 && mm<=NAV_RANGE_MM?mm:-1;}
// Wall follower, right sensors: it holds 200 mm, so it needs readings past NAV_RANGE_MM.
int sideRange(int mm){return mm>0 && mm<=SimpleWall::WALL_MAX_MM?mm:-1;}

void serviceWallLap(){
  if(!route.active || navMode)return;
  const uint32_t now=millis();
  auto front=wallRange(TofSensors::FRONT),rf=wallRange(TofSensors::RIGHT_FRONT),rr=wallRange(TofSensors::RIGHT_REAR);
  // The right-front ToF decides: only its loss stops the run. A stale front or right-rear counts as
  // "no reading" and the follower goes on by the right-front (2026-12-09: sensors dropped off the bus).
  if(!rf.ready(now)){disarm("Simple: right-front ToF stale");return;}
  const bool frontOk=front.ready(now), rrOk=rr.ready(now);
  if(now-route.startMs>=ROUTE_TIMEOUT_MS){disarm("Simple: route timeout");return;}
  const uint32_t elapsed=now-route.lastStepMs;
  if(elapsed<ROUTE_STEP_MS)return;
  route.lastStepMs=now;
  if(elapsed>ROUTE_DEADLINE_MS){disarm("Simple: control deadline missed");return;}
  int32_t count[2];Encoders::read(count,nullptr);
  int delta[2];
  for(int i=0;i<2;++i){
    delta[i]=count[i]-route.prevCount[i];route.prevCount[i]=count[i];
    if(delta[i])route.stalls[i]=0;
    if(delta[i] || abs(appliedPWM[i])<ENCODER_CHECK_PWM)route.lastMotion[i]=now;
    if(now-route.lastMotion[i]>ENCODER_SILENT_MS){
      if(route.stalls[i]>=STALL_BACKUPS){disarm(i?"Simple: right encoder silent":"Simple: left encoder silent");return;}
      ++route.stalls[i];route.lastMotion[0]=route.lastMotion[1]=now;
      wall.jam(now);
    }
  }
  // Vive: the place of the car for the scoring run's stop line and for the dead-point watch (not for steering).
  uint16_t vx,vy;viveSnapshot(vx,vy);
  double fu=0,fv=0;
  bool viveFix=ViveReceiver::frames!=navFrames && vx && vy;
  navFrames=ViveReceiver::frames;
  if(viveFix){ViveNav::toField(vx,vy,fu,fv);viveFix=ViveNav::onField(fu,fv);}
  if(viveFix)rampWatch.fix(fu,fv,now);
  int frontMm=frontOk?navRange(front.mm):-1;
  if(rampWatch.ignoreFront(now) && frontMm>=SimpleWall::FRONT_NEAR_MM)frontMm=-1;   // the floor seen from the ramp
  const bool forward=wall.state==SimpleWall::State::Follow || wall.state==SimpleWall::State::Convex;
  if(!forward)dead.restart(now);
  else if(viveFix && dead.fix(fu,fv,now)){
    const bool same=dead.count && now-dead.deadMs<DEAD_AGAIN_MS && hypot(fu-dead.du,fv-dead.dv)<DEAD_SAME_M;
    dead.count=same?dead.count+1:1;dead.du=fu;dead.dv=fv;dead.deadMs=now;
    if(dead.count>=3){disarm("Simple: dead point, two escapes failed");return;}
    wall.deadPoint(now);dead.restart(now);
  }
  const uint32_t before=micros();
  // A stale front counts as a new "nothing ahead" sample, so old wall-ahead votes do not stay.
  const SimpleWall::Output out=wall.step({now,frontMm,sideRange(rf.mm),rrOk?sideRange(rr.mm):-1,
                                          !frontOk || front.stamp!=route.frontStamp,delta[0],delta[1]});
  const uint32_t cost=micros()-before;
  if(cost>route.worstUs)route.worstUs=cost;
  route.frontStamp=front.stamp;
  if(out.done){disarm(out.status);return;}
  route.status=out.status;
  int left=out.left,right=out.right;
  if(wallGoal.goal>=0){
    if(viveFix)wallGoal.fix(fu,fv);
    const int g=wallGoal.goal;
    // High goal: GPIO3 down (30) once the car is on the ramp top between the two high goals.
    if(g>=2 && !wallGoal.liftDone && wallGoal.have && wallGoal.u<ViveNav::RAMP_U &&
       wallGoal.v>=ViveNav::HIGH_ZONE_V0 && wallGoal.v<=ViveNav::HIGH_ZONE_V1){
      WhiskerServos::arms[1].move(30,false);wallGoal.liftDone=true;
    }
    const double togo=wallGoal.left();
    if(togo<=WALL_GOAL_LEAD_M){   // on the stop line: ViveNav turns to the goal, runs in, the gripper opens
      static const double heads[4]={0,3.14159265358979,-1.5707963267949,-1.5707963267949};
      stopOutputs();runActive=true;
      nav.startScore(now,g,true,heads[g]);nav.fromWall=true;
      navMode=true;navFrames=ViveReceiver::frames;
      navLift=g>=2 && !wallGoal.liftDone?30:NAV_LIFT_NONE;
      wallGoal.goal=-1;
      route.status="Nav: start";stateReason=route.status;routeLeg="Vive";
      return;
    }
    if(togo<WALL_GOAL_SLOW_M){left=int(lround(left*WALL_GOAL_SLOW));right=int(lround(right*WALL_GOAL_SLOW));}
  }
  if(!left && !right && (appliedPWM[0] || appliedPWM[1])){stopOutputs();runActive=true;}
  targetPWM[0]=left;targetPWM[1]=right;stateReason=out.status;
}

// Vive navigation step: Vive reading, the three ToF and encoders in, wheel PWM out.
void serviceViveNav(){
  if(!route.active || !navMode)return;
  const uint32_t now=millis();
  if(now-route.lastStepMs<ROUTE_STEP_MS)return;
  route.lastStepMs=now;
  int32_t count[2];Encoders::read(count,nullptr);
  const int dL=count[0]-route.prevCount[0], dR=count[1]-route.prevCount[1];
  route.prevCount[0]=count[0];route.prevCount[1]=count[1];
  auto front=wallRange(TofSensors::FRONT),rf=wallRange(TofSensors::RIGHT_FRONT),rr=wallRange(TofSensors::RIGHT_REAR);
  uint16_t x,y;viveSnapshot(x,y);
  const bool fresh=ViveReceiver::frames!=navFrames;
  navFrames=ViveReceiver::frames;
  const ViveNav::Output out=nav.step({now,fresh,x,y,front.ready(now)?navRange(front.mm):-1,dL,dR,
                                       rf.ready(now)?navRange(rf.mm):-1,rr.ready(now)?navRange(rr.mm):-1,
                                       front.ready(now)&&front.mm>0?front.mm:-1,rf.ready(now)&&rf.mm>0?rf.mm:-1,rr.ready(now)&&rr.mm>0?rr.mm:-1});
  if(navLift!=NAV_LIFT_NONE && nav.liftZone()){   // low goal: in front of it; high goal: inside the lift zone on the ramp top
    WhiskerServos::arms[1].move(navLift,navLift>=60);   // 90 = up for travel (held), 30 = down at the goal
    navLift=NAV_LIFT_NONE;
  }
  if(nav.release){nav.release=false;WhiskerServos::arms[0].move(-70);}   // high goal: open after the first push
  if(out.done){
    // Scoring run: the gripper stays clamped unless the car is in the goal; there it opens (-70).
    if(navStayArmed){endRunArmed(out.status);return;}
    disarm(out.status);
    if(nav.atGoal)WhiskerServos::arms[0].move(-70);
    return;
  }
  route.status=out.status;
  if(!out.left && !out.right && (appliedPWM[0] || appliedPWM[1])){stopOutputs();runActive=true;}
  int navLeft=out.left,navRight=out.right;ViveNav::limitPwm(navLeft,navRight,nav.dock && !nav.high);   // 70% duty; low goal, straight: 80%
  targetPWM[0]=navLeft;targetPWM[1]=navRight;stateReason=out.status;
}

// Ramp motor PWM toward targetPWM with a short pause before reversing
void serviceMotors(){
  if(!sessionToken || fatalFault || !topHatReady())return;
  const uint32_t now=millis();
  if(now-lastStepMs<MOTOR_STEP_MS)return;
  lastStepMs=now; // step once per tick, don't jump ahead after a delay
  for(int i=0;i<2;++i){
    int wanted=targetPWM[i];
    const int requestedSign=signOf(wanted);
    if(appliedPWM[i] && requestedSign && signOf(appliedPWM[i])!=requestedSign)wanted=0;
    if(!appliedPWM[i] && requestedSign && lastDirection[i] &&
       requestedSign!=lastDirection[i] && now-zeroSince[i]<REVERSE_PAUSE_MS)wanted=0;
    const int before=appliedPWM[i];
    // Soft start only: slowing a wheel in the same direction may go 4x faster, so the inner
    // wheel of an arc turn drops from 255 to 90 in about 0.1 s instead of 0.4 s.
    const bool slowing=signOf(wanted)==signOf(before) && abs(wanted)<abs(before);
    const int step=slowing?4*PWM_STEP:PWM_STEP;
    const int delta=constrain(wanted-before,-step,step);
    appliedPWM[i]+=delta;
    if(before && !appliedPWM[i])zeroSince[i]=now;
    const int s=signOf(appliedPWM[i]);
    bool ok=true;
    if(s && (before==0 || s!=lastDirection[i])){
      ok=ledcWrite(pwmPins[i],0);
      const bool in1High=(s>0)?forwardHigh[i]:!forwardHigh[i];
      digitalWrite(in1Pins[i],in1High?HIGH:LOW);
      digitalWrite(in2Pins[i],in1High?LOW:HIGH);
      lastDirection[i]=s;
      Encoders::direction(i,s);
    }
    ok=ledcWrite(pwmPins[i],abs(appliedPWM[i])) && ok;
    if(!ok){fatalFault=true;disarm("PWM write fault");return;}
  }
}

// --- HTTP Server ---
WiFiServer server(80);
WiFiClient httpClient;
bool haveClient=false, readingHeaders=true, firstLine=true;
String requestLine;
size_t headerBytes=0, lineBytes=0;
uint32_t clientStartedMs=0;
char responseHeader[224], reply[768];
const char* responseBody=nullptr;
size_t responseHeaderLength=0, responseBodyLength=0, txOffset=0;
bool sendingHeader=true;
int csvNextRow=-1;

void beginResponse(int code,const char* type,const char* text){
  const char* reason=code==200?"OK":code==400?"Bad Request":code==409?"Conflict":
                     code==503?"Service Unavailable":"Not Found";
  responseBody=text; responseBodyLength=strlen(text);
  responseHeaderLength=snprintf(responseHeader,sizeof(responseHeader),
    "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nCache-Control: no-store\r\n"
    "Connection: close\r\nContent-Length: %u\r\n\r\n",code,reason,type,(unsigned)responseBodyLength);
  readingHeaders=false; sendingHeader=true; txOffset=0;
}

// A slow socket can accept only part of a frame. Keep the unsent bytes
// between loop iterations without blocking ToF sampling or motor control.
struct SensorStream {
  WiFiClient irStream;
  int lastIRClass = -1;
  uint32_t lastIRTenths = 0, irCheckedMs = 0;
  bool lastIRHadEdges = false;
  int lastTofFrame[9] = {};
  bool firstTofFrame = true;
  const char* lastLapStatus=nullptr;
  const char* lastNavStatus=nullptr;
  unsigned lastLapCorners=0;
  uint32_t lastTurnMs=0;
  int lastTestSp=-1;
  // TopHat state pushed to the page, so a restored SP re-enables the page without a /state request.
  int lastHatSp=-2, lastHatReady=-1, lastHatArmed=-1;
  uint32_t lastHatBenchS=UINT32_MAX;
  const char* lastHatStatus=nullptr;
  char streamBuffer[512];
  size_t streamUsed=0, streamOffset=0;
  uint32_t streamProgressMs=0;
  bool sendIRFrame(const char *data){
    const size_t length=strlen(data);
    if(length>sizeof(streamBuffer)-streamUsed){irStream.stop();return false;}
    if(!streamUsed)streamProgressMs=millis();
    memcpy(streamBuffer+streamUsed,data,length);
    streamUsed+=length;
    return true;
  }

  bool viveOnly=false;
  void attach(WiFiClient client,bool onlyVive){
    irStream.stop();
    irStream = client;
    viveOnly=onlyVive;
    lastIRClass=-1;
    firstTofFrame=true;
    lastLapStatus=nullptr;
    lastNavStatus=nullptr;
    lastTestSp=-1;
    lastHatSp=-2; lastHatReady=lastHatArmed=-1; lastHatBenchS=UINT32_MAX; lastHatStatus=nullptr;
    streamOffset=streamUsed=0;
    irCheckedMs=millis()-200;
    sendIRFrame("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
                "Cache-Control: no-store\r\nConnection: keep-alive\r\n\r\n");
  }
  void service(){
    const uint32_t now = millis();
    if(irStream.fd()<0)return;
    if(!irStream.connected()){irStream.stop();return;}
    if(streamUsed){
      const int n=::send(irStream.fd(),streamBuffer+streamOffset,streamUsed-streamOffset,MSG_DONTWAIT);
      if(n>0){streamOffset+=size_t(n);streamProgressMs=now;}
      if(n==0 || (n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR)
         || now-streamProgressMs>=2000){irStream.stop();return;}
      if(streamOffset!=streamUsed)return;
      streamOffset=streamUsed=0;
    }
    if(now-irCheckedMs<200)return;
    irCheckedMs=now;
    uint16_t viveX,viveY;
    viveSnapshot(viveX,viveY);
    char viveFrame[48];
    snprintf(viveFrame,sizeof(viveFrame),"event: vive\ndata: [%u,%u]\n\n",unsigned(viveX),unsigned(viveY));
    if(!sendIRFrame(viveFrame))return;
    // Vive navigation: [active, status, estimated u, v (m), heading (deg), target u, v (m)]
    if(navMode && (route.active || route.status!=lastNavStatus)){
      char update[176];
      snprintf(update,sizeof(update),"event: nav\ndata: [%d,\"%s\",%.3f,%.3f,%.0f,%.3f,%.3f]\n\n",
               int(route.active),route.status,nav.pu,nav.pv,ViveNav::wrap(nav.th)*57.29578,nav.tu,nav.tv);
      if(!sendIRFrame(update))return;
      lastNavStatus=route.status;
    }
    if(viveOnly)return;
    if(AUTONOMOUS_BENCH_TEST && testStamina.points!=lastTestSp){
      char update[48];
      snprintf(update,sizeof(update),"event: test-sp\ndata: [%d,%d]\n\n",testStamina.points,int(sessionToken!=0));
      if(!sendIRFrame(update))return;
      lastTestSp=testStamina.points;
    }
    {
      const int ready=int(topHatReady()), armed=int(sessionToken!=0);
      const uint32_t benchS=(hat.remainingMs(now)+999)/1000;
      const char* hatText=topHatStatus();
      if(hat.sp!=lastHatSp || ready!=lastHatReady || armed!=lastHatArmed || benchS!=lastHatBenchS || hatText!=lastHatStatus){
        char update[128];
        snprintf(update,sizeof(update),"event: hat\ndata: [%d,%d,%d,%lu,\"%s\"]\n\n",
                 hat.sp,ready,armed,(unsigned long)benchS,hatText);
        if(!sendIRFrame(update))return;
        lastHatSp=hat.sp; lastHatReady=ready; lastHatArmed=armed; lastHatBenchS=benchS; lastHatStatus=hatText;
      }
    }
    const uint32_t turning=turnMs();
    if(route.active || route.status!=lastLapStatus || unsigned(wall.corners)!=lastLapCorners || turning!=lastTurnMs){
      char update[192];
      // Same 12-field shape as the M7 page so existing recorders still parse it:
      // [active, corners, status, leg, turnMs, 0, state, 0, pwmL, pwmR, heading_deg, travel_cm]
      snprintf(update,sizeof(update),"event: lap\ndata: [%d,%d,\"%s\",\"\",%lu,0,%d,0,%d,%d,%.1f,%d]\n\n",
               int(route.active),wall.corners,route.status,(unsigned long)turning,int(wall.state),
               appliedPWM[0],appliedPWM[1],wall.heading*57.29578,int(wall.travel/10));
      if(!sendIRFrame(update))return;
      lastLapStatus=route.status;
      lastLapCorners=wall.corners;
      lastTurnMs=turning;
    }
    uint32_t periodUs;
    bool hasEdges;
    const int hz=readBeaconHz(periodUs,hasEdges);
    const uint32_t tenths=periodUs ? (10000000UL+periodUs/2)/periodUs : 0;
    // At rest, report the initial state and transitions between the UI labels.
    if(hz!=lastIRClass || hasEdges!=lastIRHadEdges || (runActive && tenths!=lastIRTenths)){
      char frame[48];
      snprintf(frame,sizeof(frame),"data: [%d,%lu,%d]\n\n",hz,(unsigned long)tenths,int(hasEdges));
      if(!sendIRFrame(frame))return;
      lastIRClass=hz;
      lastIRTenths=tenths;
      lastIRHadEdges=hasEdges;
    }
    using namespace TofSensors;
    // Keep the first three values for driving pages opened before the update.
    const int tofFrame[] = {distanceMm[RIGHT_FRONT], distanceMm[RIGHT_REAR], distanceMm[FRONT],
                            raw[RIGHT_FRONT].mm, raw[RIGHT_FRONT].status, raw[RIGHT_REAR].mm, raw[RIGHT_REAR].status,
                            raw[FRONT].mm, raw[FRONT].status};
    if(firstTofFrame || memcmp(lastTofFrame,tofFrame,sizeof(tofFrame))!=0){
      char frame[96];
      snprintf(frame,sizeof(frame),"event: tof\ndata: [%d,%d,%d,[%d,%d],[%d,%d],[%d,%d]]\n\n",
               tofFrame[0],tofFrame[1],tofFrame[2],tofFrame[3],tofFrame[4],
               tofFrame[5],tofFrame[6],tofFrame[7],tofFrame[8]);
      if(!sendIRFrame(frame))return;
      memcpy(lastTofFrame,tofFrame,sizeof(tofFrame));
      firstTofFrame=false;
    }
  }
};
SensorStream sensorStreams[4];  // One slot per open browser connection, including duplicate tabs.

void serviceIRStream(){
  for(auto &stream : sensorStreams)stream.service();
}

void handleRequest(){
  // All control requests are bodyless. Count once when their headers are complete.
  ++requestsThisWindow;
  // "&auto=1" (last): sent by a page macro, not by the driver. It is taken off the line here and whatever
  // this request adds to the count of operations is taken back when the request has been handled.
  struct AutoFree { bool on; uint32_t keep; ~AutoFree(){ if(on)driveActions.pending=keep; } } autoFree{false,driveActions.pending};
  {const int at=requestLine.indexOf("&auto=1 HTTP/");if(at>0){autoFree.on=true;requestLine.remove(at,7);}}
  if(requestLine.startsWith("POST /arm "))++driveActions.pending;   // Enable control is one operation
  if(requestLine=="POST /reset-test-sp HTTP/1.1" || requestLine=="POST /reset-test-sp HTTP/1.0"){
    if(!AUTONOMOUS_BENCH_TEST){beginResponse(404,"text/plain","Not found");return;}
    testStamina.reset();
    sendBoardState();return;
  }
  if(AUTONOMOUS_BENCH_TEST){
    testStamina.receive(millis());
    if(!testStamina.points && sessionToken)disarm("Test SP exhausted",true);
  }
  const bool driveFeed=requestLine=="GET /drive-events HTTP/1.1" || requestLine=="GET /drive-events HTTP/1.0";
  const bool viveFeed=requestLine=="GET /vive-events HTTP/1.1" || requestLine=="GET /vive-events HTTP/1.0";
  if(driveFeed || viveFeed || requestLine=="GET /ir-events HTTP/1.1" || requestLine=="GET /ir-events HTTP/1.0"){
    for(auto &stream : sensorStreams){
      if(stream.irStream.connected())continue;
      stream.attach(httpClient,viveFeed);
      httpClient=WiFiClient();
      haveClient=false;
      return;
    }
    beginResponse(200,"text/event-stream","retry: 5000\n\nevent: busy\ndata: Stream slots in use\n\n");
    return;
  }
  if(requestLine.startsWith("POST /servo?")){
    unsigned long token=0, sequence=0;
    int mask=0, angle=0, end=0;
    char pose=0, version=0;
    bool hold=false, release=false;
    int fields=sscanf(requestLine.c_str(),"POST /servo?t=%lu&q=%lu&i=%d&a=%3d HTTP/1.%c%n",
                      &token,&sequence,&mask,&angle,&version,&end);
    if(fields!=5){ // &h=1: keep the pulse on (clamp) until a release
      fields=sscanf(requestLine.c_str(),"POST /servo?t=%lu&q=%lu&i=%d&a=%3d&h=1 HTTP/1.%c%n",
                    &token,&sequence,&mask,&angle,&version,&end);
      hold=fields==5;
    }
    if(fields!=5){ // &r=1: release, stop the pulse
      fields=sscanf(requestLine.c_str(),"POST /servo?t=%lu&q=%lu&i=%d&r=1 HTTP/1.%c%n",
                    &token,&sequence,&mask,&version,&end);
      release=fields==4;
      if(release){fields=5;angle=0;}
    }
    if(fields!=5){ // Fallback for older P/R pose format (P = 20 deg, R = 0 deg)
      fields=sscanf(requestLine.c_str(),"POST /servo?t=%lu&q=%lu&i=%d&p=%c HTTP/1.%c%n",
                    &token,&sequence,&mask,&pose,&version,&end);
      angle=pose=='P' ? 20 : pose=='R' ? 0 : 91;
    }
    if(fields!=5 || requestLine[end]!='\0' || (version!='0' && version!='1') ||
       mask<1 || mask>=(1<<WhiskerServos::COUNT) || angle < -90 || angle > 90 || !sequence){
      beginResponse(400,"text/plain","Invalid servo command");return;
    }
    if(!topHatReady()){disarm(driveSpStatus(),true);beginResponse(409,"text/plain",driveSpStatus());return;}
    if(!sessionToken || sessionToken!=token){
      beginResponse(409,"text/plain","Expired session or old servo command");return;
    }
    if(fatalFault || !networkOK()){disarm("Controller unavailable");beginResponse(503,"text/plain",stateReason);return;}
    // Validate every selected servo before moving any of them
    for(int i=0;i<WhiskerServos::COUNT;++i){
      if(!(mask & (1<<i)))continue;
      const auto &servo=WhiskerServos::arms[i];
      if(!servo.ready){beginResponse(503,"text/plain","Servo PWM unavailable");return;}
      if(sequence<=servo.lastSequence){beginResponse(409,"text/plain","Old servo command");return;}
    }
    for(int i=0;i<WhiskerServos::COUNT;++i){
      if(!(mask & (1<<i)))continue;
      auto &servo=WhiskerServos::arms[i];
      if(release){servo.stop();servo.lastSequence=sequence;continue;}
      if(!servo.move(angle,hold)){
        disarm("Servo PWM failed");beginResponse(503,"text/plain",stateReason);return;
      }
      servo.lastSequence=sequence;
    }
    ++driveActions.pending;
    sendBoardState();return;
  }
  if(requestLine=="POST /user-stop HTTP/1.1" || requestLine=="POST /user-stop HTTP/1.0"){
    driveActions.manualStop();
    disarm("User STOP"); sendBoardState();return;
  }
  if(requestLine=="POST /window-left HTTP/1.1" || requestLine=="POST /window-left HTTP/1.0"){
    if(!(AUTONOMOUS_BENCH_TEST && route.active))disarm("Controller window left");
    sendBoardState();return;
  }
  // /run-stop?t=..: ends the running route at once, control stays enabled (beacon identified on the way).
  if(requestLine.startsWith("POST /run-stop?")){
    unsigned long token=0; int end=0; char version=0;
    if(sscanf(requestLine.c_str(),"POST /run-stop?t=%lu HTTP/1.%c%n",&token,&version,&end)!=2 || requestLine[end]!='\0' ||
       (version!='0' && version!='1')){beginResponse(400,"text/plain","Invalid stop request");return;}
    if(!token || token!=sessionToken){beginResponse(409,"text/plain","Expired session");return;}
    if(route.active)endRunArmed("Beacon identified: run stopped");
    sendBoardState();return;
  }
  if(requestLine=="POST /stop HTTP/1.1" || requestLine=="POST /stop HTTP/1.0"){
    disarm("User STOP"); sendBoardState();return;
  }
  if(requestLine=="POST /arm HTTP/1.1" || requestLine=="POST /arm HTTP/1.0"){
    if(!topHatReady()){beginResponse(409,"text/plain",driveSpStatus());return;}
    if(fatalFault || !networkOK()){
      beginResponse(503,"text/plain","Not ready; inspect board and wiring");return;
    }
    if(sessionToken){beginResponse(409,"text/plain","Already armed; STOP before taking control");return;}
    ControlLink::watch(USE_AP_MODE,httpClient.remoteIP());
    stopOutputs(); sessionToken=esp_random(); if(!sessionToken)sessionToken=1;
    driveActions.direction='S';
    for(auto &servo : WhiskerServos::arms)servo.lastSequence=0;
    lastSequence=0; lastCommandMs=millis(); stateReason="Armed";
    snprintf(reply,sizeof(reply),"{\"token\":%lu}",(unsigned long)sessionToken);
    beginResponse(200,"application/json",reply);return;
  }
  const bool routeRequest=requestLine.startsWith("POST /route?");
  if(routeRequest || requestLine.startsWith("POST /lap?")){
    unsigned long token=0;
    int duty=0, end=0; char version=0;
    // Older controller pages include their manual duty in this request.
    const char* format=routeRequest?"POST /route?t=%lu HTTP/1.%c%n":"POST /lap?t=%lu HTTP/1.%c%n";
    if ((sscanf(requestLine.c_str(),format,&token,&version,&end)!=2 &&
         (routeRequest || sscanf(requestLine.c_str(),"POST /lap?t=%lu&p=%3d HTTP/1.%c%n",&token,&duty,&version,&end)!=3)) ||
        requestLine[end]!='\0' || (version!='0' && version!='1')){
      beginResponse(400,"text/plain","Invalid lap request");return;
    }
    if(!token || token!=sessionToken || runActive || fatalFault || !topHatReady() || !networkOK()){
      beginResponse(409,"text/plain","Enable control and stop manual driving first");return;
    }
    const uint32_t now=millis();
    if(!wallRange(TofSensors::RIGHT_FRONT).ready(now)){   // the follower's reference; the other two may be missing
      beginResponse(409,"text/plain","Need a fresh right-front ToF sample");return;
    }
    wall.start(now);dead=DeadPoint{};rampWatch.reset();
    route.stalls[0]=route.stalls[1]=0;
    navMode=false;
    route.active=true;route.status="Simple: start";route.startMs=route.lastStepMs=now;
    route.lastMotion[0]=route.lastMotion[1]=now;route.frontStamp=0;route.worstUs=0;
    Encoders::read(route.prevCount,nullptr);
    runActive=true;stateReason=route.status;
    routeLeg="Simple";RouteLog::begin(now,esp_random());sampleRouteLog(false);
    sendBoardState();return;
  }
  // Vive navigation: target as a Vive reading (us). The car plans a path on the floor and drives there.
  if(requestLine.startsWith("POST /goto?")){
    unsigned long token=0;
    int x=0, y=0, end=0, goal=-1, lift=NAV_LIFT_NONE, head=1000; char version=0;   // head 1000: not given
    bool mid=false;   // /goto?t=..&m=1[&h=..]: to the beacon search point at midfield
    // /goto?t=..&u=..&v=..&h=..: to a place on the field (mm in the team frame, not a Vive reading: it stays
    // the same place when the Vive fit is renewed), with the placed heading told (straight legs, no heading
    // search). The run ends with control still enabled. Beacon find.
    bool point=false;
    // /goto?t=..&g=0..3&w=1: the wall follower drives to the goal, Vive says where to stop (see WallGoal).
    bool wallRun=false;
    {const int at=requestLine.indexOf("&w=1 HTTP/");if(at>0){wallRun=true;requestLine.remove(at,4);}}
    // &e=1 (last): high goal by Vive, climb from the far ramp end (C3-C4). Beacon run.
    bool farEnd=false;
    {const int at=requestLine.indexOf("&e=1 HTTP/");if(at>0){farEnd=true;requestLine.remove(at,4);}}
    // /goto?t=..&g=0..3 scores in a goal instead of going to a Vive reading: 0 red low, 1 blue low,
    // 2 red high, 3 blue high. Optional &l=30..90: lift angle to set in front of the goal (beacon run).
    // Optional &h=-180..180: the car stands square with its nose along this heading (deg, 0 = +u, 90 = +v).
    if(sscanf(requestLine.c_str(),"POST /goto?t=%lu&m=1&h=%d HTTP/1.%c%n",&token,&head,&version,&end)==3 &&
       requestLine[end]=='\0' && (version=='0' || version=='1') && head>=-180 && head<=180){
      mid=true;
    } else if(head=1000, sscanf(requestLine.c_str(),"POST /goto?t=%lu&m=1 HTTP/1.%c%n",&token,&version,&end)==2 &&
       requestLine[end]=='\0' && (version=='0' || version=='1')){
      mid=true;
    } else if(sscanf(requestLine.c_str(),"POST /goto?t=%lu&g=%d&h=%d HTTP/1.%c%n",&token,&goal,&head,&version,&end)==4 &&
       requestLine[end]=='\0' && (version=='0' || version=='1') && goal>=0 && goal<=3 && head>=-180 && head<=180){
    } else if(head=1000, sscanf(requestLine.c_str(),"POST /goto?t=%lu&g=%d&l=%d HTTP/1.%c%n",&token,&goal,&lift,&version,&end)==4 &&
       requestLine[end]=='\0' && (version=='0' || version=='1') && goal>=0 && goal<=3 && lift>=30 && lift<=90){
    } else if(lift=NAV_LIFT_NONE, sscanf(requestLine.c_str(),"POST /goto?t=%lu&g=%d HTTP/1.%c%n",&token,&goal,&version,&end)==3 &&
       requestLine[end]=='\0' && (version=='0' || version=='1') && goal>=0 && goal<=3){
    } else if(goal=-1, sscanf(requestLine.c_str(),"POST /goto?t=%lu&u=%d&v=%d&h=%d HTTP/1.%c%n",&token,&x,&y,&head,&version,&end)==5 &&
       requestLine[end]=='\0' && (version=='0' || version=='1') && x>=0 && x<=1524 && y>=0 && y<=3658 && head>=-180 && head<=180){
      point=true;
    } else if(head=1000, goal=-1, sscanf(requestLine.c_str(),"POST /goto?t=%lu&u=%d&v=%d HTTP/1.%c%n",&token,&x,&y,&version,&end)==4 &&
       requestLine[end]=='\0' && (version=='0' || version=='1') && x>=0 && x<=1524 && y>=0 && y<=3658){
      point=true;   // no heading told: the board finds it from the Vive track
    } else if(head=1000, goal=-1, sscanf(requestLine.c_str(),"POST /goto?t=%lu&x=%d&y=%d HTTP/1.%c%n",&token,&x,&y,&version,&end)!=4 ||
       requestLine[end]!='\0' || (version!='0' && version!='1') || x<1000 || x>8000 || y<1000 || y>8000){
      beginResponse(400,"text/plain","Invalid Vive target");return;
    }
    if(!token || token!=sessionToken || runActive || fatalFault || !topHatReady() || !networkOK()){
      beginResponse(409,"text/plain","Enable control and stop driving first");return;
    }
    const uint32_t now=millis();
    if(wallRun){
      if(goal<0){beginResponse(400,"text/plain","Wall run needs a goal");return;}
      if(!wallRange(TofSensors::RIGHT_FRONT).ready(now)){
        beginResponse(409,"text/plain","Need a fresh right-front ToF sample");return;
      }
      wall.start(now);dead=DeadPoint{};rampWatch.reset();
      route.stalls[0]=route.stalls[1]=0;
      navMode=false;navStayArmed=false;navFrames=ViveReceiver::frames;navLift=NAV_LIFT_NONE;
      wallGoal=WallGoal{};wallGoal.goal=goal;
      if(goal>=2)WhiskerServos::arms[1].move(90,true);   // lift up for the climb
      route.active=true;route.status="Simple: start";route.startMs=route.lastStepMs=now;
      route.lastMotion[0]=route.lastMotion[1]=now;route.frontStamp=0;route.worstUs=0;
      Encoders::read(route.prevCount,nullptr);
      runActive=true;stateReason=route.status;
      routeLeg="Wall";RouteLog::begin(now,esp_random());sampleRouteLog(false);
      sendBoardState();return;
    }
    const char* refused=nullptr;
    if(mid){goal=-1;refused=nav.startField(now,ViveNav::BEACON_U,ViveNav::BEACON_V,head!=1000,head*3.14159265358979/180);}
    else if(point)refused=nav.startField(now,x*0.001,y*0.001,head!=1000,head*3.14159265358979/180);
    else if(goal>=0)nav.startScore(now,goal,head!=1000,head*3.14159265358979/180,farEnd); else refused=nav.start(now,x,y);
    if(refused){beginResponse(409,"text/plain",refused);return;}
    navMode=true;navStayArmed=point;navFrames=ViveReceiver::frames;navLift=goal>=2?30:goal>=0?lift:NAV_LIFT_NONE;
    // High goal: GPIO3 upper (90, held) for the climb, a claw at 30 scrapes on the ramp (seen 2026-12-09:
    // the two angles were the wrong way round here and the claw went down at the start).
    if(goal>=2)WhiskerServos::arms[1].move(90,true);
    route.active=true;route.status="Nav: start";route.startMs=route.lastStepMs=now;
    route.lastMotion[0]=route.lastMotion[1]=now;route.frontStamp=0;route.worstUs=0;
    Encoders::read(route.prevCount,nullptr);
    runActive=true;stateReason=route.status;
    routeLeg="Vive";RouteLog::begin(now,esp_random());sampleRouteLog(false);
    sendBoardState();return;
  }
  // New floor fit from the page (8 numbers of H row by row, the ninth is 1). Kept until reset.
  if(requestLine.startsWith("POST /fit?")){
    double h[8]; int end=0; char version=0;
    if(sscanf(requestLine.c_str(),"POST /fit?h=%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf HTTP/1.%c%n",
              &h[0],&h[1],&h[2],&h[3],&h[4],&h[5],&h[6],&h[7],&version,&end)!=9 ||
       requestLine[end]!='\0' || (version!='0' && version!='1')){
      beginResponse(400,"text/plain","Invalid fit");return;
    }
    if(route.active){beginResponse(409,"text/plain","Stop the route first");return;}
    for(int i=0;i<8;++i)ViveNav::H[i]=h[i];
    ViveNav::H[8]=1;
    beginResponse(200,"text/plain","Fit stored");return;
  }
  if(requestLine.startsWith("POST /drive?")){
    if(route.active){beginResponse(409,"text/plain","Stop lap before manual driving");return;}
    if(!topHatReady()){disarm(driveSpStatus(),true);beginResponse(409,"text/plain",driveSpStatus());return;}
    if(fatalFault){disarm("Motor fault; reset after checking hardware");
      beginResponse(503,"text/plain","Motor fault; reset after checking hardware");return;}
    unsigned long token=0, sequence=0;
    int percent=-1, end=0; char dir=0, version=0;
    const int fields=sscanf(requestLine.c_str(),
      "POST /drive?t=%lu&q=%lu&d=%c&p=%d HTTP/1.%c%n",
      &token,&sequence,&dir,&percent,&version,&end);
    if(fields!=5 || requestLine[end]!='\0' || (version!='0' && version!='1') ||
       token>UINT32_MAX || sequence>UINT32_MAX || !sequence ||
       percent<0 || percent>MAX_DUTY_PERCENT || !strchr("FBLRSQEZC",dir)){
      disarm("Invalid drive request");beginResponse(400,"text/plain","Invalid drive parameters");return;
    }
    if(!sessionToken || token!=sessionToken || sequence<=lastSequence){
      beginResponse(409,"text/plain","Expired session or old command; enable again if needed");return;
    }
    lastSequence=(uint32_t)sequence;
    driveActions.acceptDirection(dir);
    lastCommandMs=millis();
    if(dir=='S' || percent==0){stopOutputs();stateReason="Released: stopped";}
    else{
      const int pwm=percent*255/100, half=pwm/2;
      // L/R pivot in place, as in final_project_nm. Diagonals (Q forward-left, E forward-right,
      // Z back-left, C back-right) curve: the inner wheel runs at half the outer wheel's duty.
      int left=pwm, right=pwm;
      switch(dir){
        case 'B': left=-pwm; right=-pwm; break;
        case 'L': left=-pwm; break;
        case 'R': right=-pwm; break;
        case 'Q': left=half; break;
        case 'E': right=half; break;
        case 'Z': left=-half; right=-pwm; break;
        case 'C': left=-pwm; right=-half; break;
      }
      targetPWM[0]=left;
      targetPWM[1]=right;
      runActive=true;
      stateReason="Driving (open loop)";
    }
    sendBoardState();
    return;
  }
  // Field calibration feed (ViveCalibration page on the laptop): Vive status and x/y in us,
  // ToF front / right-front / right-rear in mm (-1 no reading, -2 offline).
  if(requestLine=="GET /calib-state HTTP/1.1" || requestLine=="GET /calib-state HTTP/1.0"){
    uint16_t x,y;ViveReceiver::snapshot(x,y);
    using namespace TofSensors;
    snprintf(reply,sizeof(reply),"{\"ms\":%lu,\"vs\":%u,\"vx\":%u,\"vy\":%u,\"tof\":[%d,%d,%d]}",
             (unsigned long)millis(),unsigned(ViveReceiver::status()),unsigned(x),unsigned(y),
             distanceMm[FRONT],distanceMm[RIGHT_FRONT],distanceMm[RIGHT_REAR]);
    beginResponse(200,"application/json",reply);return;
  }
  // /m7-state keeps its old path so existing recorders work; /simple-state is the same data.
  if(requestLine=="GET /m7-state HTTP/1.1" || requestLine=="GET /m7-state HTTP/1.0" ||
     requestLine=="GET /simple-state HTTP/1.1" || requestLine=="GET /simple-state HTTP/1.0"){
    int32_t counts[2],edges[2];Encoders::read(counts,edges);
    snprintf(reply,sizeof(reply),
      "{\"firmware\":\"simple-wall\",\"cruise\":%d,\"target_mm\":%d,\"range_mm\":%d,\"enc_gpio\":[4,21],"
      "\"edges\":[%ld,%ld],\"signed_counts\":[%ld,%ld],\"state\":%d,\"corners\":%d,\"waypoint\":%d,"
      "\"heading_deg\":%.1f,\"travel_mm\":%.0f,\"last_corner_end\":%u,\"max_update_us\":%lu}",
      SimpleWall::CRUISE_PWM,SimpleWall::TARGET_MM,NAV_RANGE_MM,(long)edges[0],(long)edges[1],
      (long)counts[0],(long)counts[1],int(wall.state),wall.corners,wall.corners,
      wall.heading*57.29578,wall.travel,unsigned(wall.lastCornerEnd),(unsigned long)route.worstUs);
    beginResponse(200,"application/json",reply);return;
  }
  if(requestLine=="GET /state HTTP/1.1" || requestLine=="GET /state HTTP/1.0"){
    sendBoardState();return;
  }
  if(requestLine=="GET /route-log.csv HTTP/1.1" || requestLine=="GET /route-log.csv HTTP/1.0"){
    if(route.active){beginResponse(409,"text/plain","Stop the route before exporting");return;}   // readable after a run without STOP
    if(!RouteLog::count){beginResponse(404,"text/plain","No recorded route since boot");return;}
    beginResponse(200,"text/csv","elapsed_ms,leg,front_mm,right_rear_mm,front_age_ms,right_rear_age_ms,vive_x_us,vive_y_us,applied_pwm_l,applied_pwm_r,state,right_front_mm,right_front_age_ms,nav_u_mm,nav_v_mm,nav_heading_deg,nav_target_u_mm,nav_target_v_mm\r\n");
    responseHeaderLength=snprintf(responseHeader,sizeof(responseHeader),
      "HTTP/1.0 200 OK\r\nContent-Type: text/csv\r\nContent-Disposition: attachment; filename=Team2_Route_P1-P4_%08lx.csv\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",(unsigned long)RouteLog::runId);
    csvNextRow=0;return;
  }
  if(requestLine=="GET /map HTTP/1.1" || requestLine=="GET /map HTTP/1.0"){
    beginResponse(200,"text/html; charset=utf-8",fieldMapPage);return;
  }
  if(requestLine=="GET /vive-collect HTTP/1.1" || requestLine=="GET /vive-collect HTTP/1.0"){
    beginResponse(200,"text/html; charset=utf-8",viveCollectionPage);return;
  }
  if(requestLine=="GET / HTTP/1.1" || requestLine=="GET / HTTP/1.0"){
    beginResponse(200,"text/html; charset=utf-8",body);return;
  }
  beginResponse(404,"text/plain","Not found");
}

void sendBoardState(){
    uint32_t irPeriodUs;
    bool irHasEdges;
    uint16_t x,y;
    viveSnapshot(x,y);
    unsigned servoMask=0;
    for(int i=0;i<WhiskerServos::COUNT;++i)servoMask|=unsigned(WhiskerServos::arms[i].ready)<<i;
    char sp[12]="null", report[8]="null";
    noInterrupts();
    const unsigned seenHz=irSeenHz;
    const unsigned long seenAgeMs=seenHz ? (micros()-irLastConfirmedUs)/1000 : 0;
    interrupts();
    if(hat.sp>=0)snprintf(sp,sizeof(sp),"%d",hat.sp);
    if(hat.writeOK)snprintf(report,sizeof(report),"%u",unsigned(lastReport));
    snprintf(reply,sizeof(reply),
      "{\"dryRun\":false,\"benchTest\":%s,\"testSp\":%d,\"armed\":%s,\"targetL\":%d,\"targetR\":%d,"
      "\"actions\":%lu,\"actionMode\":%s,\"lap\":%s,\"lapCorners\":%d,\"routeLeg\":\"%s\","
      "\"turnMs\":%lu,\"pendingReport\":%llu,\"uncertainTotal\":%llu,"
      "\"viveX\":%u,\"viveY\":%u,\"servoMask\":%u,"
      "\"sp\":%s,\"report\":%s,\"rx\":%lu,\"hatReady\":%s,\"hatStatus\":\"%s\",\"hatWireError\":%u,\"benchMs\":%lu,"
      "\"left\":%d,\"right\":%d,\"maxPercent\":%d,\"beaconHz\":%u,\"beaconSeenHz\":%u,\"beaconAgeMs\":%lu,\"navTh\":%d,\"reason\":\"%s\"}",
      AUTONOMOUS_BENCH_TEST?"true":"false",testStamina.points,sessionToken?"true":"false",
      targetPWM[0],targetPWM[1],(unsigned long)lastActions,SP_COUNTS_ACTIONS_ONLY?"true":"false",
      route.active?"true":"false",wall.corners,"",
      (unsigned long)turnMs(),(unsigned long long)pendingReport,(unsigned long long)uncertainTotal,
      unsigned(x),unsigned(y),servoMask,
      sp,report,(unsigned long)lastRequests,topHatReady()?"true":"false",topHatStatus(),unsigned(lastHatWireError),
      (unsigned long)hat.remainingMs(millis()),appliedPWM[0],appliedPWM[1],MAX_DUTY_PERCENT,(unsigned)readBeaconHz(irPeriodUs,irHasEdges),seenHz,seenAgeMs,
      nav.headingKnown ? int(lround(ViveNav::wrap(nav.th)*180/3.14159265358979)) : 1000,stateReason);   // navTh: heading (deg) as the last Vive run left it
    beginResponse(200,"application/json",reply);
}

void closeHTTP(){httpClient.stop();haveClient=false;csvNextRow=-1;}

void serviceHTTP(){
  // Handle HTTP in small chunks so we don't block the motor loop
  if(!haveClient){
    httpClient=server.accept();
    if(!httpClient)return;
    haveClient=true;readingHeaders=true;firstLine=true;
    requestLine="";headerBytes=lineBytes=0;clientStartedMs=millis();
  }
  if(millis()-clientStartedMs>=HTTP_TIMEOUT_MS || !httpClient.connected()){
    closeHTTP();return;
  }
  if(readingHeaders){
    for(int budget=0;budget<128 && httpClient.available();++budget){
      const char c=(char)httpClient.read();
      if(++headerBytes>4096){closeHTTP();return;}
      if(c=='\r')continue;
      if(c=='\n'){
        if(firstLine){
          if(lineBytes==0){closeHTTP();return;}
          firstLine=false;
        }
        else if(lineBytes==0){handleRequest();return;}
        lineBytes=0;
      }else{
        if(++lineBytes>512 || (firstLine && requestLine.length()>=190)){closeHTTP();return;}
        if(firstLine)requestLine+=c;
      }
    }
    return;
  }
  const char* data=sendingHeader?responseHeader:responseBody;
  const size_t length=sendingHeader?responseHeaderLength:responseBodyLength;
  size_t amount=length-txOffset;if(amount>512)amount=512;
  // Non-blocking send so a full TCP buffer doesn't stall motor timeouts
  const int n=::send(httpClient.fd(),data+txOffset,amount,MSG_DONTWAIT);
  if(n<0){if(errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR)closeHTTP();return;}
  if(n==0){closeHTTP();return;}
  clientStartedMs=millis(); // A response making progress is still healthy, including a page reload.
  txOffset+=(size_t)n;
  if(txOffset==length){
    if(sendingHeader){sendingHeader=false;txOffset=0;}
    else if(csvNextRow>=0 && unsigned(csvNextRow)<RouteLog::count){
      const auto &r=RouteLog::rows[csvNextRow++];
      // Vive reading and the navigation estimate: a run can be traced afterwards from this file alone.
      responseBodyLength=snprintf(reply,sizeof(reply),"%lu,%s,%d,%d,%lu,%lu,%u,%u,%d,%d,%s,%d,%lu,%d,%d,%d,%d,%d\r\n",
        (unsigned long)r.ms,r.leg,r.front,r.left,(unsigned long)r.frontAge,(unsigned long)r.leftAge,
        unsigned(r.viveX),unsigned(r.viveY),r.pwmL,r.pwmR,r.reason,r.right,(unsigned long)r.rightAge,
        r.navU,r.navV,r.navTh,r.navTu,r.navTv);
      responseBody=reply;txOffset=0;
    }
    else closeHTTP();
  }
}

// Setup of Main Loop 
void showHelp(){
  if(UNLIMITED_SP)Serial.println("# TEMPORARY: UNLIMITED_SP is on, SP does not stop the car");
  if(AUTONOMOUS_BENCH_TEST)Serial.println("# Autonomous test: local SP enabled; physical TopHat and ToF I2C active");
  Serial.println("# t=trace 10 TopHat reporting windows over USB; v=Vive print on/off (t_ms status x y)");
  Serial.printf("# Final Project: web drive / IR / TopHat (SDA %d, SCL %d); 0/s=STOP; h=STOP + help/IP\n", TOPHAT_SDA, TOPHAT_SCL);
  Serial.print("# Open http://");
  Serial.println((USE_AP_MODE?WiFi.softAPIP():WiFi.localIP()).toString());
}

void setup(){
  for(int i=0;i<2;++i){
    pinMode(in1Pins[i],OUTPUT);pinMode(in2Pins[i],OUTPUT);
    digitalWrite(in1Pins[i],LOW);digitalWrite(in2Pins[i],LOW);
  }
  bool okL=ledcAttach(L_PWM,PWM_FREQUENCY,8);
  bool okR=ledcAttach(R_PWM,PWM_FREQUENCY,8);
  if(okL)okL=ledcWrite(L_PWM,0);
  if(okR)okR=ledcWrite(R_PWM,0);
  motorReady=okL && okR;
  if(!motorReady){fatalFault=true;stateReason="PWM init failed";}
  for(auto &servo : WhiskerServos::arms)servo.begin();
  Serial.begin(115200);
  TofSensors::holdAllInReset();
  wireReady=Wire.begin(TOPHAT_SDA,TOPHAT_SCL,TofSensors::BUS_HZ);
  Wire.setTimeOut(10);
  if(wireReady)TofSensors::begin();
  pinMode(IR_PIN,INPUT);
  attachInterrupt(digitalPinToInterrupt(IR_PIN),onIREdge,RISING);
  Encoders::begin();
  ViveReceiver::begin();
  const uint32_t start=millis();
  while(!Serial && millis()-start<1200)delay(10);
  WiFi.setHostname("meam5100-team2");
  WiFi.onEvent(ControlLink::onDisconnect,USE_AP_MODE ? ARDUINO_EVENT_WIFI_AP_STADISCONNECTED : ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  if(USE_AP_MODE){
    WiFi.mode(WIFI_AP);
    networkStarted=WiFi.softAP(AP_SSID,AP_PASSWORD);
  }else{
    WiFi.mode(WIFI_STA);
    if (!WiFi.config(STA_IP, STA_GATEWAY, STA_SUBNET)) {
      Serial.println("# Static IP configuration failed; network remains disabled.");
      return;
    }
    WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
    const uint32_t joinStart=millis();
    while(WiFi.status()!=WL_CONNECTED && millis()-joinStart<15000)delay(50);
    networkStarted=WiFi.status()==WL_CONNECTED;
  }
  if(networkStarted){
    windowStart=millis();
    server.begin();
    if(!fatalFault)stateReason="Stopped; enable control first";
  }
  else Serial.println("# WiFi startup failed. Check credentials/network and reset. No automatic AP fallback.");
  Serial.println("# Team 2 simple right wall / encoders / all PWM 255 / target 150 mm / ToF-ended corners / stopped at boot");
  showHelp();
}

void loop(){
  if(AUTONOMOUS_BENCH_TEST)testStamina.tick(millis());
  // Service TopHat first, then check safety before and after handling HTTP.
  serviceTopHat();
  serviceSafety();
  for(int i=0;i<16 && Serial.available();++i){
    const char c=(char)Serial.read();
    if(c=='0' || c=='s' || c=='S')disarm("Serial STOP");
    else if(c=='t' || c=='T')traceWindows=10;
    else if(c=='v' || c=='V')viveTrace=!viveTrace;
    else if(c=='h' || c=='H'){disarm("Help requested");showHelp();}
  }
  if(networkStarted){serviceHTTP();serviceIRStream();}
  TofSensors::service();
  if(wireReady && !runActive && !route.active)TofSensors::retryOffline();   // standing still: start offline ToF again
  ViveReceiver::service();
  printVive();
  serviceSafety();serviceWallLap();serviceViveNav();serviceMotors();
  sampleRouteLog(false);
  delay(1); // short yield
}
