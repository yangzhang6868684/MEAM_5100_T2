/*
  MEAM 5100 Final Project - minimum check-off
*/

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include "TopHatState.h"
#include "TofSensors.h"
#include "WallLap.h"
#include "RouteLog.h"
#include "ControlLink.h"
#include "ViveReceiver.h"
#include "ViveCollectionPage.h"
#include "WhiskerServos.h"
#include <esp_random.h>
#include <lwip/sockets.h>
#include <errno.h>

// --- Wi-Fi & Network Settings ---
const bool USE_AP_MODE = true;                // true = ESP32 hosts its own Wi-Fi AP
constexpr bool AUTONOMOUS_BENCH_TEST = true;  // Local test SP controls motion. Physical TopHat still receives its reports.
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
<select id="route" aria-label="Wall-following route"><option value="route">1 to 2, turn right, then 3 to 4</option><option value="lap">Full left-wall lap</option></select>
<button id="lap" disabled>Start selected route</button>
<span id="lapState">Idle</span>
<p class="note">Start at point 1 facing point 2, with the rail on the left. Wall target: 12 cm. Base duty: 50%. Two valid front readings at or below 25 cm trigger a right pivot. A fresh weak right return allows pivoting in place. The forward offset requires a valid right distance of at least 12 cm.</p>
<p id="testNote" class="note" hidden>Autonomous test: a started route continues on board if Wi-Fi disconnects. Web STOP requires a connection. USB serial STOP: s.</p>
<p><a href="/route-log.csv" download>Download last 1–4 run (CSV)</a> · Save after stopping, before the next route or reset.</p>
<button id="refresh">Refresh status</button>
<span id="updated">Waiting for board status</span>
<p id="telemetry" role="status">Connecting to live sensors...</p>
<p>IR beacon: <strong id="beacon" aria-live="polite">Connecting...</strong>
<span id="irMeasured"></span></p>
<p>Vive position (GPIO10): <strong id="vive">Waiting for reading</strong></p>
<p><a href="/vive-collect" target="_blank" rel="noopener">Vive sampling · points 1–7</a></p>
<p>Front ToF (GPIO6): <strong id="tof6">Waiting...</strong><br>
Left ToF (GPIO15): <strong id="tof15">Waiting...</strong><br>
Right ToF (GPIO7): <strong id="tof7">Waiting...</strong></p>
<fieldset id="servos" disabled><legend>Whisker servos</legend>
<label for="servoAngle">Target angle: <output id="angleLabel" for="servoAngle">0°</output></label>
<input id="servoAngle" type="range" min="-90" max="90" step="1" value="0">
<p>Apply angle to <button data-servo="1">Left (GPIO8)</button>
<button data-servo="2">Right (GPIO3)</button> <button data-servo="3">Both</button></p>
<p id="servoResult" aria-live="polite"></p>
</fieldset>
<p>TopHat: <strong id="hat">Waiting for first report</strong></p>
<p id="testSpRow" hidden>Local test SP: <strong id="testSp"></strong>
<button id="resetSp" type="button">Reset test SP to 100</button></p>
<p id="traffic">Waiting for packet count...</p>
<pre id="state">Waiting for board state...</pre>
<p class="note">Manual turns pivot in place with the wheels spinning in opposite directions.
After a timeout or STOP, explicitly enable control again. Use one controller tab only.</p>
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
$('servoAngle').oninput=()=>{$('angleLabel').textContent=$('servoAngle').value+'\u00b0';};
async function request(url, method='GET') {
  const r=await fetch(url,{method,cache:'no-store'});
  const text=await r.text();
  if(!r.ok) throw new Error(text || ('HTTP '+r.status));
  return text;
}
function emergencyStop(message='Stopped and disarmed', manual=false, windowLeft=false) {
  clearInterval(driveTimer);
  uiGeneration++; token=0; direction='S'; pointer=null;
  $('servos').disabled=true;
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
    $('servos').disabled=false;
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
document.querySelectorAll('[data-servo]').forEach(button=>{
  button.onclick=async()=>{
    if(!token)return;
    const myToken=token, mySeq=++servoSeq, angle=$('servoAngle').value;
    try {
      const result=await request('/servo?t='+myToken+'&q='+mySeq+'&i='+button.dataset.servo+
                                 '&a='+angle,'POST');
      if(token===myToken && mySeq===servoSeq){
        renderState(JSON.parse(result));
        $('servoResult').textContent='Last command: '+button.textContent+' '+angle+'\u00b0';
      }
    } catch(e) {
      if(token===myToken && mySeq===servoSeq)$('servoResult').textContent='Servo: '+e.message;
    }
  };
});
async function sendDirection(d) {
  if(!token) return;
  const myToken=token, mySeq=++seq, generation=uiGeneration;
  try {
    const result=await request('/drive?t='+myToken+'&q='+mySeq+'&d='+d+
                               '&p='+(d==='S'?0:$('duty').value),'POST');
    if(generation===uiGeneration && token===myToken && mySeq>lastRenderedDriveSeq){
      renderState(JSON.parse(result));
      lastRenderedDriveSeq=mySeq;
    }
  } catch(e) {
    // Ignore errors from older requests if a newer command already went out
    if(generation===uiGeneration && token===myToken && seq===mySeq) emergencyStop('Command failed: '+e.message);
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
  } catch(e){ $('connection').textContent='Connection lost: '+e.message; $('vive').textContent='Connection lost'; $('servos').disabled=true; $('arm').disabled=true; $('hat').textContent='Connection lost'; $('traffic').textContent=''; }
  finally{statusBusy=false;}
}
function renderState(s){
    testMode=s.benchTest;
    $('testSpRow').hidden=!testMode;
    if(testMode)showTestSp(s.testSp,s.armed);
    $('testNote').hidden=!testMode;
    routeRunning=s.lap;
    $('lap').disabled=!token || !s.armed || s.lap || !s.hatReady;
    $('lapState').textContent=(s.routeLeg || s.lapCorners+'/4 corners')+' | '+s.reason;
    document.querySelectorAll('[data-dir]').forEach(b=>b.disabled=s.lap);
    $('arm').disabled=!s.hatReady || s.armed;
    $('servos').disabled=!token || !s.armed || !s.hatReady;
    document.querySelectorAll('[data-servo]').forEach(b=>{
      const mask=Number(b.dataset.servo);
      b.disabled=(s.servoMask & mask)!==mask;
    });
    $('vive').textContent=s.viveX && s.viveY ? 'X '+s.viveX+' / Y '+s.viveY : 'No lock';
    $('updated').textContent='Last reading: '+new Date().toLocaleTimeString();
    $('hat').textContent='SP '+(s.sp===null?'unknown':s.sp)+' | '+s.hatStatus+
      (s.hatWireError?' (Wire '+s.hatWireError+')':'')+
      (s.benchMs?' ('+Math.ceil(s.benchMs/1000)+' s)':'');
    $('traffic').textContent='Last 500 ms: '+s.actions+' driver actions, '+s.rx+' HTTP requests | TopHat report: '+
      (s.report===null?'no confirmed write':s.report)+
      (s.pendingReport?' | Pending: '+s.pendingReport:'')+
      (s.uncertainTotal?' | Delivery uncertain since boot: '+s.uncertainTotal:'');
    $('duty').max=s.maxPercent;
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
    $('servos').disabled=true;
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
irEvents.onopen=()=>{ $('telemetry').textContent='Live sensor connection open'; refreshState(); };
irEvents.addEventListener('vive',event=>{
  const [x,y]=JSON.parse(event.data);
  $('vive').textContent=x && y ? 'X '+x+' / Y '+y+' us' : 'No lock';
});
irEvents.addEventListener('lap',event=>{
  const [active,corners,reason,leg]=JSON.parse(event.data);
  routeRunning=Boolean(active);
  $('lapState').textContent=(leg || corners+'/4 corners')+' | '+reason;
  if (!active && token && $('lap').disabled) refreshState();
});
irEvents.addEventListener('tof',event=>{
  const [right,left,front,rawRight,rawLeft,rawFront]=JSON.parse(event.data);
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
  $('tof7').textContent=label(right,rawRight);
  $('tof15').textContent=label(left,rawLeft);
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
WallLap::Controller lap;
const char* routeLeg="1-2";

void sampleRouteLog(bool terminal){
  if(!RouteLog::active)return;
  const uint32_t now=millis();
  if(!terminal && (now-RouteLog::sampleMs<100 || RouteLog::count>=RouteLog::CAPACITY-1))return;
  RouteLog::rows[RouteLog::count++]={now-RouteLog::startMs,now-TofSensors::lastSampleMs[TofSensors::FRONT],
    now-TofSensors::lastSampleMs[TofSensors::LEFT],int16_t(TofSensors::distanceMm[TofSensors::FRONT]),int16_t(TofSensors::distanceMm[TofSensors::LEFT]),
    int16_t(appliedPWM[0]),int16_t(appliedPWM[1]),routeLeg,stateReason,
    int16_t(TofSensors::distanceMm[TofSensors::RIGHT]),now-TofSensors::lastSampleMs[TofSensors::RIGHT]};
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

void disarm(const char* reason) {
  if(lap.phase!=WallLap::Phase::Idle)lap.finish(reason);
  for(auto &servo : WhiskerServos::arms)servo.stop();
  stopOutputs(); sessionToken=0; lastSequence=0; stateReason=reason;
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

bool topHatReady(){
  return AUTONOMOUS_BENCH_TEST ? testStamina.points > 0 : hat.permitsDrive(millis());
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
  noInterrupts();
  ViveReceiver::receiver.expire(micros());
  interrupts();
  windowStart += elapsed - elapsed % TOPHAT_PERIOD_MS;
  lastRequests=requestsThisWindow;
  requestsThisWindow=0;
  lastActions=driveActions.takeWindow();
  pendingReport+=lastRequests;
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
  if(!topHatReady() && sessionToken)disarm(driveSpStatus());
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
  if(sessionToken && !topHatReady()){disarm(driveSpStatus());return;}
  if(sessionToken && !(AUTONOMOUS_BENCH_TEST && lap.phase!=WallLap::Phase::Idle)
      && (ControlLink::lost() || !networkOK())){disarm("WiFi lost");return;}
  for(auto &servo : WhiskerServos::arms){
    if(!servo.active)continue;
    if(millis()-servo.started>=WhiskerServos::MOVE_MS)servo.stop();
  }
  if(!runActive || lap.phase!=WallLap::Phase::Idle)return;
  const uint32_t now=millis();
  if(now-lastCommandMs>=COMMAND_TIMEOUT_MS)disarm("Command timeout");
}

void serviceWallLap(){
  if(lap.phase==WallLap::Phase::Idle)return;
  const auto previousPhase=lap.phase;
  const bool wasWaiting=lap.waitingForToF;
  lap.update(millis(),TofSensors::distanceMm[TofSensors::FRONT],TofSensors::distanceMm[TofSensors::LEFT],
             TofSensors::lastSampleMs[TofSensors::FRONT],TofSensors::lastSampleMs[TofSensors::LEFT],
             TofSensors::distanceMm[TofSensors::FRONT]==TofSensors::WEAK_RETURN,
             TofSensors::distanceMm[TofSensors::RIGHT],TofSensors::lastSampleMs[TofSensors::RIGHT],
             appliedPWM[0],appliedPWM[1],TofSensors::distanceMm[TofSensors::RIGHT]==TofSensors::WEAK_RETURN);
  if(lap.phase==WallLap::Phase::Idle){disarm(lap.status);return;}
  if(lap.twoLeg)routeLeg=lap.phase==WallLap::Phase::RightTurn && !lap.bypassing && !lap.corners?"2-3 turn":lap.corners?"3-4":"1-2";
  if (lap.phase!=previousPhase || (lap.waitingForToF && !wasWaiting)) {
    // Cut motor output immediately for a lost reading or a pivot transition.
    stopOutputs();
    runActive=true;
  }
  targetPWM[0]=lap.pwmL; targetPWM[1]=lap.pwmR;
  stateReason=lap.status;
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
    const int delta=constrain(wanted-before,-PWM_STEP,PWM_STEP);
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
  unsigned lastLapCorners=0;
  int lastTestSp=-1;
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
    lastTestSp=-1;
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
    ViveReceiver::snapshot(viveX,viveY);
    char viveFrame[48];
    snprintf(viveFrame,sizeof(viveFrame),"event: vive\ndata: [%u,%u]\n\n",unsigned(viveX),unsigned(viveY));
    if(!sendIRFrame(viveFrame))return;
    if(viveOnly)return;
    if(AUTONOMOUS_BENCH_TEST && testStamina.points!=lastTestSp){
      char update[48];
      snprintf(update,sizeof(update),"event: test-sp\ndata: [%d,%d]\n\n",testStamina.points,int(sessionToken!=0));
      if(!sendIRFrame(update))return;
      lastTestSp=testStamina.points;
    }
    if(lap.status!=lastLapStatus || unsigned(lap.corners)!=lastLapCorners){
      const bool active=lap.phase!=WallLap::Phase::Idle;
      char update[144];
      snprintf(update,sizeof(update),"event: lap\ndata: [%d,%d,\"%s\",\"%s\"]\n\n",
               int(active),lap.corners,lap.status,lap.twoLeg?routeLeg:"");
      if(!sendIRFrame(update))return;
      lastLapStatus=lap.status;
      lastLapCorners=lap.corners;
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
    const int tofFrame[] = {distanceMm[RIGHT], distanceMm[LEFT], distanceMm[FRONT],
                            raw[RIGHT].mm, raw[RIGHT].status, raw[LEFT].mm, raw[LEFT].status,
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
  if(requestLine=="POST /reset-test-sp HTTP/1.1" || requestLine=="POST /reset-test-sp HTTP/1.0"){
    if(!AUTONOMOUS_BENCH_TEST){beginResponse(404,"text/plain","Not found");return;}
    testStamina.reset();
    sendBoardState();return;
  }
  if(AUTONOMOUS_BENCH_TEST){
    testStamina.receive(millis());
    if(!testStamina.points && sessionToken)disarm("Test SP exhausted");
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
    int fields=sscanf(requestLine.c_str(),"POST /servo?t=%lu&q=%lu&i=%d&a=%3d HTTP/1.%c%n",
                      &token,&sequence,&mask,&angle,&version,&end);
    if(fields!=5){ // Fallback for older P/R pose format (P = 20 deg, R = 0 deg)
      fields=sscanf(requestLine.c_str(),"POST /servo?t=%lu&q=%lu&i=%d&p=%c HTTP/1.%c%n",
                    &token,&sequence,&mask,&pose,&version,&end);
      angle=pose=='P' ? 20 : pose=='R' ? 0 : 91;
    }
    if(fields!=5 || requestLine[end]!='\0' || (version!='0' && version!='1') ||
       mask<1 || mask>3 || angle < -90 || angle > 90 || !sequence){
      beginResponse(400,"text/plain","Invalid servo command");return;
    }
    if(!topHatReady()){disarm(driveSpStatus());beginResponse(409,"text/plain",driveSpStatus());return;}
    if(!sessionToken || sessionToken!=token){
      beginResponse(409,"text/plain","Expired session or old servo command");return;
    }
    if(fatalFault || !networkOK()){disarm("Controller unavailable");beginResponse(503,"text/plain",stateReason);return;}
    // Validate both servos before moving either one
    for(int i=0;i<2;++i){
      if(!(mask & (1<<i)))continue;
      const auto &servo=WhiskerServos::arms[i];
      if(!servo.ready){beginResponse(503,"text/plain","Servo PWM unavailable");return;}
      if(sequence<=servo.lastSequence){beginResponse(409,"text/plain","Old servo command");return;}
    }
    for(int i=0;i<2;++i){
      if(!(mask & (1<<i)))continue;
      auto &servo=WhiskerServos::arms[i];
      if(!servo.move(angle)){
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
    if(!(AUTONOMOUS_BENCH_TEST && lap.phase!=WallLap::Phase::Idle))disarm("Controller window left");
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
    const int front=TofSensors::distanceMm[TofSensors::FRONT];
    const bool waitForRouteSensors=AUTONOMOUS_BENCH_TEST && routeRequest;
    if(!waitForRouteSensors && ((front<=0 && front!=TofSensors::WEAK_RETURN) || TofSensors::distanceMm[TofSensors::LEFT]<=0 ||
       TofSensors::distanceMm[TofSensors::LEFT]>WallLap::MAX_LEFT_WALL_MM ||
       now-TofSensors::lastSampleMs[TofSensors::FRONT]>WallLap::MAX_SAMPLE_AGE_MS ||
       now-TofSensors::lastSampleMs[TofSensors::LEFT]>WallLap::MAX_SAMPLE_AGE_MS)){
      beginResponse(409,"text/plain","Need fresh front ToF and left wall within 40 cm");return;
    }
    lap.start(now,routeRequest,waitForRouteSensors);runActive=true;
    stateReason=lap.status;
    if(routeRequest){routeLeg="1-2";RouteLog::begin(now,esp_random());sampleRouteLog(false);}
    sendBoardState();return;
  }
  if(requestLine.startsWith("POST /drive?")){
    if(lap.phase!=WallLap::Phase::Idle){beginResponse(409,"text/plain","Stop lap before manual driving");return;}
    if(!topHatReady()){disarm(driveSpStatus());beginResponse(409,"text/plain",driveSpStatus());return;}
    if(fatalFault){disarm("Motor fault; reset after checking hardware");
      beginResponse(503,"text/plain","Motor fault; reset after checking hardware");return;}
    unsigned long token=0, sequence=0;
    int percent=-1, end=0; char dir=0, version=0;
    const int fields=sscanf(requestLine.c_str(),
      "POST /drive?t=%lu&q=%lu&d=%c&p=%d HTTP/1.%c%n",
      &token,&sequence,&dir,&percent,&version,&end);
    if(fields!=5 || requestLine[end]!='\0' || (version!='0' && version!='1') ||
       token>UINT32_MAX || sequence>UINT32_MAX || !sequence ||
       percent<0 || percent>MAX_DUTY_PERCENT || !strchr("FBLRS",dir)){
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
      const int pwm=percent*255/100;
      // Manual L/R commands pivot in place, as in final_project_nm.
      targetPWM[0]=(dir=='B' || dir=='L')?-pwm:pwm;
      targetPWM[1]=(dir=='B' || dir=='R')?-pwm:pwm;
      runActive=true;
      stateReason="Driving (open loop)";
    }
    sendBoardState();
    return;
  }
  if(requestLine=="GET /state HTTP/1.1" || requestLine=="GET /state HTTP/1.0"){
    sendBoardState();return;
  }
  if(requestLine=="GET /route-log.csv HTTP/1.1" || requestLine=="GET /route-log.csv HTTP/1.0"){
    if(RouteLog::active || sessionToken){beginResponse(409,"text/plain","Press STOP before exporting");return;}
    if(!RouteLog::count){beginResponse(404,"text/plain","No recorded route since boot");return;}
    beginResponse(200,"text/csv","elapsed_ms,leg,front_mm,left_mm,front_age_ms,left_age_ms,vive_x_us,vive_y_us,applied_pwm_l,applied_pwm_r,state,right_mm,right_age_ms\r\n");
    responseHeaderLength=snprintf(responseHeader,sizeof(responseHeader),
      "HTTP/1.0 200 OK\r\nContent-Type: text/csv\r\nContent-Disposition: attachment; filename=Team2_Route_P1-P4_%08lx.csv\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",(unsigned long)RouteLog::runId);
    csvNextRow=0;return;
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
    ViveReceiver::snapshot(x,y);
    const unsigned servoMask=WhiskerServos::arms[0].ready | (WhiskerServos::arms[1].ready << 1);
    char sp[12]="null", report[8]="null";
    if(hat.sp>=0)snprintf(sp,sizeof(sp),"%d",hat.sp);
    if(hat.writeOK)snprintf(report,sizeof(report),"%u",unsigned(lastReport));
    snprintf(reply,sizeof(reply),
      "{\"dryRun\":false,\"benchTest\":%s,\"testSp\":%d,\"armed\":%s,\"targetL\":%d,\"targetR\":%d,"
      "\"actions\":%lu,\"actionMode\":false,\"lap\":%s,\"lapCorners\":%d,\"routeLeg\":\"%s\","
      "\"pendingReport\":%llu,\"uncertainTotal\":%llu,"
      "\"viveX\":%u,\"viveY\":%u,\"servoMask\":%u,"
      "\"sp\":%s,\"report\":%s,\"rx\":%lu,\"hatReady\":%s,\"hatStatus\":\"%s\",\"hatWireError\":%u,\"benchMs\":%lu,"
      "\"left\":%d,\"right\":%d,\"maxPercent\":%d,\"beaconHz\":%u,\"reason\":\"%s\"}",
      AUTONOMOUS_BENCH_TEST?"true":"false",testStamina.points,sessionToken?"true":"false",
      targetPWM[0],targetPWM[1],(unsigned long)lastActions,
      lap.phase!=WallLap::Phase::Idle?"true":"false",lap.corners,lap.twoLeg?routeLeg:"",
      (unsigned long long)pendingReport,(unsigned long long)uncertainTotal,
      unsigned(x),unsigned(y),servoMask,
      sp,report,(unsigned long)lastRequests,topHatReady()?"true":"false",topHatStatus(),unsigned(lastHatWireError),
      (unsigned long)hat.remainingMs(millis()),appliedPWM[0],appliedPWM[1],MAX_DUTY_PERCENT,(unsigned)readBeaconHz(irPeriodUs,irHasEdges),stateReason);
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
      // Leave the legacy Vive columns empty so existing route CSVs and tools share a schema.
      responseBodyLength=snprintf(reply,sizeof(reply),"%lu,%s,%d,%d,%lu,%lu,,,%d,%d,%s,%d,%lu\r\n",
        (unsigned long)r.ms,r.leg,r.front,r.left,(unsigned long)r.frontAge,(unsigned long)r.leftAge,
        r.pwmL,r.pwmR,r.reason,r.right,(unsigned long)r.rightAge);
      responseBody=reply;txOffset=0;
    }
    else closeHTTP();
  }
}

// Setup of Main Loop 
void showHelp(){
  if(AUTONOMOUS_BENCH_TEST)Serial.println("# Autonomous test: local SP enabled; physical TopHat and ToF I2C active");
  Serial.println("# t=trace 10 TopHat reporting windows over USB");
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
    else if(c=='h' || c=='H'){disarm("Help requested");showHelp();}
  }
  if(networkStarted){serviceHTTP();serviceIRStream();}
  TofSensors::service();
  serviceSafety();serviceWallLap();serviceMotors();
  sampleRouteLog(false);
  delay(1); // short yield
}
