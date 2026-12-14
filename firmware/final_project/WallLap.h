#pragma once
#include <math.h>
#include <stdint.h>
#include "RouteAssist.h"

// Clockwise perimeter, starting near a corner with the outer rail on the left.
// Distances are millimetres from each optical window.
namespace WallLap {
constexpr int WALL_MM = 120, CLOSE_LEFT_MM = 100, CORNER_MM = 250;
constexpr int MAX_LEFT_WALL_MM = 400;
constexpr int FRONT_CLEAR_MM = 275; // Below the observed weak-return boundary near 300 mm.
constexpr int LAP_DUTY_PERCENT = 50;
constexpr int LAP_PWM = (255 * LAP_DUTY_PERCENT + 50) / 100;
constexpr uint32_t LAP_LIMIT_MS = 60000, MAX_SAMPLE_AGE_MS = 350;
constexpr uint32_t TOF_RECOVERY_MS = 400;
constexpr float WALL_KP = 0.002f, WALL_KI = 0.0004f; // PWM fraction per mm and per mm-second
constexpr float MAX_STEER = 0.12f, MAX_INTEGRAL_TRIM = 0.03f;
enum class Phase { Idle, Follow, RightTurn, ProbeRight, Inspect, Offset, AlignLeft, Pass, ReturnLeft };
constexpr int RIGHT_OFFSET_CLEAR_MM = 120;
constexpr int LEFT_FLANK_MM = 160, RETURN_LEFT_CLEAR_MM = 220;
// Full-duty-equivalent milliseconds, computed from applied wheel PWM during the ramp.
// These are initial field-tuning values, not measured angles or distances.
constexpr int PROBE_EFFORT = 130 * 255, OFFSET_EFFORT = 280 * 255;
struct Controller {
  Phase phase = Phase::Idle;
  int corners = 0, pwmL = 0, pwmR = 0;
  int clearReadings = 0, lastFront = 0;
  uint32_t lastTurnFrontMs = 0;
  bool crossingGap = false;
  float integralTrim = 0;
  bool waitingForToF = false;
  uint32_t waitStartMs = 0;
  uint32_t gapStartMs = 0;
  uint32_t startMs = 0, phaseMs = 0, lastLeftMs = 0;
  const char* status = "Idle";
  bool twoLeg = false;
  bool resumeOnSensors = false, checkingStart = false;
  uint32_t gapSince = 0, goodSince = 0;
  bool gapActive = false, recoveringGap = false;
  RouteAssist::TofHistory guide;
  bool bypassing = false, sawFlank = false;
  uint32_t lastTick = 0, effort = 0, probeEffort = 0, lastSideMs = 0;
  int clearVotes = 0, wallVotes = 0;
  bool returnDeferred = false;

  void enter(Phase next, uint32_t now, const char* reason) {
    phase=next;
    phaseMs=now;
    effort=0;
    clearVotes=wallVotes=0;
    pwmL=pwmR=0;
    waitingForToF=false;
    status=reason;
  }

  void start(uint32_t now, bool route=false, bool waitForSensors=false) {
    *this = Controller{};
    phase = Phase::Follow;
    twoLeg = route;
    resumeOnSensors = checkingStart = route && waitForSensors;
    startMs = phaseMs = lastTick = now;
    status = checkingStart ? "Checking route start" : "Following left wall";
  }
  void startTurn(uint32_t now) {
    phase = Phase::RightTurn;
    phaseMs = now;
    crossingGap = gapActive = recoveringGap = waitingForToF = false;
    clearReadings = 0;
    lastTurnFrontMs = guide.frontStamp;
    integralTrim = 0;
    pwmL=pwmR=0;
  }
  void finish(const char* reason) {
    phase = Phase::Idle;
    pwmL = pwmR = 0;
    status = reason;
  }
  void updateDetour(uint32_t now, int front, int left, uint32_t frontMs, uint32_t leftMs,
                    bool freshFront, bool leftValid, bool weakFront, bool rightPivotReady, bool rightOffsetClear,
                    uint32_t dtMs, int appliedL, int appliedR) {
    const bool isProbe=phase==Phase::ProbeRight || phase==Phase::Inspect;
    const bool translating=phase==Phase::Offset || phase==Phase::Pass || phase==Phase::ReturnLeft;
    const bool frontValid=freshFront && front>0;
    // Beyond about 300 mm the front sensor reports weak returns. As in Follow, a fresh weak
    // return means open space unless the last real front reading was short.
    const bool weakSample=freshFront && weakFront;
    const bool openFront=weakSample && !(lastFront>0 && lastFront<FRONT_CLEAR_MM);
    const bool frontUsable=frontValid || openFront;
    const bool frontClear=frontValid ? front>=FRONT_CLEAR_MM : openFront;
    const int wheelEffort=abs(appliedL)<abs(appliedR)?abs(appliedL):abs(appliedR);
    if((isProbe || phase==Phase::AlignLeft || phase==Phase::Offset) && now-phaseMs>2500){
      if(phase==Phase::ProbeRight)finish("Right probe timed out");
      else if(phase==Phase::Inspect)finish("Timed out checking front after pivot");
      else if(phase==Phase::Offset)finish("Forward offset timed out");
      else finish("Left alignment timed out");
      return;
    }
    if((translating || phase==Phase::AlignLeft) && frontValid && front<=CORNER_MM){
      guide.observeToF(front,leftValid?left:0,frontMs,leftMs,CORNER_MM);
      waitingForToF=true;
      pwmL=pwmR=0;
      status="Checking next obstacle";
      if(guide.nearFront>=2){
        bypassing=true;
        enter(Phase::ProbeRight,now,"Next obstacle: probing right");
      }
      return;
    }
    if(translating || phase==Phase::AlignLeft)
      guide.observeToF(frontValid?front:0,leftValid?left:0,frontMs,leftMs,CORNER_MM);
    if(phase==Phase::ProbeRight){
      if(!rightPivotReady || !freshFront || (front<=0 && !weakFront)){
        waitingForToF=true;pwmL=pwmR=0;
        status=rightPivotReady?"Waiting for front ToF":"Waiting for right ToF sample";return;
      }
      waitingForToF=false;status="Probing right";
      if(appliedL>0 && appliedR<0)effort+=dtMs*wheelEffort;
      pwmL=LAP_PWM;pwmR=-LAP_PWM;
      if(effort>=PROBE_EFFORT){
        probeEffort=effort;
        enter(Phase::Inspect,now,"Checking front after right probe");
        lastTurnFrontMs=frontMs;
      }
      return;
    }
    if(phase==Phase::Inspect){
      // The probe has turned the sensor away from the short reading, so a new weak
      // sample counts as open here, as in RightTurn.
      if(!frontValid && !weakSample){clearVotes=wallVotes=0;return;}
      if(frontMs==lastTurnFrontMs)return;
      lastTurnFrontMs=frontMs;
      clearVotes=(weakSample || front>=FRONT_CLEAR_MM) ? clearVotes+1 : 0;
      wallVotes=(frontValid && front<=CORNER_MM) ? wallVotes+1 : 0;
      if(clearVotes>=2){
        if(weakSample)lastFront=0;
        bypassing=true;sawFlank=false;returnDeferred=false;
        guide=RouteAssist::TofHistory{};
        enter(Phase::Offset,now,"Passing obstacle on the right");
      }else if(wallVotes>=2 && rightPivotReady){
        if(!bypassing && twoLeg && corners==1){finish("Second leg complete: front wall detected");return;}
        startTurn(now);
        status=bypassing?"Turning around next obstacle":"Turning right at wall";
      }
      return;
    }
    if(phase==Phase::AlignLeft){
      if(!frontUsable || (frontValid && front<=CORNER_MM) || (leftValid && left<65)){
        waitingForToF=true;pwmL=pwmR=0;status="Waiting to straighten after offset";return;
      }
      waitingForToF=false;
      if(appliedL<0 && appliedR>0)effort+=dtMs*wheelEffort;
      pwmL=-LAP_PWM;pwmR=LAP_PWM;
      if(effort>=probeEffort){enter(Phase::Pass,now,"Passing alongside obstacle");lastSideMs=leftMs;}
      return;
    }
    if(!frontUsable || (phase==Phase::Offset && !rightOffsetClear)){
      waitingForToF=true;pwmL=pwmR=0;
      status=frontUsable?"Forward offset: waiting for right clearance":"Waiting for front ToF";return;
    }
    waitingForToF=false;
    pwmL=pwmR=LAP_PWM;
    if(phase==Phase::Offset){
      status="Passing obstacle on the right";
      if(appliedL>0 && appliedR>0)effort+=dtMs*wheelEffort;
      if(effort>=OFFSET_EFFORT)enter(Phase::AlignLeft,now,"Straightening after right offset");
      return;
    }
    if(leftMs!=lastSideMs){
      lastSideMs=leftMs;
      if(leftValid && left<=LEFT_FLANK_MM)sawFlank=true;
      clearVotes=leftValid && left>=RETURN_LEFT_CLEAR_MM ? clearVotes+1 : 0;
      wallVotes=leftValid && left>=CLOSE_LEFT_MM && left<=WALL_MM+20 ? wallVotes+1 : 0;
    }
    if(phase==Phase::ReturnLeft && (!leftValid || !frontClear ||
       (now-phaseMs>=900 && left>WALL_MM+20))){
      returnDeferred=true;
      enter(Phase::Pass,now,"Return deferred: continuing past obstacles");return;
    }
    if(phase==Phase::Pass && returnDeferred && leftValid && left<=LEFT_FLANK_MM)returnDeferred=false;
    if(phase==Phase::Pass && leftValid && !returnDeferred && clearVotes>=2 && frontClear &&
       (sawFlank || now-phaseMs>=600)){
      enter(Phase::ReturnLeft,now,"Steering back toward left wall");return;
    }
    const bool wallAlongside=phase==Phase::Pass && leftValid && now-phaseMs>=600 && wallVotes>=5;
    if(wallAlongside || (phase==Phase::ReturnLeft && (wallVotes>=2 || left<CLOSE_LEFT_MM))){
      bypassing=false;
      guide=RouteAssist::TofHistory{};
      integralTrim=0;lastLeftMs=0;crossingGap=gapActive=recoveringGap=false;
      enter(Phase::Follow,now,"Resuming left-wall control");return;
    }
    if(leftValid && left<CLOSE_LEFT_MM)pwmR=LAP_PWM*80/100;
    else if(phase==Phase::ReturnLeft)pwmL=LAP_PWM*70/100;
    status=phase==Phase::ReturnLeft?"Steering back toward left wall":"Continuing past obstacles";
    return;
  }
  void update(uint32_t now, int front, int left, uint32_t frontMs,
              uint32_t leftMs, bool weakFront, int right, uint32_t rightMs,
              int appliedL, int appliedR, bool weakRight) {
    if (phase == Phase::Idle) return;
    if (now-startMs >= LAP_LIMIT_MS) { finish("Lap time limit"); return; }
    const bool freshFront=now-frontMs<=MAX_SAMPLE_AGE_MS;
    const bool freshLeft=now-leftMs<=MAX_SAMPLE_AGE_MS;
    const bool freshRight=now-rightMs<=MAX_SAMPLE_AGE_MS;
    // A fresh weak return permits an in-place pivot but cannot establish lateral clearance.
    const bool rightPivotReady=freshRight && (right>0 || weakRight);
    const bool rightOffsetClear=freshRight && !weakRight && right>=RIGHT_OFFSET_CLEAR_MM;
    const bool leftValid=freshLeft && left>0;
    const uint32_t dtMs=now-lastTick;
    lastTick=now;
    if (front > 0 && freshFront) lastFront = front;
    if(phase!=Phase::Follow && phase!=Phase::RightTurn){
      updateDetour(now,front,left,frontMs,leftMs,freshFront,leftValid,weakFront,rightPivotReady,rightOffsetClear,dtMs,appliedL,appliedR);
      return;
    }
    if (phase==Phase::RightTurn) {
      if (now-phaseMs>=2200) {finish("Lap stopped: corner timeout");return;}
      if (!freshFront || (front<=0 && !weakFront)) {
        waitingForToF=true;
        clearReadings=0;
        pwmL=pwmR=0;
        status="Waiting for front ToF";
        return;
      }
      waitingForToF=false;
      status="Turning right";
      pwmL=LAP_PWM;
      pwmR=-LAP_PWM;
      if(frontMs==lastTurnFrontMs)return;
      lastTurnFrontMs=frontMs;
      const bool facingOpenSide=weakFront ? now-phaseMs>=850 : front>=FRONT_CLEAR_MM;
      clearReadings=(now-phaseMs>=450 && facingOpenSide) ? clearReadings+1 : 0;
      if(clearReadings<2)return;
      if(bypassing){
        sawFlank=false;returnDeferred=false;guide=RouteAssist::TofHistory{};
        enter(Phase::Pass,now,"Continuing after obstacle turn");lastSideMs=leftMs;return;
      }
      if(++corners==4){finish("Lap complete: four right turns");return;}
      phase=Phase::Follow;
      phaseMs=now;
      guide=RouteAssist::TofHistory{};
      lastLeftMs=0;
      pwmL=pwmR=0;
      if(weakFront)lastFront=0;
      status="Reacquiring left wall";
      return;
    }
    guide.observeToF(freshFront?front:0,freshLeft?left:0,frontMs,leftMs,CORNER_MM);
    const bool close=freshFront && front>0 && front<=CORNER_MM;
    const bool lostNearWall = weakFront && phase == Phase::Follow &&
                              ((lastFront && lastFront < FRONT_CLEAR_MM) || left > MAX_LEFT_WALL_MM);
    if(checkingStart){
      const bool frontReady=freshFront && (front>0 || weakFront);
      const bool leftWall=freshLeft && left>=65 && left<=MAX_LEFT_WALL_MM && !guide.leftJump;
      if(!(frontReady && leftWall)){
        pwmL=pwmR=0;
        status="Checking start: waiting for route sensors";
        return;
      }
      checkingStart=false;
    }
    if (close) {
      if(guide.nearFront<2){
        if(!waitingForToF)waitStartMs=now;
        waitingForToF=true;
        pwmL=pwmR=0;
        status="Checking front wall";
        return;
      }
      enter(Phase::ProbeRight,now,"Front blocked: probing right");
      return;
    }
    if(twoLeg) {
      const bool badLeft=!freshLeft || left<=0 || left>MAX_LEFT_WALL_MM || guide.leftJump;
      const bool badFront=!freshFront || (front<=0 && !weakFront) || lostNearWall;
      if(badFront || badLeft){
        if(!gapActive){gapActive=true;gapSince=now;}
        recoveringGap=false;
        if(now-gapSince>=700 && !resumeOnSensors){finish("Route stopped: sensor gap timeout");return;}
        waitingForToF=true;
        pwmL=pwmR=0;
        integralTrim=0;
        status="Waiting for reliable sensors";
        return;
      }
      // Require stable readings before resuming after a gap.
      if(gapActive){
        if(!recoveringGap){recoveringGap=true;goodSince=now;}
        if(resumeOnSensors && waitingForToF && now-goodSince<200){
          pwmL=pwmR=0;
          status="Rechecking ToF readings";
          return;
        }
        if(now-goodSince>=200){gapActive=false;recoveringGap=false;}
      }
      if(waitingForToF){waitingForToF=false;lastLeftMs=0;}
    }
    if (!resumeOnSensors && waitingForToF && now-waitStartMs >= TOF_RECOVERY_MS) {
      finish("Lap stopped: ToF recovery timeout"); return;
    }
    if ((front <= 0 && !weakFront) || left <= 0 || now-frontMs > MAX_SAMPLE_AGE_MS ||
        now-leftMs > MAX_SAMPLE_AGE_MS || lostNearWall) {
      if (!waitingForToF) { waitingForToF = true; waitStartMs = now; }
      pwmL = pwmR = 0;
      integralTrim = 0;
      clearReadings = 0;
      status = "Waiting for ToF";
      return;
    }
    const bool recovered = waitingForToF;
    if (recovered) {
      if (crossingGap) gapStartMs += now-waitStartMs;
      waitingForToF = false;
    }
    if (!recovered && leftMs == lastLeftMs) return;
    const float dt = lastLeftMs && !recovered ? fminf((leftMs-lastLeftMs)*0.001f, 0.2f) : 0;
    lastLeftMs = leftMs;
    // A brief rail opening should not make the car turn into the opening.
    if (left > MAX_LEFT_WALL_MM) {
      if (!crossingGap) { crossingGap = true; gapStartMs = now; }
      integralTrim = 0;
      pwmL = pwmR = LAP_PWM;
      status = "Crossing left wall gap";
      if (now-gapStartMs > 1200) finish("Lap stopped: left wall lost");
      return;
    }
    crossingGap = false;
    const float errorMm = left - WALL_MM;
    if (integralTrim * errorMm < 0) integralTrim = 0;
    const float proportional = WALL_KP * errorMm;
    if (fabsf(proportional + integralTrim) < MAX_STEER) {
      integralTrim = fmaxf(-MAX_INTEGRAL_TRIM, fminf(MAX_INTEGRAL_TRIM, integralTrim + WALL_KI*errorMm*dt));
    }
    const bool closingOnWall = left<CLOSE_LEFT_MM && guide.leftDecreases>=2;
    const float correction = closingOnWall ? -MAX_STEER : fmaxf(-MAX_STEER, fminf(MAX_STEER, proportional + integralTrim));
    // Steer by slowing the inner wheel, keeping the outer wheel at the lap duty.
    pwmL = int(LAP_PWM * (1 - fmaxf(0, correction)));
    pwmR = int(LAP_PWM * (1 + fminf(0, correction)));
    status = closingOnWall ? "Steering away from left wall" : "Following left wall";
  }
};
}
