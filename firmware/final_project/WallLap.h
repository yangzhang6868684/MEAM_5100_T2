#pragma once
#include <math.h>
#include <stdint.h>
#include "RouteAssist.h"

// Clockwise perimeter, starting near a corner with the outer rail on the left.
// Distances are millimetres from each optical window. Vive units are sweep us.
namespace WallLap {
constexpr int FRONT = 0;  // GPIO7
constexpr int LEFT = 1;   // GPIO15
constexpr int WALL_MM = 120, CORNER_MM = 225;
constexpr int FRONT_CLEAR_MM = 275; // Below the observed weak-return boundary near 300 mm.
constexpr int LAP_DUTY_PERCENT = 40;
constexpr int LAP_PWM = (255 * LAP_DUTY_PERCENT + 50) / 100;
constexpr uint32_t LAP_LIMIT_MS = 60000, MAX_SAMPLE_AGE_MS = 350;
constexpr uint32_t TOF_RECOVERY_MS = 400;
constexpr float WALL_KP = 0.002f, WALL_KI = 0.0004f; // PWM fraction per mm and per mm-second
constexpr float MAX_STEER = 0.12f, MAX_INTEGRAL_TRIM = 0.03f;
constexpr int HOME_RADIUS = 220, LEAVE_RADIUS = 500; // field calibration required
enum class Phase { Idle, Follow, RightTurn };
struct Controller {
  Phase phase = Phase::Idle;
  int corners = 0, pwmL = 0, pwmR = 0;
  int startX = 0, startY = 0, clearReadings = 0, lastFront = 0;
  bool departed = false;
  bool crossingGap = false;
  float integralTrim = 0;
  bool waitingForToF = false;
  uint32_t waitStartMs = 0;
  uint32_t gapStartMs = 0;
  uint32_t startMs = 0, phaseMs = 0, lastLeftMs = 0;
  const char* status = "Idle";
  bool twoLeg = false, bridging = false;
  bool resumeOnSensors = false, checkingStart = false;
  uint32_t startFixMs = 0;
  int lastStartPoint = -1;
  uint32_t gapSince = 0, goodSince = 0;
  bool gapActive = false, recoveringGap = false;
  RouteAssist::Guide guide;

  void start(uint32_t now, int x, int y, bool route=false, bool waitForSensors=false) {
    *this = Controller{};
    phase = Phase::Follow;
    twoLeg = route;
    resumeOnSensors = checkingStart = route && waitForSensors;
    startMs = phaseMs = now;
    startX = x;
    startY = y;
    status = checkingStart ? "Checking route start" : "Following left wall";
  }
  void startTurn(uint32_t now) {
    phase = Phase::RightTurn;
    phaseMs = now;
    crossingGap = gapActive = recoveringGap = bridging = waitingForToF = false;
    clearReadings = 0;
    integralTrim = 0;
    pwmL=pwmR=0;
  }
  void finish(const char* reason) {
    phase = Phase::Idle;
    pwmL = pwmR = 0;
    status = reason;
  }
  void update(uint32_t now, int front, int left, uint32_t frontMs,
              uint32_t leftMs, int x, int y, bool weakFront = false) {
    if (phase == Phase::Idle) return;
    if (now-startMs >= LAP_LIMIT_MS) { finish("Lap time limit"); return; }
    if (front > 0 && now-frontMs <= MAX_SAMPLE_AGE_MS) lastFront = front;
    const bool lostNearWall = weakFront && phase == Phase::Follow &&
                              ((lastFront && lastFront < FRONT_CLEAR_MM) || left > 330);
    if (twoLeg && phase==Phase::Follow) {
      const int leg=corners==0 ? 0 : 2;
      const RouteAssist::Point p={x,y};
      guide.observe(now,leg,p);
      const bool freshFront=now-frontMs<=MAX_SAMPLE_AGE_MS;
      const bool freshLeft=now-leftMs<=MAX_SAMPLE_AGE_MS;
      guide.observeToF(freshFront?front:0,freshLeft?left:0,frontMs,leftMs,CORNER_MM);
      const bool close=freshFront && front>0 && front<=CORNER_MM;
      const bool viveEnd=guide.atEnd(leg,p);
      if(checkingStart){
        const bool frontClear=freshFront && (front>CORNER_MM || weakFront);
        const bool leftWall=freshLeft && left>=65 && left<=220 && !guide.leftJump;
        // The two legs overlap in Vive space. Only identify a different
        // starting pose at a calibrated marker with matching ToF geometry.
        int marker=-1;
        for(int i=0;i<4;++i){
          if(RouteAssist::near(p,RouteAssist::points[i],RouteAssist::WINDOW_US)){marker=i;break;}
        }
        if(marker>0){
          pwmL=pwmR=0;
          status="Checking Vive marker and front clearance";
          if(marker!=lastStartPoint || now-startFixMs>350){
            lastStartPoint=marker;startFixMs=now;return;
          }
          if(now-startFixMs<150)return; // Two fixes separated by more than the Vive expiry.
          if(marker==3 && close && guide.nearFront>=2){finish("Point 4: already at endpoint");return;}
          if(marker==2 && frontClear && leftWall){
            corners=1;checkingStart=false;guide=RouteAssist::Guide{};
            status="Point 3: starting second leg";return;
          }
          if(marker!=1 || !viveEnd || !close)return;
        }else if(marker<0 && lastStartPoint>0){
          startFixMs=now;
          status="Waiting for Vive marker confirmation";
          return;
        }else{
          lastStartPoint=-1;
        }
        if(!(frontClear && (leftWall || guide.insideLeg(leg,p))) && !(viveEnd && close)){
          pwmL=pwmR=0;
          status="Checking start: waiting for route sensors";
          return;
        }
        checkingStart=false;
      }
      if (viveEnd || (close && guide.nearFront>=2)) {
        if(!viveEnd && guide.insideLeg(leg,p) && guide.nearerStart(leg,p)){
          finish("Front obstacle before expected endpoint");return;
        }
        if (leg==2) {
          finish(viveEnd ? "Point 4: Vive confirmed" : "Front wall: point 4 unconfirmed");
          return;
        }
        startTurn(now);
      } else {
        const bool badLeft=!freshLeft || left<=0 || left>220 || guide.leftJump;
        const bool badFront=!freshFront || (front<=0 && !weakFront) || lostNearWall;
        if(close || badFront || badLeft){
          if(!gapActive){gapActive=true;gapSince=now;}
          recoveringGap=false;
          const bool bridgeExpired=now-gapSince>=700;
          if(bridgeExpired && !resumeOnSensors){finish("Route stopped: sensor gap timeout");return;}
          // A short range takes precedence over any Vive permission to advance.
          bridging=!bridgeExpired && !close && !(left>0 && left<65) && !(lastFront>0 && lastFront<FRONT_CLEAR_MM)
                   && guide.insideLeg(leg,p);
          waitingForToF=!bridging;
          pwmL=pwmR=bridging ? 76 : 0; // 30% maximum during a gap
          integralTrim=0;
          status=bridging ? "Vive: crossing gap" : (close ? "Checking front wall" : "Waiting for reliable sensors");
          return;
        }
        // A single good sample inside a noisy gap must not restart the bridge timer.
        if(gapActive){
          if(!recoveringGap){recoveringGap=true;goodSince=now;}
          if(resumeOnSensors && waitingForToF && now-goodSince<200){
            pwmL=pwmR=0;
            status="Rechecking wall and position";
            return;
          }
          if(now-goodSince>=200){gapActive=false;recoveringGap=false;}
        }
        bridging=false;
        if(waitingForToF){waitingForToF=false;lastLeftMs=0;}
      }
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
    const int dx = x-startX, dy = y-startY;
    const bool canComparePosition = startX && startY && x && y;
    const int distance2 = dx*dx + dy*dy;
    if (canComparePosition && distance2 > LEAVE_RADIUS*LEAVE_RADIUS) departed = true;
    const bool recovered = waitingForToF;
    if (recovered) {
      if (phase == Phase::RightTurn) phaseMs += now-waitStartMs;
      if (crossingGap) gapStartMs += now-waitStartMs;
      waitingForToF = false;
    }
    if (!recovered && leftMs == lastLeftMs) return;
    const float dt = lastLeftMs && !recovered ? fminf((leftMs-lastLeftMs)*0.001f, 0.2f) : 0;
    lastLeftMs = leftMs;
    if (!twoLeg && phase == Phase::Follow && !weakFront && front <= CORNER_MM) {
      startTurn(now);
    }
    if (phase == Phase::RightTurn) {
      status = "Turning right";
      pwmL = LAP_PWM;
      pwmR = -LAP_PWM;
      if (now-phaseMs >= 2200) { finish("Lap stopped: corner timeout"); return; }
      // Release a corner only when both the forward path and the new left wall are seen.
      const bool facingOpenSide = weakFront ? now-phaseMs >= 850 : front >= FRONT_CLEAR_MM;
      if (now-phaseMs >= 450 && facingOpenSide && left < 350)
        ++clearReadings;
      else clearReadings = 0;
      if (clearReadings < 2) return;
      ++corners;
      if (corners == 4) {
        finish(canComparePosition && departed && distance2 <= HOME_RADIUS*HOME_RADIUS
                ? "Lap complete" : "Four corners: start position unconfirmed");
        return;
      }
      phase = Phase::Follow;
      phaseMs = now;
      if(twoLeg)guide=RouteAssist::Guide{};
      if (weakFront) lastFront=0;
    }
    // A brief rail opening should not make the car turn into the opening.
    if (left > 330) {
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
    const float correction = fmaxf(-MAX_STEER, fminf(MAX_STEER, proportional + integralTrim));
    // Steer by slowing the inner wheel, keeping the outer wheel at the lap duty.
    pwmL = int(LAP_PWM * (1 - fmaxf(0, correction)));
    pwmR = int(LAP_PWM * (1 + fminf(0, correction)));
    status = "Following left wall";
  }
};
}
