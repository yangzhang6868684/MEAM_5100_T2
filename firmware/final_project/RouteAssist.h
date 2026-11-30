#pragma once
#include <stdint.h>
#include <stdlib.h>

// Point 2 is the incoming pose and point 3 the outgoing pose at the first corner.
namespace RouteAssist {
struct Point { int x, y; };
constexpr Point points[] = {{3141,3161},{5130,5151},{5061,5082},{4955,4976}};
constexpr int WINDOW_US = 25;
inline bool near(Point a, Point b, int width) {
  return abs(a.x-b.x)<=width && abs(a.y-b.y)<=width;
}
struct Guide {
  uint8_t votes = 0;
  uint32_t sampled = 0, frontStamp = 0, leftStamp = 0;
  Point previous = {};
  int previousLeft = 0;
  unsigned nearFront = 0;
  bool consistent = false, leftJump = false;

  void observe(uint32_t now, int leg, Point p) {
    // Spacing exceeds the receiver's 120 ms expiry; a held sample cannot vote twice.
    if (now-sampled<150) return;
    if (now-sampled>350) { votes=0; previous={}; }
    sampled=now;
    votes=((votes<<1) | int(near(p,points[leg+1],WINDOW_US))) & 7;
    consistent = previous.x && previous.y && p.x && p.y && near(p,previous,60);
    previous=p;
  }
  bool atEnd(int leg, Point p) const {
    return near(p,points[leg+1],WINDOW_US) && (votes&1) && (votes&6);
  }
  bool insideLeg(int leg, Point p) const {
    const Point a=points[leg], b=points[leg+1];
    // Provisional envelope between the measured endpoints. No heading estimate.
    const int spanX=b.x-a.x, spanY=b.y-a.y;
    const long cross=(long)(p.y-a.y)*spanX-(long)(p.x-a.x)*spanY;
    return consistent && p.x && p.y && near(p,previous,60) &&
      labs(cross)<=50L*abs(spanX) &&
      (long)(p.x-a.x)*(p.x-b.x)<=0 && (long)(p.y-a.y)*(p.y-b.y)<=0 &&
      !near(p,b,WINDOW_US);
  }
  bool nearerStart(int leg, Point p) const {
    return abs(p.x-points[leg].x)+abs(p.y-points[leg].y) <
           abs(p.x-points[leg+1].x)+abs(p.y-points[leg+1].y);
  }
  void observeToF(int front, int left, uint32_t fm, uint32_t lm, int cornerMm) {
    if (front<=0) nearFront=0;
    if (fm!=frontStamp) {
      if(fm-frontStamp>350) nearFront=0;
      frontStamp=fm;
      nearFront=front>0 && front<=cornerMm ? (nearFront<2 ? nearFront+1 : 2) : 0;
    }
    if (lm!=leftStamp) {
      leftJump=left>0 && previousLeft>0 && abs(left-previousLeft)>60;
      leftStamp=lm;
      previousLeft=left;
    }
  }
};
}
