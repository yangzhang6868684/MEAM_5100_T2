#pragma once
#include <stdint.h>
#include <stdlib.h>

// Point 2 is the incoming pose and point 3 the outgoing pose at the first corner.
namespace RouteAssist {
struct Point { int x, y; };
constexpr Point points[] = {{3141,3161},{5130,5151},{5061,5082},{4955,4976}};
// Calibration points above are retained for reference. Driving uses ToF history.
struct TofHistory {
  uint32_t frontStamp = 0, leftStamp = 0;
  int previousLeft = 0;
  unsigned nearFront = 0;
  unsigned leftDecreases = 0;
  bool leftJump = false;
  void observeToF(int front, int left, uint32_t fm, uint32_t lm, int cornerMm) {
    if (front<=0) nearFront=0;
    if (fm!=frontStamp) {
      if(fm-frontStamp>350) nearFront=0;
      frontStamp=fm;
      nearFront=front>0 && front<=cornerMm ? (nearFront<2 ? nearFront+1 : 2) : 0;
    }
    if(left<=0){previousLeft=0;leftDecreases=0;leftJump=false;}
    if (lm!=leftStamp) {
      const bool consecutive=lm-leftStamp<=350 && previousLeft>0 && left>0;
      leftJump=consecutive && abs(left-previousLeft)>60;
      if(consecutive && !leftJump && left<previousLeft){
        if(leftDecreases<2)++leftDecreases;
      }else leftDecreases=0;
      leftStamp=lm;
      previousLeft=left;
    }
  }
};
}
