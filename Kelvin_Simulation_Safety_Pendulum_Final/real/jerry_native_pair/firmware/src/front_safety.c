#include "front_safety.h"
#include <math.h>
float frontSafetyStopDistance(float forwardVelocity) {
  float v=fmaxf(forwardVelocity,0.f);
  float d=.3368956679f*v+.01f*fminf(v/.03f,1.f);
  if(v>1.006252289f)d=fmaxf(d,v*v);
  return .335f+.35f*v+d;
}
bool frontSafetyBrake(float range,float forwardVelocity,float requestedForward) {
  if(requestedForward<=0.f)return false;
  if(isinf(range)&&range>0.f)return false;
  return isnan(range)||range<=frontSafetyStopDistance(forwardVelocity);
}
