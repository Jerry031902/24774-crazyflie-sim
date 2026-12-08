#pragma once
#include <stdbool.h>
/* Existing reserve .25 + extent .055 + error .03. Nominal PID brake fit
 * is simulation-derived, not a certified hardware stopping bound. */
float frontSafetyStopDistance(float forwardVelocity);
bool frontSafetyBrake(float range,float forwardVelocity,float requestedForward);
