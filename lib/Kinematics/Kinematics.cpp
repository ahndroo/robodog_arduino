#include "Kinematics.h"
#include <math.h>

// //
// hip (0,0) ___________ x  (forward)
//           |\ 
//           | \ 
//           |  \  L1
//         y |   \ 
//           |    o  knee
//           |   /
//           |  /  L2
//           | /
//           |/
//           o  foot at (x, y)

// hip = base + HIP_OFFSET_SIGN * offset
static const float HIP_OFFSET_SIGN = -1.0f;
// knee servo angle = KNEE_BEND_SIGN * (180 - interior)
static const float KNEE_BEND_SIGN  = 1.0f;

static const float RAD2DEG = 57.2957795f;  // 180 / PI

LegAngles legIK(float x, float y, float L1, float L2) {
  LegAngles out;
  out.reachable = true;

  // hip-to-foot distance
  float D = sqrtf(x * x + y * y);

  // reachability: D must lie within [|L1-L2|, L1+L2]
  float Dmax = L1 + L2;
  float Dmin = fabsf(L1 - L2);
  if (D > Dmax) { D = Dmax; out.reachable = false; }
  if (D < Dmin) { D = Dmin; out.reachable = false; }
  // guard against D == 0 (foot exactly at hip) to avoid divide-by-zero
  if (D < 1e-6f) D = 1e-6f;

  // knee interior angle, law of cosines (side opposite = D)
  float kneeCosArg = (L1 * L1 + L2 * L2 - D * D) / (2.0f * L1 * L2);
  if (kneeCosArg >  1.0f) kneeCosArg =  1.0f;   // clamp for acos domain
  if (kneeCosArg < -1.0f) kneeCosArg = -1.0f;
  float kneeInterior = acosf(kneeCosArg);        // radians

  // convert interior -> bend-from-straight, in degrees
  float kneeDeg = (180.0f - kneeInterior * RAD2DEG);
  out.kneeDeg = KNEE_BEND_SIGN * kneeDeg;

  // base angle: direction from hip toward the foot
  float base = atan2f(x, y);                     // radians

  // hip offset angle, law of cosines (side opposite = L2)
  float offCosArg = (L1 * L1 + D * D - L2 * L2) / (2.0f * L1 * D);
  if (offCosArg >  1.0f) offCosArg =  1.0f;
  if (offCosArg < -1.0f) offCosArg = -1.0f;
  float offset = acosf(offCosArg);               // radians

  // combine, convert to degrees
  float hipRad = base + HIP_OFFSET_SIGN * offset;
  out.hipDeg = hipRad * RAD2DEG;

  return out;
}