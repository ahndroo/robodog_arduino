#ifndef KINEMATICS_H
#define KINEMATICS_H

// Kinematics.h
// two-link leg inverse kinematics
//
// Frame: origin at hip pivot. +x forward (walking direction), +y down.
// Leg: upper segment L1 (hip->knee), lower segment L2 (knee->foot).
// Convention: knee bends backward (toward -x).

struct LegAngles {
  float hipDeg;
  float kneeDeg;
  bool  reachable;   // false if target is outside the leg's reach
};

// Solve IK for a foot target (x, y) given segment lengths L1, L2.
// Returns angles in DEGREES. If the target is unreachable, reachable=false
// and the angles are clamped to the nearest reachable pose.
LegAngles legIK(float x, float y, float L1, float L2);

#endif  // KINEMATICS_H