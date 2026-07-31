#ifndef FOOT_TRAJECTORY_H
#define FOOT_TRAJECTORY_H

// FootTrajectory.h
// Generates a foot position (x, y) for a given gait phase
//
// Frame: +x forward (walking direction), +y down
//
// A gait is this trajectory plus a per-leg phase offset. One leg's job each
// tick: take the global phase, add its offset, wrap to [0,1), call
// footTrajectory(), run IK, command the angles.

struct FootPoint {
  float x;   // forward(+) / back(-), mm
  float y;   // depth below hip, mm (always positive in normal use)
};

struct GaitParams {
  float strideMm;     // total front-to-back travel during stance
  float stepHeightMm; // peak foot lift during swing
  float stanceYMm;    // foot depth while on the ground (standing height)
  float duty;         // fraction of the cycle spent in stance, 0..1
};

// Return the foot position for a phase in [0, 1).
//
// Contract / convention:
//   phase 0 .. duty        -> STANCE: foot on ground (y = stanceY), x moves
//                             linearly from +stride/2 (forward) to -stride/2
//                             (back). Planted foot slides front->back, which
//                             pushes the body forward.
//   phase duty .. 1        -> SWING: foot lifts and arcs forward back to the
//                             start. x moves from -stride/2 to +stride/2; y
//                             rises by stepHeight and returns (half-sine).
//                             Remember +y is DOWN, so lifting = smaller y.
//
// Implementation hints (for FootTrajectory.cpp):
//   - normalize each segment to its own 0..1 sub-phase before interpolating:
//       stance: s = phase / duty
//       swing:  s = (phase - duty) / (1 - duty)
//   - x interpolates linearly on s in both segments (opposite directions).
//   - stance y = stanceY (flat). swing y = stanceY - stepHeight * sin(PI * s).
//   - assume phase already wrapped into [0,1); caller handles wrapping.
FootPoint footTrajectory(float phase, const GaitParams& p);

#endif  // FOOT_TRAJECTORY_H