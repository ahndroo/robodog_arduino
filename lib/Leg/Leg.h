#ifndef LEG_H
#define LEG_H

#include <Arduino.h>
#include <ServoDriver.h>

// Leg
// One physical leg = two joints (hip and knee), each on its own PCA9685
// channel. This class translates LOGICAL joint angles into SERVO-space angles
// using per-joint calibration (zero offset + direction), then commands the
// shared ServoDriver.
//
// Logical angle convention:
//   0 degrees  = the neutral pose you choose during calibration
//   positive   = a consistent, intuitive direction (set per joint via DIRECTION)
//

class Leg {
 public:
  // Caller owns the ServoDriver and passes a reference; many legs share one.
  Leg(ServoDriver& driver,
      uint8_t hipChannel, float hipZeroOffset, float hipDirection,
      uint8_t kneeChannel, float kneeZeroOffset, float kneeDirection);

  // Command joints in LOGICAL angle space (degrees). Values are clamped to
  // the configured joint limits before conversion.
  void setHipAngle(float logicalDeg);
  void setKneeAngle(float logicalDeg);

  // Smoothly move both joints from their current angles to target
  void moveTo(float targetHipDeg, float targetKneeDeg, int stepDelayMs);
 
  // smoothly move both joints to logical zero (neutral pose).
  void center(int stepDelayMs = 15);

  // Non-blocking coordinated motion
  // Set a target the leg will walk toward over `steps` calls to update().
  // Returns immediately and moves nothing. Both joints divide their own
  // travel by the same `steps`, so they (and other legs given the same
  // step count) arrive together. The coordinator owns the timing.
  void setTarget(float targetHipDeg, float targetKneeDeg, int steps);
 
  // Advance one increment toward the target set by setTarget(). Call once
  // per coordinator tick. Returns true once the target is reached.
  bool update();
 
  // True if the most recent commanded pose hit a joint limit 
  bool wasClamped() const { return clamped_; }

  // True when the leg has arrived at its setTarget() goal.
  bool atTarget() const { return stepsRemaining_ <= 0; }

  // Last commanded angles
  float currentHipAngle() const { return currentHipAngle_; }
  float currentKneeAngle() const { return currentKneeAngle_; }

 private:
  ServoDriver& driver_;

  uint8_t hipChannel_;
  float   hipZeroOffset_;
  float   hipDirection_;

  uint8_t kneeChannel_;
  float   kneeZeroOffset_;
  float   kneeDirection_;

  // Tracked current logical angles
  float currentHipAngle_;
  float currentKneeAngle_;

  // Non-blocking motion state (set by setTarget, consumed by update).
  float targetHipAngle_;
  float targetKneeAngle_;
  float hipIncrement_;     // per-update step for the hip
  float kneeIncrement_;    // per-update step for the knee
  int   stepsRemaining_;   // updates left until target reached

  bool clamped_;           // true if the most recent commanded pose hit a joint limit    

  // logical angle -> servo-space angle, applying direction and zero offset.
  float logicalToServo(float logicalDeg, float zeroOffset, float direction) const;

  // Clamp a logical angle to the configured safe joint range.
  float clampHip(float logicalDeg);
  float clampKnee(float logicalDeg);
};

#endif  // LEG_H