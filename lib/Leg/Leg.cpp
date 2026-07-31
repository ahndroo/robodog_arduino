#include "Leg.h"
#include <Config.h>

Leg::Leg(ServoDriver& driver,
         uint8_t hipChannel, float hipZeroOffset, float hipDirection,
         uint8_t kneeChannel, float kneeZeroOffset, float kneeDirection)
    : driver_(driver),
      hipChannel_(hipChannel),
      hipZeroOffset_(hipZeroOffset),
      hipDirection_(hipDirection),
      kneeChannel_(kneeChannel),
      kneeZeroOffset_(kneeZeroOffset),
      kneeDirection_(kneeDirection),
      currentHipAngle_(0.0f),
      currentKneeAngle_(0.0f),
      targetHipAngle_(0.0f),
      targetKneeAngle_(0.0f),
      hipIncrement_(0.0f),
      kneeIncrement_(0.0f),
      stepsRemaining_(0),
      clamped_(false) {}

float Leg::clampHip(float logicalDeg) {
  if (logicalDeg < HIP_MIN_ANGLE) { clamped_ = true; return HIP_MIN_ANGLE; }
  if (logicalDeg > HIP_MAX_ANGLE) { clamped_ = true; return HIP_MAX_ANGLE; }
  return logicalDeg;
}

float Leg::clampKnee(float logicalDeg) {
  if (logicalDeg < KNEE_MIN_ANGLE) { clamped_ = true; return KNEE_MIN_ANGLE; }
  if (logicalDeg > KNEE_MAX_ANGLE) { clamped_ = true; return KNEE_MAX_ANGLE; }
  return logicalDeg;
}

float Leg::logicalToServo(float logicalDeg, float zeroOffset,
                          float direction) const {
  // Servo angle = neutral center + (direction-corrected) logical displacement.
  return zeroOffset + direction * logicalDeg;
}

void Leg::setHipAngle(float logicalDeg) {
  logicalDeg = clampHip(logicalDeg);
  const float servoDeg =
      logicalToServo(logicalDeg, hipZeroOffset_, hipDirection_);
  driver_.setServoAngle(hipChannel_, servoDeg);
  currentHipAngle_ = logicalDeg;
}

void Leg::setKneeAngle(float logicalDeg) {
  logicalDeg = clampKnee(logicalDeg);
  const float servoDeg =
      logicalToServo(logicalDeg, kneeZeroOffset_, kneeDirection_);
  driver_.setServoAngle(kneeChannel_, servoDeg);
    currentKneeAngle_ = logicalDeg;
}

void Leg::moveTo(float targetHipDeg, float targetKneeDeg, int stepDelayMs) {
  // Clamp targets up front
  targetHipDeg  = clampHip(targetHipDeg);
  targetKneeDeg = clampKnee(targetKneeDeg);
 
  const float hipDelta  = targetHipDeg  - currentHipAngle_;
  const float kneeDelta = targetKneeDeg - currentKneeAngle_;
 
  const float maxDelta =
      max(fabs(hipDelta), fabs(kneeDelta));
  int steps = (int)ceil(maxDelta / MOVE_STEP_DEG);
  if (steps < 1) steps = 1;
 
  const float startHip  = currentHipAngle_;
  const float startKnee = currentKneeAngle_;
 
  for (int i = 1; i <= steps; ++i) {
    const float t = (float)i / (float)steps;  // 0..1 progress
    setHipAngle(startHip  + hipDelta  * t);
    setKneeAngle(startKnee + kneeDelta * t);
    delay(stepDelayMs);
  }
}

void Leg::center(int stepDelayMs) {
  moveTo(0.0f, 0.0f, stepDelayMs);
}

void Leg::setTarget(float targetHipDeg, float targetKneeDeg, int steps) {
  targetHipAngle_  = clampHip(targetHipDeg);
  targetKneeAngle_ = clampKnee(targetKneeDeg);
 
  if (steps < 1) steps = 1;
  stepsRemaining_ = steps;
 
  // Each joint divides its own travel by the same step count, so both joints
  // (and any other leg given the same steps) arrive on the same tick.
  hipIncrement_  = (targetHipAngle_  - currentHipAngle_)  / (float)steps;
  kneeIncrement_ = (targetKneeAngle_ - currentKneeAngle_) / (float)steps;
}
 
bool Leg::update() {
  if (stepsRemaining_ <= 0) {
    return true;  // already there
  }
 
  --stepsRemaining_;
 
  if (stepsRemaining_ == 0) {
    // Last step: snap exactly to target to avoid float drift accumulation.
    setHipAngle(targetHipAngle_);
    setKneeAngle(targetKneeAngle_);
    return true;
  }
 
  setHipAngle(currentHipAngle_  + hipIncrement_);
  setKneeAngle(currentKneeAngle_ + kneeIncrement_);
  return false;
}