
// test_ik
//
// Drives every leg to a sequence of hand-picked foot targets 
// Frame: +x forward, +y down, origin at hip. L1=L2=46mm, so reach is 0..92mm.
//
// Predict before you run:
//   straight down (0, 80) : leg points down, slight knee bend
//   forward       (30, 70): foot ahead of hip, knee still bent back
//   back          (-30,70): foot behind hip
//   tucked        (0, 50)  : foot pulled up, knee bent more
// If a leg bends the WRONG way, flip the sign constants in Kinematics.cpp.
//
// IK angles feed the existing setTarget/update coordinator, so all legs move
// together. Unreachable targets are skipped with a serial warning.


#include <Arduino.h>
#include <Config.h>
#include <ServoDriver.h>
#include <Leg.h>
#include <Kinematics.h>

ServoDriver driver;

Leg legs[] = {
  Leg(driver, FL_HIP_CHANNEL, FL_HIP_ZERO_OFFSET, FL_HIP_DIRECTION,
              FL_KNEE_CHANNEL, FL_KNEE_ZERO_OFFSET, FL_KNEE_DIRECTION),
  Leg(driver, FR_HIP_CHANNEL, FR_HIP_ZERO_OFFSET, FR_HIP_DIRECTION,
              FR_KNEE_CHANNEL, FR_KNEE_ZERO_OFFSET, FR_KNEE_DIRECTION),
  Leg(driver, RL_HIP_CHANNEL, RL_HIP_ZERO_OFFSET, RL_HIP_DIRECTION,
              RL_KNEE_CHANNEL, RL_KNEE_ZERO_OFFSET, RL_KNEE_DIRECTION),
  Leg(driver, RR_HIP_CHANNEL, RR_HIP_ZERO_OFFSET, RR_HIP_DIRECTION,
              RR_KNEE_CHANNEL, RR_KNEE_ZERO_OFFSET, RR_KNEE_DIRECTION),
};
const int NUM_LEGS = sizeof(legs) / sizeof(legs[0]);

const int MOVE_STEPS    = 30;
const int STEP_DELAY_MS = 15;

// Known foot targets (x forward, y down) in mm.
struct FootPoint { const char* name; float x; float y; };
const FootPoint POINTS[] = {
  {"straight down", 0.0f,  80.0f},
  {"forward",      30.0f,  70.0f},
  {"back",        -30.0f,  70.0f},
  {"tucked up",     0.0f,  50.0f},
};
const int NUM_POINTS = sizeof(POINTS) / sizeof(POINTS[0]);

// Drive all legs to one foot target (same target for every leg), together.
// Returns false and skips if the target is unreachable.
bool moveAllToFoot(float x, float y) {
  LegAngles a = legIK(x, y, LEG_L1_MM, LEG_L2_MM);
  if (!a.reachable) {
    Serial.print(F("  UNREACHABLE ("));
    Serial.print(x); Serial.print(F(", ")); Serial.print(y);
    Serial.println(F(") - skipped"));
    return false;
  }
  Serial.print(F("  -> hip ")); Serial.print(a.hipDeg, 1);
  Serial.print(F(" deg, knee ")); Serial.print(a.kneeDeg, 1);
  Serial.println(F(" deg"));

  for (int i = 0; i < NUM_LEGS; ++i) {
    legs[i].setTarget(a.hipDeg, a.kneeDeg, MOVE_STEPS);
  }
  bool allDone = false;
  while (!allDone) {
    allDone = true;
    for (int i = 0; i < NUM_LEGS; ++i) {
      if (!legs[i].update()) allDone = false;
    }
    delay(STEP_DELAY_MS);
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  driver.begin();

  // Known neutral first.
  for (int i = 0; i < NUM_LEGS; ++i) legs[i].setTarget(0.0f, 0.0f, MOVE_STEPS);
  bool done = false;
  while (!done) {
    done = true;
    for (int i = 0; i < NUM_LEGS; ++i) if (!legs[i].update()) done = false;
    delay(STEP_DELAY_MS);
  }
  delay(1000);
  Serial.println(F("IK test phase 1: known points"));
}

void loop() {
  for (int i = 0; i < NUM_POINTS; ++i) {
    Serial.print(F("Foot: ")); Serial.println(POINTS[i].name);
    moveAllToFoot(POINTS[i].x, POINTS[i].y);
    delay(1500);
  }
  Serial.println(F("--- cycle complete ---"));
  delay(1000);
}