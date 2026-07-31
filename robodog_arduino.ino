// robodog_arduino.ino
// Entry point. Brings up one ServoDriver (PCA9685) and one Leg (two P1S
// servos: hip + knee), then runs a gentle test motion so you can verify
// wiring, channel assignment, direction, and calibration on hardware.
//
// SAFETY DURING BRING-UP:
//   - Bench supply at 7.4 V, current limit LOW (~1 A) for the first run.
//   - Watch the leg. If a joint slams toward a mechanical stop, cut power and
//     fix the zero offset / direction in Config.h before continuing.
//   - JOINT_MIN/MAX_ANGLE in Config.h are deliberately conservative (+/-90)

#include "src/Config/Config.h"
#include "src/ServoDriver/ServoDriver.h"
#include "src/Leg/Leg.h"

ServoDriver driver;

Leg testLeg(driver,
            LEG_A_HIP_CHANNEL,  HIP_ZERO_OFFSET,  HIP_DIRECTION,
            LEG_A_KNEE_CHANNEL, KNEE_ZERO_OFFSET, KNEE_DIRECTION);

// Sweep one joint slowly from -range to +range and back, in small steps.
void sweepJoint(void (Leg::*setter)(float), float range, int stepDeg,
                int stepDelayMs) {
  for (float a = -range; a <= range; a += stepDeg) {
    (testLeg.*setter)(a);
    delay(stepDelayMs);
  }
  for (float a = range; a >= -range; a -= stepDeg) {
    (testLeg.*setter)(a);
    delay(stepDelayMs);
  }
}

void setup() {
  Serial.begin(115200);
  driver.begin();

  // Start at neutral so we have a known, safe pose.
  testLeg.center();
  delay(1000);
}

void loop() {
  Serial.println("Hip sweep");
  sweepJoint(&Leg::setHipAngle, 30.0f, 2, 30);
  delay(500);

  testLeg.center();
  delay(500);

  Serial.println("Knee sweep");
  sweepJoint(&Leg::setKneeAngle, 30.0f, 2, 30);
  delay(500);

  testLeg.center();
  delay(1500);
}
