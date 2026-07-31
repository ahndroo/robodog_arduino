// main.cpp
// Entry point (PlatformIO). Brings up one ServoDriver (PCA9685) and one Leg
// (two P1S servos: hip + knee)
// runs a gentle test motion to verify basic functionality
//
// General testing procedure
//   - Bench supply at 7.4 V, current limit LOW (~1 A) for the first run.
//   - If a joint slams toward a mechanical stop, cut power and
//     fix the zero offset / direction in Config.h before continuing.
//   - JOINT_MIN/MAX_ANGLE in Config.h are deliberately conservative (+/-90)

#include <Arduino.h>
#include <Config.h>
#include <ServoDriver.h>
#include <Leg.h>

ServoDriver driver;

Leg testLeg(driver,
            LEG_A_HIP_CHANNEL,  HIP_ZERO_OFFSET,  HIP_DIRECTION,
            LEG_A_KNEE_CHANNEL, KNEE_ZERO_OFFSET, KNEE_DIRECTION);

void setup() {
  Serial.begin(115200);
  driver.begin();
 
  // Start at neutral. The Leg assumes it begins at logical 0, so the very
  // first move is from 0; center() here just makes the pose explicit.
  testLeg.center();
  delay(1000);
}
 
void loop() {
  // Every motion below goes through moveTo, so there are no sudden snaps.
  // stepDelayMs sets the pace: bigger = slower.
 
  Serial.println("Hip out");
  testLeg.moveTo(30.0f, 0.0f, 15);   // hip to +30, knee stays at 0
  delay(300);
 
  Serial.println("Hip in");
  testLeg.moveTo(-30.0f, 0.0f, 15);  // hip to -30
  delay(300);
 
  Serial.println("Center");
  testLeg.center(15);                // smooth return to neutral
  delay(500);
 
  Serial.println("Knee out");
  testLeg.moveTo(0.0f, 30.0f, 15);   // knee to +30
  delay(300);
 
  Serial.println("Knee in");
  testLeg.moveTo(0.0f, -30.0f, 15);
  delay(300);
 
  Serial.println("Both together");
  testLeg.moveTo(30.0f, 30.0f, 15);  // both joints move and arrive together
  delay(300);
 
  Serial.println("Center");
  testLeg.center(15);
  delay(1500);
}