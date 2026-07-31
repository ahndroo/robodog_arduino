#include <Leg.h>
#include <Config.h>
#include <Arduino.h>
#include <ServoDriver.h>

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
const int nPoses = sizeof(POSES) / sizeof(POSES[0]);

enum { FL, FR, RL, RR };  // so legs[FL] reads clearly

// Coordinated motion: drive ALL legs to the same (hip, knee) together.
// Set every leg's target first, then nudge each leg one step per round with
// a single delay per round. Because all legs share the same step count, they
// advance in lockstep and arrive on the same tick. THIS is between-leg
// simultaneity.

void moveAllTo(float hip, float knee, int steps, int stepDelayMs) {
  for (int i = 0; i < NUM_LEGS; ++i) {
    legs[i].setTarget(hip, knee, steps);
  }
  bool allDone = false;
  while (!allDone) {
    allDone = true;
    for (int i = 0; i < NUM_LEGS; ++i) {
      if (!legs[i].update()) allDone = false;
    }
    delay(stepDelayMs);
  }
}

// Default interpolation resolution: how many update() ticks a move takes.
// More steps = smoother + slower. Pairs with the per-tick delay below.
const int   MOVE_STEPS    = 30;
const int   STEP_DELAY_MS = 15;
 
// hips[] and knees[] must each have NUM_LEGS entries.
void moveAllToPerLeg(const float hips[], const float knees[],
                     int steps, int stepDelayMs) {
  for (int i = 0; i < NUM_LEGS; ++i) {
    legs[i].setTarget(hips[i], knees[i], steps);
  }
  bool allDone = false;
  while (!allDone) {
    allDone = true;
    for (int i = 0; i < NUM_LEGS; ++i) {
      if (!legs[i].update()) allDone = false;
    }
    delay(stepDelayMs);
  }
}
 
void centerAll(int steps, int stepDelayMs) {
  moveAllTo(0.0f, 0.0f, steps, stepDelayMs);
}

void setup() {
  Serial.begin(115200);
  driver.begin();
 
  // Start at neutral. The Leg assumes it begins at logical 0, so the very
  // first move is from 0; center() here just makes the pose explicit.
  centerAll(MOVE_STEPS, STEP_DELAY_MS);
  delay(1000);
}

void loop() {
  Serial.println("Hip out");
  moveAllTo(JOINT_MAX_ANGLE, 0.0f, MOVE_STEPS, STEP_DELAY_MS);
  delay(300);
 
  Serial.println("Hip in");
  moveAllTo(JOINT_MIN_ANGLE, 0.0f, MOVE_STEPS, STEP_DELAY_MS);
  delay(300);
 
  Serial.println("Center");
  centerAll(MOVE_STEPS, STEP_DELAY_MS);
  delay(500);
 
  Serial.println("Knee out");
  moveAllTo(0.0f, JOINT_MAX_ANGLE, MOVE_STEPS, STEP_DELAY_MS);
  delay(300);
 
  Serial.println("Knee in");
  moveAllTo(0.0f, JOINT_MIN_ANGLE, MOVE_STEPS, STEP_DELAY_MS);
  delay(300);
 
  Serial.println("Center");
  centerAll(MOVE_STEPS, STEP_DELAY_MS);
  delay(1500);
 

//   for (int i = 0; i < nPoses; ++i) {
//     const Pose& p = POSES[i];
//     Serial.print("Pose: "); Serial.println(p.name);
//     moveAllTo(p.hipDeg, p.kneeDeg, MOVE_STEPS, STEP_DELAY_MS);
//     delay(1500);
//   }
}