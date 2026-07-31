// test_walk  --  four-leg phase-swept walk
//
// Advances a global phase clock; each leg samples footTrajectory() at its own
// phase-offset, runs IK, and is commanded
//
// Walk phase offsets (static walk, one foot swinging at a time). Order matters
// for which feet are airborne together
//   FL 0.0, RR 0.25, FR 0.5, RL 0.75
//
// Motion model: this is the non-blocking style. Each loop() iteration advances
// phase a little, commands every leg ONE step toward the new foot target, and
// delays once. Because the foot target moves a little each tick, the legs
// continuously follow the trajectory rather than stopping at discrete poses.



#include <Arduino.h>
#include <Config.h>
#include <ServoDriver.h>
#include <Leg.h>
#include <Kinematics.h>
#include <FootTrajectory.h>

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
enum { FL, FR, RL, RR };

// Per-leg phase offsets for a static walk
const float PHASE_OFFSET[NUM_LEGS] = {
  0.00f,  // FL
  0.50f,  // FR
  0.75f,  // RL
  0.25f,  // RR
};

// Gait tuning
GaitParams gait = {
  /* strideMm     */ 24.0f,
  /* stepHeightMm */ 18.0f,
  /* stanceYMm    */ 78.0f,
  /* duty         */ 0.65f,   // foot on ground 65% of the cycle (stable walk)
};

// Phase clock.
float phase = 0.0f;
const float PHASE_PER_TICK = 0.010f;  // gait speed: phase advanced per loop
const int   TICK_DELAY_MS  = 15;      // loop pace

// How many interpolation steps each new target gets. With small per-tick foot
// moves, 1 step keeps the leg tracking the trajectory closely. Larger smooths
// but lags.
const int   TARGET_STEPS = 1;

// Wrap a phase into [0, 1).
float wrap01(float x) {
  x = fmodf(x, 1.0f);
  if (x < 0.0f) x += 1.0f;
  return x;
}

// Command one leg to the foot position for a given phase.
void commandLegAtPhase(int i, float legPhase) {
  FootPoint fp = footTrajectory(legPhase, gait);
  LegAngles a  = legIK(fp.x, fp.y, LEG_L1_MM, LEG_L2_MM);
  if (a.reachable) {
    legs[i].setTarget(a.hipDeg, a.kneeDeg, TARGET_STEPS);
  }
}

void setup() {
  Serial.begin(115200);
  driver.begin();

  // Ease into the starting stance before the clock runs, so leg 0 doesn't
  // snap from logical zero to its phase-0 pose.
  for (int i = 0; i < NUM_LEGS; ++i) {
    FootPoint fp = footTrajectory(wrap01(PHASE_OFFSET[i]), gait);
    LegAngles a  = legIK(fp.x, fp.y, LEG_L1_MM, LEG_L2_MM);
    if (a.reachable) legs[i].moveTo(a.hipDeg, a.kneeDeg, 15);  // blocking, smooth
  }
  delay(1000);
  Serial.println(F("walk start"));

  Serial.print("stride="); Serial.print(gait.strideMm);
  Serial.print(" stepH="); Serial.print(gait.stepHeightMm);
  Serial.print(" stanceY="); Serial.print(gait.stanceYMm);
  Serial.print(" duty="); Serial.println(gait.duty);
}

void loop() {
  // Advance the global clock.
  phase = wrap01(phase + PHASE_PER_TICK);

  // Set each leg's new target from its phase-offset trajectory point.
  for (int i = 0; i < NUM_LEGS; ++i) {
    commandLegAtPhase(i, wrap01(phase + PHASE_OFFSET[i]));
  }

  // Step every leg once toward its target (coordinated), then one delay.
  for (int i = 0; i < NUM_LEGS; ++i) {
    legs[i].update();

    // For debugging, print the commanded angles 
    Serial.print(F("Leg ")); Serial.print(i);
    Serial.print(F(": hip ")); Serial.print(legs[i].currentHipAngle(), 1);
    Serial.print(F(" deg, knee ")); Serial.print(legs[i].currentKneeAngle(), 1);
    Serial.println(F(" deg"));

    // for debugging, print the leg x,y coordinates
    FootPoint fp = footTrajectory(wrap01(phase + PHASE_OFFSET[i]), gait);
    Serial.print(F("  foot x ")); Serial.print(fp.x, 1);
    Serial.print(F(" mm, y ")); Serial.print(fp.y, 1);
    Serial.println(F(" mm"));
  }
  delay(TICK_DELAY_MS);
}