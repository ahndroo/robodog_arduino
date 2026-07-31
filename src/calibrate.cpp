// calibrate  --  interactive raw-servo-space calibration tool
//
// Jog a selected joint live over the serial monitor to find its mechanical
// neutral. When the leg looks neutral, capture the value and paste it into
// Config.h as that joint's ZERO_OFFSET.
//
// Works in RAW servo angles (0..270)
//
// Joints come from the channel map in Config.h
//
// ---- Controls (type in the serial monitor) ----
//   RightArrow or '+' / '='    jog selected joint UP by step
//   LeftArrow  or '-'          jog selected joint DOWN by step
//   ']'  or 'j'                next joint
//   '['  or 'k'                previous joint
//   'a' 'b' 'c' 'd'            jump to that leg's HIP (then ']' for its knee)
//   's'                        toggle step size (1 <-> 5 deg)
//   'p'                        print current joint + angle
//   'n'                        capture current angle as NEUTRAL
//   'h'                        help
//

#include <Arduino.h>
#include <Config.h>
#include <ServoDriver.h>

ServoDriver driver;

// joint table from Config channel map 
struct Joint {
  const char* name;       
  uint8_t     channel;
  float       zeroOffset; 
};

const Joint JOINTS[] = {
  {"Front Left Hip",  FL_HIP_CHANNEL,  FL_HIP_ZERO_OFFSET},
  {"Front Left Knee", FL_KNEE_CHANNEL, FL_KNEE_ZERO_OFFSET},
  {"Front Right Hip",  FR_HIP_CHANNEL,  FR_HIP_ZERO_OFFSET},
  {"Front Right Knee", FR_KNEE_CHANNEL, FR_KNEE_ZERO_OFFSET},
  {"Rear Left Hip",  RL_HIP_CHANNEL,  RL_HIP_ZERO_OFFSET},
  {"Rear Left Knee", RL_KNEE_CHANNEL, RL_KNEE_ZERO_OFFSET},
  {"Rear Right Hip",  RR_HIP_CHANNEL,  RR_HIP_ZERO_OFFSET},
  {"Rear Right Knee", RR_KNEE_CHANNEL, RR_KNEE_ZERO_OFFSET},
};
const uint8_t NUM_JOINTS = sizeof(JOINTS) / sizeof(JOINTS[0]);

// Current raw angle commanded per joint (index matches JOINTS[]).
float rawAngle[NUM_JOINTS];

uint8_t selected = 0;     // index into JOINTS
float   stepDeg  = 1.0f;

enum EscState { ESC_NONE, ESC_GOT_ESC, ESC_GOT_BRACKET };
EscState escState = ESC_NONE;

void clampRaw(uint8_t i) {
  if (rawAngle[i] < SERVO_MIN_ANGLE_DEG) rawAngle[i] = SERVO_MIN_ANGLE_DEG;
  if (rawAngle[i] > SERVO_MAX_ANGLE_DEG) rawAngle[i] = SERVO_MAX_ANGLE_DEG;
}

void applySelected() {
  clampRaw(selected);
  driver.setServoAngle(JOINTS[selected].channel, rawAngle[selected]);
}

void printStatus() {
  Serial.print(JOINTS[selected].name);
  Serial.print(F("  (ch "));
  Serial.print(JOINTS[selected].channel);
  Serial.print(F(")  raw = "));
  Serial.print(rawAngle[selected], 1);
  Serial.print(F(" deg   step = "));
  Serial.println(stepDeg, 0);
}

void jog(float delta) {
  rawAngle[selected] += delta;
  applySelected();
  printStatus();
}

void selectJoint(uint8_t i) {
  selected = i % NUM_JOINTS;
  Serial.print(F("-> "));
  printStatus();
  applySelected();   // drive the newly selected joint to its current value
}

void captureNeutral() {
  Serial.println();
  Serial.print(F(">>> "));
  Serial.print(JOINTS[selected].name);
  Serial.print(F(" NEUTRAL: ZERO_OFFSET = "));
  Serial.print(rawAngle[selected], 1);
  Serial.println(F("f"));
  Serial.println(F(">>> paste into Config.h for this joint."));
  Serial.println();
}

void printHelp() {
  Serial.println(F("---- calibration ----"));
  Serial.println(F("Right/+  jog up    Left/-  jog down"));
  Serial.println(F("] / j    next joint [ / k  prev joint"));
  Serial.println(F("a b c d  jump to that leg's hip"));
  Serial.println(F("s toggle step   p print   n capture neutral   h help"));
  Serial.println();
}

void handleChar(char c) {
  switch (c) {
    case '+':
    case '=': jog(+stepDeg); break;
    case '-': jog(-stepDeg); break;
    case ']':
    case 'j': selectJoint(selected + 1); break;
    case '[':
    case 'k': selectJoint((selected + NUM_JOINTS - 1) % NUM_JOINTS); break;
    case 'a': selectJoint(0); break;   // Leg A hip
    case 'b': selectJoint(2); break;   // Leg B hip
    case 'c': selectJoint(4); break;   // Leg C hip
    case 'd': selectJoint(6); break;   // Leg D hip
    case 's':
      stepDeg = (stepDeg == 1.0f) ? 5.0f : 1.0f;
      Serial.print(F("step = ")); Serial.println(stepDeg, 0);
      break;
    case 'p': printStatus(); break;
    case 'n': captureNeutral(); break;
    case 'h': printHelp(); break;
    default: break;
  }
}

void processByte(char c) {
  switch (escState) {
    case ESC_NONE:
      if (c == 27) escState = ESC_GOT_ESC; else handleChar(c);
      break;
    case ESC_GOT_ESC:
      if (c == '[') escState = ESC_GOT_BRACKET;
      else { escState = ESC_NONE; handleChar(c); }
      break;
    case ESC_GOT_BRACKET:
      if (c == 'C') jog(+stepDeg);
      else if (c == 'D') jog(-stepDeg);
      escState = ESC_NONE;
      break;
  }
}

void setup() {
  Serial.begin(115200);
  driver.begin();

  // Start each joint at its configured neutral, so calibration begins from
  // the current best guess rather than mechanical center.
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) rawAngle[i] = JOINTS[i].zeroOffset;

  delay(500);
  Serial.println(F("Calibration ready."));
  printHelp();
  selectJoint(0);
}

void loop() {
  while (Serial.available() > 0) {
    processByte((char)Serial.read());
  }
}