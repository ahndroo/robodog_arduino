#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>  // uint8_t

// Config.h
// Central place for every tunable constant

// PCA9685 
// Default I2C address of the SunFounder/Adafruit PCA9685 breakout.
// https://learn.adafruit.com/16-channel-pwm-servo-driver/chaining-drivers
static const uint8_t PCA_I2C_ADDR = 0x40;

// PWM frequency for Petoi P1S servos. 50 Hz should make hte P1S happy
static const float SERVO_PWM_FREQ_HZ = 50.0f;

// P1S servo pulse calibration
// The P1S accepts a signal pulse from 500 to 2500 microseconds, mapped across ~270 degree travel
static const float SERVO_MIN_PULSE_US = 500.0f;
static const float SERVO_MAX_PULSE_US = 2500.0f;
static const float SERVO_MIN_ANGLE_DEG = 0.0f;
static const float SERVO_MAX_ANGLE_DEG = 270.0f;

// Physical leg dimensions (mm). L1 = hip-to-knee, L2 = knee-to-foot
static const float LEG_L1_MM = 46.0f;
static const float LEG_L2_MM = 46.0f;

// PCA9685 output channel each servo
static const uint8_t FL_KNEE_CHANNEL = 0;
static const uint8_t FL_HIP_CHANNEL  = 1;

static const uint8_t FR_KNEE_CHANNEL = 2;
static const uint8_t FR_HIP_CHANNEL  = 3;

static const uint8_t RL_KNEE_CHANNEL = 12;
static const uint8_t RL_HIP_CHANNEL  = 13;

static const uint8_t RR_KNEE_CHANNEL = 14;
static const uint8_t RR_HIP_CHANNEL  = 15;

// Per-joint calibration
// ZERO_OFFSET: the servo angle (in servo space, 0..270) that corresponds to
//   the joint's logical zero (leg pose you define as "neutral")
// DIRECTION: +1 or -1, flips the sense of positive rotation so both joints
//   move in the intuitive direction regardless of how the servo is mounted
static const float FL_HIP_ZERO_OFFSET  = 90.0f;
static const float FL_HIP_DIRECTION    = 1.0f;
static const float FL_KNEE_ZERO_OFFSET = 150.0f;
static const float FL_KNEE_DIRECTION   = -1.0f;

static const float FR_HIP_ZERO_OFFSET  = 180.0f;
static const float FR_HIP_DIRECTION    = -1.0f;
static const float FR_KNEE_ZERO_OFFSET = 120.0f;
static const float FR_KNEE_DIRECTION   = 1.0f;

static const float RL_HIP_ZERO_OFFSET  = 90.0f;
static const float RL_HIP_DIRECTION    = -1.0f;
static const float RL_KNEE_ZERO_OFFSET = 120.0f;
static const float RL_KNEE_DIRECTION   = 1.0f;

static const float RR_HIP_ZERO_OFFSET  = 170.0f;
static const float RR_HIP_DIRECTION    = 1.0f;
static const float RR_KNEE_ZERO_OFFSET = 140.0f;
static const float RR_KNEE_DIRECTION   = -1.0f;

// Smooth-motion settings
// Max degrees a joint moves per interpolation step during moveTo(). Smaller = smoother but slower
static const float MOVE_STEP_DEG = 1.0f;

// Safety travel limits (logical joint angles, degrees)
// Clamps commanded joint angles so a bad command can't drive servo into a hard mechanical stop
static const float HIP_MIN_ANGLE  = -90.0f;
static const float HIP_MAX_ANGLE  =  90.0f;
static const float KNEE_MIN_ANGLE = -100.0f;
static const float KNEE_MAX_ANGLE = 100.0f;

struct Pose {
  const char* name;
  float hipDeg;
  float kneeDeg;
};

const Pose POSES[] = {
  {"neutral", 0.0f, 0.0f},
  {"sit",     -30.0f, 30.0f},
  {"stand",   -10.0f, 10.0f},
};

#endif  // CONFIG_H
