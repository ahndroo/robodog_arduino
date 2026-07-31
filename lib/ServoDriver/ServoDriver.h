#ifndef SERVO_DRIVER_H
#define SERVO_DRIVER_H

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

// ServoDriver
// Wrapper around PCA9685 so rest of project can command in degrees
// One instance drives all 16 channels
//
// Uses Adafruit_PWMServoDriver::writeMicroseconds() so calibration maps
// directly to the P1S datasheet pulse range (500..2500 us) with no manual
// 12-bit count conversion

class ServoDriver {
 public:
  ServoDriver();

  void begin();

  // Command a channel to an angle in SERVO space (0..270 degrees).
  // The angle is clamped to the servo's physical range, converted to a
  // microsecond pulse, and written to the PCA9685
  void setServoAngle(uint8_t channel, float angleDeg);

 private:
  Adafruit_PWMServoDriver pwm_;

  // Convert a servo-space angle (0..270) to a pulse width in microseconds.
  float angleToMicroseconds(float angleDeg) const;
};

#endif  // SERVO_DRIVER_H