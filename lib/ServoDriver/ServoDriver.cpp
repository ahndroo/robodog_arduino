#include "ServoDriver.h"
#include <Config.h>

// Construct driver at the configured I2C address on default Wire bus
ServoDriver::ServoDriver()
    : pwm_(PCA_I2C_ADDR, Wire) {}

void ServoDriver::begin() {
  Wire.begin();
  pwm_.begin();
  // setOscillatorFrequency improves the accuracy of writeMicroseconds. The
  // nominal internal oscillator is 25 MHz; 27 MHz is the value Adafruit
  // recommends as a typical real-world correction
  pwm_.setOscillatorFrequency(27000000);
  pwm_.setPWMFreq(SERVO_PWM_FREQ_HZ);
}

float ServoDriver::angleToMicroseconds(float angleDeg) const {
  // Clamp to the servo's physical travel
  if (angleDeg < SERVO_MIN_ANGLE_DEG) angleDeg = SERVO_MIN_ANGLE_DEG;
  if (angleDeg > SERVO_MAX_ANGLE_DEG) angleDeg = SERVO_MAX_ANGLE_DEG;

  // Linear map [SERVO_MIN_ANGLE..SERVO_MAX_ANGLE] -> [MIN_PULSE..MAX_PULSE].
  const float angleSpan = SERVO_MAX_ANGLE_DEG - SERVO_MIN_ANGLE_DEG;
  const float pulseSpan = SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US;
  const float frac = (angleDeg - SERVO_MIN_ANGLE_DEG) / angleSpan;
  return SERVO_MIN_PULSE_US + frac * pulseSpan;
}

void ServoDriver::setServoAngle(uint8_t channel, float angleDeg) {
  const float us = angleToMicroseconds(angleDeg);
  // writeMicroseconds takes a uint16_t microsecond value
  pwm_.writeMicroseconds(channel, static_cast<uint16_t>(us + 0.5f));
}