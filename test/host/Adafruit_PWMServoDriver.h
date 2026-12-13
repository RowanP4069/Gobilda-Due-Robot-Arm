#pragma once
// Host-test stub for Adafruit_PWMServoDriver (PCA9685). Every call does nothing:
// setPWM() records nothing, so tests check the sketch's own state (e.g. nextPose[])
// rather than PWM output.
#include "Arduino.h"
#include "Wire.h"
class Adafruit_PWMServoDriver {
 public:
  Adafruit_PWMServoDriver(uint8_t = 0x40, TwoWire & = Wire) {}
  void begin() {}
  void setPWMFreq(float) {}
  void setPWM(uint8_t, uint16_t, uint16_t) {}
  void setOscillatorFrequency(int32_t) {}
  int32_t getOscillatorFrequency() { return 0; }
  uint8_t readPrescale() { return 0; }
};
