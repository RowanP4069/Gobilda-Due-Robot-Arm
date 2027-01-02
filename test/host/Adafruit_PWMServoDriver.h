#pragma once
// Host-test stub for Adafruit_PWMServoDriver (PCA9685). Records the last ticks sent to each port.
#include "Arduino.h"
#include "Wire.h"
inline uint16_t sim_pwmTicks[16] = {0}; // 4096 = output off
class Adafruit_PWMServoDriver {
 public:
  Adafruit_PWMServoDriver(uint8_t = 0x40, TwoWire & = Wire) {}
  void begin() {}
  void setPWMFreq(float) {}
  void setPWM(uint8_t port, uint16_t, uint16_t ticks) { sim_pwmTicks[port] = ticks; }
  void setOscillatorFrequency(int32_t) {}
};
