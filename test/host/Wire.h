#pragma once
// Host-test stub for the Arduino Wire (I2C) library. No I2C traffic is simulated, except
// whether a device answers on Wire, which is how setupPCA9685() looks for the PCA9685.
#include "Arduino.h"
inline bool sim_PCA9685found = true;
class TwoWire {
 public:
  void begin() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t) {}
  uint8_t endTransmission() { return sim_PCA9685found ? 0 : 2; } // 0 = answered, 2 = no answer
};
inline TwoWire Wire;
inline TwoWire Wire1;
