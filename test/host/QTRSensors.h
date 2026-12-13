#pragma once
// Host-test stub for the Pololu QTRSensors library (base encoder array).
// Configuration calls do nothing; reads return no data.
#include "Arduino.h"
class QTRSensors {
 public:
  void setTypeAnalog() {}
  void setSensorPins(const uint8_t *, uint8_t) {}
  uint16_t read(uint16_t *) { return 0; }
  void readCalibrated(uint16_t *) {}
};
