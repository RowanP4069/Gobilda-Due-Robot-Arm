#pragma once
// Host-test stub for the Arduino Wire (I2C) library. Every call does nothing;
// no I2C traffic is simulated. Wire and Wire1 exist so the sketch's objects can
// be constructed.
#include "Arduino.h"
class TwoWire { public: void begin() {} void setClock(uint32_t) {} void beginTransmission(uint8_t) {} uint8_t endTransmission() { return 0; } };
inline TwoWire Wire;
inline TwoWire Wire1;
