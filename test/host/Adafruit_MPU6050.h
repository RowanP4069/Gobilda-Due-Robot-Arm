#pragma once
// Host-test stub for the Adafruit MPU6050 and Unified Sensor libraries.
// begin() reports success; getEvent() returns no data.
#include "Arduino.h"
#define MPU6050_I2CADDR_DEFAULT 0x68
struct sensors_event_t { float temperature; struct { float x, y, z; } acceleration, gyro; };
class Adafruit_Sensor { public: virtual bool getEvent(sensors_event_t *) { return false; } };
class Adafruit_MPU6050 {
 public:
  bool begin(int = 0, TwoWire * = nullptr) { return true; }
  bool getEvent(Adafruit_Sensor **, sensors_event_t *) { return false; }
};
