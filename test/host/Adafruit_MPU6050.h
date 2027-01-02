#pragma once
// Host-test stub for the Adafruit MPU6050 and Unified Sensor libraries.
// begin() reports whether the sensor is found; getEvent() returns no data.
#include "Arduino.h"
#include "Wire.h"
#define MPU6050_I2CADDR_DEFAULT 0x68
inline bool sim_MPU6050found = true;
struct sensors_event_t { float temperature; struct { float x, y, z; } acceleration, gyro; };
class Adafruit_Sensor { public: virtual bool getEvent(sensors_event_t *) { return false; } };
class Adafruit_MPU6050 {
 public:
  bool begin(int = 0, TwoWire * = nullptr) { return sim_MPU6050found; }
  Adafruit_Sensor *getTemperatureSensor() { return &sensor; }
  Adafruit_Sensor *getAccelerometerSensor() { return &sensor; }
  Adafruit_Sensor *getGyroSensor() { return &sensor; }
 private:
  Adafruit_Sensor sensor;
};
