#pragma once
// Host-test stub for the Arduino core (not the real Arduino.h).
// Supplies the types, constants and functions the sketch uses so it compiles with g++ on a PC,
// and a small simulation of the board: clock, pins, park switch, servo currents and serial port.
// The sim_ variables are the simulated hardware. Tests set the inputs and check the outputs.
// Add a name here only when the sketch starts using one and the build fails.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <sstream>
#include <string>

#ifdef _WIN32 // MinGW has no strsep(), which the sketch uses to split command lines
static inline char *strsep(char **s, const char *delim) {
  char *start = *s;
  if (!start) return nullptr;
  char *end = start + strcspn(start, delim);
  if (*end) { *end = 0; *s = end + 1; } else *s = nullptr;
  return start;
}
#endif

typedef bool boolean;
typedef uint8_t byte;
typedef uint16_t word;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LED_BUILTIN 13
#define HEX 16
#define DEC 10
#define A0 54
#define A8 62
#define PWM_MAX_DUTY_CYCLE 255
#define VARIANT_MCK 84000000

// Simulated hardware inputs (set by the tests)
  inline unsigned long sim_millis = 0;        // The clock. Only delay() and the tests move it
  inline int sim_parkSwitch = LOW;            // Park switch on D50, LOW = closed = parked
  inline float sim_amps[6] = {0,0,0,0,0,0};   // Servo current per joint
  inline std::string sim_serialIn;            // Typed characters waiting to be read
// Simulated hardware outputs (checked by the tests)
  inline std::string sim_serialOut;           // Everything the sketch has printed
  inline int sim_pin[80] = {0};               // Last value written to each pin

struct SerialClass {
  void begin(long) {}
  explicit operator bool() const { return true; }
  int available() { return sim_serialIn.length(); }
  int read() { int c = sim_serialIn[0]; sim_serialIn.erase(0, 1); return c; }
  size_t write(const char *) { return 0; }    // Echo of typed characters, not recorded
  size_t write(uint8_t) { return 0; }
  template <class T> void print(T v) {
    std::ostringstream text;
    if constexpr (sizeof(T) == 1) text << (int) v; // Arduino prints 8 bit types as numbers
    else text << v;
    sim_serialOut += text.str();
  }
  template <class T> void print(T v, int) { print(v); }
  template <class T> void println(T v) { print(v); println(); }
  void println() { sim_serialOut += "\n"; }
};
inline SerialClass Serial;

inline unsigned long millis() { return sim_millis; }
inline void delay(unsigned long ms) { sim_millis += ms; }
inline void delayMicroseconds(unsigned int) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int value) { sim_pin[pin] = value; }
inline void analogWrite(int pin, int value) { sim_pin[pin] = value; }
inline int digitalRead(int pin) { return (pin == 50) ? sim_parkSwitch : sim_pin[pin]; }
inline void analogReadResolution(int) {}
inline void PWMC_ConfigureClocks(uint32_t, uint32_t, uint32_t) {}

inline int analogRead(int) { // Current sensor shield: the ACS712 on the mux channel selected by pins 2 to 4
  int channel = sim_pin[2] + 2 * sim_pin[3] + 4 * sim_pin[4];
  if (channel < 1 || channel > 6) return 0;                  // Channels 0 and 7 are not connected
  float volts = 2.5 - sim_amps[channel - 1] * 0.185;         // Servo current reads as negative on the shield
  return lround(volts * 4700.0 / (2400.0 + 4700.0) / 3.3 * 4096.0); // 2k4 / 4k7 divider, 12 bit ADC
}
