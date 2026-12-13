#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <iostream>
typedef bool boolean;
typedef uint8_t byte;
typedef uint16_t word;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define LED_BUILTIN 13
#define HEX 16
#define DEC 10
#define A0 54
#define A1 55
#define A2 56
#define A3 57
#define A4 58
#define A5 59
#define A6 60
#define A7 61
#define A8 62
#define A9 63
struct SerialClass {
  void begin(long) {}
  explicit operator bool() const { return true; }
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const char *) { return 0; }
  size_t write(uint8_t) { return 0; }
  template <class T> void print(const T &v) { std::cout << v; }
  template <class T> void println(const T &v) { std::cout << v << "\n"; }
  template <class T> void print(const T &v, int) { std::cout << v; }
  void println() { std::cout << "\n"; }
};
inline SerialClass Serial;
inline unsigned long millis() { return 0; }
inline unsigned long micros() { return 0; }
inline void delay(unsigned long) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int analogRead(int) { return 0; }
