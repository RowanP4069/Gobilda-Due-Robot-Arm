# Host tests

Tests that run the sketch's command handling on a PC, with no board, servos or power supply.

Each test file `#include`s the real sketch (`.ino`) and replaces the Arduino core and libraries with the small stub headers in this folder. `main()` then calls the code under test directly: the `joint` tests send command lines to `exec()` and check `nextPose[]`; the step test calls `incrementStep()` and checks `nextStepPose[]`; the conversion test calls the degree/tick functions directly. Nothing is driven: `setup()` and `loop()` are never called, and the stubs produce no I2C or PWM output.

## What's here

| File | Purpose |
|---|---|
| `joint_command_test.cpp` | `joint` command: valid ticks are applied; out-of-range ticks, a missing ticks field and wrapping joint numbers are refused (#2, #3) |
| `joint_index_test.cpp` | `joint` command: joint numbers outside 1–6 or non-numeric are refused; a valid joint is still applied (#3) |
| `increment_step_test.cpp` | `incrementStep()`: with `STEP_SIZE` above 1 (default 7), every move of 1 to 3×`STEP_SIZE`+1 ticks in both directions, at each end of every joint's range, arrives on target without passing it (#4) |
| `conversion_test.cpp` | Degree/tick conversions: each recorded pose gives the expected ticks, within limits; every tick survives a round trip; `jointInRange()` includes both limits and refuses values that would wrap an `int16_t` |
| `Arduino.h`, `Wire.h`, `Adafruit_PWMServoDriver.h`, `Adafruit_MPU6050.h`, `QTRSensors.h` | Stubs, just enough for the sketch to compile. `Serial.print` goes to stdout; everything else does nothing |

## Requirements

A C++17 compiler (`g++` 7 or later). Tested with `g++` on Linux. On Windows, a `g++` from MSYS2 or WSL should work but hasn't been tried.

## Build and run

From the repository root:

```sh
for t in joint_command_test joint_index_test increment_step_test conversion_test; do
  g++ -std=c++17 -Wno-cpp -Itest/host test/host/$t.cpp -o /tmp/$t && /tmp/$t
  echo "$t exit=$?"
done
```

- `-Itest/host` makes the stubs win over any real Arduino headers.
- `-Wno-cpp` hides the sketch's "designed for Arduino DUE" `#warning`. The remaining `printPose` string warnings are a known issue in the sketch, not the tests.

**Pass:** every test ends with `PASS` and exits with `0`. Each prints one line per case. The sketch's own `ERROR: ...` lines are expected before each refused command.

## Adding a test

1. Copy an existing test file and keep its `#include` block and prototype list.
2. Reset `nextPose[]` to `-1` before each case, and pass `exec()` a writable buffer, not a string literal (`exec()` splits it in place).
3. For a command that should be refused, check that **every** joint is still `-1`, not only the named one.
4. End `main()` by printing `PASS` or `FAIL` and returning `0` on pass, `1` on fail.
5. Add the new file to the loop above.

If the sketch needs a library function the stubs don't have, add the smallest no-op version to the matching stub.

## Limitations

- **Prototype list.** The Arduino IDE generates function prototypes for a sketch; g++ doesn't, so each test lists them by hand. When a sketch function is added, removed or changes signature, update the list in every test file or the build fails.
- **Logic only.** Passing here doesn't show the sketch builds for the Due. After changing the sketch, also run Verify in the Arduino IDE (or `arduino-cli compile`) for the Due.
- **No hardware behaviour.** Timing, I2C, PWM output and sensor readings are not simulated.
