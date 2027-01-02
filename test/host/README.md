# Host tests

Tests that run the main sketch on a PC, with no board, servos or power supply.

Each test includes the real sketch (`.ino`), not a copy. The Arduino core and libraries are replaced by the stub headers in this folder, which also simulate a little hardware: the clock, the park switch, the servo currents, the PWM outputs, the buzzer pin and the serial port.

## What's here

| File | Purpose |
|---|---|
| `host_test.h` | Shared by every test: the sketch's function prototypes, the sketch itself, and the helper functions (`check()`, `typeCommand()`, `printed()`, `testResult()`) |
| `arm_state_test.cpp` | Runs `setup()` and `loop()`, one simulated millisecond at a time: setup errors, `start`, current overload, parking and the alarm (#5), and the MPU6050 sensor pointers (#9) |
| `joint_command_test.cpp` | Typed `joint` and `pose` commands: valid ticks are queued; bad ticks (#2), and commands typed while parked, in error or during a trajectory, are refused |
| `joint_index_test.cpp` | Typed joint numbers: 1 to 6 reach the right joint, anything else is refused (#3) |
| `increment_step_test.cpp` | `incrementStep()` arrives on target without passing it, with `STEP_SIZE` above 1 (#4) |
| `conversion_test.cpp` | Recorded poses give the expected ticks, trajectories run in the right order, every tick survives a round trip to degrees, and the joint limits hold |
| `CMakeLists.txt` | Builds and runs all the tests with CMake or CLion |
| `Arduino.h`, `Wire.h`, `Adafruit_PWMServoDriver.h`, `Adafruit_MPU6050.h` | Stubs and simulated hardware. Simulated inputs and outputs start with `sim_` |

## Build and run

Needs a C++17 compiler. Tested with `g++` on Linux, and with the MinGW `g++` that comes with CLion on Windows.

### CLion

Open `test/host/CMakeLists.txt` as a project. On Windows, use the bundled MinGW toolchain. Each test is a target that can be run or debugged, and CTest runs them all.

### CMake

From the repository root:

```sh
cmake -S test/host -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

On Windows, add `-G Ninja` or `-G "MinGW Makefiles"` to the first command. `g++` and the build tool must be on the PATH.

### g++ only (Linux)

From the repository root:

```sh
for t in joint_command_test joint_index_test increment_step_test conversion_test arm_state_test; do
  echo "== $t"
  g++ -std=c++17 -Wno-cpp -Itest/host test/host/$t.cpp -o /tmp/$t && /tmp/$t
done
```

- `-Itest/host` makes the stubs win over any real Arduino headers.
- `-Wno-cpp` hides the sketch's "designed for Arduino DUE" `#warning`.

Every check prints `ok` or `WRONG`. Each test ends with `PASS` or `FAIL`, and exits with `0` or `1`.

## Changing the tests

- **Test added:** add its name to the lists in `CMakeLists.txt` and in the loop above.
- **Sketch function added, removed or changed:** update the prototype list in `host_test.h`. The Arduino IDE generates prototypes, g++ doesn't.
- **Recorded pose changed on purpose:** update its row in `expectedOffset` in `conversion_test.cpp`.
- **New variable in the arm's state:** if a reset would clear it, add it to `reboot()` in `arm_state_test.cpp`.
- **New Arduino function used:** add the smallest version that works to the matching stub.

## Limitations

- **The arm is not simulated.** The shoulder is assumed to follow its commands exactly, and the park switch to open at 60 degrees. Load, sag, servo speed and switch bounce are not covered.
- **Passing doesn't show the sketch builds for the Due.** Run Verify in the Arduino IDE as well.
- **Not covered:** `pose` commands with bad or missing values (#10).
