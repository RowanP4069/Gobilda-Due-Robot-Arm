/* Joint_Angle_Test.ino
   Bench sketch: measures degrees per tick of joints 2, 3 and 4 with the MPU6050 in the gripper.
   Park the arm by hand. The sketch reads the sensor there, then moves one joint at a time to
   vertical, stopping for a reading every MEASURE_TICKS.

   Serial Monitor: 115200 baud, any line ending.
     s   test the parked switch: prints each change until a key is pressed
     r   read the sensor (works with the servos off)
     a   show each servo's current, twice a second, until a key is pressed
     p   servos on, holding the park pose. Only if the parked switch is pressed
     1-5 select a joint to nudge, while holding park
     + - nudge it by one tick. More bend: J2 +, J3 +, J4 -
     g   make the next move towards vertical, taking readings, then wait for another g
     0   servos off (type it twice if the arm is not parked)
     ANY key while moving = stop and hold. While switching on at park = servos off.

   DATA lines are comma separated: joint moved, ticks of J1 to J6, accel x, y, z (m/s^2), parked (1/0)
   AMPS lines: J1 to J6 and total. PEAK is the highest since the last AMPS line.
   Currents come from the 6-channel ACS712 shield, zeroed at each p while the servos are off.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MPU6050.h>

#define PCA9685_ADDRESS 0x40
#define OSC_FREQ 26315000    // Calibrated for this specific PCA9685
#define SERVO_FREQ 50        // Hz
#define PARK_PIN 50          // Switch to GND: LOW = parked

const uint8_t NUM_JOINTS = 6;               // Joint n is on PCA9685 port n
const uint16_t FULL_OFF = 4096;             // setPWM() off value that stops the pulses on a port
const unsigned long STEP_MS = 50;           // Per tick: about 15 deg/s (17 for the shoulder)
const unsigned long SETTLE_MS = 1000;       // Wait before each reading
const int16_t MEASURE_TICKS = 10;           // Ticks between readings
const int SAMPLES = 50;
const int16_t MAX_NUDGE = 20;               // Furthest a joint can be nudged from PARK

// Current sensor shield
const uint8_t MUX_PINS[3] = { 2, 3, 4 };    // 74HC4051 S0 to S2; joint n is on channel n
const uint8_t AMPS_PIN = A8;
const float VOLTS_PER_COUNT = 3.3 / 4096.0 * (2400.0 + 4700.0) / 4700.0;  // 12 bit ADC, 2k4 / 4k7 divider
const float VOLTS_PER_AMP = 0.185;          // ACS712 5 A
const float OVERLOAD_AMPS = 1.8;            // Stall is about 2.5 A at 6 V
const unsigned long OVERLOAD_MS = 500;      // For this long = overload
const int16_t BACK_OFF_TICKS = 12;          // The moving joint goes back this far after an overload

//                                      -    J1   J2   J3   J4   J5   J6
const int16_t PARK[NUM_JOINTS + 1] = {  0,  308, 386, 439, 302, 185, 452 };

struct Move { uint8_t joint; int16_t target; bool measure; };
const Move MOVES[] = {
  { 2, 353, true  },   // Shoulder up and out of the bucket (park-lead-low)
  { 2, 336, true  },   // Shoulder to park-lead-high
  { 6, 333, false },   // Fingers unfold, before the wrist rotates
  { 2, 301, true  },   // Shoulder upright
  { 4, 221, true  },   // Gripper tucked: wrist pitch 70 deg
  { 3, 418, true  },   // Elbow to 80 deg
  { 4, 201, true  },   // Wrist pitch 85
  { 3, 398, true  },   // Elbow 65
  { 4, 180, true  },   // Wrist pitch 100
  { 3, 309, true  },   // Elbow straight, gripper still tucked
  { 4, 317, true  },   // Wrist pitch straight
  { 5, 308, false },   // Wrist rotation square: arm is now vertical
};
const uint8_t NUM_MOVES = sizeof(MOVES) / sizeof(MOVES[0]);

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDRESS, Wire);
Adafruit_MPU6050 mpu;
bool mpuOk = false;
bool servosOn = false;
bool offAsked = false;                      // First of the two 0s has been typed
bool leftPark = false;                      // The move to vertical has started
uint8_t selected = 0;                       // Joint that + and - act on; 0 = none
uint8_t nextMove = 0;
int16_t ticks[NUM_JOINTS + 1];              // Last ticks sent; 0 = none
float zeroVolts[NUM_JOINTS + 1];            // Sensor output with no servo current
float amps[NUM_JOINTS + 1];
float peakAmps[NUM_JOINTS + 1];
unsigned long overSince[NUM_JOINTS + 1];    // When each joint went over OVERLOAD_AMPS; 0 = it is under

bool parked() { return digitalRead(PARK_PIN) == LOW; }

void allOff() {
  for (uint8_t port = 0; port < 16; port++) pwm.setPWM(port, 0, FULL_OFF);
  for (uint8_t j = 0; j <= NUM_JOINTS; j++) ticks[j] = 0;
  servosOn = false;
  leftPark = false;
  selected = 0;
  nextMove = 0;
  Serial.println("Servos off");
}

void sendJoint(uint8_t j, int16_t t) {
  ticks[j] = t;
  pwm.setPWM(j, 0, t);
}

bool keyPressed() {                         // Any key except the line ending of the last command
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n') return true;
  }
  return false;
}

float sensorVolts(uint8_t j) {
  for (uint8_t i = 0; i < 3; i++) digitalWrite(MUX_PINS[i], (j >> i) & 1);
  delayMicroseconds(20);
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(AMPS_PIN);
  return sum / 16.0 * VOLTS_PER_COUNT;
}

void zeroAmps() {                           // Only with the servo outputs off
  for (uint8_t j = 1; j <= NUM_JOINTS; j++) {
    float v = 0;
    for (int i = 0; i < 20; i++) { v += sensorVolts(j); delay(1); }
    zeroVolts[j] = v / 20;
    peakAmps[j] = 0;
    overSince[j] = 0;
  }
}

uint8_t readAmps() {                        // Returns the first overloaded joint, or 0
  uint8_t over = 0;
  for (uint8_t j = 1; j <= NUM_JOINTS; j++) {
    amps[j] = fabs(sensorVolts(j) - zeroVolts[j]) / VOLTS_PER_AMP;  // Size only: servo current reads negative on this shield
    if (amps[j] > peakAmps[j]) peakAmps[j] = amps[j];
    if (amps[j] < OVERLOAD_AMPS) overSince[j] = 0;
    else if (overSince[j] == 0) overSince[j] = millis();
    else if (over == 0 && millis() - overSince[j] >= OVERLOAD_MS) over = j;
  }
  return over;
}

void printSix(const char *label, const float v[]) {
  float total = 0;
  Serial.print(label);
  for (uint8_t j = 1; j <= NUM_JOINTS; j++) { Serial.print(","); Serial.print(v[j], 2); total += v[j]; }
  Serial.print(",total,"); Serial.println(total, 2);
}

void printAmps() {
  readAmps();
  printSix("AMPS", amps);
  printSix("PEAK", peakAmps);
  for (uint8_t j = 1; j <= NUM_JOINTS; j++) peakAmps[j] = 0;
}

void watchAmps() {
  Serial.println("Currents, any key ends it");
  while (!waitOrKey(500)) {
    uint8_t over = readAmps();
    printSix("AMPS", amps);
    if (over) { Serial.print("OVERLOAD joint "); Serial.println(over); }
  }
  Serial.println("Ready");
}

bool waitOrKey(unsigned long ms) {          // True if a key was pressed during the wait
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (keyPressed()) return true;
  }
  return false;
}

bool waitMoving(unsigned long ms, uint8_t &over) {  // As waitOrKey, but also ends early on an overload
  unsigned long start = millis();
  do {
    if (keyPressed()) return true;
    over = readAmps();
    if (over) return true;
  } while (millis() - start < ms);
  return false;
}

bool takeReading(uint8_t joint) {           // Print DATA and AMPS lines. False if the MPU6050 is not giving sensible values
  if (!mpuOk) { Serial.println("No MPU6050"); return false; }
  float x = 0, y = 0, z = 0;
  sensors_event_t a, g, t;
  for (int i = 0; i < SAMPLES; i++) {
    unsigned long start = millis();
    mpu.getEvent(&a, &g, &t);
    if (millis() - start > 30) {            // Normally about 3 ms. Slow = I2C is timing out
      Serial.println("SENSOR FAULT: MPU6050 not answering. Restart the Due with servo power on");
      return false;
    }
    x += a.acceleration.x;
    y += a.acceleration.y;
    z += a.acceleration.z;
    delay(5);
  }
  Serial.print("DATA,");
  Serial.print(joint);
  for (uint8_t j = 1; j <= NUM_JOINTS; j++) { Serial.print(","); Serial.print(ticks[j]); }
  Serial.print(","); Serial.print(x / SAMPLES, 4);
  Serial.print(","); Serial.print(y / SAMPLES, 4);
  Serial.print(","); Serial.print(z / SAMPLES, 4);
  Serial.print(","); Serial.println(parked() ? 1 : 0);
  printAmps();
  float total = sqrt(x * x + y * y + z * z) / SAMPLES;
  if (total < 8.8 || total > 10.8) {        // Still = 9.8, with room for the sensor's own offsets
    Serial.println("SENSOR FAULT: bad values. Restart the Due with servo power on");
    return false;
  }
  return true;
}

void testSwitch() {                         // Print every change. Several within a few ms = contact bounce
  bool last = parked();
  unsigned long lastTime = millis();
  Serial.print("Switch test, any key ends it. Now: ");
  Serial.println(last ? "PARKED" : "not parked");
  while (!keyPressed()) {
    bool now = parked();
    if (now == last) continue;
    unsigned long t = millis();
    Serial.print(now ? "PARKED" : "not parked");
    Serial.print(", after ms: ");
    Serial.println((int)(t - lastTime));
    last = now;
    lastTime = t;
  }
  Serial.println("Switch test ended");
}

void servosOnAtPark() {
  if (servosOn) { Serial.println("Already on"); return; }
  if (!mpuOk) { Serial.println("Refused: no MPU6050"); return; }
  if (!parked()) { Serial.println("Refused: parked switch is not pressed"); return; }
  Serial.println("Busy: any key = servos off");
  zeroAmps();
  if (!takeReading(0)) return;              // Parked by hand, before the servos pull on it
  while (keyPressed());                     // Forget anything typed during the reading
  for (uint8_t j = 1; j <= NUM_JOINTS; j++) {
    uint8_t over = 0;
    servosOn = true;
    sendJoint(j, PARK[j]);
    Serial.print("Joint "); Serial.print(j); Serial.println(" on");
    if (waitMoving(1000, over)) {
      if (over) { Serial.print("OVERLOAD joint "); Serial.println(over); }
      allOff();
      return;
    }
  }
  takeReading(0);                           // Same pose, held by the servos
  while (keyPressed());                     // Do not act on keys typed while busy
  Serial.println("Ready: holding park. g = first move, 0 = servos off");
}

void nudge(char c) {                        // 1-5 selects a joint, + and - move it by one tick
  if (!servosOn || leftPark) { Serial.println("Refused: nudge only while holding park"); return; }
  if (c >= '1' && c <= '5') selected = c - '0';
  else if (selected == 0) { Serial.println("Select a joint first (1-5)"); return; }
  else sendJoint(selected, constrain(ticks[selected] + (c == '+' ? 1 : -1), PARK[selected] - MAX_NUDGE, PARK[selected] + MAX_NUDGE));
  Serial.print("Joint "); Serial.print(selected);
  Serial.print(": "); Serial.print(ticks[selected]);
  Serial.println(parked() ? "  PARKED" : "  not parked");
}

bool runMove(const Move &m) {               // False if stopped by a key, an overload or a sensor fault
  int16_t from = ticks[m.joint];
  int16_t dir = m.target > from ? 1 : -1;
  int16_t sinceReading = 0;
  uint8_t over = 0;
  while (ticks[m.joint] != m.target) {
    sendJoint(m.joint, ticks[m.joint] + dir);
    bool stopped = waitMoving(STEP_MS, over);
    sinceReading++;
    if (!stopped && m.measure && (sinceReading == MEASURE_TICKS || ticks[m.joint] == m.target)) {
      stopped = waitMoving(SETTLE_MS, over);
      if (!stopped && !takeReading(m.joint)) return false;
      sinceReading = 0;
    }
    if (over) {
      Serial.print("OVERLOAD joint "); Serial.print(over);
      Serial.print(" with joint "); Serial.print(m.joint); Serial.print(" at "); Serial.println(ticks[m.joint]);
      printAmps();
      for (int16_t i = 0; i < BACK_OFF_TICKS && ticks[m.joint] != from; i++) {
        sendJoint(m.joint, ticks[m.joint] - dir);
        delay(STEP_MS);
      }
      Serial.print("Backed off to "); Serial.println(ticks[m.joint]);
      delay(SETTLE_MS);
      printAmps();
      return false;
    }
    if (stopped) return false;
  }
  if (!m.measure) printAmps();
  return true;
}

void go() {                                 // One move for each g
  if (!servosOn) { Serial.println("Refused: use p first"); return; }
  if (!leftPark && !parked()) { Serial.println("Refused: parked switch is not pressed"); return; }
  if (nextMove >= NUM_MOVES) { Serial.println("Already vertical"); return; }
  leftPark = true;
  Serial.print("Joint "); Serial.print(MOVES[nextMove].joint);
  Serial.print(" to "); Serial.println(MOVES[nextMove].target);
  if (!runMove(MOVES[nextMove])) {
    Serial.println("STOPPED, holding. a = currents, g = try again, 0 = servos off");
    return;
  }
  nextMove++;
  if (nextMove == 1 && parked()) Serial.println("WARNING: parked switch is still pressed");
  if (nextMove == NUM_MOVES) {
    takeReading(0);
    Serial.println("Vertical, holding. Support the arm before switching the servos off");
  } else {
    Serial.println("Ready: holding. g = next move, a = currents, 0 = servos off");
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 3; i++) pinMode(MUX_PINS[i], OUTPUT);
  analogReadResolution(12);
  pinMode(PARK_PIN, INPUT_PULLUP);          // Works with or without the external pull-up
  delay(10);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);
  Wire.beginTransmission(PCA9685_ADDRESS);
  Serial.println(Wire.endTransmission() == 0 ? "PCA9685 found" : "WARNING: PCA9685 NOT FOUND");
  mpuOk = mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire1);
  Serial.println(mpuOk ? "MPU6050 found" : "WARNING: MPU6050 NOT FOUND");
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
  // The PCA9685 can keep its old pulses through a Due reset. Clear them only if the bucket has the weight.
  if (parked()) { allOff(); zeroAmps(); }
  else Serial.println("NOT PARKED: servo outputs left as they were");
  Serial.println("s = switch test, r = read, a = currents, p = servos on at park, 1-5 + - = nudge, g = next move, 0 = servos off, any key while moving = stop");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\r' || c == '\n') return;
  if (c == '0') {
    if (parked() || offAsked) { offAsked = false; allOff(); }
    else { offAsked = true; Serial.println("Not parked: the arm will go limp. Support it, then type 0 again"); }
    return;
  }
  offAsked = false;
  if (c == 's') testSwitch();
  else if (c == 'r') takeReading(0);
  else if (c == 'a') watchAmps();
  else if (c == 'p') servosOnAtPark();
  else if (c == 'g') go();
  else if ((c >= '1' && c <= '5') || c == '+' || c == '-') nudge(c);
}
