#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);  

uint16_t servoMin[] = {100,100,100,100,100,100}; // The PWM pulse length (count out of 4096) for each joint/servo in the robot arm when that servo is at its MINIMUM end stop (used to prevent over-run)
uint16_t servoMax[] = {510,510,510,510,510,510}; // The PWM pulse length (count out of 4096) for each joint/servo in the robot arm when that servo is at its MAXIMUM end stop (used to prevent over-run)
uint16_t servoCentre[] = {255,255,255,255,255,255};
#define SERVO_FREQ 50 // The target PWM frequency for the servo. Analog servos run at ~50 Hz updates
#define PCA9685_OSCILLATOR_FREQ 25000000 //The PCA9685 clock is nominally 25MHz, but can vary from ~23MHz to ~27Mhz in practice. Adjust this setting to achieve desired SERVO_FREQ PWM signal output measured by Oscilloscope.
#define INC 1 // PWM movement increment steps  1= fine grained, bigger = coarser/faster
uint8_t pinIndex[] = {0,0,1,2,3,4,5}; // Translation from Braccio joint / motor number to a zero base for indexing array datastructures (servoMin/servoMax/servoCentre). 
#define SERVO_MIN_PIN 1 // Braccio Joint 1 (M1) is connected to this PCA9685 pin. All subsequent joints connected sequentially up to SERVO_MAX_PIN
#define SERVO_MAX_PIN 6 // Braccio Joint 6 (M6) is connected to this PCA9685 pin. 

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("PCA9685 PWM Servo calibrate Braccio servos  - DUE");

  pwm.begin();
  pwm.setOscillatorFrequency(PCA9685_OSCILLATOR_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);  
  poseCentreAll(),
  delay(5000);

}


void loop() {
  uint8_t servoPin = 2;
  Serial.println("loop() START ");
  Serial.print("loop() servoMin[pinIndex[servoPin]] ");
  Serial.println(servoMin[pinIndex[servoPin]]);
  Serial.print("loop() servoMax[pinIndex[servoPin]] ");
  Serial.println(servoMax[pinIndex[servoPin]]);
  Serial.print("Pin");
  Serial.println(servoPin);
  swing(servoPin);
}

void swing(uint8_t servoPin) {
  Serial.println("swing()______________________________________________________________START");
  delay(5000);
  for (int16_t pulselen = servoMin[pinIndex[servoPin]]; pulselen < servoMax[pinIndex[servoPin]]; pulselen=pulselen+INC) {
    pwm.setPWM(servoPin, 0, pulselen);
    Serial.print("swing() Pin ");
    Serial.print(servoPin);
    Serial.print(" Pulse ");
    Serial.println(pulselen);
  }
  Serial.println("swing()______________________________________________________________MAX");
  delay(5000);
  for (int16_t pulselen = servoMax[pinIndex[servoPin]]; pulselen > servoMin[pinIndex[servoPin]]; pulselen=pulselen-INC) {
    pwm.setPWM(servoPin, 0, pulselen);
    Serial.print("swing() Pin ");
    Serial.print(servoPin);
    Serial.print(" Pulse ");
    Serial.println(pulselen);
  }
  Serial.println("swing()______________________________________________________________MIN");
  delay(5000);
}

void poseCentreAll() {
    for (uint8_t servoPin = SERVO_MIN_PIN; servoPin < (SERVO_MAX_PIN + 1); servoPin++) {
    pwm.setPWM(servoPin, 0, servoCentre[pinIndex[servoPin]]); 
    Serial.print("setup() Pin ");
    Serial.print(servoPin);
    Serial.print(" Centre ");
    Serial.println(servoCentre[pinIndex[servoPin]]);
  };

}
