/*************************************************** 
  This is an example for our Adafruit 16-channel PWM & Servo driver
  Servo test - this will drive 8 servos, one after the other on the
  first 8 pins of the PCA9685

  Pick one up today in the adafruit shop!
  ------> http://www.adafruit.com/products/815
  
  These drivers use I2C to communicate, 2 pins are required to  
  interface.

  Adafruit invests time and resources providing this open source code, 
  please support Adafruit and open-source hardware by purchasing 
  products from Adafruit!

  Written by Limor Fried/Ladyada for Adafruit Industries.  
  BSD license, all text above must be included in any redistribution
 ****************************************************/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVOMIN  110 // This is the 'minimum' pulse length count (out of 4096)
#define SERVOMAX 520 // This is the 'maximum' pulse length count (out of 4096)
#define SERVONEUTRAL SERVOMIN+(SERVOMAX-SERVOMIN)/2 // This is the mid-rotation pulse length count (out of 4096)
//#define SERVONEUTRAL 315
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz updates
#define INC 1 //Increment steps  1= fine grained bigger = coarser/faster
uint8_t servonum = 0; 

void setup() {
  Serial.begin(115200);
  Serial.println("PCA9685 PWM Servo test! - UNO");

  pwm.begin();
  pwm.setOscillatorFrequency(26315000);
  pwm.setPWMFreq(SERVO_FREQ);  // Analog servos run at ~50 Hz updates
  delay(10);
  Serial.println("Servo in neutral position (mid-range)");
  pwm.setPWM(servonum, 0, SERVONEUTRAL);
//  Serial.println("Servo in minimum position");
//  pwm.setPWM(servonum, 0, SERVOMIN);
//  Serial.println("Servo in maximum position");
//  pwm.setPWM(servonum, 0, SERVOMAX);
}

void loop() {

  // Swing a servo back and forth from max to min
  //  Serial.println(servonum);
  Serial.println("______________________________________________________________START");
  for (uint16_t pulselen = SERVOMIN; pulselen < SERVOMAX; pulselen=pulselen+INC) {
    pwm.setPWM(servonum, 0, pulselen);
    Serial.println(pulselen);
    delay(1);
  }
  Serial.println("______________________________________________________________MAX");
  delay(2000);
  for (uint16_t pulselen = SERVOMAX; pulselen > SERVOMIN; pulselen=pulselen-INC) {
    pwm.setPWM(servonum, 0, pulselen);
     Serial.println(pulselen);
    delay(1);
  }
  Serial.println("______________________________________________________________MIN");
  delay(2000);

}
