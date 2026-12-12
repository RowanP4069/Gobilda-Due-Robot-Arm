/* This code developed from the Adafruit PC9685 test sketch. Started off for servo calibration, workspace calulation and methods for handling poses. Has developed
 into exploring techniques and data structures for the Gobilda robot arm. Intend to port it to a new sketch when it's time to leave the blocking code behind.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire);

// Calibrated for second PCA9685 Arduino Due Shield (Note OSC_FREQ changes between devices)
// Servo Type Notes
//      joint1 - Gobilda 2000 Torque      (Base Rotation) 0.5ms - 2.5ms
//      joint2 - Gobilda / Hitec HS-788HB (Shoulder).     **** WARNING: do not over or under drive this servo.  Min 0.6ms Max 2.4ms pulsewidth ****
//      joint3 - Gobilda 2000 Torque      (Elbow)         0.5ms - 2.5ms
//      joint4 - Gobilda 2000 Torque      (Wrist)         0.5ms - 2.5ms
//      joint5 - Gobilda 2000 Torque      (Wrist Rotation)0.5ms - 2.5ms
//      joint6 - Gobilda 2000 Torque      (Actuator)      0.5ms - 2.5ms

// Define an enumeration to more easily refer to indices of the configuration matrices by joint number
enum jointIndex {joint1,joint2,joint3,joint4,joint5,joint6};

//Define PCA9685 port for each joint
int8_t pwmPort [6] =       {   1,    2,    3,   4,   5,   6};

// Define the workspace of the robot arm
// Values are ticks out of 4095 defining the endpoint of the high PWM pulse. Ref. PCA9685 library setPWM() method.
int16_t jointMin[6] =      {  95,  170,   95,  95,  95,  95};  //WARNING: Min and Max should be symetrical around centre 
int16_t jointCentre[6] =   { 300,  300,  300, 300, 300, 300}; 
int16_t jointMax[6] =      { 505,  430,  505, 505, 505, 505};
// Values are degrees of rotation matching the workspace above.
int16_t jointMinDeg[6] =    { -90, -112, -90, -90, -90, -90};
int16_t jointCentreDeg[6] = {   0,    0,   0,   0,   0,   0}; 
int16_t jointMaxDeg[6] =    {  90,  112,  90,  90,  90,  90};

//Define the joint speed
int16_t jointStepInterval[6] =  {   1,   25,   1,   1,   1,   1}; //Number of milliseconds to wait for the joint to move one step
int16_t jointStartWait[6] = {2000, 5000,2000,2000,2000,2000}; //Wait time for servo to achieve start position

// Define robot arm poses
enum poseIndex {min, centre, max};
int16_t tempPose [6] =      {   0,    0,   0,   0,   0,   0};
int16_t tempPoseDeg [6] =   {   0,    0,   0,   0,   0,   0};
int16_t pose [3] [6] =      {   0,    0,   0,   0,   0,   0, //min           ###TODO - not sure about this array structure.
                                0,    0,   0,   0,   0,   0, //centre
                                0,    0,   0,   0,   0,   0, //max 
                            };  

#define OSC_FREQ 26315000 // Calibration for the Oscillator on this specific PCA9685 instance to achieve SERVO_FREQ. Checked on oscilloscope.
#define SERVO_FREQ 50 // PWM Pulse frequency in Hz 
#define SET_FREQ_WAIT 10 // Wait time for setPWMFreq function to complete
#define INC 1 // Swing step granularity: 1 = fine; more = course. Steps between SERVOMIN and SERVOMAX movement.
#define SWING_END_WAIT 1000 //Wait time at end of each Swing ###Gobilda-2000
//#define DO_SWING 1 //Swing the selectedJoint from min to Max, comment out as needed
int8_t selectedJoint = joint2; 

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW); // turn the builtin LED off 
  Serial.begin(115200); //Start Serial Monitor
  Serial.println("PCA9685 PWM Servo test! - DUE Shield #2");
  // Start PCA9685
  pwm.begin(); 
  pwm.setOscillatorFrequency(OSC_FREQ); 
  pwm.setPWMFreq(SERVO_FREQ);  
  delay(SET_FREQ_WAIT); 
  // Check joint config symmetry so that degree <> tick mapping will work and calculate centre accurately.
  checkConfigSymmetry();
  // Move to starting position
  setStartPose(); 
  #ifdef DO_SWING 
    //move from starting positi0n to servomin to get ready for swing loop
    swingJointFromTo(selectedJoint, jointCentre[selectedJoint], jointMin[selectedJoint], INC);
  #endif
}

void loop() {
  #ifdef DO_SWING 
    delay(SWING_END_WAIT);
    swingJointFromTo(selectedJoint, jointMin[selectedJoint], jointMax[selectedJoint], INC);
    delay(SWING_END_WAIT);
    swingJointFromTo(selectedJoint, jointMax[selectedJoint], jointMin[selectedJoint], INC);
  #endif
}

void swingJointFromTo(int8_t joint, int16_t from, int16_t to, int16_t step) {
  //Blocking code to swing the selected servo from one position (in ticks) to another 
  if (from > to) {
    for (int16_t pulseEnd = from; pulseEnd > to; pulseEnd=pulseEnd-step) {
      setJoint(joint, pulseEnd);
      delay(jointStepInterval[joint]);
    };
  }  
  else {
    for (int16_t pulseEnd = from; pulseEnd < to; pulseEnd=pulseEnd+step) {
      setJoint(joint, pulseEnd);
      delay(jointStepInterval[joint]);
    }
  }
}

void setJoint(int8_t joint, int16_t pulseEnd) {
  pwm.setPWM(pwmPort[joint],0,pulseEnd);
}

void setPose(int16_t pose[6]) {
  for (int8_t i = joint1; i <= joint6; i++) {
    setJoint(i,pose[i]);
  }
}

void printPose(int16_t pose[6]) {
  for (int8_t i = joint1; i <= joint6; i++) {
    Serial.print(pose[i]);
    Serial.print(" ");
  }
  Serial.println("");
}

void degreesToTicks(int16_t poseDeg[6], int16_t pose[6]) {
  for (int8_t i = joint1; i <= joint6; i++) { 
    pose[i] = map (poseDeg[i],jointMinDeg[i],jointMaxDeg[i],jointMin[i],jointMax[i]);
  }
}

void ticksToDegrees(int16_t pose[6], int16_t poseDeg[6]) {
  for (int8_t i = joint1; i <= joint6; i++) { 
    poseDeg[i] = map (pose[i],jointMin[i],jointMax[i],jointMinDeg[i],jointMaxDeg[i]);
  }
}

void checkConfigSymmetry() {
  for (int8_t i = joint1; i <= joint6; i++) { 
    if ((jointCentre[i]-jointMin[i]) != (jointMax[i]-jointCentre[i])) {
      Serial.print("WARNING: Joint workspace config (ticks) asymetrical. Joint");
      Serial.println(i+1);
    }
    if ((jointCentreDeg[i]-jointMinDeg[i]) != (jointMaxDeg[i]-jointCentreDeg[i])) {
      Serial.print("WARNING: Joint workspace config (degrees) asymetrical. Joint");
      Serial.println(i+1);
    }
  }
}

void setStartPose() {
  // Move each joint individually to the vertical initial pose
  // Would prefer to move slowly, but problem is we do not know the starting point, so cant use step technique.
  // NB blocking code 
  for (int8_t i = joint1; i <= joint6; i++) { 
    setJoint(i,jointCentre[i]);
    delay(jointStepInterval[i]);
  }
  Serial.println("");
  delay(max(max(max(max(max(jointStartWait[joint1],jointStartWait[joint2]),jointStartWait[joint3]),jointStartWait[joint4]),jointStartWait[joint5]),jointStartWait[joint6]));
}