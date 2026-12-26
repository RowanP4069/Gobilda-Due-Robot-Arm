/* RTP_Gobilda_Robot_Arm_Due_Controller.ino
  by Rowan Patterson

	An Arduino Due sketch to control an RRRRR robot arm constructed from GoBilda
	build system components. The servos are controlled by an Adafruit PCA9685 I2C PWM 
	controller.
	
  ACKNOWLEDGEMENTS
	  The robot arm design is influenced by the Arduino Braccio arm, 
	  and this sketch's concepts are influenced by BraccioV2.cpp - version 0.1 written by 
  	Lukas Severinghaus which was based upon the Braccio library by Andrea Martino and 
  	Angelo Ferrante (GNU GPL V1.2).

    MPU6050 code is based on Adafruit's MPU6050 library unified sensors example (BSD license).

    Input command parsing from Serial Monitor is based on interpreter.ino example by Edgar Bonet (MIT License).
	
  LICENCE
	 This library is free software; you can redistribute it and/or
 	  modify it under the terms of the GNU Lesser General Public
 	  License as published by the Free Software Foundation; either
 	  version 2.1 of the License, or (at your option) any later version.
 	  This library is distributed in the hope that it will be useful,
 	  but WITHOUT ANY WARRANTY; without even the implied warranty of
 	  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 	  Lesser General Public License for more details.
 	  You should have received a copy of the GNU Lesser General Public
 	  License along with this library; if not, write to the Free Software
 	  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA

  SOFTWARE DEVELOPMENT NOTES
    GitHub Repo: https://github.com/RowanP4069/Gobilda-Due-Robot-Arm
    Bugs are tracked as GitHub Issues
    New development ideas are tracked in docs/PARKED.md

  HARDWARE NOTES
    The sketch requires calibration for the specific PCA9685 in use. (Note OSC_FREQ changes between devices)

    Servo Types
      joint1 - Gobilda 2000 Torque      (Base Rotation) 0.5msec - 2.5msec
      joint2 - Gobilda / Hitec HS-788HB (Shoulder)      0.6msec - 2.4msec **** WARNING: do not over or under drive this servo.  Min 0.6msec Max 2.4msec pulsewidth ****
      joint3 - Gobilda 2000 Torque      (Elbow)         0.5msec - 2.5msec
      joint4 - Gobilda 2000 Torque      (Wrist)         0.5msec - 2.5msec
      joint5 - Gobilda 2000 Torque      (Wrist Rotation)0.5msec - 2.5msec
      joint6 - Gobilda 2000 Torque      (Actuator)      0.5msec - 2.5msec **** WARNING: as measured is different to product spec. see notes below 
        Note: Joint 6 / fingers / actuator servo (as measured)
          - is electronically clamped at about 875 µs and 2400–2450 µs, roughly −99° to +140° from 1500 µs. 
          - a spare of the same model turns the full ±150°, assumed clamping is just this joint, others not yet tested.
          - there is enough movement there for the needs of the actuator.
          - joint 6 mins, maxs and poses have been adjusted accordingly.
          - Test observation (in ticks) 
            - 214 = fingers closed, tips touching (measured),
            - 333 = about 78° from parallel,
            - 452 = folded back, 165° from parallel (measured)
            - when the wrist is oriented that way the finger hits the wrist servo by about 2400 µs (493 ticks).
    Sensor / Peripheral Types
      MPU6050 wrist motion detector 
      QTRX-HD-09A base rotation encoder
      PCA9685 I2C servo driver board 
      ACS712 current sensors (multiplexed through a 74HC4051)

    Arduino Due Pin Usage
      A0 - (Input)  Base Rotation encoder (inside track, low bit)
      A1 - (Input)  Base Rotation encoder 
      A2 - (Input)  Base Rotation encoder 
      A3 - (Input)  Base Rotation encoder 
      A4 - (Input)  Base Rotation encoder 
      A5 - (Input)  Base Rotation encoder 
      A6 - (Input)  Base Rotation encoder 
      A7 - (Input)  Base Rotation encoder (outside track, high bit)
      A8 - (Input)  Current Sensor, Multiplexor Common 
      D2 - (Output) Current Sensor, Multiplexor Selector S0
      D3 - (Output) Current Sensor, Multiplexor Selector S1
      D4 - (Output) Current Sensor, Multiplexor Selector S2
      D20- (Wire I2C bus) Currently on Wire bus: PCA9685
      D21- (Wire I2C bus)
      D52- (Output) Base Rotation encoder, selector/control even
      D53- (Output) Base Rotation encoder, selector/control odd    
      D70- (Wire1 I2C bus) Currently on Wire1 bus: MPU6050
      D71- (Wire1 I2C bus)

    PCA9685 pin usage (ref. pwmPort)
      Port0 - NC
      Port1 - joint1
      Port2 - joint2
      Port3 - joint3
      Port4 - joint4
      Port5 - joint5
      Port6 - joint6
      Port7 to 15 - NC
      VCC   - 3.3V DC from Arduino
      V+    - 6V 15A DC power to servos (from JST XH mounted on PCA9685) 
      SDA   - Wire 12C bus to Arduino pin 20
      SCL   - Wire I2C bus to Arduino pin 21
      OE    - NC

    Arduino PCA9685 / robot arm interface Shield
      JST XH 2 pin connector - 3.3V power for QTRX-HD-09A
      JST XH 4pin connector - Wire 1 I2C

    Arduino Due 6-Channel Current Sensor Shield
      A8 - (Output)  Current Sensor, Multiplexor Common 
      D2 - (Input) Current Sensor, Multiplexor Selector S0
      D3 - (Input) Current Sensor, Multiplexor Selector S1
      D4 - (Input) Current Sensor, Multiplexor Selector S2
      5V - power from Arduino (**** NOTE - shield is 5V even though base Due voltage is 3.3V. A8 Output signals have been reduced.)

  */

//Libraries & Pre-requisites
  #include <Wire.h>
  #include <Adafruit_PWMServoDriver.h> // Library for PCA9685 servo board
  #include <Adafruit_MPU6050.h> // Library for MPU6050 sensor 
  #include <array>  // Library for Arduino datatype used for pose configuration 
  #include <QTRSensors.h> // Library for QTRX-HD-09A
  using namespace std;
  #ifndef ARDUINO_SAM_DUE
    #warning Sketch is designed for Arduino DUE (SAM3x) board. 
  #endif 

//Compiler constants
  #define RTP_DEBUG true //General debug output to serial monitor. Comment out to turn off.
  #define RTP_INIT_DEBUG true //Initial setup debug output to serial monitor. Comment out to turn off.
  #define RTP_DIAG_DEBUG true //Sets publishDiagnostics() routine to print pose detail periodically. Comment out to turn off.
  //#define RTP_TRACE_DEBUG true //Function trace debug mode printing each function named on entry. Comment out to turn off.
  //#define ROS_IO true.    //comment out to select Serial Monitor IO. define to select ROS IO
  #define OSC_FREQ 26315000 // Calibration for the Oscillator on this specific PCA9685 instance to achieve SERVO_FREQ. Checked on oscilloscope.
  #define SERVO_FREQ 50 // PWM Pulse frequency in Hz 
  #define SET_FREQ_WAIT 10 // Wait time for setPWMFreq function to complete
  #define ROTATION_SPEED_DEGREES 60 // Number of degrees of travel for servoRotationSpeed calculations from the servo datasheet information
  #ifndef STEP_SIZE // Host tests may define a different value before including the sketch
    #define STEP_SIZE 1 // Number of ticks per servo movement step
  #endif
  #define BUF_LENGTH 128  // Buffer for the incoming command. 
  #define NUM_JOINTS 6 // Number of servo joints in the robot arm 
  #define PWM_MAX_TICKS 4095 // Highest tick value accepted by PCA9685 setPWM()
  #define NUM_RECORDED_POSES 1 // Number of poses (i.e., rows) in recordedPose array
  #define PCA9685_ADDRESS 0x40 // I2C of PCA9685
  #define QTRA_SENSOR_COUNT 8 // Number of tracks used in the QTRA refelctive sensor array to read the base rotation encoder wheel.


//Constants
  const int8_t pwmPort [NUM_JOINTS] =            {   1,   2,   3,   4,   5,   6}; //Define PCA9685 port for each joint
  // Define the configuration space of the robot arm.  WARNING: Workspace will be more limited (most commonly by a tabletop)
  // Values are ticks out of 4095 defining the endpoint of the high PWM pulse. Ref. PCA9685 library setPWM() method.
  const int16_t jointMin[NUM_JOINTS] =           {  95, 170,  95,  95,  95, 214};  //WARNING: Min and Max should be symetrical around centre 
  const int16_t jointCentre[NUM_JOINTS] =        { 300, 300, 300, 300, 300, 333};  //expressed as PWM "ticks" out of 4095
  const int16_t jointMax[NUM_JOINTS] =           { 505, 430, 505, 505, 505, 452};
  // Values are degrees of rotation matching the configuration space above.
  const int16_t jointMinDeg[NUM_JOINTS] =        {-150,-112,-150,-150,-150, -87};  //WARNING: Min and Max should be symetrical around centre 
  const int16_t jointCentreDeg[NUM_JOINTS] =     {   0,   0,   0,   0,   0,   0};  //expressed as degrees
  const int16_t jointMaxDeg[NUM_JOINTS] =        { 150, 112, 150, 150, 150,  87};
  // Joint speeds and wait times
  const int16_t servoRotationSpeed[NUM_JOINTS] = { 200,2100, 200, 200, 200, 200}; //For each joint, milliseconds per ROTATION_SPEED_DEGREES of servo travel (including any gearing) from servo datasheet
  const int16_t startWait[NUM_JOINTS] =          { 250,5000, 250, 250, 250, 250}; //Wait time for joint to achieve start position
  const unsigned long diagWait = 15000; //Wait time in milliseconds between publishDiagnostics() 
  // Reflected Binary (Gray) Code to Degrees - Array values (rounded degrees) indexed by 8-bit Gray scale value. This needs to match the specific encoder layout and bit order chosen. See configuration spreadsheet. 
  const int16_t grayCodeToDegreees[256] = {140, 260, 80, 320, 170, 230, 50, 350, 125, 275, 95, 305, 185, 215, 35, 5, 147, 253, 73, 327, 163, 237, 57, 343, 118, 282, 102, 298, 192, 208, 28, 12,
                                           136, 264, 84, 316, 174, 226, 46, 354, 129, 271, 91, 309, 181, 219, 39, 1, 151, 248, 68, 331, 158, 241, 61, 338, 113, 286, 106, 293, 196, 203, 23, 16, 
                                           142, 258, 78, 322, 168, 232, 52, 348, 123, 277, 97, 303, 187, 213, 33, 7, 146, 254, 74, 326, 164, 236, 56, 344, 119, 281, 101, 299, 191, 209, 29, 11, 
                                           135, 265, 85, 315, 175, 225, 45, 355, 130, 270, 90, 310, 180, 220, 40, 0, 153, 247, 67, 333, 157, 243, 63, 337, 112, 288, 108, 292, 198, 202, 22, 18, 
                                           139, 261, 81, 319, 171, 229, 49, 351, 126, 274, 94, 306, 184, 216, 36, 4, 149, 251, 71, 329, 161, 239, 59, 341, 116, 284, 104, 296, 194, 206, 26, 14, 
                                           137, 262, 82, 317, 172, 227, 47, 352, 127, 272, 92, 307, 182, 217, 37, 2, 150, 250, 70, 330, 160, 240, 60, 340, 115, 285, 105, 295, 195, 205, 25, 15, 
                                           143, 257, 77, 323, 167, 233, 53, 347, 122, 278, 98, 302, 188, 212, 32, 8, 144, 255, 75, 324, 165, 234, 54, 345, 120, 279, 99, 300, 189, 210, 30, 9, 
                                           133, 267, 87, 313, 177, 223, 43, 357, 132, 268, 88, 312, 178, 222, 42, 358, 154, 246, 66, 334, 156, 244, 64, 336, 111, 289, 109, 291, 199, 201, 21, 19};


//Enumerations and Types
  enum jointIndex { // more easily reference indices of the configuration matrices by joint number
    joint1,         // n.b., joint index equals joint number -1
    joint2, 
    joint3, 
    joint4, 
    joint5, 
    joint6
  };
  static_assert(joint6 + 1 == NUM_JOINTS, "jointIndex and NUM_JOINTS disagree"); //Compile time check
  enum armStateType : bool { // States in the robot arm state machine
    arm_Idle,         //0
    arm_Moving        //1
  }; 
  enum jointStateType :bool { // States in the per joint state machine
    joint_Idle,         //0
    joint_Moving        //1
  }; 
  enum diagStateType { // States in the diagnostics state machine
    diag_Waiting, 
    diag_Publishing
  }; 

//Variables
  jointStateType jointState[NUM_JOINTS] = {joint_Idle,joint_Idle,joint_Idle,joint_Idle,joint_Idle,joint_Idle}; // Whether each joint is calculated moving or idle.
  armStateType armState = arm_Idle; // If all the joints are idle then the arm is idle, if any is moving then the arm is moving.
  diagStateType diagState = diag_Waiting;
  int16_t nextPose[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; //Queued next position the arm will move to after targetPose is reached
  int16_t targetPose[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; //Position the arm is moving to, composed of 6 joint angles
  int16_t nextStepPose[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; //The next step the arm is moving to on the path to TargetPose. For smoothing / contolling movement path.
  int16_t prevPose[NUM_JOINTS]=  {   0,   0,   0,   0,   0,   0}; //Last position of arm
  unsigned long prevPoseTime; //Time in milliseconds that the arm's prevPose was reached
  float stepWait[NUM_JOINTS]; //Time to wait (milliseconds) for a joint to move one tick (/4095) of rotation. This is calculated from servoRotationSpeed in calcJointStepWait()
  unsigned long prevStepTime[NUM_JOINTS]; //The time the current joint stepped movement started
  unsigned long prevDiagTime; //The last time that diagnostics were published
  unsigned long currentTime; 
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;  
  uint16_t QTRAsensorValues[QTRA_SENSOR_COUNT]; //Raw values read from base rotation encoder
  uint8_t QTRAgrayCode; // Reflected Binary (Gray) Code calculated from sensor raw values
  static bool do_echo = true;
  bool mpu_status_ok = false;
  // Test of Array use for recorded Poses
   array<array<int16_t, NUM_JOINTS>, NUM_RECORDED_POSES> recordedPose = {
    { 300, 300, 300, 300, 300, 333} // Standing Straight up
  };

//Library object instantiation
  Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDRESS, Wire);
  Adafruit_MPU6050 mpu; // on Wire1 ref. mpu.begin()
  Adafruit_Sensor *mpu_temp, *mpu_accel, *mpu_gyro;
  QTRSensors qtr;

void setup() { //--------------------------------------------------------------
  #ifdef ROS_IO
    setupROS();
  #else // Serial Monitor I/O
    setupSerialMonitor();
  #endif
  #ifdef RTP_TRACE_DEBUG
    Serial.println("Debug TRACE ON");
    Serial.println("setup()");
  #endif
  #ifdef RTP_DEBUG
    Serial.println("Debug ON");
  #endif
  setupArduinoDue();
  setupMPU6050();   // Initialise wrist motion detector
  setupQTRA();      // Initialise base rotation encoder
  setupPCA9685();   // Initialise I2C PWM interface to servos
  setupRobotArm();  // Initialise robot arm data structure
  Serial.println();
} 

void setupROS() { // Setup for Robot Operating System (ROS) IO
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupROS()");
  #endif    
}

void setupSerialMonitor() { // Setup for Serial IO
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupSerialMonitor()");
  #endif
  Serial.begin(115200); 
  while (!Serial)
    delay(10); 
  Serial.println(
    "\n+-----------------------------------------------+\r\n"
    "| RTP Gobilda Robot Arm Due PCA9685 Controller  |\r\n"
    "+-----------------------------------------------+\r\n"
    " NOTE: Serial Monitor must be set to CR only for command entry.\r\n"
    " REMEMBER: There is (currently) no positional feedback between the arm joints and the code. The code waits a predicted amount of time for a move to occur."
  );
}

void setupArduinoDue() { // Setup Arduino hardware and related variables
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupArduinoDue()");
  #endif
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);  
  currentTime = millis();
  prevDiagTime = currentTime;
}

void setupMPU6050() { // Setup wrist motion sensor
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupMPU6050()");
  #endif
  mpu_status_ok = mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire1);
  if (!mpu_status_ok) {
    Serial.print("WARNING: MPU6050 I2C Device NOT FOUND at Address: (Wire1 0x");
    Serial.print (MPU6050_I2CADDR_DEFAULT, HEX);
    Serial.println (")");
  } else {
    Serial.print("OK: MPU6050 I2C Device Found at Address: (Wire1 0x");
    Serial.print (MPU6050_I2CADDR_DEFAULT, HEX);
    Serial.println (")");
  }
}

void setupQTRA() { // Setup base absolute rotation encoder
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupQTRA()");
  #endif
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A0, A1, A2, A3, A4, A5, A6, A7}, QTRA_SENSOR_COUNT);
}

void setupPCA9685 () { // Setup I2C PWM servo controller sub-board
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupPCA9685()");
  #endif
  pwm.begin(); 
  pwm.setOscillatorFrequency(OSC_FREQ); 
  pwm.setPWMFreq(SERVO_FREQ);  
  delay(SET_FREQ_WAIT); 
  // Neither pwm.readPrescale nor pwm.getOscillatorFrequency() are a good test of PCA9685 connectivity here. Testing indicates either can return a valid value even when no PCA9685 is attached. 
  // Send a test ping to the PCA9685 address
    Wire.beginTransmission (PCA9685_ADDRESS);
    if (Wire.endTransmission () == 0) {
      Serial.print ("OK: PCA9685 I2C Device Found at Address: (Wire 0x");
      Serial.print (PCA9685_ADDRESS, HEX);
      Serial.println (")");
    } else {
      Serial.print ("WARNING: PCA9685 I2C Device NOT FOUND at Address: (Wire 0x");
      Serial.print (PCA9685_ADDRESS, HEX);
      Serial.println (")");
    }
}

void setupRobotArm() { // Setup robot arm data structure and strike initial pose
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupRobotArm()");
  #endif
  // Check joint config symmetry so that degree <-> tick mapping will work and calculate centre and step wait accurately.
  checkConfigSymmetry();
  //Calculate how long the servo takes in milliseconds to travel one tick (/4095) of rotation
  calcJointStepWait();
  // Move arm to starting pose
  setStartPose(); 
}

void checkConfigSymmetry() { //Check balance of config (max and min travel arcs must be symetrical around centres) so that mapping algorithms work
  #ifdef RTP_TRACE_DEBUG
    Serial.println("checkConfigSymmetry()");
  #endif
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

void calcJointStepWait() { // Calculate how fast each joint moves 
  /* How long does it take each joint to move a distance defined by STEP_SIZE number of PWM ticks (1-4095)?
     Step size is kept variable for future control over smoothing the robot arm movement.
     Once calculated at setup from configuration data each joint has a fixed wait delay for each step along the way from the previous pose to the target pose.
     Each joint's theoretical servo rotation speed is specified as a time to travel an arc of travel expressed in degrees (usually 60 deg see ROTATION_SPEED_DEGREES) defined in the datasheet.   
     The total arc of movement of each servo measured during calibration is used to map from degrees to ticks 

     For each joint:
      the arc of movement (delta) expressed in PWM ticks is jointMax[i]-jointMin[i]
      the arc of movement (deltaDeg) expressed in degrees is jointMaxDeg[i]-jointMinDeg[i]
      time to travel the full arc deltaTime) is deltaDeg/ROTATION_SPEED_DEGREES*servoRotationSpeed
      time to travel one PWM tick is deltaTime/delta
      time to travel STEP_Size is deltaTime/delta*STEP_SIZE
  */
  #ifdef RTP_TRACE_DEBUG
    Serial.println("calcJointStepWait()");
  #endif
  #ifdef RTP_DEBUG
      //Serial.print("stepwait: ");
    #endif
  for (int8_t i = joint1; i <= joint6; i++) { 
    stepWait[i] = (float)(jointMaxDeg[i]-jointMinDeg[i])
                  /(float)ROTATION_SPEED_DEGREES * (float)servoRotationSpeed[i]
                  /(float)(jointMax[i]-jointMin[i]) * STEP_SIZE
                  ;

    #ifdef RTP_DEBUG
      //Serial.print(i+1);
      //Serial.print(" ");
      //Serial.print(stepWait[i]);
      //Serial.println("");
    #endif
  }
}

void setStartPose() { // Set start pose and initialise pose variables
  // Move each joint individually to the vertical initial pose
  // Would prefer to move slowly, but problem is we do not know the starting point, so cant use step technique.
  // NB blocking code. OK in setup().
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setStartPose()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) { // for each joint
    targetPose[i] = jointCentre[i];           // Select the starting pose.
    nextPose[i] = targetPose[i];              // Initialise. Set next pose the same as target pose i.e., no next pose queued.
    nextStepPose[i] = targetPose[i];          // Initialise. Matches the start pose: joint stays idle until commanded, and stepping starts from start pose
    prevPose[i] = targetPose[i];              // Initialise. No earlier pose known; avoids diagnostics reporting 0
    setJoint(i,targetPose[i]);                // Tell the joint to move to the start position
    #ifdef RTP_INIT_DEBUG
         Serial.print("INIT Setting start pose for joint ");
         Serial.print(i);
         Serial.print(" waiting ");
         Serial.print(startWait[i]);
         Serial.println("msec. YOU SHOULD SEE THE JOINT MOVING TO INITIAL POSE");
    #endif
    delay(startWait[i]);                      // Wait for joint to move    NB: This blocking approach is only used during initial setup. 
  }
}

// End of Setup() subroutines

void loop() { //--------------------------------------------------------------
  #ifdef RTP_TRACE_DEBUG
    Serial.println("loop()");
  #endif
  currentTime = millis();
  checkInput();
  updateArmState();
  publishDiagnostics();
} 

void setJoint(int8_t joint, int16_t pulseEnd) { //Output the PWM signal for the selected Joint
  // Set a joint to a rotation using PWM servo signal   
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setJoint()");
  #endif  
  #ifdef RTP_DEBUG
    /*
    Serial.print("setJoint(");
    Serial.print(joint);
    Serial.print(", ");
    Serial.print(pulseEnd);
    Serial.println(")");
    */
  #endif
  if ((joint < joint1) || (joint > NUM_JOINTS-1)) { // Check joint index bounds
    Serial.println("WARNING: setJoint() index bounds");
    return;   // index outside the joint arrays
  }
  int16_t safePulseEnd = pulseEnd;
  if (safePulseEnd < jointMin[joint]) { // Clamp PWM less than minimum allowed for joint
    safePulseEnd = jointMin[joint];
  }
  if (safePulseEnd > jointMax[joint]) { // Clamp PWM more than maximum allowed for joint
    safePulseEnd = jointMax[joint];
  }
  if (safePulseEnd != pulseEnd){ // Warning if either clamp triggered.
    Serial.println("WARNING: setJoint() clamped");
  }
  pwm.setPWM(pwmPort[joint],0,safePulseEnd);
}

void printPose(const char *label, const int16_t pose[6]) { // Print a pose's joint angles (in ticks)
  #ifdef RTP_TRACE_DEBUG
    Serial.println("printPose()");
  #endif
  #ifdef ROS_IO
  #else
    //Serial.print("  ");
    Serial.print(label);
    Serial.print(" ");
    for (int8_t i = joint1; i <= joint6; i++) {
      Serial.print(pose[i]);
      Serial.print(" ");
    }
    Serial.println(" ");
  #endif
  #ifdef RTP_DEBUG
    //Serial.println("end printPose()");
  #endif
}

/* Not currently used, may be useful in the future
void degreesToTicks(int16_t poseDeg[6], int16_t pose[6]) { // Convert a pose in degrees to a pose in ticks/4095
  #ifdef RTP_DEBUG
    Serial.println("degreesToTicks()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) { 
    pose[i] = map (poseDeg[i],jointMinDeg[i],jointMaxDeg[i],jointMin[i],jointMax[i]);
  }
}
void ticksToDegrees(int16_t pose[6], int16_t poseDeg[6]) { Convert a pose in ticks/4095 to degrees
  #ifdef RTP_DEBUG
    Serial.println("ticksToDegrees()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) { 
    poseDeg[i] = map (pose[i],jointMin[i],jointMax[i],jointMinDeg[i],jointMaxDeg[i]);
  }
}
*/

bool poseEqual(int16_t pose1[NUM_JOINTS], int16_t pose2[NUM_JOINTS]) {
  // Compare two poses, return true if they're the same
  #ifdef RTP_TRACE_DEBUG
     Serial.println("poseEqual()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) {
    if (pose1[i] != pose2[i]) {
      #ifdef RTP_DEBUG
        //Serial.print("poseEqual() joint exception: ");
        //Serial.println(i+1);
      #endif
      return false;
    }
  }
  return true;
}

void updateArmState () { //Update the finite state machine for the whole arm
  #ifdef RTP_TRACE_DEBUG
    Serial.println("updateArmState()");
  #endif
  switch (armState) {
    case arm_Idle:
      #ifdef RTP_DEBUG
        //Serial.println("armState: arm_Idle");
      #endif
      if (!poseEqual(nextPose, targetPose)) { //New pose is queued waiting 
        #ifdef RTP_DEBUG
          //Serial.println("newPose");
        #endif
        copy(targetPose, targetPose + NUM_JOINTS, prevPose); // Record most recently completed pose into prevPose
        copy(nextPose, nextPose + NUM_JOINTS, targetPose);   // NextPose unqueued and set as new target 
        armState = arm_Moving;
      }
      //else do nothing, waiting for next pose to arrive
      break;
    case arm_Moving:
      #ifdef RTP_DEBUG
        //Serial.println("armState: armMoving");
      #endif
      for (int8_t i = joint1; i <= joint6; i++) { 
        updateJointState(i);    
      }
      #ifdef RTP_DEBUG
        //Serial.println("combineJointState ");
      #endif
      armState = (armStateType) (           //If all joint states are idle, then arm state becomes idle.
        jointState[joint1] ||
        jointState[joint2] ||
        jointState[joint3] || 
        jointState[joint4] || 
        jointState[joint5] || 
        jointState[joint6]);      
      #ifdef RTP_DEBUG
        //Serial.print("new armState: ");
        //Serial.println(armState);
      #endif
      break;
  }
}

void updateJointState(int8_t joint) { //Update the finite state machine for each joint in the arm
  #ifdef RTP_TRACE_DEBUG
    Serial.println("updateJointState()");
  #endif
  switch (jointState[joint]) {
    case joint_Idle:
      if (nextStepPose[joint] != targetPose[joint]) { // Target not yet reached
        jointState[joint] = joint_Moving;
      }
       break;
    case joint_Moving:
      currentTime=millis();
      //Has the previous step had time to finish moving?
      if (currentTime - prevStepTime[joint] >= stepWait[joint]) {
        //Have we finished stepping to the next target pose?
        if (abs(targetPose[joint] - nextStepPose[joint]) > 0) {  
          prevStepTime[joint]=millis();
          incrementStep(joint);
          setJoint(joint,nextStepPose[joint]);
        } else {
          jointState[joint] = joint_Idle; 
        }
      }  
      break;
  }
}

void incrementStep(int16_t joint) { //Set the next step to move the joint another step along the way to Target pose.
  #ifdef RTP_TRACE_DEBUG
    Serial.println("incrementStep()");
  #endif
  int16_t step = targetPose [joint] - nextStepPose[joint]; // Calculate remaining step distance
  if (step >  STEP_SIZE) step =  STEP_SIZE; // Clamp to +/- STEP_SIZE maximum
  if (step < -STEP_SIZE) step = -STEP_SIZE;
  nextStepPose[joint] += step;
}

void publishDiagnostics() { // Print out useful KPI and diagnostics
  #ifdef RTP_TRACE_DEBUG
    Serial.println("publishDiagnostics()");
  #endif
  switch (diagState) {
    case diag_Waiting:
      if (currentTime - prevDiagTime >= diagWait) {
        diagState = diag_Publishing;
      }
      break;
    case diag_Publishing:
      #ifdef RTP_DIAG_DEBUG
        Serial.print("DIAG time ");
        Serial.println(currentTime);
        printPose("DIAG queued nextPose      ",nextPose);
        printPose("DIAG moving to targetPose ",targetPose);
        printPose("DIAG via nextStepPose     ",nextStepPose);
        printPose("DIAG from prevPose        ",prevPose);   
        Serial.print("DIAG jointState   ");
        for (int8_t i = joint1; i <= joint6; i++) { 
          Serial.print(jointState[i]);
          Serial.print(" ");    
        }
        Serial.println("");
        Serial.print("DIAG armState     ");
        Serial.println(armState);
        printMPU();
        printQTRA();
        Serial.println(" ");
      #endif
      prevDiagTime = millis();
      diagState = diag_Waiting;
      break;
  }
}

void printMPU() { // Print all MPU6050 readings
  #ifdef RTP_TRACE_DEBUG
    Serial.println("printMPU()");
  #endif
  if (mpu_status_ok) {
    //WARNING:  DEBUG_ASSUMPTION If there is insufficient power available at the MPU6050 then these getEvent() calls can fail causing a code hang. 
    //          2024/07/10 purchased a second MPU6050 for testing. Options - test cable length, change I2C bus from 3.3 to 5V, power board from barrel plug not USB
    mpu_temp->getEvent(&temp);
    mpu_accel->getEvent(&accel);
    mpu_gyro->getEvent(&gyro);
    //Temperature  
    Serial.print("MPU  Temp ");
    Serial.print(temp.temperature);
    Serial.println("MPU deg C");
    //Accelerometer
    Serial.print("MPU  Accel X: ");
    Serial.print(accel.acceleration.x);
    Serial.print("MPU \tY: ");
    Serial.print(accel.acceleration.y);
    Serial.print("MPU \tZ: ");
    Serial.print(accel.acceleration.z);
    Serial.println("MPU m/s^2 ");
    //Gyro
    Serial.print("MPU  Gyro X: ");
    Serial.print(gyro.gyro.x);
    Serial.print("MPU \tY: ");
    Serial.print(gyro.gyro.y);
    Serial.print("MPU \tZ: ");
    Serial.print(gyro.gyro.z);
    Serial.println("MPU radians/s ");
    } else {
    Serial.println("MPU data not available");
  }
}

void printQTRA() { // Print all QTRA readings
  #ifdef RTP_TRACE_DEBUG
    Serial.println("printQTRA()");
  #endif
  qtr.read(QTRAsensorValues); // read raw sensor values
  Serial.print("QTRA raw sensor values:\t\t");
  for (uint8_t i = 0; i < QTRA_SENSOR_COUNT; i++) {
    Serial.print(QTRAsensorValues[i]);
    Serial.print('\t');
  }
  Serial.println();
  Serial.print("QTRA interpretted values (lowbit to highbit):\t");
  QTRAgrayCode = 0;
  for (uint8_t i = 0; i < QTRA_SENSOR_COUNT; i++) {
    Serial.print(i);
    Serial.print(":");
    if (QTRAsensorValues[i] <500) {
      Serial.print(0);
    } else {
      Serial.print(1);
      QTRAgrayCode = QTRAgrayCode + (1<<i);
    };
    Serial.print('\t');
  }
  Serial.print("QTRA Gray Code: ");
  Serial.println(QTRAgrayCode);
  Serial.print("QTRA Calculated base rotation in degrees: ");
  Serial.println(grayCodeToDegreees[QTRAgrayCode]);
}

void checkInput() { //Check for command line input
  #ifdef RTP_TRACE_DEBUG
    Serial.println("checkInput()");
  #endif
  /* Process incoming commands. */
  while (Serial.available()) {
    static char buffer[BUF_LENGTH];
    static int length = 0;
    int data = Serial.read();
    if (data == '\b' || data == '\177') {  // BS and DEL
      if (length) {
        length--;
        if (do_echo) Serial.write("\b \b");
      }
    }
    else if (data == '\r') {
      if (do_echo) Serial.write("\r\n");    // output CRLF
      buffer[length] = '\0';
      if (length) exec(buffer);
      length = 0;
    }
    else if (length < BUF_LENGTH - 1) {
      buffer[length++] = data;
      if (do_echo) Serial.write(data);
    }
  }
}

static bool parseLong(const char *text, long lo, long hi, long &value) { 
  // Parse a whole decimal number within lo..hi into value; false if missing, malformed or out of range
  if (text == NULL) return false;                 // field missing (no comma)
  char *end;
  long v = strtol(text, &end, 10);
  if (end == text || *end != '\0') return false;  // empty or not a whole number
  if (v < lo || v > hi) return false;             // out of range; overflow lands here too
  value = v;
  return true;
}

static bool parseJoint(const char *text, jointIndex &joint) { // Joint number as typed (1-6) -> jointIndex; false if not a known joint
  long number;
  if (!parseLong(text, joint1 + 1, NUM_JOINTS, number)) return false;
  joint = jointIndex(number - 1);                 // joint index equals joint number -1
  return true;
}

static bool parseTicks(const char *text, int16_t &ticks) { // PWM ticks as typed (0-4095); false if missing or not a tick value
  long value;
  if (!parseLong(text, 0, PWM_MAX_TICKS, value)) return false;
  ticks = value;
  return true;
}

static void exec(char *cmdline) {/* Execute a command from the command line. */
  #ifdef RTP_TRACE_DEBUG
    Serial.println("exec()");
  #endif
  char *command = strsep(&cmdline, " ");
  if (strcmp(command, "help") == 0) {
    Serial.println(
      "+------------------------------------------+\r\n"
      "| help                                     |\r\n"
      "| ====                                     |\r\n"
      "|                                          |\r\n"
      "| NB. pose and joint changes will be queued|\r\n"
      "| until after the current target pose is   |\r\n"
      "| reached.                                 |\r\n"
      "|                                          |\r\n"
      "| pose <j1>,<j2>,<j3>,<j4>,<j5>,<j6>       |\r\n"
      "|    - set each joint angle in ticks       |\r\n"
      "| joint <joint>,<ticks>                    |\r\n"
      "|    - set one joint angle in ticks        |\r\n"
      "| diagnose                                 |\r\n"
      "|    - force print diagnostics             |\r\n"
      "| [cartesian <x>,<y>,<z>]                  |\r\n"
      "|    - set x,y,z, pose. not yet impl       |\r\n"
      "| echo <value>                             |\r\n"
      "|    - set command echo off (0) or on (1)  |\r\n"
      "+------------------------------------------+\r\n"
    );
  } else if (strcmp(command, "pose") == 0) {                  // Pose ***
    for (int8_t i = joint1; i <= joint6; i++) { 
      int16_t ticks = atoi(strsep(&cmdline, ","));
      setNextJoint(i,ticks);
    }
    #ifdef RTP_DEBUG
      printPose("nextPose  ",nextPose);           
    #endif
  } else if (strcmp(command, "joint") == 0) {                 //Joint ***
    jointIndex joint;
    int16_t ticks;
    if (parseJoint(strsep(&cmdline, ","), joint) && parseTicks(cmdline, ticks)) {
      setNextJoint(joint, ticks);
    } else {
      Serial.println("  ERROR: usage joint <1-6>,<ticks>");
    }
  } else if (strcmp(command, "diagnose") == 0) {              //Diagnose ***
    diagState = diag_Publishing;
    publishDiagnostics();
  } else if (strcmp(command, "cartesian") == 0) {             //Cartesian ***
    //int x = atoi(strsep(&cmdline, ","));
    //int y = atoi(strsep(&cmdline, ","));
    //int z = atoi(cmdline);
    Serial.print("  WARNING: cartesian command not yet implemented.");
  } else if (strcmp(command, "echo") == 0) {                  //Echo ***
    do_echo = atoi(cmdline);
  } else {
    Serial.print("Error: Unknown command: ");
    Serial.println(command);
  }
}

void setNextJoint (int16_t joint, int16_t ticks) { // Update a single joint to the next pose queued
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setNextJoint()");
  #endif
  if ((joint < joint1) || (joint > joint6)) {                    // Reject an index outside the joint arrays
    Serial.print("  ERROR: Unknown joint. Joint");
    Serial.print(joint+1);
    Serial.print(", ");
    Serial.println(ticks);
    return;
  }
  if ((ticks <= jointMax[joint]) && (ticks >=jointMin[joint])) {
    nextPose[joint] = ticks;
  } else {
    Serial.print("  ERROR: Joint setting out of bounds. Joint");
    Serial.print(joint+1);
    Serial.print(", ");
    Serial.println(ticks);
  }
}