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
      2000 Series Dual Mode Servo (25-2, Torque) 2000-0025-0002 (https://www.gobilda.com/2000-series-dual-mode-servo-25-2-torque/)
      Gobilda 9:1 Servo Gearbox 3206-0002-0009 (https://www.gobilda.com/3206-series-servo-gearbox-9-1-ratio-hitec-hs-788hb-servo/)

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
      MPU6050 wrist motion detector (https://core-electronics.com.au/mpu-6050-module-3-axis-gyroscope-acce-lerometer.html)
      PCA9685 I2C servo driver board (https://www.adafruit.com/product/815)
      ACS712 current sensors (multiplexed through a 74HC4051) (https://github.com/RowanP4069/Arduino_Due_6-channel_Servo_Current_Sensor_Shield/)

      Arduino Due Pin Usage
        A8 - (Input)  Current Sensor, Multiplexor Common
        D2 - (Output) Current Sensor, Multiplexor Selector S0
        D3 - (Output) Current Sensor, Multiplexor Selector S1
        D4 - (Output) Current Sensor, Multiplexor Selector S2
        D9 - (Output) Alarm Buzzer  
        D20- (Wire I2C bus) Currently on Wire bus: PCA9685
        D21- (Wire I2C bus)
        D50- (Input)  Parked switch, LOW = parked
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
        Port7  to 11 - NC
        Port12 to 15 - power (see below)
        VCC   - 3.3V DC from Arduino
        V+    - 6V 15A DC power to servos 
              Note Dec 2026 - JST XH mounted on PCA9685 proved unable to deliver sufficient current under servo load, changed to four-pin connector straight to port 12-15 power rails.
        SDA   - Wire I2C bus to Arduino pin 20
        SCL   - Wire I2C bus to Arduino pin 21
        OE    - NC

      Arduino PCA9685 / robot arm interface development Shield
        JST XH 2 pin connector - 3.3V power - NC
        JST XH 4pin connector - Wire 1 I2C

      Arduino Due 6-Channel Current Sensor Shield 
        Shield JP[1-6]+           Servo connector, power supply / MCU side
        Shield JP[1-6]-           Servo connector, servo side
        Due A8 (input)            to 74HC4051 Common (Z) (level shifted)
        Due D2 (output)           to 74HC4051 (S0 / A) selector
        Due D3 (output)           to 74HC4051 (S1 / B) selector
        Due D4 (output)           to 74HC4051 (S2 / C) selector
        Due 5V                    to 74HC4051 Vcc
        Due 5V                    to ACS712 Vcc
        ACS712 VIout (1 through 6)  to 74HC4051 (Y1 through Y6)
        **** NOTE - shield is 5V even though base Due voltage is 3.3V. A8 Output signals have been reduced.)
  */
//Libraries & Pre-requisites
  #include <Wire.h>
  #include <Adafruit_PWMServoDriver.h> // Library for PCA9685 servo board
  #include <Adafruit_MPU6050.h> // Library for MPU6050 sensor 
  #include <array>  // Library for Arduino datatype used for pose configuration 
  using namespace std;
  #ifndef ARDUINO_SAM_DUE
    #warning Sketch is designed for Arduino DUE (SAM3x) board. 
  #endif 

//Compiler constants
  // Version Note: Serial.println() DEBUG code DEPRECATED in favour of arduino debugger and black magic probe.
    //#define RTP_DEBUG true //General debug output to serial monitor. Comment out to turn off.
    //#define RTP_INIT_DEBUG true //Initial setup debug output to serial monitor. Comment out to turn off.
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
  #define WAYPOINT_MS 50 // Delay in milliseconds between each step in the park route  ****** ToDo: Review name
  #define BUF_LENGTH 128  // Buffer for the incoming command. 
  #define NUM_JOINTS 6 // Number of servo joints in the robot arm 
  #define PWM_MAX_TICKS 4095 // Highest tick value accepted by PCA9685 setPWM()
  #define PWM_FULL_OFF  4096 // PCA9685 setPWM() value 4096 = STOP / no PWM signal
  #define NUM_RECORDED_POSES 6 // Number of poses (i.e., rows) in recordedPose array
  #define PCA9685_ADDRESS 0x40 // I2C of PCA9685
  #define PARK_PIN 50 // Arduino pin number for park sensor switch.
  #define PARKED LOW  // Park pin reads LOW in parked state
  #define CUR_READ_NUM_SAMPLES 10   // number of samples to average out ADC noise
  #define CUR_READ_NUM_ZERO_SAMPLES 20 // number of zero baseline samples (each sample ~1 ms, 20 aims to span a 50Hz mains power cycle)
  #define BUZZER_PIN 9 // Arduino pin driving the alarm buzzer transistor. Must be a hardware PWM pin (6 to 9)
  #define BUZZER_FREQ 2048 // Buzzer resonant frequency in Hz
  #define BUZZER_DUTY 128 // PWM duty out of 255. 128 = half, a square wave
  #define ALARM_BEEP_MS 250 // Length of each beep, and of the pause between beeps

//Constants
  // Joint related constants                     v  J1   J2   J3   J4   J5   J6 v
    const int8_t pwmPort [NUM_JOINTS] =            {   1,   2,   3,   4,   5,   6}; //Define PCA9685 port for each joint
    // Define the configuration space of the robot arm.  WARNING: Workspace will be more limited (most commonly by a tabletop)
    // Values are ticks out of 4095 defining the endpoint of the high PWM pulse. Ref. PCA9685 library setPWM() method.
    const int16_t jointMin[NUM_JOINTS] =           { 103, 178, 103, 103, 103, 214};  // 
    const int16_t jointCentre[NUM_JOINTS] =        { 308, 301, 309, 317, 308, 333};  // all expressed as PWM "ticks" out of 4095
    const int16_t jointMax[NUM_JOINTS] =           { 513, 438, 513, 513, 513, 452};  // 
   // Servo direction of rotation per joint. 
    const int8_t jointDirection[NUM_JOINTS] =      {  -1,   1,   1,  -1,  -1,   1};  // +1 = joint angle (signs as in docs/kinematics.md) increases with ticks; -1 = decreases.  
    // Joint speeds and wait times
    const int16_t servoRotationSpeed[NUM_JOINTS] = { 200,2100, 200, 200, 200, 200}; //For each joint, milliseconds per ROTATION_SPEED_DEGREES of servo travel (including any gearing) from servo datasheet
    // Degrees of rotation per tick per joint. Calculated from the earlier min/max arcs (degrees / ticks), not measured.
      //                                                 J1      J2      J3      J4      J5      J6
      const float degPerTick[NUM_JOINTS] =           { 0.7317, 0.8615, 0.7317, 0.7317, 0.7317, 0.7311}; // degrees of rotation for each PWM "tick" out of 4095.
  const unsigned long diagWait = 15000; //Wait time in milliseconds between publishDiagnostics() 
  // Recorded Poses degrees of rotation +/- from centre
    const array<array<float, NUM_JOINTS>, NUM_RECORDED_POSES> recordedPose = {{
      // J1   J2   J3   J4   J5   J6
      {   0,   0,   0,   0,   0,   0},   // 0 vertical 
      {   0,  73,  95,  11,  90,  87},   // 1 parked (faceplant into holster/bucket)
      {   0,  45,  95,  11,  90,  87},   // 2 park step - near parked
      {   0,  30,  95,  11,  90,   0},   // 3 park step
      {   0,   0,  95,  70,  90,   0},   // 4 park step
      {   0,   0,   0, 100,  90,   0}    // 5 park step - near vertical 
    }};
  //Recorded Poses converted from degrees to ticks
    int16_t recordedPoseTicks[NUM_RECORDED_POSES][NUM_JOINTS]; // recordedPose converted to ticks, filled in setupRobotArm()
  // Waypoint and Trajectory structures and constants - the layers enable variable length Trajectories
    struct Waypoint {   // One stop on a trajectory: a pose and the speed at which to go there
      uint8_t pose;      // index into recordedPose
      uint16_t stepMs;   // ms per tick on the way TO this pose; higher = slower
    };
    struct Trajectory {       // Trajectory is a variable length list of Waypoints and define a sequence of posed movements.
      const Waypoint *points; //pointer to the first waypoint
      uint8_t count;          //number of waypoints in the list
    };
    const Waypoint startPoints[] = { // List of waypoints between parked (i.e., recordedPose[1]) and vertical (i.e., recordedPose[0])
      {1,WAYPOINT_MS}, 
      {2,WAYPOINT_MS},
      {3,WAYPOINT_MS},
      {4,WAYPOINT_MS}, 
      {5,WAYPOINT_MS},
      {0,WAYPOINT_MS} 
    }; 
    const Waypoint parkPoints[]  = { // List of waypoints between vertical (i.e., recordedPose[0]) and parked (i.e., recordedPose[1])
      {0,WAYPOINT_MS},
      {5,WAYPOINT_MS},
      {4,WAYPOINT_MS},
      {3,WAYPOINT_MS},
      {2,WAYPOINT_MS},
      {1,WAYPOINT_MS} }; 
    const Trajectory startTrajectory = { startPoints, sizeof(startPoints) / sizeof(startPoints[0]) }; //Start trajectory: from parked to vertical 
    const Trajectory parkTrajectory  = { parkPoints,  sizeof(parkPoints)  / sizeof(parkPoints[0]) };  //Park trajectory: from vertical to park.  
  // Current sensor shield constants
    const uint8_t cur_readMuxSelectPins[3] = { 2, 3, 4 };   // lists Arduino digital pins connected to 74HC4051 selector pins S0 to S2; joint n is on channel n
    const uint8_t cur_readPin = A8;                         // the Arduino pin on which current sensor output is read (A8 defined per board by variant.h)
    const float cur_readVoltsPerCount = 3.3 / 4096.0 * (2400.0 + 4700.0) / 4700.0;  // due ref voltage by 12 bit ADC throuigh 2k4 / 4k7 divider
    const float cur_readVoltsPerAmp = 0.185;                // ACS712 sensitivity in V/A   
    const float overloadAmps = 1.8;                         // Clamp setting. n.b., Anticipated servo stall current ~2.5 A at 6 V
    const unsigned long overload_MS = 500;                  // For this long = overload  ****ToDo - reword comment
    const int16_t backOffTicks = 12;                        // The moving joint goes back this far after an overload
  

//Enumerations and Types
  enum jointIndex { // more easily reference indices of the configuration matrices by joint number
    joint1,         // n.b., jointIndex equals joint number -1
    joint2, 
    joint3, 
    joint4, 
    joint5, 
    joint6
  };
  static_assert(joint6 == NUM_JOINTS - 1, "Error: jointIndex and NUM_JOINTS disagree"); //Compile time check
  enum poseIndex { // more easily reference indices of the configuration matrices by pose name
    vertical,         // n.b., joint index equals joint number -1
    parked, 
    parkStep2, 
    parkStep3, 
    parkStep4, 
    parkStep5
  };
  static_assert(parkStep5 == NUM_RECORDED_POSES - 1, "Error: poseIndex and NUM_RECORDED_POSES disagree"); //Compile time check
  enum armStateType : uint8_t { // States in the robot arm state machine
    arm_Idle,         //0     NB. do not reorder, must match joint_Idle
    arm_Moving,       //1     NB. do not reorder, must match joint_Moving
    arm_Error,        //2     NB. do not reorder, must match joint_Error
    arm_Parked        //3
  }; 
  enum errorType : uint8_t {
  arm_error_None,                        //0
  joint_error_CurrentOverload,           //1
  arm_error_ParkPoseButNoSensor,         //2
  arm_error_UnknownPosition,             //3
  arm_error_UnparkingFail,               //4
  arm_error_NotParkedAtSetup,            //5
  arm_error_PCA9685notFound,             //6
  arm_error_MPU6050notFound,             //7 
  arm_error_calibrateACS712whenNotParked //8
  };
  enum jointStateType :uint8_t  { // States in the per joint state machines. Joint states aggregate into arm states in updateArmState()
    joint_Idle,         //0      NB. do not reorder, must match arm_Idle
    joint_Moving,       //1      NB. do not reorder, must match arm_Moving
    joint_Error         //2      NB. do not reorder, must match arm_Error
  }; 
  enum diagStateType { // States in the diagnostics state machine
    diag_Waiting, 
    diag_Publishing
  }; 
  enum alarmStateType : uint8_t { // States in the alarm state machine
    alarm_Off,        //0
    alarm_Beep,       //1
    alarm_Pause       //2
  };
//Variables
  jointStateType jointState[NUM_JOINTS] = {joint_Idle,joint_Idle,joint_Idle,joint_Idle,joint_Idle,joint_Idle}; // each joint state: idle, moving, or error.
  armStateType armState = arm_Idle; // arm state: idle, moving, parked, or error. 
  errorType armError = arm_error_None; // why the arm is in arm_Error
  bool errorHandled = false; // true once handleErrors() has dealt with armError
  diagStateType diagState = diag_Waiting; // diagnostics state: waiting; or published
  int16_t nextPose[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; //Queued next position (in ticks) the arm will move to after targetPose is reached
  int16_t targetPose[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; //Position the arm is moving to (in ticks), composed of 6 joint angles
  int16_t nextStepPose[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; //The next step the arm is moving to on the path to TargetPose (in ticks). For smoothing / controlling movement path.
  int16_t prevPose[NUM_JOINTS]=  {   0,   0,   0,   0,   0,   0}; //Last position of arm (in ticks)
  unsigned long prevPoseTime; //Time in milliseconds that the arm's prevPose was reached
  float stepWait[NUM_JOINTS]; //Time to wait (milliseconds) for a joint to move one tick (/4095) of rotation. This is calculated from servoRotationSpeed in calcJointStepWait()
  unsigned long prevStepTime[NUM_JOINTS]; //The time the current joint stepped movement started
  unsigned long prevDiagTime; //The last time that diagnostics were published
  unsigned long currentTime; 
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;  
  static bool do_echo = true;
  bool mpu_status_ok = false;
  uint8_t waypointIndex = 0;
  const Trajectory *activeTrajectory = nullptr; // The Trajectory now running, nullptr = none. The pointer changes; the trajectories it points to are const
  float cur_readZero[NUM_JOINTS]= {   0,   0,   0,   0,   0,   0};                // Baseline zero reading per joint. Current sensor output with no servo current
  float cur_readAmps[NUM_JOINTS]= {   0,   0,   0,   0,   0,   0};                // Last current reading per joint
  float cur_readPeakAmps[NUM_JOINTS] = {   0,   0,   0,   0,   0,   0};           // Peak Amps reading for each joint for entire uptime 
  unsigned long cur_readOverSince[NUM_JOINTS] =  {   0,   0,   0,   0,   0,   0}; // Time in milliseconds when each joint exceeded OVERLOAD_AMPS; 0 = it is under
  alarmStateType alarmState = alarm_Off; // alarm state: off, beeping, or pausing between beeps
  unsigned long prevAlarmTime; //The time the current beep or pause started
//Library object instantiation
  Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDRESS, Wire);
  Adafruit_MPU6050 mpu; // on Wire1 ref. mpu.begin()
  Adafruit_Sensor *mpu_temp, *mpu_accel, *mpu_gyro;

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
  setupArduinoDue();     // Initialise base MCU hardware
  setupPCA9685();        // Initialise I2C PWM interface to servos.
  if (armState != arm_Error) setupRobotArm();       // Initialise robot arm data structure, and if parked set servos to off.
  if (armState != arm_Error) setupCurrentSensors(); // Setup and calibrate current sensor shield, requires all servos off.
  if (armState != arm_Error) setupMPU6050();        // Initialise wrist motion detector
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
    " REMEMBER: There is currently no positional feedback between the arm joints and the code. The code waits a predicted amount of time for a move to occur."
  );
}

void setupArduinoDue() { // Setup Arduino hardware and related variables
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW); 
  pinMode(PARK_PIN,INPUT_PULLUP); 
  analogWrite(BUZZER_PIN, 0); // Alarm buzzer silent. This also starts the PWM hardware
  PWMC_ConfigureClocks(BUZZER_FREQ * PWM_MAX_DUTY_CYCLE, 0, VARIANT_MCK); // Change PWM from the default 1 kHz
  currentTime = millis();
  prevDiagTime = currentTime;
}

void setupMPU6050() { // Setup motion sensor
  mpu_status_ok = mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire1);
  if (!mpu_status_ok) {
    Serial.print("Error: MPU6050 I2C Device NOT FOUND at Address: (Wire1 0x");
    Serial.print (MPU6050_I2CADDR_DEFAULT, HEX);
    Serial.println (")");
    armState = arm_Error; 
    armError = arm_error_MPU6050notFound;
  } else {
    mpu_temp  = mpu.getTemperatureSensor(); // Initialise sensor variables
    mpu_accel = mpu.getAccelerometerSensor();
    mpu_gyro  = mpu.getGyroSensor();
    Serial.print("OK: MPU6050 I2C Device Found at Address: (Wire1 0x");
    Serial.print (MPU6050_I2CADDR_DEFAULT, HEX);
    Serial.println (")");
  }
}

void setupPCA9685 () { // Setup I2C PWM servo controller sub-board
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
      Serial.print ("Error: PCA9685 I2C Device NOT FOUND at Address: (Wire 0x");
      Serial.print (PCA9685_ADDRESS, HEX);
      Serial.println (")");
      armState = arm_Error; 
      armError = arm_error_PCA9685notFound;
    }
  allServosOff();
}

void setupCurrentSensors() { // Set up joint current sensor shield
  if (armState != arm_Parked) { // Zero baseline needs servo outputs off, which is only certain when parked
    armState = arm_Error;
    armError = arm_error_calibrateACS712whenNotParked;
    return;
  }
  analogReadResolution(12); // 12 bit ADC (analogue digital conversion) rather than default 10
  for (uint8_t i = 0; i < 3; i++) pinMode(cur_readMuxSelectPins[i], OUTPUT); //initialise mux selector pins as output
  setupZeroAmpsBaseline(); // Set each joint's zero baseline reading.
  for (uint8_t j = joint1; j < NUM_JOINTS; j++) { // Initilise each joint's peak Amps and time since last overload.
    cur_readPeakAmps[j] = 0;
    cur_readOverSince[j] = 0;
  }
}

void setupZeroAmpsBaseline() { //Take a baseline measurement of each joints zero amp reading. 
  // Assert: Servo outputs must be off
  for (uint8_t j = joint1; j < NUM_JOINTS; j++) {
    float v = 0;
    for (int i = 0; i < CUR_READ_NUM_ZERO_SAMPLES; i++) { v += readCurrentSensorRaw(j); delay(1); }
    cur_readZero[j] = v / CUR_READ_NUM_ZERO_SAMPLES; //The raw (i.e., pin voltage) zero reading for the joint
  }
}

void setupRobotArm() { // Setup robot arm data structure
  //Convert recordedPoses from degrees to ticks
  for (int8_t p = 0; p < NUM_RECORDED_POSES; p++) {
    for (int8_t i = joint1; i < NUM_JOINTS; i++) {
      recordedPoseTicks[p][i] = jointDegreesToTicks(i, recordedPose[p][i]);
    }
  }
  //Calculate how long the servo takes in milliseconds to travel one tick (/4095) of rotation
  calcJointStepWait();
  // Assert: arm is in park state at startup.  
  if (digitalRead(PARK_PIN) != PARKED) { //Park sensor is not closed, arm is not parked 
    armState = arm_Error; 
    armError = arm_error_NotParkedAtSetup;
  } else {
    armState = arm_Parked;
    copy(recordedPoseTicks[parked], recordedPoseTicks[parked] + NUM_JOINTS, prevPose);
    copy(recordedPoseTicks[parked], recordedPoseTicks[parked] + NUM_JOINTS, targetPose);
    copy(recordedPoseTicks[parked], recordedPoseTicks[parked] + NUM_JOINTS, nextPose);
    copy(recordedPoseTicks[parked], recordedPoseTicks[parked] + NUM_JOINTS, nextStepPose);    
    allServosOff();  
  }
}

void calcJointStepWait() { // Calculate how fast each joint moves 
  /* How long does it take each joint to move a distance defined by STEP_SIZE number of PWM ticks (1-4095)?
     Step size is kept variable for future control over smoothing the robot arm movement.
     Once calculated at setup from configuration data each joint has a fixed wait delay for each step along the way from the previous pose to the target pose.
     Each joint's theoretical servo rotation speed is specified as a time to travel an arc of travel expressed in degrees (usually 60 deg see ROTATION_SPEED_DEGREES) defined in the datasheet.   
  */
  #ifdef RTP_TRACE_DEBUG
    Serial.println("calcJointStepWait()");
  #endif
  #ifdef RTP_DEBUG
      //Serial.print("stepwait: ");
    #endif
  for (int8_t i = joint1; i < NUM_JOINTS; i++) { 
    stepWait[i] = degPerTick[i] / (float) ROTATION_SPEED_DEGREES * (float) servoRotationSpeed[i] * (float) STEP_SIZE;

    #ifdef RTP_DEBUG
      //Serial.print(i+1);
      //Serial.print(" ");
      //Serial.print(stepWait[i]);
      //Serial.println("");
    #endif
  }
}

void loop() { //--------------------------------------------------------------
  #ifdef RTP_TRACE_DEBUG
    Serial.println("loop()");
  #endif
  currentTime = millis();
  checkInput();
  updateArmState();
  updateAlarm();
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
  if ((joint < joint1) || (joint >= NUM_JOINTS)) { // Check joint index bounds
    //ToDo set up errorType for this error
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

void allServosOff() {
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    pwm.setPWM(pwmPort[i], 0, PWM_FULL_OFF);
  }
}

void printPose(const char *label, const int16_t pose[6]) { // Print a pose's joint angles (in ticks)
  #ifdef ROS_IO
  #else
    //Serial.print("  ");
    Serial.print(label);
    Serial.print(" ");
    for (int8_t i = joint1; i < NUM_JOINTS; i++) {
      Serial.print(pose[i]);
      Serial.print(" ");
    }
    Serial.println(" ");
  #endif
  #ifdef RTP_DEBUG
    //Serial.println("end printPose()");
  #endif
}

long jointDegreesToTicks(int8_t joint, float degrees) { // Convert one joint's angle to ticks, rounded to nearest. Not range checked.
  return jointCentre[joint] + lround(jointDirection[joint] * degrees / degPerTick[joint]);
}

float jointTicksToDegrees(int8_t joint, int16_t ticks) { // Convert one joint's ticks to an angle in degrees from the zero pose
  return jointDirection[joint] * (ticks - jointCentre[joint]) * degPerTick[joint];
}

bool jointInRange(int8_t joint, long ticks) { // True if ticks is within the joint's limits
  return (ticks >= jointMin[joint]) && (ticks <= jointMax[joint]);
}

void degreesToTicks(const float poseDeg[NUM_JOINTS], long ticks[NUM_JOINTS]) { // Convert a pose in degrees to ticks.
  #ifdef RTP_TRACE_DEBUG
    Serial.println("degreesToTicks()");
  #endif
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    ticks[i] = jointDegreesToTicks(i, poseDeg[i]);
  }
}

void ticksToDegrees(const int16_t pose[NUM_JOINTS], float poseDeg[NUM_JOINTS]) { // Convert a pose in ticks to degrees
  #ifdef RTP_TRACE_DEBUG
    Serial.println("ticksToDegrees()");
  #endif
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    poseDeg[i] = jointTicksToDegrees(i, pose[i]);
  }
}

bool poseEqual(int16_t pose1[NUM_JOINTS], int16_t pose2[NUM_JOINTS]) {
  // Compare two poses, return true if they're the same
  #ifdef RTP_TRACE_DEBUG
     Serial.println("poseEqual()");
  #endif
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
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
  switch (armState) {
    case arm_Idle:                               // ******************************arm_Idle
      checkForMoveErrors(); // A joint can also stall while holding a pose, or can arrive in arm_Idle quicker than the stall could be detected in arm_Moving
      if (armState == arm_Error) break;
      if (activeTrajectory != nullptr) { // There is a trajectory in progress
        if (poseEqual(targetPose, recordedPoseTicks[activeTrajectory->points[waypointIndex].pose])) {
          if (activeTrajectory == &startTrajectory && activeTrajectory->points[waypointIndex].pose == parkStep2 && digitalRead(PARK_PIN) == PARKED) { // Shoulder should have lifted the arm off the park sensor by now
            armState = arm_Error;
            armError = arm_error_UnparkingFail;
            break;
          }
          waypointIndex++; // Arrived at the current waypoint, move on to the next
        }
        if (waypointIndex < activeTrajectory->count) { // Not complete, queue the waypoint's pose
          copy(recordedPoseTicks[activeTrajectory->points[waypointIndex].pose], recordedPoseTicks[activeTrajectory->points[waypointIndex].pose] + NUM_JOINTS, nextPose);
        } else { // Trajectory complete
          activeTrajectory = nullptr;
          waypointIndex = 0;
          break;
        }
      } else if (poseEqual(targetPose, recordedPoseTicks[parked])) { //In park pose (and no start trajectory loaded to leave park)
        if (digitalRead(PARK_PIN) == PARKED) { //Park sensor is closed.    ToDo: debounce 
          allServosOff();
          armState = arm_Parked;
        } else {
          armState = arm_Error; // Pose is parked, but park sensor not closed.
          armError = arm_error_ParkPoseButNoSensor;
        }
        break;
      }
      if (!poseEqual(nextPose, targetPose)) { //New pose is queued waiting 
        copy(targetPose, targetPose + NUM_JOINTS, prevPose); // Record most recently completed pose into prevPose
        copy(nextPose, nextPose + NUM_JOINTS, targetPose);   // NextPose unqueued and set as new target 
        armState = arm_Moving;
      }
      break;
    case arm_Moving: {                            // ******************************arm_Moving
      checkForMoveErrors();
      for (int8_t i = joint1; i < NUM_JOINTS; i++) { 
        updateJointState(i);    
      }
      uint8_t highest = joint_Idle;
      for (int8_t i = joint1; i < NUM_JOINTS; i++) { // Aggregate joint states into arm state. 
        highest = max(highest, (uint8_t) jointState[i]); // idle < moving < error
      }
      armState = (armStateType) highest;     
      break;
    } // Note - above case (only) is in braces to constrain scope of local variable within switch statement.
    case arm_Parked:                             // ******************************arm_Parked
      //Do nothing, wait for start command
      break;
    case arm_Error:                              // ******************************arm_Error
      handleErrors();
      break;
  }
}

void checkForMoveErrors() {
  for (int8_t i = joint1; i < NUM_JOINTS; i++) { // Check for servo overloads
    cur_readAmps[i] = readCurrentSensor(i);
        if (cur_readAmps[i] > overloadAmps) { //Potential current overload
      if (cur_readOverSince[i] == 0)  { //Start recording an overload, monitor for overload_MS to filter out transient spikes
        cur_readOverSince[i]=millis();
      } else { // This joint is already monitoring an overload.
        if (millis()-cur_readOverSince[i] > overload_MS) {  // Overload has sustained for longer than the overload_MS threshold duration 
          jointState[i] = joint_Error;   
          armState = arm_Error;
          armError = joint_error_CurrentOverload;
        }
      }
    } else { // Current is within limits
      cur_readOverSince[i]= 0; // Clear any previous overload
    };  
    cur_readPeakAmps[i] = max(cur_readPeakAmps[i], cur_readAmps[i]);   //Update peak current reading for joint if this reading is higher    
  }
}

void handleErrors() { 
  if (errorHandled) return; // Already stopped and off. Only manual intervention, park and reboot clears it
  switch (armError) {
    case joint_error_CurrentOverload: 
      for (int8_t i = joint1; i < NUM_JOINTS; i++) { // Report each overloaded joint
        if (jointState[i] == joint_Error) {
          Serial.print("  Overload on joint ");
          Serial.print(i+1);
          Serial.print(" at (commanded) degrees ");
          Serial.print(jointTicksToDegrees(i, nextStepPose[i]));
          Serial.print(", amps ");
          Serial.println(cur_readAmps[i]);
        }
      }
      //ToDo: back off joint, then returnToPark(). If park is achieved return to the OK state instead of stopping
      stopArm();
      break;
    case arm_error_UnparkingFail:
      Serial.println("  Unparking failed: park sensor still on after the first move. Check the servo supply and shoulder.");
      stopArm();
      break;
    case arm_error_UnknownPosition:
      Serial.println("  Arm position unknown.");
      stopArm();
      break;
    case arm_error_ParkPoseButNoSensor:
      Serial.println("  Arm is in park pose but the park sensor is off.");
      break;
    case arm_error_NotParkedAtSetup:
      Serial.println("  Arm was not parked at start-up (park sensor off).");
      break;
    case arm_error_PCA9685notFound:
      Serial.println("  PCA9685 servo controller not found.");
      break;
    case arm_error_MPU6050notFound:
      Serial.println("  MPU6050 motion sensor not found.");
      break;
    case arm_error_calibrateACS712whenNotParked:
      Serial.println("  Current sensors not calibrated: arm was not parked.");
      break;
    default: // Should not happen: an error with no case above
      Serial.print("  Unexpected error number ");
      Serial.println(armError);
      break;
  }
  allServosOff();
  Serial.println("  Servos off. Check the arm, park it by hand and reboot.");
  errorHandled = true;
}

void stopArm() { // Stop any movement, clear all queued poses and trajectories, sound the alarm
  copy(nextStepPose, nextStepPose + NUM_JOINTS, targetPose); // The last step sent becomes the target, so no steps remain
  copy(nextStepPose, nextStepPose + NUM_JOINTS, nextPose);   // No next pose queued
  activeTrajectory = nullptr;
  waypointIndex = 0;
  startAlarm(); // Sound audible alarm
}

void startArmInPark() { //Start servos in park pose 
  //Assert: armState = arm_Parked (checked outside this routine)
  for (int8_t i = joint1; i < NUM_JOINTS; i++) { // Switch on every servo at the park pose, one at a time
    setJoint(i, recordedPoseTicks[parked][i]);
    delay(250); // Blocking code acceptable while parked.
  }
}

float jointStepWaitNow(int8_t joint) { // Time to wait (milliseconds) between steps for this joint, for the move in progress
  if (activeTrajectory != nullptr) { // Trajectory in progress: the current waypoint sets the speed
    return activeTrajectory->points[waypointIndex].stepMs * STEP_SIZE;
  }
  return stepWait[joint]; // Otherwise the joint's normal speed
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
      if (currentTime - prevStepTime[joint] >= jointStepWaitNow(joint)) {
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
  // ToDo (future) move away from serial print diagnostics and telemetry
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
        for (int8_t i = joint1; i < NUM_JOINTS; i++) { 
          Serial.print(jointState[i]);
          Serial.print(" ");    
        }
        Serial.println("");
        Serial.print("DIAG armState     ");
        Serial.println(armState);
        printMPU();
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
      if (length) serialCommandLine(buffer);
      length = 0;
    }
    else if (length < BUF_LENGTH - 1) {
      buffer[length++] = data;
      if (do_echo) Serial.write(data);
    }
  }
}

static bool parseLong(const char *text, long lo, long hi, long &value) { // Helper for parseJoint, parseTicks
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

static void serialCommandLine(char *cmdline) { // Execute a command from the command line. 
  //Todo Add "park" command, using trajectory, implies move to vertical first
  //Todo add "recordedTrajectory <n>" command
  //Todo add "recordedPose <n>" command
  //Todo add "stop" command. hold current position and clear queueud poses or trajectories
  //Todo add "mute" command to silence the alarm.
  //Todo (later) add "cartesian" command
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
      "| start                                    |\r\n"
      "|    - unpark the arm and move to vertical |\r\n"
      "| pose <j1>,<j2>,<j3>,<j4>,<j5>,<j6>       |\r\n"
      "|    - set each joint angle in ticks       |\r\n"
      "| joint <joint>,<ticks>                    |\r\n"
      "|    - set one joint angle in ticks        |\r\n"
      "| diagnose                                 |\r\n"
      "|    - print diagnostics                   |\r\n"
      "| [cartesian <x>,<y>,<z>]                  |\r\n"
      "|    - set x,y,z, pose. not yet impl       |\r\n"
      "| echo <value>                             |\r\n"
      "|    - set command echo off (0) or on (1)  |\r\n"
      "+------------------------------------------+\r\n"
    );
  } else if (strcmp(command, "start") == 0) {                 // Start ***
    if (armState == arm_Parked && digitalRead(PARK_PIN) == PARKED) {
      activeTrajectory = &startTrajectory; // Point at the start trajectory
      waypointIndex = 0;                   // Begin at its first waypoint;
      startArmInPark();
      armState = arm_Idle;
    } else {
      Serial.print("  WARNING: start command ignored. not in parked armState.");
    }
  } else if (strcmp(command, "pose") == 0) {                  // Pose ***
    if (!readyToQueueMove()) return;
    for (int8_t i = joint1; i < NUM_JOINTS; i++) { 
      int16_t ticks = atoi(strsep(&cmdline, ","));
      setNextJoint(i,ticks);
    }
  } else if (strcmp(command, "joint") == 0) {                 //Joint ***
    if (!readyToQueueMove()) return;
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

bool readyToQueueMove() { // True if a typed pose or joint command can be queued now. Prints the reason if not
  if (armState == arm_Parked) {
    Serial.println("  WARNING: command ignored. Arm is parked, use start first.");
  } else if (armState == arm_Error) {
    Serial.println("  WARNING: command ignored. Arm is in error, park it by hand and reboot.");
  } else if (activeTrajectory != nullptr) {
    Serial.println("  WARNING: command ignored. Wait for the trajectory to finish.");
  } else {
    return true;
  }
  return false;
}

void setNextJoint (int16_t joint, int16_t ticks) { // Update a single joint to the next pose queued
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setNextJoint()");
  #endif
  if ((joint < joint1) || (joint >= NUM_JOINTS)) {                    // Reject an index outside the joint arrays
    //ToDo create errorTypes for these two errors
    Serial.print("  ERROR: Unknown joint. Joint");
    Serial.print(joint+1);
    Serial.print(", ");
    Serial.println(ticks);
    return;
  }
  if (jointInRange(joint, ticks)) {
    nextPose[joint] = ticks;
  } else {
    Serial.print("  ERROR: Joint setting out of bounds. Joint");
    Serial.print(joint+1);
    Serial.print(", ");
    Serial.println(ticks);
  }
}

float readCurrentSensorRaw (uint8_t j) { // Raw sensor voltage for a joint, averaged
  for (uint8_t i = 0; i < 3; i++) digitalWrite(cur_readMuxSelectPins[i], ((j + 1) >> i) & 1); //Select the mux port to read the target sensor. Joint index 0-5 is on mux channel 1-6
  delayMicroseconds(2); //Wait for reading to settle after mux port selection 2 microS acceptable in non-blocking code.
  long sum = 0;
  for (int i = 0; i < CUR_READ_NUM_SAMPLES; i++) sum += analogRead(cur_readPin); // Take a number of samples 
  return (float) sum / CUR_READ_NUM_SAMPLES * cur_readVoltsPerCount; // Return the average reading in volts
}

float readCurrentSensor(uint8_t j) { // Current sensor reading returns amps, always positive
  return fabs(readCurrentSensorRaw(j) - cur_readZero[j]) / cur_readVoltsPerAmp; 
}

void startAlarm() { // Start beeping. updateAlarm() keeps it going
  if (alarmState != alarm_Off) return; // Already sounding
  alarmState = alarm_Beep;
  prevAlarmTime = millis();
  analogWrite(BUZZER_PIN, BUZZER_DUTY);
}

void stopAlarm() { // Silence the alarm
  alarmState = alarm_Off;
  analogWrite(BUZZER_PIN, 0);
}

void updateAlarm() { //Update the finite state machine for the alarm
  if (millis() - prevAlarmTime < ALARM_BEEP_MS) return; // Current beep or pause not finished
  prevAlarmTime = millis();
  switch (alarmState) {
    case alarm_Off:
      break;
    case alarm_Beep:
      analogWrite(BUZZER_PIN, 0);
      alarmState = alarm_Pause;
      break;
    case alarm_Pause:
      analogWrite(BUZZER_PIN, BUZZER_DUTY);
      alarmState = alarm_Beep;
      break;
  }
}