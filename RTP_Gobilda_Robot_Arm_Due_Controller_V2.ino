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

  HARDWARE NOTES
    The sketch requires calibration for the specific PCA9685 in use. (Note OSC_FREQ changes between devices)

    Servo Types
      joint1 - Gobilda 2000 Torque      (Base Rotation) 0.5μsec - 2.5μsec
      joint2 - Gobilda / Hitec HS-788HB (Shoulder)      0.6μsec - 2.4μsec **** WARNING: do not over or under drive this servo.  Min 0.6μsec Max 2.4μsec pulsewidth ****
      joint3 - Gobilda 2000 Torque      (Elbow)         0.5μsec - 2.5μsec
      joint4 - Gobilda 2000 Torque      (Wrist)         0.5μsec - 2.5μsec
      joint5 - Gobilda 2000 Torque      (Wrist Rotation)0.5μsec - 2.5μsec
      joint6 - Gobilda 2000 Torque      (Actuator)      0.5μsec - 2.5μsec

    Sensor / Peripheral Types
      MPU6050 wrist motion detector 
      QTRX-HD-09A base rotation encoder
      PCA9685 servo driver board 
      ACS712 current sensors (multiplexed through a 74HC4051)

    Arduino Due Pin Usage
      A0 - (Input)  Base Rotation encoder (outside track)
      A1 - (Input)  Base Rotation encoder 
      A2 - (Input)  Base Rotation encoder 
      A3 - (Input)  Base Rotation encoder 
      A4 - (Input)  Base Rotation encoder 
      A5 - (Input)  Base Rotation encoder 
      A6 - (Input)  Base Rotation encoder 
      A7 - (Input)  Base Rotation encoder (inside track)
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
  #include <Adafruit_PWMServoDriver.h>
  #include <Adafruit_MPU6050.h>
  #include <array> 
  #include <QTRSensors.h>
  using namespace std;
  #ifndef ARDUINO_SAM_DUE
    #warning Sketch is designed for Arduino DUE (SAM3x) board. 
  #endif 

//Compiler constants
  #define RTP_DEBUG true //Comment out to turn off debug mode
  #define RTP_TRACE_DEBUG true //Verbose debug mode printing each function named on entry. Coment out to turn off.
  //#define ROS_IO true.    //comment out to select Serial Monitor IO. define to select ROS IO
  #define OSC_FREQ 26315000 // Calibration for the Oscillator on this specific PCA9685 instance to achieve SERVO_FREQ. Checked on oscilloscope.
  #define SERVO_FREQ 50 // PWM Pulse frequency in Hz 
  #define SET_FREQ_WAIT 10 // Wait time for setPWMFreq function to complete
  //###TODO ROTATION_SPEED_DEGREES will be different for the new geared shoulder servo
  #define ROTATION_SPEED_DEGREES 60 // Number of degrees of travel for servoRotationSpeed calculations
  //###TODO Should step size be a variable which can be adjusted from CMD line?
  #define STEP_SIZE 1 // Number of ticks per servo movement step
  #define BUF_LENGTH 128  // Buffer for the incoming command. 
  #define NUM_JOINTS 6 // Number of servo joints in the robot arm 
  #define NUM_RECORDED_POSES 1 // Number of poses (i.e., rows) in recordedPose array

//Constants
  const int8_t pwmPort [NUM_JOINTS] =            {   1,   2,   3,   4,   5,   6}; //Define PCA9685 port for each joint
  // Define the configuration space of the robot arm.  WARNING: Workspace will be more limited (most commonly by a tabletop)
  // Values are ticks out of 4095 defining the endpoint of the high PWM pulse. Ref. PCA9685 library setPWM() method.
  const int16_t jointMin[NUM_JOINTS] =           {  95, 170,  95,  95,  95,  95};  //WARNING: Min and Max should be symetrical around centre 
  const int16_t jointCentre[NUM_JOINTS] =        { 300, 300, 300, 300, 300, 300}; 
  const int16_t jointMax[NUM_JOINTS] =           { 505, 430, 505, 505, 505, 505};
  // Values are degrees of rotation matching the configuration space above.
  const int16_t jointMinDeg[NUM_JOINTS] =        { -90,-112, -90, -90, -90, -90};  //WARNING: Min and Max should be symetrical around centre 
  const int16_t jointCentreDeg[NUM_JOINTS] =     {   0,   0,   0,   0,   0,   0}; 
  const int16_t jointMaxDeg[NUM_JOINTS] =        {  90, 112,  90,  90,  90,  90};
  // Joint speeds and wait times
  const int16_t servoRotationSpeed[NUM_JOINTS] = { 200,2100, 200, 200, 200, 200}; //For each joint, microseconds per ROTATION_SPEED_DEGREES of servo travel (including any gearing) from servo datasheet
  const int16_t startWait[NUM_JOINTS] =          { 250,5000, 250, 250, 250, 250}; //Wait time for joint to achieve start position
  const unsigned long diagWait = 5000; //Wait time between publishing diagnostics (milliseconds)

//Enumerations and Types
  enum jointIndex { // more easily reference indices of the configuration matrices by joint number
    joint1,         // n.b., joint index equals joint number -1
    joint2, 
    joint3, 
    joint4, 
    joint5, 
    joint6
  };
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
  jointStateType jointState[NUM_JOINTS] = {joint_Idle,joint_Idle,joint_Idle,joint_Idle,joint_Idle,joint_Idle};
  armStateType armState = arm_Idle; 
  diagStateType diagState = diag_Waiting;
  int16_t nextPose[NUM_JOINTS] ; //Queued next position the arm will move to after targetPose is reached
  int16_t targetPose[NUM_JOINTS] ; //Position the arm is moving to, composed of 6 joint angles
  int16_t nextStepPose[NUM_JOINTS] ; //The next step the arm is moving to on the path to TargetPose
  int16_t prevPose[NUM_JOINTS]; //Last position of arm
  unsigned long prevPoseTime; //Time in milliseconds that the arm's prevPose was reached
  float stepWait[NUM_JOINTS]; //Time to wait (milliseconds) for a joint to move one tick (/4095) of rotation. This is calculated from servoRotationSpeed in calcJointStepWait()
  unsigned long prevStepTime[NUM_JOINTS]; //The time the current joint stepped movement started
  unsigned long prevDiagTime; //The last time that diagnostics were published
  unsigned long currentTime; 
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;  
  static bool do_echo = true;
  // Test of Array use for recorded Poses
 
  array<array<int16_t, NUM_JOINTS>, NUM_RECORDED_POSES> recordedPose = {
    { 300, 300, 300, 300, 300, 300} // Standing Straight up
  };

//Library object instantiation
  Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire);
  Adafruit_MPU6050 mpu; // on Wire1 ref. mpu.begin()
  Adafruit_Sensor *mpu_temp, *mpu_accel, *mpu_gyro;

void setup() { //--------------------------------------------------------------
  #ifdef ROS_IO
    setupROS();
  #else // Serial Monitor I/O
    setupSerialMonitor();
  #endif
  #ifdef RTP_TRACE_DEBUG
    Serial.println("Debug TRACE is on!");
    //Serial.println("setup()");
  #endif
  #ifdef RTP_DEBUG
    Serial.println("Debug is on!");
  #endif
  setupArduinoDue();
  setupPCA9685();
  setupRobotArm();  
  setupMPU6050();
  //###TODO Reorder into C++ function declaration order (declare before call)
} 

void setupArduinoDue() { 
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setupArduinoDue()");
  #endif
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);  
  currentTime = millis();
  prevDiagTime = currentTime;
}

void setupROS() { // Setup for Robot Operating System (ROS) IO
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setupROS()");
  #endif    
  //###TODO Can ROS IO be set up on second USB port so that serial IO can be done in parallel?
}

void setupSerialMonitor() { // Setup for Serial IO
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setupSerialMonitor()");
  #endif
  Serial.begin(115200); 
  while (!Serial)
    delay(10); 
  Serial.println(
    "+-----------------------------------------------+\r\n"
    "| RTP Gobilda Robot Arm Due PCA9685 Controller  |\r\n"
    "+-----------------------------------------------+\r\n"
    " NOTE: Serial Monitor must be set to CR only\r\n"
  );
}

void setupPCA9685 () {
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setupPCA9685()");
  #endif
  pwm.begin(); 
  pwm.setOscillatorFrequency(OSC_FREQ); 
  pwm.setPWMFreq(SERVO_FREQ);  
  delay(SET_FREQ_WAIT); 
}

void setupRobotArm() {
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setupRobotArm()");
  #endif
  // Check joint config symmetry so that degree <-> tick mapping will work and calculate centre and step wait accurately.
  checkConfigSymmetry();
  //Calculate how long the servo takes in milliseconds to travel one tick (/4095) of rotation
  calcJointStepWait();
  // Move arm to starting pose
  setStartPose(); 

}

void calcJointStepWait() {
  // for each joint calculate how long the joint will take to move ROTATION_SPEED_DEGREES. this is then used for a wait delay  
  //   degrees_per_tick = #degrees_of_travel divided by #ticks_of_travel 
  //   ms_per_degree = servoRotationSpeed /  ROTATION_SPEED_DEGREES  
  //   ms_per_tick = degrees per tick * ms per degree
  //###TODO - these are based on no-load datasheet figures. Need a fudge factor to allow for load?
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("calcJointStepWait()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) { 
    stepWait[i] = (float)(jointMaxDeg[i]-jointMinDeg[i]) / (float)(jointMax[i]-jointMin[i]) *
      (float)servoRotationSpeed[i] / (float)ROTATION_SPEED_DEGREES;
  }
}

void checkConfigSymmetry() { //Check balance of config so mapping algorithms work
  //###TODO - warning messages during ROS IO (search whole sketch)
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("checkConfigSymmetry()");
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

void setStartPose() { // Set start pose and initialise pose variables
  // Move each joint individually to the vertical initial pose
  // Would prefer to move slowly, but problem is we do not know the starting point, so cant use step technique.
  // NB blocking code. OK in setup().
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setStartPose()");
  #endif
  //###TODO replace this for loop with std::copy()
  for (int8_t i = joint1; i <= joint6; i++) { 
    targetPose[i] = jointCentre[i];
    prevPose[i] = targetPose[i];
    nextStepPose[i] = targetPose[i];
    nextPose[i] = targetPose[i];
    setJoint(i,targetPose[i]);
    delay(startWait[i]);
  }
  #ifdef RTP_DEBUG
    if (nextPose != targetPose) {   //###TODO this doesn't work. is there a std array compare function?
      Serial.println("ERROR: setStartPose() ARRAY LOGIC FAILURE");
    }
  #endif
  //printPose("recordedPose",recordedPose[1]);  //DEBUG ###TODO trying to get array structure working row by row.
  //delay(max(max(max(max(max(startWait[joint1],startWait[joint2]),startWait[joint3]),startWait[joint4]),startWait[joint5]),startWait[joint6])); //DEBUG Wait after start pose command sent, the maximum of all the joint start wait times.
}

void setupMPU6050() {
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setupMPU6050()");
  #endif
  //###TODO seperate out serial IO from future ROSIO
  if (!mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire1)) {
    Serial.println("WARNING: Failed to find MPU6050");
  } else {
    Serial.println("MPU6050 Found!");
    //mpu_temp = mpu.getTemperatureSensor();
    //mpu_temp->printSensorDetails();
    //mpu_accel = mpu.getAccelerometerSensor();
    //mpu_accel->printSensorDetails();
    //mpu_gyro = mpu.getGyroSensor();
    //mpu_gyro->printSensorDetails();
  }
}
// End of Setup() subroutines

void loop() { //--------------------------------------------------------------
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("loop()");
  #endif
  currentTime = millis();
  checkInput();
  updateArmState();
  publishDiagnostics();
} 

void setJoint(int8_t joint, int16_t pulseEnd) { //Output the PWM signal for the selected Joint
  // Set a joint to a rotation using PWM servo signal   
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("setJoint()");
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
  pwm.setPWM(pwmPort[joint],0,pulseEnd);
}

void printPose(char label[12], int16_t pose[6]) {
  #ifdef RTP_TRACE_DEBUG
    Serial.println("printPose()");
  #endif
  #ifdef ROS_IO
    //###TODO output pose via ROS message
  #else
    Serial.print("  ");
    Serial.print(label);
    Serial.print(" ");
    for (int8_t i = joint1; i <= joint6; i++) {
      Serial.print(pose[i]);
      Serial.print(" ");
    }
    Serial.println(" ");
  #endif
  #ifdef RTP_TRACE_DEBUG
    Serial.println("end printPose()");
  #endif
}

/*
void degreesToTicks(int16_t poseDeg[6], int16_t pose[6]) {
  #ifdef RTP_DEBUG
    Serial.println("degreesToTicks()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) { 
    pose[i] = map (poseDeg[i],jointMinDeg[i],jointMaxDeg[i],jointMin[i],jointMax[i]);
  }
}

void ticksToDegrees(int16_t pose[6], int16_t poseDeg[6]) {
  #ifdef RTP_DEBUG
    Serial.println("ticksToDegrees()");
  #endif
  for (int8_t i = joint1; i <= joint6; i++) { 
    poseDeg[i] = map (pose[i],jointMin[i],jointMax[i],jointMinDeg[i],jointMaxDeg[i]);
  }
}
*/

void updateArmState () {
  #ifdef RTP_TRACE_DEBUG
    Serial.print("updateArmState(");
  #endif
  switch (armState) {
    case arm_Idle:
      #ifdef RTP_TRACE_DEBUG
        Serial.print(" arm_Idle, ");
      #endif
      if (nextPose != targetPose) { //New pose command has arrived //###TODO this doesn't work. is there a std array compare function? see debug above in setStartPose()
        #ifdef RTP_TRACE_DEBUG
          Serial.print("newPose");
        #endif
        copy(targetPose, targetPose + NUM_JOINTS, prevPose); // Record most recently completed pose
        copy(prevPose, prevPose + NUM_JOINTS, nextStepPose); // Reset nextStepPose to the most recently completed pose
        armState = arm_Moving;
      }
      //else do nothing, waiting for next pose to arrive
      break;
    case arm_Moving:
      #ifdef RTP_TRACE_DEBUG
        Serial.print("armMoving, ");
      #endif
      for (int8_t i = joint1; i <= joint6; i++) { 
        updateJointState(i);    
      }
      #ifdef RTP_TRACE_DEBUG
        Serial.print("combineJointState ");
      #endif
      armState = (armStateType) (           //If all joint states are idle, then arm state becomes idle.
        jointState[joint1] ||
        jointState[joint2] ||
        jointState[joint3] || 
        jointState[joint4] || 
        jointState[joint5] || 
        jointState[joint6]);      
      break;
  }
  #ifdef RTP_TRACE_DEBUG
    Serial.println(")");
  #endif
}

void updateJointState(int8_t joint) {
  #ifdef RTP_TRACE_DEBUG
    //Serial.println("updateJointState()");
  #endif
  switch (jointState[joint]) {
    case joint_Idle:
      if (nextStepPose[joint] != targetPose[joint]) { // New joint target has arrived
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

void incrementStep(int16_t joint) {
  #ifdef RTP_TRACE_DEBUG
    Serial.println("incrementStep()");
  #endif
  int16_t remaining = targetPose [joint] - nextStepPose[joint];
  if (remaining > 0) { // Joint travelling positively (clockwise).
    if (remaining > STEP_SIZE) {
      nextStepPose[joint] += STEP_SIZE;
    } else {
      nextStepPose[joint] += remaining;
    }
  } else { // Joint travelling negatively (anti-clockwise)
    if (remaining < STEP_SIZE) {
      nextStepPose[joint] -= STEP_SIZE;
    } else {
      nextStepPose[joint] -= remaining;
    }
  }
}

void publishDiagnostics() {
  #ifdef RTP_TRACE_DEBUG
    Serial.println("publishDiagnostics()");
  #endif
  currentTime = millis(); // Recheck time. This function can be called any time by checkInput(). Without this publishDiagnostics() gets run twice after command.
    switch (diagState) {
    case diag_Waiting:
      if (currentTime - prevDiagTime >= diagWait) {
        diagState = diag_Publishing;
      }
      break;
    case diag_Publishing:
      #ifdef RTP_DEBUG
        Serial.print("currentTime ");
        Serial.print(currentTime);
        Serial.println(" publishDiagnostics()");
        printPose("nextPose    ",nextPose);
        printPose("targetPose  ",targetPose);
        printPose("nextStepPose",nextStepPose);
        printPose("prevPose    ",prevPose);   //###TODO this call is hanging when called the first time with prevPose. Why? prevPose malformed after updates to arm and joint state machines?
        Serial.print("  jointState   ");
        for (int8_t i = joint1; i <= joint6; i++) { 
          Serial.print(jointState[i]);
          Serial.print(" ");    
        }
        Serial.println("");
        Serial.print("  armState     ");
        Serial.println(armState);
        //###TODO Publish interval might be too slow for useful MPU data. Averaging?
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
    Serial.println("prinMPU()");
  #endif
  mpu_temp->getEvent(&temp);
  mpu_accel->getEvent(&accel);
  mpu_gyro->getEvent(&gyro);
  //Temperature  
  Serial.print("  Temp ");
  Serial.print(temp.temperature);
  Serial.println(" deg C");
  //Accelerometer
  Serial.print("  Accel X: ");
  Serial.print(accel.acceleration.x);
  Serial.print(" \tY: ");
  Serial.print(accel.acceleration.y);
  Serial.print(" \tZ: ");
  Serial.print(accel.acceleration.z);
  Serial.println(" m/s^2 ");
  //Gyro
  Serial.print("  Gyro X: ");
  Serial.print(gyro.gyro.x);
  Serial.print(" \tY: ");
  Serial.print(gyro.gyro.y);
  Serial.print(" \tZ: ");
  Serial.print(gyro.gyro.z);
  Serial.println(" radians/s ");
  //Serial.println();
}

void checkInput() { //Check for command input
  #ifdef RTP_TRACE_DEBUG
    Serial.println("checkInput()");
  #endif
  //###TODO
  //If input available, then get new Pose vector into buffer. New input overwrites buffer.
  //If finished last command, and new pose is in queue, Update Pose target
  //###TODO manage input from serial monitor and ROS
  //###TODO seperate ROS from Serial input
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

static void exec(char *cmdline) {/* Execute a command. */
  //###TODO New comands for: poseDegrees; jointDegrees
  #ifdef RTP_TRACE_DEBUG
    Serial.println("exec()");
  #endif
  char *command = strsep(&cmdline, " ");
  if (strcmp(command, "help") == 0) {
    Serial.println(
      "+------------------------------------------+\r\n"
      "| help                                     |\r\n"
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
      "|    - set echo off (0) or on (1)          |\r\n"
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
    //###TODO update state machines.
  } else if (strcmp(command, "joint") == 0) {                 //Joint ***
    int8_t joint = atoi(strsep(&cmdline, ","))-1;  
    int8_t ticks = atoi(cmdline);
    setNextJoint(joint,ticks);
    //###TODO What if the arm is already moving to a pose? Do the other joint targets remain as before?
    //###TODO What if the arm and this joint is already moving, and this command requires a change in direction?
    //###TODO update state machines.
  } else if (strcmp(command, "diagnose") == 0) {              //Diagnose ***
    diagState = diag_Publishing;
    publishDiagnostics();
  } else if (strcmp(command, "cartesian") == 0) {             //Cartesian ***
    int x = atoi(strsep(&cmdline, ","));
    int y = atoi(strsep(&cmdline, ","));
    int z = atoi(cmdline);
    Serial.print("  WARNING: cartesion command not yet implemented.");
  } else if (strcmp(command, "echo") == 0) {                  //Echo ***
    do_echo = atoi(cmdline);
  } else {
    Serial.print("Error: Unknown command: ");
    Serial.println(command);
  }
}

void setNextJoint (int16_t joint, int16_t ticks) { // Update a single joint in the next pose queued
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setNextJoint()");
  #endif
  if ((ticks <= jointMax[joint]) && (ticks >=jointMin[joint])) {
    nextPose[joint] = ticks;
  } else {
    Serial.print("  ERROR: Joint setting out of bounds. Joint");
    Serial.print(joint+1);
    Serial.print(", ");
    Serial.println(ticks);
  }
}