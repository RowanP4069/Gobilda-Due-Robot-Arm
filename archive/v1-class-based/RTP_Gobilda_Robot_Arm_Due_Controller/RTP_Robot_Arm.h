/*
RTP_Robot_Arm.h
 
 	The robot arm design is influenced by the Arduino Braccio arm, 
	and this library's concepts are influenced by BraccioV2.cpp - version 0.1 written by 
	Lukas Severinghaus which was based upon the Braccio library by Andrea Martino and 
	Angelo Ferrante originally licensed under GNU GPL V1.2.
 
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
 */
 
#ifndef RTP_ROBOT_ARM_H_
#define RTP_ROBOT_ARM_H_

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>


//Joint numbering 
#define J1 1     //Base rotation joint
#define J2 2     //Shoulder joint
#define J3 3     //Elbow joint
#define J4 4     //Wrist joint
#define J5 5     //Wrist rotation joint
#define J6 6     //Gripper joint


//Configure the global characteristics of the servo used 
// Assume all joints alike)
// Assume neutral = 1.5ms PWM width; = 0 degreees rotation; = 
#define SERVOMINSMP 110 // Min servo rot as sample out of 4096 = 0.5ms PWM width
#define SERVOMAXSMP 520 // Max servo rot as sample out of 4096 = 2.5ms PWM width
#define SERVOMINDEG -150 // Min servo rotation in degrees 
#define SERVOMAXDEG 150 // Max servo rotation in degrees

//Configure PCS9685 PWM Controller
#define PWM_OSCILLATOR 26315000 //The actual oscillator value. Adjust up or down from 25 MHz to achieve 50Hz PWM output
#define PWM_FREQ 50 // The target PWM frequency in Hz

class RTP_Robot_Arm {
  public:
    RTP_Robot_Arm();
    void begin();
    void begin(bool defaultPos);
    bool setPoseTarget(int b, int s, int e, int w, int w_r, int g);
    bool setJointTarget(int joint, int value);
    void configJointMax(int joint, int value);
    void configJointMin(int joint, int value);
    void configJointCenter(int joint, int value);
    void configDelta(int joint, int value);
    void move();

  private:
    Adafruit_PWMServoDriver _pwm = Adafruit_PWMServoDriver(0x40, Wire);
    void _initializeServos(bool defaultPos);
    void _setServo(int joint, int value, bool updateTarget);
    void _moveServo(int joint);
    int _jointMax[7] = {150, 90, 90, 90, 90, 90}; // Joint max workspace rotation in deg
    int _jointMin[7] = {-150, -90, -90, -90, -90, -90}; // Joint min workspace rotation in deg
    int _jointCenter[7] = {0, 0, 0, 0, 0, 0}; // Joint neutral workspace rotation in deg
    int _jointDelta[7] = {1, 1, 1, 1, 1, 1}; // Joint angular rotation delta degrees per movement update
    int _defaultPose[7] = {0, 0, 0, 0, 0, 0}; // Default pose is all servos in neutral (0 degrees)
    int _jointPin[7] = {1, 2, 3, 4, 5, 6}; // Map of Joint servo connections to PCA9685 output ports
    int _currentJointPositions[7];  
    int _targetJointPositions[7];   
};

#endif
