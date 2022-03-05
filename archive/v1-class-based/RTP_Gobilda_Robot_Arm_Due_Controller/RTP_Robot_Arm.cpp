/*
RTP_Robot_Arm.cpp
 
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

#include "RTP_Robot_Arm.h"
RTP_Robot_Arm::RTP_Robot_Arm() {
}

void RTP_Robot_Arm::begin() {
  _pwm.begin();
  _pwm.setOscillatorFrequency(PWM_OSCILLATOR);
  _pwm.setPWMFreq(PWM_FREQ);  
  delay(10);
  //Directly manipulate PWM to default pose for each joint
  for (int j = 0; j < J6; j++) {
    _pwm.setPWM(_jointPin[j], 
      0, 
      map(_defaultPose[j],SERVOMINDEG, SERVOMAXDEG, SERVOMINSMP, SERVOMAXSMP)
    );
    delay(1000);
  }
}

/*
   Sets one joint to absolute target position. Constrains value to min/max limits,
   returns true if value was not constrained, false if it was constrained to the limits.
*/
bool RTP_Robot_Arm::setJointTarget(int joint, int value) {
  int out = constrain(value, _jointMin[joint-1], _jointMax[joint-1]);
  _targetJointPositions[joint-1] = out;
  return joint == out;
}

/*
   Sets all joints to absolute target positions. Returns true if none of the values
   were constrained, false if at least one of the values was constrained to limits.
*/
bool RTP_Robot_Arm::setPoseTarget(int b, int s, int e, int w, int w_r, int g) {
  boolean out = true;
  out = out & setJointTarget(J1, b);
  out = out & setJointTarget(J2, s);
  out = out & setJointTarget(J3, e);
  out = out & setJointTarget(J4, w);
  out = out & setJointTarget(J5, w_r);
  out = out & setJointTarget(J6, g);
  return out;
}

//Sets maximum command value of given joint
void RTP_Robot_Arm::configJointMax(int joint, int value) {
  _jointMax[joint-1] = value;
}

//Sets minimum command value of given joint
void RTP_Robot_Arm::configJointMin(int joint, int value) {
  _jointMin[joint-1] = value;
}

//Set the center point of given joint
void RTP_Robot_Arm::configJointCenter(int joint, int value) {
  _jointCenter[joint-1] = value;
}

//Sets the speed (angular rotation delta per move) of a given joint, defaults to 1
void RTP_Robot_Arm::configDelta(int joint, int value) {
  _jointDelta[joint-1] = value;
}

//Sets a given joint to a specific position
void RTP_Robot_Arm::_setServo(int joint, int value, bool updateTarget) {
  int pwm_duty_cycle = map(value, SERVOMINDEG, SERVOMAXDEG, SERVOMINSMP, SERVOMAXSMP);
  _pwm.setPin(_jointPin[joint-1], pwm_duty_cycle, false);
  _currentJointPositions[joint-1] = value;
  if (updateTarget) {
    _targetJointPositions[joint-1] = value;
  }
}

//Processes servo movement request
void RTP_Robot_Arm::_moveServo(int joint) {
  int currentPos = _currentJointPositions[joint-1];
  int targetPos = _targetJointPositions[joint-1];
  if (currentPos != targetPos) {
    int dir = (currentPos <= targetPos) ? 1 : -1;
    int delta = _jointDelta[joint-1];
    int dirDelta = dir * delta;
    int newPos = currentPos + dirDelta;
    _setServo(joint, newPos, false);
  }
}


//Processes movement of each joint to achieve target endpoint
void RTP_Robot_Arm::move() {
  for (int j = J1; j <= J6; j++) {
    _moveServo(j);
  }    
  

}
