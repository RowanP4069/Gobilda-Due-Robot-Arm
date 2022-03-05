/* 
RTP_Gobilda_Robot_Arm_Due_Controller.ino

	An Arduino Due sketch to controll an RRRRR robot arm constructed from GoBilda
	build system components. The servos are controlled by an Adafruit PCA9685 I2C PWM 
	controller.
	
	The robot arm design is influenced by the Arduino Braccio arm, 
	and this sketch's concepts are influenced by BraccioV2.cpp - version 0.1 written by 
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
#define RTP_DEBUG true
//#define RTP_ROS_OUTPUT true
#include <vector>
using std::vector;
#include <Wire.h>
#include "RTP_Robot_Arm.h"
RTP_Robot_Arm arm = RTP_Robot_Arm(); 

//=======================================================================================
void setup() {

  // Setup Output Device
  #ifdef RTP_ROS_OUTPUT
    //connect to ROS
  #else
    setupSerialMonitor();
  #endif
 
  // Setup Input Device (Serial Monitor, ROS, RC-Controller?)

  // If debugging then output initial messages
  #ifdef RTP_DEBUG
    Serial.println("Debug is on");
  #endif

  // Set Arm configuration data (if different to defaults in RTP_Robot_Arm.h)

   
} //End setup()

//=======================================================================================
void loop() {

  //If input available, then get new Pose vector into buffer. New input overwrites buffer.
  
  //If finished last command, and new pose is in queue, Update Pose target

  // Check for actions due based on action intervals
  //    Check time
  //    For each joint, if action due, then flag it
  //    For each sensor, if reading due, then flag it.

  //For each joint with an action due, move it the next step along the path to its target pose.

  //For each sensor with an action due, read it

  //If any actions taken then publish diagnostics 
  //  sensor readings,
  //  next step end points pose,
  //  Target Pose 
  //  Target Pose Reached Flag,
  //  Queued Pose

  #ifdef RTP_DEBUG
    //Do debug stuff
  #endif
  
} // End loop()

//=======================================================================================
void setupSerialMonitor() {
  //Connect Output to Serial Monitor
  Serial.begin(115200); 
  Serial.println();
  Serial.println("+-----------------------------------------------+");
  Serial.println("| RTP Gobilda Robot Arm Due PCA9685 Controller  |");
  Serial.println("+-----------------------------------------------+");
}
void safeStart() {
  // Move each joint slowly, individually to the vertical initial pose
  // For each joint use blocking code to move to centre pose.
  #ifdef RTP_DEBUG
    Serial.println("arm.begin() complete");
  #endif

}
