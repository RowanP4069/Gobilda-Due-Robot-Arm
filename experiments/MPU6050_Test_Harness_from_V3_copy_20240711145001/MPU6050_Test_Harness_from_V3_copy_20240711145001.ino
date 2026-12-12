/* MPU6050 test harness
  by Rowan Patterson
  V3 controller debugging work 

    Arduino Due Pin Usage
      D70- (Wire1 I2C bus) Currently on Wire1 bus: MPU6050
      D71- (Wire1 I2C bus)
  */

//Libraries & Pre-requisites
  #include <Wire.h>
  #include <Adafruit_MPU6050.h> // Library for MPU6050 sensor 
  using namespace std;

//Compiler constants
  //#define RTP_DEBUG true //General debug output to serial monitor. Comment out to turn off.
  #define RTP_INIT_DEBUG true //Initial setup debug output to serial monitor. Comment out to turn off.
  #define RTP_DIAG_DEBUG true //Sets publishDiagnostics() routine to print pose detail periodically. Comment out to turn off.
  //#define RTP_TRACE_DEBUG true //Function trace debug mode printing each function named on entry. Comment out to turn off.

//Constants
  //const unsigned long diagWait = 15000; //Wait time in milliseconds between publishDiagnostics() 

//Types and enumerations
  enum diagStateType { // States in the diagnostics state machine
    diag_Waiting, 
    diag_Publishing
  }; 

//Variables
  unsigned long diagWait = 100; //Wait time in milliseconds between publishDiagnostics() 
  diagStateType diagState = diag_Waiting;
  unsigned long prevDiagTime; //The last time that diagnostics were published
  unsigned long currentTime; 
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;  
  bool mpu_status_ok = false;

//Library object instantiation
  Adafruit_MPU6050 mpu; // on Wire1 ref. mpu.begin()
  Adafruit_Sensor *mpu_temp, *mpu_accel, *mpu_gyro;

void setup() { //--------------------------------------------------------------
  // Serial Monitor I/O
    setupSerialMonitor();
  #ifdef RTP_TRACE_DEBUG
    Serial.println("Debug TRACE ON");
    Serial.println("setup()");
  #endif
  #ifdef RTP_DEBUG
    Serial.println("Debug ON");
  #endif
  setupArduinoDue();
  setupMPU6050();
} 

void setupArduinoDue() { 
  #ifdef RTP_TRACE_DEBUG
    Serial.println("setupArduinoDue()");
  #endif
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);  
  currentTime = millis();
  prevDiagTime = currentTime;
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
    "| RTP MPU6050 Test Harness                      |\r\n"
    "+-----------------------------------------------+\r\n"
 );
}

void setupMPU6050() {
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
void loop() { //--------------------------------------------------------------
  #ifdef RTP_TRACE_DEBUG
    Serial.println("loop()");
  #endif
  currentTime = millis();
  publishDiagnostics();
} 

void publishDiagnostics() {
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
        Serial.print(currentTime);
        Serial.print(" wait ");
        Serial.println(diagWait);
        printMPU();
        Serial.println(" ");
      #endif
      // diagWait += 100;  //DEBUG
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
    //WARNING:  DEBUG something about the MPU6050 getEvent() calls can cause a code hang. Intermittent. 
    //                  - definitely the getEvent calls
    //                  - shortened MPU6050 connection to 150mm test harness - no change
    //                  - second MPU6050 module ordered 11/7/24
    //                  - MPU module sufficient power? query 3.3V? datasheet says OK 3-5V. Tested on clean (no other H/W) Arduino Due with MPU6050 on short lead - no change.
    //                  - reduced code to this test harness - no change.
    //                  - maybe need to open /close I2C conversation each connection rather than leaving it op? library and manual does not indicate this. 
    //                  - Reading further this seems likely to be a FIFO buffer overrun. Others having similar symptoms.
    //                  - Test buffer over flow theory by increasing diagWait from zero until hangs.. Still hanging at low values of diagWait??
    //                  - Not sure Adafruit library allows buffer reset?
    //                  - option to upgrade to a newer BNO055?
    //mpu_temp->getEvent(&temp);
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

