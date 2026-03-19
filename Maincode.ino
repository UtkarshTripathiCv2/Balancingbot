#include <PID_v1.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"

// R4 WiFi specific: Ensure we use the correct I2C pins
MPU6050 mpu;

#define INTERRUPT_PIN 2 

// MPU control/status vars
bool dmpReady = false;  
uint8_t devStatus;      
uint16_t packetSize;    
uint8_t fifoBuffer[64]; 

// Orientation/Motion vars
Quaternion q;           
VectorFloat gravity;    
float ypr[3];           
VectorInt16 gy;         

// PID Constants & Variables
#define PID_MIN_LIMIT -255  
#define PID_MAX_LIMIT 255  
#define PID_SAMPLE_TIME_IN_MILLI 10 

// ADJUST THIS: Your robot's center of gravity offset
#define SETPOINT_PITCH_ANGLE_OFFSET -2.2   
#define MIN_ABSOLUTE_SPEED 0  

double setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET;
double pitchGyroAngle = 0;
double pitchPIDOutput = 0;

double setpointYawRate = 0;
double yawGyroRate = 0;
double yawPIDOutput = 0;

// PID Tuning (Values may need adjustment for the R4's speed)
#define PID_PITCH_KP 15.0  // R4 often needs slightly higher P due to loop speed
#define PID_PITCH_KI 120.0 
#define PID_PITCH_KD 0.8

#define PID_YAW_KP 0.5
#define PID_YAW_KI 0.5
#define PID_YAW_KD 0

PID pitchPID(&pitchGyroAngle, &pitchPIDOutput, &setpointPitchAngle, PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, DIRECT);
PID yawPID(&yawGyroRate, &yawPIDOutput, &setpointYawRate, PID_YAW_KP, PID_YAW_KI, PID_YAW_KD, DIRECT);

// Motor Pins
int enableMotor1 = 9;
int motor1Pin1 = 5;
int motor1Pin2 = 6;
int motor2Pin1 = 7;
int motor2Pin2 = 8;
int enableMotor2 = 10;

void setup() {
  Serial.begin(115200);
  while (!Serial); // Required for R4 WiFi to catch Serial output on boot

  setupMotors();   
  setupMPU();
  setupPID();
  
  Serial.println(F("System Initialized."));
}

void loop() {
  if (!dmpReady) return;

  // R4 is fast; dmpGetCurrentFIFOPacket is more reliable than the old interrupt method
  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {  
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    mpu.dmpGetGyro(&gy, fifoBuffer);

    yawGyroRate = gy.z;                   
    pitchGyroAngle = ypr[1] * 180/M_PI;   

    pitchPID.Compute();
    yawPID.Compute();

    // Motor mixing
    rotateMotor(pitchPIDOutput + yawPIDOutput, pitchPIDOutput - yawPIDOutput);
  }
}

void setupMPU() {
  Wire.begin();
  Wire.setClock(400000); // 400kHz Fast Mode
  
  mpu.initialize();
  devStatus = mpu.dmpInitialize();

  // Use your specific offsets here
  mpu.setXAccelOffset(-1798); 
  mpu.setYAccelOffset(263); 
  mpu.setZAccelOffset(1124);   
  mpu.setXGyroOffset(-261);
  mpu.setYGyroOffset(26);
  mpu.setZGyroOffset(32);  

  if (devStatus == 0) {
      mpu.setDMPEnabled(true);
      dmpReady = true;
      packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
      Serial.print(F("DMP Init Failed: "));
      Serial.println(devStatus);
  }
}

void setupMotors() {
  pinMode(enableMotor1, OUTPUT);
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enableMotor2, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  rotateMotor(0, 0);
}

void setupPID() {
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetMode(AUTOMATIC);
  pitchPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);

  yawPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  yawPID.SetMode(AUTOMATIC);
  yawPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);
}

void rotateMotor(int speed1, int speed2) {
  // Motor 1 Control
  if (speed1 < 0) {
    digitalWrite(motor1Pin1, LOW);
    digitalWrite(motor1Pin2, HIGH);    
  } else {
    digitalWrite(motor1Pin1, HIGH);
    digitalWrite(motor1Pin2, LOW);      
  }

  // Motor 2 Control
  if (speed2 < 0) {
    digitalWrite(motor2Pin1, LOW);
    digitalWrite(motor2Pin2, HIGH);    
  } else {
    digitalWrite(motor2Pin1, HIGH);
    digitalWrite(motor2Pin2, LOW);      
  }

// Constraints and Output
  int absSpeed1 = constrain(abs(speed1) + MIN_ABSOLUTE_SPEED, 0, 255);
  int absSpeed2 = constrain(abs(speed2) + MIN_ABSOLUTE_SPEED, 0, 255);
    
  analogWrite(enableMotor1, absSpeed1);
  analogWrite(enableMotor2, absSpeed2);    
}
