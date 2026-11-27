#ifndef YERTLE_LIB_H
#define YERTLE_LIB_H

#include <Arduino.h>
#include <FaBoPWM_PCA9685.h>
#include <string>
#include "yertle config.h"

extern struct PoseAngle {
  float lf_theta1 = 0.0;
  float lf_theta2 = 0.0;
  float lf_theta3 = 0.0;
  float rf_theta1 = 0.0; 
  float rf_theta2 = 0.0;
  float rf_theta3 = 0.0;
  float lb_theta1 = 0.0;
  float lb_theta2 = 0.0;
  float lb_theta3 = 0.0;
  float rb_theta1 = 0.0;
  float rb_theta2 = 0.0;
  float rb_theta3 = 0.0;
} defaultPoseAngle, currentPoseAngle;

extern struct ImuData {
  float magX = 0.0;
  float magY = 0.0;
  float magZ = 0.0;
  float rotX = 0.0;
  float rotY = 0.0;
  float rotZ = 0.0;
  float accX = 0.0;
  float accY = 0.0;
  float accZ = 0.0;
} imuData;

extern struct ImuConfig {
  float magXbias = 0.0;
  float magYbias = 0.0;
  float magZbias = 0.0;
  float rotXbias = 0.0;
  float rotYbias = 0.0;
  float rotZbias = 0.0;
  float accXbias = 0.0;
  float accYbias = 0.0;
  float accZbias = 0.0;
  float magXscale= 0.0;
  float magYscale= 0.0;
  float magZscale= 0.0;
} imuConfig;


extern struct PoseCartesian {  // Data type for cartesian pose xyz.
  float lf_x = -1.0;
  float lf_y = 20.0;
  float lf_z = 0;
  float rf_x = -1.0;
  float rf_y = 20.0;
  float rf_z = 0;
  float lb_x = -1.0;
  float lb_y = 20.0;
  float lb_z = 0;
  float rb_x = -1.0;
  float rb_y = 20.0;
  float rb_z = 0;
} defalutPoseCartesian, poseCartesian;

extern struct Flags{
  volatile bool newPoseAngleFlag = false ;
  volatile bool newPoseCartesianFlag = false;
  volatile bool killServosFlag = false;
  volatile bool getIMUDataFlag = false;
  volatile bool sendPWMDataFlag = false;
  volatile bool gotSerialDataFlag = false;
  volatile bool gotUdpDataFlag = false;
  volatile bool configMagnetFlag = false;
  volatile bool sendConfigDataFlag = false;
  volatile bool updateIMUConfigFlag = false;
  // Bring-up helpers, driven from the serial console.
  volatile bool setRawPWMFlag = false;
  volatile int rawPWMChannel = -1;
  volatile int rawPWMValue = 0;
  volatile bool scanI2CFlag = false;
  volatile bool sendIMUDataFlag = false;
} flag;

// Which hardware actually answered at boot. Reported by the 'v' command.
extern struct Health {
  volatile bool servoDriverOk = false;
  volatile bool imuOk = false;
  volatile bool wifiOk = false;
} health;

//extern String InputDataString;

class ServoClass {
public:
  ServoClass();
  void start();
  void tick();
  void moveToPose();
  void solveIk();
private:
  void setChannelRaw(int channel, int pwm);
  void scanI2C();
  uint16_t clampPWM(long pwm);
  void Ik(float deltaX, float deltaY, float deltaZ, float& theta1, float& theta2, float& theta3);
  int sgn(float x);
  void sendPWMData();
  void killServos();
  void setAngle(int id, float angle, bool direction, float lowerLimit, float upperLimit, float offset);
  int angleToPWM(bool direction, float angle);
  float filterLimits(float inputValue, float lowerLimit, float upperLimit);
  const struct ServoId {
    int lf_theta1 = 15;
    int lf_theta2 = 11;
    int lf_theta3 = 7;

    int rf_theta1 = 14;
    int rf_theta2 = 10;
    int rf_theta3 = 6;

    int lb_theta1 = 13;
    int lb_theta2 = 9;
    int lb_theta3 = 5;

    int rb_theta1 = 12;
    int rb_theta2 = 8;
    int rb_theta3 = 4;
  } servoId;
  //Upper and lower limits of the servo
  const struct limits {
    float lowerTheta1 = -45.0;
    float upperTheta1 = 45.0;

    float lowerTheta2 = -90.0;
    float upperTheta2 = 20.0;

    float lowerTheta3 = 13.0;
    float upperTheta3 = 90.0;

  } defaultLimits;
  // forward direction for the servo (L/R have reversed directions).
  const struct direction {
    bool lf_theta1 = 1;
    bool lf_theta2 = 1;
    bool lf_theta3 = 0;

    bool rf_theta1 = 1;
    bool rf_theta2 = 0;
    bool rf_theta3 = 1;

    bool lb_theta1 = 0;
    bool lb_theta2 = 1;
    bool lb_theta3 = 0;

    bool rb_theta1 = 0;
    bool rb_theta2 = 0;
    bool rb_theta3 = 1;

  } defaultDirection;

  // Per-build zero offsets - edit these in "yertle config.h", not here.
  struct ServoOffsets {
    float lf_theta1 = YERTLE_OFFSET_LF_THETA1;
    float lf_theta2 = YERTLE_OFFSET_LF_THETA2;
    float lf_theta3 = YERTLE_OFFSET_LF_THETA3;

    float rf_theta1 = YERTLE_OFFSET_RF_THETA1;
    float rf_theta2 = YERTLE_OFFSET_RF_THETA2;
    float rf_theta3 = YERTLE_OFFSET_RF_THETA3;

    float lb_theta1 = YERTLE_OFFSET_LB_THETA1;
    float lb_theta2 = YERTLE_OFFSET_LB_THETA2;
    float lb_theta3 = YERTLE_OFFSET_LB_THETA3;

    float rb_theta1 = YERTLE_OFFSET_RB_THETA1;
    float rb_theta2 = YERTLE_OFFSET_RB_THETA2;
    float rb_theta3 = YERTLE_OFFSET_RB_THETA3;
  } servoOffsets;
};

class CommClass {
public:
  CommClass();
  void listen();
  void start();
private:
  void DecodeInputString(String InputString);
  String parseString(String data, char separator, int index);
  void readSerialLine();
  void beginWiFi();
  void serviceWiFi();
  void printBanner();
  void printHelp();
  void printStatus();
  String serialLine;
  unsigned long lastWiFiAttempt = 0;
};

class SensorClass {
public:
  SensorClass();
  void start();
  void tick();
  void calibrate();
  void calibrateMag();
private:
  float xOffAvg; 
  float yOffAvg; 
  float zOffAvg; 
  float xOff; 
  float yOff; 
  float zOff;
  float currentTime = 0.0;
  float previousTime;
  float sampleTime;
};

#endif