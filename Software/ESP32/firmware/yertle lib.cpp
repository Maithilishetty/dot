#include <Wire.h>
#include "yertle lib.h"
#include "yertle config.h"
#include <Arduino.h>
#include <FaBoPWM_PCA9685.h>
#include "WiFi.h"
#include "AsyncUDP.h"
#include <MPU9250.h>

MPU9250 mpu;

FaBoPWM ServoDriver;

AsyncUDP udpClient;
AsyncUDP udpServer;


PoseAngle currentPoseAngle, defaultPoseAngle;
PoseCartesian poseCartesian;

ImuConfig imuConfig;
ImuData imuData;

Flags flag;
Health health;
String InputDataString;


/// Network settings all live in "yertle config.h".
const char* ssid = YERTLE_WIFI_SSID;
const char* password = YERTLE_WIFI_PASSWORD;

IPAddress local_IP(YERTLE_ROBOT_IP);
IPAddress host_IP(YERTLE_HOST_IP);
IPAddress gateway(YERTLE_GATEWAY_IP);
IPAddress subnet(YERTLE_SUBNET);


ServoClass::ServoClass() {
  // NOTHING
}

void ServoClass::start() {  // Start the servo driver
  health.servoDriverOk = ServoDriver.begin();
  if (health.servoDriverOk) {
    Serial.println("[servo] PCA9685 found at 0x40");
  } else {
    Serial.println("[servo] PCA9685 NOT responding - check SDA/SCL, GND and the board's VCC (3V3) pin");
  }
  ServoDriver.init(200);
  ServoDriver.set_hz(YERTLE_PWM_HZ);

  // Park every channel before anything else. init() leaves a stray short pulse
  // on the outputs, and the offsets may not be right for this build yet.
  killServos();

#if YERTLE_START_IN_DEFAULT_POSE
  Serial.println("[servo] moving to default pose");
  flag.newPoseCartesianFlag = true;
#else
  Serial.println("[servo] idle at boot - send 'd' or 'f' to drive the legs");
#endif
}

/// set robot to pose

void ServoClass::moveToPose() {
  setAngle(servoId.lf_theta1, currentPoseAngle.lf_theta1, defaultDirection.lf_theta1, defaultLimits.lowerTheta1, defaultLimits.upperTheta1, servoOffsets.lf_theta1);
  setAngle(servoId.lf_theta2, currentPoseAngle.lf_theta2, defaultDirection.lf_theta2, defaultLimits.lowerTheta2, defaultLimits.upperTheta2, servoOffsets.lf_theta2);
  setAngle(servoId.lf_theta3, currentPoseAngle.lf_theta3, defaultDirection.lf_theta3, defaultLimits.lowerTheta3, defaultLimits.upperTheta3, servoOffsets.lf_theta3);
  setAngle(servoId.rf_theta1, currentPoseAngle.rf_theta1, defaultDirection.rf_theta1, defaultLimits.lowerTheta1, defaultLimits.upperTheta1, servoOffsets.rf_theta1);
  setAngle(servoId.rf_theta2, currentPoseAngle.rf_theta2, defaultDirection.rf_theta2, defaultLimits.lowerTheta2, defaultLimits.upperTheta2, servoOffsets.rf_theta2);
  setAngle(servoId.rf_theta3, currentPoseAngle.rf_theta3, defaultDirection.rf_theta3, defaultLimits.lowerTheta3, defaultLimits.upperTheta3, servoOffsets.rf_theta3);
  setAngle(servoId.lb_theta1, currentPoseAngle.lb_theta1, defaultDirection.lb_theta1, defaultLimits.lowerTheta1, defaultLimits.upperTheta1, servoOffsets.lb_theta1);
  setAngle(servoId.lb_theta2, currentPoseAngle.lb_theta2, defaultDirection.lb_theta2, defaultLimits.lowerTheta2, defaultLimits.upperTheta2, servoOffsets.lb_theta2);
  setAngle(servoId.lb_theta3, currentPoseAngle.lb_theta3, defaultDirection.lb_theta3, defaultLimits.lowerTheta3, defaultLimits.upperTheta3, servoOffsets.lb_theta3);
  setAngle(servoId.rb_theta1, currentPoseAngle.rb_theta1, defaultDirection.rb_theta1, defaultLimits.lowerTheta1, defaultLimits.upperTheta1, servoOffsets.rb_theta1);
  setAngle(servoId.rb_theta2, currentPoseAngle.rb_theta2, defaultDirection.rb_theta2, defaultLimits.lowerTheta2, defaultLimits.upperTheta2, servoOffsets.rb_theta2);
  setAngle(servoId.rb_theta3, currentPoseAngle.rb_theta3, defaultDirection.rb_theta3, defaultLimits.lowerTheta3, defaultLimits.upperTheta3, servoOffsets.rb_theta3);
}

// Convert float angle to pwm, needs the forward direction of the servo.
int ServoClass::angleToPWM(bool direction, float input) {
  if (direction) return map(input, -90, 90, 400, 2000);
  return map(input, -90, 90, 2000, 400);
};

// Keeps angle between upper and lower limits.
float ServoClass::filterLimits(float inputValue, float lowerLimit, float upperLimit) {
  if (inputValue < lowerLimit) return lowerLimit;
  else if (inputValue > upperLimit)
    return upperLimit;
  else
    return inputValue;
};

// Pulse widths are handled everywhere in counts at 200 Hz (see YERTLE_PWM_HZ in
// yertle config.h); these convert to and from the PCA9685's real register value.
static void writeChannel(int channel, uint16_t counts200) {
  uint32_t raw = ((uint32_t)counts200 * YERTLE_PWM_HZ + 100) / 200;
  ServoDriver.set_channel_value(channel, (uint16_t)raw);
}

static uint16_t readChannel(int channel) {
  uint32_t raw = ServoDriver.get_channel_value(channel);
  return (uint16_t)((raw * 200 + YERTLE_PWM_HZ / 2) / YERTLE_PWM_HZ);
}

// Keep a pulse width inside something a servo can survive. A wrong offset can
// otherwise drive the sum negative, wrap the unsigned register and command a
// wild angle. 0 passes through untouched - it means "no pulse".
uint16_t ServoClass::clampPWM(long pwm) {
  if (pwm == 0) return 0;
  if (pwm < YERTLE_PWM_MIN) return YERTLE_PWM_MIN;
  if (pwm > YERTLE_PWM_MAX) return YERTLE_PWM_MAX;
  return (uint16_t)pwm;
}

// Set servo angle.
void ServoClass::setAngle(int id, float angle, bool direction, float lowerLimit, float upperLimit, float offset) {
  // YERTLE_SERVO_REVERSE flips every joint at once for servos that turn the
  // other way from the original build's (see yertle config.h).
  bool dir = YERTLE_SERVO_REVERSE ? !direction : direction;
  writeChannel(id, clampPWM((long)offset + angleToPWM(dir, +filterLimits(angle, lowerLimit, upperLimit))));
}

// Drive one channel straight to a pulse width, bypassing IK, limits and
// offsets. This is how the servos get zeroed before the legs go on.
void ServoClass::setChannelRaw(int channel, int pwm) {
  if (channel < 0 || channel > 15) {
    Serial.println("[servo] channel out of range (0-15)");
    return;
  }
  uint16_t value = clampPWM(pwm);
  writeChannel(channel, value);
  Serial.println("[servo] channel " + String(channel) + " = " + String(value));
}

// Report every device answering on the I2C bus.
void ServoClass::scanI2C() {
  int found = 0;
  Serial.println("[i2c] scanning...");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.println("[i2c]   device at 0x" + String(addr, HEX));
      found++;
    }
  }
  Serial.println("[i2c] " + String(found) + " device(s). Expect 0x40 (PCA9685) and 0x68 (MPU9250).");
}

// Disable servos. <- not working
void ServoClass::killServos() {
  ServoDriver.set_channel_value(servoId.lf_theta1, 0);
  ServoDriver.set_channel_value(servoId.lf_theta2, 0);
  ServoDriver.set_channel_value(servoId.lf_theta3, 0);
  ServoDriver.set_channel_value(servoId.rf_theta1, 0);
  ServoDriver.set_channel_value(servoId.rf_theta2, 0);
  ServoDriver.set_channel_value(servoId.rf_theta3, 0);
  ServoDriver.set_channel_value(servoId.lb_theta1, 0);
  ServoDriver.set_channel_value(servoId.lb_theta2, 0);
  ServoDriver.set_channel_value(servoId.lb_theta3, 0);
  ServoDriver.set_channel_value(servoId.rb_theta1, 0);
  ServoDriver.set_channel_value(servoId.rb_theta2, 0);
  ServoDriver.set_channel_value(servoId.rb_theta3, 0);
}
// Send current position PWM data over serial (used when zeroing servos).
// The "PWM values:" prefix and the ordering are what YertleUI expects; the
// trailing newline is what lets its reader thread pick the line up at all.
void ServoClass::sendPWMData() {
  String val[12];
  val[0] = readChannel(servoId.lf_theta1);
  val[1] = readChannel(servoId.lf_theta2);
  val[2] = readChannel(servoId.lf_theta3);
  val[3] = readChannel(servoId.rf_theta1);
  val[4] = readChannel(servoId.rf_theta2);
  val[5] = readChannel(servoId.rf_theta3);
  val[6] = readChannel(servoId.lb_theta1);
  val[7] = readChannel(servoId.lb_theta2);
  val[8] = readChannel(servoId.lb_theta3);
  val[9] = readChannel(servoId.rb_theta1);
  val[10] = readChannel(servoId.rb_theta2);
  val[11] = readChannel(servoId.rb_theta3);
  Serial.println("PWM values: " + val[0] + " " + val[1] + " " + val[2] + " " + val[3] + " " + val[4] + " " + val[5] + " " + val[6] + " " + val[7] + " " + val[8] + " " + val[9] + " " + val[10] + " " + val[11]);
  Serial.println("[servo] order: lf1 lf2 lf3 rf1 rf2 rf3 lb1 lb2 lb3 rb1 rb2 rb3");
}

//Update fuctions for servos
void ServoClass::tick() {
  if (flag.newPoseAngleFlag) {  // <--- switched on in ROS task (extenally)
    moveToPose();
    flag.newPoseAngleFlag = false;
  }

  if (flag.killServosFlag) {
    killServos();
    flag.killServosFlag = false;
  }
  if (flag.newPoseCartesianFlag) {
    solveIk();
    moveToPose();
    flag.newPoseCartesianFlag = false;
  }
  if (flag.sendPWMDataFlag) {
    sendPWMData();
    flag.sendPWMDataFlag = false;
  }
  if (flag.setRawPWMFlag) {
    setChannelRaw(flag.rawPWMChannel, flag.rawPWMValue);
    flag.setRawPWMFlag = false;
  }
  if (flag.scanI2CFlag) {
    scanI2C();
    flag.scanI2CFlag = false;
  }
}

//Compute IK for single limb.
void ServoClass::Ik(float deltaX, float deltaY, float deltaZ, float& theta1, float& theta2, float& theta3) {
  if (deltaX == 0) { deltaX = 0.001; }
  if (deltaY == 0) { deltaY = 0.001; }
  if (deltaZ == 0) { deltaZ = 0.001; }

  float dirXY, dirZY, distanceXYZ = sqrt(sq(deltaY) + sq(deltaX) + sq(deltaZ));

  if (sgn(deltaX) == 1) {
    dirXY = -1 * (atan(deltaY / deltaX) - PI + (PI / 2));
  } else if (sgn(deltaX) == -1) {
    dirXY = -1 * (atan(deltaY / deltaX) + (PI / 2));
  }

  if (sgn(deltaZ) == 1) {
    dirZY = -1 * (atan(deltaY / deltaZ) - PI + (PI / 2));
  } else if (sgn(deltaZ) == -1) {
    dirZY = -1 * (atan(deltaY / deltaZ) + (PI / 2));
  }

  dirXY = 360 * (dirXY / (2 * PI));  // xy plane direction from 0,0
  dirZY = 360 * (dirZY / (2 * PI));  // xz plane direction from 0,0

  float legLen1 = 13, legLen2 = 13, legspan = distanceXYZ;
  float c = legLen1, a = legLen2, b = legspan;
  float ang1 = acos((sq(b) + sq(c) - sq(a)) / (2 * b * c));
  theta1 = dirZY;
  theta2 = dirXY - 360 * (ang1 / (2 * PI));  //  convert to deg
  theta3 = -dirXY + 180 - (360 * (ang1 / (2 * PI)) + 90);
}
// Compute Ik for all limbs using currentPoseAngle.
void ServoClass::solveIk() {
  Ik(poseCartesian.lf_x, poseCartesian.lf_y, poseCartesian.lf_z, currentPoseAngle.lf_theta1, currentPoseAngle.lf_theta2, currentPoseAngle.lf_theta3);
  Ik(poseCartesian.rf_x, poseCartesian.rf_y, poseCartesian.rf_z, currentPoseAngle.rf_theta1, currentPoseAngle.rf_theta2, currentPoseAngle.rf_theta3);
  Ik(poseCartesian.lb_x, poseCartesian.lb_y, poseCartesian.lb_z, currentPoseAngle.lb_theta1, currentPoseAngle.lb_theta2, currentPoseAngle.lb_theta3);
  Ik(poseCartesian.rb_x, poseCartesian.rb_y, poseCartesian.rb_z, currentPoseAngle.rb_theta1, currentPoseAngle.rb_theta2, currentPoseAngle.rb_theta3);
}

//Check sign of x float value.
int ServoClass::sgn(float x) {
  if (x < 0) { return -1; }
  if (x > 0) { return 1; }
  return 0;
}


CommClass::CommClass() {}

void CommClass::printBanner() {
  Serial.println();
  Serial.println("=====================================");
  Serial.println(" dot quadruped - ESP32 firmware");
  Serial.println(" based on Yertle by Jerome Graves");
  Serial.println(" serial console ready @ " + String(YERTLE_SERIAL_BAUD));
  Serial.println(" type ? for the command list");
  Serial.println("=====================================");
}

void CommClass::printHelp() {
  Serial.println("[help] commands (one per line):");
  Serial.println("  ?              this list");
  Serial.println("  v              status - hardware, WiFi, pose");
  Serial.println("  w              scan the I2C bus");
  Serial.println("  s <ch> <pwm>   drive one PCA9685 channel directly (zeroing)");
  Serial.println("  p              print the current PWM of all 12 servos");
  Serial.println("  k              cut all servo pulses");
  Serial.println("  d              go to the default (all-zero) joint angles");
  Serial.println("  a <12 angles>  set joint angles, deg: lf1 lf2 lf3 rf1 .. rb3");
  Serial.println("  f <12 coords>  set foot positions, cm: lf_x lf_y lf_z rf_x .. rb_z");
  Serial.println("  i              print one IMU reading");
  Serial.println("  c              calibrate the IMU (holds still, then figure-8)");
  Serial.println("  C <12 values>  load IMU bias/scale");
  Serial.println("[help] channels: lf1=15 lf2=11 lf3=7  rf1=14 rf2=10 rf3=6");
  Serial.println("[help]           lb1=13 lb2=9  lb3=5  rb1=12 rb2=8  rb3=4");
}

void CommClass::printStatus() {
  Serial.println("[status] PCA9685 : " + String(health.servoDriverOk ? "ok" : "NOT FOUND"));
  Serial.println("[status] MPU9250 : " + String(health.imuOk ? "ok" : (YERTLE_ENABLE_IMU ? "NOT FOUND" : "disabled")));
#if YERTLE_ENABLE_WIFI
  Serial.println("[status] WiFi    : " + String(health.wifiOk ? WiFi.localIP().toString() : "connecting to " + String(ssid)));
#else
  Serial.println("[status] WiFi    : disabled (YERTLE_ENABLE_WIFI 0)");
#endif
  Serial.println("[status] pwm     : " + String(YERTLE_PWM_HZ) + " Hz, clamp " + String(YERTLE_PWM_MIN) + ".." + String(YERTLE_PWM_MAX) + " counts");
  Serial.println("[status] angles  : " + String(currentPoseAngle.lf_theta1) + " " + String(currentPoseAngle.lf_theta2) + " " + String(currentPoseAngle.lf_theta3) + " " + String(currentPoseAngle.rf_theta1) + " " + String(currentPoseAngle.rf_theta2) + " " + String(currentPoseAngle.rf_theta3) + " " + String(currentPoseAngle.lb_theta1) + " " + String(currentPoseAngle.lb_theta2) + " " + String(currentPoseAngle.lb_theta3) + " " + String(currentPoseAngle.rb_theta1) + " " + String(currentPoseAngle.rb_theta2) + " " + String(currentPoseAngle.rb_theta3));
  Serial.println("[status] uptime  : " + String(millis() / 1000) + " s");
}

// Kick off an association attempt. Never waits for the result - serial has to
// stay usable whether or not there is an access point in the room.
void CommClass::beginWiFi() {
  lastWiFiAttempt = millis();
  WiFi.mode(WIFI_STA);
#if YERTLE_USE_STATIC_IP
  IPAddress primaryDNS(8, 8, 8, 8);
  IPAddress secondaryDNS(8, 8, 4, 4);
  if (!WiFi.config(local_IP, gateway, subnet, primaryDNS, secondaryDNS)) {
    Serial.println("[comms] static IP config failed, falling back to DHCP");
  }
#endif
  WiFi.begin(ssid, password);
  WiFi.setSleep(false);
  Serial.println("[comms] WiFi associating with " + String(ssid) + " in the background");
}

// Called every loop: opens the sockets on the rising edge of a connection and
// retries a dropped one, without ever blocking.
void CommClass::serviceWiFi() {
  bool up = (WiFi.status() == WL_CONNECTED);

  if (up && !health.wifiOk) {
    health.wifiOk = true;
    Serial.println("[comms] WiFi up, IP " + WiFi.localIP().toString());
    udpClient.connect(host_IP, YERTLE_UDP_TX_PORT);
    if (udpServer.listen(YERTLE_UDP_RX_PORT)) {
      udpServer.onPacket([](AsyncUDPPacket packet) {
        InputDataString = String((const char*)packet.data(), packet.length());
        flag.gotUdpDataFlag = true;
      });
      Serial.println("[comms] UDP listening on " + String(YERTLE_UDP_RX_PORT));
    }
  } else if (!up && health.wifiOk) {
    health.wifiOk = false;
    Serial.println("[comms] WiFi lost");
  } else if (!up && (millis() - lastWiFiAttempt > YERTLE_WIFI_RETRY_MS)) {
    beginWiFi();
  }
}

//Initialisation of Com Class
void CommClass::start() {
  printBanner();
#if YERTLE_ENABLE_WIFI
  beginWiFi();
#else
  Serial.println("[comms] WiFi disabled - serial only");
#endif
  printStatus();
}

// Accumulate serial bytes until a newline, then act. Non-blocking, and
// tolerant of a command arriving split across several reads - which is what
// Serial.readString() with a 10 ms timeout used to get wrong.
void CommClass::readSerialLine() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        flag.gotSerialDataFlag = true;
        DecodeInputString(serialLine);
        serialLine = "";
      }
    } else if (serialLine.length() < 200) {
      serialLine += c;
    }
  }
}

// Uppate loop of commclass
void CommClass::listen() {
#if YERTLE_ENABLE_WIFI
  serviceWiFi();
#endif

  readSerialLine();

  if (flag.gotUdpDataFlag) {
    DecodeInputString(InputDataString);
    flag.gotUdpDataFlag = false;
  }

  if (flag.sendIMUDataFlag) {
    Serial.println("[imu] rot xyz: " + String(imuData.rotX) + " " + String(imuData.rotY) + " " + String(imuData.rotZ) + "   mag xyz: " + String(imuData.magX) + " " + String(imuData.magY) + " " + String(imuData.magZ));
    flag.sendIMUDataFlag = false;
  }

  if (flag.sendConfigDataFlag) {
    String configLine = "c " + String(imuConfig.magXbias) + " " + String(imuConfig.magYbias) + " " + String(imuConfig.magZbias) + " " + String(imuConfig.rotXbias) + " " + String(imuConfig.rotYbias) + " " + String(imuConfig.rotZbias) + " " + String(imuConfig.accXbias) + " " + String(imuConfig.accYbias) + " " + String(imuConfig.accZbias) + " " + String(imuConfig.magXscale) + " " + String(imuConfig.magYscale) + " " + String(imuConfig.magZscale) + " ewq";
    Serial.println(configLine);
    if (health.wifiOk) udpClient.print(configLine);
    flag.sendConfigDataFlag = false;
  }

  // Telemetry only goes out once there is somewhere to send it. YertleUI stops
  // sending while it has unread serial bytes, so this never streams to serial
  // unless it is explicitly asked for.
  if (health.wifiOk) {
    udpClient.print("m " + String(imuData.magX) + " " + String(imuData.magY) + " " + String(imuData.magZ) + " ewq");
    udpClient.print("r " + String(imuData.rotX) + " " + String(imuData.rotY) + " " + String(imuData.rotZ) + " ewq");
  }
#if YERTLE_SERIAL_STREAM_IMU
  Serial.println("r " + String(imuData.rotX) + " " + String(imuData.rotY) + " " + String(imuData.rotZ) + " ewq");
#endif
}


// Convert input string to data (currentPoseAngle, poseCartesian)
void CommClass::DecodeInputString(String InputString) {
  if (InputString.charAt(0) == 'a') {
    currentPoseAngle.lf_theta1 = parseString(InputString, ' ', 1).toFloat();
    currentPoseAngle.lf_theta2 = parseString(InputString, ' ', 2).toFloat();
    currentPoseAngle.lf_theta3 = parseString(InputString, ' ', 3).toFloat();
    currentPoseAngle.rf_theta1 = parseString(InputString, ' ', 4).toFloat();
    currentPoseAngle.rf_theta2 = parseString(InputString, ' ', 5).toFloat();
    currentPoseAngle.rf_theta3 = parseString(InputString, ' ', 6).toFloat();
    currentPoseAngle.lb_theta1 = parseString(InputString, ' ', 7).toFloat();
    currentPoseAngle.lb_theta2 = parseString(InputString, ' ', 8).toFloat();
    currentPoseAngle.lb_theta3 = parseString(InputString, ' ', 9).toFloat();
    currentPoseAngle.rb_theta1 = parseString(InputString, ' ', 10).toFloat();
    currentPoseAngle.rb_theta2 = parseString(InputString, ' ', 11).toFloat();
    currentPoseAngle.rb_theta3 = parseString(InputString, ' ', 12).toFloat();
    flag.newPoseAngleFlag = true;
  }
  if (InputString.charAt(0) == 'd') {
    currentPoseAngle.lf_theta1 = defaultPoseAngle.lf_theta1;
    currentPoseAngle.lf_theta2 = defaultPoseAngle.lf_theta2;
    currentPoseAngle.lf_theta3 = defaultPoseAngle.lf_theta3;
    currentPoseAngle.rf_theta1 = defaultPoseAngle.rf_theta1;
    currentPoseAngle.rf_theta2 = defaultPoseAngle.rf_theta2;
    currentPoseAngle.rf_theta3 = defaultPoseAngle.rf_theta3;
    currentPoseAngle.lb_theta1 = defaultPoseAngle.lb_theta1;
    currentPoseAngle.lb_theta2 = defaultPoseAngle.lb_theta2;
    currentPoseAngle.lb_theta3 = defaultPoseAngle.lb_theta3;
    currentPoseAngle.rb_theta1 = defaultPoseAngle.rb_theta1;
    currentPoseAngle.rb_theta2 = defaultPoseAngle.rb_theta2;
    currentPoseAngle.rb_theta3 = defaultPoseAngle.rb_theta3;
    flag.newPoseAngleFlag = true;
  }
  if (InputString.charAt(0) == 'f') {
    poseCartesian.lf_x = parseString(InputString, ' ', 1).toFloat();
    poseCartesian.lf_y = 15 + parseString(InputString, ' ', 2).toFloat();
    poseCartesian.lf_z = parseString(InputString, ' ', 3).toFloat();
    poseCartesian.rf_x = parseString(InputString, ' ', 4).toFloat();
    poseCartesian.rf_y = 15 + parseString(InputString, ' ', 5).toFloat();
    poseCartesian.rf_z = parseString(InputString, ' ', 6).toFloat();
    poseCartesian.lb_x = parseString(InputString, ' ', 7).toFloat();
    poseCartesian.lb_y = 15 + parseString(InputString, ' ', 8).toFloat();
    poseCartesian.lb_z = parseString(InputString, ' ', 9).toFloat();
    poseCartesian.rb_x = parseString(InputString, ' ', 10).toFloat();
    poseCartesian.rb_y = 15 + parseString(InputString, ' ', 11).toFloat();
    poseCartesian.rb_z = parseString(InputString, ' ', 12).toFloat();
    flag.newPoseCartesianFlag = true;
  }
  if (InputString.charAt(0) == 'k') {
    flag.killServosFlag = true;
  }
  if (InputString.charAt(0) == 'i') {
    flag.getIMUDataFlag = true;
    flag.sendIMUDataFlag = true;
  }
  if (InputString.charAt(0) == '?' || InputString.charAt(0) == 'h') {
    printHelp();
  }
  if (InputString.charAt(0) == 'v') {
    printStatus();
  }
  if (InputString.charAt(0) == 'w') {
    flag.scanI2CFlag = true;
  }
  // s <channel> <pwm> - drive one channel directly, for zeroing servos.
  if (InputString.charAt(0) == 's') {
    String chToken = parseString(InputString, ' ', 1);
    String pwmToken = parseString(InputString, ' ', 2);
    if (chToken.length() == 0 || pwmToken.length() == 0) {
      Serial.println("[servo] usage: s <channel 0-15> <pwm counts, 0 = off>");
    } else {
      flag.rawPWMChannel = chToken.toInt();
      flag.rawPWMValue = pwmToken.toInt();
      flag.setRawPWMFlag = true;
    }
  }
  if (InputString.charAt(0) == 'p') {
    flag.sendPWMDataFlag = true;
  }
  if (InputString.charAt(0) == 'c') {
    flag.configMagnetFlag = true;
  }
  if (InputString.charAt(0) == 'C') {
    imuConfig.magXbias  = parseString(InputString, ' ', 1).toFloat();
    imuConfig.magYbias  = parseString(InputString, ' ', 2).toFloat();
    imuConfig.magZbias  = parseString(InputString, ' ', 3).toFloat();
    imuConfig.rotXbias  = parseString(InputString, ' ', 4).toFloat();
    imuConfig.rotYbias  = parseString(InputString, ' ', 5).toFloat();
    imuConfig.rotZbias  = parseString(InputString, ' ', 6).toFloat();
    imuConfig.accXbias  = parseString(InputString, ' ', 7).toFloat();
    imuConfig.accYbias  = parseString(InputString, ' ', 8).toFloat();
    imuConfig.accZbias  = parseString(InputString, ' ', 9).toFloat();
    imuConfig.magXscale = parseString(InputString, ' ', 10).toFloat();
    imuConfig.magYscale = parseString(InputString, ' ', 11).toFloat();
    imuConfig.magZscale = parseString(InputString, ' ', 12).toFloat();
    flag.updateIMUConfigFlag = true;
    Serial.println("[imu] config updated");
    if (health.wifiOk) udpClient.print("--modifed IMU config");
  }
}

// Convert input string to  string array.
String CommClass::parseString(String data, char separator, int index) {
  int found = 0;
  int strIndex[] = { 0, -1 };
  int maxIndex = data.length() - 1;

  for (int i = 0; i <= maxIndex && found <= index; i++) {
    if (data.charAt(i) == separator || i == maxIndex) {
      found++;
      strIndex[0] = strIndex[1] + 1;
      strIndex[1] = (i == maxIndex) ? i + 1 : i;
    }
  }

  return found > index ? data.substring(strIndex[0], strIndex[1]) : "";
}

SensorClass::SensorClass() {}

void SensorClass::start() {
#if YERTLE_ENABLE_IMU
  mpu.setMagneticDeclination(30);
  health.imuOk = mpu.setup(0x68);
  if (health.imuOk) {
    Serial.println("[imu] MPU9250 found at 0x68");
  } else {
    Serial.println("[imu] MPU9250 NOT responding - continuing without it");
  }
  delay(2000);
#else
  Serial.println("[imu] disabled (YERTLE_ENABLE_IMU 0)");
#endif
}

// Calibrate IMU for GYRO.
void SensorClass::calibrate() {
  Serial.println("hold still  in 3,2,1 !!");
  delay(2000);
  mpu.calibrateAccelGyro();
  Serial.println("done !!");

}
// Calibrate IMU for Magnometer.
void SensorClass::calibrateMag() {
  Serial.println("move around in fig of 8 in 3,2,1 !!");
  delay(3000);
  mpu.calibrateMag();
  Serial.println("done !!");
}

void SensorClass::tick() {

  if (!health.imuOk) return;  // nothing on the bus - don't stall the servo loop

  if (mpu.update()) {
        imuData.rotX = mpu.getYaw();
        imuData.rotY = mpu.getPitch();
        imuData.rotZ = mpu.getRoll();
    }

  
  if (flag.configMagnetFlag) {
    calibrate();
    calibrateMag();
    imuConfig.accXbias  = mpu.getAccBiasX() ;
    imuConfig.accYbias  = mpu.getAccBiasY() ;
    imuConfig.accZbias  = mpu.getAccBiasZ() ;
    imuConfig.rotXbias  = mpu.getGyroBiasX();
    imuConfig.rotYbias  = mpu.getGyroBiasY();
    imuConfig.rotZbias  = mpu.getGyroBiasZ();
    imuConfig.magXbias  = mpu.getMagBiasX() ;
    imuConfig.magYbias  = mpu.getMagBiasY() ;
    imuConfig.magZbias  = mpu.getMagBiasZ() ;
    imuConfig.magXscale = mpu.getMagScaleX();
    imuConfig.magYscale = mpu.getMagScaleY();
    imuConfig.magZscale = mpu.getMagScaleZ();
    flag.sendConfigDataFlag = true;
    flag.configMagnetFlag =false;
  }

  if (flag.updateIMUConfigFlag){
    mpu.setAccBias(imuConfig.accXbias,imuConfig.accYbias,imuConfig.accZbias);
    mpu.setGyroBias(imuConfig.rotXbias,imuConfig.rotYbias,imuConfig.rotZbias);
    mpu.setMagBias(imuConfig.magXbias,imuConfig.magYbias,imuConfig.magZbias);
    mpu.setMagScale(imuConfig.magXscale,imuConfig.magYscale,imuConfig.magZscale);
    flag.updateIMUConfigFlag = false;
  }

}