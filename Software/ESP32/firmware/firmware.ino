/*
* dot Quadruped Robot - Firmware for ESP32
* Based on Yertle (https://github.com/Jerome-Graves/yertle)
* 
* Written by Jerome Graves
* 2022
* Jeromegraves.com    
*/
#include "yertle lib.h"
#include "yertle config.h"
#include <Wire.h>

TaskHandle_t Task1;
TaskHandle_t Task2;

ServoClass Servos;
CommClass Comms;
SensorClass Sensors;



const TickType_t hardwareDelay = 10 / portTICK_PERIOD_MS;
const TickType_t commDelay = 10 / portTICK_PERIOD_MS;

void setup() {
  Serial.begin(YERTLE_SERIAL_BAUD);
  Serial.setTimeout(10);
  delay(200);  // let a USB serial console attach before the banner goes out

  // begin() first: the ESP32 core resets the bus clock inside it.
  Wire.begin();
  Wire.setClock(YERTLE_I2C_HZ);
  delay(500);

  xTaskCreatePinnedToCore(hardwareTask, "Task1",5000,NULL,2, &Task1,1);
  delay(500);

  xTaskCreatePinnedToCore(commTask, "Task2",5000,NULL,1, &Task2, 0);
  delay(500);
}

//  This task that controls I2C , servos , sesors.

void hardwareTask(void* parameter) {
  Serial.print("\nHardwareTask is running on core ");
  Serial.println(xPortGetCoreID());

  Sensors.start();
  Servos.start();
  Servos.tick();
  
  for (;;) {
    Servos.tick();
    Sensors.tick();
    vTaskDelay(hardwareDelay);
  }
}


//  This task that contols wifi, serial.
void commTask(void* parameter) {
  Serial.print("\ncommTask is running on core ");
  Serial.println(xPortGetCoreID());
  Comms.start();
  for (;;) {
    Comms.listen();
    vTaskDelay(commDelay);
  }
}

void loop(){};