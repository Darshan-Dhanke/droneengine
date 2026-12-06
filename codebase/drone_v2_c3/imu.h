// MPU-6050 over I2C, raw registers (no library needed).
// Axis convention (see config.h): module flat, Y arrow to the front, X arrow to the right.
#pragma once
#include <Arduino.h>

struct Attitude {
  float roll;       // deg, + = right side down
  float pitch;      // deg, + = nose up
  float rollRate;   // deg/s
  float pitchRate;  // deg/s
  float yawRate;    // deg/s, + = nose turning right
};

bool imuBegin();                 // returns false if the MPU-6050 does not answer
bool imuCalibrate(int samples);  // keep the drone still; averages gyro bias
bool imuUpdate(float dt, Attitude& a);
