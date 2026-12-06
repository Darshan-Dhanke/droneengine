#include "imu.h"
#include "config.h"
#include <Wire.h>

static const uint8_t MPU_ADDR = 0x68;
static const float GYRO_LSB_PER_DPS = 65.5f;  // +-500 dps
static const float ACC_LSB_PER_G = 8192.0f;   // +-4 g

static float gbx = 0, gby = 0, gbz = 0;  // gyro bias (raw)
static float rollEst = 0, pitchEst = 0;
static bool havePrior = false;

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readRaw(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  ax = (b[0] << 8) | b[1];
  ay = (b[2] << 8) | b[3];
  az = (b[4] << 8) | b[5];
  // b[6..7] = temperature
  gx = (b[8] << 8) | b[9];
  gy = (b[10] << 8) | b[11];
  gz = (b[12] << 8) | b[13];
  return true;
}

bool imuBegin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  if (!writeReg(0x6B, 0x01)) return false;  // wake up, clock = gyro X PLL
  delay(50);
  writeReg(0x1A, 0x03);  // DLPF ~44 Hz: cuts motor vibration
  writeReg(0x19, 0x00);  // sample rate = 1 kHz / (1+0)
  writeReg(0x1B, 0x08);  // gyro +-500 dps
  writeReg(0x1C, 0x08);  // accel +-4 g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);      // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((int)MPU_ADDR, 1);
  uint8_t who = Wire.read();
  return who == 0x68 || who == 0x70 || who == 0x72;  // clones report other IDs
}

bool imuCalibrate(int samples) {
  double sx = 0, sy = 0, sz = 0;
  int ok = 0;
  for (int i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRaw(ax, ay, az, gx, gy, gz)) { sx += gx; sy += gy; sz += gz; ok++; }
    delay(2);
  }
  if (ok < samples / 2) return false;
  gbx = sx / ok; gby = sy / ok; gbz = sz / ok;
  havePrior = false;
  return true;
}

bool imuUpdate(float dt, Attitude& a) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!readRaw(ax, ay, az, gx, gy, gz)) return false;

  float fx = ax / ACC_LSB_PER_G, fy = ay / ACC_LSB_PER_G, fz = az / ACC_LSB_PER_G;
  float rx = (gx - gbx) / GYRO_LSB_PER_DPS;   // about the right-pointing X axis
  float ry = (gy - gby) / GYRO_LSB_PER_DPS;   // about the forward-pointing Y axis
  float rz = (gz - gbz) / GYRO_LSB_PER_DPS;   // about the up-pointing Z axis

  // Rates in drone terms
  a.rollRate  = IMU_ROLL_SIGN  *  ry;   // + rotation about +Y = right side down
  a.pitchRate = IMU_PITCH_SIGN *  rx;   // + rotation about +X = nose up
  a.yawRate   = IMU_YAW_SIGN   * -rz;   // nose right = rotation about -Z

  // Angles from gravity
  float accRoll  = IMU_ROLL_SIGN  * atan2f(-fx, sqrtf(fy * fy + fz * fz)) * RAD_TO_DEG;
  float accPitch = IMU_PITCH_SIGN * atan2f( fy, sqrtf(fx * fx + fz * fz)) * RAD_TO_DEG;

  if (!havePrior) { rollEst = accRoll; pitchEst = accPitch; havePrior = true; }
  rollEst  = COMP_ALPHA * (rollEst  + a.rollRate  * dt) + (1 - COMP_ALPHA) * accRoll;
  pitchEst = COMP_ALPHA * (pitchEst + a.pitchRate * dt) + (1 - COMP_ALPHA) * accPitch;
  a.roll = rollEst;
  a.pitch = pitchEst;
  return true;
}
