#pragma once
#include <Wire.h>
constexpr int BMI160_OK = 0;
constexpr uint8_t BMI160_CHIP_ID_ADDR = 0x00, BMI160_GYRO_DATA_ADDR = 0x0C;
constexpr uint8_t BMI160_ACCEL_RANGE_ADDR = 0x41, BMI160_ACCEL_RANGE_MASK = 0x0F;
constexpr uint8_t BMI160_GYRO_RANGE_ADDR = 0x43, BMI160_GYRO_RANGE_MSK = 0x07;
constexpr uint8_t BMI160_GYRO_RANGE_2000_DPS = 0x00;
constexpr uint8_t BMI160_CHIP_ID = 0xD1, BMI160_ACCEL_RANGE_2G = 0x03;

// Like the real library, it reports success even when nothing was read.
struct DFRobot_BMI160 {
  int I2cInit(int8_t) {
    if (chip.fault == FakeImu::NONE) chip.awake = true;
    return BMI160_OK;
  }
  int getAccelGyroData(int16_t* out) {
    Wire.write(BMI160_GYRO_DATA_ADDR);
    Wire.requestFrom(0x68, 12);
    for (int i = 0; i < 6; i++) { const int lo = Wire.read(); out[i] = (int16_t)(Wire.read() << 8 | (lo & 0xFF)); }
    return BMI160_OK;
  }
};
