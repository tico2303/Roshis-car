#pragma once
#include <Wire.h>
namespace RobotConfig {
struct I2CBusConfig {
  TwoWire* wire;
  int sda, scl;
  uint32_t hz;
  bool hasPins;
};
}
