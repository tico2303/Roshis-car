//i2c_bus.h
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "robot_config.h"
class I2CBus {
public:


  explicit I2CBus(const RobotConfig::I2CBusConfig& cfg) : _cfg(cfg) {}

  bool begin();
  void end();

  TwoWire& wire() { return *_cfg.wire; }
  uint32_t hz() const { return _cfg.hz; }

  void setClock(uint32_t hz);

  // Debug / bring-up helper
  void scan(Stream& out);

  // False when a line is stuck low: a transfer would block for 1 s (ESP32 driver limit).
  // Only meaningful between transfers, from the task that uses the bus.
  bool linesIdle() const;

  // Recovery helpers
  bool clearStuckBus();  // SCL pulses if SDA stuck low
  bool recover();        // end(), clearStuckBus(), begin()

private:
  RobotConfig::I2CBusConfig _cfg;

  void sclPulseClear_(); // internal helper
};