#pragma once
#include <Arduino.h>
#include <DFRobot_BMI160.h>
#include "i2c_bus.h"
#include "i2c_sensor.h"

struct Bmi160Reading {
  float ax, ay, az;   // m/s²
  float gx, gy, gz;   // rad/s
  uint32_t ts_ms;
};

class Bmi160Imu : public I2CSensor {
public:
  explicit Bmi160Imu(int8_t addr = 0x68) : _addr(addr) {}

  const char* name() const override { return "bmi160"; }

  bool begin(I2CBus& bus) override {
    _bus = &bus;
    _failures = 0;
    _lastRecoverMs = millis();
    _ok = initChip_();
    return _ok;
  }

  void end() override { _ok = false; }

  bool poll() override {
    if (!_bus) return false;

    uint32_t now = millis();
    if ((int32_t)(now - _nextPollMs) < 0) return false;
    _nextPollMs = now + _periodMs;

    if (!_ok) {
      if (now - _lastRecoverMs >= RECOVER_PERIOD_MS) recover_();
      return false;
    }

    int16_t accelGyro[6];
    if (!readAccelGyro_(accelGyro)) {
      if (++_failures >= MAX_FAILURES) _ok = false;  // recovered by a later poll
      return false;
    }
    _failures = 0;

    // Library returns raw 16-bit values
    // Ranges set by the library and confirmed in initChip_(): accel ±2g, gyro ±2000 dps
    constexpr float ACC_SCALE = 9.80665f * 2.0f / 32768.0f;  // ±2g -> m/s²
    constexpr float GYR_SCALE = (2000.0f / 32768.0f) * (PI / 180.0f); // ±2000dps -> rad/s

    _last.gx = accelGyro[0] * GYR_SCALE;
    _last.gy = accelGyro[1] * GYR_SCALE;
    _last.gz = accelGyro[2] * GYR_SCALE;
    _last.ax = accelGyro[3] * ACC_SCALE;
    _last.ay = accelGyro[4] * ACC_SCALE;
    _last.az = accelGyro[5] * ACC_SCALE;
    _last.ts_ms = now;

    _hasNew = true;
    return true;
  }

  bool ok() const override { return _ok; }

  // Publish IMU data as NDJSON sensor packet.
  // Format matches ROS2 sensor_msgs/Imu field names.
  bool publish(Protocol& proto) override {
    if (!_hasNew) return false;
    _hasNew = false;

    JsonDocument doc;
    proto.sendSensorPacketBegin(doc, _last.ts_ms);

    JsonObject data = doc["data"].as<JsonObject>();
    data["sensor"] = "imu";

    // Linear acceleration (m/s²) - maps to sensor_msgs/Imu.linear_acceleration
    JsonObject lin = data["linear_acceleration"].to<JsonObject>();
    lin["x"] = serialized(String(_last.ax, 4));
    lin["y"] = serialized(String(_last.ay, 4));
    lin["z"] = serialized(String(_last.az, 4));

    // Angular velocity (rad/s) - maps to sensor_msgs/Imu.angular_velocity
    JsonObject ang = data["angular_velocity"].to<JsonObject>();
    ang["x"] = serialized(String(_last.gx, 4));
    ang["y"] = serialized(String(_last.gy, 4));
    ang["z"] = serialized(String(_last.gz, 4));

    proto.sendSensorPacketEnd(doc);
    return true;
  }

  void setPeriodMs(uint32_t ms) { _periodMs = ms; }
  const Bmi160Reading& last() const { return _last; }
  bool hasNew() const { return _hasNew; }

private:
  static constexpr uint8_t MAX_FAILURES = 3;
  static constexpr uint32_t RECOVER_PERIOD_MS = 2000;

  // The DFRobot library reports success even when a transfer fails, which turned into
  // made-up readings. So it only configures the chip; every read here is checked.
  bool readRegs_(uint8_t reg, uint8_t* out, size_t len) {
    if (!_bus->linesIdle()) return false;
    TwoWire& w = _bus->wire();
    w.beginTransmission((uint8_t)_addr);
    w.write(reg);
    if (w.endTransmission(false) != 0) return false;
    if (w.requestFrom((uint16_t)_addr, len, true) != len) return false;
    for (size_t i = 0; i < len; i++) out[i] = (uint8_t)w.read();
    return true;
  }

  // Order: gyro x y z, accel x y z
  bool readAccelGyro_(int16_t* out) {
    uint8_t raw[12];
    if (!readRegs_(BMI160_GYRO_DATA_ADDR, raw, sizeof(raw))) return false;

    bool allOnes = true;
    for (uint8_t b : raw) allOnes = allOnes && b == 0xFF;
    if (allOnes) return false;  // nobody drove the data line

    for (int i = 0; i < 6; i++) {
      out[i] = (int16_t)((uint16_t)raw[2 * i + 1] << 8 | raw[2 * i]);
    }
    // No gravity on any axis: the chip lost power and is back in its sleep state.
    return out[3] != 0 || out[4] != 0 || out[5] != 0;
  }

  bool initChip_() {
    uint8_t v = 0;
    if (!readRegs_(BMI160_CHIP_ID_ADDR, &v, 1) || v != BMI160_CHIP_ID) return false;
    if (_bmi.I2cInit(_addr) != BMI160_OK) return false;
    // Confirm both ranges: poll() converts raw readings with them.
    if (!readRegs_(BMI160_ACCEL_RANGE_ADDR, &v, 1)) return false;
    if ((v & BMI160_ACCEL_RANGE_MASK) != BMI160_ACCEL_RANGE_2G) return false;
    if (!readRegs_(BMI160_GYRO_RANGE_ADDR, &v, 1)) return false;
    return (v & BMI160_GYRO_RANGE_MSK) == BMI160_GYRO_RANGE_2000_DPS;
  }

  void recover_() {
    _bus->recover();
    _ok = initChip_();
    _failures = 0;
    _lastRecoverMs = millis();
  }

  int8_t _addr;
  I2CBus* _bus = nullptr;
  DFRobot_BMI160 _bmi;
  bool _ok = false;
  bool _hasNew = false;
  uint8_t _failures = 0;
  uint32_t _lastRecoverMs = 0;

  uint32_t _periodMs = 100;  // 10Hz — reduced to diagnose USB-serial corruption
  uint32_t _nextPollMs = 0;

  Bmi160Reading _last{};
};
