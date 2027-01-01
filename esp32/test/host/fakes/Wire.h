#pragma once
#include <atomic>
#include "Arduino.h"

// The IMU and its two wires, with the ways they can fail.
struct FakeImu {
  enum Fault { NONE, LINE_STUCK, STALLS, NO_ANSWER, ALL_ONES };
  std::atomic<int> fault{NONE};
  std::atomic<bool> awake{false};     // false after losing power: readings are all zero
  std::atomic<bool> clocksFree{false};  // LINE_STUCK clears after clock pulses
};
extern FakeImu chip;

class TwoWire {
public:
  bool begin(int = 0, int = 0) { return true; }
  void end() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t) {}
  size_t write(uint8_t reg) { _reg = reg; return 1; }
  uint8_t endTransmission(bool stop = true) { return stop && !transfer_() ? 5 : 0; }
  size_t requestFrom(uint16_t, size_t len, bool = true) {
    _at = 0;
    _ok = transfer_();
    return _ok ? len : 0;
  }
  int read() {
    if (!_ok) return -1;
    if (chip.fault == FakeImu::ALL_ONES) return 0xFF;
    const int reg = _reg + _at++;
    if (reg == 0x00) return 0xD1;                  // chip ID
    if (reg == 0x41) return 0x03;                  // accelerometer range 2 g
    if (reg == 0x43) return 0x00;                  // gyro range 2000 deg/s, as the library sets
    if (reg == 0x10) return chip.awake ? 0x9A : 0;  // gyro z = 0x059A = 1434 = 87.5 deg/s
    if (reg == 0x11) return chip.awake ? 0x05 : 0;
    if (reg == 0x17) return chip.awake ? 0x40 : 0;  // accel z = 0x4000 = 1 g
    return 0;
  }

private:
  // Like the ESP32 driver: a transfer that cannot finish takes 1 s whatever Wire's timeout.
  bool transfer_() {
    const int fault = chip.fault;
    if (fault == FakeImu::LINE_STUCK || fault == FakeImu::STALLS) { delay(1000); return false; }
    return fault != FakeImu::NO_ANSWER;
  }
  uint8_t _reg = 0;
  int _at = 0;
  bool _ok = false;
};
extern TwoWire Wire;
