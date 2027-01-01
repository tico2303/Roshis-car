#pragma once
#include <Arduino.h>
#include <atomic>
#include "i2c_bus.h"
#include "i2c_sensor.h"

// Runs the I2C sensors in their own task, away from the motor control loop.
//
// When an I2C line is stuck, the ESP32 driver waits at least 1 s per transfer and ignores
// Wire's timeout. In loop() that froze the motor safety timeout as well.
//
// Each sensor is handed back and forth: the task polls it until it has a reading, then does
// not touch it again until loop() has published that reading. No locks, so loop() never waits.
template <size_t N>
class SensorTask {
public:
  enum Health : int8_t { UNKNOWN = -1, FAILED = 0, WORKING = 1 };

  SensorTask(I2CBus& bus, I2CSensor* const (&sensors)[N]) : _bus(bus) {
    for (size_t i = 0; i < N; i++) _slots[i].sensor = sensors[i];
  }

  // Core 0: loop() runs on core 1.
  bool start() {
    return xTaskCreatePinnedToCore(run_, "sensors", 4096, this, 1, nullptr, 0) == pdPASS;
  }

  // ---- Called by the task ----
  void beginAll() {
    for (Slot& s : _slots) {
      s.sensor->begin(_bus);
      s.health = s.sensor->ok() ? WORKING : FAILED;
    }
  }

  void pollAll() {
    for (Slot& s : _slots) {
      if (s.ready) continue;  // loop() has it
      const bool fresh = s.sensor->poll();
      s.health = s.sensor->ok() ? WORKING : FAILED;
      if (fresh) s.ready = true;
    }
  }

  // ---- Called by loop(); never waits ----
  // onHealth(name, working) is called when a sensor starts or stops working.
  template <typename OnHealth>
  void publish(Protocol& proto, OnHealth onHealth) {
    for (Slot& s : _slots) {
      const int8_t health = s.health;
      if (health != s.reported) {
        s.reported = health;
        onHealth(s.sensor->name(), health == WORKING);
      }
      if (s.ready) {
        s.sensor->publish(proto);
        s.ready = false;
      }
    }
  }

private:
  struct Slot {
    I2CSensor* sensor = nullptr;
    std::atomic<bool> ready{false};
    std::atomic<int8_t> health{UNKNOWN};
    int8_t reported = UNKNOWN;  // loop() only
  };

  static void run_(void* arg) {
    SensorTask* self = static_cast<SensorTask*>(arg);
    self->beginAll();
    for (;;) {
      self->pollAll();
      delay(10);
    }
  }

  I2CBus& _bus;
  Slot _slots[N];
};
