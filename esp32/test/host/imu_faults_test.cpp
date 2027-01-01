// Runs the real IMU, I2C bus and sensor task code against an IMU that fails in different ways.
// Run with: esp32/test/host/run.sh
#include <Arduino.h>
#include <Wire.h>
#include "protocol.h"
#include "bmi160_imu.h"
#ifndef OLD_FIRMWARE
#include "sensor_task.h"
#endif

FakeImu chip;
TwoWire Wire;
static int clocks = 0;

void pinMode(int, int) {}
void digitalWrite(int pin, int level) {
  if (pin == 22 && level == LOW && ++clocks >= 5 && chip.clocksFree) chip.fault = FakeImu::NONE;
}
int digitalRead(int pin) { return pin == 21 && chip.fault == FakeImu::LINE_STUCK ? LOW : HIGH; }

static I2CBus bus({&Wire, 21, 22, 100000, true});
static Bmi160Imu imu;
static Protocol proto;
static int failures = 0, lost = 0, regained = 0;

#ifdef OLD_FIRMWARE
static void startSensors() { imu.begin(bus); }
static void loopSensors() { if (imu.poll()) imu.publish(proto); }
#else
static I2CSensor* sensors[] = {&imu};
static SensorTask<1> task(bus, sensors);
static void startSensors() { task.start(); }
static void loopSensors() {
  task.publish(proto, [](const char*, bool working) { working ? regained++ : lost++; });
}
#endif

static void check(bool ok, const char* what) {
  printf("    %s  %s\n", ok ? "ok  " : "FAIL", what);
  if (!ok) failures++;
}

struct Result { uint32_t slowest; size_t sent, wrong; };

// loop() for a while: how long was it ever held up, and what was sent?
static Result run(uint32_t ms) {
  Result r{0, 0, 0};
  proto.accelZ.clear();
  proto.gyroZ.clear();
  const uint32_t end = millis() + ms;
  for (uint32_t last = millis(); last < end;) {
    loopSensors();
    delay(1);
    const uint32_t now = millis();
    if (now - last > r.slowest) r.slowest = now - last;
    last = now;
  }
  r.sent = proto.accelZ.size();
  for (float z : proto.accelZ) if (z < 9.7f || z > 9.9f) r.wrong++;
  printf("    loop held up at most %u ms, %zu IMU messages, %zu wrong\n", r.slowest, r.sent, r.wrong);
  return r;
}

static void faultCase(const char* name, int fault, bool powerLost) {
  printf("%s\n", name);
  lost = regained = 0;
  if (powerLost) chip.awake = false;
  chip.fault = fault;
  Result r = run(3500);
  check(r.slowest < 100, "the motor loop keeps running");
  check(r.wrong == 0, "no made-up IMU values are sent");
#ifndef OLD_FIRMWARE
  check(lost >= 1, "the Pi is told that the IMU stopped");
#endif
  chip.fault = FakeImu::NONE;
  run(3500);
  r = run(1000);
  check(r.sent >= 8 && r.wrong == 0, "the IMU works again once the fault is gone");
}

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  printf("healthy\n");
  startSensors();
  run(300);
  Result r = run(1500);
  check(r.sent >= 12 && r.wrong == 0 && r.slowest < 100, "10 correct messages a second");
  // Datasheet: 16.4 counts per deg/s at the 2000 deg/s range. 1434 / 16.4 = 87.4 deg/s.
  const float turn = proto.gyroZ.empty() ? 0 : proto.gyroZ.back() * 180 / PI;
  printf("    turning at 87.4 deg/s is reported as %.1f deg/s\n", turn);
  check(turn > 87 && turn < 88, "turn rate is correct");

  faultCase("a wire is stuck low", FakeImu::LINE_STUCK, false);
  faultCase("transfers stall although the wires look fine", FakeImu::STALLS, false);
  faultCase("the IMU does not answer", FakeImu::NO_ANSWER, false);
  faultCase("the data wire is off", FakeImu::ALL_ONES, false);

  printf("the IMU loses power for a moment\n");
  chip.awake = false;
  run(3500);
  r = run(1000);
  check(r.sent >= 8 && r.wrong == 0, "it is set up again by itself");

  printf("the IMU holds the data wire until it is clocked free\n");
  clocks = 0;
  chip.clocksFree = true;
  chip.fault = FakeImu::LINE_STUCK;
  run(3500);
  r = run(1000);
  check(r.sent >= 8 && r.wrong == 0, "the bus reset frees it");

  printf(failures ? "%d FAILED\n" : "ALL PASS\n", failures);
  fflush(stdout);
  _Exit(failures ? 1 : 0);
}
