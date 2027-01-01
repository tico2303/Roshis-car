// ------------------------------------------------------------
// main.cpp
//
// ESP32 firmware for DARO robot.
// Listens for drv2 commands (differential drive) from Pi via NDJSON serial.
// Publishes encoder telemetry back to Pi for ROS2 odometry.
//
// Protocol messages:
//   Inbound:  {"type":"drv2","left":-1.0..1.0,"right":-1.0..1.0}
//   Outbound: {"type":"enc","t_ms":...,"left":{...},"right":{...}}
// ------------------------------------------------------------

#include <Arduino.h>

#include "robot_config.h"
#include "protocol.h"
#include "motor.h"
#include "drivebase.h"
#include "feeder.h"

#include "i2c_bus.h"
#include "i2c_sensor.h"
#include "sensor_task.h"
#include "tof/tof_manager.h"
#include "bmi160_imu.h"

#include <Bounce2.h>

// -------------------- Core subsystems --------------------

static Motor leftMotor;
static Motor rightMotor;
static DriveBase drive(leftMotor, rightMotor);

static Protocol proto(Serial);

static Feeder feeder(RobotConfig::feederConfig);

// -------------------- I2C + Sensors --------------------

static I2CBus i2c(RobotConfig::I2C);

static TofManager tof(RobotConfig::TOF_CFG, RobotConfig::TOF_CFG_COUNT);
static Bmi160Imu imu;

static I2CSensor* i2cSensors[] = {
  &tof,
  &imu,
  // &ina226,
};

static constexpr size_t I2C_SENSOR_COUNT =
  sizeof(i2cSensors) / sizeof(i2cSensors[0]);

// Reads the sensors on the other core, so a stuck I2C bus cannot delay the motors.
static SensorTask<I2C_SENSOR_COUNT> sensorTask(i2c, i2cSensors);

static void reportSensorHealth(const char* name, bool working) {
  proto.sendErr("debug", 0, name, working ? "OK" : "FAIL");
}

// -------------------- Control loop timing --------------------

static uint32_t lastUpdateMs = 0;

// Encoder telemetry publishes at a slower rate than the control loop
// to stay within 115200 baud bandwidth (~11,520 bytes/sec).
static constexpr uint32_t ENC_PUBLISH_PERIOD_MS = 100;  // 10Hz
static uint32_t lastEncPublishMs = 0;

// -------------------- Protocol callback: drv2 --------------------

static void handleDrive2(uint32_t seq, const Protocol::Drive2Cmd& cmd) {
  (void)seq;
  DriveCommand dcmd;
  dcmd.left_u  = cmd.left_u;
  dcmd.right_u = cmd.right_u;
  drive.setCommand(dcmd, millis());
}

// -------------------- Bumper switch --------------------

static Bounce bumper;
static bool lastBumperPressed = false;
static constexpr bool STOP_ON_BUMPER = true;

static void setupBumper() {
  pinMode(RobotConfig::BUMPER_PIN, INPUT_PULLUP);
  bumper.attach((int)RobotConfig::BUMPER_PIN);
  bumper.interval(25);

  lastBumperPressed = (digitalRead(RobotConfig::BUMPER_PIN) == LOW);
  proto.sendSensorBool("bumper", lastBumperPressed, millis());
}

static void updateBumper() {
  bumper.update();
  const bool pressed = (bumper.read() == LOW);

  if (pressed == lastBumperPressed) return;

  lastBumperPressed = pressed;
  proto.sendSensorBool("bumper", pressed, millis());

  if (STOP_ON_BUMPER && pressed) {
    DriveCommand stop{};
    drive.setCommand(stop, millis());
  }
}

// -------------------- Protocol callback: feed --------------------

static void handleFeed(uint32_t seq, const Protocol::FeedCmd& cmd) {
  (void)seq;

  if (cmd.open) {
    feeder.open(cmd.ms);
  } else {
    feeder.close();
  }

  proto.sendSensorBool("feeder_open", feeder.isOpen(), millis());
}

// -------------------- setup() --------------------

void setup() {
  // ---- Force motor pins LOW immediately ----
  // GPIO 14 (right motor IN2) is the ESP32 JTAG MTCK pin and floats HIGH
  // during the boot sequence, causing the right motor to spin before firmware
  // initialises. Driving all four motor pins OUTPUT LOW here suppresses that
  // glitch before LEDC takes ownership of them in Motor::begin().
  const uint8_t motorPins[] = {
    (uint8_t)RobotConfig::LEFT_PINS.in1,
    (uint8_t)RobotConfig::LEFT_PINS.in2,
    (uint8_t)RobotConfig::RIGHT_PINS.in1,
    (uint8_t)RobotConfig::RIGHT_PINS.in2,
  };
  for (uint8_t pin : motorPins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  // System log text shares this serial port and would cut into messages to the Pi.
  esp_log_level_set("*", ESP_LOG_NONE);

  // Enlarge TX buffer so enc+imu telemetry doesn't overflow the
  // default 128-byte UART FIFO when multiple messages queue up.
  Serial.setTxBufferSize(1024);
  Serial.begin(RobotConfig::SERIAL_BUAD_RATE);
  delay(500);

  // ---- DriveBase ----
  leftMotor.begin(
    RobotConfig::LEFT_PINS, RobotConfig::LEFT_PWM,
    RobotConfig::INVERT_LEFT_MOTOR, RobotConfig::INVERT_LEFT_ENCODER);
  rightMotor.begin(
    RobotConfig::RIGHT_PINS, RobotConfig::RIGHT_PWM,
    RobotConfig::INVERT_RIGHT_MOTOR, RobotConfig::INVERT_RIGHT_ENCODER);

  leftMotor.setPulsesPerWheelRev(RobotConfig::PULSES_PER_WHEEL_REV);
  rightMotor.setPulsesPerWheelRev(RobotConfig::PULSES_PER_WHEEL_REV);

  // ---- Feeder ----
  //feeder.begin();

  // ---- Protocol callbacks ----
  Protocol::Callbacks cb;
  cb.onDrive2 = handleDrive2;
  cb.onFeed   = handleFeed;
  proto.setCallbacks(cb);

  // ---- I2C bring-up ----
  // All debug output goes through proto.sendErr so it is COBS-framed.
  // Raw Serial.println would inject unframed bytes and corrupt the stream.
  if (!i2c.begin()) {
    proto.sendErr("debug", 0, "[I2C] begin FAILED");
  } else {
    proto.sendErr("debug", 0, "[I2C] begin OK");
  }

  if (!sensorTask.start()) {
    proto.sendErr("debug", 0, "sensor task", "FAIL");
  }

  // ---- Boot announce ----
  proto.sendBoot((uint32_t)(millis() / 1000));

  setupBumper();

  lastUpdateMs = millis();
}

// -------------------- loop() --------------------

void loop() {
  proto.poll();

  const uint32_t now = millis();

  // ---- DriveBase control loop (20ms / 50Hz) ----
  if (now - lastUpdateMs >= RobotConfig::CONTROL_PERIOD_MS) {
    const float dt = (now - lastUpdateMs) / 1000.0f;
    lastUpdateMs = now;

    drive.update(now, dt);
  }

  // ---- Encoder telemetry at 10Hz ----
  if (now - lastEncPublishMs >= ENC_PUBLISH_PERIOD_MS) {
    lastEncPublishMs = now;
    proto.sendDriveTelemetry(drive.telemetry());
  }

  updateBumper();
  //feeder.update();

  // ---- I2C sensors: send what the sensor task has read ----
  sensorTask.publish(proto, reportSensorHealth);
}
