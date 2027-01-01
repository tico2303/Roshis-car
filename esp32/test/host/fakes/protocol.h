#pragma once
#include <ArduinoJson.h>
#include <vector>

class Protocol {
public:
  std::vector<float> accelZ, gyroZ;  // every IMU message sent to the Pi
  void sendSensorPacketBegin(JsonDocument& doc, uint32_t) { doc["data"].to<JsonObject>(); }
  void sendSensorPacketEnd(const JsonDocument& doc) {
    std::string text;
    serializeJson(doc, text);
    JsonDocument sent;
    deserializeJson(sent, text);
    accelZ.push_back(sent["data"]["linear_acceleration"]["z"].as<float>());
    gyroZ.push_back(sent["data"]["angular_velocity"]["z"].as<float>());
  }
};
