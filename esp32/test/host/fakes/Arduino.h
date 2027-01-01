// Just enough Arduino to run the sensor code on a computer.
#pragma once
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define OUTPUT_OPEN_DRAIN 3
#define HEX 16
#define PI 3.14159265358979

inline uint32_t millis() {
  using namespace std::chrono;
  static const auto start = steady_clock::now();
  return (uint32_t)duration_cast<milliseconds>(steady_clock::now() - start).count();
}
inline void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
inline void delayMicroseconds(uint32_t) {}
inline std::string String(float v, int digits) {
  char text[32];
  snprintf(text, sizeof(text), "%.*f", digits, v);
  return text;
}

void pinMode(int pin, int mode);
void digitalWrite(int pin, int level);
int digitalRead(int pin);

struct Stream {
  template <typename T> void print(T) {}
  template <typename T> void println(T) {}
  template <typename T> void println(T, int) {}
};

constexpr int pdPASS = 1;
inline int xTaskCreatePinnedToCore(void (*f)(void*), const char*, int, void* arg, int, void*, int) {
  std::thread(f, arg).detach();
  return pdPASS;
}
