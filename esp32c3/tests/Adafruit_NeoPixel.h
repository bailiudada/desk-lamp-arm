#pragma once

// Host-only Arduino/NeoPixel doubles. The sketch build never adds tests/ to its include path.
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>

constexpr int HIGH = 1, LOW = 0, INPUT_PULLUP = 2;
constexpr int NEO_GRB = 0, NEO_KHZ800 = 0, SERIAL_8N1 = 0;
uint32_t nowMs = 0;
int buttonLevel = HIGH;
uint32_t millis() { return nowMs; }
void delay(int ms) { nowMs += ms; }
void pinMode(int, int) {}
int digitalRead(int pin) { return pin == 1 ? buttonLevel : HIGH; }

struct Adafruit_NeoPixel {
  std::array<uint32_t, 24> pixels{};
  Adafruit_NeoPixel(int, int, int) {}
  void begin() {}
  void show() {}
  void fill(uint32_t c) { pixels.fill(c); }
  void setPixelColor(int i, uint32_t c) { pixels.at(i) = c; }
  static uint32_t Color(uint8_t r, uint8_t g, uint8_t b) { return (r << 16) | (g << 8) | b; }
};

struct HardwareSerial {
  std::deque<uint8_t> input;
  std::string output;
  explicit HardwareSerial(int) {}
  void begin(int, ...) {}
  bool available() const { return !input.empty(); }
  int read() {
    int ch = input.front();
    input.pop_front();
    return ch;
  }
  void println(const char *s) { output += std::string(s) + "\n"; }
  template <typename... Args> void printf(const char *format, Args... args) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer), format, args...);
    output += buffer;
  }
};
HardwareSerial Serial(0);
