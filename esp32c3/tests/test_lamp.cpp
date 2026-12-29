#include <cassert>
#include "../LampSerial/LampSerial.ino"

void uart(uint8_t cmd, uint8_t a, uint8_t b) {
  armSerial.input = {0xA5, 0x5A, 4, cmd, a, b, uint8_t(cmd + a + b)};
  pollArmLight(millis());
}

std::string usb(const std::string &command) {
  Serial.input.assign(command.begin(), command.end());
  Serial.input.push_back('\n');
  Serial.output.clear();
  loop();
  return Serial.output;
}

void checkPixels(uint32_t color) {
  for (auto pixel : ring.pixels) assert(pixel == color);
}

int main() {
  setup();
  checkPixels(0);
  assert(usb("LIMITS") == "LAMP LIMITS 200 100\n");
  assert(usb("GET") == "LAMP STATE 0 0\n");
  checkPixels(0);
  for (int expected : {38, 100, 20, 0}) {
    for (int level : {LOW, HIGH}) {
      buttonLevel = level;
      loop();
      delay(25);
      loop();
    }
    assert(state.brightness == expected);
  }

  // Every allowed level, including 0xA5 and 0x5A, with all valid CCT values and checksum wrap.
  for (int b = 0; b <= 200; ++b) {
    for (int cct = 0; cct <= 100; ++cct) {
      uart(1, b, cct);
      assert(state.brightness == b && state.warmth == 100 - cct && !state.mode);
      const int green = (b * (4400 + 56 * cct) + 5000) / 10000;
      const int blue = (b * (1200 + 82 * cct) + 5000) / 10000;
      checkPixels(ring.Color(b, green, blue));
    }
  }
  // A valid checksum must not let a value above the limit change brightness or mode.
  for (int b = 201; b <= 255; ++b) {
    uart(1, b, 0);
    for (int m = 0; m < 8; ++m) uart(2, m, b);
    assert(state.brightness == 200 && !state.mode && state.warmth == 0);
    checkPixels(0xC8C8BC);
  }
  // Bad CCT, mode, checksum and truncated frame followed by a valid split frame.
  uart(1, 1, 101);
  uart(2, 8, 42);
  armSerial.input = {0xA5, 0x5A, 4, 1, 10, 0, 12, 0xA5, 0x5A, 4, 1, 0xA5, 0x5A};
  pollArmLight(millis());
  checkPixels(0xC8C8BC);
  armSerial.input = {4, 1, 0xFF, 0, 0, 0xA5, 0x5A, 4, 2, 0, 165, 167};
  pollArmLight(millis());
  checkPixels(0xA5A5A5);

  const int expectedPeaks[] = {200, 200, 104, 35, 60, 200, 200, 128};
  for (int m = 0; m < 8; ++m) {
    int peak = 0;
    for (int b = 200; b >= 0; --b) {
      uart(2, m, b);
      int level = !b ? 0 : m == 3 ? 35 : m == 4 ? 60 : b;
      assert(state.brightness == level && state.mode == (b ? &kModes[m] : nullptr));
      for (uint32_t t = 0; t <= kModes[m].cycleMs; t += kSceneFrameMs) {
        showLamp(millis() + t);
        for (auto pixel : ring.pixels) {
          if (b && m != 3 && m != 4) assert(pixel != 0);
          if (m == 0) assert(pixel == ring.Color(b, b, b));
          for (int shift : {0, 8, 16}) {
            int channel = (pixel >> shift) & 255;
            assert(channel <= level);
            if (channel > peak) peak = channel;
          }
        }
      }
    }
    assert(peak == expectedPeaks[m]);
  }

  for (int b = 0; b <= 200; ++b) {
    const auto level = std::to_string(b);
    assert(usb("SET " + level + " 100") == "LAMP OK " + level + " 100\n");
    assert(usb("GET") == "LAMP STATE " + level + " 100\n");
    assert(usb("MODE white " + level) == "LAMP MODE white " + level + " 0\n");
    checkPixels(ring.Color(b, b, b));
  }
  for (auto command : {"SET -1 0", "SET 201 0", "SET 255 0", "SET 256 0", "SET 1 101",
                       "MODE white 201", "MODE white 256", "MODE white -1",
                       "MODE breath 36", "MODE rainbow 200"}) {
    assert(usb(command) == "LAMP ERR\n");
    checkPixels(0xC8C8C8);
  }
  for (std::string mode : {"breath", "rainbow"}) {
    assert(usb("MODE " + mode + (mode == "breath" ? " 35" : " 60")) != "LAMP ERR\n");
    assert(usb("MODE " + mode + " 0") != "LAMP ERR\n");
    checkPixels(0);
    assert(usb("SET 200 0") == "LAMP OK 200 0\n");
    uart(2, mode == "breath" ? 3 : 4, 200);
    assert(usb("SET 0 0") == "LAMP OK 0 0\n");
    checkPixels(0);
  }
  state = {255, 0, nullptr};
  showLamp(millis());
  checkPixels(0xC8C8BC);
  state.mode = &kModes[0];
  showLamp(millis());
  checkPixels(0xC8C8C8);
  std::puts("PASS: presets, 201 x 101 static, UART recovery, 8 scenes x 201, USB, 200 cap");
}
