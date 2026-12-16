#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t kExternalPin = 1;
constexpr uint8_t kBootPin = 9;
constexpr uint8_t kPixelPin = 3;
constexpr uint8_t kPixelCount = 24;
constexpr uint8_t kArmRxPin = 6;   // 接机械臂主控 GPIO32（UART2 TX）
constexpr uint8_t kArmTxPin = 7;   // 接机械臂主控 GPIO33（UART2 RX，可选）
constexpr uint32_t kArmBaud = 9600;
constexpr uint8_t kLightHeader1 = 0xA5;
constexpr uint8_t kLightHeader2 = 0x5A;
constexpr uint8_t kLightCmdSet = 0x01;
constexpr uint8_t kLightCmdMode = 0x02;
constexpr uint32_t kDebounceMs = 25;
constexpr uint32_t kSceneFrameMs = 25;

struct Rgb {
  uint8_t red;
  uint8_t green;
  uint8_t blue;
};

struct LampMode {
  const char *name;
  uint8_t warmth;
  uint8_t fixedBrightness;  // Zero means the brightness can be adjusted.
  const Rgb *palette;
  uint8_t colorCount;
  uint32_t cycleMs;  // Zero means the color is constant.
  bool spreadAroundRing;
};

// Keep the existing per-channel LED ceiling of 50.
constexpr Rgb kWhite[] = {{50, 50, 50}};
constexpr Rgb kWarm[] = {{50, 22, 6}};
constexpr Rgb kNight[] = {{26, 7, 0}};
constexpr Rgb kBreath[] = {{0, 0, 0}, {50, 22, 6}};
constexpr Rgb kRainbow[] = {
    {0, 0, 0}, {50, 0, 0}, {0, 0, 0}, {50, 24, 0}, {0, 0, 0}, {5, 45, 3},
    {0, 0, 0}, {0, 34, 50}, {0, 0, 0}, {0, 5, 50}, {0, 0, 0}, {42, 1, 50},
};
constexpr Rgb kOcean[] = {{0, 3, 50}, {0, 13, 42}, {0, 34, 45}};
constexpr Rgb kWarning[] = {{18, 0, 0}, {50, 0, 0}};
constexpr Rgb kSleep[] = {{8, 1, 26}, {21, 2, 32}, {25, 5, 16}};

constexpr LampMode kModes[] = {
    {"white", 0, 0, kWhite, 1, 0, false},
    {"warm", 100, 0, kWarm, 1, 0, false},
    {"night", 100, 0, kNight, 1, 0, false},
    {"breath", 100, 35, kBreath, 2, 3600, false},
    {"rainbow", 0, 60, kRainbow, 12, 21600, false},
    {"ocean", 0, 0, kOcean, 3, 9000, true},
    {"warning", 0, 0, kWarning, 2, 2600, false},
    {"sleep", 0, 0, kSleep, 3, 18000, false},
};
constexpr uint8_t kModeCount = sizeof(kModes) / sizeof(kModes[0]);

struct LampState {
  uint8_t brightness;
  uint8_t warmth;
  const LampMode *mode;
};

// 原 B 方案的四档。亮度和冷暖是控制量，范围都为 0～100。
constexpr LampState kPresets[] = {
    {0, 0, nullptr}, {38, 0, nullptr}, {100, 0, nullptr}, {20, 100, nullptr},
};
constexpr uint8_t kPresetCount = sizeof(kPresets) / sizeof(kPresets[0]);
Adafruit_NeoPixel ring(kPixelCount, kPixelPin, NEO_GRB + NEO_KHZ800);

struct ActiveLowInput {
  uint8_t pin;
  int rawLevel = HIGH;
  int stableLevel = HIGH;
  uint32_t changedAt = 0;

  explicit ActiveLowInput(uint8_t inputPin) : pin(inputPin) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    rawLevel = stableLevel = digitalRead(pin);
  }

  bool pressed(uint32_t now) {
    const int level = digitalRead(pin);
    if (level != rawLevel) {
      rawLevel = level;
      changedAt = now;
    }
    if (rawLevel != stableLevel && now - changedAt >= kDebounceMs) {
      stableLevel = rawLevel;
      return stableLevel == LOW;
    }
    return false;
  }
};

ActiveLowInput externalInput(kExternalPin);
ActiveLowInput bootButton(kBootPin);
uint8_t preset = 0;
LampState state = kPresets[0];
uint32_t sceneStartedAt = 0;
uint32_t sceneFrameAt = 0;
char line[48];
size_t used = 0;
bool overflow = false;

// 机械臂主控的 UART2 帧（与主控 LightDriver 的协议一致，9600 8N1）：
//   A5 5A 04 01 BRI CCT SUM   静态亮度/色温，SUM = (0x01 + BRI + CCT) & 0xFF
//   A5 5A 04 02 MODE BRI SUM  场景灯效 0..7 + 亮度，SUM = (0x02 + MODE + BRI) & 0xFF
// MODE 顺序与 kModes 一致：white/warm/night/breath/rainbow/ocean/warning/sleep
HardwareSerial armSerial(1);
uint8_t armStep = 0;
uint8_t armCmd = 0;
uint8_t armBrightness = 0;
uint8_t armColorTemp = 0;

uint8_t scaleChannel(uint8_t white, uint8_t warm) {
  const uint32_t mixed = white * (100 - state.warmth) + warm * state.warmth;
  return (mixed * state.brightness + 5000) / 10000;
}

uint32_t sceneColor(uint32_t elapsed) {
  const LampMode &mode = *state.mode;
  uint8_t index = 0;
  float blend = 0;
  if (mode.cycleMs != 0) {
    const uint32_t scaledPhase = (elapsed % mode.cycleMs) * mode.colorCount;
    index = scaledPhase / mode.cycleMs;
    const float phase = 3.14159265f * (scaledPhase % mode.cycleMs) / mode.cycleMs;
    blend = 0.5f * (1.0f - cosf(phase));
  }
  const Rgb &from = mode.palette[index];
  const Rgb &to = mode.palette[(index + 1) % mode.colorCount];
  const float red = from.red + (to.red - from.red) * blend;
  const float green = from.green + (to.green - from.green) * blend;
  const float blue = from.blue + (to.blue - from.blue) * blend;
  const float level = state.brightness / 100.0f;
  const uint32_t color = ring.Color(lroundf(red * level), lroundf(green * level),
                                   lroundf(blue * level));
  if (color == 0 && state.brightness > 0 && mode.fixedBrightness == 0) {
    // Keep a visible color at the lowest nonzero brightness.
    if (blue > red && blue > green) return ring.Color(0, 0, 1);
    if (green > red) return ring.Color(0, 1, 0);
    return ring.Color(1, 0, 0);
  }
  return color;
}

void showLamp(uint32_t now) {
  if (state.mode == nullptr) {
    ring.fill(ring.Color(scaleChannel(50, 50), scaleChannel(50, 22), scaleChannel(47, 6)));
  } else {
    const uint32_t elapsed = now - sceneStartedAt;
    if (state.mode->spreadAroundRing) {
      for (uint8_t pixel = 0; pixel < kPixelCount; ++pixel) {
        const uint32_t phaseOffset = state.mode->cycleMs * pixel / kPixelCount;
        ring.setPixelColor(pixel, sceneColor(elapsed + phaseOffset));
      }
    } else {
      ring.fill(sceneColor(elapsed));
    }
  }
  ring.show();
  sceneFrameAt = now;
}

void reply(const char *kind) {
  Serial.printf("LAMP %s %u %u\n", kind, unsigned(state.brightness),
                unsigned(state.warmth));
}

void handleLine() {
  if (strcmp(line, "GET") == 0) {
    reply("STATE");
    return;
  }
  if (strncmp(line, "MODE ", 5) == 0) {
    char *name = line + 5;
    char *value = strchr(name, ' ');
    if (value != nullptr) {
      *value++ = '\0';
      char *end = nullptr;
      const long brightness = strtol(value, &end, 10);
      if (end != value && *end == '\0' && brightness >= 0 && brightness <= 100) {
        for (const LampMode &mode : kModes) {
          if (strcmp(name, mode.name) != 0) continue;
          if (mode.fixedBrightness != 0 && brightness != mode.fixedBrightness) break;
          state = {uint8_t(brightness), mode.warmth, &mode};
          sceneStartedAt = millis();
          showLamp(sceneStartedAt);
          Serial.printf("LAMP MODE %s %u %u\n", mode.name, unsigned(state.brightness),
                        unsigned(state.warmth));
          return;
        }
      }
    }
  }
  if (strncmp(line, "SET ", 4) == 0) {
    char *brightnessEnd = nullptr;
    const char *brightnessStart = line + 4;
    const long brightness = strtol(brightnessStart, &brightnessEnd, 10);
    if (brightnessEnd != brightnessStart && *brightnessEnd == ' ') {
      const char *warmthStart = brightnessEnd + 1;
      char *warmthEnd = nullptr;
      const long warmth = strtol(warmthStart, &warmthEnd, 10);
      if (warmthEnd != warmthStart && *warmthEnd == '\0' &&
          brightness >= 0 && brightness <= 100 && warmth >= 0 && warmth <= 100) {
        const bool fixedBrightness = state.mode != nullptr && state.mode->fixedBrightness != 0;
        if (fixedBrightness && brightness > 0) {
          Serial.println("LAMP BREATH");
          return;
        }
        // Brightness-only adjustments keep the current adjustable scene.
        const LampMode *mode = !fixedBrightness && warmth == state.warmth ? state.mode : nullptr;
        state = {uint8_t(brightness), uint8_t(warmth), mode};
        showLamp(millis());
        reply("OK");
        return;
      }
    }
  }
  Serial.println("LAMP ERR");
}

void applyArmLight(uint8_t brightness, uint8_t colorTemp, uint32_t now) {
  // 主控的 CCT：0 = 最暖，100 = 最冷；灯板的 warmth：0 = 白光，100 = 暖光
  const uint8_t warmth = 100 - colorTemp;
  if (state.mode == nullptr && state.brightness == brightness && state.warmth == warmth) return;
  state = {brightness, warmth, nullptr};
  sceneStartedAt = now;
  showLamp(now);
}

void applyArmMode(uint8_t modeId, uint8_t brightness, uint32_t now) {
  if (modeId >= kModeCount) return;
  const LampMode &mode = kModes[modeId];
  const uint8_t level = mode.fixedBrightness != 0 ? mode.fixedBrightness : brightness;
  if (state.mode == &mode && state.brightness == level && state.warmth == mode.warmth) return;
  state = {level, mode.warmth, &mode};
  sceneStartedAt = now;
  showLamp(now);
}

void resetArmFrame(uint8_t byte) {
  armStep = byte == kLightHeader1 ? 1 : 0;
}

void pollArmLight(uint32_t now) {
  while (armSerial.available() > 0) {
    const int raw = armSerial.read();
    if (raw < 0) break;
    const uint8_t byte = uint8_t(raw);
    switch (armStep) {
      case 0:
        if (byte == kLightHeader1) armStep = 1;
        break;
      case 1:
        if (byte == kLightHeader2) armStep = 2;
        else resetArmFrame(byte);
        break;
      case 2:
        if (byte == 0x04) armStep = 3;
        else resetArmFrame(byte);
        break;
      case 3:
        if (byte == kLightCmdSet || byte == kLightCmdMode) {
          armCmd = byte;
          armStep = 4;
        } else {
          resetArmFrame(byte);
        }
        break;
      case 4:
        if (armCmd == kLightCmdMode) {
          if (byte < kModeCount) {
            armBrightness = byte;  // 场景帧里暂时存 modeId
            armStep = 5;
          } else {
            resetArmFrame(byte);
          }
        } else if (byte <= 100) {
          armBrightness = byte;
          armStep = 5;
        } else {
          resetArmFrame(byte);
        }
        break;
      case 5:
        if (byte <= 100) {
          armColorTemp = byte;  // 场景帧里存亮度
          armStep = 6;
        } else {
          resetArmFrame(byte);
        }
        break;
      case 6: {
        const uint8_t sum = (armCmd + armBrightness + armColorTemp) & 0xFF;
        const bool valid = byte == sum;
        const uint8_t cmd = armCmd;
        const uint8_t arg1 = armBrightness;
        const uint8_t arg2 = armColorTemp;
        resetArmFrame(byte);
        if (valid) {
          if (cmd == kLightCmdMode) applyArmMode(arg1, arg2, now);
          else applyArmLight(arg1, arg2, now);
        }
        break;
      }
      default:
        armStep = 0;
        break;
    }
  }
}

void setup() {
  externalInput.begin();
  bootButton.begin();
  ring.begin();
  showLamp(millis());
  Serial.begin(115200);
  armSerial.begin(kArmBaud, SERIAL_8N1, kArmRxPin, kArmTxPin);
}

void loop() {
  const uint32_t now = millis();
  const bool externalPressed = externalInput.pressed(now);
  const bool bootPressed = bootButton.pressed(now);
  if (externalPressed || bootPressed) {
    preset = (preset + 1) % kPresetCount;
    state = kPresets[preset];
    showLamp(now);
  } else if (state.mode != nullptr && state.mode->cycleMs > 0 && state.brightness > 0 &&
             now - sceneFrameAt >= kSceneFrameMs) {
    showLamp(now);
  }

  pollArmLight(now);

  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == '\n') {
      if (overflow) {
        Serial.println("LAMP ERR");
      } else if (used > 0) {
        line[used] = '\0';
        handleLine();
      }
      used = 0;
      overflow = false;
    } else if (ch != '\r') {
      if (ch < 32 || ch > 126 || used >= sizeof(line) - 1) {
        overflow = true;
      } else if (!overflow) {
        line[used++] = char(ch);
      }
    }
  }
  delay(1);
}
