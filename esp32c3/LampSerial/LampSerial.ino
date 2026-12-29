#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t kExternalPin = 1;
constexpr uint8_t kBootPin = 9;
constexpr uint8_t kPixelPin = 3;
constexpr uint8_t kPixelCount = 24;
constexpr uint8_t kBrightnessMax = 200;  // 8 位原值，按灯板供电限制输出，不按比例放大。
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

// RGB 为配色百分比。亮度直接选取 0..200 的原始档位，100 仍输出原来的强度。
constexpr Rgb kWhite[] = {{100, 100, 100}};
constexpr Rgb kWarm[] = {{100, 44, 12}};
constexpr Rgb kNight[] = {{52, 14, 0}};
constexpr Rgb kBreath[] = {{0, 0, 0}, kWarm[0]};
constexpr Rgb kRainbow[] = {
    {0, 0, 0}, {100, 0, 0}, {0, 0, 0}, {100, 48, 0}, {0, 0, 0}, {10, 90, 6},
    {0, 0, 0}, {0, 68, 100}, {0, 0, 0}, {0, 10, 100}, {0, 0, 0}, {84, 2, 100},
};
constexpr Rgb kOcean[] = {{0, 6, 100}, {0, 26, 84}, {0, 68, 90}};
constexpr Rgb kWarning[] = {{36, 0, 0}, {100, 0, 0}};
constexpr Rgb kSleep[] = {{16, 2, 52}, {42, 4, 64}, {50, 10, 32}};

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

// 本地四档保持原亮度，开机灭灯。暖度始终为 0..100。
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
// BRI 是 0..200 的原始档位，CCT 是 0..100 的色温。
// MODE 顺序与 kModes 一致：white/warm/night/breath/rainbow/ocean/warning/sleep
HardwareSerial armSerial(1);

uint8_t outputBrightness() {
  // 本地按键或后续新增的场景也不能越过供电上限。
  return state.brightness > kBrightnessMax ? kBrightnessMax : state.brightness;
}

uint8_t scaleChannel(float percent) {
  const uint8_t brightness = outputBrightness();
  const float value = percent * brightness / 100.0f;
  return value >= brightness ? brightness : uint8_t(lroundf(value));
}

uint8_t staticChannel(uint8_t white, uint8_t warm) {
  const uint32_t mixed = white * (100 - state.warmth) + warm * state.warmth;
  return (mixed * outputBrightness() + 5000) / 10000;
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
  const uint32_t color = ring.Color(scaleChannel(red), scaleChannel(green), scaleChannel(blue));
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
    ring.fill(ring.Color(staticChannel(100, kWarm[0].red), staticChannel(100, kWarm[0].green),
                         staticChannel(94, kWarm[0].blue)));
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
  if (strcmp(line, "LIMITS") == 0) {
    Serial.printf("LAMP LIMITS %u 100\n", unsigned(kBrightnessMax));
    return;
  }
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
      if (end != value && *end == '\0' && brightness >= 0 && brightness <= kBrightnessMax) {
        for (const LampMode &mode : kModes) {
          if (strcmp(name, mode.name) != 0) continue;
          if (brightness > 0 && mode.fixedBrightness != 0 && brightness != mode.fixedBrightness) break;
          state = {uint8_t(brightness), mode.warmth, brightness ? &mode : nullptr};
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
          brightness >= 0 && brightness <= kBrightnessMax && warmth >= 0 && warmth <= 100) {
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
  if (brightness > kBrightnessMax || colorTemp > 100) return;
  // 主控的 CCT：0 = 最暖，100 = 最冷；灯板的 warmth：0 = 白光，100 = 暖光
  const uint8_t warmth = 100 - colorTemp;
  if (state.mode == nullptr && state.brightness == brightness && state.warmth == warmth) return;
  state = {brightness, warmth, nullptr};
  sceneStartedAt = now;
  showLamp(now);
}

void applyArmMode(uint8_t modeId, uint8_t brightness, uint32_t now) {
  if (modeId >= kModeCount || brightness > kBrightnessMax) return;
  const LampMode &mode = kModes[modeId];
  if (brightness == 0) {
    // 关灯优先于呼吸和彩虹的固定档位，并退出场景。
    applyArmLight(0, 100 - mode.warmth, now);
    return;
  }
  const uint8_t level = mode.fixedBrightness != 0 ? mode.fixedBrightness : brightness;
  if (state.mode == &mode && state.brightness == level && state.warmth == mode.warmth) return;
  state = {level, mode.warmth, &mode};
  sceneStartedAt = now;
  showLamp(now);
}

void pollArmLight(uint32_t now) {
  // 亮度和校验值都可能是 0xA5/0x5A。仅在完整帧校验失败时滑动一字节找回帧头。
  static uint8_t frame[7];
  static size_t count = 0;
  while (armSerial.available() > 0) {
    const int raw = armSerial.read();
    if (raw < 0) break;
    frame[count++] = uint8_t(raw);
    if (count < sizeof(frame)) continue;
    const uint8_t cmd = frame[3], arg1 = frame[4], arg2 = frame[5];
    const bool isStatic = cmd == kLightCmdSet && arg2 <= 100;
    const bool isMode = cmd == kLightCmdMode && arg1 < kModeCount;
    if (frame[0] == kLightHeader1 && frame[1] == kLightHeader2 && frame[2] == 0x04 &&
        (isStatic || isMode) && frame[6] == uint8_t(cmd + arg1 + arg2)) {
      if (isMode) applyArmMode(arg1, arg2, now);
      else applyArmLight(arg1, arg2, now);
      count = 0;
    } else {
      --count;
      memmove(frame, frame + 1, count);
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
