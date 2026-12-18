#pragma once
#include <Arduino.h>
#include <atomic>

enum class VibrationMode : uint8_t { Off, Continuous, Pulse, Sweep };
const char *vibrationModeName(VibrationMode mode);
bool parseVibrationMode(const char *name, VibrationMode &mode);

struct VibrationSettings {
  VibrationMode mode = VibrationMode::Off;
  float frequency = 150;
  float amplitude = 75;
  float duration = 30;
};

struct VibrationStatus {
  VibrationSettings settings;
  uint32_t remainingMs;
  bool ready;
};

class Vibration {
public:
  explicit Vibration(std::atomic<uint32_t> &stopGeneration) : stopGeneration_(stopGeneration) {}
  bool begin();
  VibrationStatus status();
  const char *apply(VibrationSettings settings, bool selectMode, bool restartTimer, uint32_t clearedGeneration);
  void emergencyStop();

private:
  void play();
  std::atomic<uint32_t> &stopGeneration_;
  portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  TaskHandle_t task_ = nullptr;
  VibrationSettings settings_;
  uint32_t patternAt_ = 0;
  uint32_t deadline_ = 0;
  bool ready_ = false;
};
