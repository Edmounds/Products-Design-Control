#include "vibration.h"
#include "pins.h"
#include <driver/gpio.h>
#include <driver/i2s.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <math.h>

namespace {
constexpr i2s_port_t PORT = I2S_NUM_0;
constexpr uint32_t SAMPLE_RATE = 48000;
constexpr size_t FRAMES = 120;
constexpr uint32_t FADE_MS = 10;
constexpr float FADE_STEP = 1000.0f / (FADE_MS * SAMPLE_RATE);
constexpr float PHASE_PERIOD = 6.28318530718f;
constexpr const char *MODE_NAMES[] = {"off", "continuous", "pulse", "sweep"};

void connectAudio(bool enabled) {
  // The GPIO output latch is held low when DIN is disconnected from I2S.
  esp_rom_gpio_connect_out_signal(I2S_DIN, enabled ? I2S0O_SD_OUT_IDX : SIG_GPIO_OUT_IDX,
                                 false, false);
}
}

const char *vibrationModeName(VibrationMode mode) {
  return MODE_NAMES[static_cast<uint8_t>(mode)];
}

bool parseVibrationMode(const char *name, VibrationMode &mode) {
  if (!name) return false;
  for (size_t i = 0; i < sizeof(MODE_NAMES) / sizeof(MODE_NAMES[0]); ++i) {
    if (strcmp(name, MODE_NAMES[i]) == 0) {
      mode = static_cast<VibrationMode>(i);
      return true;
    }
  }
  return false;
}

bool Vibration::begin() {
  gpio_set_level(static_cast<gpio_num_t>(I2S_DIN), 0);
  gpio_set_direction(static_cast<gpio_num_t>(I2S_DIN), GPIO_MODE_OUTPUT);
  i2s_config_t cfg{};
  cfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = FRAMES;
  cfg.tx_desc_auto_clear = true;
  if (i2s_driver_install(PORT, &cfg, 0, nullptr) != ESP_OK) return false;

  i2s_pin_config_t pins{};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK;
  pins.ws_io_num = I2S_LRC;
  pins.data_out_num = I2S_DIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;
  const bool configured = i2s_set_pin(PORT, &pins) == ESP_OK;
  connectAudio(false);
  if (!configured || i2s_zero_dma_buffer(PORT) != ESP_OK ||
      xTaskCreatePinnedToCore([](void *arg) { static_cast<Vibration *>(arg)->play(); },
                              "vibration-i2s", 4096, this, 3, &task_, 1) != pdPASS) {
    i2s_driver_uninstall(PORT);
    return false;
  }
  portENTER_CRITICAL(&lock_);
  ready_ = true;
  portEXIT_CRITICAL(&lock_);
  return true;
}

VibrationStatus Vibration::status() {
  portENTER_CRITICAL(&lock_);
  const uint32_t now = millis();
  const auto remaining = settings_.mode != VibrationMode::Off && !due(now, deadline_)
    ? deadline_ - now : 0;
  VibrationStatus result{settings_, remaining, ready_};
  if (!remaining) result.settings.mode = VibrationMode::Off;
  portEXIT_CRITICAL(&lock_);
  return result;
}

const char *Vibration::apply(VibrationSettings next, bool selectMode, bool restartTimer,
                             uint32_t clearedGeneration) {
  portENTER_CRITICAL(&lock_);
  if (clearedGeneration != stopGeneration_.load()) {
    portEXIT_CRITICAL(&lock_);
    return "estop_active";
  }
  if (!ready_) {
    portEXIT_CRITICAL(&lock_);
    return "vibration_i2s_unavailable";
  }
  const auto now = millis();
  const bool starting = settings_.mode == VibrationMode::Off || due(now, deadline_);
  if (!selectMode) next.mode = starting ? VibrationMode::Off : settings_.mode;
  if (starting || next.mode != settings_.mode || restartTimer) patternAt_ = now;
  if (next.mode != VibrationMode::Off && (starting || restartTimer)) {
    // Zero selects the default safety timeout.
    deadline_ = now + (next.duration > 0 ? uint32_t(ceilf(next.duration * 1000)) : 30000);
  }
  settings_ = next;
  portEXIT_CRITICAL(&lock_);
  xTaskNotifyGive(task_);
  return nullptr;
}

void Vibration::emergencyStop() {
  portENTER_CRITICAL(&lock_);
  stopGeneration_.fetch_add(1);
  settings_.mode = VibrationMode::Off;
  if (ready_) connectAudio(false);
  portEXIT_CRITICAL(&lock_);
  if (task_) xTaskNotifyGive(task_);
}

void Vibration::play() {
  uint32_t generation = 0;
  bool connected = false;
  float phase = 0, envelope = 0, amplitude = 0;
  int16_t samples[FRAMES * 2];
  for (;;) {
    portENTER_CRITICAL(&lock_);
    const auto now = millis();
    const auto currentGeneration = stopGeneration_.load();
    if (settings_.mode != VibrationMode::Off && due(now, deadline_))
      settings_.mode = VibrationMode::Off;
    const auto settings = settings_;
    const auto elapsed = now - patternAt_;
    const auto remaining = deadline_ - now;
    portEXIT_CRITICAL(&lock_);

    if (generation != currentGeneration) {
      generation = currentGeneration;
      connected = false;
      phase = envelope = amplitude = 0;
      i2s_zero_dma_buffer(PORT);
      // Allow the TX FIFO to drain before reconnecting DIN after an emergency.
      vTaskDelay(pdMS_TO_TICKS(2) + 1);
      continue;
    }
    if (settings.mode == VibrationMode::Off && envelope == 0) {
      // DMA auto-clears each transmitted buffer while the task sleeps.
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }
    if (!connected && settings.mode != VibrationMode::Off) {
      portENTER_CRITICAL(&lock_);
      if (generation == stopGeneration_.load() && settings_.mode != VibrationMode::Off) {
        connectAudio(true);
        connected = true;
      }
      portEXIT_CRITICAL(&lock_);
    }

    float frequency = settings.frequency;
    if (settings.mode == VibrationMode::Sweep) {
      constexpr uint32_t HALF_PERIOD_MS = 4000;
      const uint32_t t = elapsed % (2 * HALF_PERIOD_MS);
      const float fraction = float(t <= HALF_PERIOD_MS ? t : 2 * HALF_PERIOD_MS - t) / HALF_PERIOD_MS;
      const float low = max(30.0f, frequency - 50.0f), high = min(500.0f, frequency + 50.0f);
      frequency = low + (high - low) * fraction;
    }
    const float phaseStep = PHASE_PERIOD * frequency / SAMPLE_RATE;
    const float targetAmplitude = settings.amplitude / 100;
    for (size_t i = 0; i < FRAMES; ++i) {
      const float offsetMs = float(i) * (1000.0f / SAMPLE_RATE);
      const bool pulseOn = settings.mode != VibrationMode::Pulse ||
        (elapsed % 400 + offsetMs < 220 - FADE_MS);
      const bool on = settings.mode != VibrationMode::Off && pulseOn && remaining > FADE_MS + offsetMs;
      envelope = on ? min(1.0f, envelope + FADE_STEP) : max(0.0f, envelope - FADE_STEP);
      amplitude += constrain(targetAmplitude - amplitude, -FADE_STEP, FADE_STEP);
      const int16_t sample = envelope > 0 ? sinf(phase) * amplitude * envelope * 32767.0f : 0;
      samples[2 * i] = samples[2 * i + 1] = sample;
      phase += phaseStep;
      if (phase >= PHASE_PERIOD) phase -= PHASE_PERIOD;
    }
    size_t written = 0;
    if (i2s_write(PORT, samples, sizeof(samples), &written, pdMS_TO_TICKS(30)) != ESP_OK ||
        written != sizeof(samples)) {
      portENTER_CRITICAL(&lock_);
      connectAudio(false);
      settings_.mode = VibrationMode::Off;
      ready_ = false;
      portEXIT_CRITICAL(&lock_);
      vTaskSuspend(nullptr);
    }
  }
}
