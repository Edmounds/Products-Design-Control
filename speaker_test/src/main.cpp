#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>

// Pin mapping for MAX98357A purple module
static constexpr int I2S_DIN_PIN  = 4;
static constexpr int I2S_BCLK_PIN = 5;
static constexpr int I2S_LRC_PIN  = 6;

static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr uint32_t SAMPLE_RATE = 48000;
static constexpr size_t FRAMES_PER_CHUNK = 240; // 5 ms per chunk at 48 kHz
static constexpr float TWO_PI_F = 6.28318530718f;

// 75% amplitude (~ -2.5 dBFS): at GAIN=GND (12dB) & 5V supply, this reaches
// ~3W rated RMS swing cleanly without hard clipping or harsh audible buzz.
static float targetAmplitudePct = 75.0f;

enum RunMode {
  MODE_AUTO_DEMO = 0,
  MODE_CONTINUOUS = 1,
  MODE_PULSE = 2,
  MODE_MUTED = 3
};

static RunMode runMode = MODE_AUTO_DEMO;
static float lockedFreqHz = 150.0f; // Speaker Fo = 150Hz +/-20%

static double phaseAcc = 0.0;
static float envGain = 0.0f;
static uint32_t elapsedMs = 0;
static uint32_t lastPrintMs = 0;

static int16_t txBuf[FRAMES_PER_CHUNK * 2]; // Stereo interleaved L, R
static String cmdLine;

static bool initI2S() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 6;
  cfg.dma_buf_len = 240;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = 0;

  if (i2s_driver_install(I2S_PORT, &cfg, 0, nullptr) != ESP_OK) {
    return false;
  }

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK_PIN;
  pins.ws_io_num = I2S_LRC_PIN;
  pins.data_out_num = I2S_DIN_PIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  if (i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    return false;
  }
  i2s_zero_dma_buffer(I2S_PORT);
  return true;
}

static void handleSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      cmdLine.trim();
      if (cmdLine.length() > 0) {
        if (cmdLine.equalsIgnoreCase("auto")) {
          runMode = MODE_AUTO_DEMO;
          elapsedMs = 1500; // Start from sweep
          Serial.println("[MODE] AUTO DEMO (sweep -> 150Hz steady -> 150Hz pulse)");
        } else if (cmdLine.equalsIgnoreCase("c")) {
          runMode = MODE_CONTINUOUS;
          Serial.printf("[MODE] CONTINUOUS %.1f Hz, amp %.0f%%\n", lockedFreqHz, targetAmplitudePct);
        } else if (cmdLine.equalsIgnoreCase("p")) {
          runMode = MODE_PULSE;
          Serial.printf("[MODE] PULSE %.1f Hz (220ms ON / 180ms OFF), amp %.0f%%\n",
                        lockedFreqHz, targetAmplitudePct);
        } else if (cmdLine.equalsIgnoreCase("stop")) {
          runMode = MODE_MUTED;
          Serial.println("[MODE] MUTED (sending zeros)");
        } else if (cmdLine.equalsIgnoreCase("start")) {
          runMode = MODE_CONTINUOUS;
          Serial.printf("[MODE] CONTINUOUS %.1f Hz, amp %.0f%%\n", lockedFreqHz, targetAmplitudePct);
        } else if (cmdLine.startsWith("f ") || cmdLine.startsWith("F ")) {
          float f = cmdLine.substring(2).toFloat();
          if (f >= 30.0f && f <= 5000.0f) {
            lockedFreqHz = f;
            if (runMode == MODE_AUTO_DEMO || runMode == MODE_MUTED) {
              runMode = MODE_CONTINUOUS;
            }
            Serial.printf("[FREQ] Locked to %.1f Hz\n", lockedFreqHz);
          } else {
            Serial.println("[ERR] Freq range: 30..5000 Hz");
          }
        } else if (cmdLine.startsWith("a ") || cmdLine.startsWith("A ")) {
          float a = cmdLine.substring(2).toFloat();
          if (a >= 5.0f && a <= 98.0f) {
            targetAmplitudePct = a;
            Serial.printf("[AMP] Set to %.0f%%\n", targetAmplitudePct);
          } else {
            Serial.println("[ERR] Amp range: 5..98 %");
          }
        } else {
          Serial.println("[HELP] Commands: f <hz> | a <5-98> | c (steady) | p (pulse) | auto | stop");
        }
      }
      cmdLine = "";
    } else {
      cmdLine += c;
    }
  }
}

static void getVibrationState(uint32_t tMs, float &outFreq, bool &outActive, const char *&stageLabel) {
  if (runMode == MODE_MUTED) {
    outFreq = lockedFreqHz;
    outActive = false;
    stageLabel = "MUTED";
    return;
  }
  if (runMode == MODE_CONTINUOUS) {
    outFreq = lockedFreqHz;
    outActive = true;
    stageLabel = "CONTINUOUS";
    return;
  }
  if (runMode == MODE_PULSE) {
    outFreq = lockedFreqHz;
    outActive = (tMs % 400) < 220;
    stageLabel = "PULSE";
    return;
  }

  // MODE_AUTO_DEMO
  if (tMs < 1500) {
    // Boot cue: 3 crisp taps at 150 Hz
    outFreq = 150.0f;
    uint32_t slot = tMs % 400;
    outActive = (tMs < 1200) && (slot < 160);
    stageLabel = "BOOT_TAPS";
    return;
  }

  // Loop 18s cycle: 8s sweep (110->210Hz) + 5s steady 150Hz + 5s pulse 150Hz
  uint32_t cycleMs = (tMs - 1500) % 18000;
  if (cycleMs < 8000) {
    float frac = (float)cycleMs / 8000.0f;
    outFreq = 110.0f + frac * 100.0f;
    outActive = true;
    stageLabel = "SWEEP_110_210";
  } else if (cycleMs < 13000) {
    outFreq = 150.0f;
    outActive = true;
    stageLabel = "STEADY_150HZ";
  } else {
    outFreq = 150.0f;
    outActive = ((cycleMs - 13000) % 400) < 220;
    stageLabel = "PULSE_150HZ";
  }
}

void setup() {
  Serial.begin(115200);
  // Do not block waiting for USB CDC so external 5V standalone boot works immediately
  delay(200);

  Serial.println("\n=== ESP32-S3 MAX98357A Vibration Test ===");
  Serial.printf("Pins -> DIN: GPIO%d, BCLK: GPIO%d, LRC: GPIO%d\n",
                I2S_DIN_PIN, I2S_BCLK_PIN, I2S_LRC_PIN);

  if (!initI2S()) {
    Serial.println("[ERR] I2S init failed!");
    while (1) delay(1000);
  }
  Serial.println("[OK] I2S started @ 48kHz 16-bit. Running auto vibration demo.");
  Serial.println("[HELP] Serial commands: f <hz> | a <5-98> | c | p | auto | stop");
}

void loop() {
  handleSerialCommands();

  float freqHz = 150.0f;
  bool active = false;
  const char *stage = "";
  getVibrationState(elapsedMs, freqHz, active, stage);

  float targetEnv = active ? 1.0f : 0.0f;
  float peakScale = (targetAmplitudePct / 100.0f) * 32767.0f;
  double phaseStep = (double)TWO_PI_F * (double)freqHz / (double)SAMPLE_RATE;

  // ~10ms smooth envelope ramp per sample (480 samples) to suppress click/pop
  constexpr float ENV_STEP = 1.0f / 480.0f;

  for (size_t i = 0; i < FRAMES_PER_CHUNK; i++) {
    if (envGain < targetEnv) {
      envGain += ENV_STEP;
      if (envGain > targetEnv) envGain = targetEnv;
    } else if (envGain > targetEnv) {
      envGain -= ENV_STEP;
      if (envGain < targetEnv) envGain = targetEnv;
    }

    int16_t sample = 0;
    if (envGain > 0.0001f) {
      sample = (int16_t)(sin(phaseAcc) * peakScale * envGain);
    }

    phaseAcc += phaseStep;
    if (phaseAcc >= TWO_PI_F) {
      phaseAcc -= TWO_PI_F;
    }

    txBuf[2 * i]     = sample; // Left
    txBuf[2 * i + 1] = sample; // Right
  }

  size_t bytesWritten = 0;
  i2s_write(I2S_PORT, txBuf, sizeof(txBuf), &bytesWritten, portMAX_DELAY);

  // Each chunk is 5 ms of audio
  elapsedMs += 5;

  if (elapsedMs - lastPrintMs >= 1000) {
    lastPrintMs = elapsedMs;
    Serial.printf("[VIB] stage=%s freq=%.1fHz active=%d amp=%.0f%%\n",
                  stage, freqHz, active ? 1 : 0, targetAmplitudePct);
  }
}
