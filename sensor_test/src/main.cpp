#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>

static constexpr int I2C_SDA_PIN = 8;
static constexpr int I2C_SCL_PIN = 9;
static constexpr uint32_t I2C_FREQ_HZ = 100000;
static constexpr uint32_t SAMPLE_INTERVAL_MS = 1000;

Adafruit_AHTX0 aht;
bool sensorReady = false;

static void scanI2COnce() {
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[I2C] Found device at 0x%02X\n", addr);
      found++;
    }
  }
  if (found == 0) {
    Serial.println("[I2C] No I2C device found. Check wiring: VIN->3V3, GND->GND, SDA->GPIO8, SCL->GPIO9");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);  // Wait for USB CDC enumeration on host

  Serial.println("\n=== ESP32-S3 AHT20 Monitor ===");
  Serial.printf("I2C Pins -> SDA: GPIO %d, SCL: GPIO %d (100kHz)\n", I2C_SDA_PIN, I2C_SCL_PIN);

  // Datasheet recommends waiting >=100ms after power-on before I2C init
  delay(120);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);

  sensorReady = aht.begin(&Wire);
  if (!sensorReady) {
    Serial.println("[WARN] AHT20 not detected at 0x38. Retrying every 1s...");
    scanI2COnce();
  } else {
    Serial.println("[OK] AHT20 initialized.");
  }
}

void loop() {
  if (!sensorReady) {
    sensorReady = aht.begin(&Wire);
    if (!sensorReady) {
      Serial.println("[WAIT] Waiting for AHT20 (0x38)... Check VIN->3V3, GND->GND, SDA->GPIO8, SCL->GPIO9");
      delay(SAMPLE_INTERVAL_MS);
      return;
    }
    Serial.println("[OK] AHT20 connected and initialized.");
  }

  sensors_event_t humidity, temp;
  if (!aht.getEvent(&humidity, &temp)) {
    Serial.println("[ERR] Failed to read AHT20. Reconnecting...");
    sensorReady = false;
    delay(SAMPLE_INTERVAL_MS);
    return;
  }

  Serial.printf("Temp: %.2f C | Humidity: %.2f %%\n", temp.temperature, humidity.relative_humidity);
  delay(SAMPLE_INTERVAL_MS);
}
