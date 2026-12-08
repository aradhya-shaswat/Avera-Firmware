
#include <Wire.h>
#include "MAX30105.h"
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_TMP117.h>
#include <math.h>

// XIAO ESP32-C3 I2C pins
#define SDA_PIN 3
#define SCL_PIN 7

// Sensor objects
MAX30105 max30102;
Adafruit_ADXL345_Unified adxl = Adafruit_ADXL345_Unified(12345);
Adafruit_TMP117 tmp117;

// Sensor status
bool maxReady = false;
bool adxlReady = false;
bool tmpReady = false;

// TMP117 temperature cache
float temperatureC = NAN;
unsigned long lastTempRead = 0;
const unsigned long TEMP_INTERVAL_MS = 1000;

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("================================");
  Serial.println("       AVERA SENSOR TEST");
  Serial.println(" MAX30102 + ADXL345 + TMP117");
  Serial.println("================================");

  // Initialize I2C
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  // Initialize MAX30102
  Serial.print("MAX30102: ");

  if (max30102.begin(Wire, I2C_SPEED_STANDARD)) {
    maxReady = true;

    max30102.setup(
      0x1F,  // LED brightness
      4,     // Sample averaging
      2,     // Red + IR mode
      50,    // Sample rate
      411,   // Pulse width
      4096   // ADC range
    );

    Serial.println("CONNECTED");
  } else {
    Serial.println("NOT FOUND");
  }

  // Initialize ADXL345
  Serial.print("ADXL345: ");

  if (adxl.begin(0x53)) {
    adxlReady = true;

    adxl.setRange(ADXL345_RANGE_4_G);
    adxl.setDataRate(ADXL345_DATARATE_100_HZ);

    Serial.println("CONNECTED");
  } else {
    Serial.println("NOT FOUND");
  }

  // Initialize TMP117
  Serial.print("TMP117: ");

  if (tmp117.begin(0x48, &Wire)) {
    tmpReady = true;
    Serial.println("CONNECTED");
  } else {
    Serial.println("NOT FOUND");
  }

  Serial.println("--------------------------------");
  Serial.println("Starting measurements...");
  Serial.println("--------------------------------");

  Serial.println(
    "TIME_MS,RED,IR,ACCEL_X,ACCEL_Y,ACCEL_Z,TEMP_C"
  );
}

void loop() {

  if (maxReady) {
    max30102.check();

    while (max30102.available()) {

      // Read optical sensor
      uint32_t red = max30102.getFIFORed();
      uint32_t ir = max30102.getFIFOIR();

      // Update TMP117 once per second
      unsigned long now = millis();

      if (tmpReady &&
          (now - lastTempRead >= TEMP_INTERVAL_MS)) {

        sensors_event_t tempEvent;

        if (tmp117.getEvent(&tempEvent)) {
          temperatureC = tempEvent.temperature;
        }

        lastTempRead = now;
      }

      // Timestamp
      Serial.print(millis());
      Serial.print(",");

      // MAX30102 readings
      Serial.print(red);
      Serial.print(",");
      Serial.print(ir);
      Serial.print(",");

      // ADXL345 readings
      if (adxlReady) {
        sensors_event_t event;

        adxl.getEvent(&event);

        Serial.print(event.acceleration.x, 3);
        Serial.print(",");
        Serial.print(event.acceleration.y, 3);
        Serial.print(",");
        Serial.print(event.acceleration.z, 3);
      } else {
        Serial.print("nan,nan,nan");
      }

      // TMP117 reading
      Serial.print(",");

      if (tmpReady && !isnan(temperatureC)) {
        Serial.println(temperatureC, 2);
      } else {
        Serial.println("nan");
      }

      // Move to next optical sample
      max30102.nextSample();
    }
  }

  delay(1);
}
