// Arduino IDE / arduino-cli sketch entry bridge for AVERA V2 firmware.
// PlatformIO uses src/main.cpp directly (guarded by #ifdef PLATFORMIO).
// Both toolchains compile the exact same modular C++ implementation under src/.

#include "src/app/firmware_app.h"

void setup() {
  averaAppSetup();
}

void loop() {
  averaAppLoop();
}
