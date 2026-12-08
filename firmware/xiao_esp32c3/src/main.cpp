#ifdef PLATFORMIO
#include <Arduino.h>
#include "app/firmware_app.h"

void setup() {
  averaAppSetup();
}

void loop() {
  averaAppLoop();
}
#endif
