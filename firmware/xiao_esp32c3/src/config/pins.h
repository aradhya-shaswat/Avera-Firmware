#pragma once

// =============================================================================
// AVERA V2 Hardware Pin & I2C Address Configuration
// Target MCU: Seeed Studio XIAO ESP32-C3
//
// Preserves the existing verified breakout wiring unless modified explicitly.
// XIAO ESP32-C3 GPIO3 = D1 (SDA), GPIO7 = D5 (SCL).
// =============================================================================

#ifndef SDA_PIN
#define SDA_PIN 3
#endif

#ifndef SCL_PIN
#define SCL_PIN 7
#endif

// 7-bit I2C device addresses on shared bus
#define MAX30102_I2C_ADDR 0x57
#define ADXL345_I2C_ADDR  0x53
#define TMP117_I2C_ADDR   0x48
#define MAX17048_I2C_ADDR 0x36  // Optional battery fuel gauge (V2 custom PCB)
