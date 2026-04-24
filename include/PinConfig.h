#pragma once

#include <Arduino.h>

namespace Pins {
constexpr uint8_t RCWL_SIGNAL = 27;
constexpr uint8_t HCSR04_TRIG = 5;
constexpr uint8_t HCSR04_ECHO = 18;
constexpr uint8_t I2C_SDA = 21;
constexpr uint8_t I2C_SCL = 22;
constexpr uint8_t VL53_XSHUT = 255;
}  // namespace Pins
