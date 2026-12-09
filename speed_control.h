#pragma once
#include <Arduino.h>

namespace speed_control {

constexpr byte MOTOR_PWM_PIN = 9;

void begin(Print &telemetry = Serial);
void update(float targetSpeedFps, Print &telemetry = Serial);

} // namespace speed_control
