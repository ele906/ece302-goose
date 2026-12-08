#pragma once
#include <Arduino.h>

namespace speed {

constexpr int   PIN_MOTOR     = 9;      // Motor PWM pin
constexpr float IDLE_PERCENT  = 0.0f;  // zero duty cycle stops the motor
constexpr float MAX_PERCENT   = 40.0f;  // top speed for now, raise slowly while testing

void begin();
void setPercent(float percent);   // set duty cycle directly (clamped to IDLE..MAX)
void stop();                      // back to idle
void driveForWidth(int w, int slowStartW, int stopW);  // fast when far, slows to idle when close

} // namespace speed
