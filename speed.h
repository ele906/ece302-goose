#pragma once
#include <Arduino.h>

namespace speed {

constexpr int   PIN_MOTOR     = 9;      // PWM pin (3/5/6 are used by audio, 10/11 by XBee)
constexpr float IDLE_PERCENT  = 29.0f;  // stopped/idle duty cycle (your old u0, confirm this)
constexpr float MAX_PERCENT   = 40.0f;  // top speed for now, raise slowly while testing

void begin();
void setPercent(float percent);   // set duty cycle directly (clamped to IDLE..MAX)
void stop();                      // back to idle
void driveForWidth(int w, int slowStartW, int stopW);  // fast when far, slows to idle when close

} // namespace speed