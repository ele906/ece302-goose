#pragma once
#include <Arduino.h>

namespace servo {

constexpr uint8_t NECK_Y_PIN = 11;      // Arduino D11, up/down
constexpr uint8_t NECK_X_PIN = 10;      // Arduino D10, left/right

// ------ Steering ------
constexpr uint8_t STEERING_PIN = 5;
constexpr int STEER_LEFT_US = 1200;
constexpr int STEER_CENTER_US = 1600;
constexpr int STEER_RIGHT_US = 2000;

// ------ Goose Neck PWM (both neck servos) ------
constexpr int GOOSE_PWM_u0  = 300;
constexpr int GOOSE_PWM_MIN = 250;
constexpr int GOOSE_PWM_MAX = 350;

// ------ Peck ------
constexpr int PECK_PWM = GOOSE_PWM_MAX;          // Confirm down direction on the bench.
constexpr unsigned long PECK_DOWN_MS     = 200;  // time to reach forward position
constexpr unsigned long PECK_HOLD_MS     = 100;  // stay forward
constexpr unsigned long PECK_UP_MS       = 250;  // time to return
constexpr unsigned long PECK_COOLDOWN_MS = 1500; // min gap between pecks

void begin();
void update();                 // call every loop()

void setSteer(int pulseUs);
void setNeckX(int pwmCount);   // left/right aim
void setNeckY(int pwmCount);   // up/down resting position; peck returns here

void triggerPeck();            // safe to call every loop
void cancelPeck();
bool isPecking();

} // namespace servo
