#pragma once
#include <Arduino.h>

namespace audio {

// Arduino pins wired to the sound board's two active-low trigger inputs.
constexpr int PIN_HONK_1 = 7;
constexpr int PIN_HONK_2 = 8;

constexpr unsigned long TRIGGER_PULSE_MS = 150;

void begin();
void update(); // MUST be called every loop()

void playHonk1();
void playHonk2();

} // namespace audio
