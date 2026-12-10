#pragma once
#include <Arduino.h>

namespace audio {

void begin();
void update();

void playHonk1();
void playHonk2();
void playLookAround();
void playSweep();

} // namespace audio
