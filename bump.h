#pragma once
#include <Arduino.h>

namespace bump {

void begin();
// Uno A0 is PC0. Keep the timer interrupt's input check short.
extern volatile bool enabled;
inline bool obstaclePresent() {
  return enabled && (PINC & _BV(PC0)) == 0;
}

} // namespace bump
