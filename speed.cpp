#include "speed.h"

namespace speed {

static int toPwm(float percent) {
  return (int)(percent * 255.0f / 100.0f + 0.5f);
}

void begin() {
  pinMode(PIN_MOTOR, OUTPUT);
  analogWrite(PIN_MOTOR, toPwm(IDLE_PERCENT));   // idle on boot
}

void setPercent(float percent) {
  if (percent < IDLE_PERCENT) percent = IDLE_PERCENT;
  if (percent > MAX_PERCENT)  percent = MAX_PERCENT;
  analogWrite(PIN_MOTOR, toPwm(percent));
}

void stop() {
  analogWrite(PIN_MOTOR, toPwm(IDLE_PERCENT));
}

void driveForWidth(int w, int slowStartW, int stopW) {
  float p;
  if (w >= stopW)           p = IDLE_PERCENT;
  else if (w <= slowStartW) p = MAX_PERCENT;
  else p = MAX_PERCENT - (MAX_PERCENT - IDLE_PERCENT) * (float)(w - slowStartW) / (float)(stopW - slowStartW);
  setPercent(p);
}

} // namespace speed