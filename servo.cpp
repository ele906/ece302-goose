#include "servo.h"
#include <avr/interrupt.h>

namespace {

// Timer2 schedules the 50 Hz steering and neck pulses. Timer1 drives D9 motor PWM.
constexpr unsigned long TIMER2_HZ = F_CPU / 256UL;
constexpr uint16_t FRAME_TICKS = TIMER2_HZ / 50;
constexpr uint8_t SLOTS_PER_FRAME = 5;
constexpr uint8_t SLOT_TICKS = FRAME_TICKS / SLOTS_PER_FRAME;

constexpr uint8_t pulseTicks(int pulseUs) {
  return (pulseUs * TIMER2_HZ + 500000UL) / 1000000UL;
}

constexpr uint8_t neckPulseTicks(int position) {
  return pulseTicks(position * 20000UL / 4096);
}

volatile uint8_t steeringTicks = pulseTicks(servo::STEER_CENTER_US);
volatile uint8_t neckXTicks = neckPulseTicks(servo::GOOSE_PWM_u0);
volatile uint8_t neckYTicks = 0;  // Zero skips the peck servo's pulse slot.

} // namespace

ISR(TIMER2_COMPA_vect) {
  static uint8_t slot = SLOTS_PER_FRAME - 1;
  if (++slot == SLOTS_PER_FRAME) {
    slot = 0;
    OCR2B = steeringTicks;
    TIFR2 = _BV(OCF2B);
    digitalWrite(servo::STEERING_PIN, HIGH);
    TIMSK2 |= _BV(OCIE2B);
  } else if (slot == 1 && neckYTicks != 0) {
    OCR2B = neckYTicks;
    TIFR2 = _BV(OCF2B);
    digitalWrite(servo::NECK_Y_PIN, HIGH);
    TIMSK2 |= _BV(OCIE2B);
  } else if (slot == 2) {
    OCR2B = neckXTicks;
    TIFR2 = _BV(OCF2B);
    digitalWrite(servo::NECK_X_PIN, HIGH);
    TIMSK2 |= _BV(OCIE2B);
  }
}

ISR(TIMER2_COMPB_vect) {
  digitalWrite(servo::STEERING_PIN, LOW);
  digitalWrite(servo::NECK_Y_PIN, LOW);
  digitalWrite(servo::NECK_X_PIN, LOW);
  TIMSK2 &= ~_BV(OCIE2B);
}

namespace servo {

static int neckYRest  = GOOSE_PWM_u0;   // up/down resting position

static bool pecking = false;
static unsigned long peckStartMs = 0;
static unsigned long lastPeckEndMs = 0;

static int clampNeck(int pwmCount) {
  if (pwmCount < GOOSE_PWM_MIN) pwmCount = GOOSE_PWM_MIN;
  if (pwmCount > GOOSE_PWM_MAX) pwmCount = GOOSE_PWM_MAX;
  return pwmCount;
}

void begin() {
  pinMode(STEERING_PIN, OUTPUT);
  pinMode(NECK_Y_PIN, OUTPUT);
  pinMode(NECK_X_PIN, OUTPUT);
  digitalWrite(STEERING_PIN, LOW);
  digitalWrite(NECK_Y_PIN, LOW);
  digitalWrite(NECK_X_PIN, LOW);
  TIMSK2 = 0;
  TCCR2B = 0;
  TCCR2A = _BV(WGM21);
  TCNT2 = 0;
  OCR2A = SLOT_TICKS - 1;
  TIFR2 = _BV(OCF2A) | _BV(OCF2B);
  TIMSK2 = _BV(OCIE2A);
  TCCR2B = _BV(CS22) | _BV(CS21);  // prescale by 256

}

void setSteer(int pulseUs) {
  steeringTicks = pulseTicks(constrain(pulseUs, STEER_LEFT_US, STEER_RIGHT_US));
}

void setNeckX(int pwmCount) { neckXTicks = neckPulseTicks(clampNeck(pwmCount)); }
void setNeckY(int pwmCount) { neckYRest  = clampNeck(pwmCount); }

void triggerPeck() {
  if (pecking) return;
  if (lastPeckEndMs != 0 && millis() - lastPeckEndMs < PECK_COOLDOWN_MS) return;
  pecking = true;
  peckStartMs = millis();
}

bool isPecking() { return pecking; }

void cancelPeck() {
  pecking = false;
  neckYTicks = 0;
}

static int servicePeck() {
  if (!pecking) return 0;

  unsigned long t = millis() - peckStartMs;
  if (t < PECK_DOWN_MS + PECK_HOLD_MS) {
    return clampNeck(PECK_PWM);
  }
  if (t >= PECK_DOWN_MS + PECK_HOLD_MS + PECK_UP_MS) {
    pecking = false;
    lastPeckEndMs = millis();
    return 0;
  }
  return neckYRest;
}

void update() {
  // Convert the existing 12-bit, 50 Hz position settings to pulse widths.
  neckYTicks = neckPulseTicks(servicePeck());
}

} // namespace servo
