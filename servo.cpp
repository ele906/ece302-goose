#include "servo.h"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <avr/interrupt.h>

namespace {

// Timer2 schedules both 50 Hz steering pulses. Timer1 drives D9 motor PWM.
constexpr unsigned long TIMER2_HZ = F_CPU / 256UL;
constexpr uint16_t FRAME_TICKS = TIMER2_HZ / 50;
constexpr uint8_t SLOTS_PER_FRAME = 5;
constexpr uint8_t SLOT_TICKS = FRAME_TICKS / SLOTS_PER_FRAME;

constexpr uint8_t pulseTicks(int pulseUs) {
  return (pulseUs * TIMER2_HZ + 500000UL) / 1000000UL;
}

volatile uint8_t steeringTicks = pulseTicks(servo::STEER_CENTER_US);

} // namespace

ISR(TIMER2_COMPA_vect) {
  static uint8_t slot = SLOTS_PER_FRAME - 1;
  if (++slot == SLOTS_PER_FRAME) {
    slot = 0;
    OCR2B = steeringTicks;
    TIFR2 = _BV(OCF2B);
    digitalWrite(servo::STEERING_PIN_1, HIGH);
    digitalWrite(servo::STEERING_PIN_2, HIGH);
    TIMSK2 |= _BV(OCIE2B);
  }
}

ISR(TIMER2_COMPB_vect) {
  digitalWrite(servo::STEERING_PIN_1, LOW);
  digitalWrite(servo::STEERING_PIN_2, LOW);
  TIMSK2 &= ~_BV(OCIE2B);
}

namespace servo {

static Adafruit_PWMServoDriver pwm;

static int neckXCount = GOOSE_PWM_u0;   // left/right target
static int neckYRest  = GOOSE_PWM_u0;   // up/down resting position
static int neckYCount = GOOSE_PWM_u0;   // up/down value actually written

static bool pecking = false;
static unsigned long peckStartMs = 0;
static unsigned long lastPeckEndMs = 0;

static int clampNeck(int pwmCount) {
  if (pwmCount < GOOSE_PWM_MIN) pwmCount = GOOSE_PWM_MIN;
  if (pwmCount > GOOSE_PWM_MAX) pwmCount = GOOSE_PWM_MAX;
  return pwmCount;
}

void begin() {
  pinMode(STEERING_PIN_1, OUTPUT);
  pinMode(STEERING_PIN_2, OUTPUT);
  digitalWrite(STEERING_PIN_1, LOW);
  digitalWrite(STEERING_PIN_2, LOW);
  TIMSK2 = 0;
  TCCR2B = 0;
  TCCR2A = _BV(WGM21);
  TCNT2 = 0;
  OCR2A = SLOT_TICKS - 1;
  TIFR2 = _BV(OCF2A) | _BV(OCF2B);
  TIMSK2 = _BV(OCIE2A);
  TCCR2B = _BV(CS22) | _BV(CS21);  // prescale by 256

  Wire.begin();
  pwm.begin();
  pwm.setPWMFreq(50);

  pwm.setPWM(NECK_Y_PWM_CHANNEL, 0, GOOSE_PWM_u0);
  pwm.setPWM(NECK_X_CHANNEL,     0, GOOSE_PWM_u0);
}

void setSteer(int pulseUs) {
  steeringTicks = pulseTicks(constrain(pulseUs, STEER_LEFT_US, STEER_RIGHT_US));
}

void setNeckX(int pwmCount) { neckXCount = clampNeck(pwmCount); }
void setNeckY(int pwmCount) { neckYRest  = clampNeck(pwmCount); }

void triggerPeck() {
  if (pecking) return;
  if (lastPeckEndMs != 0 && millis() - lastPeckEndMs < PECK_COOLDOWN_MS) return;
  pecking = true;
  peckStartMs = millis();
}

bool isPecking() { return pecking; }

static void servicePeck() {
  if (!pecking) { neckYCount = neckYRest; return; }

  unsigned long t = millis() - peckStartMs;
  if (t < PECK_DOWN_MS + PECK_HOLD_MS) {
    neckYCount = clampNeck(PECK_PWM);       // forward
  } else if (t < PECK_DOWN_MS + PECK_HOLD_MS + PECK_UP_MS) {
    neckYCount = neckYRest;                 // back to rest
  } else {
    pecking = false;
    lastPeckEndMs = millis();
    neckYCount = neckYRest;
  }
}

void update() {
  servicePeck();
  pwm.setPWM(NECK_Y_PWM_CHANNEL, 0, neckYCount);
  pwm.setPWM(NECK_X_CHANNEL,     0, neckXCount);
}

} // namespace servo
