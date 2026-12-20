#include "speed_control.h"
#include "bump.h"

#include <avr/interrupt.h>
#include <util/atomic.h>

namespace {

constexpr byte HALL_PIN = 4;
constexpr unsigned long PWM_HZ = 10000;
constexpr unsigned long HALL_TIMEOUT_US = 500000;
constexpr unsigned long STARTUP_TIMEOUT_US = 1500000;
constexpr unsigned long MIN_HALL_PERIOD_US = 2000;
constexpr unsigned long TELEMETRY_INTERVAL_MS = 1000;
constexpr byte MAGNET_COUNT = 5;
constexpr float DISTANCE_PER_PULSE_FT = 0.6720f / MAGNET_COUNT;
constexpr float BASE_DUTY_PER_FPS = 13.5f;
constexpr float MAX_BASE_DUTY = 27.0f;
constexpr float MAX_DUTY = 35.0f;
constexpr float KP = 13.0f;
constexpr float KI = 5.5f;
constexpr float KD = 0.8f;
constexpr uint16_t PWM_TOP = F_CPU / PWM_HZ - 1;

volatile bool hallWasHigh = false;
volatile bool haveHallEdge = false;
volatile unsigned long lastHallEdgeUs = 0;
volatile unsigned long hallPeriodUs = 0;
volatile uint16_t hallSample = 0;

bool motorArmed = false;
volatile bool bumpStop = false;
bool feedbackActive = false;
bool hallFault = false;
unsigned long armedAtUs = 0;
uint16_t usedHallSample = 0;
float integral = 0;
float previousSpeed = 0;
float motorDuty = 0;
unsigned long controlPeriods[MAGNET_COUNT];
unsigned long controlPeriodSum = 0;
byte controlPeriodCount = 0;
byte nextControlPeriod = 0;
unsigned long lastTelemetryAt = 0;

void setMotorDuty(float duty) {
  duty = constrain(duty, 0.0f, MAX_DUTY);
  motorDuty = duty;
  if (duty <= 0.0f) {
    digitalWrite(speed_control::MOTOR_PWM_PIN, LOW);
    return;
  }

  const long compare = lroundf(duty * (PWM_TOP + 1) / 100.0f);
  OCR1A = constrain(compare, 1L, (long)PWM_TOP);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (!bumpStop && !bump::obstaclePresent()) TCCR1A |= _BV(COM1A1);
  }
}

void armMotor(float baseDuty) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    haveHallEdge = false;
    hallPeriodUs = 0;
    usedHallSample = hallSample;
  }
  armedAtUs = micros();
  feedbackActive = false;
  integral = 0;
  previousSpeed = 0;
  controlPeriodSum = 0;
  controlPeriodCount = 0;
  nextControlPeriod = 0;
  motorArmed = true;
  setMotorDuty(baseDuty);
}

void applyFeedback(unsigned long periodUs, uint16_t sample, float targetSpeedFps,
                   float baseDuty) {
  // Average the pulse intervals across the magnets.
  if (controlPeriodCount == MAGNET_COUNT) {
    controlPeriodSum -= controlPeriods[nextControlPeriod];
  } else {
    ++controlPeriodCount;
  }
  controlPeriods[nextControlPeriod] = periodUs;
  controlPeriodSum += periodUs;
  nextControlPeriod = (nextControlPeriod + 1) % MAGNET_COUNT;

  const float controlSpeed = DISTANCE_PER_PULSE_FT * 1000000.0f *
                             controlPeriodCount / controlPeriodSum;
  const float dt = periodUs / 1000000.0f;
  const float error = targetSpeedFps - controlSpeed;
  const float derivative = feedbackActive ? (previousSpeed - controlSpeed) / dt : 0;
  const float nextIntegral = constrain(integral + error * dt, -50.0f, 50.0f);
  const float nextDuty = baseDuty + KP * error + KI * nextIntegral + KD * derivative;
  if ((nextDuty >= 0.0f && nextDuty <= MAX_DUTY) ||
      (nextDuty > MAX_DUTY && error < 0.0f) || (nextDuty < 0.0f && error > 0.0f)) {
    integral = nextIntegral;
  }
  setMotorDuty(baseDuty + KP * error + KI * integral + KD * derivative);
  previousSpeed = controlSpeed;
  usedHallSample = sample;
  feedbackActive = true;
}

} // namespace

// Sample Uno R3 D4 (PD4) each PWM cycle. SoftwareSerial owns PCINT2_vect.
ISR(TIMER1_OVF_vect) {
  // Disconnect PWM even when the main loop is busy. D9's output latch is LOW.
  if (bump::obstaclePresent()) {
    TCCR1A &= ~_BV(COM1A1);
    bumpStop = true;
  }
  const bool hallHigh = (PIND & _BV(PD4)) != 0;
  const bool fallingEdge = hallWasHigh && !hallHigh;
  hallWasHigh = hallHigh;
  if (!fallingEdge) return;

  const unsigned long now = micros();
  const unsigned long period = now - lastHallEdgeUs;
  if (haveHallEdge && period < MIN_HALL_PERIOD_US) return;

  hallPeriodUs = haveHallEdge && period < HALL_TIMEOUT_US ? period : 0;
  lastHallEdgeUs = now;
  haveHallEdge = true;
  ++hallSample;
}

namespace speed_control {

void begin(Print &telemetry) {
  digitalWrite(MOTOR_PWM_PIN, LOW);
  pinMode(MOTOR_PWM_PIN, OUTPUT);
  // Fast PWM with ICR1 as TOP leaves Timer0 available for micros() and millis().
  TCCR1A = _BV(WGM11);
  TCCR1B = 0;
  TCNT1 = 0;
  ICR1 = PWM_TOP;

  // The A1104 pulls its open-drain output low when it detects a magnet.
  pinMode(HALL_PIN, INPUT_PULLUP);
  hallWasHigh = digitalRead(HALL_PIN) == HIGH;
  TIFR1 = _BV(TOV1);
  TIMSK1 = _BV(TOIE1);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
  telemetry.println(F("Hall speed control enabled (D4 Hall, D9 PWM)"));
}

void update(float targetSpeedFps, Print &telemetry, float startupDutyOverride) {
  // Consume even brief hits and reset the controller before restarting.
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (bumpStop || bump::obstaclePresent()) targetSpeedFps = 0;
    bumpStop = false;
  }
  const bool driveRequested = targetSpeedFps > 0.0f;
  const float baseDuty = min(BASE_DUTY_PER_FPS * targetSpeedFps, MAX_BASE_DUTY);
  const float startupDuty = startupDutyOverride > 0.0f ? startupDutyOverride : baseDuty;
  if (!driveRequested) {
    if (motorArmed) setMotorDuty(0);
    motorArmed = false;
    hallFault = false;
  } else if (!motorArmed && !hallFault) {
    armMotor(startupDuty);
  }

  unsigned long edgeAtUs;
  unsigned long periodUs;
  uint16_t sample;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    edgeAtUs = lastHallEdgeUs;
    periodUs = hallPeriodUs;
    sample = hallSample;
  }

  const unsigned long now = micros();
  const bool speedValid = periodUs != 0 && now - edgeAtUs < HALL_TIMEOUT_US;
  if (motorArmed) {
    if ((feedbackActive && !speedValid) ||
        (!feedbackActive && now - armedAtUs >= STARTUP_TIMEOUT_US)) {
      motorArmed = false;
      // Wait for the follow request to end before trying another startup.
      hallFault = true;
      setMotorDuty(0);
      telemetry.println(F("Motor stopped: Hall feedback timeout."));
    } else if (speedValid && sample != usedHallSample) {
      applyFeedback(periodUs, sample, targetSpeedFps, baseDuty);
    } else if (!feedbackActive) {
      setMotorDuty(startupDuty);
    }
  }

  const unsigned long nowMs = millis();
  if (nowMs - lastTelemetryAt >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryAt = nowMs;
    const float speedFps = speedValid ? DISTANCE_PER_PULSE_FT * 1000000.0f / periodUs : 0;
    telemetry.print(F("Motor state="));
    if (hallFault) {
      telemetry.print(F("HALL_TIMEOUT"));
    } else if (!motorArmed) {
      telemetry.print(F("STOPPED"));
    } else {
      telemetry.print(feedbackActive ? F("RUNNING") : F("STARTING"));
    }
    telemetry.print(F(" target_ft_s="));
    telemetry.print(targetSpeedFps, 2);
    telemetry.print(F(" speed_ft_s="));
    telemetry.print(speedFps, 2);
    telemetry.print(F(" duty_pct="));
    telemetry.print(motorDuty, 1);
    telemetry.print(F(" ticks_us="));
    telemetry.print(speedValid ? periodUs : 0);
    telemetry.print(F(" hall_ticks="));
    telemetry.println(sample);
  }
}

} // namespace speed_control


