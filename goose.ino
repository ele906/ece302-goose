#include <Wire.h>
#include <SoftwareSerial.h>

#include "servo.h"
#include "tracker.h"
#include "audio.h"
#include "speed.h"

SoftwareSerial xbee(10, 11); // DOUT -> 10 (Rx), DIN -> 11 (Tx)

enum class State { IDLE, ACQUIRE, TRACK, DONE, SEARCH };

// Enable for a stationary bench test. Send 'p' over USB serial at 115200.
constexpr bool BENCH_PECK_MODE = false;

const unsigned long DONE_HOLD_MS = 5000;
const unsigned long SEARCH_TIMEOUT_MS = 10000;
constexpr float STEERING_GAIN = 0.5f;

State state = State::IDLE;
State prevState = State::IDLE;
unsigned long stateStartMs = 0;

static void aimAtTarget() {
  const int error = tracker::getTargetXCenter() - tracker::FRAME_CENTER_X;
  const int distance = max(0, abs(error) - tracker::CENTER_THRESHOLD);
  const int usableHalfWidth = tracker::FRAME_CENTER_X - tracker::CENTER_THRESHOLD;
  const float fraction = min(distance, usableHalfWidth) / (float)usableHalfWidth;
  const int limitUs = error < 0 ? servo::STEER_LEFT_US : servo::STEER_RIGHT_US;
  const float deltaUs = fraction * STEERING_GAIN * (limitUs - servo::STEER_CENTER_US);
  servo::setSteer(servo::STEER_CENTER_US + (int)deltaUs);
}

static void centerEverything() {
  servo::setSteer(servo::STEER_CENTER_US);
  servo::setNeckX(servo::GOOSE_PWM_u0);
}

void setup() {
  Serial.begin(115200);
  xbee.begin(115200);

  speed::begin();
  speed::stop();
  servo::begin();
  if (BENCH_PECK_MODE) return;

  tracker::begin();
  audio::begin();

  Serial.println(F("Goose Robot Ready!"));
}

void loop() {
  if (BENCH_PECK_MODE) {
    speed::stop();
    if (Serial.available() && Serial.read() == 'p') servo::triggerPeck();
    servo::update();
    return;
  }

  tracker::update(state != State::DONE);
  audio::update();

  bool sees  = tracker::targetVisible();
  bool lost  = tracker::targetLost();
  bool close = sees && tracker::isTooClose();
  bool follow = tracker::canFollow();

  // Update the state from the current camera reading.
  switch (state) {
    case State::IDLE:
      if (sees) state = State::ACQUIRE;
      break;

    case State::ACQUIRE:
      if (lost)       state = State::SEARCH;
      else if (close) state = State::DONE;
      else if (sees)  state = State::TRACK;
      break;

    case State::TRACK:
      if (lost)       state = State::SEARCH;
      else if (close) state = State::DONE;
      break;

    case State::DONE:
      // Rearm once the completed target has left or backed out of stop range.
      if (millis() - stateStartMs >= DONE_HOLD_MS && (lost || (sees && !close))) {
        tracker::clearTarget();
        state = State::IDLE;
      }
      break;

    case State::SEARCH:
      if (close)      state = State::DONE;
      else if (sees)  state = State::TRACK;
      else if (millis() - stateStartMs > SEARCH_TIMEOUT_MS) {
        state = State::IDLE;
      }
      break;
  }

  // Run these actions once when entering a state.
  if (state != prevState) {
    stateStartMs = millis();
    switch (state) {
      case State::ACQUIRE: audio::playSuccess(); break;
      case State::SEARCH:  audio::playHonk2();   break;
      case State::DONE:
        speed::stop();
        audio::playHonk1();
        break;
      default: break;
    }

    prevState = state;
  }

  // Send motor, steering, and neck commands.
  switch (state) {
    case State::IDLE:
    case State::SEARCH:
    case State::DONE:
      speed::stop();
      centerEverything();
      break;

    case State::ACQUIRE:
      speed::stop();
      break;

    case State::TRACK:
      if (follow) {
        speed::driveForWidth(tracker::getTargetWidth(),
                             tracker::SLOW_START_W,
                             tracker::STOP_WIDTH);
      } else {
        speed::stop();
      }
      if (sees) aimAtTarget();
      break;

  }

  servo::update();

  static unsigned long lastPrintMs = 0;
  const unsigned long now = millis();

  if (now - lastPrintMs >= 100) {
    lastPrintMs = now;

    Serial.print(F(">> Goose state="));
    switch (state) {
      case State::IDLE:    Serial.print(F("IDLE"));    break;
      case State::ACQUIRE: Serial.print(F("ACQUIRE")); break;
      case State::TRACK:   Serial.print(F("TRACK"));   break;
      case State::DONE:    Serial.print(F("DONE"));    break;
      case State::SEARCH:  Serial.print(F("SEARCH"));  break;
    }

    if (sees) {
      Serial.print(F(" | Filtered x="));
      Serial.print(tracker::getTargetXCenter());
      Serial.print(F(" w="));
      Serial.print(tracker::getTargetWidth());

    } else {
      Serial.print(lost ? F(" | NO PERSON") : F(" | PERSON MISSING"));
    }

    if (tracker::personTooClose()) Serial.print(F(" | PERSON TOO CLOSE"));
    Serial.println((state == State::TRACK && follow)
                       ? F(" | FOLLOW")
                       : F(" | STOP"));
  }
}
