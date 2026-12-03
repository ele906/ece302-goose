#include <Wire.h>
#include <SoftwareSerial.h>

#include "servo.h"
#include "tracker.h"
#include "audio.h"
#include "speed.h"

SoftwareSerial xbee(10, 11); // DOUT -> 10 (Rx), DIN -> 11 (Tx)

enum class State { IDLE, ACQUIRE, TRACK, PECK, DONE, SEARCH };

const unsigned long DONE_HOLD_MS = 5000;
const unsigned long SEARCH_TIMEOUT_MS = 10000;

State state = State::IDLE;
State prevState = State::IDLE;
unsigned long stateStartMs = 0;
bool pecked = false;

static void aimAtTarget() {
  int error = tracker::getTargetXCenter() - tracker::FRAME_CENTER_X;

  if (abs(error) <= tracker::CENTER_THRESHOLD) {
    servo::setSteer(servo::STEER_PWM_u0);
  } else {
    servo::setSteer(servo::STEER_PWM_u0 + (error / 2));
  }
  servo::setNeckX(servo::GOOSE_PWM_u0 + (error / 4));
}

static void centerEverything() {
  servo::setSteer(servo::STEER_PWM_u0);
  servo::setNeckX(servo::GOOSE_PWM_u0);
}

void setup() {
  Serial.begin(115200);
  xbee.begin(115200);

  speed::begin();
  tracker::begin();
  audio::begin();
  servo::begin();

  Serial.println(F("Goose Robot Ready!"));
}

void loop() {
  tracker::update();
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
      else if (close) state = State::PECK;
      else if (sees)  state = State::TRACK;
      break;

    case State::TRACK:
      if (lost)       state = State::SEARCH;
      else if (close) state = State::PECK;
      break;

    case State::PECK:
      if (pecked) {
        if (!servo::isPecking()) state = State::DONE;
      } else if (lost) {
        state = State::SEARCH;
      } else if (sees && !close) {
        state = State::TRACK;
      }
      break;

    case State::DONE:
      // Wait for the hold time to pass and the person to leave.
      if (millis() - stateStartMs > DONE_HOLD_MS && !sees) {
        state = State::IDLE;
      }
      break;

    case State::SEARCH:
      if (close)      state = State::PECK;
      else if (sees)  state = State::TRACK;
      else if (millis() - stateStartMs > SEARCH_TIMEOUT_MS) {
        state = State::IDLE;
      }
      break;
  }

  // Run these actions once when entering a state.
  if (state != prevState) {
    stateStartMs = millis();
    if (state == State::PECK) pecked = false;

    switch (state) {
      case State::ACQUIRE: audio::playSuccess(); break;
      case State::SEARCH:  audio::playHonk2();   break;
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
      if (sees) aimAtTarget();
      if (follow) {
        speed::driveForWidth(tracker::getTargetWidth(),
                             tracker::SLOW_START_W,
                             tracker::STOP_WIDTH);
      } else {
        speed::stop();
      }
      break;

    case State::PECK:
      speed::stop();
      if (sees) aimAtTarget();

      if (close && !pecked) {
        servo::triggerPeck();
        if (servo::isPecking()) {
          audio::playHonk1();
          pecked = true;
        }
      }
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
      case State::PECK:    Serial.print(F("PECK"));    break;
      case State::DONE:    Serial.print(F("DONE"));    break;
      case State::SEARCH:  Serial.print(F("SEARCH"));  break;
    }

    if (sees) {
      Serial.print(F(" | Filtered x="));
      Serial.print(tracker::getTargetXCenter());
      Serial.print(F(" w="));
      Serial.print(tracker::getTargetWidth());

      if (close) Serial.print(F(" | TOO CLOSE"));
    } else {
      Serial.print(lost ? F(" | NO PERSON") : F(" | PERSON MISSING"));
    }

    Serial.println((state == State::TRACK && follow)
                       ? F(" | FOLLOW")
                       : F(" | STOP"));
  }
}
