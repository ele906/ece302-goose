#include <Wire.h>
#include <string.h>

#include "servo.h"
#include "tracker.h"
#include "audio.h"
#include "speed.h"

enum class State { IDLE, ACQUIRE, TRACK, DONE, SEARCH };

// Enable to test without camera tracking or motor movement.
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

static void handleSerialCommands() {
  static char command[sizeof("honk2")];
  static uint8_t length = 0;
  static bool overflow = false;

  while (Serial.available()) {
    const char input = Serial.read();
    if (input == '\r' || input == '\n') {
      if (!overflow && length > 0) {
        command[length] = '\0';
        if (strcmp(command, "honk") == 0 || strcmp(command, "honk1") == 0) {
          audio::playHonk1();
          Serial.println(F("Honk 1 requested on D7"));
        } else if (strcmp(command, "honk2") == 0) {
          audio::playHonk2();
          Serial.println(F("Honk 2 requested on D8"));
        }
      }
      length = 0;
      overflow = false;
    } else if (BENCH_PECK_MODE && input == 'p' && length == 0 && !overflow) {
      servo::triggerPeck();
    } else if (length < sizeof(command) - 1) {
      command[length++] = input;
    } else {
      overflow = true;
    }
  }
}

void setup() {
  Serial.begin(115200);

  speed::begin();
  speed::stop();
  servo::begin();
  audio::begin();
  if (BENCH_PECK_MODE) return;

  tracker::begin();

  Serial.println(F("Goose Robot Ready!"));
}

void loop() {
  audio::update();
  handleSerialCommands();

  if (BENCH_PECK_MODE) {
    speed::stop();
    servo::update();
    return;
  }

  tracker::update(state != State::DONE);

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
