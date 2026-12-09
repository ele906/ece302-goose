#include <SoftwareSerial.h>
#include <Wire.h>
#include <string.h>

#include "servo.h"
#include "tracker.h"
#include "audio.h"
#include "speed_control.h"

enum class State { IDLE, ACQUIRE, TRACK, COOLDOWN, DONE, SEARCH };

// Enable to test without camera tracking or motor movement.
constexpr bool BENCH_PECK_MODE = false;
// Enable Hall-sensor speed control. When false, D9 stays low.
constexpr bool SPEED_CONTROL_ACTIVATED = true;

constexpr byte XBEE_RX_PIN = 2;  // Arduino D2 receives from XBee DOUT (green).
constexpr byte XBEE_TX_PIN = 3;  // Arduino D3 sends to XBee DIN (white).
constexpr unsigned long USB_BAUD = 115200;
constexpr unsigned long XBEE_BAUD = 115200;
SoftwareSerial xbee(XBEE_RX_PIN, XBEE_TX_PIN);

class TelemetryOutput : public Print {
 public:
  size_t write(uint8_t value) override {
    const size_t written = Serial.write(value);
    xbee.write(value);
    return written;
  }
};

static TelemetryOutput telemetry;

constexpr unsigned long POST_PECK_PAUSE_MS = 1000;
constexpr unsigned long NO_PERSON_SCAN_DELAY_MS = 2000;
const unsigned long SEARCH_TIMEOUT_MS = 10000;
constexpr unsigned long TARGET_DROPOUT_PAUSE_MS = 250;
constexpr unsigned long FIRST_ARC_START_MS = 150;
constexpr unsigned long SCAN_ARC_MS = 1700;
constexpr unsigned long SCAN_PAUSE_MS = 250;
constexpr float SCAN_SPEED_FPS = 1.8f;
constexpr float SCAN_STARTUP_DUTY = 20.0f;
constexpr float STEERING_GAIN = 1.0f;
constexpr int NECK_X_TRAVEL = 35;    // Position counts from center in either direction.
constexpr int NECK_X_DEADBAND = 7;   // Minimum change between tracking commands.
constexpr float CRUISE_SPEED_FPS = 2.7f;
constexpr float APPROACH_SPEED_FPS = 1.0f;
constexpr uint8_t PECKS_PER_STOP = 2;
constexpr unsigned long FOLLOW_HONK_COOLDOWN_MS = 3000;
constexpr unsigned long IDLE_HONK_MIN_MS = 6000;
constexpr unsigned long IDLE_HONK_MAX_MS = 12000;

State state = State::IDLE;
State prevState = State::IDLE;
unsigned long stateStartMs = 0;
static unsigned long donePeckActivityMs = 0;
static bool postPeckCooldown = false;
static unsigned long lastPersonSeenMs = 0;
static int neckXPosition = servo::GOOSE_PWM_u0;

static void aimAtTarget() {
  const int error = tracker::getTargetXCenter() - tracker::FRAME_CENTER_X;
  const int distance = max(0, abs(error) - tracker::CENTER_THRESHOLD);
  const int usableHalfWidth = tracker::FRAME_CENTER_X - tracker::CENTER_THRESHOLD;
  const float fraction = STEERING_GAIN * min(distance, usableHalfWidth) /
                         (float)usableHalfWidth;
  const bool turnLeft = error < 0;
  const int limitUs = turnLeft ? servo::STEER_LEFT_US : servo::STEER_RIGHT_US;
  const float deltaUs = fraction * (limitUs - servo::STEER_CENTER_US);
  servo::setSteer(servo::STEER_CENTER_US + (int)deltaUs);

  const int neckTravel = map(constrain(distance, 0, usableHalfWidth),
                             0, usableHalfWidth, 0, NECK_X_TRAVEL);
  const int desiredNeckX = servo::GOOSE_PWM_u0 +
                           (turnLeft ? neckTravel : -neckTravel);
  if (abs(desiredNeckX - neckXPosition) >= NECK_X_DEADBAND ||
      (neckTravel == 0 && neckXPosition != servo::GOOSE_PWM_u0)) {
    neckXPosition = desiredNeckX;
    servo::setNeckX(neckXPosition);
  }
}

static void centerEverything() {
  servo::setSteer(servo::STEER_CENTER_US);
  if (neckXPosition != servo::GOOSE_PWM_u0) {
    neckXPosition = servo::GOOSE_PWM_u0;
    servo::setNeckX(neckXPosition);
  }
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

static void handleXBee() {
  static char line[64];
  static size_t length = 0;

  while (xbee.available()) {
    const char input = xbee.read();
    if (input == '\r') {  // PuTTY sends CR when Enter is pressed.
      xbee.write(reinterpret_cast<const uint8_t *>(line), length);
      xbee.print("\r\n");
      length = 0;
    } else if (input != '\n' && length < sizeof(line)) {
      line[length++] = input;
    }
  }
}

void setup() {
  Serial.begin(USB_BAUD);
  xbee.begin(XBEE_BAUD);
  telemetry.println(F("XBee bridge ready. Type a message and click Send."));

  if (SPEED_CONTROL_ACTIVATED && !BENCH_PECK_MODE) {
    speed_control::begin(telemetry);
  } else {
    digitalWrite(speed_control::MOTOR_PWM_PIN, LOW);
    pinMode(speed_control::MOTOR_PWM_PIN, OUTPUT);
  }
  servo::begin();
  audio::begin();
  if (BENCH_PECK_MODE) return;

  tracker::begin(telemetry);
  lastPersonSeenMs = millis();
  randomSeed(micros());

  telemetry.println(F("Goose Robot Ready!"));
}

void loop() {
  audio::update();
  handleSerialCommands();
  handleXBee();

  if (BENCH_PECK_MODE) {
    servo::update();
    return;
  }

  tracker::update(state != State::DONE);
  bool sees  = tracker::targetVisible();
  if (sees) lastPersonSeenMs = millis();
  bool lost  = tracker::targetLost();
  bool close = sees && tracker::isTooClose();
  const bool blockedByOtherPerson = tracker::personTooClose();
  static bool wasBlockedByOtherPerson = false;
  static uint8_t pecksRemaining = 0;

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
      if (!sees && !tracker::targetRecentlySeen()) {
        postPeckCooldown = false;
        state = State::COOLDOWN;
      } else if (close) {
        state = State::DONE;
      }
      break;

    case State::COOLDOWN:
      if (close) {
        state = State::DONE;
      } else if (postPeckCooldown) {
        if (sees) state = State::TRACK;
      } else if (millis() - stateStartMs >= TARGET_DROPOUT_PAUSE_MS) {
        if (sees)      state = State::TRACK;
        else if (lost) state = State::SEARCH;
      }
      break;

    case State::DONE:
      if (pecksRemaining > 0 || servo::isPecking()) {
        donePeckActivityMs = millis();
      } else if (millis() - donePeckActivityMs >= POST_PECK_PAUSE_MS &&
                 (lost || (sees && !close))) {
        tracker::clearTarget();
        sees = false;
        postPeckCooldown = true;
        state = State::COOLDOWN;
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

  if (state != State::DONE && blockedByOtherPerson && !wasBlockedByOtherPerson) {
    pecksRemaining = PECKS_PER_STOP;
  }
  wasBlockedByOtherPerson = blockedByOtherPerson;

  // Run these actions once when entering a state.
  if (state != prevState) {
    stateStartMs = millis();
    switch (state) {
      case State::DONE:
        pecksRemaining = PECKS_PER_STOP;
        donePeckActivityMs = stateStartMs;
        break;
      default: break;
    }

    prevState = state;
  }

  const bool following = state == State::TRACK && tracker::canFollow() &&
                         pecksRemaining == 0 && !servo::isPecking();
  const unsigned long scanNow = millis();
  const bool waitingForTarget = state == State::IDLE || state == State::SEARCH ||
                                state == State::COOLDOWN;
  const bool scanRequested = SPEED_CONTROL_ACTIVATED && waitingForTarget &&
                             ((state == State::COOLDOWN && postPeckCooldown) ||
                              scanNow - lastPersonSeenMs >= NO_PERSON_SCAN_DELAY_MS);
  static bool wasScanRequested = false;
  static unsigned long scanStartMs = 0;
  if (scanRequested && !wasScanRequested) scanStartMs = scanNow;
  wasScanRequested = scanRequested;
  const unsigned long scanElapsed = scanNow - scanStartMs;
  const bool inArcWindow =
      scanElapsed >= FIRST_ARC_START_MS &&
      (scanElapsed - FIRST_ARC_START_MS) % (SCAN_ARC_MS + SCAN_PAUSE_MS) < SCAN_ARC_MS;
  const bool readyToScan = scanRequested && pecksRemaining == 0 && !servo::isPecking() &&
                           tracker::canScanForward();
  const bool scanning = readyToScan && inArcWindow;
  if (readyToScan) servo::setSteer(servo::STEER_LEFT_US);
  if (SPEED_CONTROL_ACTIVATED) {
    float targetSpeed = scanning ? SCAN_SPEED_FPS : 0.0f;
    if (following) {
      const int width = constrain(tracker::getTargetWidth(),
                                  tracker::SLOW_START_W, tracker::STOP_WIDTH);
      const float approach = (width - tracker::SLOW_START_W) /
                             (float)(tracker::STOP_WIDTH - tracker::SLOW_START_W);
      targetSpeed = CRUISE_SPEED_FPS -
                    approach * (CRUISE_SPEED_FPS - APPROACH_SPEED_FPS);
    }
    speed_control::update(targetSpeed, telemetry, scanning ? SCAN_STARTUP_DUTY : 0.0f);
  }

  if (pecksRemaining > 0 && !servo::isPecking()) {
    servo::triggerPeck();
    if (servo::isPecking()) {
      audio::playHonk1();
      --pecksRemaining;
    }
  }

  static bool wasFollowing = false;
  const unsigned long followNowMs = millis();
  static unsigned long lastFollowHonkMs = followNowMs - FOLLOW_HONK_COOLDOWN_MS;
  if (following && !wasFollowing &&
      followNowMs - lastFollowHonkMs >= FOLLOW_HONK_COOLDOWN_MS) {
    audio::playHonk2();
    lastFollowHonkMs = followNowMs;
  }
  wasFollowing = following;

  // Send steering and neck commands.
  switch (state) {
    case State::IDLE:
    case State::COOLDOWN:
    case State::SEARCH:
    case State::DONE:
      if (!readyToScan) centerEverything();
      break;

    case State::ACQUIRE:
      break;

    case State::TRACK:
      if (sees || tracker::targetRecentlySeen()) aimAtTarget();
      break;

  }

  servo::update();

  static unsigned long lastPrintMs = 0;
  const unsigned long now = millis();
  static unsigned long idleSinceMs = now;
  static unsigned long idleHonkDelayMs = random(IDLE_HONK_MIN_MS, IDLE_HONK_MAX_MS);

  if (state != State::IDLE || blockedByOtherPerson ||
      pecksRemaining > 0 || servo::isPecking()) {
    idleSinceMs = now;
  } else if (now - idleSinceMs >= idleHonkDelayMs) {
    audio::playHonk1();
    Serial.println(F("Idle honk requested on D7"));
    idleSinceMs = now;
    idleHonkDelayMs = random(IDLE_HONK_MIN_MS, IDLE_HONK_MAX_MS);
  }

  if (now - lastPrintMs >= 100) {
    lastPrintMs = now;

    telemetry.print(F(">> Goose state="));
    switch (state) {
      case State::IDLE:    telemetry.print(F("IDLE"));    break;
      case State::ACQUIRE: telemetry.print(F("ACQUIRE")); break;
      case State::TRACK:   telemetry.print(F("TRACK"));   break;
      case State::COOLDOWN: telemetry.print(F("COOLDOWN")); break;
      case State::DONE:    telemetry.print(F("DONE"));    break;
      case State::SEARCH:  telemetry.print(F("SEARCH"));  break;
    }

    if (sees) {
      telemetry.print(F(" | Filtered x="));
      telemetry.print(tracker::getTargetXCenter());
      telemetry.print(F(" w="));
      telemetry.print(tracker::getTargetWidth());

    } else {
      telemetry.print(lost ? F(" | NO TRACKED PERSON") : F(" | TRACKED PERSON MISSING"));
    }

    if (state == State::DONE) {
      telemetry.println(close ? F(" | STOP: TRACKED PERSON IN PECK RANGE")
                           : F(" | STOP: WAITING AFTER PECKS"));
    } else if (blockedByOtherPerson) {
      telemetry.println(F(" | STOP: UNMATCHED PERSON TOO CLOSE OR RECENTLY BLOCKED"));
    } else if (scanning) {
      telemetry.println(F(" | SCAN ARC"));
    } else {
      telemetry.println(following ? F(" | FOLLOW") : F(" | STOP"));
    }
  }
}
