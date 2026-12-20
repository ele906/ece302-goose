#include <SoftwareSerial.h>
#include <Wire.h>
#include <stdlib.h>
#include <string.h>

#include "servo.h"
#include "tracker.h"
#include "audio.h"
#include "speed_control.h"
#include "bump.h"

enum class State { IDLE, ACQUIRE, TRACK, COOLDOWN, DONE, SEARCH };

// Enable to test without camera tracking or motor movement.
constexpr bool BENCH_PECK_MODE = false;
// Enable Hall-sensor speed control. When false, D9 stays low.
constexpr bool SPEED_CONTROL_ACTIVATED = true;
constexpr bool BUMP_SENSOR_ON = true;  // A0 LOW stops drive until clear.
constexpr bool SPARSE_PRINT_STATEMENTS = true;
constexpr unsigned long STATE_PRINT_INTERVAL_MS = SPARSE_PRINT_STATEMENTS ? 1000 : 100;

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
constexpr unsigned long SCAN_ARC_MS = 2200;
constexpr unsigned long SCAN_PAUSE_MS = 250;
constexpr float SCAN_SPEED_FPS = 1.8f;
constexpr float SCAN_STARTUP_DUTY = 20.0f;
constexpr float STEERING_GAIN = 1.0f;
constexpr int NECK_X_TRAVEL = 35;    // Position counts from center in either direction.
constexpr int NECK_X_DEADBAND = 7;   // Minimum change between tracking commands.
constexpr float MAX_CRUISE_SPEED_FPS = 3.2f;
constexpr float MIN_CRUISE_SPEED_FPS = 0.1f;
constexpr float APPROACH_SPEED_FPS = 1.0f;
constexpr uint8_t PECKS_PER_STOP = 2;
constexpr unsigned long APPROACH_HONK_COOLDOWN_MS = 3000;
constexpr unsigned long SCAN_SOUND_GAP_MS = 3000;
constexpr unsigned long IDLE_HONK_MIN_MS = 6000;
constexpr unsigned long IDLE_HONK_MAX_MS = 12000;

State state = State::IDLE;
State prevState = State::IDLE;
unsigned long stateStartMs = 0;
static unsigned long donePeckActivityMs = 0;
static bool postPeckCooldown = false;
static unsigned long lastPersonSeenMs = 0;
static int neckXPosition = servo::GOOSE_PWM_u0;
static bool stoppedByXBee = false;
static uint8_t pecksRemaining = 0;
static float cruiseSpeedFps = MAX_CRUISE_SPEED_FPS;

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

static void handleHonkCommand(const char *command, size_t length, Print &reply) {
  if ((length != 4 && length != 5) || memcmp(command, "honk", 4) != 0) return;

  const char track = length == 4 ? '1' : command[4];
  switch (track) {
    case '1': audio::playHonk1(); break;
    case '2': audio::playHonk2(); break;
    case '3': audio::playLookAround(); break;
    case '4': audio::playSweep(); break;
    default: return;
  }
  reply.print(F("Audio track "));
  reply.print(track);
  reply.println(F(" requested"));
}

static void handleSerialCommands() {
  static char command[5];
  static uint8_t length = 0;
  static bool overflow = false;

  while (Serial.available()) {
    const char input = Serial.read();
    if (input == '\r' || input == '\n') {
      if (!overflow) handleHonkCommand(command, length, Serial);
      length = 0;
      overflow = false;
    } else if (BENCH_PECK_MODE && !stoppedByXBee && input == 'p' && length == 0 && !overflow) {
      if (!servo::isPecking()) {
        servo::triggerPeck();
        if (servo::isPecking()) audio::playHonk1();
      }
    } else if (length < sizeof(command)) {
      command[length++] = input;
    } else {
      overflow = true;
    }
  }
}

static void handleSpeedCommand(const char *value) {
  char *end;
  const float requestedSpeed = strtod(value, &end);
  if (end == value || !(requestedSpeed >= MIN_CRUISE_SPEED_FPS &&
                        requestedSpeed <= MAX_CRUISE_SPEED_FPS)) {
    xbee.println(F("Use s <speed in ft/s> from 0.1 to 3.2."));
    return;
  }
  while (*end == ' ' || *end == '\t') ++end;
  if (*end != '\0') {
    xbee.println(F("Use s <speed in ft/s> from 0.1 to 3.2."));
    return;
  }
  cruiseSpeedFps = requestedSpeed;
  xbee.print(F("Follow speed target set to "));
  xbee.print(cruiseSpeedFps, 2);
  xbee.println(F(" ft/s."));
}

static void handleXBee() {
  static char line[65];
  static size_t length = 0;
  static bool overflow = false;

  while (xbee.available()) {
    const char input = xbee.read();
    if (input == '\r' || input == '\n') {
      if (input == '\r' || length > 0) {
        if (length == 4 && memcmp(line, "stop", 4) == 0) {
          stoppedByXBee = true;
          if (SPEED_CONTROL_ACTIVATED && !BENCH_PECK_MODE) {
            speed_control::update(0.0f, Serial);
          }
          servo::cancelPeck();
          centerEverything();
          xbee.println(F("Goose stopped. Send start to re-enable motion."));
        } else if (length == 5 && memcmp(line, "start", 5) == 0) {
          if (stoppedByXBee) {
            const unsigned long now = millis();
            tracker::clearTarget();
            state = State::IDLE;
            prevState = State::IDLE;
            stateStartMs = now;
            lastPersonSeenMs = now;
            postPeckCooldown = false;
            pecksRemaining = 0;
            stoppedByXBee = false;
            xbee.println(F("Goose started."));
          } else {
            xbee.println(F("Goose is already enabled."));
          }
        } else if (length >= 2 && line[0] == 's' && (line[1] == ' ' || line[1] == '\t')) {
          if (overflow || memchr(line, '\0', length)) {
            xbee.println(F("Invalid speed command."));
          } else {
            line[length] = '\0';
            handleSpeedCommand(line + 2);
          }
        } else {
          handleHonkCommand(line, length, xbee);
        }
        xbee.write(reinterpret_cast<const uint8_t *>(line), length);
        xbee.print("\r\n");
      }
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = input;
    } else {
      overflow = true;
    }
  }
}

void setup() {
  Serial.begin(USB_BAUD);
  if (BUMP_SENSOR_ON) {
    bump::begin();
  }
  audio::begin();
  xbee.begin(XBEE_BAUD);
  telemetry.println(F("XBee bridge ready. Type a message and click Send."));

  if (SPEED_CONTROL_ACTIVATED && !BENCH_PECK_MODE) {
    speed_control::begin(telemetry);
  } else {
    digitalWrite(speed_control::MOTOR_PWM_PIN, LOW);
    pinMode(speed_control::MOTOR_PWM_PIN, OUTPUT);
  }
  servo::begin();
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
  if (stoppedByXBee) return;

  if (BENCH_PECK_MODE) {
    servo::update();
    return;
  }

  tracker::update(state != State::DONE);
  handleXBee();
  if (stoppedByXBee) return;
  bool sees  = tracker::targetVisible();
  if (sees) lastPersonSeenMs = millis();
  bool lost  = tracker::targetLost();
  bool close = sees && tracker::isTooClose();
  const bool blockedByOtherPerson = tracker::personTooClose();
  static bool wasBlockedByOtherPerson = false;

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

  const bool blocked = bump::obstaclePresent();
  const bool following = !blocked && state == State::TRACK && tracker::canFollow() &&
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
  const bool scanning = !blocked && readyToScan && inArcWindow;
  static bool wasScanning = false;
  static bool playedLookAround = false;
  static bool playedSweep = false;
  static unsigned long lookAroundMs = 0;
  if (!scanRequested) {
    playedLookAround = false;
    playedSweep = false;
  }
  if (scanning && !wasScanning) {
    if (!playedLookAround) {
      audio::playLookAround();
      playedLookAround = true;
      lookAroundMs = scanNow;
    } else if (!playedSweep && scanNow - lookAroundMs >= SCAN_SOUND_GAP_MS) {
      audio::playSweep();
      playedSweep = true;
    }
  }
  wasScanning = scanning;
  bool steeringLeftForScan = readyToScan;
  if (tracker::TWO_FRAME_SCAN_FILTER) {
    static bool wasSteeringLeft = false;
    if (wasSteeringLeft && scanRequested && pecksRemaining == 0 &&
        !servo::isPecking() && tracker::holdScanSteering()) steeringLeftForScan = true;
    wasSteeringLeft = steeringLeftForScan;
  }
  if (steeringLeftForScan) servo::setSteer(servo::STEER_LEFT_US);
  if (SPEED_CONTROL_ACTIVATED) {
    float targetSpeed = scanning ? SCAN_SPEED_FPS : 0.0f;
    if (following) {
      const int width = constrain(tracker::getTargetWidth(),
                                  tracker::SLOW_START_W, tracker::STOP_WIDTH);
      const float approach = (width - tracker::SLOW_START_W) /
                             (float)(tracker::STOP_WIDTH - tracker::SLOW_START_W);
      const float approachSpeedFps = min(cruiseSpeedFps, APPROACH_SPEED_FPS);
      targetSpeed = cruiseSpeedFps - approach * (cruiseSpeedFps - approachSpeedFps);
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

  const bool approaching = following && tracker::getTargetWidth() >= tracker::SLOW_START_W;
  static bool wasApproaching = false;
  const unsigned long approachNowMs = millis();
  static unsigned long lastApproachHonkMs = approachNowMs - APPROACH_HONK_COOLDOWN_MS;
  if (approaching && !wasApproaching &&
      approachNowMs - lastApproachHonkMs >= APPROACH_HONK_COOLDOWN_MS) {
    audio::playHonk2();
    lastApproachHonkMs = approachNowMs;
  }
  wasApproaching = approaching;

  // Send steering and neck commands.
  switch (state) {
    case State::IDLE:
    case State::COOLDOWN:
    case State::SEARCH:
    case State::DONE:
      if (!steeringLeftForScan) centerEverything();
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
    Serial.println(F("Idle honk requested"));
    idleSinceMs = now;
    idleHonkDelayMs = random(IDLE_HONK_MIN_MS, IDLE_HONK_MAX_MS);
  }

  if (now - lastPrintMs >= STATE_PRINT_INTERVAL_MS) {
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

    if (blocked) {
      telemetry.print(F(" | STOP: BUMP"));
    } else if (state == State::DONE) {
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
