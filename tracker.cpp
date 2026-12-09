#include "tracker.h"
#include <Wire.h>
#include <math.h>

#include <DFRobot_HuskylensV2.h>

namespace tracker {

#define ALGO ALGORITHM_OBJECT_RECOGNITION
constexpr unsigned long CAMERA_POLL_MS = 60;

static HuskylensV2 huskylens;

static float filteredX = FRAME_CENTER_X;
static float filteredW = 0;

static bool initialized = false;
static bool shouldStop = true;
static bool tooClose = false;
static bool visible = false;
static bool proximityBlocked = false;
static unsigned long lastCrowdedFrame = 0;

static int rejectedFrames = 0;
static unsigned long lastSeen = 0;
static unsigned long lastPollFinished = 0;
static bool lastFrameValid = false;
static bool lastFrameHasPerson = false;

struct PersonBox {
  int x, y, width, height;
};

static PersonBox previousBox = {};

static float overlap(const PersonBox &a, const PersonBox &b) {
  int left = max(a.x - a.width / 2, b.x - b.width / 2);
  int right = min(a.x + (a.width + 1) / 2, b.x + (b.width + 1) / 2);
  int top = max(a.y - a.height / 2, b.y - b.height / 2);
  int bottom = min(a.y + (a.height + 1) / 2, b.y + (b.height + 1) / 2);
  long intersection = (long)max(0, right - left) * max(0, bottom - top);
  long combined = (long)a.width * a.height + (long)b.width * b.height;
  return (float)intersection / (combined - intersection);
}

static void resetTracking() {
  initialized = false;
  rejectedFrames = 0;
  shouldStop = true;
  tooClose = false;
  filteredX = FRAME_CENTER_X;
  filteredW = 0;
}

void begin(Print &telemetry) {
  Wire.begin();

  telemetry.println(F("Starting HuskyLens 2..."));
  while (!huskylens.begin(Wire)) {
    telemetry.println(F("Can't connect to HuskyLens 2!"));
    delay(500);
  }

  telemetry.println(F("HuskyLens 2 connected!"));
  bool ok = huskylens.switchAlgorithm(ALGO);
  telemetry.print(F("HuskyLens switchAlgorithm ok? "));
  telemetry.println(ok);

  delay(1500);   // let the camera finish switching
  lastPollFinished = millis() - CAMERA_POLL_MS;
}

void clearTarget() {
  resetTracking();
  visible = false;
}

void update(bool allowAcquisition) {
  if (millis() - lastPollFinished < CAMERA_POLL_MS) return;

  if (targetLost()) resetTracking();
  visible = false;
  PersonBox selected = {};
  float bestOverlap = 0.25f;
  int widestPerson = 0;
  int secondWidestPerson = 0;

  int resultCount = huskylens.getResult(ALGO);

  if (resultCount >= 0 && huskylens.available(ALGO)) {
    int n = huskylens.getCachedResultNum(ALGO);

    if (DEBUG_PRINT) {
      Serial.print(F("Number of detections: "));
      Serial.print(n);
      Serial.print(F("  Learned: "));
      Serial.println(huskylens.getCachedResultLearnedNum(ALGO));
    }

    for (int i = 0; i < n; i++) {
      auto r = huskylens.getCachedResultByIndex(ALGO, i);
      if (r == NULL) continue;

      int x  = RET_ITEM_NUM(r, Result, xCenter);
      int y  = RET_ITEM_NUM(r, Result, yCenter);
      int w  = RET_ITEM_NUM(r, Result, width);
      int h  = RET_ITEM_NUM(r, Result, height);
      int id = RET_ITEM_NUM(r, Result, ID);

      bool isPerson = (id == PERSON_ID) && (w >= MIN_BOX_W) && (h > 0);

      if (DEBUG_PRINT) {
        Serial.print(F("Detection ")); Serial.print(i);
        Serial.print(F(" | ID="));     Serial.print(id);
        Serial.print(F(" | x="));      Serial.print(x);
        Serial.print(F(" | y="));      Serial.print(y);
        Serial.print(F(" | w="));      Serial.print(w);
        Serial.print(F(" | h="));      Serial.print(h);
        Serial.println(isPerson ? F("  <- person") : F("  (skipped)"));
      }

      if (!isPerson) continue;
      if (w >= widestPerson) {
        secondWidestPerson = widestPerson;
        widestPerson = w;
      } else {
        secondWidestPerson = max(secondWidestPerson, w);
      }
      if (!initialized && !allowAcquisition) continue;
      // A person already in stop range blocks motion without becoming the target.
      if (!initialized && w >= STOP_WIDTH) continue;

      PersonBox candidate = {x, y, w, h};
      if (initialized) {
        float score = overlap(previousBox, candidate);
        if (score <= bestOverlap) continue;
        bestOverlap = score;
      } else if (visible) {
        int distance = abs(x - FRAME_CENTER_X);
        int selectedDistance = abs(selected.x - FRAME_CENTER_X);
        if (distance > selectedDistance ||
            (distance == selectedDistance && w <= selected.width)) continue;
      }
      selected = candidate;
      visible = true;
    }
  }

  unsigned long now = millis();

  const int widestOtherPerson = visible && selected.width == widestPerson
                                  ? secondWidestPerson : widestPerson;
  if (widestOtherPerson >= STOP_WIDTH ||
      (proximityBlocked && widestOtherPerson > RESUME_WIDTH)) {
    proximityBlocked = true;
    lastCrowdedFrame = now;
  } else if (resultCount >= 0 && now - lastCrowdedFrame >= LOST_TIMEOUT_MS) {
    proximityBlocked = false;
  }

  if (visible) {
    previousBox = selected;
    int rawX = selected.x;
    int rawW = selected.width;
    lastSeen = now;

    if (!initialized) {

      filteredX = rawX;
      filteredW = rawW;
      initialized = true;
      rejectedFrames = 0;

    } else {

      bool glitch =
        fabsf(rawX - filteredX) > MAX_X_JUMP ||
        fabsf(rawW - filteredW) > MAX_WIDTH_JUMP;

      if (glitch) {

        rejectedFrames++;

        if (rejectedFrames >= MAX_REJECTS) {
          filteredX = rawX;
          filteredW = rawW;
          rejectedFrames = 0;
        }

      } else {

        rejectedFrames = 0;
        filteredX += STEERING_FILTER_ALPHA * (rawX - filteredX);
        filteredW += WIDTH_FILTER_ALPHA * (rawW - filteredW);
      }
    }

    // ------ Too-close logic with hysteresis ------
    if (rawW >= STOP_WIDTH) {
      shouldStop = true;
      tooClose = true;
    } else if (filteredW <= RESUME_WIDTH) {
      shouldStop = false;
      tooClose = false;
    }

    if (DEBUG_PRINT) {
      Serial.print(F(">> Raw x="));   Serial.print(rawX);
      Serial.print(F(" w="));          Serial.print(rawW);
      Serial.print(F(" | Filtered x=")); Serial.print(filteredX, 1);
      Serial.print(F(" w="));          Serial.print(filteredW, 1);
      Serial.println(shouldStop ? F(" | STOP") : F(" | FOLLOW"));
    }

  } else {

    if (targetLost()) resetTracking();
    if (DEBUG_PRINT) {
      Serial.println(targetLost() ? F(">> NO PERSON - STOP")
                                  : F(">> PERSON MISSING - STOP"));
    }
  }
  lastFrameValid = resultCount >= 0;
  lastFrameHasPerson = widestPerson > 0;
  lastPollFinished = millis();
}

bool targetVisible() { return visible; }
bool targetLost()    { return !visible && (millis() - lastSeen >= LOST_TIMEOUT_MS); }
bool isTooClose()    { return visible && tooClose; }
bool personTooClose() { return proximityBlocked; }
bool canFollow()    { return visible && initialized && !shouldStop && !personTooClose(); }
bool frameHasPerson() { return lastFrameHasPerson; }
bool canScanForward() {
  return lastFrameValid && !lastFrameHasPerson && !personTooClose() &&
         millis() - lastPollFinished < 2 * CAMERA_POLL_MS;
}
int  getTargetXCenter() { return (int)filteredX; }
int  getTargetWidth()   { return (int)filteredW; }

} // namespace tracker
