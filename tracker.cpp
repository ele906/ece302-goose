#include "tracker.h"
#include <Wire.h>
#include <math.h>

#include <DFRobot_HuskylensV2.h>

namespace tracker {

#define ALGO ALGORITHM_OBJECT_RECOGNITION
constexpr unsigned long CAMERA_POLL_MS = 100;

static HuskylensV2 huskylens;

static float filteredX = FRAME_CENTER_X;
static float filteredW = 0;

static bool initialized = false;
static bool shouldStop = true;
static bool tooClose = false;
static bool visible = false;

static int rejectedFrames = 0;
static unsigned long lastSeen = 0;
static unsigned long lastPollFinished = 0;

static void resetTracking() {
  initialized = false;
  rejectedFrames = 0;
  shouldStop = true;
  tooClose = false;
  filteredX = FRAME_CENTER_X;
  filteredW = 0;
}

void begin() {
  Wire.begin();

  Serial.println(F("Starting HuskyLens 2..."));
  while (!huskylens.begin(Wire)) {
    Serial.println(F("Can't connect to HuskyLens 2!"));
    delay(500);
  }

  Serial.println(F("HuskyLens 2 connected!"));
  bool ok = huskylens.switchAlgorithm(ALGO);
  Serial.print(F("HuskyLens switchAlgorithm ok? "));
  Serial.println(ok);

  delay(1500);   // let the camera finish switching
  lastPollFinished = millis() - CAMERA_POLL_MS;
}

void update() {
  if (millis() - lastPollFinished < CAMERA_POLL_MS) return;

  visible = false;
  int rawX = 0;
  int rawW = 0;

  huskylens.getResult(ALGO);

  if (huskylens.available(ALGO)) {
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
      int w  = RET_ITEM_NUM(r, Result, width);
      int id = RET_ITEM_NUM(r, Result, ID);

      bool isPerson = (id == PERSON_ID) && (w >= MIN_BOX_W);

      if (DEBUG_PRINT) {
        int y = RET_ITEM_NUM(r, Result, yCenter);
        int h = RET_ITEM_NUM(r, Result, height);
        Serial.print(F("Detection ")); Serial.print(i);
        Serial.print(F(" | ID="));     Serial.print(id);
        Serial.print(F(" | x="));      Serial.print(x);
        Serial.print(F(" | y="));      Serial.print(y);
        Serial.print(F(" | w="));      Serial.print(w);
        Serial.print(F(" | h="));      Serial.print(h);
        Serial.println(isPerson ? F("  <- person") : F("  (skipped)"));
      }

      if (!isPerson) continue;

      // Select largest person
      if (!visible || w > rawW) {
        rawX = x;
        rawW = w;
        visible = true;
      }
    }
  }

  unsigned long now = millis();

  if (visible) {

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
        filteredX += FILTER_ALPHA * (rawX - filteredX);
        filteredW += FILTER_ALPHA * (rawW - filteredW);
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

    shouldStop = true;
    if (targetLost()) resetTracking();
    if (DEBUG_PRINT) {
      Serial.println(targetLost() ? F(">> NO PERSON - STOP")
                                  : F(">> PERSON MISSING - STOP"));
    }
  }
  lastPollFinished = millis();
}

bool targetVisible() { return visible; }
bool targetLost()    { return !visible && (millis() - lastSeen >= LOST_TIMEOUT_MS); }
bool isTooClose()    { return visible && tooClose; }
bool canFollow()    { return visible && !shouldStop; }
int  getTargetXCenter() { return (int)filteredX; }
int  getTargetWidth()   { return (int)filteredW; }

} // namespace tracker
