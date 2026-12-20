#pragma once
#include <Arduino.h>

namespace tracker {

// ------ Debug ------
constexpr bool DEBUG_PRINT = false;  // true: print every detection (slows the loop)

// ------ Person filter ------
constexpr bool RANDOM_MODE = true;  // false picks the person nearest the frame center
constexpr bool TWO_FRAME_SCAN_FILTER = true;  // false restores single-frame scanning
constexpr int  PERSON_ID = 1;         // ID the camera gave "person" when you learned it
constexpr int  MIN_BOX_W = 40;        // ignore tiny junk boxes

// ------ Aim ------
constexpr int  CENTER_THRESHOLD = 30;
constexpr int  FRAME_CENTER_X   = 320;   // HuskyLens 2 resolution is 640

// ------ Distance (body-box width in px). TUNE these ------
constexpr int  SLOW_START_W = 300;    // start slowing down here
constexpr int  STOP_WIDTH   = 400;    // cut drive early to leave room to coast
constexpr int  RESUME_WIDTH = 350;    // back away this far to clear the too-close condition

// ------ Tracking smoothing ------
constexpr float STEERING_FILTER_ALPHA = 0.55f;
constexpr float WIDTH_FILTER_ALPHA    = 0.35f;

// ------ Timeout ------
constexpr unsigned long LOST_TIMEOUT_MS = 3000;

void begin(Print &telemetry = Serial);
void update(bool allowAcquisition);  // poll when due, optionally keep watching only the current target
void clearTarget();

bool targetVisible();       // a person was seen in the latest camera frame
bool targetRecentlySeen();  // hold the last aim through a brief camera dropout
bool targetLost();          // no person for LOST_TIMEOUT_MS
bool isTooClose();          // stop/peck range, with hysteresis
bool personTooClose();      // someone other than the tracked person is blocking motion
bool canFollow();           // the latest camera reading permits forward motion
bool canScanForward();      // requires a recent successful frame without a person
bool holdScanSteering();
int  getTargetXCenter();    // filtered, 0 to 640
int  getTargetWidth();      // filtered, bigger = closer

} // namespace tracker
