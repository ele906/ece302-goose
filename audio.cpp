#include "audio.h"
#include <SoftwareSerial.h>

namespace audio {

constexpr uint8_t RX_PIN = 7;
constexpr uint8_t TX_PIN = 8;
constexpr unsigned long BAUD = 115200;
constexpr unsigned long STARTUP_MS = 3000;

static SoftwareSerial dfSerial(RX_PIN, TX_PIN);
static unsigned long startedAtMs;
static bool ready = false;
static uint8_t pendingTrack = 0;

static void playTrack(uint8_t track) {
  if (!ready) {
    pendingTrack = track;
    return;
  }

  dfSerial.print(F("AT+PLAYNUM="));
  dfSerial.print(track);
  dfSerial.print(F("\r\n"));
}

void begin() {
  dfSerial.begin(BAUD);
  dfSerial.stopListening();
  startedAtMs = millis();
}

void update() {
  if (ready || millis() - startedAtMs < STARTUP_MS) return;

  ready = true;
  if (pendingTrack != 0) {
    playTrack(pendingTrack);
    pendingTrack = 0;
  }
}

void playHonk1() { playTrack(1); }
void playHonk2() { playTrack(2); }
void playLookAround() { playTrack(3); }
void playSweep() { playTrack(4); }

} // namespace audio
