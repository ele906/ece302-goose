#include "audio.h"

namespace audio {

struct Channel {
  int           pin;
  bool          active;
  unsigned long startMs;
};

static Channel chHonk1 = { PIN_HONK_1, false, 0 };
static Channel chHonk2 = { PIN_HONK_2, false, 0 };

static void initChannel(Channel &c) {
  // Let the sound board's pull-up set the idle voltage.
  pinMode(c.pin, INPUT);
  digitalWrite(c.pin, LOW);
  c.active = false;
}

static void fire(Channel &c) {
  if (!c.active) {
    pinMode(c.pin, OUTPUT); // Pull the trigger low.
    c.active = true;
    c.startMs = millis();
  }
}

static void service(Channel &c) {
  if (c.active && (millis() - c.startMs >= TRIGGER_PULSE_MS)) {
    pinMode(c.pin, INPUT);
    c.active = false;
  }
}

void begin() {
  initChannel(chHonk1);
  initChannel(chHonk2);
}

void playHonk1()   { fire(chHonk1); }
void playHonk2()   { fire(chHonk2); }

void update() {
  service(chHonk1);
  service(chHonk2);
}

} // namespace audio
