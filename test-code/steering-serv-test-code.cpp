#include <Servo.h>

constexpr uint8_t STEERING_PIN = 6;
constexpr int CENTER_US = 1500;
constexpr int OFFSET_US = 100;

Servo steering;

void moveSteering(int pulseUs) {
  Serial.print(F("Steering pulse (us): "));
  Serial.println(pulseUs);
  steering.writeMicroseconds(pulseUs);
  delay(1500);
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("D6 steering servo test"));

  steering.attach(STEERING_PIN);
  moveSteering(CENTER_US);
  moveSteering(CENTER_US - OFFSET_US);
  moveSteering(CENTER_US);
  moveSteering(CENTER_US + OFFSET_US);
  moveSteering(CENTER_US);

  Serial.println(F("Done. Press RESET to repeat."));
}

void loop() {}