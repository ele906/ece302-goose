#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);

void moveServo(uint8_t channel, uint16_t count) {
  Serial.print(F("CH "));
  Serial.print(channel);
  Serial.print(F(" -> "));
  Serial.print(count);
  Serial.println(F(" PWM counts"));

  pwm.setPWM(channel, 0, count);
  delay(1000);
}

void testServo(uint8_t channel, uint16_t left, uint16_t center, uint16_t right) {
  moveServo(channel, center);
  moveServo(channel, left);
  moveServo(channel, center);
  moveServo(channel, right);
  moveServo(channel, center);
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("Starting PCA9685 test..."));

  Wire.begin();
  if (!pwm.begin()) {
    Serial.println(F("PCA9685 did not respond at 0x40."));
    return;
  }

  Serial.println(F("PCA9685 found at 0x40."));
  pwm.setPWMFreq(50);
  delay(20);

  // Channel, left limit, center, right limit (PCA9685 counts).
  testServo(8,  250, 300, 350); 
  testServo(11, 250, 300, 350);  

  Serial.println(F("Done. Press RESET to repeat."));
}

void loop() {}