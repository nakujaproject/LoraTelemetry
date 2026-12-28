#include <Arduino.h>

// Onboard LED on the NodeMCU-32S is on GPIO2
constexpr uint8_t LED_PIN = 2;
constexpr uint32_t BLINK_MS = 500;

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  Serial.println("Blink test started");
}

void loop() {
  digitalWrite(LED_PIN, HIGH);
  Serial.println("LED on");
  delay(BLINK_MS);

  digitalWrite(LED_PIN, LOW);
  Serial.println("LED off");
  delay(BLINK_MS);
}
