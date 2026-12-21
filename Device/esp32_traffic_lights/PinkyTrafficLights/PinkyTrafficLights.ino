#include <Arduino.h>

constexpr int RED = 27;
constexpr int YELLOW = 26;
constexpr int GREEN = 25;

void turnOn(int pin) {
  digitalWrite(RED, LOW);
  digitalWrite(YELLOW, LOW);
  digitalWrite(GREEN, LOW);
  digitalWrite(pin, HIGH);
}

void setup() {
  pinMode(RED, OUTPUT);
  pinMode(YELLOW, OUTPUT);
  pinMode(GREEN, OUTPUT);
}

void loop() {
  turnOn(RED);
  delay(10000);
  turnOn(YELLOW);
  delay(2000);
  turnOn(GREEN);
  delay(10000);
}
