#include <Arduino.h>

#define TRIG_PIN 13
#define ECHO_PIN 12

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  Serial.println(F("Ultrasonic test starting..."));
}

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);
  if (duration == 0) return -1;
  return (long)(duration / 58UL);
}

void loop() {
  long cm = readDistanceCm();
  Serial.print(F("cm = "));
  Serial.println(cm);
  delay(200);
}
