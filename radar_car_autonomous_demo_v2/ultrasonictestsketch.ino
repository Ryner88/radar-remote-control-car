#include <Arduino.h>

// Try Elegoo Smart Car V4 mapping: A5 = TRIG, A4 = ECHO
#define TRIG_PIN A5
#define ECHO_PIN A4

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

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL); // up to 30 ms
  if (duration == 0) return -1;      // timeout / no echo
  return (long)(duration / 58UL);    // ≈ distance in cm
}

void loop() {
  long cm = readDistanceCm();

  Serial.print(F("cm = "));
  Serial.println(cm);

  delay(200);
}
