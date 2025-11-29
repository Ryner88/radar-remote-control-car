#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <Arduino.h>

static const uint8_t ULTRASONIC_TRIG_PIN = 13;
static const uint8_t ULTRASONIC_ECHO_PIN = 12;

static inline void ultrasonic_configure_pins_once() {
  static bool configured = false;
  if (configured) {
    return;
  }
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  configured = true;
}

static inline long ultrasonic_read_cm() {
  ultrasonic_configure_pins_once();

  // Trigger a single ultrasonic burst
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  // Echo pulse width in microseconds (timeout ~25 ms ≈ 4.3 m)
  long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 25000UL);
  if (duration <= 0) {
    return -1;  // invalid reading
  }
  return duration / 58;  // cm
}

#endif
