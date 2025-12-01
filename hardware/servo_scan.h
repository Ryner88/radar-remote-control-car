#ifndef SERVO_SCAN_H
#define SERVO_SCAN_H

#include <Arduino.h>
#include <Servo.h>

static const uint8_t SERVO_PIN = 10;  // Elegoo shield S1 / pin 10

static inline Servo &servo_instance() {
  static Servo radarServo;
  static bool attached = false;
  if (!attached) {
    radarServo.attach(SERVO_PIN);
    attached = true;
  }
  return radarServo;
}

static inline void servo_set_angle(int angle) {
  Servo &s = servo_instance();
  int bounded = constrain(angle, 0, 180);
  s.write(bounded);
}

static inline int servo_get_angle() {
  Servo &s = servo_instance();
  return s.read();
}

#endif
