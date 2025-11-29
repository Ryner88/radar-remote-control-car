#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

// Elegoo Smart Car V4 (TB6612FNG driver) pin map
// Map A (common): STBY=3, PWMA=5, AIN1=4, AIN2=7, PWMB=6, BIN1=8, BIN2=9
static const uint8_t PIN_Motor_STBY = 3;
static const uint8_t PIN_Motor_PWMA = 5;
static const uint8_t PIN_Motor_AIN1 = 4;
static const uint8_t PIN_Motor_AIN2 = 7;
static const uint8_t PIN_Motor_PWMB = 6;
static const uint8_t PIN_Motor_BIN1 = 8;
static const uint8_t PIN_Motor_BIN2 = 9;

static inline void motor_configure_pins_once() {
  static bool configured = false;
  if (configured) {
    return;
  }
  pinMode(PIN_Motor_STBY, OUTPUT);
  pinMode(PIN_Motor_PWMA, OUTPUT);
  pinMode(PIN_Motor_PWMB, OUTPUT);
  pinMode(PIN_Motor_AIN1, OUTPUT);
  pinMode(PIN_Motor_AIN2, OUTPUT);
  pinMode(PIN_Motor_BIN1, OUTPUT);
  pinMode(PIN_Motor_BIN2, OUTPUT);
  digitalWrite(PIN_Motor_STBY, HIGH);
  configured = true;
}

static inline void motor_forward() {
  motor_configure_pins_once();
  digitalWrite(PIN_Motor_STBY, HIGH);
  // Forward toward ultrasonic sensor (reversed polarity fixed)
  digitalWrite(PIN_Motor_AIN1, HIGH);
  digitalWrite(PIN_Motor_AIN2, LOW);
  digitalWrite(PIN_Motor_BIN1, HIGH);
  digitalWrite(PIN_Motor_BIN2, LOW);
  analogWrite(PIN_Motor_PWMA, 200);
  analogWrite(PIN_Motor_PWMB, 200);
}

static inline void motor_slow() {
  motor_configure_pins_once();
  digitalWrite(PIN_Motor_STBY, HIGH);
  digitalWrite(PIN_Motor_AIN1, HIGH);
  digitalWrite(PIN_Motor_AIN2, LOW);
  digitalWrite(PIN_Motor_BIN1, HIGH);
  digitalWrite(PIN_Motor_BIN2, LOW);
  analogWrite(PIN_Motor_PWMA, 120);
  analogWrite(PIN_Motor_PWMB, 120);
}

static inline void motor_stop() {
  motor_configure_pins_once();
  analogWrite(PIN_Motor_PWMA, 0);
  analogWrite(PIN_Motor_PWMB, 0);
  digitalWrite(PIN_Motor_STBY, LOW);
}

static inline void motor_turn_left() {
  motor_configure_pins_once();
  digitalWrite(PIN_Motor_STBY, HIGH);
  // Left backward, right forward (after polarity fix)
  digitalWrite(PIN_Motor_AIN1, LOW);
  digitalWrite(PIN_Motor_AIN2, HIGH);
  digitalWrite(PIN_Motor_BIN1, HIGH);
  digitalWrite(PIN_Motor_BIN2, LOW);
  analogWrite(PIN_Motor_PWMA, 150);
  analogWrite(PIN_Motor_PWMB, 180);
}

static inline void motor_turn_right() {
  motor_configure_pins_once();
  digitalWrite(PIN_Motor_STBY, HIGH);
  // Left forward, right backward (after polarity fix)
  digitalWrite(PIN_Motor_AIN1, HIGH);
  digitalWrite(PIN_Motor_AIN2, LOW);
  digitalWrite(PIN_Motor_BIN1, LOW);
  digitalWrite(PIN_Motor_BIN2, HIGH);
  analogWrite(PIN_Motor_PWMA, 180);
  analogWrite(PIN_Motor_PWMB, 150);
}

#endif
