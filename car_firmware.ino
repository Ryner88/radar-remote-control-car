#include <Arduino.h>
#include <Servo.h>

// Self-driving firmware for the ELEGOO Smart Robot Car V4.0
// Uses a non-blocking hierarchical state machine with time slicing and avoids
// delay() to keep sensors and actuators responsive.

// Motor driver pins (L298N)
const int PIN_PWM_LEFT = 5;   // ENA
const int PIN_PWM_RIGHT = 6;  // ENB
const int PIN_IN1 = 7;        // Left direction 1
const int PIN_IN2 = 8;        // Left direction 2
const int PIN_IN3 = 9;        // Right direction 1
const int PIN_IN4 = 11;       // Right direction 2

// Ultrasonic sensor pins
const int PIN_TRIG = 12;
const int PIN_ECHO = 13;

// Servo pin
const int PIN_SERVO = 10;

// Line tracking sensors (5-channel)
const int PIN_LINE_0 = A0;  // leftmost
const int PIN_LINE_1 = A1;
const int PIN_LINE_2 = A2;  // center
const int PIN_LINE_3 = A3;
const int PIN_LINE_4 = A4;  // rightmost

// Servo sweep settings
const int SERVO_CENTER = 90;
const int SERVO_ARC = 45;          // +/- relative to center
const int SERVO_STEP = 5;
const unsigned long SERVO_INTERVAL_MS = 70;

// Distance thresholds (cm)
const int STOP_DISTANCE_CM = 10;         // Emergency
const int AVOIDANCE_DISTANCE_CM = 20;    // Obstacle ahead

// Timings
const unsigned long AVOID_STOP_MS = 250;       // pause before turn
const unsigned long AVOID_TURN_MS = 500;       // fixed turn window
const unsigned long SEARCH_FORWARD_TIMEOUT = 3000; // search duration before turn
const unsigned long SEARCH_TURN_MS = 550;      // 90-degree probe

// Line-follow constants
const int BASE_SPEED = 160;  // PWM base speed
const float KP = 35.0f;      // proportional gain
const int MAX_PWM = 255;

// State machine definitions
enum MainState {
  STATE_SEARCH = 0,
  STATE_LINE_FOLLOW,
  STATE_AVOIDANCE,
  STATE_EMERGENCY_STOP
};

enum AvoidSubState {
  AVOID_INIT = 0,
  AVOID_TURNING
};

Servo scanServo;

// Servo sweep trackers
int currentServoAngle = SERVO_CENTER;
int servoDirection = 1;
unsigned long lastServoStepMs = 0;

// Distance buckets updated during sweep
int distanceLeft = 200;
int distanceCenter = 200;
int distanceRight = 200;
unsigned long lastCenterUpdateMs = 0;
unsigned long lastLeftUpdateMs = 0;
unsigned long lastRightUpdateMs = 0;
const unsigned long CENTER_VALID_MS = 400;
const unsigned long SWEEP_STALE_MS = 600;

// Line tracking
bool lineDetected = false;
int lineError = 0;

// State and timing
MainState currentState = STATE_SEARCH;
AvoidSubState avoidState = AVOID_INIT;
unsigned long stateStartMs = 0;
unsigned long lastSearchActionMs = 0;

// Utility helpers -----------------------------------------------------------
long readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 20000UL); // 20 ms timeout ~ 3.4 m
  if (duration == 0) {
    return -1;
  }
  return duration / 58; // convert to cm
}

void setMotorSpeeds(int leftPwm, int rightPwm) {
  leftPwm = constrain(leftPwm, -MAX_PWM, MAX_PWM);
  rightPwm = constrain(rightPwm, -MAX_PWM, MAX_PWM);

  // Left motor
  if (leftPwm >= 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
    analogWrite(PIN_PWM_LEFT, leftPwm);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
    analogWrite(PIN_PWM_LEFT, -leftPwm);
  }

  // Right motor
  if (rightPwm >= 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
    analogWrite(PIN_PWM_RIGHT, rightPwm);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
    analogWrite(PIN_PWM_RIGHT, -rightPwm);
  }
}

void stopMotors() {
  analogWrite(PIN_PWM_LEFT, 0);
  analogWrite(PIN_PWM_RIGHT, 0);
}

int lineSensorError() {
  // Sensors typically output LOW on black line. Map weights -2..2.
  const int weights[5] = {-2, -1, 0, 1, 2};
  int activeCount = 0;
  int weightedSum = 0;
  int pins[5] = {PIN_LINE_0, PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4};
  for (int i = 0; i < 5; ++i) {
    int val = digitalRead(pins[i]);
    if (val == LOW) { // line detected
      weightedSum += weights[i];
      activeCount++;
    }
  }
  lineDetected = activeCount > 0;
  if (!lineDetected) return 0;
  return weightedSum / activeCount;
}

void updateServoSweep(unsigned long nowMs) {
  if (nowMs - lastServoStepMs < SERVO_INTERVAL_MS) return;
  lastServoStepMs = nowMs;

  currentServoAngle += servoDirection * SERVO_STEP;
  if (currentServoAngle > SERVO_CENTER + SERVO_ARC) {
    currentServoAngle = SERVO_CENTER + SERVO_ARC;
    servoDirection = -1;
  } else if (currentServoAngle < SERVO_CENTER - SERVO_ARC) {
    currentServoAngle = SERVO_CENTER - SERVO_ARC;
    servoDirection = 1;
  }

  scanServo.write(currentServoAngle);
  long d = readUltrasonicCm();
  if (d > 0) {
    if (currentServoAngle < SERVO_CENTER - 10) {
      distanceLeft = d;
      lastLeftUpdateMs = nowMs;
    } else if (currentServoAngle > SERVO_CENTER + 10) {
      distanceRight = d;
      lastRightUpdateMs = nowMs;
    } else {
      distanceCenter = d;
      lastCenterUpdateMs = nowMs;
    }
  }
}

bool centerReadingValid(unsigned long nowMs) {
  return (nowMs - lastCenterUpdateMs) <= CENTER_VALID_MS;
}

void refreshStaleDistances(unsigned long nowMs) {
  if (nowMs - lastLeftUpdateMs > SWEEP_STALE_MS) {
    distanceLeft = 200;
  }
  if (nowMs - lastRightUpdateMs > SWEEP_STALE_MS) {
    distanceRight = 200;
  }
  if (nowMs - lastCenterUpdateMs > SWEEP_STALE_MS) {
    distanceCenter = 200;
  }
}

// State handlers -----------------------------------------------------------
bool checkEmergency(unsigned long nowMs) {
  int minSweep = min(distanceCenter, min(distanceLeft, distanceRight));
  if (minSweep > 0 && minSweep < STOP_DISTANCE_CM) {
    currentState = STATE_EMERGENCY_STOP;
    stopMotors();
    return true;
  }
  // Release when all directions are safely above STOP_DISTANCE_CM
  if (currentState == STATE_EMERGENCY_STOP && minSweep > STOP_DISTANCE_CM + 5) {
    currentState = STATE_SEARCH;
    stateStartMs = nowMs;
  }
  return currentState == STATE_EMERGENCY_STOP;
}

void handleAvoidance(unsigned long nowMs) {
  switch (avoidState) {
    case AVOID_INIT: {
      stopMotors();
      stateStartMs = nowMs;
      avoidState = AVOID_TURNING;
      break;
    }
    case AVOID_TURNING: {
      if (nowMs - stateStartMs < AVOID_STOP_MS) {
        stopMotors();
        return;
      }
      bool turnLeft = distanceLeft > distanceRight;
      int turnSpeed = BASE_SPEED;
      if (turnLeft) {
        setMotorSpeeds(-turnSpeed, turnSpeed);
      } else {
        setMotorSpeeds(turnSpeed, -turnSpeed);
      }
      if (nowMs - stateStartMs > (AVOID_STOP_MS + AVOID_TURN_MS)) {
        currentState = STATE_LINE_FOLLOW;
        avoidState = AVOID_INIT;
        stateStartMs = nowMs;
      }
      break;
    }
  }
}

void handleLineFollow(unsigned long nowMs) {
  (void)nowMs;
  lineError = lineSensorError();
  if (!lineDetected) {
    currentState = STATE_SEARCH;
    stateStartMs = nowMs;
    return;
  }
  int correction = (int)(KP * lineError);
  int left = BASE_SPEED + correction;
  int right = BASE_SPEED - correction;
  setMotorSpeeds(left, right);
}

void handleSearch(unsigned long nowMs) {
  // Move forward; if no line for a while, perform a probing turn.
  setMotorSpeeds(BASE_SPEED, BASE_SPEED);
  if (lineDetected) {
    currentState = STATE_LINE_FOLLOW;
    stateStartMs = nowMs;
    return;
  }
  if (nowMs - lastSearchActionMs > SEARCH_FORWARD_TIMEOUT) {
    // Probe turn
    setMotorSpeeds(BASE_SPEED, -BASE_SPEED);
    if (nowMs - lastSearchActionMs > SEARCH_FORWARD_TIMEOUT + SEARCH_TURN_MS) {
      lastSearchActionMs = nowMs;
    }
  }
}

// Setup and loop -----------------------------------------------------------
void setup() {
  pinMode(PIN_PWM_LEFT, OUTPUT);
  pinMode(PIN_PWM_RIGHT, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  pinMode(PIN_LINE_0, INPUT);
  pinMode(PIN_LINE_1, INPUT);
  pinMode(PIN_LINE_2, INPUT);
  pinMode(PIN_LINE_3, INPUT);
  pinMode(PIN_LINE_4, INPUT);

  scanServo.attach(PIN_SERVO);
  scanServo.write(SERVO_CENTER);
  lastServoStepMs = millis();
  lastCenterUpdateMs = millis();
  lastLeftUpdateMs = millis();
  lastRightUpdateMs = millis();
  stateStartMs = millis();
  lastSearchActionMs = millis();
}

void loop() {
  unsigned long now = millis();
  updateServoSweep(now);
  refreshStaleDistances(now);
  lineError = lineSensorError();

  if (checkEmergency(now)) {
    return; // remain stopped
  }

  // Hierarchical evaluation: avoidance > line follow > search.
  bool centerValid = centerReadingValid(now);
  if (currentState != STATE_AVOIDANCE && centerValid && distanceCenter < AVOIDANCE_DISTANCE_CM) {
    currentState = STATE_AVOIDANCE;
    avoidState = AVOID_INIT;
    stateStartMs = now;
  }

  switch (currentState) {
    case STATE_AVOIDANCE:
      handleAvoidance(now);
      break;
    case STATE_LINE_FOLLOW:
      handleLineFollow(now);
      break;
    case STATE_SEARCH:
    default:
      handleSearch(now);
      break;
  }
}

// NOTE: This file is mirrored at car_firmware/car_firmware.ino; keep edits in
// sync to avoid divergence between IDE and CLI builds.
