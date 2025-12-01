#include <Arduino.h>
#include <Servo.h>

// ELEGOO Smart Robot Car V4.0 - Hierarchical State Machine (HSM)
// Uses only the standard kit parts: Arduino Uno, L298N, HC-SR04 on SG90 servo,
// 5-channel line tracker, and DC motors.
// Non-blocking design (no delay()) with cooperative time-slicing.

// ------------------- Pin Definitions -------------------
const int ENA_PIN = 5;   // Left motor PWM
const int ENB_PIN = 6;   // Right motor PWM
const int IN1_PIN = 7;   // Left motor direction 1
const int IN2_PIN = 8;   // Left motor direction 2
const int IN3_PIN = 9;   // Right motor direction 1
const int IN4_PIN = 11;  // Right motor direction 2

const int SERVO_PIN = 10;
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

const int LINE_PINS[5] = {A0, A1, A2, A3, A4};

// ------------------- Constants -------------------
const int SERVO_CENTER = 90;
const int SERVO_MIN = 45;   // Center -45 degrees
const int SERVO_MAX = 135;  // Center +45 degrees
const int SERVO_STEP = 3;   // degrees per update
const unsigned long SERVO_INTERVAL_MS = 35;

const unsigned long ULTRASONIC_INTERVAL_MS = 60;
const unsigned long SEARCH_TIMEOUT_MS = 3000;
const unsigned long SEARCH_TURN_DURATION_MS = 650;
const unsigned long AVOID_PREP_MS = 300;
const unsigned long AVOID_TURN_MS = 700;

const int STOP_DISTANCE_CM = 10;
const int AVOIDANCE_DISTANCE_CM = 20;

const int BASE_SPEED = 140;
const float KP = 32.0f;

// ------------------- State Definitions -------------------
enum RobotState {
  STATE_EMERGENCY_STOP = 0,
  STATE_AVOIDANCE,
  STATE_LINE_FOLLOW,
  STATE_SEARCH
};

enum AvoidancePhase {
  AVOID_PREP = 0,
  AVOID_TURN,
};

// ------------------- Globals -------------------
Servo scanServo;
RobotState currentState = STATE_SEARCH;
AvoidancePhase avoidancePhase = AVOID_PREP;
bool avoidanceTurnLeft = true;

unsigned long lastServoUpdateMs = 0;
unsigned long lastUltrasonicMs = 0;
unsigned long stateEntryMs = 0;
unsigned long searchLastSeenLineMs = 0;
unsigned long searchTurnStartMs = 0;

int servoAngle = SERVO_CENTER;
int servoDirection = 1;  // 1 = increasing angle, -1 = decreasing

long distanceLeft = 999;
long distanceCenter = 999;
long distanceRight = 999;

bool searchTurning = false;

// ------------------- Helper Functions -------------------
void setMotorRaw(int leftPwm, int rightPwm) {
  leftPwm = constrain(leftPwm, -255, 255);
  rightPwm = constrain(rightPwm, -255, 255);

  if (leftPwm >= 0) {
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
    analogWrite(ENA_PIN, leftPwm);
  } else {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, HIGH);
    analogWrite(ENA_PIN, -leftPwm);
  }

  if (rightPwm >= 0) {
    digitalWrite(IN3_PIN, HIGH);
    digitalWrite(IN4_PIN, LOW);
    analogWrite(ENB_PIN, rightPwm);
  } else {
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, HIGH);
    analogWrite(ENB_PIN, -rightPwm);
  }
}

void stopMotors() { setMotorRaw(0, 0); }

void setupPins() {
  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  for (int i = 0; i < 5; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  scanServo.attach(SERVO_PIN);
  scanServo.write(servoAngle);
}

long readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);  // timeout ~4m
  if (duration == 0) return 400;  // nothing detected
  return duration / 58;            // cm
}

void updateServoSweep(unsigned long now) {
  if (now - lastServoUpdateMs < SERVO_INTERVAL_MS) return;
  lastServoUpdateMs = now;

  servoAngle += servoDirection * SERVO_STEP;
  if (servoAngle >= SERVO_MAX) {
    servoAngle = SERVO_MAX;
    servoDirection = -1;
  } else if (servoAngle <= SERVO_MIN) {
    servoAngle = SERVO_MIN;
    servoDirection = 1;
  }
  scanServo.write(servoAngle);
}

void updateUltrasonicSamples(unsigned long now) {
  if (now - lastUltrasonicMs < ULTRASONIC_INTERVAL_MS) return;
  lastUltrasonicMs = now;
  long distance = readUltrasonicCm();

  if (servoAngle <= SERVO_MIN + 6) {
    distanceLeft = distance;
  } else if (servoAngle >= SERVO_MAX - 6) {
    distanceRight = distance;
  } else if (abs(servoAngle - SERVO_CENTER) <= 6) {
    distanceCenter = distance;
  }
}

int lineSensorError(bool &lineDetected) {
  int weights[5] = {-2, -1, 0, 1, 2};
  int numerator = 0;
  int denominator = 0;
  lineDetected = false;

  for (int i = 0; i < 5; i++) {
    int val = digitalRead(LINE_PINS[i]) == LOW ? 1 : 0;  // LOW on black line
    if (val) lineDetected = true;
    numerator += val * weights[i];
    denominator += val;
  }

  if (!lineDetected || denominator == 0) {
    return 0;
  }
  return numerator / denominator;
}

bool inEmergency() {
  return (distanceLeft < STOP_DISTANCE_CM || distanceCenter < STOP_DISTANCE_CM ||
          distanceRight < STOP_DISTANCE_CM);
}

void enterState(RobotState nextState, unsigned long now) {
  currentState = nextState;
  stateEntryMs = now;

  if (currentState == STATE_AVOIDANCE) {
    avoidancePhase = AVOID_PREP;
    avoidanceTurnLeft = distanceLeft > distanceRight;
  }

  if (currentState == STATE_SEARCH) {
    searchTurning = false;
    searchLastSeenLineMs = now;
  }
}

// ------------------- State Behaviors -------------------
void runEmergency() { stopMotors(); }

void runAvoidance(unsigned long now) {
  switch (avoidancePhase) {
    case AVOID_PREP:
      stopMotors();
      if (now - stateEntryMs >= AVOID_PREP_MS) {
        avoidancePhase = AVOID_TURN;
        stateEntryMs = now;
      }
      break;

    case AVOID_TURN: {
      int turnPwm = 150;
      if (avoidanceTurnLeft) {
        setMotorRaw(-turnPwm, turnPwm);
      } else {
        setMotorRaw(turnPwm, -turnPwm);
      }
      if (now - stateEntryMs >= AVOID_TURN_MS) {
        enterState(STATE_LINE_FOLLOW, now);
      }
      break;
    }
  }
}

void runLineFollow(unsigned long now) {
  bool lineDetected = false;
  int error = lineSensorError(lineDetected);

  if (!lineDetected) {
    enterState(STATE_SEARCH, now);
    return;
  }

  searchLastSeenLineMs = now;

  float correction = KP * error;
  int left = BASE_SPEED + (int)correction;
  int right = BASE_SPEED - (int)correction;
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  setMotorRaw(left, right);
}

void runSearch(unsigned long now) {
  bool lineDetected = false;
  lineSensorError(lineDetected);

  if (lineDetected) {
    enterState(STATE_LINE_FOLLOW, now);
    return;
  }

  if (!searchTurning && now - searchLastSeenLineMs > SEARCH_TIMEOUT_MS) {
    searchTurning = true;
    searchTurnStartMs = now;
  }

  if (searchTurning) {
    setMotorRaw(160, -160);  // in-place right turn
    if (now - searchTurnStartMs >= SEARCH_TURN_DURATION_MS) {
      searchTurning = false;
      searchLastSeenLineMs = now;
    }
  } else {
    setMotorRaw(BASE_SPEED, BASE_SPEED);
  }
}

// ------------------- Main Arduino Hooks -------------------
void setup() {
  setupPins();
  stateEntryMs = millis();
  searchLastSeenLineMs = stateEntryMs;
}

void loop() {
  unsigned long now = millis();

  updateServoSweep(now);
  updateUltrasonicSamples(now);

  if (inEmergency()) {
    enterState(STATE_EMERGENCY_STOP, now);
  } else if (currentState == STATE_EMERGENCY_STOP && !inEmergency()) {
    enterState(STATE_SEARCH, now);
  } else if (distanceCenter < AVOIDANCE_DISTANCE_CM && currentState != STATE_AVOIDANCE) {
    enterState(STATE_AVOIDANCE, now);
  }

  switch (currentState) {
    case STATE_EMERGENCY_STOP:
      runEmergency();
      break;
    case STATE_AVOIDANCE:
      runAvoidance(now);
      break;
    case STATE_LINE_FOLLOW:
      runLineFollow(now);
      break;
    case STATE_SEARCH:
    default:
      runSearch(now);
      break;
  }
}
