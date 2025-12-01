//
// ELEGOO Smart Robot Car V4.0 – Non-blocking Hierarchical State Machine
// ----------------------------------------------------------------------
// * Controller: Arduino Uno R3
// * Motors: 4x DC motors via L298N (ENA/ENB PWM speed, IN1-4 direction)
// * Sensors: HC-SR04 on SG90 servo for obstacle map; 5-channel IR line array
// * Behavior: Emergency stop > Obstacle avoidance > Line follow > Search
//   (priority-ordered, all time-sliced without delay())
// * This is the canonical sketch; duplicate copies have been removed to avoid drift.
//
// Tuning tips:
// * BASE_SPEED / MIN_EFFECTIVE_PWM set how hard the car drives; raise if wheels stall.
// * SERVO_LEFT/CENTER/RIGHT bound the scan arc; shrink if the servo hits its limits.
// * Set LINE_ACTIVE_LOW to false if your line module outputs HIGH on the dark line.
//

#include <Servo.h>

// Pin definitions
// Motor driver (L298N)
const uint8_t ENA_PIN = 5;   // Left PWM
const uint8_t ENB_PIN = 6;   // Right PWM
const uint8_t IN1_PIN = 7;   // Left direction 1
const uint8_t IN2_PIN = 8;   // Left direction 2
const uint8_t IN3_PIN = 9;   // Right direction 1
const uint8_t IN4_PIN = 11;  // Right direction 2

// Ultrasonic sensor
const uint8_t TRIG_PIN = 12;
const uint8_t ECHO_PIN = 13;

// Servo for ultrasonic sweep
const uint8_t SERVO_PIN = 10;

// Line tracking module (5 channels)
const uint8_t LINE_PINS[5] = {A0, A1, A2, A3, A4}; // Left to right
const int LINE_WEIGHTS[5] = {-2, -1, 0, 1, 2};
const bool LINE_ACTIVE_LOW = true;                 // Most Elegoo modules drive LOW on dark line

// Behavior tuning constants
const int BASE_SPEED = 170;          // Base PWM for forward motion (higher to overcome stall)
const int MIN_EFFECTIVE_PWM = 90;    // Floor to ensure motors overcome static friction
const float KP = 35.0;               // Proportional gain for line following
const unsigned int STOP_DISTANCE_CM = 10;
const unsigned int AVOIDANCE_DISTANCE_CM = 20;
const unsigned long STOP_BEFORE_TURN_MS = 200;
const unsigned long AVOID_TURN_MS = 600;       // duration for avoidance turn
const unsigned long SERVO_UPDATE_MS = 60;      // time between servo steps
const int SERVO_LEFT = 135;                    // left-most sweep angle
const int SERVO_CENTER = 90;                   // center angle
const int SERVO_RIGHT = 45;                    // right-most sweep angle
const unsigned long SEARCH_INTERVAL_MS = 3000; // time before search turn
const unsigned long SEARCH_TURN_MS = 500;      // duration of search turn
const float MIN_VALID_DISTANCE_CM = 3.0;       // ignore noisy readings below this

// State machine definitions
enum MainState {
  STATE_EMERGENCY_STOP,
  STATE_AVOIDANCE,
  STATE_LINE_FOLLOW,
  STATE_SEARCH
};

enum AvoidSubstate {
  AVOID_WAIT,
  AVOID_TURN
};

enum SearchSubstate {
  SEARCH_FORWARD,
  SEARCH_TURNING
};

MainState currentState = STATE_SEARCH;
AvoidSubstate avoidanceSubstate = AVOID_WAIT;
SearchSubstate searchSubstate = SEARCH_FORWARD;

// Timing helpers
unsigned long avoidanceTimestamp = 0;
unsigned long searchTimestamp = 0;
unsigned long servoTimestamp = 0;
unsigned long distanceLeftTimestamp = 0;
unsigned long distanceCenterTimestamp = 0;
unsigned long distanceRightTimestamp = 0;

// Servo sweep variables
Servo scanServo;
int servoAngle = SERVO_CENTER;
int servoDirection = 1; // 1 = moving toward left, -1 = moving toward right

// Sensor readings
float distanceLeft = 100;
float distanceCenter = 100;
float distanceRight = 100;
float safeDistanceLeft = 100;
float safeDistanceCenter = 100;
float safeDistanceRight = 100;
bool lastLineDetected = false;
int lastLineError = 0;
const unsigned long DISTANCE_STALE_MS = 500;  // consider readings stale after this age

// Function prototypes
void setupMotors();
void setMotorSpeeds(int left, int right);
float readDistanceCm();
void updateServoSweep();
void refreshDistanceReadings();
void maybeStoreDistance(float &target, unsigned long &timestampMs, float reading);
float usableDistance(float reading, unsigned long lastUpdateMs, unsigned long now);
int computeLineError(bool &lineDetected);
void handleAvoidance();
void handleLineFollow();
void handleSearch();
void stopMotors();

void setup() {
  setupMotors();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  for (uint8_t i = 0; i < 5; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  scanServo.attach(SERVO_PIN);
  scanServo.write(SERVO_CENTER);
  servoTimestamp = millis();
  avoidanceTimestamp = millis();
  searchTimestamp = millis();
  unsigned long now = millis();
  distanceLeftTimestamp = now;
  distanceCenterTimestamp = now;
  distanceRightTimestamp = now;
}

void loop() {
  updateServoSweep();
  refreshDistanceReadings();

  unsigned long now = millis();
  safeDistanceLeft = usableDistance(distanceLeft, distanceLeftTimestamp, now);
  safeDistanceCenter = usableDistance(distanceCenter, distanceCenterTimestamp, now);
  safeDistanceRight = usableDistance(distanceRight, distanceRightTimestamp, now);

  lastLineDetected = false;
  lastLineError = computeLineError(lastLineDetected);

  // Hierarchical state selection (priority: Emergency > Avoidance > Line follow > Search)
  MainState desiredState = STATE_SEARCH;
  if (safeDistanceLeft < STOP_DISTANCE_CM || safeDistanceCenter < STOP_DISTANCE_CM || safeDistanceRight < STOP_DISTANCE_CM) {
    desiredState = STATE_EMERGENCY_STOP;
  } else if (safeDistanceCenter < AVOIDANCE_DISTANCE_CM) {
    desiredState = STATE_AVOIDANCE;
  } else if (lastLineDetected) {
    desiredState = STATE_LINE_FOLLOW;
  }

  // Handle state entry resets
  if (desiredState != currentState) {
    currentState = desiredState;
    if (currentState == STATE_AVOIDANCE) {
      avoidanceSubstate = AVOID_WAIT;
      avoidanceTimestamp = millis();
      stopMotors();
    } else if (currentState == STATE_SEARCH) {
      searchSubstate = SEARCH_FORWARD;
      searchTimestamp = millis();
    }
  }

  switch (currentState) {
    case STATE_EMERGENCY_STOP:
      stopMotors();
      break;

    case STATE_AVOIDANCE:
      handleAvoidance();
      break;

    case STATE_LINE_FOLLOW:
      handleLineFollow();
      break;

    case STATE_SEARCH:
      handleSearch();
      break;
  }
}

void setupMotors() {
  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  stopMotors();
}

void stopMotors() {
  analogWrite(ENA_PIN, 0);
  analogWrite(ENB_PIN, 0);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
}

// Set signed motor speeds: positive = forward, negative = reverse
void setMotorSpeeds(int left, int right) {
  int leftPwm = constrain(abs(left), 0, 255);
  int rightPwm = constrain(abs(right), 0, 255);

  // Ensure a minimum effective PWM when a non-zero command is issued
  if (leftPwm > 0 && leftPwm < MIN_EFFECTIVE_PWM) {
    leftPwm = MIN_EFFECTIVE_PWM;
  }
  if (rightPwm > 0 && rightPwm < MIN_EFFECTIVE_PWM) {
    rightPwm = MIN_EFFECTIVE_PWM;
  }

  digitalWrite(IN1_PIN, (left >= 0) ? HIGH : LOW);
  digitalWrite(IN2_PIN, (left >= 0) ? LOW : HIGH);
  digitalWrite(IN3_PIN, (right >= 0) ? HIGH : LOW);
  digitalWrite(IN4_PIN, (right >= 0) ? LOW : HIGH);

  analogWrite(ENA_PIN, leftPwm);
  analogWrite(ENB_PIN, rightPwm);
}

// Non-blocking servo sweep updates and distance sampling at key points
void updateServoSweep() {
  unsigned long now = millis();
  if (now - servoTimestamp < SERVO_UPDATE_MS) {
    return;
  }
  servoTimestamp = now;

  // Step servo
  servoAngle += 5 * servoDirection;
  if (servoAngle >= SERVO_LEFT) {
    servoAngle = SERVO_LEFT;
    servoDirection = -1;
  } else if (servoAngle <= SERVO_RIGHT) {
    servoAngle = SERVO_RIGHT;
    servoDirection = 1;
  }
  scanServo.write(servoAngle);
}

// Take readings when the servo passes through target angles
void refreshDistanceReadings() {
  // Capture readings near the key angles
  if (abs(servoAngle - SERVO_LEFT) <= 5) {
    maybeStoreDistance(distanceLeft, distanceLeftTimestamp, readDistanceCm());
  } else if (abs(servoAngle - SERVO_CENTER) <= 5) {
    maybeStoreDistance(distanceCenter, distanceCenterTimestamp, readDistanceCm());
  } else if (abs(servoAngle - SERVO_RIGHT) <= 5) {
    maybeStoreDistance(distanceRight, distanceRightTimestamp, readDistanceCm());
  }
}

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL); // 25ms timeout (~4m)
  if (duration == 0) {
    return -1; // no echo, treat as invalid
  }

  float cm = duration * 0.0343 / 2.0;
  if (cm < MIN_VALID_DISTANCE_CM || cm > 400) {
    return -1; // noisy or out-of-range
  }
  return cm;
}

// Only replace the stored distance when the reading is sane; keeps motors moving on battery noise
void maybeStoreDistance(float &target, unsigned long &timestampMs, float reading) {
  if (reading > 0) {
    target = reading;
    timestampMs = millis();
  }
}

// If a reading is stale, treat it as clear space to avoid getting stuck on old obstacle data
float usableDistance(float reading, unsigned long lastUpdateMs, unsigned long now) {
  if (now - lastUpdateMs > DISTANCE_STALE_MS) {
    return 400; // effectively clear
  }
  return reading;
}

int computeLineError(bool &lineDetected) {
  int weightedSum = 0;
  int activeCount = 0;
  for (uint8_t i = 0; i < 5; i++) {
    int reading = digitalRead(LINE_PINS[i]);
    bool active = LINE_ACTIVE_LOW ? (reading == LOW) : (reading == HIGH);
    if (active) {
      weightedSum += LINE_WEIGHTS[i];
      activeCount++;
    }
  }
  lineDetected = (activeCount > 0);
  if (!lineDetected) {
    return 0;
  }
  return weightedSum / activeCount;
}

void handleAvoidance() {
  unsigned long now = millis();
  switch (avoidanceSubstate) {
    case AVOID_WAIT:
      stopMotors();
      if (now - avoidanceTimestamp >= STOP_BEFORE_TURN_MS) {
        avoidanceSubstate = AVOID_TURN;
        avoidanceTimestamp = now;
        // Decide turn direction based on clearer side
        if (safeDistanceLeft > safeDistanceRight) {
          setMotorSpeeds(-BASE_SPEED, BASE_SPEED); // pivot left
        } else {
          setMotorSpeeds(BASE_SPEED, -BASE_SPEED); // pivot right
        }
      }
      break;

    case AVOID_TURN:
      if (now - avoidanceTimestamp >= AVOID_TURN_MS) {
        currentState = STATE_LINE_FOLLOW;
      }
      break;
  }
}

void handleLineFollow() {
  if (!lastLineDetected) {
    // Fall back to search if line lost
    currentState = STATE_SEARCH;
    searchSubstate = SEARCH_FORWARD;
    searchTimestamp = millis();
    return;
  }

  int correction = (int)(KP * lastLineError);
  int leftSpeed = BASE_SPEED + correction;
  int rightSpeed = BASE_SPEED - correction;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotorSpeeds(leftSpeed, rightSpeed);
}

void handleSearch() {
  unsigned long now = millis();
  switch (searchSubstate) {
    case SEARCH_FORWARD:
      setMotorSpeeds(BASE_SPEED, BASE_SPEED);
      if (now - searchTimestamp >= SEARCH_INTERVAL_MS) {
        searchSubstate = SEARCH_TURNING;
        searchTimestamp = now;
        setMotorSpeeds(BASE_SPEED, -BASE_SPEED); // pivot right
      }
      break;

    case SEARCH_TURNING:
      if (now - searchTimestamp >= SEARCH_TURN_MS) {
        searchSubstate = SEARCH_FORWARD;
        searchTimestamp = now;
      }
      break;
  }
}

