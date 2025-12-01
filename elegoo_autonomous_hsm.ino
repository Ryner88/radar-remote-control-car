#include <Servo.h>
#include <Motor.h>

// Select your motor driver wiring: set to 1 for Elegoo V4 TB6612 shield, 0 for L298N shield
#define USE_TB6612_DRIVER 1

#if USE_TB6612_DRIVER
// Pin configuration (Elegoo V4 TB6612 driver)
const int STBY_PIN = PIN_Motor_STBY;  // Standby; must be driven HIGH to enable the bridge
const int ENA_PIN = PIN_Motor_PWMA;   // Left PWM
const int ENB_PIN = PIN_Motor_PWMB;   // Right PWM
const int IN1_PIN = PIN_Motor_AIN1;   // Left dir 1 (AIN1)
const int IN2_PIN = PIN_Motor_AIN2;   // Left dir 2 (AIN2)
const int IN3_PIN = PIN_Motor_BIN1;   // Right dir 1 (BIN1)
const int IN4_PIN = PIN_Motor_BIN2;   // Right dir 2 (BIN2)
#else
// Pin configuration (L298N motor driver shield)
const int STBY_PIN = -1; // Not used on L298N
const int ENA_PIN = 5;   // Left PWM
const int ENB_PIN = 6;   // Right PWM
const int IN1_PIN = 7;   // Left dir 1
const int IN2_PIN = 8;   // Left dir 2
const int IN3_PIN = 9;   // Right dir 1
const int IN4_PIN = 11;  // Right dir 2
#endif
const int SERVO_PIN = 10;
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// Line sensor wiring (3-channel board: GND, 5V, A2, A1, A0)
const int NUM_LINE_SENSORS = 3;
const int LINE_PINS[NUM_LINE_SENSORS] = {A2, A1, A0};

// Motor tuning
const int MIN_EFFECTIVE_PWM = 100;
const int PWM_SAG_COMP = 30;

// Line following constants
const float KP = 35.0;
const int BASE_SPEED = 180;
const int LINE_THRESHOLD = 500;  // Adjust as needed for surface

// Search behavior
const unsigned long SEARCH_INTERVAL_MS = 3000;
const unsigned long SEARCH_TURN_MS = 500;

// Avoidance behavior
const unsigned long AVOID_STOP_MS = 200;
const unsigned long AVOID_PIVOT_MS = 400;

// Ultrasonic
const unsigned long DISTANCE_TIMEOUT = 20000UL; // microseconds

// Servo sweep
const int SERVO_CENTER = 90;
const int SERVO_LEFT = 140;
const int SERVO_RIGHT = 40;
const unsigned long SERVO_SWEEP_INTERVAL = 20; // ms between steps

Servo scanner;

// State machine
enum RobotState {
  STATE_EMERGENCY_STOP = 0,
  STATE_AVOIDANCE,
  STATE_LINE_FOLLOW,
  STATE_SEARCH
};

RobotState currentState = STATE_SEARCH;

// Timing helpers
unsigned long lastSearchPhase = 0;
unsigned long avoidanceStart = 0;
bool pivotDirectionLeft = false;

unsigned long lastServoMove = 0;
int servoPosition = SERVO_CENTER;
bool servoIncreasing = true;
long avoidanceLeftDist = -1;
long avoidanceRightDist = -1;
enum AvoidancePhase {
  AVOID_PHASE_STOP = 0,
  AVOID_PHASE_MOVE_LEFT,
  AVOID_PHASE_WAIT_RIGHT,
  AVOID_PHASE_PIVOT
};
AvoidancePhase avoidancePhase = AVOID_PHASE_STOP;
const unsigned long AVOID_SERVO_SETTLE_MS = 150;

// Forward declarations
void setMotorSpeeds(int left, int right);
long readDistanceCm();
void updateServoSweep();
bool computeLineError(int &error, bool &lineDetected);
void handleAvoidance();
void handleLineFollow();
void handleSearch();

void setup() {
  if (STBY_PIN >= 0) {
    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, HIGH); // release motor driver standby
  }

  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  for (int i = 0; i < NUM_LINE_SENSORS; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  scanner.attach(SERVO_PIN);
  scanner.write(SERVO_CENTER);

  lastSearchPhase = millis();
}

void loop() {
  unsigned long now = millis();
  updateServoSweep();

  long distance = readDistanceCm();

  if (distance > 0 && distance < 10) {
    currentState = STATE_EMERGENCY_STOP;
  } else if (distance > 0 && distance < 20) {
    if (currentState != STATE_AVOIDANCE) {
      avoidanceStart = now;
      avoidancePhase = AVOID_PHASE_STOP;
      avoidanceLeftDist = -1;
      avoidanceRightDist = -1;
    }
    currentState = STATE_AVOIDANCE;
  } else {
    int error = 0;
    bool lineDetected = false;
    bool hasLine = computeLineError(error, lineDetected);
    if (hasLine && lineDetected) {
      currentState = STATE_LINE_FOLLOW;
    } else {
      if (currentState != STATE_SEARCH) {
        lastSearchPhase = now;
      }
      currentState = STATE_SEARCH;
    }
  }

  switch (currentState) {
    case STATE_EMERGENCY_STOP:
      setMotorSpeeds(0, 0);
      break;
    case STATE_AVOIDANCE:
      handleAvoidance();
      break;
    case STATE_LINE_FOLLOW:
      handleLineFollow();
      break;
    case STATE_SEARCH:
    default:
      handleSearch();
      break;
  }

}

void setMotorSpeeds(int left, int right) {
  int leftPwm = constrain(abs(left), 0, 255);
  int rightPwm = constrain(abs(right), 0, 255);

  if (leftPwm > 0) {
    leftPwm = max(leftPwm + PWM_SAG_COMP, MIN_EFFECTIVE_PWM);
    leftPwm = min(leftPwm, 255);
  }
  if (rightPwm > 0) {
    rightPwm = max(rightPwm + PWM_SAG_COMP, MIN_EFFECTIVE_PWM);
    rightPwm = min(rightPwm, 255);
  }

  digitalWrite(IN1_PIN, left >= 0 ? HIGH : LOW);
  digitalWrite(IN2_PIN, left >= 0 ? LOW : HIGH);
  digitalWrite(IN3_PIN, right >= 0 ? HIGH : LOW);
  digitalWrite(IN4_PIN, right >= 0 ? LOW : HIGH);

  analogWrite(ENA_PIN, left == 0 ? 0 : leftPwm);
  analogWrite(ENB_PIN, right == 0 ? 0 : rightPwm);
}

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, DISTANCE_TIMEOUT);
  if (duration == 0) {
    return -1;
  }
  long distance = duration / 58;
  return distance;
}

void updateServoSweep() {
  unsigned long now = millis();
  if (now - lastServoMove < SERVO_SWEEP_INTERVAL) return;
  lastServoMove = now;

  if (servoIncreasing) {
    servoPosition++;
    if (servoPosition >= SERVO_LEFT) {
      servoPosition = SERVO_LEFT;
      servoIncreasing = false;
    }
  } else {
    servoPosition--;
    if (servoPosition <= SERVO_RIGHT) {
      servoPosition = SERVO_RIGHT;
      servoIncreasing = true;
    }
  }
  scanner.write(servoPosition);
}

bool computeLineError(int &error, bool &lineDetected) {
  long weightedSum = 0;
  long total = 0;
  lineDetected = false;

  for (int i = 0; i < NUM_LINE_SENSORS; i++) {
    int value = analogRead(LINE_PINS[i]);
    bool onLine = value < LINE_THRESHOLD; // assuming dark line gives lower reading
    if (onLine) {
      lineDetected = true;
    }
    int weight = (i - (NUM_LINE_SENSORS - 1) / 2.0) * 100; // centered weights
    int intensity = 1023 - value; // invert so darker line increases weight
    weightedSum += (long)intensity * weight;
    total += intensity;
  }

  if (total == 0) {
    error = 0;
    return false;
  }

  // Smaller values indicate darker surface; invert total for better response
  error = weightedSum / total;
  return true;
}

void handleAvoidance() {
  unsigned long now = millis();
  switch (avoidancePhase) {
    case AVOID_PHASE_STOP:
      setMotorSpeeds(0, 0);
      if (now - avoidanceStart >= AVOID_STOP_MS) {
        avoidancePhase = AVOID_PHASE_MOVE_LEFT;
        avoidanceStart = now;
        scanner.write(SERVO_LEFT);
      }
      break;

    case AVOID_PHASE_MOVE_LEFT:
      if (now - avoidanceStart >= AVOID_SERVO_SETTLE_MS) {
        avoidanceLeftDist = readDistanceCm();
        scanner.write(SERVO_RIGHT);
        avoidanceStart = now;
        avoidancePhase = AVOID_PHASE_WAIT_RIGHT;
      }
      setMotorSpeeds(0, 0);
      break;

    case AVOID_PHASE_WAIT_RIGHT:
      if (now - avoidanceStart >= AVOID_SERVO_SETTLE_MS) {
        avoidanceRightDist = readDistanceCm();
        scanner.write(SERVO_CENTER);
        pivotDirectionLeft = avoidanceRightDist < avoidanceLeftDist;
        avoidanceStart = now;
        avoidancePhase = AVOID_PHASE_PIVOT;
      }
      setMotorSpeeds(0, 0);
      break;

    case AVOID_PHASE_PIVOT: {
      int pivotSpeed = 180;
      if (pivotDirectionLeft) {
        setMotorSpeeds(-pivotSpeed, pivotSpeed);
      } else {
        setMotorSpeeds(pivotSpeed, -pivotSpeed);
      }

      if (now - avoidanceStart >= AVOID_PIVOT_MS) {
        avoidancePhase = AVOID_PHASE_STOP;
        currentState = STATE_LINE_FOLLOW;
      }
      break;
    }
  }
}

void handleLineFollow() {
  int error = 0;
  bool lineDetected = false;
  if (!computeLineError(error, lineDetected) || !lineDetected) {
    currentState = STATE_SEARCH;
    lastSearchPhase = millis();
    return;
  }

  float correction = KP * (error / 100.0);
  int leftSpeed = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotorSpeeds(leftSpeed, rightSpeed);
}

void handleSearch() {
  unsigned long now = millis();
  unsigned long phaseElapsed = now - lastSearchPhase;

  if (phaseElapsed < SEARCH_INTERVAL_MS) {
    // Drive forward
    setMotorSpeeds(BASE_SPEED, BASE_SPEED);
  } else if (phaseElapsed < SEARCH_INTERVAL_MS + SEARCH_TURN_MS) {
    // Pivot right
    setMotorSpeeds(BASE_SPEED, -BASE_SPEED);
  } else {
    // Reset phase
    lastSearchPhase = now;
  }
}

