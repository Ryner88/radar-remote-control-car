#include <Servo.h>
#include <Motor.h>
#include <ultrasonic.h>
#include <IRremote.hpp>
#include <EEPROM.h>

// ElegooKit app profile: set to 1 to auto-configure pins/behavior for the Elegoo V4 kit
// with Bluetooth app control as the primary input. Set to 0 to keep manual selection.
#define ELEGOKIT_APP_PROFILE 1

// Select your motor driver wiring: set to 1 for Elegoo V4 TB6612 shield, 0 for L298N shield
#if ELEGOKIT_APP_PROFILE
#define USE_TB6612_DRIVER 1
#else
#define USE_TB6612_DRIVER 1
#endif

// Set to 1 when your IR remote is missing/broken so the car will skip IR setup
// and immediately start the stored mode when powered from batteries.
#if ELEGOKIT_APP_PROFILE
#define BYPASS_IR_REMOTE 1
#else
#define BYPASS_IR_REMOTE 1
#endif

// -------- Pin configuration --------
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
const int IR_RECEIVE_PIN = 2;
const int BUZZER_PIN = 13;
const int LED_PIN = LED_BUILTIN;

// Line sensor wiring (Elegoo V4 3-channel array: GND, 5V, A2, A1, A0)
const int NUM_LINE_SENSORS = 3;
const int LINE_PINS[NUM_LINE_SENSORS] = {A2, A1, A0};

// Motor tuning
const int MIN_EFFECTIVE_PWM = 100;
const int PWM_SAG_COMP = 30;

// PID constants for line following
float KP = 35.0;
float KI = 0.3;
float KD = 25.0;
const int BASE_SPEED = 180;
int lineThreshold = 500;  // Updated by calibration

// Servo sweep limits
const int SERVO_CENTER = 90;
const int SERVO_LEFT = 150;
const int SERVO_RIGHT = 30;
const unsigned long SERVO_SETTLE_MS = 150;

// Perimeter patrol timing
const unsigned long PATROL_FORWARD_MS = 2500;
const unsigned long PATROL_TURN_MS = 750;
const int PATROL_SPEED = 160;

// General distance thresholds
const int STOP_DISTANCE_CM = 10;
const int CAUTION_DISTANCE_CM = 20;
const int ALERT_DISTANCE_CM = 50;

// State machine
enum RobotMode {
  MODE_IDLE = 0,
  MODE_AUTO_OBSTACLE,
  MODE_LINE_TRACK,
  MODE_PATROL,
  MODE_SCAN_DISPLAY,
  MODE_FOLLOW_ME,
  MODE_CALIBRATION,
  MODE_BLUETOOTH,
  MODE_ESCAPE,
  MODE_ALARM
};

const RobotMode DEFAULT_BOOT_MODE = ELEGOKIT_APP_PROFILE ? MODE_BLUETOOTH : MODE_AUTO_OBSTACLE;

// EEPROM layout
const uint8_t CALIBRATION_VERSION = 1;

struct CalibrationData {
  int16_t leftTrim;
  int16_t rightTrim;
  int16_t storedThreshold;
  uint8_t storedMode; // persists the preferred unplugged/autostart mode
  uint8_t version;
};

const int EEPROM_ADDR = 0;
CalibrationData calibration = {0, 0, 500, DEFAULT_BOOT_MODE, CALIBRATION_VERSION};

Servo scanner;

RobotMode currentMode = MODE_IDLE;

// IR button codes (common Elegoo remote)
const uint16_t IR_CODE_1 = 0x45;
const uint16_t IR_CODE_2 = 0x46;
const uint16_t IR_CODE_3 = 0x47;
const uint16_t IR_CODE_4 = 0x44;
const uint16_t IR_CODE_5 = 0x40;
const uint16_t IR_CODE_6 = 0x43;
const uint16_t IR_CODE_7 = 0x07;
const uint16_t IR_CODE_8 = 0x15;
const uint16_t IR_CODE_9 = 0x09;
const uint16_t IR_CODE_OK = 0x1C;

// Runtime helpers
unsigned long lastModeChange = 0;
bool irEnabled = true;
bool calibrationRunning = false;
bool serialModeControl = true;

// PID tracking
float integralError = 0.0;
float lastError = 0.0;
unsigned long lastPidUpdate = 0;

// Patrol state
unsigned long patrolPhaseStart = 0;
bool patrolTurning = false;

// Escape state
unsigned long escapeLastDecision = 0;

// Auto-start fallback
bool autoStartPending = true;

// Remote-free gesture mode cycling (wave your hand twice within 4s to change modes)
const int GESTURE_NEAR_CM = 15;
const unsigned long GESTURE_WINDOW_MS = 4000;
const unsigned long GESTURE_COOLDOWN_MS = 600;
unsigned long lastGestureEvent = 0;
int gestureCount = 0;
bool gestureNear = false;

// Scan display
int scanAngle = SERVO_LEFT;
bool scanIncreasing = false;
unsigned long lastScanMove = 0;

// Bluetooth control
int bluetoothSpeed = 160;
const int BLUETOOTH_MIN_SPEED = 120;
const int BLUETOOTH_MAX_SPEED = 255;

// Forward declarations
void setMotorSpeeds(int left, int right);
long readDistanceCm();
bool computeLineError(int &error, bool &lineDetected);
void handleIR();
void handleSerialModeSelection();
void beep(uint16_t duration = 80);
void setMode(RobotMode mode);
void handleAutoObstacle();
void handleLineTrack();
void handlePatrol();
void handleScanDisplay();
void handleFollowMe();
void handleCalibration();
void handleBluetooth();
void handleEscape();
void handleAlarm();
long scanDirectionDistance(int angle);
void saveCalibration();
void loadCalibration();
void handleGestureModeCycle();
bool isBluetoothAppCommand(char c);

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

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  ultrasonic_configure_pins_once();

  for (int i = 0; i < NUM_LINE_SENSORS; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  scanner.attach(SERVO_PIN);
  scanner.write(SERVO_CENTER);

  Serial.begin(9600);

  Serial.println(F("== Elegoo V4 Advanced Modes =="));
  Serial.println(F("Use IR buttons 1-9 or send serial commands:"));
  Serial.println(F(" m1=Auto Avoid, m2=Line Track, m3=Patrol, m4=Scan, m5=Follow"));
  Serial.println(F(" m6=Calibrate, m7=Bluetooth, m8=Escape, m9=Alarm, m0=Idle"));
  Serial.println(F(" Example: type m2 then Enter if your remote is unavailable."));
  Serial.println(F(" If USB is unplugged, the last stored mode auto-starts after 5s."));
  Serial.println(F(" Elegoo app: select m7 Bluetooth, then use F/B/L/R/G/I/H/J/S and 0-9 to set speed."));
#if ELEGOKIT_APP_PROFILE
  Serial.println(F(" ElegooKit profile ON: starts in Bluetooth mode and skips IR setup for the kit app."));
#endif
#if BYPASS_IR_REMOTE
  Serial.println(F(" Remote bypass ON: stored mode will start instantly; wave twice within 4s (15cm) to cycle modes."));
#else
  Serial.println(F(" Remote bypass OFF: if the handset is dead, wave twice within 4s in front of the ultrasonic"));
  Serial.println(F(" sensor (15cm) to advance to the next mode without IR or USB."));
#endif

  loadCalibration();
  lineThreshold = calibration.storedThreshold;

  // Disable IR LED feedback so the buzzer remains free on D13
#if BYPASS_IR_REMOTE
  irEnabled = false; // hardware intentionally skipped
#else
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);
#endif

  lastModeChange = millis();

#if BYPASS_IR_REMOTE
  // Jump straight into the stored mode (or the profile default) so battery-only
  // operation works even when the IR handset is broken or missing.
  RobotMode startupMode = (RobotMode)calibration.storedMode;
  if (startupMode < MODE_IDLE || startupMode > MODE_ALARM) {
    startupMode = DEFAULT_BOOT_MODE;
  }
  setMode(startupMode);
  autoStartPending = false;
#endif
}

void loop() {
  handleSerialModeSelection();
  if (irEnabled) {
    handleIR();
  }

  if (!irEnabled && currentMode != MODE_BLUETOOTH) {
    handleGestureModeCycle();
  }

  if (autoStartPending && currentMode == MODE_IDLE && millis() - lastModeChange > 5000) {
    RobotMode fallback = (RobotMode)calibration.storedMode;
    if (fallback < MODE_IDLE || fallback > MODE_ALARM) {
      fallback = DEFAULT_BOOT_MODE;
    }
    Serial.print(F("Auto-starting unplugged mode: m"));
    Serial.println((int)fallback);
    setMode(fallback);
    autoStartPending = false;
  }

  switch (currentMode) {
    case MODE_AUTO_OBSTACLE:
      handleAutoObstacle();
      break;
    case MODE_LINE_TRACK:
      handleLineTrack();
      break;
    case MODE_PATROL:
      handlePatrol();
      break;
    case MODE_SCAN_DISPLAY:
      handleScanDisplay();
      break;
    case MODE_FOLLOW_ME:
      handleFollowMe();
      break;
    case MODE_CALIBRATION:
      handleCalibration();
      break;
    case MODE_BLUETOOTH:
      handleBluetooth();
      break;
    case MODE_ESCAPE:
      handleEscape();
      break;
    case MODE_ALARM:
      handleAlarm();
      break;
    case MODE_IDLE:
    default:
      setMotorSpeeds(0, 0);
      break;
  }
}

// Serial fallback: type "m1".."m9" or "m0" then press Enter when the IR remote is unavailable.
void handleSerialModeSelection() {
  if (!serialModeControl) {
    return;
  }

  if (!Serial.available()) {
    return;
  }

  char incoming = Serial.peek();
  if (incoming == 'm' || incoming == 'M') {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() < 2 || cmd.charAt(0) != 'm') {
      return;
    }

    char modeChar = cmd.charAt(1);
    switch (modeChar) {
      case '1': setMode(MODE_AUTO_OBSTACLE); break;
      case '2': setMode(MODE_LINE_TRACK); break;
      case '3': setMode(MODE_PATROL); break;
      case '4': setMode(MODE_SCAN_DISPLAY); break;
      case '5': setMode(MODE_FOLLOW_ME); break;
      case '6': setMode(MODE_CALIBRATION); break;
      case '7': setMode(MODE_BLUETOOTH); break;
      case '8': setMode(MODE_ESCAPE); break;
      case '9': setMode(MODE_ALARM); break;
      case '0': setMode(MODE_IDLE); break;
      default: return;
    }

    Serial.print(F("Mode set via serial to m"));
    Serial.println(modeChar);
    return; // keep Bluetooth drive keys from eating the command
  }

  if (currentMode == MODE_BLUETOOTH) {
    return; // let the Bluetooth handler process drive/speed keys
  }

  if (isBluetoothAppCommand(incoming)) {
    Serial.println(F("Bluetooth app command detected; entering m7 passthrough."));
    setMode(MODE_BLUETOOTH);
    return; // let the Bluetooth handler consume the buffered command
  }
}

void beep(uint16_t duration) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(duration);
  digitalWrite(BUZZER_PIN, LOW);
}

bool isBluetoothAppCommand(char c) {
  if (c >= 'a' && c <= 'z') {
    c -= 32;
  }
  return (c >= '0' && c <= '9') ||
         c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'S' || c == 'X' ||
         c == 'G' || c == 'I' || c == 'H' || c == 'J';
}

void setMotorSpeeds(int left, int right) {
  left += calibration.leftTrim;
  right += calibration.rightTrim;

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
  return ultrasonic_read_cm();
}

bool computeLineError(int &error, bool &lineDetected) {
  long weightedSum = 0;
  long total = 0;
  lineDetected = false;

  for (int i = 0; i < NUM_LINE_SENSORS; i++) {
    int value = analogRead(LINE_PINS[i]);
    bool onLine = value < lineThreshold; // assuming dark line gives lower reading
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

  error = weightedSum / total;
  return true;
}

void handleIR() {
  if (!IrReceiver.decode()) {
    return;
  }

  uint16_t cmd = IrReceiver.decodedIRData.command;
  IrReceiver.resume();

  switch (cmd) {
    case IR_CODE_1:
      setMode(MODE_AUTO_OBSTACLE);
      break;
    case IR_CODE_2:
      setMode(MODE_LINE_TRACK);
      break;
    case IR_CODE_3:
      setMode(MODE_PATROL);
      break;
    case IR_CODE_4:
      setMode(MODE_SCAN_DISPLAY);
      break;
    case IR_CODE_5:
      setMode(MODE_FOLLOW_ME);
      break;
    case IR_CODE_6:
      setMode(MODE_CALIBRATION);
      break;
    case IR_CODE_7:
      setMode(MODE_BLUETOOTH);
      break;
    case IR_CODE_8:
      setMode(MODE_ESCAPE);
      break;
    case IR_CODE_9:
      setMode(MODE_ALARM);
      break;
    case IR_CODE_OK:
      setMode(MODE_IDLE);
      break;
    default:
      break;
  }
}

void setMode(RobotMode mode) {
  currentMode = mode;
  lastModeChange = millis();
  integralError = 0.0;
  lastError = 0.0;
  patrolPhaseStart = millis();
  patrolTurning = false;
  calibrationRunning = false;
  scanAngle = SERVO_CENTER;
  scanIncreasing = false;
  escapeLastDecision = millis();
  digitalWrite(LED_PIN, LOW);
  autoStartPending = false;
  if (mode == MODE_BLUETOOTH) {
    irEnabled = false;
    beep();
  } else {
    // Keep IR polling disabled when the handset is bypassed; otherwise allow normal IR control
#if BYPASS_IR_REMOTE
    irEnabled = false;
#else
    irEnabled = true;
#endif
    // Keep the ElegooKit profile booting directly into Bluetooth even if another
    // mode is used temporarily, so unplugged auto-start and EEPROM persist the
    // app-friendly behavior.
#if ELEGOKIT_APP_PROFILE
    calibration.storedMode = MODE_BLUETOOTH;
#else
    calibration.storedMode = mode;
#endif
    saveCalibration();
  }
}

void handleGestureModeCycle() {
  unsigned long now = millis();
  long distance = readDistanceCm();
  bool near = distance > 0 && distance < GESTURE_NEAR_CM;

  if (near && !gestureNear) {
    gestureNear = true;
    gestureCount++;
    lastGestureEvent = now;
  } else if (!near) {
    gestureNear = false;
  }

  if (gestureCount > 0 && now - lastGestureEvent > GESTURE_COOLDOWN_MS) {
    if (gestureCount >= 2) {
      RobotMode next = currentMode;
      if (next < MODE_AUTO_OBSTACLE || next > MODE_ALARM) {
        next = MODE_AUTO_OBSTACLE;
      } else {
        next = (RobotMode)(next + 1);
        if (next > MODE_ALARM) {
          next = MODE_AUTO_OBSTACLE;
        }
      }

      Serial.print(F("Gesture select -> m"));
      Serial.println((int)next);
      beep(50);
      delay(50);
      beep(50);
      setMode(next);
    }
    gestureCount = 0;
  }

  if (gestureCount > 0 && now - lastGestureEvent > GESTURE_WINDOW_MS) {
    gestureCount = 0;
  }
}

long scanDirectionDistance(int angle) {
  scanner.write(angle);
  delay(SERVO_SETTLE_MS);
  return readDistanceCm();
}

void handleAutoObstacle() {
  long front = readDistanceCm();
  if (front > STOP_DISTANCE_CM && front < CAUTION_DISTANCE_CM) {
    setMotorSpeeds(0, 0);
    // quick scan
    long left = scanDirectionDistance(SERVO_LEFT);
    long right = scanDirectionDistance(SERVO_RIGHT);
    scanner.write(SERVO_CENTER);
    delay(SERVO_SETTLE_MS);
    long center = readDistanceCm();

    long best = max(center, max(left, right));
    if (best < CAUTION_DISTANCE_CM) {
      setMotorSpeeds(-160, -160);
      delay(300);
    }

    if (best == left) {
      setMotorSpeeds(-180, 180);
    } else if (best == right) {
      setMotorSpeeds(180, -180);
    } else {
      setMotorSpeeds(170, 170);
    }
    delay(400);
    setMotorSpeeds(0, 0);
  } else if (front > CAUTION_DISTANCE_CM || front == 0) {
    setMotorSpeeds(180, 180);
  } else {
    setMotorSpeeds(0, 0);
  }

  if (gestureCount > 0 && now - lastGestureEvent > GESTURE_WINDOW_MS) {
    gestureCount = 0;
  }
}

long scanDirectionDistance(int angle) {
  scanner.write(angle);
  delay(SERVO_SETTLE_MS);
  return readDistanceCm();
}

void handleLineTrack() {
  int error = 0;
  bool lineDetected = false;
  if (!computeLineError(error, lineDetected) || !lineDetected) {
    setMotorSpeeds(0, 0);
    return;
  }

  unsigned long now = millis();
  float dt = (now - lastPidUpdate) / 1000.0;
  if (lastPidUpdate == 0) dt = 0;
  lastPidUpdate = now;

  integralError += error * dt;
  float derivative = dt > 0 ? (error - lastError) / dt : 0;
  lastError = error;

  float correction = KP * (error / 100.0) + KI * integralError + KD * derivative;
  int leftSpeed = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMotorSpeeds(leftSpeed, rightSpeed);
}

void handlePatrol() {
  unsigned long now = millis();
  if (!patrolTurning) {
    setMotorSpeeds(PATROL_SPEED, PATROL_SPEED);
    if (readDistanceCm() > 0 && readDistanceCm() < CAUTION_DISTANCE_CM) {
      setMotorSpeeds(0, 0);
      delay(200);
      patrolTurning = true;
      patrolPhaseStart = now;
    } else if (now - patrolPhaseStart >= PATROL_FORWARD_MS) {
      patrolTurning = true;
      patrolPhaseStart = now;
    }
  } else {
    setMotorSpeeds(-180, 180);
    if (now - patrolPhaseStart >= PATROL_TURN_MS) {
      patrolTurning = false;
      patrolPhaseStart = now;
    }
  }
}

void handleScanDisplay() {
  unsigned long now = millis();
  if (now - lastScanMove > 25) {
    scanner.write(scanAngle);
    delay(SERVO_SETTLE_MS / 2);
    long distance = readDistanceCm();
    Serial.print(scanAngle);
    Serial.print(",");
    Serial.println(distance);

    if (scanIncreasing) {
      scanAngle += 5;
      if (scanAngle >= SERVO_LEFT) {
        scanAngle = SERVO_LEFT;
        scanIncreasing = false;
      }
    } else {
      scanAngle -= 5;
      if (scanAngle <= SERVO_RIGHT) {
        scanAngle = SERVO_RIGHT;
        scanIncreasing = true;
      }
    }
    lastScanMove = now;
  }
  setMotorSpeeds(0, 0);
}

void handleFollowMe() {
  long distance = readDistanceCm();
  if (distance == 0) {
    setMotorSpeeds(0, 0);
    return;
  }

  if (distance > 20 && distance < 40) {
    int speed = map(distance, 20, 40, 120, 200);
    setMotorSpeeds(speed, speed);
  } else if (distance <= 20 && distance > 8) {
    int speed = map(distance, 8, 20, -140, 80);
    setMotorSpeeds(speed, speed);
  } else if (distance >= 40 && distance < 80) {
    int speed = map(distance, 40, 80, 200, 255);
    setMotorSpeeds(speed, speed);
  } else {
    setMotorSpeeds(0, 0);
  }
}

void handleCalibration() {
  if (calibrationRunning) {
    return;
  }
  calibrationRunning = true;
  beep();

  // Line sensor calibration: collect min/max over 2 seconds while slowly moving
  long sensorMin = 1023;
  long sensorMax = 0;
  unsigned long start = millis();
  while (millis() - start < 2000) {
    for (int i = 0; i < NUM_LINE_SENSORS; i++) {
      int value = analogRead(LINE_PINS[i]);
      sensorMin = min(sensorMin, (long)value);
      sensorMax = max(sensorMax, (long)value);
    }
    setMotorSpeeds(120, -120);
    delay(40);
  }
  setMotorSpeeds(0, 0);

  if (sensorMax - sensorMin < 50) {
    lineThreshold = lineThreshold; // fallback
  } else {
    lineThreshold = (sensorMin + sensorMax) / 2;
  }

  // Motor trim: drive forward and backward to average any drift using servo facing center distance delta
  long forwardStart = readDistanceCm();
  setMotorSpeeds(180, 180);
  delay(400);
  setMotorSpeeds(0, 0);
  long forwardEnd = readDistanceCm();

  setMotorSpeeds(-180, -180);
  delay(400);
  setMotorSpeeds(0, 0);
  long backwardEnd = readDistanceCm();

  // crude estimation: if we deviated, tweak trims
  if (forwardStart > 0 && forwardEnd > 0 && backwardEnd > 0) {
    long deltaForward = forwardEnd - forwardStart;
    long deltaBackward = backwardEnd - forwardEnd;
    int adjustment = constrain((deltaForward - deltaBackward), -20, 20);
    calibration.leftTrim = -adjustment;
    calibration.rightTrim = adjustment;
  }
  calibration.storedThreshold = lineThreshold;
  saveCalibration();
  beep(160);
  currentMode = MODE_IDLE;
}

void handleBluetooth() {
  while (Serial.available()) {
    char raw = Serial.read();
    if (raw == '\n' || raw == '\r') continue;

    char action = raw;
    if (action >= 'a' && action <= 'z') {
      action -= 32; // normalize to uppercase
    }

    if (action >= '0' && action <= '9') {
      int newSpeed = map(action - '0', 0, 9, BLUETOOTH_MIN_SPEED, BLUETOOTH_MAX_SPEED);
      bluetoothSpeed = newSpeed;
      Serial.print(F("BT speed set to "));
      Serial.println(bluetoothSpeed);
      continue;
    }

    int value = bluetoothSpeed;
    switch (action) {
      case 'F':
        setMotorSpeeds(value, value);
        break;
      case 'B':
        setMotorSpeeds(-value, -value);
        break;
      case 'L':
        setMotorSpeeds(-value, value);
        break;
      case 'R':
        setMotorSpeeds(value, -value);
        break;
      case 'G': // forward-left
        setMotorSpeeds(value / 2, value);
        break;
      case 'I': // forward-right
        setMotorSpeeds(value, value / 2);
        break;
      case 'H': // back-left
        setMotorSpeeds(-value / 2, -value);
        break;
      case 'J': // back-right
        setMotorSpeeds(-value, -value / 2);
        break;
      case 'S':
        setMotorSpeeds(0, 0);
        break;
      case 'X':
        irEnabled = true;
        setMode(MODE_IDLE);
        break;
      default:
        break;
    }
  }
}

void handleEscape() {
  unsigned long now = millis();
  if (now - escapeLastDecision < 100) return;
  escapeLastDecision = now;

  long front = readDistanceCm();
  if (front > CAUTION_DISTANCE_CM || front == 0) {
    setMotorSpeeds(180, 180);
    return;
  }

  long left = scanDirectionDistance(SERVO_LEFT);
  long right = scanDirectionDistance(SERVO_RIGHT);
  scanner.write(SERVO_CENTER);
  delay(SERVO_SETTLE_MS);

  if (left > CAUTION_DISTANCE_CM) {
    setMotorSpeeds(-180, 180); // turn left
  } else if (right > CAUTION_DISTANCE_CM) {
    setMotorSpeeds(180, -180); // turn right
  } else {
    setMotorSpeeds(-180, 180);
    delay(900); // 180-degree pivot
  }
}

void handleAlarm() {
  setMotorSpeeds(0, 0);
  long distance = readDistanceCm();
  if (distance > 0 && distance < ALERT_DISTANCE_CM) {
    digitalWrite(LED_PIN, HIGH);
    beep(60);
  } else {
    digitalWrite(LED_PIN, LOW);
  }
  delay(80);
}

void saveCalibration() {
  calibration.version = CALIBRATION_VERSION;
  EEPROM.put(EEPROM_ADDR, calibration);
}

void loadCalibration() {
  EEPROM.get(EEPROM_ADDR, calibration);
  if (calibration.version != CALIBRATION_VERSION ||
      calibration.storedThreshold < 50 || calibration.storedThreshold > 1000) {
    calibration.storedThreshold = 500;
    calibration.leftTrim = 0;
    calibration.rightTrim = 0;
    calibration.storedMode = DEFAULT_BOOT_MODE;
    calibration.version = CALIBRATION_VERSION;
    saveCalibration();
  } else if (calibration.storedMode < MODE_IDLE || calibration.storedMode > MODE_ALARM) {
    calibration.storedMode = DEFAULT_BOOT_MODE;
    saveCalibration();
  }
#if ELEGOKIT_APP_PROFILE
  // Force Bluetooth as the stored mode so the Elegoo kit app is live immediately after power-up.
  if (calibration.storedMode != MODE_BLUETOOTH) {
    calibration.storedMode = MODE_BLUETOOTH;
    saveCalibration();
  }
#endif
}
