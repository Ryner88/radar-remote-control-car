#include <Arduino.h>
#include <IRremote.hpp>

// -------- Pins --------
#define IR_RECEIVE_PIN 2

const uint8_t BUZZER_PIN = 13;  // active buzzer (+) to D13, (-) to GND (NO resistor)

// TB6612
const uint8_t STBY = 7;
// Left (A)
const uint8_t AIN1 = 8;
const uint8_t AIN2 = 9;
const uint8_t PWMA = 5;  // PWM
// Right (B)
const uint8_t BIN1 = 10;
const uint8_t BIN2 = 11;
const uint8_t PWMB = 6;  // PWM

// -------- IR button codes (use Learn Mode if yours differ) --------
const uint16_t IR_UP = 0x18;
const uint16_t IR_DOWN = 0x52;
const uint16_t IR_LEFT = 0x08;
const uint16_t IR_RIGHT = 0x5A;
const uint16_t IR_OK = 0x1C;
const uint16_t IR_1 = 0x45;
const uint16_t IR_2 = 0x46;
const uint16_t IR_3 = 0x47;

// -------- Speed levels --------
uint8_t SPEED_LEVELS[3] = { 90, 140, 200 };
uint8_t speedIdx = 1;  // start at Level 2

// -------- Helpers --------
void beep(uint16_t ms = 80) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(ms);
  digitalWrite(BUZZER_PIN, LOW);
}

void tb6612Standby(bool on) {
  digitalWrite(STBY, on ? HIGH : LOW);
}

void setLeft(int16_t pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, pwm);
  } else if (pwm < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -pwm);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }
}

void setRight(int16_t pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, pwm);
  } else if (pwm < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -pwm);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}

void stopAll() {
  setLeft(0);
  setRight(0);
}
void driveForward(uint8_t spd) {
  setLeft(spd);
  setRight(spd);
}
void driveBackward(uint8_t spd) {
  setLeft(-spd);
  setRight(-spd);
}
void turnLeft(uint8_t spd) {
  setLeft(-spd / 2);
  setRight(spd);
}
void turnRight(uint8_t spd) {
  setLeft(spd);
  setRight(-spd / 2);
}

// -------- Serial + fake radar logs --------
bool logsPaused = false;
uint32_t lastLog = 0;
void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'p' || c == 'P') {
      logsPaused = !logsPaused;
      Serial.print(F("[CTRL] Logs "));
      Serial.println(logsPaused ? F("PAUSED") : F("RESUMED"));
    }
  }
}
void maybePrintRadarLog() {
  if (logsPaused) return;
  uint32_t now = millis();
  if (now - lastLog >= 200) {
    lastLog = now;
    static uint16_t pan = 0;
    pan = (pan + 10) % 180;
    Serial.print(F("[STAT] range=3.3, pan="));
    Serial.print(pan);
    Serial.print(F(", tilt=90, t="));
    Serial.println(now);
  }
}

// -------- IR handling --------
bool printUnknown = false;  // hide UNKNOWN noise
uint16_t lastCmd = 0;

void handleIR() {
  if (!IrReceiver.decode()) return;

  // Print short line only for real protocols (unless debugging)
  if (IrReceiver.decodedIRData.protocol != UNKNOWN || printUnknown) {
    IrReceiver.printIRResultShort(&Serial);
    Serial.println();
  }

  uint16_t cmd = IrReceiver.decodedIRData.command;
  if (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT) cmd = lastCmd;

  uint8_t spd = SPEED_LEVELS[speedIdx];

  if (cmd == IR_UP) {
    driveForward(spd);
    Serial.println(F("[DRV] FORWARD"));
  } else if (cmd == IR_DOWN) {
    driveBackward(spd);
    Serial.println(F("[DRV] BACKWARD"));
  } else if (cmd == IR_LEFT) {
    turnLeft(spd);
    Serial.println(F("[DRV] LEFT"));
  } else if (cmd == IR_RIGHT) {
    turnRight(spd);
    Serial.println(F("[DRV] RIGHT"));
  } else if (cmd == IR_OK) {
    stopAll();
    Serial.println(F("[DRV] STOP"));
  } else if (cmd == IR_1) {
    speedIdx = 0;
    beep();
    Serial.println(F("[SPEED] Level 1"));
  } else if (cmd == IR_2) {
    speedIdx = 1;
    beep();
    Serial.println(F("[SPEED] Level 2"));
  } else if (cmd == IR_3) {
    speedIdx = 2;
    beep();
    Serial.println(F("[SPEED] Level 3"));
  }

  lastCmd = cmd;
  IrReceiver.resume();
}

void setup() {
  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(STBY, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  tb6612Standby(true);
  stopAll();

  // IMPORTANT: disable IR LED feedback so D13 is free for the buzzer
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);

  Serial.println(F("[BOOT] Quick Test ready. 'p' to pause logs."));
  beep(60);
  delay(40);
  beep(60);
}

void loop() {
  handleSerial();
  handleIR();
  maybePrintRadarLog();
}
