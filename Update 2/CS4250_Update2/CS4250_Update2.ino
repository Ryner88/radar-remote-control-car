#include <Arduino.h>
#include <IRremote.hpp>

// ---------- IR (your capture) ----------
constexpr uint8_t IR_PIN   = 9;   // confirmed by your scan
// D-pad
constexpr uint8_t IR_UP    = 0x46;
constexpr uint8_t IR_DOWN  = 0x15;
constexpr uint8_t IR_LEFT  = 0x44;
constexpr uint8_t IR_RIGHT = 0x43;
// Numbers
constexpr uint8_t IR_1 = 0x16;
constexpr uint8_t IR_2 = 0x19;
constexpr uint8_t IR_3 = 0x0D;
constexpr uint8_t IR_4 = 0x0C;
constexpr uint8_t IR_5 = 0x18;
constexpr uint8_t IR_6 = 0x5E;
constexpr uint8_t IR_7 = 0x08;
constexpr uint8_t IR_8 = 0x1C;   // NOTE: same as OK
constexpr uint8_t IR_9 = 0x5A;
constexpr uint8_t IR_OK = 0x1C;  // alias of 8 on this remote

// ---------- TB6612 pin map (choose pins that DO NOT use D9) ----------
constexpr uint8_t STBY = 4;  // standby (HIGH = enabled)
constexpr uint8_t AIN1 = 7;  // left motor dir
constexpr uint8_t AIN2 = 8;
constexpr uint8_t PWMA = 5;  // left motor PWM (must be PWM)
constexpr uint8_t BIN1 = 10; // right motor dir
constexpr uint8_t BIN2 = 12;
constexpr uint8_t PWMB = 6;  // right motor PWM (must be PWM)

// If a side runs backward, flip these:
bool invertLeft  = false;
bool invertRight = false;

// ---------- Drive helpers ----------
static inline uint8_t clamp255(int v){ return (v<0)?0 : (v>255?255:v); }

void tb6612_init(){
  pinMode(STBY, OUTPUT);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  digitalWrite(STBY, HIGH); // enable driver
}

void driveSide(bool left, int speed){ // speed: -255..255
  bool inv = left ? invertLeft : invertRight;
  int s = inv ? -speed : speed;

  uint8_t IN1 = left ? AIN1 : BIN1;
  uint8_t IN2 = left ? AIN2 : BIN2;
  uint8_t PWM = left ? PWMA : PWMB;

  if (s > 0){
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(PWM, clamp255(s));
  } else if (s < 0){
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(PWM, clamp255(-s));
  } else {
    // short brake
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(PWM, 0);
  }
}

void driveLR(int leftSpeed, int rightSpeed){
  digitalWrite(STBY, HIGH);
  driveSide(true,  leftSpeed);
  driveSide(false, rightSpeed);
}

void stopAll(){
  driveLR(0,0);
  digitalWrite(STBY, LOW); // low-power stop
}

// ---------- Speed levels (1..7,9). 8 is reserved (same as OK on your remote). ----------
uint8_t levelToPWM(uint8_t lvl){
  // map 1..9 → 60..255 roughly linearly
  if (lvl < 1) lvl = 1;
  if (lvl > 9) lvl = 9;
  return (uint8_t) map(lvl, 1, 9, 60, 255);
}

// ---------- State ----------
enum Dir { DIR_STOP, DIR_FWD, DIR_REV, DIR_LEFT, DIR_RIGHT };
Dir currentDir = DIR_STOP;
uint8_t speedLevel = 5; // default
bool paused = true;

// apply the current state to motors
void apply(){
  if (paused || currentDir == DIR_STOP){
    stopAll();
    return;
  }
  int pwm = levelToPWM(speedLevel);
  switch (currentDir){
    case DIR_FWD:   driveLR(+pwm, +pwm); break;
    case DIR_REV:   driveLR(-pwm, -pwm); break;
    case DIR_LEFT:  driveLR(-pwm, +pwm); break; // pivot left
    case DIR_RIGHT: driveLR(+pwm, -pwm); break; // pivot right
    default:        stopAll(); break;
  }
}

// ---------- IR layer ----------
bool readIR(uint8_t &cmd){
  if (!IrReceiver.decode()) return false;
  auto &d = IrReceiver.decodedIRData;
  bool ok = !(d.flags & IRDATA_FLAGS_IS_REPEAT) && d.protocol == NEC;
  if (ok) cmd = d.command;
  IrReceiver.resume();
  return ok;
}

int8_t cmdToDigit(uint8_t cmd){
  switch (cmd){
    case IR_1: return 1; case IR_2: return 2; case IR_3: return 3;
    case IR_4: return 4; case IR_5: return 5; case IR_6: return 6;
    case IR_7: return 7; case IR_9: return 9;
    // 8 is same as OK on your remote → handled below
    default: return -1;
  }
}

// ---------- Arduino ----------
void setup(){
  Serial.begin(115200);
  tb6612_init();
  IrReceiver.begin(IR_PIN);

  Serial.println(F("IR RC ready. D-pad = move, numbers set speed, OK/8 = pause/resume."));
  Serial.println(F("If directions are reversed on a side, set invertLeft/Right = true."));
  paused = true;
  apply();
}

void loop(){
  uint8_t c;
  if (!readIR(c)) return;

  // Direction keys
  if      (c == IR_UP)    { currentDir = DIR_FWD;  paused = false; }
  else if (c == IR_DOWN)  { currentDir = DIR_REV;  paused = false; }
  else if (c == IR_LEFT)  { currentDir = DIR_LEFT; paused = false; }
  else if (c == IR_RIGHT) { currentDir = DIR_RIGHT;paused = false; }
  // Pause / resume (OK or “8” on your remote share 0x1C)
  else if (c == IR_OK || c == IR_8) { paused = !paused; }
  // Speed presets (1..7,9). 8 collides with OK so we don’t use it as a level.
  else {
    int8_t d = cmdToDigit(c);
    if (d > 0){
      speedLevel = d;
    } else {
      // unknown key → ignore
    }
  }

  // Log and apply
  Serial.print(F("DIR="));
  switch (currentDir){
    case DIR_STOP:  Serial.print(F("STOP")); break;
    case DIR_FWD:   Serial.print(F("FWD"));  break;
    case DIR_REV:   Serial.print(F("REV"));  break;
    case DIR_LEFT:  Serial.print(F("LEFT")); break;
    case DIR_RIGHT: Serial.print(F("RIGHT"));break;
  }
  Serial.print(F("  LVL=")); Serial.print(speedLevel);
  Serial.print(F("  ")); Serial.println(paused ? F("[PAUSED]") : F("[RUN]"));

  apply();
}
