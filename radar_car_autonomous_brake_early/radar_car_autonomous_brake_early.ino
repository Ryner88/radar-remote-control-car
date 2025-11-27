
#include <Arduino.h>

/*** === ULTRASONIC PINS (shield header: 5V 13 12 GND) === ***/
// On your shield, the ultrasonic header is 5V, 13, 12, GND
#define UL_TRIG 13
#define UL_ECHO 12

/*** === MOTOR MAP & SWITCHES === ***/
// Choose TB6612 direction-pin map for your V4 shield:
#define MAP        'A'     // 'A' (AIN1=4,AIN2=7,BIN1=8,BIN2=9) or 'B' (swapped)
// Flip each side if forward/back is inverted:
#define FLIP_LEFT  false
#define FLIP_RIGHT false
// Swap which channel is left/right if A/D steering is wrong:
#define SWAP_SIDES 0       // 0 = normal, 1 = swap L<->R

// TB6612 pins common to V4
const int STBY = 3;
const int PWMA = 5;        // PWM A (left)
const int PWMB = 6;        // PWM B (right)

#if MAP=='A'
const int AIN1 = 4, AIN2 = 7;  // Left
const int BIN1 = 8, BIN2 = 9;  // Right
#elif MAP=='B'
const int AIN1 = 7, AIN2 = 4;  // Left (swapped)
const int BIN1 = 9, BIN2 = 8;  // Right (swapped)
#else
#error "MAP must be 'A' or 'B'"
#endif

/*** === TUNING === ***/
const int   MAX_PWM    = 220;   // top speed cap (0..255)
const float STEER_GAIN = 0.50;  // 0..1 steering strength

/*** === PARSER & FAILSAFE === ***/
// Incoming line: "T,S,U\n" from host (PC/phone)
static char buf[64];
static byte blen = 0;
unsigned long lastPktMs = 0;
const unsigned long FAILSAFE_MS = 600;

/*** === AUTONOMOUS DEMO === ***/
const unsigned long AUTONOMOUS_START_MS = 5000; // after last host packet
const unsigned long AUTO_STEP_MS        = 800;  // per phase duration

enum AutoState {
  AUTO_OFF = 0,
  AUTO_FORWARD,
  AUTO_BACKUP,
  AUTO_TURN
};

AutoState autoState = AUTO_OFF;
unsigned long autoStateStart = 0;

/*** === HELPERS === ***/
int clampi(int v, int lo, int hi){
  if(v < lo) return lo;
  if(v > hi) return hi;
  return v;
}

int absi(int v){
  return v < 0 ? -v : v;
}

int scale100to255(int v){
  long a = (long)v * MAX_PWM / 100L;
  if(a < -MAX_PWM) a = -MAX_PWM;
  if(a >  MAX_PWM) a =  MAX_PWM;
  return (int)a;
}

void motorDrive(int pwm, int in1, int in2, int cmd255){
  if(cmd255 == 0){
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwm, 0);
    return;
  }
  bool fwd = (cmd255 > 0);
  int  mag = absi(cmd255);
  digitalWrite(in1, fwd ? HIGH : LOW);
  digitalWrite(in2, fwd ? LOW  : HIGH);
  analogWrite(pwm, mag);
}

void driveLR_raw(int L255, int R255){
#if SWAP_SIDES
  motorDrive(PWMB, BIN1, BIN2, L255);
  motorDrive(PWMA, AIN1, AIN2, R255);
#else
  motorDrive(PWMA, AIN1, AIN2, L255);
  motorDrive(PWMB, BIN1, BIN2, R255);
#endif
}

void driveLR(int l100, int r100){
  if(FLIP_LEFT)  l100 = -l100;
  if(FLIP_RIGHT) r100 = -r100;
  int L = scale100to255(clampi(l100, -100, 100));
  int R = scale100to255(clampi(r100, -100, 100));
  digitalWrite(STBY, HIGH);
  driveLR_raw(L, R);
}

void stopAll(){
  digitalWrite(STBY, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

/*** === ULTRASONIC === ***/
int readUltrasonicCm(){
  // assumes pinModes set in setup()
  digitalWrite(UL_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(UL_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(UL_TRIG, LOW);

  unsigned long w = pulseIn(UL_ECHO, HIGH, 30000UL); // 30 ms (~5 m)
  if(!w) return -1;
  return (int)(w / 58UL); // ~cm
}

/*** === AUTONOMOUS BEHAVIOR === ***/
void runAutonomous(unsigned long now, int distanceCm){
  // If host is talking again, or not yet timed out, stay off
  if(now - lastPktMs < AUTONOMOUS_START_MS){
    autoState = AUTO_OFF;
    return;
  }

  if(autoState == AUTO_OFF){
    autoState = AUTO_FORWARD;
    autoStateStart = now;
  }

  switch(autoState){
    case AUTO_FORWARD:
      // go forward gently until close or time elapsed
      if(distanceCm > 0 && distanceCm < 35){
        stopAll();
        autoState = AUTO_BACKUP;
        autoStateStart = now;
      } else {
        driveLR(30, 30);
        if(now - autoStateStart > AUTO_STEP_MS){
          autoState = AUTO_TURN;
          autoStateStart = now;
        }
      }
      break;

    case AUTO_BACKUP:
      driveLR(-30, -30);
      if(now - autoStateStart > AUTO_STEP_MS){
        autoState = AUTO_TURN;
        autoStateStart = now;
      }
      break;

    case AUTO_TURN:
      // spin in place to pick a new direction
      driveLR(-30, 30);
      if(now - autoStateStart > AUTO_STEP_MS){
        autoState = AUTO_FORWARD;
        autoStateStart = now;
      }
      break;

    default:
      autoState = AUTO_OFF;
      break;
  }
}

void setup(){
  pinMode(STBY, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  pinMode(UL_TRIG, OUTPUT);
  pinMode(UL_ECHO, INPUT);

  stopAll();

  Serial.begin(115200);
  Serial.print(F("Ready. MAP="));   Serial.print((char)MAP);
  Serial.print(F(" FLIP_L="));      Serial.print(FLIP_LEFT);
  Serial.print(F(" FLIP_R="));      Serial.print(FLIP_RIGHT);
  Serial.print(F(" SWAP="));        Serial.print(SWAP_SIDES);
  Serial.print(F(" ULTRIG=D"));     Serial.print(UL_TRIG);
  Serial.print(F(" ECHO=D"));       Serial.println(UL_ECHO);

  lastPktMs = millis();
}

void loop(){
  static unsigned long lastPing = 0;
  static int distanceCm = -1;
  unsigned long now = millis();

  // periodic ultrasonic
  if(now - lastPing >= 60){
    lastPing = now;
    distanceCm = readUltrasonicCm();
  }

  // parse "T,S,U\n"
  while(Serial.available()){
    char c = Serial.read();
    if(c == '\n'){
      buf[blen] = '\0';

      char *p = buf;
      char *q;

      long tRaw = strtol(p, &q, 10);
      if(*q++ != ','){
        blen = 0;
        continue;
      }

      long sRaw = strtol(q, &q, 10);
      if(*q++ != ','){
        blen = 0;
        continue;
      }

      long uRaw = strtol(q, &q, 10);

      int  T = clampi((int)tRaw, -100, 100);
      int  S = clampi((int)sRaw, -100, 100);
      bool ULTRA = (uRaw != 0);

      // host is in charge again; reset autonomous
      autoState = AUTO_OFF;

      // softer steering
      S = (int)(S * STEER_GAIN);

      // obstacle gating (more conservative)
      const int STOP_CM = 5;   // full stop closer than ~30 cm
      const int SLOW_CM = 20;   // start slowing below ~80 cm

      if(ULTRA && T > 0){
        int d = distanceCm;

        // treat obviously bad readings as "too close" for safety
        if(d < 0 || d > 400){
          T = 0;
        } else if(d <= STOP_CM){
          T = 0;
        } else if(d < SLOW_CM){
          long num = (long)(d - STOP_CM) * T;
          long den = (long)(SLOW_CM - STOP_CM);
          T = (int)(num / den);
        }
      }

      int left  = T + S;
      int right = T - S;

      int m = absi(left);
      if(absi(right) > m) m = absi(right);
      if(m > 100){
        left  = left  * 100 / m;
        right = right * 100 / m;
      }

      driveLR(left, right);

      static unsigned long lastDbg = 0;
      if(now - lastDbg > 300){
        Serial.print(F("T="));   Serial.print(T);
        Serial.print(F(" S="));  Serial.print(S);
        Serial.print(F(" L/R="));Serial.print(left);
        Serial.print('/');
        Serial.print(right);
        Serial.print(F(" cm=")); Serial.println(distanceCm);
        lastDbg = now;
      }

      lastPktMs = now;
      blen = 0;
    } else if (blen < sizeof(buf) - 1){
      buf[blen++] = c;
    } else {
      blen = 0;
    }
  }

  // autonomous demo when PC is quiet
  runAutonomous(now, distanceCm);

  // failsafe only if both PC and autonomous are idle
  if(now - lastPktMs > FAILSAFE_MS && autoState == AUTO_OFF){
    stopAll();
  }
}
