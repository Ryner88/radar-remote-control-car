#include <Arduino.h>
#include <Servo.h>

// ----------------------------- Radar configuration --------------------------

// Servo + ultrasonic pins
const uint8_t SERVO_PIN = 10;
const uint8_t TRIG_PIN  = 13;
const uint8_t ECHO_PIN  = 12;

// Sweep parameters
const int SERVO_MIN_ANGLE = 20;    // degrees
const int SERVO_MAX_ANGLE = 160;   // degrees
const int SERVO_STEP      = 2;     // degrees per step

const unsigned long SCAN_INTERVAL_MS = 40;   // time between angle updates
const unsigned long SERVO_SETTLE_MS  = 15;   // small pause after moving servo

// -------------------------- Memory demo configuration ----------------------

// Small array: fits comfortably in Uno RAM
static const size_t FAST_LEN  = 64;

// Larger array: still safe for Uno, but more work per pass
static const size_t SLOW_LEN  = 256;

// Arrays: (FAST_LEN + SLOW_LEN) * 4 bytes = 1280 bytes
static uint32_t fast_data[FAST_LEN];
static uint32_t slow_data[SLOW_LEN];

// Number of times we repeat the inner loop when timing.
static const uint32_t FAST_ITERS = 200;
static const uint32_t SLOW_ITERS = 200;

// How often to run the memory microbenchmark (milliseconds)
const unsigned long MEMTEST_PERIOD_MS = 5000;

// ----------------------------- Globals -------------------------------------

Servo radarServo;

int currentAngle = SERVO_MIN_ANGLE;
bool sweepForward = true;

unsigned long lastScanMs    = 0;
unsigned long lastMemTestMs = 0;

// ----------------------------- Ultrasonic helpers --------------------------

long measureEchoMicros() {
  // Send a 10µs trigger pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Listen for echo; timeout at 30 ms (~5 m distance)
  long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);
  return duration; // microseconds, or 0 on timeout
}

int measureDistanceCm() {
  long duration = measureEchoMicros();
  if (duration <= 0) {
    return -1; // no echo / timeout
  }
  long cm = duration / 58L; // HC-SR04 approximate conversion
  if (cm > 400) {
    return -1; // out of useful range
  }
  return (int)cm;
}

void sendRadarLine(int angleDeg, int distanceCm) {
  // Format: RADAR,<angle_deg>,<distance_cm>,SCAN,<flags>
  Serial.print(F("RADAR,"));
  Serial.print(angleDeg);
  Serial.print(',');
  Serial.print(distanceCm);

  Serial.print(F(",SCAN,"));

  if (distanceCm < 0) {
    Serial.println(F("NO_ECHO"));
  } else if (distanceCm < 20) {
    Serial.println(F("NEAR"));
  } else if (distanceCm < 40) {
    Serial.println(F("MID"));
  } else {
    Serial.println(F("FAR"));
  }
}

// ---------------------------- Memory demo helpers --------------------------

void init_arrays() {
  for (size_t i = 0; i < FAST_LEN; ++i) {
    fast_data[i] = (i * 13u) ^ 0xA5u;
  }
  for (size_t i = 0; i < SLOW_LEN; ++i) {
    slow_data[i] = (i * 7u) ^ 0x5Au;
  }
}

void print_memtest_line(const char *label,
                        uint32_t iterations,
                        uint32_t length,
                        uint32_t total_us) {
  Serial.print(F("MEMTEST,"));
  Serial.print(label);
  Serial.print(',');
  Serial.print(iterations);
  Serial.print(',');
  Serial.print(length);
  Serial.print(',');
  Serial.println(total_us);
}

uint32_t run_memtest(const char *label,
                     volatile uint32_t *buf,
                     size_t length,
                     uint32_t iterations) {
  uint32_t start = micros();
  uint32_t acc = 0;

  for (uint32_t it = 0; it < iterations; ++it) {
    for (size_t i = 0; i < length; ++i) {
      uint32_t v = buf[i];
      acc += (v * 3u) + 1u;
      acc ^= (acc << 1);
      asm volatile("" ::: "memory");
    }
  }

  uint32_t elapsed = micros() - start;
  print_memtest_line(label, iterations, length, elapsed);
  return acc;
}

void maybe_run_memtests(unsigned long nowMs) {
  if (nowMs - lastMemTestMs < MEMTEST_PERIOD_MS) {
    return;
  }
  lastMemTestMs = nowMs;

  uint32_t acc_fast = run_memtest("fast", fast_data, FAST_LEN, FAST_ITERS);
  delay(200);
  uint32_t acc_slow = run_memtest("slow", slow_data, SLOW_LEN, SLOW_ITERS);

  // Optional INFO line (HUD will just ignore this tag).
  Serial.print(F("INFO,acc_fast="));
  Serial.print(acc_fast);
  Serial.print(F(",acc_slow="));
  Serial.println(acc_slow);
}

// ----------------------------- Arduino entry points ------------------------

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // wait for serial on some boards
  }

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  radarServo.attach(SERVO_PIN);
  radarServo.write(currentAngle);
  delay(500);

  init_arrays();

  Serial.println();
  Serial.println(F("=== Radar + Memory Demo (Uno) ==="));
  Serial.print(F("FAST_LEN="));
  Serial.print(FAST_LEN);
  Serial.print(F(", SLOW_LEN="));
  Serial.println(SLOW_LEN);
  Serial.println(F("Streaming RADAR + MEMTEST lines for HUD..."));
}

void loop() {
  unsigned long now = millis();

  // 1) Radar sweep: periodically move servo, measure distance, send RADAR line.
  if (now - lastScanMs >= SCAN_INTERVAL_MS) {
    lastScanMs = now;

    radarServo.write(currentAngle);
    delay(SERVO_SETTLE_MS); // small pause so sensor points in the right direction

    int distanceCm = measureDistanceCm();
    sendRadarLine(currentAngle, distanceCm);

    if (sweepForward) {
      currentAngle += SERVO_STEP;
      if (currentAngle >= SERVO_MAX_ANGLE) {
        currentAngle = SERVO_MAX_ANGLE;
        sweepForward = false;
      }
    } else {
      currentAngle -= SERVO_STEP;
      if (currentAngle <= SERVO_MIN_ANGLE) {
        currentAngle = SERVO_MIN_ANGLE;
        sweepForward = true;
      }
    }
  }

  // 2) Periodically run memory microbenchmark.
  maybe_run_memtests(now);
}
