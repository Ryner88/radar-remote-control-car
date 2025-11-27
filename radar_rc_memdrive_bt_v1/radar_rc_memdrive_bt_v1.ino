/*
  Radar RC Car - Wireless Manual Drive + Memory Demo
  --------------------------------------------------

  This sketch is for the Elegoo Smart Robot Car V4.0 (UNO + TB6612 motor driver).

  Features:
    - Manual drive over Serial / Bluetooth using W/A/S/D/X keys
    - Works whether Serial is USB (wired) or Bluetooth (wireless)
    - On 'M' (or 'm') it runs a simple memory benchmark and prints:

        MEMTEST,fast,ITER,FAST_BLOCK_SIZE,elapsed_microseconds
        MEMTEST,slow,ITER,SLOW_BLOCK_SIZE,elapsed_microseconds

      which the pc_drive_win_memdemo.py HUD parses and shows.

  HOW TO USE (HIGH LEVEL)
  -----------------------
  1. Upload this sketch to the Arduino UNO on your Smart Car.
     - Remove the Bluetooth module while uploading (so pins 0/1 are free).
     - Board: "Arduino Uno"
     - Port: COMx (whatever the Arduino shows up as).

  2. For WIRED control:
     - Leave the USB cable plugged in.
     - Turn the car power switch ON.
     - In Windows, run: python pc_drive_win_memdemo.py --port COMx

  3. For WIRELESS control via Bluetooth:
     - Plug the Bluetooth module back in (to the shield).
     - Power the car from its battery; you do NOT need the USB cable.
     - Pair the Bluetooth module with your PC (it will appear as a COM port).
     - Use that COM port in pc_drive_win_memdemo.py (and match the baud rate).

  SERIAL / BLUETOOTH COMMANDS
  ---------------------------
  Single characters sent over Serial:

    'W' or 'w'  -> drive forward
    'S' or 's'  -> drive backward
    'A' or 'a'  -> turn left (spin in place)
    'D' or 'd'  -> turn right (spin in place)
    'X' or 'x'  -> stop
    ' ' (space) -> stop
    'M' or 'm'  -> run memory hierarchy demo (MEMTEST fast/slow)

  You can map these keys in your Python driver however you like.

  MOTOR PINS (ELEGOO SMART CAR V4.0, TB6612 DRIVER)
  -------------------------------------------------
  This uses a confirmed working mapping for the V4.0 shield (TB6612FNG) from
  the Arduino community:
    - STBY:     D3   (enable motor driver)
    - PWMA:     D5   (speed A, PWM)
    - PWMB:     D6   (speed B, PWM)
    - AIN_1:    D7   (direction A: HIGH=one way, LOW=the other)
    - BIN_1:    D8   (direction B: HIGH=one way, LOW=the other)

  Forward/backward/turns are implemented using these lines with PWM on 5 and 6.
*/

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Motor configuration (Elegoo Smart Car V4.0, TB6612 driver)
// ---------------------------------------------------------------------------

#define PIN_Motor_STBY   3   // standby / enable

// Motor A (right side, for example)
#define PIN_Motor_PWMA   5   // PWM speed
#define PIN_Motor_AIN_1  7   // direction

// Motor B (left side)
#define PIN_Motor_PWMB   6   // PWM speed
#define PIN_Motor_BIN_1  8   // direction

// Default drive speed (0-255). Adjust as needed.
const uint8_t DRIVE_SPEED = 160;

// ---------------------------------------------------------------------------
// Memory demo configuration
// ---------------------------------------------------------------------------

// How many times we sweep over each block.
const uint16_t MEMTEST_ITERATIONS = 200;

// Sizes of the two memory blocks, in bytes.
const uint16_t FAST_BLOCK_SIZE = 64;
const uint16_t SLOW_BLOCK_SIZE = 256;

// Buffers in SRAM (64 + 256 bytes = 320 bytes).
uint8_t fastBuf[FAST_BLOCK_SIZE];
uint8_t slowBuf[SLOW_BLOCK_SIZE];

// Volatile sink so the compiler cannot optimize away the loops.
volatile uint16_t memtestSink = 0;

// ---------------------------------------------------------------------------
// Motor helpers
// ---------------------------------------------------------------------------

void motors_enable()
{
  digitalWrite(PIN_Motor_STBY, HIGH);
}

void motors_disable()
{
  digitalWrite(PIN_Motor_STBY, LOW);
}

void motors_stop()
{
  motors_enable(); // ensure driver is awake
  analogWrite(PIN_Motor_PWMA, 0);
  analogWrite(PIN_Motor_PWMB, 0);
}

void motors_forward(uint8_t speedA, uint8_t speedB)
{
  motors_enable();
  digitalWrite(PIN_Motor_AIN_1, HIGH);
  digitalWrite(PIN_Motor_BIN_1, HIGH);
  analogWrite(PIN_Motor_PWMA, speedA);
  analogWrite(PIN_Motor_PWMB, speedB);
}

void motors_backward(uint8_t speedA, uint8_t speedB)
{
  motors_enable();
  digitalWrite(PIN_Motor_AIN_1, LOW);
  digitalWrite(PIN_Motor_BIN_1, LOW);
  analogWrite(PIN_Motor_PWMA, speedA);
  analogWrite(PIN_Motor_PWMB, speedB);
}

// Spin in place: left backwards, right forwards
void motors_turn_left(uint8_t speedA, uint8_t speedB)
{
  motors_enable();
  // Right side forward
  digitalWrite(PIN_Motor_AIN_1, HIGH);
  // Left side backward
  digitalWrite(PIN_Motor_BIN_1, LOW);
  analogWrite(PIN_Motor_PWMA, speedA);
  analogWrite(PIN_Motor_PWMB, speedB);
}

// Spin in place: left forwards, right backwards
void motors_turn_right(uint8_t speedA, uint8_t speedB)
{
  motors_enable();
  // Right side backward
  digitalWrite(PIN_Motor_AIN_1, LOW);
  // Left side forward
  digitalWrite(PIN_Motor_BIN_1, HIGH);
  analogWrite(PIN_Motor_PWMA, speedA);
  analogWrite(PIN_Motor_PWMB, speedB);
}

// ---------------------------------------------------------------------------
// Memory test logic
// ---------------------------------------------------------------------------

void runMemTest()
{
  // --- FAST test ---------------------------------------------------------
  unsigned long t0 = micros();
  for (uint16_t iter = 0; iter < MEMTEST_ITERATIONS; iter++) {
    for (uint16_t i = 0; i < FAST_BLOCK_SIZE; i++) {
      memtestSink += fastBuf[i];
      fastBuf[i] ^= (uint8_t)(iter + i);  // tiny update so it's not a pure read
    }
  }
  unsigned long t1 = micros();
  unsigned long fastTime = t1 - t0;

  // --- SLOW test ---------------------------------------------------------
  t0 = micros();
  for (uint16_t iter = 0; iter < MEMTEST_ITERATIONS; iter++) {
    for (uint16_t i = 0; i < SLOW_BLOCK_SIZE; i++) {
      memtestSink += slowBuf[i];
      slowBuf[i] ^= (uint8_t)(iter + i * 3u);
    }
  }
  t1 = micros();
  unsigned long slowTime = t1 - t0;

  // --- Report results ----------------------------------------------------
  // Format:
  //   MEMTEST,fast,<iterations>,<block_bytes>,<total_us>
  //   MEMTEST,slow,<iterations>,<block_bytes>,<total_us>

  Serial.print(F("MEMTEST,fast,"));
  Serial.print(MEMTEST_ITERATIONS);
  Serial.print(F(","));
  Serial.print(FAST_BLOCK_SIZE);
  Serial.print(F(","));
  Serial.println(fastTime);

  Serial.print(F("MEMTEST,slow,"));
  Serial.print(MEMTEST_ITERATIONS);
  Serial.print(F(","));
  Serial.print(SLOW_BLOCK_SIZE);
  Serial.print(F(","));
  Serial.println(slowTime);

  Serial.println(F("MEMTEST done."));
}

// ---------------------------------------------------------------------------
// Serial command handling
// ---------------------------------------------------------------------------

void handleCommand(char c)
{
  switch (c) {
    case 'W':
    case 'w':
      motors_forward(DRIVE_SPEED, DRIVE_SPEED);
      Serial.println(F("CMD: forward"));
      break;

    case 'S':
    case 's':
      motors_backward(DRIVE_SPEED, DRIVE_SPEED);
      Serial.println(F("CMD: backward"));
      break;

    case 'A':
    case 'a':
      motors_turn_left(DRIVE_SPEED, DRIVE_SPEED);
      Serial.println(F("CMD: left"));
      break;

    case 'D':
    case 'd':
      motors_turn_right(DRIVE_SPEED, DRIVE_SPEED);
      Serial.println(F("CMD: right"));
      break;

    case 'X':
    case 'x':
    case ' ':
      motors_stop();
      Serial.println(F("CMD: stop"));
      break;

    case 'M':
    case 'm':
      Serial.println(F("CMD: memtest"));
      runMemTest();
      break;

    default:
      // Ignore everything else (including line endings).
      break;
  }
}

void pollSerial()
{
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    handleCommand(c);
  }
}

// ---------------------------------------------------------------------------
// Setup and loop
// ---------------------------------------------------------------------------

void setup()
{
  // IMPORTANT:
  // For wired USB control, make sure your Python script uses the same baud.
  // For Bluetooth control, the module must be configured to the same baud.
  //
  // If your Bluetooth module is fixed at 9600, change 115200 -> 9600
  // here AND in your Python driver (--baud 9600).
  Serial.begin(115200);

  // Motor pins
  pinMode(PIN_Motor_STBY, OUTPUT);
  pinMode(PIN_Motor_PWMA, OUTPUT);
  pinMode(PIN_Motor_PWMB, OUTPUT);
  pinMode(PIN_Motor_AIN_1, OUTPUT);
  pinMode(PIN_Motor_BIN_1, OUTPUT);

  motors_disable();
  motors_stop(); // ensures PWMs are 0, STBY gets re-enabled

  // Initialize memory buffers with some non-trivial data
  for (uint16_t i = 0; i < FAST_BLOCK_SIZE; i++) {
    fastBuf[i] = (uint8_t)i;
  }
  for (uint16_t i = 0; i < SLOW_BLOCK_SIZE; i++) {
    slowBuf[i] = (uint8_t)(i * 3u);
  }

  Serial.println(F("Radar RC Car wireless drive + MEMTEST ready."));
  Serial.println(F("Commands: W/A/S/D move, X stop, M memtest."));
}

void loop()
{
  // Non-blocking command handling so driving stays responsive.
  pollSerial();

  // Nothing else here for now; the car holds the last commanded motion.
  // You can add radar / obstacle avoidance or other logic below if needed.
}
