/*
  Radar RC Car - Memory Hierarchy Demo Firmware
  ---------------------------------------------

  This sketch listens on the serial port at 115200 baud.

  When it receives the character 'M' (or 'm') from the PC, it runs a simple
  "memory hierarchy" style benchmark with two different block sizes:

    - FAST: small block (64 bytes)
    - SLOW: larger block (256 bytes)

  For each test, it:
    * Loops over the block many times
    * Touches each byte and does a small XOR update
    * Measures total elapsed time with micros()

  At the end it prints two lines in this exact format:

    MEMTEST,fast,ITER,FAST_BLOCK_SIZE,elapsed_microseconds
    MEMTEST,slow,ITER,SLOW_BLOCK_SIZE,elapsed_microseconds

  Example:

    MEMTEST,fast,200,64,65292
    MEMTEST,slow,200,256,260852

  These lines are parsed by pc_drive_win_memdemo.py and displayed
  on the HUD as a "fast vs slow memory" demo.

  Safe to use with the Elegoo Smart Car V4:
  - It does NOT drive the motors or servo.
  - It only uses the CPU and RAM and talks over Serial.
*/

#include <Arduino.h>

// --- Tunables -------------------------------------------------------------

// How many times we sweep over each block.
// 200 gives a nice visible time difference without taking too long.
const uint16_t MEMTEST_ITERATIONS = 200;

// Sizes of the two memory blocks, in bytes.
const uint16_t FAST_BLOCK_SIZE = 64;
const uint16_t SLOW_BLOCK_SIZE = 256;

// --- Buffers & bookkeeping -----------------------------------------------

// These live in SRAM. Total = 64 + 256 = 320 bytes (well under 2KB on an Uno).
uint8_t fastBuf[FAST_BLOCK_SIZE];
uint8_t slowBuf[SLOW_BLOCK_SIZE];

// Volatile sink so the compiler cannot optimize away the loops.
volatile uint16_t memtestSink = 0;

// --- Setup & loop --------------------------------------------------------

void setup() {
  Serial.begin(115200);

  // On boards with native USB (e.g., Leonardo) this waits for the port;
  // on an Uno it returns immediately.
  while (!Serial) {
    ; // wait for serial port to connect. Needed for native USB only
  }

  Serial.println(F("Radar RC Car MEMTEST firmware ready."));
  Serial.println(F("Send 'M' over serial to run fast/slow memory demo."));

  // Initialize buffers with some non-trivial data
  for (uint16_t i = 0; i < FAST_BLOCK_SIZE; i++) {
    fastBuf[i] = (uint8_t)i;
  }
  for (uint16_t i = 0; i < SLOW_BLOCK_SIZE; i++) {
    slowBuf[i] = (uint8_t)(i * 3u);
  }
}

void loop() {
  // Simple command handler: if we see 'M' or 'm', run the benchmark.
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'M' || c == 'm') {
      runMemTest();
    }
    // You can add more commands here later (e.g., drive controls).
  }

  // No other work needed; this sketch is dedicated to the MEMTEST demo.
}

// --- Memory test logic ---------------------------------------------------

void runMemTest() {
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
