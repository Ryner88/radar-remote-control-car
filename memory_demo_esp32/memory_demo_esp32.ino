// memory_demo_esp32.ino  (Uno- and ESP32-friendly version)
//
// Memory hierarchy microbenchmark for Arduino / ESP32
//
// This sketch runs two versions of the same computation:
//   - A "fast" test on a small array
//   - A "slow" test on a larger array
//
// Results are printed over Serial as lines like:
//   MEMTEST,fast,<iterations>,<length>,<total_us>
//   MEMTEST,slow,<iterations>,<length>,<total_us>
//
// The Python HUD (radar_hud.py) can listen for these lines and
// display a simple bar chart comparing fast vs. slow.
//
// On ATmega328P (Arduino Uno / Elegoo Smart Car):
//   - We keep the arrays small enough to fit in 2 KB of SRAM.
// On ESP32:
//   - The same code works; the arrays are still small compared to RAM.
//
// To run:
//   1. Select your board & port in the Arduino IDE.
//   2. Upload this sketch.
//   3. Start radar_hud.py pointing at the same serial port.
//   4. Watch the "Memory Microbenchmark" panel update.

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

// Small array: fits comfortably in RAM
static const size_t FAST_LEN  = 64;

// Larger array: still fits in Uno SRAM, but creates more work per pass
static const size_t SLOW_LEN  = 256;

// Both arrays use 32-bit integers.
// Total RAM used by arrays = (FAST_LEN + SLOW_LEN) * 4 bytes
//   = (64 + 256) * 4 = 1280 bytes  (safe for Uno's 2 KB SRAM)
static uint32_t fast_data[FAST_LEN];
static uint32_t slow_data[SLOW_LEN];

// Number of times we repeat the inner loop when timing.
static const uint32_t FAST_ITERS = 200;
static const uint32_t SLOW_ITERS = 200;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// Fill arrays with some deterministic values.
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

// Run a simple arithmetic loop over an array and time it.
uint32_t run_test(const char *label,
                  volatile uint32_t *buf,
                  size_t length,
                  uint32_t iterations) {
  uint32_t start = micros();
  uint32_t acc = 0;

  for (uint32_t it = 0; it < iterations; ++it) {
    for (size_t i = 0; i < length; ++i) {
      // Basic arithmetic to keep the compiler from optimizing everything away.
      uint32_t v = buf[i];
      acc += (v * 3u) + 1u;
      acc ^= (acc << 1);
      // Small barrier hint to the compiler.
      asm volatile("" ::: "memory");
    }
  }

  uint32_t elapsed = micros() - start;

  // Emit a single CSV-style line for the HUD to parse.
  print_memtest_line(label, iterations, length, elapsed);

  // Return accumulated value so caller can optionally use it.
  return acc;
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // Wait for serial to attach (useful on some boards)
  }

  delay(1000);
  Serial.println();
  Serial.println(F("=== Memory Hierarchy Microbenchmark (fast vs. slow arrays) ==="));
  Serial.print(F("FAST_LEN="));
  Serial.print(FAST_LEN);
  Serial.print(F(", SLOW_LEN="));
  Serial.println(SLOW_LEN);
  Serial.println(F("Will periodically run FAST and SLOW tests and print MEMTEST lines."));

  init_arrays();
}

void loop() {
  static uint32_t run_count = 0;
  ++run_count;

  // Interleave fast and slow tests.
  uint32_t acc_fast = run_test("fast", fast_data, FAST_LEN, FAST_ITERS);
  delay(200);
  uint32_t acc_slow = run_test("slow", slow_data, SLOW_LEN, SLOW_ITERS);

  // Optional: print accumulators occasionally to show they change.
  if ((run_count % 10) == 0) {
    Serial.print(F("INFO,acc_fast="));
    Serial.print(acc_fast);
    Serial.print(F(",acc_slow="));
    Serial.println(acc_slow);
  }

  // Wait a bit before the next cycle so the HUD has time to update.
  delay(1000);
}
