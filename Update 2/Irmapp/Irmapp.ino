// CS4250 — Radar Mapper (Elegoo V4 Shield)
// - Servo on S1 / P10  -> Arduino D10
// - Ultrasonic P9      -> TRIG=D13, ECHO=D12
// - IR receiver        -> D2 (INT0)
//
// Features:
// * 1 kHz Timer2 tick multi-rate scheduler
// * Sonar echo via PCINT (D12) with pulseIn fallback
// * Polar evidence grid (int8 log-odds) + per-angle "soundings" stats
// * ASCII polar map + CSV stats once per second
//
// Keep the car stationary while mapping.

#include <Arduino.h>
#include <IRremote.hpp>
#include <Servo.h>

// -------- Pins --------
#define IR_PIN      2      // IR receiver (INT0)
#define TRIG_PIN    13     // Ultrasonic TRIG (P9)
#define ECHO_PIN    12     // Ultrasonic ECHO (P9) -> PB4 / PCINT4
#define SERVO_PIN   10     // Servo S1 / P10 on Elegoo shield
#define PROBE_PIN   3      // optional timing probe (not required)

// -------- 1 kHz system tick (Timer2) --------
volatile uint32_t g_ticks = 0;
ISR(TIMER2_COMPA_vect){ g_ticks++; }
static void setup_tick_1khz(){
  cli();
  TCCR2A = 0; TCCR2B = 0; TCNT2 = 0;
  // 16MHz / 64 = 250kHz; OCR2A=249 -> 1000 Hz
  OCR2A  = 249;
  TCCR2A |= (1<<WGM21);   // CTC
  TCCR2B |= (1<<CS22);    // prescaler 64
  TIMSK2 |= (1<<OCIE2A);  // enable compare match A
  sei();
}

// -------- IR (optional; used for "reset" command) --------
static const uint8_t IR_Q_CAP = 8;
volatile uint32_t ir_q[IR_Q_CAP];
volatile uint8_t ir_h=0, ir_t=0;
static inline void ir_push(uint32_t c){ uint8_t n=(ir_h+1)%IR_Q_CAP; if(n!=ir_t){ ir_q[ir_h]=c; ir_h=n; } }
static inline bool ir_pop(uint32_t &c){ if(ir_t==ir_h) return false; c=ir_q[ir_t]; ir_t=(ir_t+1)%IR_Q_CAP; return true; }

// -------- Sonar: PCINT timestamps + fallback --------
volatile uint32_t echo_start_us=0, echo_width_us=0;
volatile bool echo_ready=false;

ISR(PCINT0_vect){ // Port B (D8..D13)
  bool level = (PINB & _BV(PB4));   // PB4 == D12 (ECHO)
  uint32_t now = micros();
  if(level){ echo_start_us = now; }
  else { echo_width_us = (now>=echo_start_us) ? (now - echo_start_us) : 0; echo_ready = true; }
}

static inline void setup_echo_pcint(){
  pinMode(ECHO_PIN, INPUT);
  PCICR  |= _BV(PCIE0);           // enable PCINT for port B
  PCMSK0 |= _BV(PCINT4);          // PB4 (D12)
}

static inline void sonar_trigger(){
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
}

// -------- Servo --------
Servo pan;

// -------- Polar grid + stats --------
#define ANG_MIN_DEG   30
#define ANG_MAX_DEG   150
#define ANG_STEP_DEG  5
#define N_ANG (((ANG_MAX_DEG-ANG_MIN_DEG)/ANG_STEP_DEG)+1)   // 25

#define MAX_RANGE_CM  200
#define RBIN_CM       10
#define N_RNG ((MAX_RANGE_CM/RBIN_CM)+1)                     // 21

// Evidence grid: ~525 bytes
int8_t  grid_lo[N_ANG][N_RNG];       // log-odds in [-64..+63]

// Per-angle stats
uint16_t ang_soundings[N_ANG];
uint16_t ang_sum_cm[N_ANG];
uint16_t ang_min_cm[N_ANG];

static inline uint8_t aidx(uint8_t deg){
  if(deg<ANG_MIN_DEG)deg=ANG_MIN_DEG; if(deg>ANG_MAX_DEG)deg=ANG_MAX_DEG;
  return (deg-ANG_MIN_DEG)/ANG_STEP_DEG;
}
static inline uint8_t ridx(int cm){
  if(cm<0)cm=0; if(cm>MAX_RANGE_CM)cm=MAX_RANGE_CM; return cm/RBIN_CM;
}

static void grid_init(){
  memset(grid_lo, 0, sizeof(grid_lo));
  memset(ang_soundings, 0, sizeof(ang_soundings));
  memset(ang_sum_cm,   0, sizeof(ang_sum_cm));
  for(uint8_t i=0;i<N_ANG;i++) ang_min_cm[i]=0xFFFF;
}

// Log-odds update along ray
static void grid_update(uint8_t deg, int dcm){
  if(dcm<=0) return;
  uint8_t ai = aidx(deg);
  uint8_t hb = ridx(dcm);

  // stats
  ang_soundings[ai]++;
  ang_sum_cm[ai] += (uint16_t)dcm;
  if(dcm < ang_min_cm[ai]) ang_min_cm[ai] = dcm;

  // free cells up to the hit
  for(uint8_t r=0; r<hb && r<N_RNG; r++){
    int16_t v = grid_lo[ai][r] - 1; if(v < -64) v = -64; grid_lo[ai][r] = (int8_t)v;
  }
  // occupied at the hit
  if(hb < N_RNG){
    int16_t v = grid_lo[ai][hb] + 3; if(v > 63)
