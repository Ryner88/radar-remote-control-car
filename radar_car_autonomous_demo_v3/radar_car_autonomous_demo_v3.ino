/*
  radar_car_autonomous_demo_v3.ino

  CS 4250 — Radar Remote‑control Car (Autonomous “radar” demo)
  ------------------------------------------------------------
  Stand‑alone sketch: upload once over USB, then unplug the cable.
  Power the Elegoo Smart Car V4 from its battery pack and flip the
  car's power switch ON. The car will:
    • Drive forward at full speed when far from obstacles
    • Slow down in a “caution zone”
    • Brake and perform a simple reverse‑and‑turn maneuver when too close

  Notes:
  • Ultrasonic sensor is wired: VCC → 5V, TRIG → D13, ECHO → D12, GND → GND
  • Motor driver is the TB6612FNG on the Elegoo Smart Car V4 shield.
    Pin mappings below are taken from a known‑working V4 example. If your
    motors spin the wrong way or not at all, adjust the pin definitions
    to match your existing working sketch.
*/

// ------------------------- Motor driver pins -------------------------
// TB6612FNG on Elegoo Smart Car V4
const uint8_t PIN_Motor_STBY  = 3;  // Standby / enable
const uint8_t PIN_Motor_PWMA  = 5;  // PWM for left side motors
const uint8_t PIN_Motor_AIN_1 = 7;  // Direction for left side
const uint8_t PIN_Motor_PWMB  = 6;  // PWM for right side motors
const uint8_t PIN_Motor_BIN_1 = 8;  // Direction for right side

// ---------------------- Ultrasonic sensor pins -----------------------
// User wiring: 5V, 13, 12, GND on 4‑pin cable
const uint8_t ULTRASONIC_TRIG_PIN = 13;
const uint8_t ULTRASONIC_ECHO_PIN = 12;

// -------------------------- Tunable params ---------------------------

// Speed settings (0–255)
const uint8_t SPEED_FULL = 200;   // cruise speed when far from obstacles
const uint8_t SPEED_SLOW = 120;   // crawl speed in caution zone
const uint8_t SPEED_BACK = 150;   // speed while reversing / turning

// Distance thresholds (cm)
const int STOP_DISTANCE_CM = 25;  // brake at/below this distance (make this BIGGER to brake earlier)
const int SLOW_DISTANCE_CM = 45;  // start slowing down when closer than this

// Obstacle‑avoidance maneuver timings (ms)
const unsigned long REVERSE_TIME_MS = 400; // how long to reverse
const unsigned long TURN_TIME_MS    = 400; // how long to turn

// --------------------------- Motor helpers ---------------------------

void motorsStandby(bool enable)
{
  digitalWrite(PIN_Motor_STBY, enable ? HIGH : LOW);
}

// Drive straight forward at given speed
// Drive straight forward *toward the ultrasonic sensor*
void driveForward(uint8_t speed)
{
  motorsStandby(true);
  // Use the direction that previously was "backward"
  digitalWrite(PIN_Motor_AIN_1, LOW);
  digitalWrite(PIN_Motor_BIN_1, LOW);
  analogWrite(PIN_Motor_PWMA, speed);
  analogWrite(PIN_Motor_PWMB, speed);
}

// Drive straight backward (away from the sensor)
void driveBackward(uint8_t speed)
{
  motorsStandby(true);
  // Use the direction that previously was "forward"
  digitalWrite(PIN_Motor_AIN_1, HIGH);
  digitalWrite(PIN_Motor_BIN_1, HIGH);
  analogWrite(PIN_Motor_PWMA, speed);
  analogWrite(PIN_Motor_PWMB, speed);
}
// Pivot left (left side backward, right side forward)
void turnLeft(uint8_t speed)
{
  motorsStandby(true);
  digitalWrite(PIN_Motor_AIN_1, LOW);   // left backward
  digitalWrite(PIN_Motor_BIN_1, HIGH);  // right forward
  analogWrite(PIN_Motor_PWMA, speed);
  analogWrite(PIN_Motor_PWMB, speed);
}

// Pivot right (left side forward, right side backward)
void turnRight(uint8_t speed)
{
  motorsStandby(true);
  digitalWrite(PIN_Motor_AIN_1, HIGH);  // left forward
  digitalWrite(PIN_Motor_BIN_1, LOW);   // right backward
  analogWrite(PIN_Motor_PWMA, speed);
  analogWrite(PIN_Motor_PWMB, speed);
}

// Immediate stop / brake
void brake()
{
  analogWrite(PIN_Motor_PWMA, 0);
  analogWrite(PIN_Motor_PWMB, 0);
  motorsStandby(false);
}

// ------------------------ Ultrasonic helper -------------------------

long measureDistanceCm()
{
  // Trigger a single ultrasonic burst
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  // Echo pulse width in microseconds (timeout ~25 ms ≈ 4.3 m)
  long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 25000UL);

  if (duration == 0)
  {
    // No echo detected (too far or sensor error)
    return -1;
  }

  // HC‑SR04: distance (cm) ≈ duration / 58
  long distanceCm = duration / 58L;
  return distanceCm;
}

// ------------------- Obstacle avoidance behavior --------------------

void avoidObstacleOnce()
{
  // Stop, back up a bit, then turn and stop again
  brake();
  delay(200);

  driveBackward(SPEED_BACK);
  delay(REVERSE_TIME_MS);
  brake();
  delay(150);

  // Turn right by default; swap to turnLeft() if you prefer
  turnRight(SPEED_BACK);
  delay(TURN_TIME_MS);
  brake();
  delay(200);
}

// ------------------------------ Setup -------------------------------

void setup()
{
  // Motor pins
  pinMode(PIN_Motor_STBY, OUTPUT);
  pinMode(PIN_Motor_PWMA, OUTPUT);
  pinMode(PIN_Motor_PWMB, OUTPUT);
  pinMode(PIN_Motor_AIN_1, OUTPUT);
  pinMode(PIN_Motor_BIN_1, OUTPUT);

  // Ultrasonic pins
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  // Optional: serial debug (safe even when no USB is plugged in)
  Serial.begin(9600);
  Serial.println(F("Radar autonomous demo starting..."));

  brake();
  delay(500);
}

// ------------------------------- Loop -------------------------------

void loop()
{
  long distCm = measureDistanceCm();

  // Treat invalid / out‑of‑range readings as "very far"
  if (distCm < 0 || distCm > 200)
  {
    distCm = 200;
  }

  // Debug print (shows up only when USB is connected)
  Serial.print(F("Distance: "));
  Serial.print(distCm);
  Serial.println(F(" cm"));

  if (distCm <= STOP_DISTANCE_CM)
  {
    // Too close: full stop + avoidance sequence
    Serial.println(F("STATE: STOP + AVOID"));
    avoidObstacleOnce();
  }
  else if (distCm <= SLOW_DISTANCE_CM)
  {
    // Caution zone: creep forward
    Serial.println(F("STATE: SLOW"));
    driveForward(SPEED_SLOW);
  }
  else
  {
    // Clear: full speed ahead
    Serial.println(F("STATE: FAST"));
    driveForward(SPEED_FULL);
  }

  delay(60); // small loop delay to smooth movement and reduce noise
}
