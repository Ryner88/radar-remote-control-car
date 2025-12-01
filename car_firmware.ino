#include <Arduino.h>
#include "hardware/motor.h"
#include "hardware/servo_scan.h"
#include "hardware/ultrasonic.h"

// Explicit forward declarations ensure Arduino's prototype generation and any
// external include paths still resolve the helper functions even when the
// sketch folder is relocated or copied without the full project tree.
extern void servo_set_angle(int angle);
extern int servo_get_angle();

// NOTE: This file is mirrored at car_firmware/car_firmware.ino; keep edits in
// sync to avoid diverging Arduino builds.
//
// Packet format: <t,mode,angle,distance,cmd>
// This sketch coordinates radar scanning with assisted braking and a simple
// autonomous avoidance mode. It assumes the motor/servo/ultrasonic helpers
// provided in the hardware directory.

enum DriveMode {
  MODE_MANUAL = 0,
  MODE_ASSISTED = 1,
  MODE_AUTONOMOUS = 2
};

enum BrakeState {
  BRAKE_CLEAR = 0,
  BRAKE_SLOW = 1,
  BRAKE_STOP = 2
};

static DriveMode currentMode = MODE_ASSISTED;
static BrakeState brakeState = BRAKE_CLEAR;

const int SERVO_MIN_ANGLE = 15;
const int SERVO_MAX_ANGLE = 165;
const int DEFAULT_STEP_SIZE = 7;  // constrained to 5–10
const unsigned long SWEEP_INTERVAL_MS = 60;  // non-blocking interval between steps

// Basic two-mic sound localization (e.g., elevator ding, door chime, stairwell
// echoes). The analog pins can be adjusted to match the microphone breakout
// wiring. A coarse difference detector with hysteresis determines whether sound
// energy is stronger on the left or right and biases navigation accordingly.
const int SOUND_LEFT_PIN = A0;
const int SOUND_RIGHT_PIN = A1;
const int SOUND_DIFF_TRIGGER = 120;
const int SOUND_DIFF_HYSTERESIS = 60;
const unsigned long SOUND_SAMPLE_INTERVAL_MS = 40;
const int SOUND_MIN_LEVEL = 80;
const int SOUND_CONSISTENT_SAMPLES = 3;

const int WARN_DISTANCE_CM = 40;
const int STOP_DISTANCE_CM = 20;
const int RESUME_FROM_STOP_CM = 30;  // hysteresis release for STOP
const int CLEAR_FOR_NORMAL_CM = 55;  // hysteresis release for SLOW

static int sweepDirection = 1;
static int stepSize = DEFAULT_STEP_SIZE;
static unsigned long lastSweepMs = 0;
static unsigned long lastPacketMs = 0;
static int lastAngle = 90;
static int lastDistance = -1;
static int frontDistance = -1;
static unsigned long lastFrontUpdateMs = 0;
const unsigned long FRONT_SAMPLE_MAX_AGE_MS = 350;
static int soundDirection = 0;  // -1 left, 0 none, 1 right
static int soundLeftLevel = 0;
static int soundRightLevel = 0;
static unsigned long lastSoundSampleMs = 0;
static int soundStreak = 0;
static bool soundNudgeActive = false;
static unsigned long soundNudgeEndMs = 0;
static int leftClearDistance = 0;
static int rightClearDistance = 0;
static bool preferLeft = true;
static bool avoidingObstacle = false;
static bool avoidanceTurnLeft = true;
static int bestOpenAngle = 90;
static int bestOpenDistance = 0;
static unsigned long lastBestResetMs = 0;
static unsigned long avoidanceStartMs = 0;
static unsigned long lastSoundGuideMs = 0;

// Micro-architectural twist: a tiny 2-bit saturating predictor that acts like a
// branch predictor for choosing which way to steer when an obstacle appears.
// A "taken" prediction maps to turning left, while "not taken" maps to
// turning right. Successful turns train the predictor toward the winning side.
struct TwoBitPredictor {
  uint8_t counter = 2;  // weakly taken by default

  bool predictLeft() const { return counter >= 2; }

  void recordOutcome(bool turnedLeftWasBetter) {
    if (turnedLeftWasBetter && counter < 3) {
      counter++;
    } else if (!turnedLeftWasBetter && counter > 0) {
      counter--;
    }
  }
};

static TwoBitPredictor turnPredictor;

// Second architecture twist: a 2-bit gshare-style predictor that fuses a
// 2-bit history of recent sound directions with the current sound cue to pick
// a turn bias. This mimics a history-indexed branch predictor and helps the car
// “learn” which direction (toward/away from sound) typically leads to clearer
// paths near elevators or doorways.
struct GShareSoundPredictor {
  uint8_t history = 0;
  uint8_t table[4] = {2, 2, 2, 2};  // weakly taken/not-taken entries

  bool predictLeft(bool soundLeft) const {
    uint8_t idx = (history ^ (soundLeft ? 1 : 0)) & 0x3;
    return table[idx] >= 2;
  }

  void recordOutcome(bool soundLeft, bool wentLeft, bool success) {
    uint8_t idx = (history ^ (soundLeft ? 1 : 0)) & 0x3;
    if (success) {
      if (wentLeft && table[idx] < 3) table[idx]++;
      if (!wentLeft && table[idx] > 0) table[idx]--;
    } else {
      if (wentLeft && table[idx] > 0) table[idx]--;
      if (!wentLeft && table[idx] < 3) table[idx]++;
    }
    history = ((history << 1) | (soundLeft ? 1 : 0)) & 0x3;
  }
};

static GShareSoundPredictor soundPredictor;

enum AutoPhase {
  AUTO_CRUISE = 0,
  AUTO_AVOID_TURN = 1,
  AUTO_CLEAR_CHECK = 2,
};

static AutoPhase autoPhase = AUTO_CRUISE;

int detectSoundDirection(unsigned long now) {
  if (now - lastSoundSampleMs < SOUND_SAMPLE_INTERVAL_MS) {
    return soundDirection;
  }
  lastSoundSampleMs = now;

  int leftRaw = analogRead(SOUND_LEFT_PIN);
  int rightRaw = analogRead(SOUND_RIGHT_PIN);

  // Simple exponential smoothing to dampen spikes.
  soundLeftLevel = (soundLeftLevel * 3 + leftRaw) / 4;
  soundRightLevel = (soundRightLevel * 3 + rightRaw) / 4;

  int diff = soundLeftLevel - soundRightLevel;
  int magnitude = abs(diff);

  // Require both a meaningful energy level and a consistent streak to avoid
  // false cues that would cause continuous turning at startup.
  if (magnitude > SOUND_DIFF_TRIGGER && (soundLeftLevel > SOUND_MIN_LEVEL || soundRightLevel > SOUND_MIN_LEVEL)) {
    soundStreak = min(soundStreak + 1, SOUND_CONSISTENT_SAMPLES + 1);
    if (soundStreak >= SOUND_CONSISTENT_SAMPLES) {
      soundDirection = diff > 0 ? -1 : 1;  // negative diff means right is louder
    }
  } else if (magnitude < SOUND_DIFF_TRIGGER - SOUND_DIFF_HYSTERESIS) {
    soundStreak = max(soundStreak - 1, 0);
    if (soundStreak == 0) {
      soundDirection = 0;
    }
  }

  return soundDirection;
}

void updateClearPreference(int angle, int distance) {
  if (distance < 0) {
    return;
  }

  if (angle <= SERVO_MIN_ANGLE + 5) {
    leftClearDistance = distance;
  } else if (angle >= SERVO_MAX_ANGLE - 5) {
    rightClearDistance = distance;
  }

  if (leftClearDistance > rightClearDistance + 3) {
    preferLeft = true;
    turnPredictor.recordOutcome(true);
  } else if (rightClearDistance > leftClearDistance + 3) {
    preferLeft = false;
    turnPredictor.recordOutcome(false);
  }
}

void updateBestOpenPath(unsigned long now, int angle, int distance) {
  if (distance < WARN_DISTANCE_CM) {
    return;
  }

  if (now - lastBestResetMs > 1000) {
    bestOpenDistance = 0;
    lastBestResetMs = now;
  }

  if (distance > bestOpenDistance) {
    bestOpenDistance = distance;
    bestOpenAngle = angle;
  }
}

String modeToText(DriveMode mode) {
  switch (mode) {
    case MODE_MANUAL:
      return "MANUAL";
    case MODE_ASSISTED:
      return "ASSISTED";
    case MODE_AUTONOMOUS:
      return "AUTONOMOUS";
    default:
      return "UNKNOWN";
  }
}

void sendPacket(unsigned long timestamp, int angle, int distance, const String &cmd) {
  Serial.print("<");
  Serial.print(timestamp);
  Serial.print(",");
  Serial.print(modeToText(currentMode));
  Serial.print(",");
  Serial.print(angle);
  Serial.print(",");
  Serial.print(distance);
  Serial.print(",");
  Serial.print(cmd);
  Serial.println(">");
  lastPacketMs = timestamp;
}

void processSerialCommands() {
  while (Serial.available() > 0) {
    char incoming = toupper(Serial.read());
    if (incoming == 'M') {
      currentMode = MODE_MANUAL;
    } else if (incoming == 'A') {
      currentMode = MODE_ASSISTED;
    } else if (incoming == 'U') {
      currentMode = MODE_AUTONOMOUS;
    }
  }
}

BrakeState evaluateBrakeState(int distance) {
  if (distance < 0) {
    brakeState = BRAKE_CLEAR;  // invalid or stale reading, default to clear so the car can roll
    return brakeState;
  }

  switch (brakeState) {
    case BRAKE_STOP:
      if (distance > RESUME_FROM_STOP_CM) {
        brakeState = BRAKE_SLOW;
      }
      break;
    case BRAKE_SLOW:
      if (distance < STOP_DISTANCE_CM) {
        brakeState = BRAKE_STOP;
      } else if (distance > CLEAR_FOR_NORMAL_CM) {
        brakeState = BRAKE_CLEAR;
      }
      break;
    case BRAKE_CLEAR:
    default:
      if (distance < STOP_DISTANCE_CM) {
        brakeState = BRAKE_STOP;
      } else if (distance < WARN_DISTANCE_CM) {
        brakeState = BRAKE_SLOW;
      }
      break;
  }
  return brakeState;
}

String applyAssistedBraking(int distance) {
  BrakeState state = evaluateBrakeState(distance);
  switch (state) {
    case BRAKE_STOP:
      motor_stop();
      return "STOP";
    case BRAKE_SLOW:
      motor_slow();
      return "SLOW";
    case BRAKE_CLEAR:
    default:
      motor_forward();
      return "GO";
  }
}

String autonomousControl(int distance, int angle) {
  unsigned long now = millis();
  // Treat the forward-facing distance as the primary reference for decisions.
  int forwardCm = distance >= 0 ? distance : 999;
  bool hasSoundCue = soundDirection != 0;
  bool soundLeft = soundDirection < 0;
  bool predictedLeft = turnPredictor.predictLeft();
  bool soundPredLeft = hasSoundCue ? soundPredictor.predictLeft(soundLeft) : predictedLeft;

  // Gentle sound-guided homing in cruise, even without obstacles, to steer
  // toward elevator/door chimes while continuing to scan. The nudge is
  // time-bounded so ambient noise cannot cause endless spinning.
  if (autoPhase == AUTO_CRUISE && hasSoundCue && forwardCm > WARN_DISTANCE_CM) {
    avoidanceTurnLeft = soundPredLeft;
    preferLeft = avoidanceTurnLeft;
    if (!soundNudgeActive && (now - lastSoundGuideMs) > 400) {
      soundNudgeActive = true;
      soundNudgeEndMs = now + 180;
      lastSoundGuideMs = now;
    }
  }
  if (soundNudgeActive) {
    if (now < soundNudgeEndMs) {
      if (avoidanceTurnLeft) {
        motor_turn_left();
        return "SOUND_L";
      }
      motor_turn_right();
      return "SOUND_R";
    }
    soundNudgeActive = false;
  }

  if (autoPhase == AUTO_CRUISE && distance >= 0 && forwardCm < WARN_DISTANCE_CM) {
    autoPhase = AUTO_AVOID_TURN;
    avoidanceStartMs = now;
    avoidingObstacle = true;
    // Use the best open angle from the current sweep to select a turn direction.
    if (bestOpenAngle < 85) {
      avoidanceTurnLeft = true;
    } else if (bestOpenAngle > 95) {
      avoidanceTurnLeft = false;
    } else if (bestOpenDistance > CLEAR_FOR_NORMAL_CM) {
      avoidanceTurnLeft = bestOpenAngle <= 90;
    } else if (hasSoundCue) {
      avoidanceTurnLeft = soundPredLeft;
    } else {
      avoidanceTurnLeft = preferLeft ? true : predictedLeft;
    }
  }

  if (autoPhase == AUTO_AVOID_TURN) {
    String turnCmd = avoidanceTurnLeft ? "TURN_L" : "TURN_R";
    if (avoidanceTurnLeft) {
      motor_turn_left();
    } else {
      motor_turn_right();
    }

    // Once we have turned for a moment and the forward view is clear, move to
    // a slow-check phase to mimic cautious self-driving behavior.
    if ((now - avoidanceStartMs) > 350 && forwardCm > CLEAR_FOR_NORMAL_CM) {
      autoPhase = AUTO_CLEAR_CHECK;
      avoidanceStartMs = now;
    }
    return turnCmd;
  }

  if (autoPhase == AUTO_CLEAR_CHECK) {
    motor_slow();
    if (forwardCm > CLEAR_FOR_NORMAL_CM) {
      autoPhase = AUTO_CRUISE;
      avoidingObstacle = false;
      motor_forward();
      turnPredictor.recordOutcome(avoidanceTurnLeft);
      soundPredictor.recordOutcome(soundLeft, avoidanceTurnLeft, true);
      return "GO";
    }

    // Still blocked—continue turning toward the chosen side.
    if (now - avoidanceStartMs > 600) {
      // Treat this as a branch mispredict and flip the turn direction after a
      // short "pipeline flush" delay.
      turnPredictor.recordOutcome(!avoidanceTurnLeft);
      soundPredictor.recordOutcome(soundLeft, avoidanceTurnLeft, false);
      avoidanceTurnLeft = !avoidanceTurnLeft;
      avoidanceStartMs = now;
    }

    if (avoidanceTurnLeft) {
      motor_turn_left();
      return "TURN_L";
    }
    motor_turn_right();
    return "TURN_R";
  }

  motor_forward();
  avoidingObstacle = false;
  return "GO";
}

void updateServoSweep(unsigned long now) {
  if (now - lastSweepMs < SWEEP_INTERVAL_MS) {
    return;
  }
  lastSweepMs = now;

  stepSize = constrain(stepSize, 5, 10);
  int nextAngle = lastAngle + sweepDirection * stepSize;
  if (nextAngle > SERVO_MAX_ANGLE) {
    nextAngle = SERVO_MAX_ANGLE;
    sweepDirection = -1;
  } else if (nextAngle < SERVO_MIN_ANGLE) {
    nextAngle = SERVO_MIN_ANGLE;
    sweepDirection = 1;
  }

  servo_set_angle(nextAngle);
  lastAngle = nextAngle;
  lastDistance = ultrasonic_read_cm();
  if (abs(lastAngle - 90) <= 8) {
    frontDistance = lastDistance;
    lastFrontUpdateMs = now;
  }
  updateClearPreference(lastAngle, lastDistance);
  updateBestOpenPath(now, lastAngle, lastDistance);
}

void handleControlAndTelemetry() {
  unsigned long now = millis();
  String cmd = "MANUAL";

  // Use only recent forward-facing samples for braking/avoidance. If none are
  // available, stay in a "clear" bias so the car can start rolling instead of
  // spinning in place due to a stale side-facing measurement.
  bool hasFreshFront = frontDistance >= 0 && (now - lastFrontUpdateMs) < FRONT_SAMPLE_MAX_AGE_MS;
  int decisionDistance = hasFreshFront ? frontDistance : -1;

  if (currentMode == MODE_ASSISTED) {
    cmd = applyAssistedBraking(decisionDistance);
  } else if (currentMode == MODE_AUTONOMOUS) {
    cmd = autonomousControl(decisionDistance, lastAngle);
  } else {
    // Manual mode keeps prior motor commands from external controller.
    cmd = "MANUAL";
  }

  sendPacket(now, lastAngle, lastDistance, cmd);
}

void setup() {
  Serial.begin(115200);
  lastAngle = servo_get_angle();
  servo_set_angle(lastAngle);
  lastDistance = ultrasonic_read_cm();
  updateClearPreference(lastAngle, lastDistance);
  motor_stop();
}

void loop() {
  processSerialCommands();

  unsigned long now = millis();
  detectSoundDirection(now);
  updateServoSweep(now);
  handleControlAndTelemetry();
}
