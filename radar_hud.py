#!/usr/bin/env python3
"""
radar_hud.py — Serial HUD for radar car + memory + sound level (echolocation-style view)

Features:
- Connects to an Arduino/Uno/ESP32 over a serial port.
- Draws a 2D radar sweep and obstacle points based on incoming RADAR messages.
- Uses sound level to scale dot size and highlight the loudest direction.
- Displays live memory demo results based on MEMTEST messages.
- Logs all raw lines to a CSV-like text file for later analysis.

Dependencies (install with pip):
    pip install pyserial pygame

Expected serial line formats (comma-separated, no spaces):

1) Radar scan data (sent continuously by car firmware)
    RADAR,<angle_deg>,<distance_cm>,<mode>,<flags>[,<sound_level>]

    angle_deg   : 0–180 (servo angle)
    distance_cm : integer distance in centimeters (or -1 for "no echo")
    mode        : e.g., SCAN
    flags       : e.g., NEAR / MID / FAR / NO_ECHO
    sound_level : optional, raw sound sensor reading (0–1023 on Uno)

2) Memory hierarchy microbenchmark results
    MEMTEST,<label>,<iterations>,<length>,<total_us>

    label       : "fast" / "slow" (or any text label)
    iterations  : number of outer loop iterations
    length      : number of elements in the array
    total_us    : total time in microseconds for all iterations
"""

import csv
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Dict

import serial
import pygame

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

SERIAL_PORT = "COM3"      # On Windows (e.g., "COM5"), on Linux use "/dev/ttyUSB0"
BAUD_RATE = 115200
LOG_DIR = Path("logs")
WINDOW_SIZE = (800, 600)
RADAR_RADIUS = 250        # pixels

# How we map sound level to dot radius (for Uno: 0–1023).
SOUND_MIN = 80.0   # ignore background hiss below this
SOUND_MAX = 800.0  # treat anything above this as "very loud"

# ---------------------------------------------------------------------------
# Data models
# ---------------------------------------------------------------------------

@dataclass
class RadarSample:
    angle_deg: float
    distance_cm: float
    mode: str
    flags: str
    sound_level: Optional[float]
    timestamp: float

@dataclass
class MemTestSample:
    label: str
    iterations: int
    length: int
    total_us: int
    timestamp: float

# ---------------------------------------------------------------------------
# Serial line parsing
# ---------------------------------------------------------------------------

def parse_radar(fields) -> Optional[RadarSample]:
    # Accept both 5-field (no sound) and 6-field (with sound) formats.
    if len(fields) < 5:
        return None
    try:
        angle = float(fields[1])
        distance = float(fields[2])
        mode = fields[3]
        flags = fields[4]
        sound_level: Optional[float] = None
        if len(fields) >= 6:
            try:
                sound_level = float(fields[5])
            except ValueError:
                sound_level = None
        return RadarSample(angle, distance, mode, flags, sound_level, time.time())
    except ValueError:
        return None

def parse_memtest(fields) -> Optional[MemTestSample]:
    if len(fields) < 5:
        return None
    try:
        label = fields[1]
        iterations = int(fields[2])
        length = int(fields[3])
        total_us = int(fields[4])
        return MemTestSample(label, iterations, length, total_us, time.time())
    except ValueError:
        return None

# ---------------------------------------------------------------------------
# HUD rendering
# ---------------------------------------------------------------------------

class RadarHUD:
    def __init__(self, screen):
        self.screen = screen
        self.width, self.height = screen.get_size()
        self.center = (self.width // 2, self.height // 2 + 80)
        self.radar_samples: Dict[float, RadarSample] = {}  # keyed by angle
        self.latest_memtests: Dict[str, MemTestSample] = {}
        self.font = pygame.font.SysFont("consolas", 18)
        self.small_font = pygame.font.SysFont("consolas", 14)
        self.last_mode = "UNKNOWN"
        self.last_flags = ""
        self.last_distance = -1.0
        self.last_sound = None
        self.best_sound_angle = None
        self.best_sound_value = None

    # ------------- Update data ------------

    def push_radar(self, sample: RadarSample):
        self.radar_samples[sample.angle_deg] = sample
        self.last_mode = sample.mode
        self.last_flags = sample.flags
        self.last_distance = sample.distance_cm
        self.last_sound = sample.sound_level

    def push_memtest(self, sample: MemTestSample):
        self.latest_memtests[sample.label] = sample

    # ------------- Drawing helpers ------------

    def draw(self):
        self.screen.fill((10, 10, 10))

        # Draw radar base
        self._draw_radar_grid()
        self._draw_radar_points_and_sound_direction()
        self._draw_status_panel()
        self._draw_mem_panel()

    def _draw_radar_grid(self):
        cx, cy = self.center

        # Concentric range circles
        for r_frac in (0.25, 0.5, 0.75, 1.0):
            r = int(RADAR_RADIUS * r_frac)
            pygame.draw.circle(self.screen, (40, 40, 40), (cx, cy), r, 1)

        # Horizontal baseline
        pygame.draw.line(
            self.screen, (60, 60, 60),
            (cx - RADAR_RADIUS, cy),
            (cx + RADAR_RADIUS, cy),
            1,
        )

        # Label
        text = self.font.render("Radar View (angle vs. distance)", True, (200, 200, 200))
        self.screen.blit(text, (cx - text.get_width() // 2, cy - RADAR_RADIUS - 30))

    def _sound_to_radius(self, base_radius: int, sound_level: Optional[float]) -> int:
        if sound_level is None:
            return base_radius
        # Normalize sound to [0, 1]
        norm = (sound_level - SOUND_MIN) / (SOUND_MAX - SOUND_MIN)
        if norm < 0.0:
            norm = 0.0
        if norm > 1.0:
            norm = 1.0
        # Enlarge dot up to +5px
        return base_radius + int(5 * norm)

    def _draw_radar_points_and_sound_direction(self):
        cx, cy = self.center
        max_range_cm = 100.0  # adjust if needed

        # Track loudest direction for this frame
        best_sample = None

        # Each sample: polar (angle, distance) → screen coords
        for sample in self.radar_samples.values():
            if sample.distance_cm < 0:
                continue  # no echo

            r = min(sample.distance_cm / max_range_cm, 1.0) * RADAR_RADIUS

            # Arduino servo usually sweeps 0°–180°, where 90° is straight ahead.
            angle_rad = (sample.angle_deg - 90.0) * 3.14159265 / 180.0

            v = pygame.math.Vector2(1, 0).rotate_rad(angle_rad)
            x = cx + int(r * -v.x)
            y = cy + int(r * v.y)

            radius = self._sound_to_radius(3, sample.sound_level)
            pygame.draw.circle(self.screen, (0, 220, 0), (x, y), radius)

            # Update loudest direction (above noise floor)
            if sample.sound_level is not None and sample.sound_level > SOUND_MIN:
                if best_sample is None or sample.sound_level > best_sample.sound_level:
                    best_sample = sample

        # Draw arrow for loudest direction, if any
        if best_sample is not None:
            self.best_sound_angle = best_sample.angle_deg
            self.best_sound_value = best_sample.sound_level

            angle_rad = (best_sample.angle_deg - 90.0) * 3.14159265 / 180.0
            v = pygame.math.Vector2(1, 0).rotate_rad(angle_rad)
            # Arrow from center to just beyond outer circle
            x2 = cx + int((RADAR_RADIUS + 15) * -v.x)
            y2 = cy + int((RADAR_RADIUS + 15) * v.y)
            pygame.draw.line(self.screen, (0, 180, 255), (cx, cy), (x2, y2), 3)

            # Little arrowhead
            ah = pygame.math.Vector2(-v.y, v.x)  # perpendicular
            tip = (x2, y2)
            left = (x2 + int(10 * ( -v.x + 0.4 * -ah.x)),
                    y2 + int(10 * (  v.y + 0.4 * -ah.y)))
            right = (x2 + int(10 * ( -v.x - 0.4 * -ah.x)),
                     y2 + int(10 * (  v.y - 0.4 * -ah.y)))
            pygame.draw.polygon(self.screen, (0, 180, 255), [tip, left, right])

        else:
            self.best_sound_angle = None
            self.best_sound_value = None

    def _draw_status_panel(self):
        # Mode + flags + last distance/sound in top-left
        x, y = 20, 20
        title = self.font.render("STATE", True, (220, 220, 220))
        self.screen.blit(title, (x, y))
        y += 24

        mode_text = self.font.render(f"Mode : {self.last_mode}", True, (180, 250, 180))
        self.screen.blit(mode_text, (x, y))
        y += 22

        flags_text = self.small_font.render(f"Flags: {self.last_flags}", True, (200, 200, 200))
        self.screen.blit(flags_text, (x, y))
        y += 20

        dist_str = "n/a" if self.last_distance < 0 else f"{self.last_distance:.0f} cm"
        dist_text = self.small_font.render(f"Last distance: {dist_str}", True, (200, 200, 200))
        self.screen.blit(dist_text, (x, y))
        y += 18

        if self.last_sound is not None:
            sound_text = self.small_font.render(
                f"Last sound: {int(self.last_sound)} (raw)", True, (200, 200, 200)
            )
            self.screen.blit(sound_text, (x, y))
            y += 18

        if self.best_sound_angle is not None:
            dir_text = self.small_font.render(
                f"Loudest dir: {self.best_sound_angle:.0f}°", True, (0, 200, 255)
            )
            self.screen.blit(dir_text, (x, y))

    def _draw_mem_panel(self):
        # Memory benchmark panel on right side
        x = self.width - 280
        y = 20
        title = self.font.render("Memory Microbenchmark", True, (220, 220, 220))
        self.screen.blit(title, (x, y))
        y += 28

        if not self.latest_memtests:
            info = self.small_font.render("Waiting for MEMTEST lines...", True, (180, 180, 180))
            self.screen.blit(info, (x, y))
            return

        # Find max time to scale bars
        max_us = max(s.total_us for s in self.latest_memtests.values()) or 1

        for label in sorted(self.latest_memtests.keys()):
            s = self.latest_memtests[label]

            time_per_iter = s.total_us / max(s.iterations, 1)
            bar_frac = s.total_us / max_us
            bar_width = int(220 * bar_frac)

            text = self.small_font.render(
                f"{label}: {s.total_us/1000.0:.2f} ms total ({time_per_iter:.1f} us/iter)",
                True,
                (200, 200, 200),
            )
            self.screen.blit(text, (x, y))

            y += 20
            pygame.draw.rect(self.screen, (0, 150, 250), (x, y, bar_width, 12))
            y += 20

# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------

def open_serial(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        timeout=0.01,
    )
    return ser

def main():
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        port = SERIAL_PORT

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / f"radar_car_{int(time.time())}.csv"

    print(f"[HUD] Opening serial port {port} @ {BAUD_RATE}...")
    ser = open_serial(port, BAUD_RATE)
    print(f"[HUD] Logging to {log_path}")

    pygame.init()
    screen = pygame.display.set_mode(WINDOW_SIZE)
    pygame.display.set_caption("Radar Car HUD + Memory + Sound Level")
    clock = pygame.time.Clock()
    hud = RadarHUD(screen)

    # CSV logger
    csv_file = open(log_path, "w", newline="", encoding="utf-8")
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(["timestamp", "raw_line"])  # keep it simple & generic

    buffer = ""

    running = True
    try:
        while running:
            # --- Handle GUI events ---
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False

            # --- Read serial data ---
            try:
                data = ser.read(256)
            except serial.SerialException as e:
                print(f"[HUD] Serial error: {e}")
                running = False
                break

            if data:
                buffer += data.decode(errors="ignore")
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue

                    timestamp = time.time()
                    csv_writer.writerow([f"{timestamp:.6f}", line])
                    csv_file.flush()

                    fields = line.split(",")
                    tag = fields[0].upper()

                    if tag == "RADAR":
                        sample = parse_radar(fields)
                        if sample:
                            hud.push_radar(sample)
                    elif tag == "MEMTEST":
                        sample = parse_memtest(fields)
                        if sample:
                            hud.push_memtest(sample)

            # --- Render HUD ---
            hud.draw()
            pygame.display.flip()
            clock.tick(30)  # 30 FPS

    finally:
        print("[HUD] Shutting down...")
        try:
            ser.close()
        except Exception:
            pass
        csv_file.close()
        pygame.quit()

if __name__ == "__main__":
    main()
