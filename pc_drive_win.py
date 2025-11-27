#!/usr/bin/env python3
"""
pc_drive_win_memdemo.py

Windows PC HUD driver for the Radar RC Car.

- Connects to an Arduino-based Elegoo Smart Car over a COM port.
- Shows a simple on-screen HUD with status text.
- Adds support for the "memory hierarchy" demo:
    * Press M to ask the Arduino to run its fast vs slow MEMTEST.
    * Parses "MEMTEST,fast,200,64,65292" style lines coming back
      from the car and visualises the results on the HUD.

You can either:
- Use this as a standalone HUD + MEMTEST tool, or
- Copy/paste the MemoryTest* bits and draw_memtest_panel()
  into your existing pc_drive_win.py.

Tested with:
- Python 3.10+
- pygame
- pyserial
"""

import argparse
import sys
import time
from dataclasses import dataclass, field
from typing import Optional, Deque
from collections import deque

import serial
import serial.tools.list_ports
import pygame


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

DEFAULT_BAUD = 115200

# Adjust this to whatever command your Arduino sketch expects to start a
# memory-hierarchy benchmark. Common choices:
#   - b"M\n"
#   - b"MTEST\n"
MEMTEST_COMMAND = b"M\n"

# How often (in seconds) we allow sending M again to avoid spamming
MEMTEST_COOLDOWN = 2.0


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class MemoryTestResult:
    """Single MEMTEST result from the Arduino."""
    kind: str           # "fast" or "slow"
    iterations: int
    block_bytes: int
    total_us: int

    @property
    def per_iter_us(self) -> float:
        if self.iterations <= 0:
            return float("nan")
        return self.total_us / self.iterations

    @property
    def throughput_mb_per_s(self) -> float:
        """
        Rough MB/s: total bytes touched / elapsed seconds.
        This is just to give an intuitive speed sense.
        """
        if self.total_us <= 0:
            return float("nan")
        total_bytes = self.iterations * self.block_bytes
        seconds = self.total_us / 1_000_000.0
        return (total_bytes / (1024 * 1024)) / seconds


@dataclass
class MemoryTestStats:
    """Keeps the last fast/slow run plus a small history."""
    last_fast: Optional[MemoryTestResult] = None
    last_slow: Optional[MemoryTestResult] = None
    history: Deque[MemoryTestResult] = field(
        default_factory=lambda: deque(maxlen=16)
    )

    def record(self, res: MemoryTestResult) -> None:
        self.history.append(res)
        k = res.kind.lower()
        if k.startswith("fast"):
            self.last_fast = res
        elif k.startswith("slow"):
            self.last_slow = res

    def speedup_slow_vs_fast(self) -> Optional[float]:
        """
        How many times slower "slow" is than "fast".
        >1.0 means slow memory is slower (as expected).
        """
        if not (self.last_fast and self.last_slow):
            return None
        if self.last_fast.total_us <= 0:
            return None
        return self.last_slow.total_us / self.last_fast.total_us


@dataclass
class HudState:
    """High-level state that the HUD wants to show."""
    port_name: str = ""
    connected: bool = False
    steer_trim: int = 0
    last_serial_line: str = ""
    mem_stats: MemoryTestStats = field(default_factory=MemoryTestStats)
    last_mem_trigger_ts: float = 0.0


# ---------------------------------------------------------------------------
# Serial helpers
# ---------------------------------------------------------------------------

def auto_detect_port() -> Optional[str]:
    """
    Try to guess an Arduino-style COM port on Windows.

    If nothing obvious is found, return None so the user must pass --port.
    """
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None

    # Prefer ports that look like Arduino / USB-Serial
    preferred_keywords = ("Arduino", "CH340", "USB-SERIAL", "USB Serial")
    for p in ports:
        desc = (p.description or "").upper()
        if any(k.upper() in desc for k in preferred_keywords):
            return p.device

    # Fallback: just pick the first port
    return ports[0].device


def open_serial(port: str, baud: int) -> serial.Serial:
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            timeout=0.0,  # non-blocking
        )
        print(f"[log] Opened serial port {port} @ {baud} baud")
        return ser
    except serial.SerialException as exc:
        print(f"[error] Failed to open {port}: {exc}", file=sys.stderr)
        sys.exit(1)


def handle_serial_line(line: str, state: HudState) -> None:
    """
    Handle a single decoded line of text from the Arduino.

    We only need MEMTEST parsing here; everything else is just mirrored
    into last_serial_line so you can still see it on the HUD.
    """
    line = line.strip()
    if not line:
        return

    state.last_serial_line = line

    # Look for the MEMTEST payload even if there is a prefix like "COM10 "
    if "MEMTEST" in line:
        idx = line.find("MEMTEST")
        payload = line[idx:]
        try_parse_memtest(payload, state.mem_stats)


def try_parse_memtest(payload: str, stats: MemoryTestStats) -> None:
    """
    Parse lines like: "MEMTEST,fast,200,64,65292"
    into a MemoryTestResult and record it.
    """
    parts = payload.split(",")
    if len(parts) != 5:
        print(f"[warn] MEMTEST line had {len(parts)} fields, expected 5: {payload}")
        return

    tag, kind, iterations_s, block_s, total_us_s = [p.strip() for p in parts]
    if tag != "MEMTEST":
        print(f"[warn] MEMTEST payload didn't start with MEMTEST: {payload}")
        return

    try:
        iterations = int(iterations_s)
        block_bytes = int(block_s)
        total_us = int(total_us_s)
    except ValueError as exc:
        print(f"[warn] Bad number in MEMTEST line {payload}: {exc}")
        return

    res = MemoryTestResult(
        kind=kind,
        iterations=iterations,
        block_bytes=block_bytes,
        total_us=total_us,
    )
    stats.record(res)
    print(
        f"[mem] {kind:5s} iters={iterations:4d} block={block_bytes:4d} "
        f"time={total_us:7d} us  "
        f"per_iter={res.per_iter_us:7.2f} us  "
        f"{res.throughput_mb_per_s:7.2f} MB/s"
    )


def send_memtest_command(ser: serial.Serial, state: HudState) -> None:
    now = time.time()
    if now - state.last_mem_trigger_ts < MEMTEST_COOLDOWN:
        # Silent ignore if spammed
        return
    if not ser or not ser.writable():
        return
    try:
        ser.write(MEMTEST_COMMAND)
        state.last_mem_trigger_ts = now
        print(f"[log] Sent MEMTEST command: {MEMTEST_COMMAND!r}")
    except serial.SerialException as exc:
        print(f"[error] Failed to send MEMTEST command: {exc}")


# ---------------------------------------------------------------------------
# HUD drawing
# ---------------------------------------------------------------------------

def draw_text(
    surface: pygame.Surface,
    text: str,
    font: pygame.font.Font,
    x: int,
    y: int,
    color=(255, 255, 255),
) -> int:
    """Draw a single line of text and return the next y."""
    img = font.render(text, True, color)
    surface.blit(img, (x, y))
    return y + img.get_height() + 2


def draw_memtest_panel(
    surface: pygame.Surface,
    font: pygame.font.Font,
    state: HudState,
    x: int,
    y: int,
) -> None:
    """Draw the memory-hierarchy demo information."""
    mem = state.mem_stats
    y = draw_text(surface, "Memory hierarchy demo (press M)", font, x, y)

    if not (mem.last_fast or mem.last_slow):
        y = draw_text(
            surface,
            "Waiting for MEMTEST,fast/slow results...",
            font,
            x,
            y,
            color=(180, 180, 180),
        )
        return

    if mem.last_fast:
        fast = mem.last_fast
        y = draw_text(
            surface,
            f"FAST : {fast.iterations} iters x {fast.block_bytes} B",
            font,
            x,
            y,
        )
        y = draw_text(
            surface,
            f"       {fast.total_us} us total "
            f"({fast.per_iter_us:.1f} us/iter, "
            f"{fast.throughput_mb_per_s:.1f} MB/s)",
            font,
            x + 12,
            y,
        )

    if mem.last_slow:
        slow = mem.last_slow
        y = draw_text(
            surface,
            f"SLOW : {slow.iterations} iters x {slow.block_bytes} B",
            font,
            x,
            y,
        )
        y = draw_text(
            surface,
            f"       {slow.total_us} us total "
            f"({slow.per_iter_us:.1f} us/iter, "
            f"{slow.throughput_mb_per_s:.1f} MB/s)",
            font,
            x + 12,
            y,
        )

    speedup = mem.speedup_slow_vs_fast()
    if speedup is not None:
        y = draw_text(
            surface,
            f"Slow / Fast latency ≈ {speedup:4.2f}×",
            font,
            x,
            y,
            color=(255, 215, 0),
        )


def draw_hud(
    surface: pygame.Surface,
    font: pygame.font.Font,
    state: HudState,
    fps: float,
) -> None:
    """Draw the whole HUD for one frame."""
    w, h = surface.get_size()
    surface.fill((0, 0, 0))

    # Left column: connection + general status
    x = 20
    y = 20
    status = "CONNECTED" if state.connected else "DISCONNECTED"
    status_color = (0, 200, 0) if state.connected else (200, 0, 0)

    y = draw_text(
        surface,
        f"Radar RC Car PC HUD  [{status}]",
        font,
        x,
        y,
        color=status_color,
    )
    y = draw_text(surface, f"Port: {state.port_name or '(none)'}", font, x, y)
    y = draw_text(surface, f"Steering trim: {state.steer_trim:+d}", font, x, y)
    y = draw_text(surface, "Keys: ESC=quit, M=MEMTEST, [ / ] trim, = reset", font, x, y)
    y = draw_text(surface, f"FPS: {fps:4.1f}", font, x, y)

    # Last serial line (for debugging)
    y += 10
    y = draw_text(surface, "Last serial line:", font, x, y)
    snippet = state.last_serial_line
    if len(snippet) > 80:
        snippet = snippet[:77] + "..."
    y = draw_text(surface, snippet or "(none yet)", font, x + 12, y, color=(180, 180, 180))

    # Right column: memory panel
    mem_x = w // 2
    mem_y = 20
    draw_memtest_panel(surface, font, state, mem_x, mem_y)

    pygame.display.flip()


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------

def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Windows HUD driver for Radar RC Car with MEMTEST support"
    )
    parser.add_argument(
        "--port",
        "-p",
        help="Serial COM port, e.g. COM10. If omitted, try auto-detect.",
    )
    parser.add_argument(
        "--baud",
        "-b",
        type=int,
        default=DEFAULT_BAUD,
        help=f"Serial baud rate (default {DEFAULT_BAUD})",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=1000,
        help="HUD window width (default 1000)",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=600,
        help="HUD window height (default 600)",
    )

    args = parser.parse_args(argv)

    port = args.port or auto_detect_port()
    if not port:
        print(
            "[error] No serial ports found. Plug in the Arduino or pass --port COMx.",
            file=sys.stderr,
        )
        return 1

    ser = open_serial(port, args.baud)

    pygame.init()
    pygame.display.set_caption("Radar RC Car — PC HUD + Memory Demo")
    surface = pygame.display.set_mode((args.width, args.height))
    font = pygame.font.Font(None, 24)
    clock = pygame.time.Clock()

    state = HudState(port_name=port, connected=True)

    running = True
    print("[log] Entering main loop. Press ESC to quit, M for memory demo.")
    while running:
        # Event handling
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_m:
                    send_memtest_command(ser, state)
                elif event.key == pygame.K_LEFTBRACKET:
                    state.steer_trim -= 2
                    # If your Arduino expects trim commands, send them here.
                    # Example protocol (adjust to match your sketch):
                    # ser.write(f"TRIM,{state.steer_trim}\n".encode("ascii"))
                elif event.key == pygame.K_RIGHTBRACKET:
                    state.steer_trim += 2
                    # ser.write(f"TRIM,{state.steer_trim}\n".encode("ascii"))
                elif event.key == pygame.K_EQUALS:
                    state.steer_trim = 0
                    # ser.write(f"TRIM,{state.steer_trim}\n".encode("ascii"))
            # You can extend KEYUP/KEYDOWN here for W/A/S/D driving controls

        # Serial polling
        try:
            while ser.in_waiting:
                raw = ser.readline()
                if not raw:
                    break
                try:
                    line = raw.decode("ascii", errors="replace")
                except UnicodeDecodeError:
                    continue
                handle_serial_line(line, state)
        except serial.SerialException as exc:
            print(f"[error] Serial error: {exc}")
            state.connected = False
            running = False

        # Draw HUD
        fps = clock.get_fps()
        draw_hud(surface, font, state, fps)

        clock.tick(30)  # cap at ~30 fps

    print("[log] Shutting down.")
    try:
        ser.close()
    except Exception:
        pass
    pygame.quit()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
