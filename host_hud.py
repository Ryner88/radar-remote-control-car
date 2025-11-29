#!/usr/bin/env python3
"""
Live radar HUD and logger for the radar remote control car.

Integrates with python_utils helpers and config files to provide serial
telemetry capture, assisted latency metrics, and a live semicircle radar view.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import types
import importlib.util
from pathlib import Path
from typing import Deque, Dict, Iterable, List, Optional, Tuple
from collections import deque


def _ensure_python_utils_modules() -> None:
    """Provide lightweight fallbacks when python_utils is unavailable."""
    if importlib.util.find_spec("python_utils") is not None:
        return

    python_utils_pkg = types.ModuleType("python_utils")
    serial_mod = types.ModuleType("python_utils.serial_tools")
    csv_mod = types.ModuleType("python_utils.csv_tools")
    timing_mod = types.ModuleType("python_utils.timing")

    class _DummySerialReader:
        def __init__(self, *args, **kwargs):
            self._lines: List[str] = []

        def __iter__(self):
            return iter(self._lines)

        def __enter__(self):
            return self

        def __exit__(self, exc_type, exc, tb):
            return False

    class _DummyCSVWriter:
        def __init__(self, path, headers=None):
            self.path = Path(path)
            self.headers = headers
            self._file = None
            self._writer = None

        def __enter__(self):
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._file = self.path.open("w", newline="", encoding="utf-8")
            self._writer = csv.DictWriter(self._file, fieldnames=self.headers or [])
            if self.headers:
                self._writer.writeheader()
            return self

        def writerow(self, row: Dict):
            if self._writer:
                self._writer.writerow(row)

        def __exit__(self, exc_type, exc, tb):
            if self._file:
                self._file.close()
            return False

    def _latency(now: float, arduino_timestamp: float) -> float:
        return max(0.0, now - arduino_timestamp)

    serial_mod.SerialReader = _DummySerialReader
    csv_mod.SafeCSVWriter = _DummyCSVWriter
    timing_mod.latency = _latency

    sys.modules["python_utils"] = python_utils_pkg
    sys.modules["python_utils.serial_tools"] = serial_mod
    sys.modules["python_utils.csv_tools"] = csv_mod
    sys.modules["python_utils.timing"] = timing_mod


def _load_matplotlib():
    if importlib.util.find_spec("matplotlib") is None:
        return None, None, None
    import matplotlib
    # Prefer default backend for interactivity; fall back to Agg if unavailable.
    try:
        matplotlib.use("TkAgg")
    except Exception:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Wedge
    return matplotlib, plt, Wedge


_ensure_python_utils_modules()
from python_utils.serial_tools import SerialReader
from python_utils.csv_tools import SafeCSVWriter
from python_utils.timing import latency

matplotlib, plt, Wedge = _load_matplotlib()

SCHED_PROFILE_PATH = Path("config/sched_profiles.json")
CPU_AFFINITY_PATH = Path("config/cpu_affinity.json")

Packet = Tuple[float, str, float, float, str]


def load_json(path: Path) -> Dict:
    try:
        with path.open("r", encoding="utf-8") as handle:
            return json.load(handle)
    except FileNotFoundError:
        return {}
    except json.JSONDecodeError:
        return {}


def apply_sched_profile(profile_name: str) -> None:
    profiles = load_json(SCHED_PROFILE_PATH)
    profile = profiles.get(profile_name, {})
    # Apply scheduler hints if supported by the platform.
    policy = profile.get("policy")
    priority = profile.get("priority")
    if policy is not None and priority is not None:
        try:
            os.sched_setscheduler(0, policy, os.sched_param(priority))
        except Exception:
            # Fall back silently on unsupported platforms.
            pass


def apply_cpu_affinity(core: Optional[int]) -> None:
    if core is None:
        return
    affinity = load_json(CPU_AFFINITY_PATH)
    allowed = affinity.get(str(core), [core])
    try:
        os.sched_setaffinity(0, allowed)
    except Exception:
        # Ignore on unsupported systems (e.g., Windows)
        pass


def parse_packet(line: str) -> Optional[Packet]:
    if not line:
        return None
    trimmed = line.strip().strip("<>")
    fields = [f.strip() for f in trimmed.split(",")]
    if len(fields) < 5:
        return None
    try:
        ts_ms = float(fields[0])
        mode = fields[1]
        angle = float(fields[2])
        distance = float(fields[3])
        cmd = fields[4]
        return ts_ms, mode, angle, distance, cmd
    except ValueError:
        return None


def compute_latency_stats(values: Iterable[float]) -> Dict[str, float]:
    items = list(values)
    if not items:
        return {"min": 0.0, "mean": 0.0, "max": 0.0, "p95": 0.0}
    items.sort()
    n = len(items)
    return {
        "min": items[0],
        "mean": sum(items) / n,
        "max": items[-1],
        "p95": items[min(int(0.95 * (n - 1)), n - 1)],
    }


class RadarHUD:
    def __init__(self, title: str = "Radar HUD", no_gui: bool = False):
        self.no_gui = no_gui or plt is None
        self.title = title
        self.figure = None
        self.axis = None
        if not self.no_gui:
            self.figure, self.axis = plt.subplots(subplot_kw={"projection": "polar"})
            self.axis.set_theta_zero_location("W")
            self.axis.set_theta_direction(-1)
            self.axis.set_thetamin(0)
            self.axis.set_thetamax(180)
            self.axis.set_rlim(0, 200)
            self.figure.canvas.manager.set_window_title(self.title)
            self.axis.set_title("Live Radar Sweep")

    def draw_point(self, angle_deg: float, distance: float, status: str) -> None:
        if self.no_gui:
            return
        color = "green"
        if status == "SLOW":
            color = "orange"
        elif status.startswith("STOP"):
            color = "red"
        elif "TURN" in status:
            color = "blue"
        theta = math.radians(angle_deg)
        self.axis.scatter([theta], [distance], c=color, s=40)
        wedge = Wedge((0, 0), distance, angle_deg - 2, angle_deg + 2, alpha=0.05, color=color)
        self.axis.add_patch(wedge)
        plt.pause(0.001)

    def annotate_status(self, mode: str, cmd: str, connected: bool) -> None:
        if self.no_gui:
            status = f"[{mode}] cmd={cmd} serial={'OK' if connected else 'DISCONNECTED'}"
            print(status)
            return
        subtitle = f"Mode: {mode} | Cmd: {cmd} | Serial: {'OK' if connected else 'DISCONNECTED'}"
        self.axis.set_xlabel(subtitle)
        self.figure.canvas.draw_idle()


class HUDRunner:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.latencies: Deque[float] = deque(maxlen=500)
        self.hud = RadarHUD(no_gui=args.no_gui)
        self.connected = False

    def log_row(self, writer: SafeCSVWriter, packet: Packet, lat_stats: Dict[str, float]) -> None:
        ts_ms, mode, angle, distance, cmd = packet
        now = time.time()
        lag = latency(now, ts_ms / 1000.0)
        self.latencies.append(lag)
        stats = compute_latency_stats(self.latencies)
        stats.update(lat_stats)
        writer.writerow({
            "host_time": now,
            "arduino_ts_ms": ts_ms,
            "mode": mode,
            "angle": angle,
            "distance_cm": distance,
            "command": cmd,
            "latency": lag,
            "lat_min": stats["min"],
            "lat_mean": stats["mean"],
            "lat_max": stats["max"],
            "lat_p95": stats["p95"],
        })

    def run_offline_demo(self) -> None:
        start = time.time()
        simulated_angle = 0.0
        direction = 1
        log_path = Path(self.args.log)
        headers = [
            "host_time",
            "arduino_ts_ms",
            "mode",
            "angle",
            "distance_cm",
            "command",
            "latency",
            "lat_min",
            "lat_mean",
            "lat_max",
            "lat_p95",
        ]
        with SafeCSVWriter(log_path, headers=headers) as writer:
            while time.time() - start < 3.0:
                simulated_angle += direction * 10
                if simulated_angle >= 170:
                    simulated_angle = 170
                    direction = -1
                elif simulated_angle <= 10:
                    simulated_angle = 10
                    direction = 1
                distance = 50 + 30 * math.sin(time.time() * 2)
                cmd = "SLOW" if distance < 60 else "GO"
                packet = (time.time() * 1000, "OFFLINE", simulated_angle, distance, cmd)
                self.hud.draw_point(simulated_angle, distance, cmd)
                self.hud.annotate_status("OFFLINE", cmd, False)
                self.log_row(writer, packet, {})
                time.sleep(0.05)

    def run(self) -> None:
        apply_sched_profile(self.args.sched)
        apply_cpu_affinity(self.args.cpu)

        if self.args.no_serial:
            self.run_offline_demo()
            return

        log_path = Path(self.args.log)
        headers = [
            "host_time",
            "arduino_ts_ms",
            "mode",
            "angle",
            "distance_cm",
            "command",
            "latency",
            "lat_min",
            "lat_mean",
            "lat_max",
            "lat_p95",
        ]
        with SafeCSVWriter(log_path, headers=headers) as writer:
            try:
                with SerialReader(self.args.port, self.args.baud, timeout=1.0) as reader:
                    self.connected = True
                    for line in reader:
                        packet = parse_packet(line)
                        if not packet:
                            continue
                        ts_ms, mode, angle, distance, cmd = packet
                        stats = compute_latency_stats(self.latencies)
                        self.log_row(writer, packet, stats)
                        self.hud.draw_point(angle, distance, cmd)
                        self.hud.annotate_status(mode, cmd, self.connected)
            except Exception as exc:
                self.connected = False
                print(f"Serial disconnected ({exc}); switching to offline demo")
                self.run_offline_demo()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Radar HUD + logger")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial port")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--log", default="logs/host_hud.csv", help="CSV log output path")
    parser.add_argument("--sched", choices=["default", "realtime"], default="default", help="Scheduling profile name")
    parser.add_argument("--cpu", type=int, default=None, help="CPU core index for affinity")
    parser.add_argument("--no-serial", action="store_true", help="Run without opening the serial port (offline demo mode)")
    parser.add_argument("--no-gui", action="store_true", help="Disable HUD window (useful for headless logging)")
    return parser


def main(argv: Optional[List[str]] = None) -> None:
    parser = build_parser()
    args = parser.parse_args(argv)
    runner = HUDRunner(args)
    try:
        runner.run()
    except KeyboardInterrupt:
        print("Exiting...")


if __name__ == "__main__":
    main()
