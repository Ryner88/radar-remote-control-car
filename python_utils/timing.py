from typing import Union


def latency(now: Union[int, float], arduino_timestamp: Union[int, float]) -> float:
    """Compute one-way latency."""
    try:
        return max(0.0, float(now) - float(arduino_timestamp))
    except Exception:
        return 0.0
