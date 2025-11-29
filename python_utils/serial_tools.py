import contextlib
from typing import Iterator, Optional

try:
    import serial  # type: ignore
except Exception:  # pragma: no cover
    serial = None


class SerialReader:
    """Iterate over lines from a serial port with graceful fallback."""

    def __init__(self, port: str, baud: int, timeout: Optional[float] = 1.0):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self._ser = None

    def __enter__(self):
        if serial is not None:
            try:
                self._ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
            except Exception:
                self._ser = None
        return self

    def __exit__(self, exc_type, exc, tb):
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
        return False

    def __iter__(self) -> Iterator[str]:
        if self._ser:
            while True:
                try:
                    line = self._ser.readline().decode(errors="ignore")
                except Exception:
                    break
                if not line:
                    continue
                yield line
        else:
            return iter(())
        return iter(())
