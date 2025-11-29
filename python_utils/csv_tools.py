import csv
from pathlib import Path
from typing import Dict, Iterable, Optional


class SafeCSVWriter:
    """Context manager that safely writes CSV rows."""

    def __init__(self, path, headers: Optional[Iterable[str]] = None):
        self.path = Path(path)
        self.headers = list(headers) if headers is not None else None
        self._file = None
        self._writer = None

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=self.headers)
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
