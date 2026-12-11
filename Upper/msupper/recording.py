"""Record the raw scope stream to disk and read it back.

File layout (.msrec):
    b"MSREC1\\n" | uint32 LE header length | UTF-8 JSON header | raw scope bytes

The raw bytes are exactly what the link delivered (frames per
Shared/Docum/scope.md), prefixed with the last META so channel names are known
from the first sample. The console log goes to a sidecar file with suffix .log.

Reading from your own scripts:
    from msupper.recording import read_recording
    rec = read_recording("scope_20261211_180102.msrec")
    rec.t, rec.values[rec.names.index("da")]
"""

from __future__ import annotations

import json
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np

from .protocol import DataFrame, FrameParser, MetaFrame, ParserStats
from .store import SampleStore

MAGIC = b"MSREC1\n"
SUFFIX = ".msrec"
LOG_SUFFIX = ".log"
FLUSH_INTERVAL_S = 1.0
MIN_DATA_FRAME_BYTES = 14   # header 4 + seq 4 + one float 4 + crc 2


class Recorder:
    """Appends stream bytes to a file; start/stop from any thread, write from the worker."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._file = None
        self._log = None
        self.path: Optional[Path] = None
        self.started = 0.0
        self.bytes = 0
        self._last_flush = 0.0

    @property
    def active(self) -> bool:
        with self._lock:
            return self._file is not None

    def start(self, path: Path, header: Dict[str, Any], prefix: bytes = b"") -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        head = json.dumps(header, ensure_ascii=False).encode("utf-8")
        f = open(path, "wb")
        f.write(MAGIC + struct.pack("<I", len(head)) + head + prefix)
        log = open(path.with_suffix(LOG_SUFFIX), "w", encoding="utf-8", newline="\n")
        with self._lock:
            self._close_locked()
            self._file, self._log = f, log
            self.path = path
            self.started = time.monotonic()
            self.bytes = len(prefix)
            self._last_flush = self.started

    def write(self, data: bytes, log_text: str = "") -> None:
        with self._lock:
            if self._file is None:
                return
            if data:
                self._file.write(data)
                self.bytes += len(data)
            if log_text:
                self._log.write(log_text.replace("\r\n", "\n"))
            now = time.monotonic()
            if now - self._last_flush >= FLUSH_INTERVAL_S:
                self._file.flush()
                self._log.flush()
                self._last_flush = now

    def stop(self) -> Optional[Path]:
        with self._lock:
            path = self.path if self._file is not None else None
            self._close_locked()
            return path

    def elapsed(self) -> float:
        with self._lock:
            return time.monotonic() - self.started if self._file is not None else 0.0

    def _close_locked(self) -> None:
        for f in (self._file, self._log):
            if f is not None:
                f.close()
        self._file = self._log = None


@dataclass(frozen=True)
class Recording:
    path: Path
    header: Dict[str, Any]
    names: Tuple[str, ...]
    period_s: float
    t: np.ndarray           # seconds from the first sample, gaps kept
    values: np.ndarray      # shape (channels, samples), float32
    dropped: int
    parser: ParserStats

    @property
    def duration_s(self) -> float:
        return float(self.t[-1] - self.t[0]) if len(self.t) else 0.0


def read_header(path: Path) -> Tuple[Dict[str, Any], int]:
    """JSON header and the byte offset where the stream starts."""
    with open(path, "rb") as f:
        if f.read(len(MAGIC)) != MAGIC:
            raise ValueError(f"{path} 不是 MotorSlim 录制文件")
        (size,) = struct.unpack("<I", f.read(4))
        header = json.loads(f.read(size).decode("utf-8"))
        return header, len(MAGIC) + 4 + size


def read_into(path: Path, store: SampleStore, chunk: int = 1 << 20) -> Tuple[Dict[str, Any], FrameParser]:
    """Parse a recording into `store`; returns the header and the parser stats."""
    header, offset = read_header(path)
    parser = FrameParser()
    with open(path, "rb") as f:
        f.seek(offset)
        while True:
            data = f.read(chunk)
            if not data:
                break
            batch = []
            for frame in parser.feed(data):
                if isinstance(frame, DataFrame):
                    batch.append(frame)
                elif isinstance(frame, MetaFrame):
                    store.add(batch)
                    batch = []
                    store.set_meta(frame)
            store.add(batch)
    return header, parser


def store_for(path: Path) -> SampleStore:
    """A store just large enough for every sample in the file."""
    size = Path(path).stat().st_size
    return SampleStore(capacity=max(1, size // MIN_DATA_FRAME_BYTES))


def read_recording(path) -> Recording:
    path = Path(path)
    store = store_for(path)
    header, parser = read_into(path, store)
    t, v = store.window(None)
    if len(t):
        t = t - t[0]
    return Recording(path, header, store.names, store.period_s(), t, v,
                     store.stats().dropped, parser.stats)
