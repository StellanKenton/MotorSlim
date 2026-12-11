"""Background worker that polls a transport and feeds the sample store."""

from __future__ import annotations

import queue
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional

from PyQt6.QtCore import QObject, pyqtSignal

from .protocol import DataFrame, FrameParser, MetaFrame, ParserStats, encode_meta
from .recording import Recorder
from .store import SampleStore
from .transport import Transport

POLL_INTERVAL_S = 0.005


class Session(QObject):
    """Runs one transport on a worker thread.

    Signals are emitted from the worker thread; Qt queues them to the GUI thread.
    """

    opened = pyqtSignal(str)
    failed = pyqtSignal(str)
    closed = pyqtSignal()
    log = pyqtSignal(str)

    def __init__(self, store: SampleStore) -> None:
        super().__init__()
        self.store = store
        self.parser = FrameParser()
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._commands: "queue.Queue[str]" = queue.Queue()
        self._running = False
        self._last_meta: Optional[MetaFrame] = None
        self.recorder = Recorder()

    @property
    def running(self) -> bool:
        return self._running

    def parser_stats(self) -> ParserStats:
        s = self.parser.stats
        return ParserStats(s.frames, s.crc_errors, s.bad_frames)

    def start(self, transport: Transport) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self.parser = FrameParser()
        self.store.clear()
        self._last_meta = None
        self._commands = queue.Queue()
        self._running = True
        self._thread = threading.Thread(target=self._run, args=(transport,), daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=5.0)

    def send(self, line: str) -> None:
        self._commands.put(line)

    def start_recording(self, path: Path, header: Dict[str, Any]) -> None:
        """Record from now on; the last META goes first so names are known."""
        meta = self._last_meta
        prefix = encode_meta(meta.period_us, meta.names) if meta is not None else b""
        self.recorder.start(path, header, prefix)

    def stop_recording(self) -> Optional[Path]:
        return self.recorder.stop()

    def _run(self, transport: Transport) -> None:
        try:
            info = transport.open()
        except Exception as exc:
            self._running = False
            self._thread = None
            self.failed.emit(str(exc))
            return
        self.opened.emit(info)
        error = ""
        try:
            # Frames queued while nobody was reading are stale (and mostly
            # truncated by the full buffer): start from a clean stream.
            transport.read_scope()
            while not self._stop.is_set():
                self._poll(transport)
                time.sleep(POLL_INTERVAL_S)
        except Exception as exc:
            error = str(exc) or exc.__class__.__name__
        finally:
            self.recorder.stop()
            transport.close()
            self._running = False
            if error:
                self._thread = None
                self.failed.emit(f"连接中断：{error}")
            else:
                self.closed.emit()

    def _poll(self, transport: Transport) -> None:
        while True:
            try:
                line = self._commands.get_nowait()
            except queue.Empty:
                break
            transport.write_command(line)
        data = transport.read_scope()
        if data:
            batch = []
            for frame in self.parser.feed(data):
                if isinstance(frame, DataFrame):
                    batch.append(frame)
                elif isinstance(frame, MetaFrame):
                    self.store.add(batch)
                    batch = []
                    self.store.set_meta(frame)
                    self._last_meta = frame
            self.store.add(batch)
        raw_log = transport.read_log()
        text = raw_log.decode("utf-8", "replace") if raw_log else ""
        if data or text:
            self.recorder.write(data, text)
        if text:
            self.log.emit(text)
