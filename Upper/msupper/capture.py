"""Assemble 20 kHz captures (CAP_META + CAP_DATA frames) into arrays.

The MCU stores int16 samples in RAM while armed, freezes them after the
trigger and uploads them in order: one CAP_META, then CAP_DATA frames that each
carry a run of whole samples. See Shared/Docum/scope.md.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .protocol import CaptureDataFrame, CaptureMetaFrame, Frame


@dataclass(frozen=True)
class Capture:
    cap_id: int
    names: Tuple[str, ...]
    period_s: float
    trigger: int                # sample index of the trigger
    t: np.ndarray               # seconds, 0 at the trigger
    values: np.ndarray          # shape (channels, samples), float64, already scaled

    def channel(self, name: str) -> np.ndarray:
        return self.values[self.names.index(name)]


class CaptureAssembler:
    """Feed every parsed frame; returns a Capture when one is complete."""

    def __init__(self) -> None:
        self.meta: Optional[CaptureMetaFrame] = None
        self._raw: Optional[np.ndarray] = None
        self._have: Optional[np.ndarray] = None
        self.completed = 0
        self.incomplete = 0         # captures replaced before all samples arrived
        self.orphan_frames = 0      # CAP_DATA without a matching CAP_META

    def feed(self, frames: List[Frame]) -> List[Capture]:
        out = []
        for frame in frames:
            if isinstance(frame, CaptureMetaFrame):
                if self.meta is not None and self._have is not None and not self._have.all():
                    self.incomplete += 1
                self.meta = frame
                self._raw = np.zeros((frame.samples, len(frame.names)), dtype=np.int16)
                self._have = np.zeros(frame.samples, dtype=bool)
            elif isinstance(frame, CaptureDataFrame):
                done = self._add(frame)
                if done is not None:
                    out.append(done)
        return out

    def _add(self, frame: CaptureDataFrame) -> Optional[Capture]:
        meta = self.meta
        if meta is None or self._raw is None or self._have is None or frame.cap_id != meta.cap_id:
            self.orphan_frames += 1
            return None
        count = len(meta.names)
        raw = np.frombuffer(frame.raw, dtype="<i2")
        n, rem = divmod(len(raw), count)
        if rem or frame.first + n > meta.samples:
            self.orphan_frames += 1
            return None
        self._raw[frame.first:frame.first + n] = raw.reshape(n, count)
        self._have[frame.first:frame.first + n] = True
        if not self._have.all():
            return None
        period_s = meta.period_us * 1e-6
        values = self._raw.T.astype(np.float64) * np.asarray(meta.scales, dtype=np.float64)[:, None]
        t = (np.arange(meta.samples) - meta.trigger) * period_s
        self.completed += 1
        self.meta, self._raw, self._have = None, None, None
        return Capture(meta.cap_id, meta.names, period_s, meta.trigger, t, values)
