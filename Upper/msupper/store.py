"""Thread-safe ring buffer of scope samples with seq tracking."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .protocol import SEQ_MODULO, DataFrame, MetaFrame

DEFAULT_PERIOD_US = 1000
DEFAULT_DURATION_S = 600.0
DEFAULT_MEMORY_LIMIT = 512 * 1024 * 1024
MIN_CAPACITY = 10_000
TIME_BYTES = 8      # float64 time stamp per sample
VALUE_BYTES = 4     # float32 per channel per sample
HALF_SEQ = SEQ_MODULO // 2


@dataclass(frozen=True)
class StoreStats:
    samples: int
    dropped: int
    mismatched: int
    resets: int


@dataclass(frozen=True)
class CapacityInfo:
    capacity: int           # samples kept per channel
    seconds: float          # history that fits at the current period
    bytes: int              # memory of the ring buffers
    limited: bool           # True when the memory limit, not the duration, set the size


def bytes_per_sample(channels: int) -> int:
    return TIME_BYTES + VALUE_BYTES * max(1, channels)


class SampleStore:
    """Holds the most recent samples of every channel.

    Size: `capacity` samples when given, otherwise enough for `duration_s` at the
    current sample period, capped by `memory_limit`. Time of a sample is the
    unwrapped seq x period, so dropped frames stay gaps on the time axis.
    """

    def __init__(self, capacity: Optional[int] = None, duration_s: float = DEFAULT_DURATION_S,
                 memory_limit: int = DEFAULT_MEMORY_LIMIT) -> None:
        self._lock = threading.Lock()
        self._fixed_cap = capacity
        self._duration_s = duration_s
        self._memory_limit = memory_limit
        self._names: Tuple[str, ...] = ()
        self._period_s = DEFAULT_PERIOD_US * 1e-6
        self._meta_known = False
        self._cap = 0
        self._t = np.zeros(0, dtype=np.float64)
        self._v = np.zeros((0, 0), dtype=np.float32)
        self._head = 0
        self._size = 0
        self._last_seq: Optional[int] = None
        self._index = 0
        self._samples = 0
        self._dropped = 0
        self._mismatched = 0
        self._resets = 0
        self._version = 0
        self._clear_locked(0)

    # -- sizing ---------------------------------------------------------------

    def _target_capacity(self, channels: int) -> Tuple[int, bool]:
        if self._fixed_cap is not None:
            return self._fixed_cap, False
        wanted = max(MIN_CAPACITY, math.ceil(self._duration_s / self._period_s))
        allowed = max(MIN_CAPACITY, self._memory_limit // bytes_per_sample(channels))
        return min(wanted, allowed), wanted > allowed

    def set_duration(self, seconds: float) -> None:
        """Resize for `seconds` of history, keeping the newest samples."""
        with self._lock:
            self._duration_s = seconds
            self._resize_locked()

    def _resize_locked(self) -> None:
        cap, _ = self._target_capacity(len(self._names))
        if cap == self._cap:
            return
        keep = min(self._size, cap)
        t, v = self._ordered_locked(self._size - keep, self._size)
        self._cap = cap
        self._t = np.zeros(cap, dtype=np.float64)
        self._v = np.zeros((len(self._names), cap), dtype=np.float32)
        self._t[:keep] = t
        self._v[:, :keep] = v
        self._size = keep
        self._head = keep % cap

    def capacity_info(self) -> CapacityInfo:
        with self._lock:
            _, limited = self._target_capacity(len(self._names))
            return CapacityInfo(self._cap, self._cap * self._period_s,
                                self._cap * bytes_per_sample(len(self._names)), limited)

    # -- writer side ----------------------------------------------------------

    def set_meta(self, meta: MetaFrame) -> None:
        with self._lock:
            period_s = meta.period_us * 1e-6
            changed = meta.names != self._names or period_s != self._period_s
            self._names = meta.names
            self._period_s = period_s
            self._meta_known = True
            if changed:
                self._clear_locked(len(meta.names))

    def add(self, frames: Sequence[DataFrame]) -> None:
        with self._lock:
            for f in frames:
                self._add_locked(f)

    def clear(self) -> None:
        with self._lock:
            self._names = ()
            self._meta_known = False
            self._period_s = DEFAULT_PERIOD_US * 1e-6
            self._clear_locked(0)
            self._samples = self._dropped = self._mismatched = self._resets = 0

    def _clear_locked(self, count: int) -> None:
        self._cap, _ = self._target_capacity(count)
        # np.zeros maps lazily: untouched pages of a large buffer cost no RAM yet
        self._t = np.zeros(self._cap, dtype=np.float64)
        self._v = np.zeros((count, self._cap), dtype=np.float32)
        self._head = 0
        self._size = 0
        self._last_seq = None
        self._index = 0
        self._version += 1

    def _add_locked(self, f: DataFrame) -> None:
        count = len(f.values)
        if count != len(self._names):
            if self._meta_known:
                self._mismatched += 1
                return
            self._names = tuple(f"ch{i}" for i in range(count))
            self._clear_locked(count)
        if self._last_seq is not None:
            step = (f.seq - self._last_seq) % SEQ_MODULO
            if step == 0:
                return
            if step >= HALF_SEQ:
                # seq went backwards: the MCU restarted
                self._resets += 1
                self._clear_locked(count)
            else:
                self._dropped += step - 1
                self._index += step
        self._last_seq = f.seq
        i = self._head
        self._t[i] = self._index * self._period_s
        self._v[:, i] = f.values
        self._head = (i + 1) % self._cap
        self._size = min(self._size + 1, self._cap)
        self._samples += 1

    # -- reader side ----------------------------------------------------------

    @property
    def names(self) -> Tuple[str, ...]:
        with self._lock:
            return self._names

    @property
    def version(self) -> int:
        """Changes whenever the channel set or time origin changes."""
        with self._lock:
            return self._version

    def stats(self) -> StoreStats:
        with self._lock:
            return StoreStats(self._samples, self._dropped, self._mismatched, self._resets)

    def period_s(self) -> float:
        with self._lock:
            return self._period_s

    def size(self) -> int:
        with self._lock:
            return self._size

    def latest(self) -> Tuple[Optional[float], List[float]]:
        with self._lock:
            if self._size == 0:
                return None, []
            i = (self._head - 1) % self._cap
            return float(self._t[i]), [float(x) for x in self._v[:, i]]

    def _ordered_locked(self, first: int, last: int) -> Tuple[np.ndarray, np.ndarray]:
        """Copy of samples first..last-1, counted from the oldest kept sample."""
        start = (self._head - self._size + first) % self._cap if self._cap else 0
        n = last - first
        if n <= 0:
            return np.empty(0), np.empty((len(self._names), 0), dtype=np.float32)
        if start + n <= self._cap:
            return self._t[start:start + n].copy(), self._v[:, start:start + n].copy()
        k = self._cap - start
        t = np.concatenate((self._t[start:], self._t[:n - k]))
        v = np.concatenate((self._v[:, start:], self._v[:, :n - k]), axis=1)
        return t, v

    def window(self, seconds: Optional[float]) -> Tuple[np.ndarray, np.ndarray]:
        """Samples of the last `seconds` (all if None), oldest first.

        Only the tail is copied: with drops a time span never holds more than
        span / period + 1 samples.
        """
        with self._lock:
            n = self._size
            if seconds is None:
                first = 0
            else:
                first = max(0, n - (math.ceil(seconds / self._period_s) + 2))
            t, v = self._ordered_locked(first, n)
            half_period = 0.5 * self._period_s
        if seconds is not None and len(t):
            # Half a period of slack keeps a sample that sits exactly on the edge
            cut = np.searchsorted(t, t[-1] - seconds - half_period, side="left")
            t, v = t[cut:], v[:, cut:]
        return t, v

    def overview(self, points: int = 2000) -> Tuple[np.ndarray, np.ndarray]:
        """Min/max envelope of everything kept, about 2 x `points` vertices per channel."""
        with self._lock:
            n = self._size
            c = len(self._names)
            if n == 0:
                return np.empty(0), np.empty((c, 0), dtype=np.float32)
            bucket = max(1, math.ceil(n / points))
            start = (self._head - n) % self._cap
            segments = [(start, min(self._cap, start + n))]
            if start + n > self._cap:
                segments.append((0, start + n - self._cap))
            ts, vs = [], []
            for a, b in segments:
                m = (b - a) // bucket * bucket
                if m:
                    block = self._v[:, a:a + m].reshape(c, -1, bucket)
                    env = np.empty((c, 2 * (m // bucket)), dtype=np.float32)
                    env[:, 0::2] = block.min(axis=2)
                    env[:, 1::2] = block.max(axis=2)
                    tb = self._t[a:a + m:bucket]
                    ts.append(np.repeat(tb, 2))
                    vs.append(env)
                if b - a > m:
                    ts.append(self._t[a + m:b].copy())
                    vs.append(self._v[:, a + m:b].copy())
        return np.concatenate(ts), np.concatenate(vs, axis=1)


def sample_at(t: np.ndarray, v: np.ndarray, x: float) -> Optional[np.ndarray]:
    """Channel values of the sample nearest to time `x`; None outside the data."""
    n = len(t)
    if n == 0 or x < t[0] or x > t[-1]:
        return None
    i = int(np.searchsorted(t, x))
    if i == n or (i > 0 and x - t[i - 1] < t[i] - x):
        i -= 1
    return v[:, i]
