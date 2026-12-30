"""Speed and multi-turn position from the 1 kHz stream, computed on the PC.

The stream carries the electrical rotor angle theta_e and no speed or position channel
(App/User/app/motorlib/motorscope.h). theta_e grows the way a positive iq turns the rotor,
the same sign as "motor speed" and "motor pos". No Qt in here.

The remote J-Link sometimes loses tens to hundreds of frames in a row. A turning rotor then
moves by an unknown number of electrical turns (51.43 mechanical degrees each), so the
position is withheld until the firmware's own count confirms it, see correct().
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Sequence, Tuple

from msupper.protocol import SEQ_MODULO, DataFrame, MetaFrame
from msupper.store import SampleStore
from msupper.transport import Transport

from .motorcmd import MODE_POSITION, MODE_SPEED, Accepted, LogParser, OtherMode, Running

POLE_PAIRS = 7                  # MOTORCTRL_POLE_PAIRS
ELEC_TURN_DEG = 360.0 / POLE_PAIRS
HALF_WINDOW = 5                 # Frames on each side: speed over 10 ms, +-1.5 rpm at standstill
MIN_SPAN = 4                    # Frames, below this one angle count is too many rpm
SAFE_GAP = 10                   # Frames. 47000 rpm/s for 10 ms moves 99 electrical degrees off
                                # the prediction, still below the ambiguous 180
VELOCITY_GAIN = 0.25            # Low-pass of the velocity that predicts the next angle
SLOW_RPM = 10.0                 # Slow enough to compare with a log line some ms old
SLOW_FRAMES = 100
SAME_ZERO_DEG = 5.0
HALF_SEQ = SEQ_MODULO // 2
NAN = math.nan

INPUTS = ("theta_e", "id", "iq", "ud", "uq")
CHANNELS = ("speed", "speed_ref", "pos", "pos_ref", "iq", "id", "uq", "ud")
UNITS = ("rpm", "rpm", "deg", "deg", "mA", "mA", "V", "V")


@dataclass
class _Entry:
    seq: int
    angle: float        # Mechanical degrees, unwrapped
    segment: int        # Speed is never taken across two segments
    speed_ref: float
    pos: float
    pos_ref: float
    electrical: Tuple[float, float, float, float]   # iq, id in mA, uq, ud in V


class RotorTracker:
    """One call per frame. Output lags by HALF_WINDOW frames, so the speed has no phase lag."""

    def __init__(self) -> None:
        self.mode: Optional[str] = None
        self.target = 0
        self.reset()

    def reset(self) -> None:
        """New stream: nothing known about the angle, keep the mode and the target."""
        self.active = False         # The bridge drives the motor (ud or uq is not 0)
        self.verified = True        # The position can be trusted
        self.zero_known = False     # The start of RUN was seen, so only whole turns can be wrong
        self.breaks = 0             # Counts events that make a pending position answer useless
        self.sensor_ok = False
        self._angle = 0.0
        self._velocity = 0.0        # Electrical degrees per frame
        self._zero = 0.0
        self._last_theta: Optional[float] = None
        self._last_angle_seq = 0
        self._last_seq: Optional[int] = None
        self._segment = 0
        self._slow = 0
        self._new_zero = False
        self._history: Deque[_Entry] = deque(maxlen=2 * HALF_WINDOW + 1)

    @property
    def needs_check(self) -> bool:
        """The position loop runs, the angle is uncertain and the rotor is slow enough to ask."""
        return (self.active and self.mode == MODE_POSITION and not self.verified
                and self.sensor_ok and self._slow >= SLOW_FRAMES)

    def set_target(self, mode: Optional[str], target: int) -> None:
        if not self.active and mode is not None:
            # A start: RUN sets the real zero in about 60 ms, the old one means nothing any more
            self._zero = self._angle
            self._new_zero = self.verified = True
        self.mode = mode
        self.target = target

    def correct(self, measured_deg: float) -> bool:
        """Take over the angle the firmware counted. Call only while needs_check holds."""
        if not self.needs_check:
            return False
        error = measured_deg - (self._angle - self._zero)
        turns = ELEC_TURN_DEG * round(error / ELEC_TURN_DEG)
        # Anything but whole turns: the loop was stopped and started again in the gap
        if self.zero_known and abs(error - turns) < SAME_ZERO_DEG:
            error = turns
        self._zero -= error
        self.zero_known = True
        self.verified = True
        return True

    def feed(self, seq: int, theta_e: float, iq: float, i_d: float, uq: float, ud: float) -> Optional[Tuple[int, List[float]]]:
        """Returns (seq, values in the order of CHANNELS) of an earlier frame, or None."""
        gap = 1
        if self._last_seq is not None:
            gap = (seq - self._last_seq) % SEQ_MODULO
            if gap == 0:
                return None
            if gap >= HALF_SEQ:     # The MCU restarted
                self.mode = None
                self.reset()
                gap = 1
        first = self._last_seq is None
        self._last_seq = seq

        # The firmware sends exactly 0 while the angle is missing or too old
        self.sensor_ok = theta_e != 0.0
        if self.sensor_ok:
            self._advance(seq, math.degrees(theta_e))
        else:
            self._slow = 0

        active = ud != 0.0 or uq != 0.0
        if active and not self.active:
            self._zero = self._angle
            self.zero_known = self.verified = not first and gap <= SAFE_GAP and self.sensor_ok
        self.active = active

        speed_mode = active and self.mode == MODE_SPEED
        pos_mode = active and self.mode == MODE_POSITION
        # The speed loop has no zero angle, and a NaN breaks the line where the zero moves
        show_pos = self.sensor_ok and self.verified and self.mode != MODE_SPEED and not self._new_zero
        self._new_zero = False
        self._history.append(_Entry(
            seq, self._angle if self.sensor_ok else NAN, self._segment,
            float(self.target) if speed_mode else NAN,
            self._angle - self._zero if show_pos else NAN,
            float(self.target) if pos_mode else NAN,
            (iq * 1000.0, i_d * 1000.0, uq, ud)))
        return self._emit()

    def _advance(self, seq: int, theta: float) -> None:
        if self._last_theta is None:
            self._last_theta, self._last_angle_seq = theta, seq
            return
        frames = (seq - self._last_angle_seq) % SEQ_MODULO
        expected = self._velocity * frames
        surprise = theta - self._last_theta - expected
        surprise -= 360.0 * round(surprise / 360.0)
        step = expected + surprise
        self._angle += step / POLE_PAIRS
        self._last_theta, self._last_angle_seq = theta, seq
        if frames > SAFE_GAP:
            self._segment += 1
            self._slow = 0
            self.breaks += 1
            self.verified = False
            return
        self._velocity += VELOCITY_GAIN * (step / frames - self._velocity)
        rpm = abs(self._velocity) * 1000.0 / (6.0 * POLE_PAIRS)
        self._slow = self._slow + 1 if rpm < SLOW_RPM else 0

    def _emit(self) -> Optional[Tuple[int, List[float]]]:
        middle = len(self._history) - 1 - HALF_WINDOW
        if middle < 0:
            return None
        entry = self._history[middle]
        same = [e for e in self._history if e.segment == entry.segment and e.angle == e.angle]
        speed = NAN
        if same and entry.angle == entry.angle:
            span = (same[-1].seq - same[0].seq) % SEQ_MODULO
            if span >= MIN_SPAN:
                speed = (same[-1].angle - same[0].angle) / span * 1000.0 / 6.0
        return entry.seq, [speed, entry.speed_ref, entry.pos, entry.pos_ref, *entry.electrical]


class MotorStore:
    """Stands where msupper's Session expects a SampleStore and keeps the derived channels.

    The session thread writes, the GUI thread reads `samples` and `tracker`.
    """

    def __init__(self, duration_s: float) -> None:
        self.samples = SampleStore(duration_s=duration_s)
        self.tracker = RotorTracker()
        self._lock = threading.Lock()
        self._index: Optional[Dict[str, int]] = None
        self._names: Tuple[str, ...] = ()
        self._parser = LogParser()
        self._asked: Optional[int] = None       # Value of tracker.breaks at the question
        self.last_rx: Optional[float] = None    # time.monotonic() of the last frame

    # -- session side ---------------------------------------------------------

    def clear(self) -> None:
        with self._lock:
            self.tracker = RotorTracker()
            self._index = None
            self._names = ()
            self._parser = LogParser()
            self._asked = None
            self.last_rx = None
            self.samples.clear()

    def set_meta(self, meta: MetaFrame) -> None:
        with self._lock:
            if meta.names != self._names:
                self._names = meta.names
                self.tracker.reset()
                known = all(name in meta.names for name in INPUTS)
                self._index = {name: meta.names.index(name) for name in INPUTS} if known else None
            self.samples.set_meta(MetaFrame(meta.period_us, CHANNELS))

    def add(self, frames: Sequence[DataFrame]) -> None:
        if not frames:
            return
        with self._lock:
            self.last_rx = time.monotonic()
            if self._index is None:
                return
            i = self._index
            out = []
            for f in frames:
                if len(f.values) != len(self._names):
                    continue
                v = f.values
                row = self.tracker.feed(f.seq, v[i["theta_e"]], v[i["iq"]], v[i["id"]], v[i["uq"]], v[i["ud"]])
                if row is not None:
                    out.append(DataFrame(row[0], tuple(row[1])))
            self.samples.add(out)

    def feed_log(self, text: str) -> None:
        """Targets come from the firmware's confirmation, so a refused one is never drawn."""
        with self._lock:
            for event in self._parser.feed(text):
                if isinstance(event, (Accepted, Running)):
                    self.tracker.set_target(event.mode, event.target)
                elif isinstance(event, OtherMode):
                    self.tracker.set_target(None, 0)
                if isinstance(event, Running) and event.mode == MODE_POSITION:
                    # Not if frames were lost after the question
                    if self._asked == self.tracker.breaks:
                        self.tracker.correct(event.measured)

    # -- GUI side -------------------------------------------------------------

    @property
    def unsupported(self) -> bool:
        """Frames arrive, but without the channels this tool needs."""
        with self._lock:
            return bool(self._names) and self._index is None

    def asked(self) -> None:
        """Call before asking for the status because of tracker.needs_check."""
        with self._lock:
            self._asked = self.tracker.breaks


class TappedTransport(Transport):
    """Shows the log to the store before the frames of the same poll.

    Through the GUI thread a target arrived up to 150 ms late, after the motor had moved.
    """

    def __init__(self, inner: Transport, store: MotorStore) -> None:
        self._inner = inner
        self._store = store
        self._log = b""

    def open(self) -> str:
        return self._inner.open()

    def close(self) -> None:
        self._inner.close()

    def write_command(self, line: str) -> None:
        self._inner.write_command(line)

    def read_scope(self) -> bytes:
        log = self._inner.read_log()
        if log:
            self._store.feed_log(log.decode("utf-8", "replace"))
            self._log += log
        return self._inner.read_scope()

    def read_log(self) -> bytes:
        log, self._log = self._log, b""
        return log
