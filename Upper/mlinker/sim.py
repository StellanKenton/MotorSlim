"""A board that exists only on the PC: same commands, log lines and stream as the App.

For trying the window and for the tests. The loops are a behaviour model (ramp, trapezoid,
first-order lag, current limit), not the firmware's controllers: do not tune against it.
"""

from __future__ import annotations

import math
import time
from typing import Callable, List

from msupper.protocol import encode_data, encode_meta
from msupper.transport import Transport

from .motorcmd import (BANDWIDTH_HZ, IQ_LIMIT_MA, POSITION_MAX_DEG, RAMP_RPM_S, SPEED_MAX_RPM)
from .tracker import POLE_PAIRS

NAMES = ("ia", "ib", "theta", "theta_e", "id", "iq", "ud", "uq")
PERIOD_US = 1000
DT = PERIOD_US * 1e-6
START_MS = 62                   # CALIB 1024 samples, then CHARGE 10 ms
ENCODER_COUNTS = 4096
ELEC_ZERO = math.radians(9.1)   # MOTORCTRL_ELEC_ZERO_MDEG
KT, INERTIA, RS, FLUX = 0.0362, 3.39e-6, 2.79, 0.00345
FRICTION_A = 0.028
PLAN_RPM, PLAN_RPM_S = 300.0, 5000.0
POSITION_GAIN = 2 * math.pi * 5
POSITION_COMMAND_RPM = 400.0
POSITION_SPEED_BW_HZ = 20
RPM = 2 * math.pi / 60          # rad/s per rpm


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class SimTransport(Transport):
    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock

    def open(self) -> str:
        self._t0 = self._clock()
        self._ms = 0
        self._seq = 0
        self._adc = False
        self._log: List[str] = []
        self._state = "IDLE"
        self._mode = ""
        self._run_at = 0
        self._target = 0            # rpm or degrees, as commanded
        self._command = 0.0         # rad/s
        self._plan = [0.0, 0.0]     # rad, rad/s
        self._zero = 0.0
        self._iq_ma, self._ramp = IQ_LIMIT_MA[2], RAMP_RPM_S[2]
        self._bandwidth = BANDWIDTH_HZ[2]
        self._angle, self._speed, self._iq = 1.0, 0.0, 0.0
        self._line("I", "main", "demo board start")
        return "演示：电脑上的仿真电机，不连接板子"

    def close(self) -> None:
        pass

    # -- stream ---------------------------------------------------------------

    def read_scope(self) -> bytes:
        due = int((self._clock() - self._t0) * 1000)
        out = bytearray()
        while self._ms < due:
            self._ms += 1
            self._step()
            if self._adc:
                if self._seq % 100 == 0:
                    out += encode_meta(PERIOD_US, NAMES)
                out += encode_data(self._seq, self._frame())
                self._seq += 1
        return bytes(out)

    def _frame(self) -> List[float]:
        count = math.floor(self._angle / (2 * math.pi) * ENCODER_COUNTS)
        theta_e = (count * POLE_PAIRS * 2 * math.pi / ENCODER_COUNTS - ELEC_ZERO) % (2 * math.pi)
        noise = 0.002 * math.sin(self._ms * 1.7)
        ud = uq = 0.0
        if self._state == "RUN":
            uq = RS * self._iq + POLE_PAIRS * self._speed * FLUX + noise
            ud = -POLE_PAIRS * self._speed * 0.00076 * self._iq + noise
        ia = -self._iq * math.sin(theta_e)
        ib = -self._iq * math.sin(theta_e - 2 * math.pi / 3)
        return [ia, ib, theta_e if self._state == "RUN" else 0.0, theta_e, noise, self._iq + noise, ud, uq]

    # -- motor ----------------------------------------------------------------

    def _step(self) -> None:
        if self._state == "CALIB" and self._ms >= self._run_at:
            self._state = "RUN"
            self._command = self._speed
            self._zero = self._angle
            self._plan = [0.0, self._speed]
        self._iq = 0.0
        if self._state == "RUN":
            before = self._command
            self._command = self._outer_loop()
            wanted = (self._command - before) / DT + 2 * math.pi * self._bandwidth * (self._command - self._speed)
            friction = FRICTION_A * math.tanh(self._speed / 0.5)
            self._iq = _clamp(wanted * INERTIA / KT + friction, self._iq_ma / 1000)
        torque = (self._iq - FRICTION_A * math.tanh(self._speed / 0.5)) * KT
        self._speed += torque / INERTIA * DT
        if self._state != "RUN" and abs(self._speed) < 0.5:
            self._speed = 0.0
        self._angle += self._speed * DT

    def _outer_loop(self) -> float:
        if self._mode == "speed":
            return self._command + _clamp(self._target * RPM - self._command, self._ramp * RPM * DT)
        accel = PLAN_RPM_S * RPM
        left = math.radians(self._target) - self._plan[0]
        wanted = math.copysign(min(PLAN_RPM * RPM, math.sqrt(2 * accel * abs(left))), left)
        self._plan[1] += _clamp(wanted - self._plan[1], accel * DT)
        if abs(left) < accel * DT * DT and abs(self._plan[1]) < 2 * accel * DT:
            self._plan = [math.radians(self._target), 0.0]
        else:
            self._plan[0] += self._plan[1] * DT
        lag = self._plan[0] - (self._angle - self._zero)
        return _clamp(self._plan[1] + POSITION_GAIN * lag, POSITION_COMMAND_RPM * RPM)

    # -- console --------------------------------------------------------------

    def read_log(self) -> bytes:
        text, self._log = "".join(self._log), []
        return text.encode()

    def _line(self, level: str, tag: str, text: str) -> None:
        ms = self._ms
        self._log.append(f"[{ms // 1000:5d}.{ms % 1000:03d}] {level}/{tag}: {text}\r\n")

    def write_command(self, line: str) -> None:
        words = line.split()
        if words[:1] != ["motor"]:
            self._line("W", "console", f"unknown command: {line.strip()}")
            return
        text = " ".join(words[1:])
        error = self._run(words[1:])
        if error:
            self._line("W", "motor", f"{text} rejected: {error}")
            self._line("W", "console", f"command failed: {line.strip()}")
        elif text != "clear":
            self._status()

    def _run(self, words: List[str]) -> str:
        name, args = (words[0], words[1:]) if words else ("", [])
        if name == "":
            return ""
        if name == "stop":
            self._state = "IDLE"
            return ""
        if words == ["adc", "on"]:
            self._adc = True
            return ""
        if name == "clear":
            return "requires FAULT with no pending request (MOTORCTRL -16)"
        try:
            values = [int(a) for a in args]
        except ValueError:
            return "demo board: bad argument"
        if name == "limit" and values:
            if self._state != "IDLE":
                return "requires IDLE with no pending request (MOTORCTRL -10)"
            self._iq_ma = values[0]
            self._ramp = values[1] if len(values) > 1 else RAMP_RPM_S[2]
            return ""
        if name in ("speed", "pos") and values:
            return self._start(name, values)
        return "the demo board only knows speed, pos, limit, stop and adc on"

    def _start(self, name: str, values: List[int]) -> str:
        if name == "speed" and abs(values[0]) > SPEED_MAX_RPM:
            return "rpm beyond MOTORCTRL_SPEED_MAX_RPM (MOTORCTRL -29)"
        if name == "pos" and abs(values[0]) > POSITION_MAX_DEG:
            return "degrees beyond MOTORCTRL_POS_MAX_DEG (MOTORCTRL -31)"
        running = self._state != "IDLE"
        if running and (name != self._mode or len(values) > 1):
            return "requires IDLE with no pending request (MOTORCTRL -10)"
        self._target = values[0]
        if not running:
            self._adc = True
            self._mode = name
            self._state = "CALIB"
            self._run_at = self._ms + START_MS
            self._bandwidth = POSITION_SPEED_BW_HZ if name == "pos" else (values[1] if len(values) > 1 else BANDWIDTH_HZ[2])
        if name == "speed":
            self._line("I", "motor", f"speed target {values[0]} rpm, until stop or a trip")
        else:
            self._line("I", "motor", f"position target {values[0]} deg from the start angle, until stop or a trip")
        return ""

    def _status(self) -> None:
        self._line("I", "motorctrl", f"state={self._state} fault=0x00 feedforward=on lead=on")
        self._line("I", "motorctrl", f"speed loop: iq limit {self._iq_ma} mA, ramp {self._ramp} rpm/s")
        if self._state == "RUN" and self._mode == "speed":
            self._line("I", "motorctrl", f"speed target={self._target} command={self._command / RPM:.0f} "
                       f"measured={self._speed / RPM:.0f} rpm, iq reference={self._iq * 1000:.0f} mA")
        if self._state == "RUN" and self._mode == "pos":
            measured = math.degrees(self._angle - self._zero)
            self._line("I", "motorctrl", f"position target={self._target * 1000} plan={math.degrees(self._plan[0]) * 1000:.0f} "
                       f"measured={measured * 1000:.0f} mdeg, iq reference={self._iq * 1000:.0f} mA")
        self._line("I", "motor", "VBUS=12000 mV")
