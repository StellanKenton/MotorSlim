"""Console commands of the App "motor" module and the log lines it answers with.

No Qt in here. The limits mirror App/User/app/motorlib/motorctrlcfg.h; the firmware checks
them again, so a mismatch ends in a "rejected" line and not in a wrong movement.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional, Tuple

MODE_SPEED = "speed"
MODE_POSITION = "position"

SPEED_MAX_RPM = 700             # MOTORCTRL_SPEED_MAX_RPM
POSITION_MAX_DEG = 3600         # MOTORCTRL_POS_MAX_DEG
IQ_LIMIT_MA = (50, 300, 100)    # min, max, default: MOTORCTRL_SPEED_IQ_*
RAMP_RPM_S = (1000, 50000, 5000)    # MOTORCTRL_SPEED_RAMP_*
BANDWIDTH_HZ = (5, 20, 10)      # MOTORCTRL_SPEED_BW_*
LOOSE_MOTOR_IQ_MA = 150         # Above this the motor has to be clamped (App README, motor limit)

CMD_STOP = "motor stop"
CMD_CLEAR = "motor clear"
CMD_STATUS = "motor"
CMD_ADC_ON = "motor adc on"     # Starts the 1 kHz stream, the outputs stay off

FAULT_TEXT = (                  # MOTORCTRL_FAULT_*, one entry per bit
    "U 相过流", "V 相过流", "W 相过流", "母线欠压", "母线过压",
    "状态机异常", "电压计算失败", "没有有效转子角", "超速", "I/F 失步",
)


def _check(name: str, value: int, low: int, high: int) -> int:
    if not low <= value <= high:
        raise ValueError(f"{name} 超出范围 {low} 到 {high}：{value}")
    return value


def target_command(mode: str, target: int) -> str:
    """New target for a loop that already runs in this mode."""
    if mode == MODE_SPEED:
        return f"motor speed {_check('转速', target, -SPEED_MAX_RPM, SPEED_MAX_RPM)}"
    if mode == MODE_POSITION:
        return f"motor pos {_check('位置', target, -POSITION_MAX_DEG, POSITION_MAX_DEG)}"
    raise ValueError(f"unknown mode {mode}")


def start_commands(mode: str, target: int, iq_ma: int, ramp_rpm_s: int, bandwidth_hz: int) -> List[str]:
    """Commands that start a loop from IDLE. Only the speed loop takes the ramp and the bandwidth."""
    _check("iq 上限", iq_ma, *IQ_LIMIT_MA[:2])
    _check("斜坡", ramp_rpm_s, *RAMP_RPM_S[:2])
    start = target_command(mode, target)
    if mode == MODE_SPEED:
        start += f" {_check('带宽', bandwidth_hz, *BANDWIDTH_HZ[:2])}"
    return [f"motor limit {iq_ma} {ramp_rpm_s}", start]


def fault_text(mask: int) -> str:
    names = [text for bit, text in enumerate(FAULT_TEXT) if mask & (1 << bit)]
    return f"0x{mask:02X} " + "、".join(names or ["未知故障"])


# -- log lines -----------------------------------------------------------------------


@dataclass(frozen=True)
class Accepted:
    """The firmware took a target (first start or change while running)."""

    mode: str
    target: int


@dataclass(frozen=True)
class OtherMode:
    """Another run mode was started from the console, e.g. motor torque."""


@dataclass(frozen=True)
class State:
    name: str       # IDLE, CALIB, CHARGE, RUN, FAULT
    fault: int


@dataclass(frozen=True)
class Running:
    """Status line of a loop in RUN. `measured` in rpm, or in degrees as the firmware counts them."""

    mode: str
    target: int
    measured: float


@dataclass(frozen=True)
class BusVoltage:
    volts: float


@dataclass(frozen=True)
class Cleared:
    pass


@dataclass(frozen=True)
class Refused:
    """A command that had no effect, a start that was given up or a refused clear."""

    text: str
    start_lost: bool = False


@dataclass(frozen=True)
class Failed:
    """The console's own line, follows a Refused or stands alone for a wrong argument."""

    text: str


_INT = r"(-?\d+)"
_PATTERNS: Tuple[Tuple["re.Pattern[str]", object], ...] = (
    (re.compile(rf"speed target {_INT} rpm, until"), lambda m: Accepted(MODE_SPEED, int(m[1]))),
    (re.compile(rf"position target {_INT} deg from"), lambda m: Accepted(MODE_POSITION, int(m[1]))),
    (re.compile(r"I/motor: .*\brequested\b"), lambda m: OtherMode()),
    (re.compile(r"state=([A-Z]+) fault=0x([0-9A-Fa-f]+)"), lambda m: State(m[1], int(m[2], 16))),
    (re.compile(rf"speed target={_INT} command={_INT} measured={_INT} rpm"),
     lambda m: Running(MODE_SPEED, int(m[1]), float(m[3]))),
    (re.compile(rf"position target={_INT} plan={_INT} measured={_INT} mdeg"),
     lambda m: Running(MODE_POSITION, round(int(m[1]) / 1000.0), int(m[3]) / 1000.0)),
    (re.compile(r"I/motor: VBUS=(\d+) mV"), lambda m: BusVoltage(int(m[1]) / 1000.0)),
    (re.compile(r"fault cleared to IDLE"), lambda m: Cleared()),
    (re.compile(r"((?:speed|pos) .*rejected: .*?) \(MOTORCTRL"), lambda m: Refused(m[1], True)),
    (re.compile(r"(start given up.*)"), lambda m: Refused(m[1], True)),
    (re.compile(r"(\S+.* rejected: .*?)(?: \(MOTORCTRL|$)"), lambda m: Refused(_message(m[1]))),
    (re.compile(r"((?:command failed|unknown command): .*)"), lambda m: Failed(m[1])),
)


def _message(text: str) -> str:
    """Drop the "[ 12.345] W/motor: " head of a log line."""
    return re.sub(r"^\[[^\]]*\]\s+\w/\w+:\s+", "", text)


def parse_line(line: str) -> Optional[object]:
    for pattern, build in _PATTERNS:
        match = pattern.search(line)
        if match:
            return build(match)
    return None


class LogParser:
    """Turns log text, cut at any place, into events."""

    def __init__(self) -> None:
        self._tail = ""

    def feed(self, text: str) -> List[object]:
        *lines, self._tail = (self._tail + text).split("\n")
        events = (parse_line(line.rstrip("\r")) for line in lines)
        return [event for event in events if event is not None]
