"""Links that carry scope frames, log text and console commands.

Every transport is used from one worker thread only.
"""

from __future__ import annotations

import math
import os
import struct
import time
from abc import ABC, abstractmethod
from typing import List, Optional

from .protocol import encode_data, encode_meta

RTT_LOG_CHANNEL = 0
RTT_SCOPE_CHANNEL = 1
RTT_CONSOLE_CHANNEL = 0
RTT_READ_CHUNK = 4096
RTT_SEARCH_TIMEOUT_S = 10.0
JLINK_LIB_CANDIDATES = (
    "/opt/SEGGER/JLink/libjlinkarm.so",
    "C:/Program Files/SEGGER/JLink/JLink_x64.dll",
)


class TransportError(RuntimeError):
    pass


class Transport(ABC):
    @abstractmethod
    def open(self) -> str:
        """Connect; return a one-line description of what was connected."""

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def read_scope(self) -> bytes: ...

    @abstractmethod
    def read_log(self) -> bytes: ...

    @abstractmethod
    def write_command(self, line: str) -> None: ...


def find_elf_symbol(path: str, name: str) -> Optional[int]:
    """Address of a symbol in a 32-bit little-endian ELF, or None."""
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError:
        return None
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        return None
    shoff, = struct.unpack_from("<I", data, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", data, 0x2E)
    sections = [struct.unpack_from("<IIIIIIIIII", data, shoff + i * shentsize) for i in range(shnum)]
    target = name.encode()
    for sh in sections:
        if sh[1] != 2:  # SHT_SYMTAB
            continue
        strtab = sections[sh[6]]
        str_off = strtab[4]
        for off in range(sh[4], sh[4] + sh[5], 16):
            st_name, st_value = struct.unpack_from("<II", data, off)
            end = data.index(b"\0", str_off + st_name)
            if data[str_off + st_name:end] == target:
                return st_value
    return None


class RttTransport(Transport):
    """SEGGER J-Link RTT: up 1 = scope, up 0 = log, down 0 = console."""

    def __init__(self, address: str, device: str, speed_khz: int = 4000,
                 elf_path: Optional[str] = None) -> None:
        self.address = address.strip()
        self.device = device.strip()
        self.speed_khz = speed_khz
        self.elf_path = elf_path
        self._jlink = None

    def open(self) -> str:
        try:
            import pylink
        except ImportError as exc:
            raise TransportError("缺少 pylink-square，请先安装 requirements.txt") from exc

        lib = None
        for path in JLINK_LIB_CANDIDATES:
            if os.path.exists(path):
                lib = pylink.library.Library(path)
                break
        jlink = pylink.JLink(lib=lib) if lib else pylink.JLink()
        try:
            if self.address:
                jlink.open(ip_addr=self.address)
            else:
                jlink.open()
            jlink.set_tif(pylink.enums.JLinkInterfaces.SWD)
            jlink.connect(self.device, speed=self.speed_khz)
            block = find_elf_symbol(self.elf_path, "_SEGGER_RTT") if self.elf_path else None
            jlink.rtt_start(block)
            self._wait_rtt(jlink)
        except Exception as exc:
            try:
                jlink.close()
            except Exception:
                pass
            raise TransportError(f"J-Link 连接失败：{exc}") from exc
        self._jlink = jlink
        where = self.address or "USB"
        how = f"控制块 0x{block:08X}" if block else "自动搜索控制块"
        return f"J-Link {where} · {self.device} · {how}"

    @staticmethod
    def _wait_rtt(jlink) -> None:
        deadline = time.monotonic() + RTT_SEARCH_TIMEOUT_S
        while True:
            try:
                if jlink.rtt_get_num_up_buffers() > RTT_SCOPE_CHANNEL:
                    return
            except Exception:
                pass
            if time.monotonic() > deadline:
                raise TransportError("找不到 RTT 控制块或 scope 通道（固件是否已烧录？）")
            time.sleep(0.1)

    def close(self) -> None:
        jlink, self._jlink = self._jlink, None
        if jlink is None:
            return
        for step in (jlink.rtt_stop, jlink.close):
            try:
                step()
            except Exception:
                pass

    def _read(self, channel: int) -> bytes:
        out = bytearray()
        while True:
            chunk = self._jlink.rtt_read(channel, RTT_READ_CHUNK)
            out += bytes(chunk)
            if len(chunk) < RTT_READ_CHUNK:
                return bytes(out)

    def read_scope(self) -> bytes:
        return self._read(RTT_SCOPE_CHANNEL)

    def read_log(self) -> bytes:
        return self._read(RTT_LOG_CHANNEL)

    def write_command(self, line: str) -> None:
        data = list((line.rstrip("\r\n") + "\n").encode("utf-8"))
        while data:
            n = self._jlink.rtt_write(RTT_CONSOLE_CHANNEL, data)
            data = data[n:]
            if data:
                time.sleep(0.005)


class DemoTransport(Transport):
    """Synthetic board for trying the UI without hardware."""

    NAMES = ("theta", "da", "db", "dc", "ia", "ib")
    PERIOD_US = 1000
    ELEC_HZ = 2.0

    def __init__(self) -> None:
        self._t0 = 0.0
        self._seq = 0
        self._last_beat = 0
        self._log: List[str] = []

    def open(self) -> str:
        self._t0 = time.monotonic()
        self._seq = 0
        self._last_beat = 0
        self._log = ["[    0.000] I/main: demo board start\r\n"]
        return "演示数据 · 1 kHz · 6 通道"

    def close(self) -> None:
        pass

    def _sample(self, seq: int) -> List[float]:
        t = seq * self.PERIOD_US * 1e-6
        theta = (2 * math.pi * self.ELEC_HZ * t) % (2 * math.pi)
        ua = math.cos(theta + math.pi / 2)
        ub = math.cos(theta + math.pi / 2 - 2 * math.pi / 3)
        uc = math.cos(theta + math.pi / 2 + 2 * math.pi / 3)
        u0 = -0.5 * (max(ua, ub, uc) + min(ua, ub, uc))
        k = 0.9 / math.sqrt(3)  # duties span 0.05..0.95
        noise = 0.02 * math.sin(2 * math.pi * 97 * t)
        return [theta, 0.5 + k * (ua + u0), 0.5 + k * (ub + u0), 0.5 + k * (uc + u0),
                0.3 * ua + noise, 0.3 * ub - noise]

    def read_scope(self) -> bytes:
        due = int((time.monotonic() - self._t0) * 1e6 / self.PERIOD_US)
        out = bytearray()
        while self._seq < due:
            if self._seq % 100 == 0:
                out += encode_meta(self.PERIOD_US, self.NAMES)
            out += encode_data(self._seq, self._sample(self._seq))
            self._seq += 1
        return bytes(out)

    def read_log(self) -> bytes:
        now_ms = int((time.monotonic() - self._t0) * 1000)
        while now_ms - self._last_beat >= 1000:
            self._last_beat += 1000
            s = self._last_beat
            self._log.append(f"[{s // 1000:5d}.{s % 1000:03d}] I/system: alive, uptime {s} ms\r\n")
        text, self._log = "".join(self._log), []
        return text.encode()

    def write_command(self, line: str) -> None:
        now_ms = int((time.monotonic() - self._t0) * 1000)
        stamp = f"[{now_ms // 1000:5d}.{now_ms % 1000:03d}]"
        cmd = line.strip()
        if cmd == "help":
            reply = ["help  Show all registered commands", "foc   FOC math (demo has no real board)"]
        else:
            reply = [f"demo: '{cmd}' received, no real board attached"]
        self._log += [f"{stamp} I/console: {r}\r\n" for r in reply]
