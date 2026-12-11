"""Scope frame protocol, see Shared/Docum/scope.md.

Frame: A5 5A | type | len | payload[len] | crc16 (little-endian).
CRC-16/CCITT-FALSE over type, len and payload.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple, Union

SYNC0 = 0xA5
SYNC1 = 0x5A
TYPE_DATA = 0x01
TYPE_META = 0x02
HEADER_BYTES = 4
CRC_BYTES = 2
PAYLOAD_MAX = 250
SEQ_BYTES = 4
VALUE_BYTES = 4
META_FIXED_BYTES = 5
MAX_CHANNELS = 8
SEQ_MODULO = 1 << 32


def _make_crc_table() -> List[int]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
        table.append(crc)
    return table


_CRC_TABLE = _make_crc_table()


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE."""
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC_TABLE[((crc >> 8) ^ b) & 0xFF]
    return crc


def _frame(frame_type: int, payload: bytes) -> bytes:
    if len(payload) > PAYLOAD_MAX:
        raise ValueError("payload too long")
    body = bytes((frame_type, len(payload))) + payload
    return bytes((SYNC0, SYNC1)) + body + struct.pack("<H", crc16(body))


def encode_data(seq: int, values: Sequence[float]) -> bytes:
    if not 1 <= len(values) <= MAX_CHANNELS:
        raise ValueError("1..8 channels")
    payload = struct.pack("<I", seq % SEQ_MODULO) + struct.pack(f"<{len(values)}f", *values)
    return _frame(TYPE_DATA, payload)


def encode_meta(period_us: int, names: Sequence[str]) -> bytes:
    if not 1 <= len(names) <= MAX_CHANNELS:
        raise ValueError("1..8 channels")
    text = ",".join(names).encode("ascii")
    return _frame(TYPE_META, struct.pack("<IB", period_us, len(names)) + text)


@dataclass(frozen=True)
class DataFrame:
    seq: int
    values: Tuple[float, ...]


@dataclass(frozen=True)
class MetaFrame:
    period_us: int
    names: Tuple[str, ...]


Frame = Union[DataFrame, MetaFrame]


@dataclass
class ParserStats:
    frames: int = 0
    crc_errors: int = 0
    bad_frames: int = 0


@dataclass
class FrameParser:
    """Incremental parser: feed() any byte chunks, get whole frames back."""

    stats: ParserStats = field(default_factory=ParserStats)
    _buf: bytearray = field(default_factory=bytearray)

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> List[Frame]:
        self._buf += data
        out: List[Frame] = []
        buf = self._buf
        pos = 0
        n = len(buf)
        while True:
            start = buf.find(bytes((SYNC0, SYNC1)), pos)
            if start < 0:
                # Keep a trailing A5 that may be the first half of a sync word
                pos = n - 1 if n and buf[-1] == SYNC0 else n
                break
            if n - start < HEADER_BYTES:
                pos = start
                break
            length = buf[start + 3]
            if length > PAYLOAD_MAX:
                self.stats.crc_errors += 1
                pos = start + 1
                continue
            total = HEADER_BYTES + length + CRC_BYTES
            if n - start < total:
                pos = start
                break
            body = bytes(buf[start + 2:start + HEADER_BYTES + length])
            (crc,) = struct.unpack_from("<H", buf, start + HEADER_BYTES + length)
            if crc16(body) != crc:
                self.stats.crc_errors += 1
                pos = start + 1
                continue
            frame = self._decode(body[0], body[2:])
            if frame is not None:
                self.stats.frames += 1
                out.append(frame)
            pos = start + total
        del buf[:pos]
        return out

    def _decode(self, frame_type: int, payload: bytes) -> Optional[Frame]:
        if frame_type == TYPE_DATA:
            count, rem = divmod(len(payload) - SEQ_BYTES, VALUE_BYTES)
            if len(payload) < SEQ_BYTES + VALUE_BYTES or rem or count > MAX_CHANNELS:
                self.stats.bad_frames += 1
                return None
            (seq,) = struct.unpack_from("<I", payload)
            return DataFrame(seq, struct.unpack_from(f"<{count}f", payload, SEQ_BYTES))
        if frame_type == TYPE_META:
            if len(payload) < META_FIXED_BYTES:
                self.stats.bad_frames += 1
                return None
            period_us, count = struct.unpack_from("<IB", payload)
            names = tuple(payload[META_FIXED_BYTES:].decode("ascii", "replace").split(","))
            if count == 0 or count > MAX_CHANNELS or len(names) != count or period_us == 0:
                self.stats.bad_frames += 1
                return None
            return MetaFrame(period_us, names)
        # Unknown type with a valid CRC: skip the whole frame
        return None
