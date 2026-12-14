"""Measure what the RTT link can carry, against the App focdebug test signal.

    .venv/bin/python -m msupper.bench stream  --seconds 20      # 1 kHz averaged stream
    .venv/bin/python -m msupper.bench flood   --seconds 10      # link throughput ceiling
    .venv/bin/python -m msupper.bench capture --count 10 --out bench_out

Close the GUI, Ozone and any other J-Link client first: one probe, one tool.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from pathlib import Path
from typing import Callable, List, Optional

import numpy as np

from .capture import Capture, CaptureAssembler
from .protocol import SEQ_MODULO, CaptureMetaFrame, DataFrame, FrameParser, MetaFrame
from .transport import RttTransport

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ELF = REPO_ROOT / "App" / "build" / "debug" / "app.elf"
HALF_SEQ = SEQ_MODULO // 2
# Mirror of App/User/app/motorlib/focdebug.h
RL_R_OHM = 2.55
RL_L_H = 0.0009
SETTLE_S = 1.0
REPLY_S = 0.5
CAPTURE_TIMEOUT_S = 5.0
KB = 1024.0


class Link:
    """RTT transport plus parser, seq bookkeeping and MCU log echo."""

    def __init__(self, args: argparse.Namespace) -> None:
        elf = args.elf or (str(DEFAULT_ELF) if DEFAULT_ELF.exists() else None)
        self.transport = RttTransport(args.address, args.device, elf_path=elf)
        print(self.transport.open())
        self.poll_s = args.poll_ms / 1000.0
        self.parser = FrameParser()
        self.captures = CaptureAssembler()
        self.done: List[Capture] = []
        self.meta: Optional[MetaFrame] = None
        self.cap_meta_time: Optional[float] = None
        self._log_tail = ""
        self.log_lines: List[str] = []
        self.reset_counters()

    def reset_counters(self) -> None:
        self.bytes = 0
        self.frames = 0
        self.drops = 0
        self.last_seq: Optional[int] = None
        self.per_second: List[int] = []
        self._second_start = time.monotonic()
        self._second_frames = 0
        self.crc_start = self.parser.stats.crc_errors

    def command(self, line: str) -> None:
        print(f"  > {line}")
        self.transport.write_command(line)

    def pump(self, seconds: float, until: Optional[Callable[[], bool]] = None) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._poll()
            if until is not None and until():
                return True
            time.sleep(self.poll_s)
        return False

    def _poll(self) -> None:
        data = self.transport.read_scope()
        now = time.monotonic()
        if data:
            self.bytes += len(data)
            frames = self.parser.feed(data)
            for frame in frames:
                if isinstance(frame, DataFrame):
                    self._count(frame.seq)
                elif isinstance(frame, MetaFrame):
                    self.meta = frame
                elif isinstance(frame, CaptureMetaFrame):
                    self.cap_meta_time = now
            self.done += self.captures.feed(frames)
        while now - self._second_start >= 1.0:
            self.per_second.append(self._second_frames)
            self._second_frames = 0
            self._second_start += 1.0
        raw = self.transport.read_log()
        if raw:
            self._log_tail += raw.decode("utf-8", "replace")
            *lines, self._log_tail = self._log_tail.split("\n")
            for line in lines:
                line = line.rstrip("\r")
                if line:
                    self.log_lines.append(line)
                    print(f"  mcu| {line}")

    def _count(self, seq: int) -> None:
        self.frames += 1
        self._second_frames += 1
        if self.last_seq is not None:
            step = (seq - self.last_seq) % SEQ_MODULO
            if 1 < step < HALF_SEQ:
                self.drops += step - 1
        self.last_seq = seq

    @property
    def crc_errors(self) -> int:
        return self.parser.stats.crc_errors - self.crc_start

    def close(self) -> None:
        self.transport.close()


def run_stream(link: Link, args: argparse.Namespace) -> None:
    link.command("foc flood off")
    link.command("foc scope on")
    link.pump(SETTLE_S)
    link.reset_counters()
    start = time.monotonic()
    link.pump(args.seconds)
    elapsed = time.monotonic() - start
    frames, drops, total, crc = link.frames, link.drops, link.bytes, link.crc_errors
    link.command("foc scope")
    link.pump(REPLY_S)

    seconds = link.per_second[1:] or link.per_second
    meta = link.meta
    print("\n== 1 kHz 连续流 ==")
    if meta is not None:
        print(f"通道 {','.join(meta.names)}，周期 {meta.period_us} us")
    print(f"时长 {elapsed:.1f} s，帧 {frames}，平均 {frames / elapsed:.1f} 帧/s，"
          f"{total / elapsed / KB:.1f} KB/s")
    if seconds:
        print(f"每秒帧数 最少 {min(seconds)} 最多 {max(seconds)}")
    print(f"丢帧 {drops}，校验错误 {crc}")


def run_flood(link: Link, args: argparse.Namespace) -> None:
    link.command("foc flood on")
    link.pump(SETTLE_S)
    link.reset_counters()
    start = time.monotonic()
    link.pump(args.seconds)
    elapsed = time.monotonic() - start
    # Counted before "flood off": the stream then restarts into a full buffer and drops a few
    frames, drops, total, crc = link.frames, link.drops, link.bytes, link.crc_errors
    link.command("foc flood off")
    link.pump(REPLY_S)
    print(f"\n== 链路压满（主机轮询 {args.poll_ms:g} ms）==")
    print(f"时长 {elapsed:.1f} s，收到 {total / KB:.0f} KB，吞吐 {total / elapsed / KB:.1f} KB/s，帧 {frames}")
    print(f"丢帧 {drops}（压满时固件只在有空间时写，应为 0），校验错误 {crc}")


def check_capture(cap: Capture) -> dict:
    """Compare the captured RL step with the exact solution."""
    u = cap.channel("u")
    i = cap.channel("i")
    k0 = cap.trigger
    u_new = u[k0]
    i0 = i[k0]
    tau = RL_L_H / RL_R_OHM
    k = np.arange(len(i) - k0)
    i_inf = u_new / RL_R_OHM
    expected = i_inf + (i0 - i_inf) * np.exp(-k * cap.period_s / tau)
    err = float(np.max(np.abs(i[k0:] - expected)))
    step_ok = abs(u[k0 - 1] - u_new) > 0.5 and np.all(u[:k0] == u[0]) and np.all(u[k0:] == u_new)
    # 10-90 % rise time of the response
    span = i_inf - i0
    frac = (i[k0:] - i0) / span if span else np.zeros(len(k))
    t10 = np.argmax(frac >= 0.1) * cap.period_s
    t90 = np.argmax(frac >= 0.9) * cap.period_s
    theta = cap.channel("theta")
    dtheta = np.diff(np.unwrap(theta))
    return {
        "step_ok": bool(step_ok), "u": float(u_new), "err_a": err,
        "rise_ms": (t90 - t10) * 1e3, "rise_ideal_ms": tau * math.log(9) * 1e3,
        "dtheta_ok": bool(np.allclose(dtheta, dtheta.mean(), atol=1e-3)),
    }


def save_capture(cap: Capture, out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"capture_{cap.cap_id}"
    with open(stem.with_suffix(".csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", *cap.names])
        for col in range(cap.values.shape[1]):
            w.writerow([f"{cap.t[col] * 1e3:.3f}", *(f"{v:.5g}" for v in cap.values[:, col])])
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    import pyqtgraph as pg
    import pyqtgraph.exporters
    from PyQt6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication(sys.argv[:1])
    pg.setConfigOptions(antialias=True, background="w", foreground="k")
    win = pg.GraphicsLayoutWidget()
    win.resize(1400, 900)
    t_ms = cap.t * 1e3
    p1 = win.addPlot(title=f"capture {cap.cap_id}: RL step, 20 kHz ({cap.period_s * 1e6:.0f} us/pt)")
    p1.addLegend()
    p1.plot(t_ms, cap.channel("i") * 1e3, pen=pg.mkPen("#FF3B30", width=2), symbol="o", symbolSize=4,
            symbolBrush="#FF3B30", name="i (mA)")
    p1.plot(t_ms, cap.channel("u") * 100, pen=pg.mkPen("#007AFF", width=2), name="u (x100 V)")
    p1.setXRange(-1, 3)
    p1.setLabel("bottom", "t", units="ms")
    win.nextRow()
    p2 = win.addPlot(title="whole capture: duty a/b/c")
    for name, color in (("da", "#FF9500"), ("db", "#34C759"), ("dc", "#AF52DE")):
        p2.plot(t_ms, cap.channel(name), pen=pg.mkPen(color, width=1.5))
    p2.setLabel("bottom", "t", units="ms")
    win.show()      # lay the plots out before exporting
    app.processEvents()
    pg.exporters.ImageExporter(win.scene()).export(str(stem.with_suffix(".png")))
    print(f"已保存 {stem.with_suffix('.csv')} 和 .png")


def run_capture(link: Link, args: argparse.Namespace) -> None:
    link.command("foc flood off")
    link.command("foc scope on")
    link.pump(SETTLE_S)
    link.reset_counters()
    rows = []
    for _ in range(args.count):
        link.done.clear()
        link.cap_meta_time = None
        sent = time.monotonic()
        link.command("foc step")
        if not link.pump(CAPTURE_TIMEOUT_S, until=lambda: bool(link.done)):
            print("  超时：没有收到完整的抓取")
            continue
        finished = time.monotonic()
        cap = link.done[-1]
        first = link.cap_meta_time or sent
        rows.append((cap, finished - sent, finished - first, check_capture(cap)))
        link.pump(0.2)
    link.command("foc cap")
    link.pump(REPLY_S)

    print("\n== 20 kHz 触发抓取 ==")
    for cap, total, upload, chk in rows:
        print(f"#{cap.cap_id}: {cap.values.shape[1]} 点 x {len(cap.names)} 通道，触发在 {cap.trigger}；"
              f"命令到收完 {total * 1e3:.0f} ms，其中上传 {upload * 1e3:.0f} ms；"
              f"u→{chk['u']:.0f} V 阶跃{'对' if chk['step_ok'] else '错'}，"
              f"i 与解析解最大误差 {chk['err_a'] * 1e3:.3f} mA，"
              f"上升时间 {chk['rise_ms']:.2f} ms（理论 {chk['rise_ideal_ms']:.2f}），"
              f"θ 步长{'均匀' if chk['dtheta_ok'] else '不均匀'}")
    print(f"完成 {len(rows)}/{args.count}，不完整 {link.captures.incomplete}，"
          f"孤立帧 {link.captures.orphan_frames}，校验错误 {link.crc_errors}")
    print(f"同时运行的 1 kHz 流：帧 {link.frames}，丢帧 {link.drops}")
    if rows and args.out:
        save_capture(rows[-1][0], Path(args.out))


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="msupper.bench", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--address", default="127.0.0.1:19020", help="J-Link 远程地址，空字符串 = USB")
    ap.add_argument("--device", default="STM32G431CB")
    ap.add_argument("--elf", default=None, help="取 _SEGGER_RTT 地址用，默认 App/build/debug/app.elf")
    ap.add_argument("--poll-ms", type=float, default=5.0, help="主机轮询间隔，和上位机一致为 5")
    sub = ap.add_subparsers(dest="mode", required=True)
    s = sub.add_parser("stream")
    s.add_argument("--seconds", type=float, default=20.0)
    f = sub.add_parser("flood")
    f.add_argument("--seconds", type=float, default=10.0)
    c = sub.add_parser("capture")
    c.add_argument("--count", type=int, default=10)
    c.add_argument("--out", default=None, help="保存最后一次抓取的 CSV 和 PNG 的目录")
    args = ap.parse_args(argv)

    link = Link(args)
    try:
        {"stream": run_stream, "flood": run_flood, "capture": run_capture}[args.mode](link, args)
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
