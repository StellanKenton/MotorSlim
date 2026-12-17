"""Wait for one 20 kHz capture from the App and save it as CSV + PNG.

    .venv/bin/python -m msupper.grab --command "motor cap" --out cap_out
    .venv/bin/python -m msupper.grab --out cap_out             # wait for a capture triggered on the MCU

Works with any channel set: names, scales and the trigger index come from the
CAP_META frame. Prints per-channel statistics (all points and the part before the
trigger) and the 1 kHz stream frames / drops seen while waiting.
Close the GUI, Ozone and any other J-Link client first: one probe, one tool.
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from pathlib import Path
from typing import List, Optional

import numpy as np

from .bench import REPLY_S, SETTLE_S, Link
from .capture import Capture

# Default categorical slot 1 (dataviz palette), one series per panel; grey for the trigger line
SERIES_COLOR = "#257de0"
TRIGGER_COLOR = "#666666"
PANEL_HEIGHT_PX = 170
PNG_WIDTH_PX = 1400


def summarize(cap: Capture) -> List[dict]:
    """Mean, standard deviation, min and max of every channel, whole capture and pre-trigger part."""
    rows = []
    for name, values in zip(cap.names, cap.values):
        pre = values[:cap.trigger] if cap.trigger > 0 else values
        rows.append({
            "name": name, "mean": float(values.mean()), "std": float(values.std()),
            "min": float(values.min()), "max": float(values.max()),
            "pre_mean": float(pre.mean()), "pre_std": float(pre.std()),
        })
    return rows


def write_csv(cap: Capture, path: Path) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", *cap.names])
        for col in range(cap.values.shape[1]):
            w.writerow([f"{cap.t[col] * 1e3:.3f}", *(f"{v:.6g}" for v in cap.values[:, col])])


def write_png(cap: Capture, path: Path) -> None:
    """One panel per channel (they have different units), shared time axis, trigger at t = 0."""
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    import pyqtgraph as pg
    import pyqtgraph.exporters
    from PyQt6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication(sys.argv[:1])
    pg.setConfigOptions(antialias=True, background="w", foreground="#191919")
    win = pg.GraphicsLayoutWidget()
    win.resize(PNG_WIDTH_PX, PANEL_HEIGHT_PX * len(cap.names) + 60)
    t_ms = cap.t * 1e3
    first = None
    for index, name in enumerate(cap.names):
        title = (f"capture {cap.cap_id}: {cap.values.shape[1]} points, "
                 f"{cap.period_s * 1e6:.0f} us/pt, trigger at t = 0") if index == 0 else None
        plot = win.addPlot(row=index, col=0, title=title)
        plot.plot(t_ms, cap.values[index], pen=pg.mkPen(SERIES_COLOR, width=2))
        plot.addLine(x=0.0, pen=pg.mkPen(TRIGGER_COLOR, width=1, style=pg.QtCore.Qt.PenStyle.DashLine))
        plot.setLabel("left", name)
        plot.getAxis("left").enableAutoSIPrefix(False)   # keep physical units, no "x0.001"
        plot.showGrid(x=True, y=True, alpha=0.1)
        if first is None:
            first = plot
        else:
            plot.setXLink(first)
        if index == len(cap.names) - 1:
            plot.setLabel("bottom", "t", units="ms")
    win.show()      # lay the plots out before exporting
    app.processEvents()
    pg.exporters.ImageExporter(win.scene()).export(str(path))


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="msupper.grab", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--address", default="127.0.0.1:19020", help="J-Link 远程地址，空字符串 = USB")
    ap.add_argument("--device", default="STM32G431CB")
    ap.add_argument("--elf", default=None, help="取 _SEGGER_RTT 地址用，默认 App/build/debug/app.elf")
    ap.add_argument("--poll-ms", type=float, default=5.0, help="主机轮询间隔，和上位机一致为 5")
    ap.add_argument("--command", default="", help="连上后发给 console 的命令（例如 \"motor cap\"）；空 = 只等")
    ap.add_argument("--timeout", type=float, default=10.0, help="等一次完整抓取的最长时间（s）")
    ap.add_argument("--after", default="foc scope", help="收完后再发的命令（打印丢帧和队列溢出）；空 = 不发")
    ap.add_argument("--out", default="cap_out", help="CSV 和 PNG 的目录")
    args = ap.parse_args(argv)

    link = Link(args)
    try:
        link.pump(SETTLE_S)
        link.reset_counters()
        link.done.clear()
        if args.command:
            link.command(args.command)
        start = time.monotonic()
        if not link.pump(args.timeout, until=lambda: bool(link.done)):
            print(f"超时：{args.timeout:g} s 内没有收到完整的抓取"
                  f"（不完整 {link.captures.incomplete}，孤立帧 {link.captures.orphan_frames}）")
            return 1
        elapsed = time.monotonic() - start
        cap = link.done[-1]
        if args.after:
            link.command(args.after)
            link.pump(REPLY_S)
    finally:
        link.close()

    print(f"\n== 抓取 #{cap.cap_id} ==")
    print(f"{cap.values.shape[1]} 点 x {len(cap.names)} 通道，{cap.period_s * 1e6:.0f} us/点，"
          f"触发在第 {cap.trigger} 点；命令到收完 {elapsed * 1e3:.0f} ms")
    print(f"{'通道':<8}{'均值':>12}{'标准差':>12}{'最小':>12}{'最大':>12}{'触发前均值':>14}{'触发前标准差':>14}")
    for row in summarize(cap):
        print(f"{row['name']:<8}{row['mean']:>12.5g}{row['std']:>12.5g}{row['min']:>12.5g}"
              f"{row['max']:>12.5g}{row['pre_mean']:>14.5g}{row['pre_std']:>14.5g}")
    print(f"同时收到的 1 kHz 流：帧 {link.frames}，丢帧 {link.drops}，校验错误 {link.crc_errors}")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"capture_{cap.cap_id}"
    write_csv(cap, stem.with_suffix(".csv"))
    write_png(cap, stem.with_suffix(".png"))
    print(f"已保存 {stem.with_suffix('.csv')} 和 .png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
