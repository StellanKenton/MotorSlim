"""Main window: connection sidebar, live plot with history overview, RTT console."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Dict, List, Optional, Set

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import QSettings, QSize, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QTextCursor
from PyQt6.QtWidgets import (QApplication, QFileDialog, QHBoxLayout, QLabel, QLineEdit,
                             QMainWindow, QPlainTextEdit, QPushButton, QScrollArea, QSplitter,
                             QVBoxLayout, QWidget)

from . import __version__
from .recording import SUFFIX as RECORDING_SUFFIX
from .recording import read_into, store_for
from .session import Session
from .store import DEFAULT_MEMORY_LIMIT, SampleStore, sample_at
from .theme import THEME, Palette, mono_font, qcolor, ui_font
from .transport import DemoTransport, RttTransport
from .widgets import (Card, ChannelRow, Dot, FormRow, SegmentedControl, StatRow,
                      section_header, separator)

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ELF = REPO_ROOT / "App" / "build" / "debug" / "app.elf"
DEFAULT_RECORD_DIR = Path.home() / "MotorSlim" / "recordings"
DEFAULT_ADDRESS = "127.0.0.1:19020"
DEFAULT_DEVICE = "STM32G431CB"
TIME_WINDOWS = (("1 s", 1.0), ("5 s", 5.0), ("10 s", 10.0), ("30 s", 30.0))
CACHE_CHOICES = (("1 分钟", 60.0), ("10 分钟", 600.0), ("60 分钟", 3600.0))
DEFAULT_CACHE_INDEX = 1
MODES = ("J-Link", "演示")
THEMES = ("浅色", "深色")
PLOT_FPS = 30
VALUE_HZ = 10
OVERVIEW_MS = 500
OVERVIEW_POINTS = 2000
OVERVIEW_HEIGHT = 78
CONSOLE_MAX_LINES = 3000
SIDEBAR_WIDTH = 330
MB = 1024 * 1024
X_CURSOR_START = (1 / 3, 2 / 3)    # fraction of the visible time span
Y_CURSOR_START = (0.25, 0.75)      # fraction of the visible value span
X_FRAC_LIMITS = (0.02, 0.98)
READOUT_MARGIN = 10


def fmt_duration(seconds: float) -> str:
    if seconds < 120:
        return f"{seconds:.0f} s"
    if seconds < 7200:
        return f"{seconds / 60:.1f} 分钟"
    return f"{seconds / 3600:.1f} 小时"


def fmt_bytes(n: int) -> str:
    return f"{n / MB:.1f} MB" if n >= MB else f"{n / 1024:.0f} KB"


def fmt_delta_t(dt: float) -> str:
    return f"{dt * 1e3:+.2f} ms" if abs(dt) < 1.0 else f"{dt:+.4f} s"


class PlotCard(Card):
    """Main plot plus a history overview whose region selects the main x-range."""

    navigated = pyqtSignal()

    def __init__(self) -> None:
        super().__init__(margins=12, spacing=6)
        self.plot = pg.PlotWidget()
        self.plot.hideButtons()
        self.plot.setMenuEnabled(False)
        self.plot.setClipToView(True)
        self.plot.setDownsampling(auto=True, mode="peak")
        self.plot.getPlotItem().layout.setContentsMargins(4, 8, 8, 4)
        self.plot.setLabel("bottom", "时间", units="s")
        self.plot.getViewBox().setAutoVisible(y=True)
        self.body.addWidget(self.plot, 1)

        self.overview = pg.PlotWidget()
        self.overview.hideButtons()
        self.overview.setMenuEnabled(False)
        self.overview.setMouseEnabled(x=False, y=False)
        self.overview.hideAxis("left")
        self.overview.setFixedHeight(OVERVIEW_HEIGHT)
        self.overview.getPlotItem().layout.setContentsMargins(4, 0, 8, 0)
        self.overview.setToolTip("全部缓存：拖动或拉伸选框查看任意时段")
        self.region = pg.LinearRegionItem(values=(0, 1))
        self.region.setZValue(10)
        self.overview.addItem(self.region)
        self.body.addWidget(self.overview)

        self.curves: Dict[str, pg.PlotDataItem] = {}
        self.ov_curves: Dict[str, pg.PlotDataItem] = {}
        self._sync = False

        # Measurement cursors: X lines follow the screen while live, stay put when paused
        self._t = np.empty(0)
        self._v = np.empty((0, 0), dtype=np.float32)
        self._hidden: Set[str] = set()
        self._x_on = False
        self._y_on = False
        self._follow = True
        self._placing = False
        self._x_frac = list(X_CURSOR_START)
        self.x_lines = [self._cursor(90, f"X{i + 1}") for i in range(2)]
        self.y_lines = [self._cursor(0, f"Y{i + 1}") for i in range(2)]
        self.readout = QLabel(self.plot)
        self.readout.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.readout.setTextFormat(Qt.TextFormat.RichText)
        self.readout.setFont(mono_font())
        self.readout.hide()
        self.plot.getViewBox().sigResized.connect(self._place_readout)
        self.region.sigRegionChanged.connect(self._on_region)
        self.plot.getViewBox().sigXRangeChanged.connect(self._on_main_range)
        THEME.changed.connect(self.retheme)
        self.retheme(THEME.palette)

    # -- theme ----------------------------------------------------------------

    def retheme(self, p: Palette) -> None:
        font = ui_font(9)
        for widget in (self.plot, self.overview):
            widget.setBackground(qcolor(p.card))
            for name in ("left", "bottom"):
                axis = widget.getAxis(name)
                axis.setPen(pg.mkPen(qcolor(p.separator)))
                axis.setTextPen(pg.mkPen(qcolor(p.label2)))
                axis.setTickFont(font)
                axis.label.setFont(font)
        self.plot.showGrid(x=True, y=True, alpha=p.plot_grid / 255)
        fill = qcolor(p.blue)
        fill.setAlpha(45)
        hover = qcolor(p.blue)
        hover.setAlpha(70)
        self.region.setBrush(fill)
        self.region.setHoverBrush(hover)
        for line in self.region.lines:
            line.setPen(pg.mkPen(qcolor(p.blue), width=2))
            line.setHoverPen(pg.mkPen(qcolor(p.blue), width=3))
        for i, curve in enumerate(self.curves.values()):
            curve.setPen(self._pen(p, i, 1.8))
        for i, curve in enumerate(self.ov_curves.values()):
            curve.setPen(self._pen(p, i, 1.0))
        label_fill = qcolor(p.card)
        label_fill.setAlpha(220)
        for line in self.x_lines + self.y_lines:
            line.setPen(pg.mkPen(qcolor(p.label2), width=1.5, style=Qt.PenStyle.DashLine))
            line.setHoverPen(pg.mkPen(qcolor(p.blue), width=2.5))
            line.label.setColor(qcolor(p.label))
            line.label.fill = pg.mkBrush(label_fill)
            line.label.update()
        c = qcolor(p.card)
        self.readout.setStyleSheet(
            f"QLabel {{ background: rgba({c.red()},{c.green()},{c.blue()},230); color: {p.label};"
            f" border: 1px solid {p.separator}; border-radius: 10px; padding: 6px 8px; }}")
        self._update_readout()

    @staticmethod
    def _pen(p: Palette, index: int, width: float) -> pg.QtGui.QPen:
        return pg.mkPen(qcolor(p.series[index % len(p.series)]), width=width)

    # -- content ----------------------------------------------------------------

    def set_channels(self, names: List[str]) -> None:
        for curve in self.curves.values():
            self.plot.removeItem(curve)
        for curve in self.ov_curves.values():
            self.overview.removeItem(curve)
        self.curves, self.ov_curves = {}, {}
        for i, name in enumerate(names):
            curve = self.plot.plot(pen=self._pen(THEME.palette, i, 1.8), name=name)
            curve.setClipToView(True)
            curve.setDownsampling(auto=True, method="peak")
            self.curves[name] = curve
            self.ov_curves[name] = self.overview.plot(pen=self._pen(THEME.palette, i, 1.0))

    @staticmethod
    def _fill(curves: Dict[str, pg.PlotDataItem], t: np.ndarray, v: np.ndarray,
              hidden: Set[str]) -> None:
        if len(t) == 0 or v.shape[0] != len(curves):
            for curve in curves.values():
                curve.setData([], [])
            return
        for i, (name, curve) in enumerate(curves.items()):
            visible = name not in hidden
            curve.setVisible(visible)
            if visible:
                curve.setData(t, v[i], connect="finite")

    def set_main(self, t: np.ndarray, v: np.ndarray, hidden: Set[str]) -> None:
        self._t, self._v, self._hidden = t, v, set(hidden)
        self._fill(self.curves, t, v, hidden)
        self._update_readout()

    def set_overview(self, t: np.ndarray, v: np.ndarray, hidden: Set[str]) -> None:
        self._fill(self.ov_curves, t, v, hidden)
        if len(t):
            span = max(float(t[-1] - t[0]), 1e-3)
            self.overview.setXRange(float(t[0]), float(t[0]) + span, padding=0)
            self.overview.enableAutoRange(axis="y")

    def set_view(self, x0: float, x1: float) -> None:
        """Programmatic range change: no `navigated` signal."""
        self._sync = True
        try:
            self.plot.setXRange(x0, x1, padding=0)
            self.region.setRegion((x0, x1))
            self.plot.enableAutoRange(axis="y")
        finally:
            self._sync = False
        if self._follow and self._x_on:
            self._place_x(x0, x1)

    def view(self) -> tuple:
        return tuple(self.plot.getViewBox().viewRange()[0])

    def set_channel_visible(self, name: str, visible: bool) -> None:
        for curves in (self.curves, self.ov_curves):
            if name in curves:
                curves[name].setVisible(visible)

    def _on_region(self) -> None:
        if self._sync:
            return
        self._sync = True
        try:
            self.plot.setXRange(*self.region.getRegion(), padding=0)
        finally:
            self._sync = False
        self.navigated.emit()

    # -- measurement cursors -------------------------------------------------------

    def _cursor(self, angle: int, name: str) -> pg.InfiniteLine:
        # X labels sit at the bottom, Y labels at the right: the readout owns the top left
        position = 0.04 if angle == 90 else 0.97
        line = pg.InfiniteLine(angle=angle, movable=True, label=name,
                               labelOpts={"position": position, "movable": False})
        line.setZValue(20)
        line.setVisible(False)
        self.plot.addItem(line, ignoreBounds=True)
        line.sigPositionChanged.connect(self._on_cursor_moved)
        return line

    def set_x_cursors(self, on: bool) -> None:
        self._x_on = on
        if on:
            self._x_frac = list(X_CURSOR_START)
            self._place_x(*self.view())
        for line in self.x_lines:
            line.setVisible(on)
        self._update_readout()

    def set_y_cursors(self, on: bool) -> None:
        self._y_on = on
        if on:
            y0, y1 = self.plot.getViewBox().viewRange()[1]
            for line, f in zip(self.y_lines, Y_CURSOR_START):
                line.setValue(y0 + f * (y1 - y0))
        for line in self.y_lines:
            line.setVisible(on)
        self._update_readout()

    def set_follow(self, follow: bool) -> None:
        """Live: X cursors keep their screen position. Paused: they keep their time."""
        if follow and not self._follow:
            self._x_frac = [self._frac_of(line.value()) for line in self.x_lines]
        self._follow = follow

    def _frac_of(self, x: float) -> float:
        x0, x1 = self.view()
        f = (x - x0) / max(x1 - x0, 1e-12)
        return min(X_FRAC_LIMITS[1], max(X_FRAC_LIMITS[0], f))

    def _place_x(self, x0: float, x1: float) -> None:
        self._placing = True
        try:
            for line, f in zip(self.x_lines, self._x_frac):
                line.setValue(x0 + f * (x1 - x0))
        finally:
            self._placing = False

    def _on_cursor_moved(self, line: pg.InfiniteLine) -> None:
        if not self._placing:
            for i, x_line in enumerate(self.x_lines):
                if line is x_line:
                    self._x_frac[i] = self._frac_of(line.value())
        self._update_readout()

    def _update_readout(self) -> None:
        if not (self._x_on or self._y_on):
            self.readout.hide()
            return
        p = THEME.palette
        head = f"<td style='color:{p.label2}' align='right'>"
        num = "<td align='right'>"
        rows: List[str] = []
        if self._x_on:
            a, b = (line.value() for line in self.x_lines)
            dt = b - a
            freq = f"{1.0 / abs(dt):.4g} Hz" if abs(dt) > 1e-12 else "—"
            rows.append(f"<tr><td></td>{head}X1</td>{head}X2</td>{head}Δ</td></tr>")
            rows.append(f"<tr><td>t</td>{num}{a:.4f} s</td>{num}{b:.4f} s</td>"
                        f"{num}{fmt_delta_t(dt)}</td></tr>")
            rows.append(f"<tr><td>1/Δt</td><td></td><td></td>{num}{freq}</td></tr>")
            va = sample_at(self._t, self._v, a)
            vb = sample_at(self._t, self._v, b)
            for i, name in enumerate(self.curves):
                if name in self._hidden or i >= self._v.shape[0]:
                    continue
                color = p.series[i % len(p.series)]
                ca = "—" if va is None else f"{float(va[i]):.4f}"
                cb = "—" if vb is None else f"{float(vb[i]):.4f}"
                cd = "—" if va is None or vb is None else f"{float(vb[i]) - float(va[i]):+.4f}"
                rows.append(f"<tr><td><span style='color:{color}'>●</span> {name}</td>"
                            f"{num}{ca}</td>{num}{cb}</td>{num}{cd}</td></tr>")
        if self._y_on:
            y1, y2 = (line.value() for line in self.y_lines)
            rows.append(f"<tr><td></td>{head}Y1</td>{head}Y2</td>{head}Δ</td></tr>")
            rows.append(f"<tr><td>y</td>{num}{y1:.4f}</td>{num}{y2:.4f}</td>"
                        f"{num}{y2 - y1:+.4f}</td></tr>")
        self.readout.setText("<table cellspacing='0' cellpadding='3'>" + "".join(rows) + "</table>")
        self.readout.adjustSize()
        self._place_readout()
        self.readout.show()

    def _place_readout(self, *_args) -> None:
        rect = self.plot.mapFromScene(self.plot.getViewBox().sceneBoundingRect()).boundingRect()
        self.readout.move(rect.left() + READOUT_MARGIN, rect.top() + READOUT_MARGIN)

    def _on_main_range(self, _vb, rng) -> None:
        if self._sync:
            return
        self._sync = True
        try:
            self.region.setRegion(rng)
        finally:
            self._sync = False
        self.navigated.emit()


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.settings = QSettings("MotorSlim", "Upper")
        self._cache_index = int(self.settings.value("cacheIndex", DEFAULT_CACHE_INDEX))
        self.store = self._new_store()
        self.session = Session(self.store)
        self.session.opened.connect(self._on_opened)
        self.session.failed.connect(self._on_failed)
        self.session.closed.connect(self._on_closed)
        self.session.log.connect(self._append_log)
        self._hidden: Set[str] = set(self.settings.value("hiddenChannels", [], list) or [])
        self._rows: Dict[str, ChannelRow] = {}
        self._store_version = -1
        self._paused = False
        self._replay: Optional[Path] = None
        self._last_samples = 0
        self._status_state = "idle"
        self._recording = False
        self._record_dir = Path(self.settings.value("recordDir", str(DEFAULT_RECORD_DIR)))

        self.setWindowTitle(f"MotorSlim 上位机 {__version__}")
        self.resize(self.settings.value("size", QSize(1440, 900)))
        root = QWidget(objectName="Root")
        self.setCentralWidget(root)
        lay = QHBoxLayout(root)
        lay.setContentsMargins(0, 0, 20, 20)
        lay.setSpacing(4)
        lay.addWidget(self._build_sidebar())
        lay.addLayout(self._build_main(), 1)

        theme = self.settings.value("theme", "dark" if THEME.system_is_dark() else "light")
        self.theme_seg.set_index(1 if theme == "dark" else 0, animate=False)
        THEME.apply(theme)

        self._timers = [
            QTimer(self, interval=1000 // PLOT_FPS, timeout=self._refresh_plot),
            QTimer(self, interval=1000 // VALUE_HZ, timeout=self._refresh_values),
            QTimer(self, interval=OVERVIEW_MS, timeout=self._refresh_overview),
            QTimer(self, interval=1000, timeout=self._refresh_stats),
        ]
        for timer in self._timers:
            timer.start()
        self._set_status("idle", "未连接")
        self._refresh_stats()

    def _new_store(self) -> SampleStore:
        return SampleStore(duration_s=CACHE_CHOICES[self._cache_index][1])

    # -- layout ----------------------------------------------------------------

    def _build_sidebar(self) -> QWidget:
        body = QWidget(objectName="SidebarBody")
        col = QVBoxLayout(body)
        col.setContentsMargins(20, 22, 16, 20)
        col.setSpacing(8)

        col.addWidget(QLabel("MotorSlim", objectName="LargeTitle"))
        col.addWidget(QLabel("上位机 · RTT 实时曲线", objectName="Secondary"))
        col.addSpacing(8)

        col.addWidget(section_header("连接"))
        conn = Card()
        self.mode_seg = SegmentedControl(MODES, 0)
        self.mode_seg.changed.connect(self._on_mode)
        conn.body.addWidget(self.mode_seg)
        self.addr_edit = QLineEdit(self.settings.value("address", DEFAULT_ADDRESS))
        self.addr_edit.setPlaceholderText("留空 = USB 直连")
        self.addr_edit.setToolTip("J-Link 远程服务器地址，格式 IP[:端口]；留空表示 USB 直连")
        conn.body.addWidget(FormRow("地址", self.addr_edit))
        self.dev_edit = QLineEdit(self.settings.value("device", DEFAULT_DEVICE))
        conn.body.addWidget(FormRow("芯片", self.dev_edit))
        self.connect_btn = QPushButton("连接", objectName="Primary")
        self.connect_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.connect_btn.clicked.connect(self._toggle_connection)
        conn.body.addWidget(self.connect_btn)
        status = QHBoxLayout()
        status.setSpacing(8)
        self.status_dot = Dot()
        status.addWidget(self.status_dot)
        self.status_label = QLabel(objectName="Secondary")
        self.status_label.setWordWrap(True)
        status.addWidget(self.status_label, 1)
        conn.body.addLayout(status)
        col.addWidget(conn)
        col.addSpacing(6)

        col.addWidget(section_header("通道"))
        self.channel_card = Card(spacing=3)
        self.channel_empty = QLabel("连接后显示固件上报的通道", objectName="Tertiary")
        self.channel_card.body.addWidget(self.channel_empty)
        col.addWidget(self.channel_card)
        col.addSpacing(6)

        col.addWidget(section_header("记录"))
        rec = Card(spacing=6)
        cache_row = QHBoxLayout()
        cache_row.addWidget(QLabel("缓存"))
        cache_row.addStretch(1)
        self.cache_seg = SegmentedControl([c for c, _ in CACHE_CHOICES], self._cache_index)
        self.cache_seg.setToolTip("内存里保留多长的历史，暂停后可回看")
        self.cache_seg.changed.connect(self._on_cache)
        cache_row.addWidget(self.cache_seg)
        rec.body.addLayout(cache_row)
        self.cache_label = QLabel(objectName="Secondary")
        self.cache_label.setWordWrap(True)
        rec.body.addWidget(self.cache_label)
        rec.body.addWidget(separator())
        self.record_label = QLabel("录制把数据流写入文件，时长不受缓存限制", objectName="Secondary")
        self.record_label.setWordWrap(True)
        rec.body.addWidget(self.record_label)
        buttons = QHBoxLayout()
        buttons.setSpacing(6)
        open_btn = QPushButton("打开录制…", objectName="Plain")
        open_btn.clicked.connect(self._open_recording)
        buttons.addWidget(open_btn)
        export_btn = QPushButton("导出 CSV", objectName="Plain")
        export_btn.clicked.connect(self._export_csv)
        buttons.addWidget(export_btn)
        buttons.addStretch(1)
        rec.body.addLayout(buttons)
        col.addWidget(rec)
        col.addSpacing(6)

        col.addWidget(section_header("统计"))
        stats = Card(spacing=4)
        self.stat_rate = StatRow("采样率")
        self.stat_period = StatRow("采样周期")
        self.stat_samples = StatRow("已接收")
        self.stat_dropped = StatRow("丢帧")
        self.stat_crc = StatRow("校验错误")
        for i, row in enumerate((self.stat_rate, self.stat_period, self.stat_samples,
                                 self.stat_dropped, self.stat_crc)):
            if i:
                stats.body.addWidget(separator())
            stats.body.addWidget(row)
        col.addWidget(stats)
        col.addStretch(1)

        self.mode_seg.set_index(int(self.settings.value("mode", 0)), animate=False)
        self._on_mode(self.mode_seg.index())

        scroll = QScrollArea(objectName="Sidebar")
        scroll.setWidget(body)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFixedWidth(SIDEBAR_WIDTH)
        return scroll

    def _build_main(self) -> QVBoxLayout:
        col = QVBoxLayout()
        col.setContentsMargins(0, 22, 0, 0)
        col.setSpacing(12)

        header = QHBoxLayout()
        header.setSpacing(10)
        self.title = QLabel("实时曲线", objectName="LargeTitle")
        header.addWidget(self.title)
        header.addStretch(1)
        self.window_seg = SegmentedControl([t for t, _ in TIME_WINDOWS],
                                           int(self.settings.value("window", 1)))
        self.window_seg.setToolTip("曲线宽度；暂停后在下方概览条里拖动选框查看更早的数据")
        self.window_seg.changed.connect(self._on_window)
        header.addWidget(self.window_seg)
        self.pause_btn = QPushButton("暂停")
        self.pause_btn.setToolTip("暂停后可回看全部缓存：拖动概览条选框，或在曲线上拖动、滚轮缩放")
        self.pause_btn.clicked.connect(self._toggle_pause)
        self.xcur_btn = QPushButton("X 光标")
        self.xcur_btn.setCheckable(True)
        self.xcur_btn.setToolTip("两条竖线：测时间差、频率和各通道在光标处的值；实时时跟随屏幕，暂停后固定在时刻上")
        header.addWidget(self.xcur_btn)
        self.ycur_btn = QPushButton("Y 光标")
        self.ycur_btn.setCheckable(True)
        self.ycur_btn.setToolTip("两条横线：测幅值差")
        header.addWidget(self.ycur_btn)
        header.addWidget(self.pause_btn)
        self.record_btn = QPushButton("● 录制", objectName="Record")
        self.record_btn.setToolTip("把收到的数据流写入文件（目录见“记录”卡片）")
        self.record_btn.clicked.connect(self._toggle_recording)
        header.addWidget(self.record_btn)
        header.addSpacing(6)
        self.theme_seg = SegmentedControl(THEMES, 0)
        self.theme_seg.changed.connect(self._on_theme)
        header.addWidget(self.theme_seg)
        col.addLayout(header)

        splitter = QSplitter(Qt.Orientation.Vertical)
        splitter.setChildrenCollapsible(False)
        splitter.setHandleWidth(12)
        self.plot_card = PlotCard()
        self.plot_card.navigated.connect(self._on_navigated)
        self.xcur_btn.toggled.connect(self.plot_card.set_x_cursors)
        self.ycur_btn.toggled.connect(self.plot_card.set_y_cursors)
        splitter.addWidget(self.plot_card)

        console = Card(margins=14, spacing=8)
        top = QHBoxLayout()
        top.addWidget(QLabel("控制台", objectName="Title"))
        top.addWidget(QLabel("RTT 通道 0 · 日志与 console 命令", objectName="Secondary"))
        top.addStretch(1)
        clear_btn = QPushButton("清空", objectName="Plain")
        clear_btn.clicked.connect(lambda: self.console.clear())
        top.addWidget(clear_btn)
        console.body.addLayout(top)
        console.body.addWidget(separator())
        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setFont(mono_font())
        self.console.setMaximumBlockCount(CONSOLE_MAX_LINES)
        self.console.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        console.body.addWidget(self.console, 1)
        send_row = QHBoxLayout()
        self.cmd_edit = QLineEdit()
        self.cmd_edit.setPlaceholderText("输入命令，回车发送（例如 help、foc bench）")
        self.cmd_edit.setFont(mono_font())
        self.cmd_edit.returnPressed.connect(self._send_command)
        send_row.addWidget(self.cmd_edit, 1)
        self.send_btn = QPushButton("发送", objectName="Primary")
        self.send_btn.clicked.connect(self._send_command)
        send_row.addWidget(self.send_btn)
        console.body.addLayout(send_row)
        splitter.addWidget(console)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([660, 240])
        col.addWidget(splitter, 1)
        return col

    # -- connection --------------------------------------------------------------

    def _on_mode(self, index: int) -> None:
        rtt = index == 0
        self.addr_edit.setEnabled(rtt)
        self.dev_edit.setEnabled(rtt)

    def _set_status(self, state: str, text: str) -> None:
        self._status_state = state
        p = THEME.palette
        color = {"ok": p.green, "busy": p.orange, "error": p.red}.get(state, "#8E8E93")
        self.status_dot.set_color(color)
        self.status_label.setText(text)

    def _set_inputs_enabled(self, on: bool) -> None:
        self.mode_seg.setEnabled(on)
        rtt = self.mode_seg.index() == 0
        self.addr_edit.setEnabled(on and rtt)
        self.dev_edit.setEnabled(on and rtt)

    def _toggle_connection(self) -> None:
        if self.session.running:
            self.connect_btn.setEnabled(False)
            self.session.stop()
            return
        if self._replay is not None:
            self._leave_replay()
        if self.mode_seg.index() == 0:
            elf = str(DEFAULT_ELF) if DEFAULT_ELF.exists() else None
            transport = RttTransport(self.addr_edit.text(), self.dev_edit.text(), elf_path=elf)
        else:
            transport = DemoTransport()
        self.settings.setValue("mode", self.mode_seg.index())
        self.settings.setValue("address", self.addr_edit.text())
        self.settings.setValue("device", self.dev_edit.text())
        self._set_inputs_enabled(False)
        self.connect_btn.setEnabled(False)
        self.connect_btn.setText("连接中…")
        self._set_status("busy", "正在连接，J-Link 通常需要几秒")
        self._last_samples = 0
        self.console.clear()
        if self._paused:
            self._toggle_pause()
        self.session.start(transport)

    def _on_opened(self, info: str) -> None:
        self._set_status("ok", info)
        self.connect_btn.setText("断开")
        self.connect_btn.setObjectName("Destructive")
        self._restyle(self.connect_btn)
        self.connect_btn.setEnabled(True)

    def _on_failed(self, message: str) -> None:
        self._reset_connect_button()
        self._set_status("error", message)
        self._refresh_record_ui()

    def _on_closed(self) -> None:
        self._reset_connect_button()
        self._set_status("idle", "已断开")
        self._refresh_record_ui()

    def _reset_connect_button(self) -> None:
        self.connect_btn.setText("连接")
        self.connect_btn.setObjectName("Primary")
        self._restyle(self.connect_btn)
        self.connect_btn.setEnabled(True)
        self._set_inputs_enabled(True)

    @staticmethod
    def _restyle(widget: QWidget) -> None:
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    # -- console -----------------------------------------------------------------

    def _append_log(self, text: str) -> None:
        bar = self.console.verticalScrollBar()
        at_bottom = bar.value() >= bar.maximum() - 4
        cursor = self.console.textCursor()
        cursor.movePosition(QTextCursor.MoveOperation.End)
        cursor.insertText(text.replace("\r\n", "\n").replace("\r", ""))
        if at_bottom:
            bar.setValue(bar.maximum())

    def _send_command(self) -> None:
        line = self.cmd_edit.text().strip()
        if not line:
            return
        if not self.session.running:
            self._set_status(self._status_state, "未连接，命令没有发送")
            return
        self._append_log(f"> {line}\n")
        self.session.send(line)
        self.cmd_edit.clear()

    # -- channels ----------------------------------------------------------------

    def _rebuild_channels(self, names: List[str]) -> None:
        self._rows = {}
        while self.channel_card.body.count():
            item = self.channel_card.body.takeAt(0)
            w = item.widget()
            if w is not None and w is not self.channel_empty:
                w.deleteLater()
        self.channel_empty.setVisible(not names)
        self.channel_card.body.addWidget(self.channel_empty)
        p = THEME.palette
        for i, name in enumerate(names):
            if i:
                self.channel_card.body.addWidget(separator())
            row = ChannelRow(name, p.series[i % len(p.series)], name not in self._hidden)
            row.toggled.connect(self._on_channel_toggled)
            self.channel_card.body.addWidget(row)
            self._rows[name] = row
        self.plot_card.set_channels(names)

    def _on_channel_toggled(self, name: str, visible: bool) -> None:
        (self._hidden.discard if visible else self._hidden.add)(name)
        self.settings.setValue("hiddenChannels", sorted(self._hidden))
        self.plot_card.set_channel_visible(name, visible)
        if self._paused:
            self._show_history(keep_view=True)

    def _sync_channels(self) -> None:
        version = self.store.version
        if version != self._store_version:
            self._store_version = version
            names = list(self.store.names)
            if names != list(self._rows):
                self._rebuild_channels(names)

    # -- plot, pause, history ----------------------------------------------------

    def _window_s(self) -> float:
        return TIME_WINDOWS[self.window_seg.index()][1]

    def _toggle_pause(self) -> None:
        self._paused = not self._paused
        self.pause_btn.setText("继续" if self._paused else "暂停")
        self.plot_card.plot.setMouseEnabled(x=self._paused, y=True)
        self.plot_card.set_follow(not self._paused)
        if self._paused:
            self._show_history(keep_view=False)

    def _on_navigated(self) -> None:
        # Dragging the overview region while live pauses, like scrubbing a video
        if not self._paused and self._replay is None:
            self._toggle_pause()

    def _show_history(self, keep_view: bool) -> None:
        """Give the main plot every cached sample; pyqtgraph clips and decimates."""
        self._sync_channels()
        view = self.plot_card.view()
        t, v = self.store.window(None)
        self.plot_card.set_main(t, v, self._hidden)
        self._refresh_overview(force=True)
        if keep_view or not len(t):
            if len(t):
                self.plot_card.set_view(*view)
            return
        end = float(t[-1])
        start = end - self._window_s() if self._replay is None else float(t[0])
        self.plot_card.set_view(max(float(t[0]), start), end)

    def _on_window(self, _index: int) -> None:
        if self._paused:
            _, x1 = self.plot_card.view()
            self.plot_card.set_view(x1 - self._window_s(), x1)

    def _refresh_plot(self) -> None:
        self._sync_channels()
        if self._paused:
            return
        window = self._window_s()
        t, v = self.store.window(window)
        self.plot_card.set_main(t, v, self._hidden)
        if len(t):
            end = float(t[-1])
            self.plot_card.set_view(max(0.0, end - window), max(window, end))

    def _refresh_overview(self, force: bool = False) -> None:
        if self._paused and not force:
            return
        t, v = self.store.overview(OVERVIEW_POINTS)
        self.plot_card.set_overview(t, v, self._hidden)

    def _refresh_values(self) -> None:
        _, values = self.store.latest()
        for i, row in enumerate(self._rows.values()):
            row.set_value(values[i] if i < len(values) else None)

    # -- cache and recording -----------------------------------------------------

    def _on_cache(self, index: int) -> None:
        self._cache_index = index
        self.settings.setValue("cacheIndex", index)
        self.store.set_duration(CACHE_CHOICES[index][1])
        self._refresh_stats()

    def _toggle_recording(self) -> None:
        if self.session.recorder.active:
            path = self.session.stop_recording()
            self._refresh_record_ui(saved=path)
            return
        if not self.session.running:
            self._set_status(self._status_state, "先连接，再录制")
            return
        name = time.strftime("scope_%Y%m%d_%H%M%S") + RECORDING_SUFFIX
        path = self._record_dir / name
        header = {
            "app": f"msupper {__version__}",
            "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "source": self.status_label.text(),
            "channels": list(self.store.names),
            "period_us": round(self.store.period_s() * 1e6),
        }
        try:
            self.session.start_recording(path, header)
        except OSError as exc:
            self._set_status(self._status_state, f"无法创建录制文件：{exc}")
            return
        self._refresh_record_ui()

    def _refresh_record_ui(self, saved: Optional[Path] = None) -> None:
        rec = self.session.recorder
        if rec.active:
            self._recording = True
            self.record_btn.setText("■ 停止录制")
            self.record_btn.setObjectName("Destructive")
            self.record_label.setText(
                f"● 录制中 {fmt_duration(rec.elapsed())} · {fmt_bytes(rec.bytes)}\n{rec.path.name}")
            self.record_label.setToolTip(str(rec.path))
        else:
            self.record_btn.setText("● 录制")
            self.record_btn.setObjectName("Record")
            if saved is None and self._recording and rec.path is not None:
                saved = rec.path
                prefix = "连接断开，录制已保存"
            else:
                prefix = "已保存"
            if saved is not None:
                self._recording = False
                self.record_label.setText(f"{prefix} {fmt_bytes(rec.bytes)}\n{saved.name}")
                self.record_label.setToolTip(str(saved))
        self._restyle(self.record_btn)

    def _open_recording(self) -> None:
        if self.session.running:
            self._set_status(self._status_state, "先断开连接，再打开录制")
            return
        path, _ = QFileDialog.getOpenFileName(self, "打开录制", str(self._record_dir),
                                              f"MotorSlim 录制 (*{RECORDING_SUFFIX})")
        if path:
            self.load_recording(Path(path))

    def load_recording(self, path: Path) -> None:
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            store = store_for(path)
            header, parser = read_into(path, store)
        except (OSError, ValueError) as exc:
            QApplication.restoreOverrideCursor()
            self._set_status("error", f"打开失败：{exc}")
            return
        QApplication.restoreOverrideCursor()
        self._replay = path
        self._record_dir = path.parent
        self.settings.setValue("recordDir", str(path.parent))
        self.store = store
        self.session.store = store
        self._last_samples = store.stats().samples
        self.title.setText(f"回放 · {path.stem}")
        self.pause_btn.setEnabled(False)
        self.console.clear()
        log = path.with_suffix(".log")
        if log.exists():
            self._append_log(log.read_text(encoding="utf-8", errors="replace"))
        if not self._paused:
            self._paused = True
            self.pause_btn.setText("继续")
            self.plot_card.plot.setMouseEnabled(x=True, y=True)
            self.plot_card.set_follow(False)
        self._show_history(keep_view=False)
        t, _ = store.window(None)
        span = float(t[-1] - t[0]) if len(t) else 0.0
        self._set_status("idle", f"回放 {path.name} · {store.size()} 点 · {fmt_duration(span)}"
                                 f" · 录于 {header.get('created', '?')}")
        self._refresh_stats(parser_crc=parser.stats.crc_errors)

    def _leave_replay(self) -> None:
        self._replay = None
        self.store = self._new_store()
        self.session.store = self.store
        self.title.setText("实时曲线")
        self.pause_btn.setEnabled(True)

    # -- stats -------------------------------------------------------------------

    def _refresh_stats(self, parser_crc: Optional[int] = None) -> None:
        st = self.store.stats()
        crc = parser_crc if parser_crc is not None else self.session.parser_stats().crc_errors
        rate = st.samples - self._last_samples
        self._last_samples = st.samples
        self.stat_rate.set(f"{rate} /s" if self.session.running else "—")
        self.stat_period.set(f"{self.store.period_s() * 1e3:g} ms" if st.samples else "—")
        self.stat_samples.set(f"{st.samples}")
        self.stat_dropped.set(f"{st.dropped}" + (f" · 复位 {st.resets}" if st.resets else ""))
        if parser_crc is not None or self._replay is None:
            self.stat_crc.set(f"{crc}")
        info = self.store.capacity_info()
        used = self.store.size()
        text = (f"可回看 {fmt_duration(info.seconds)} · 预留 {fmt_bytes(info.bytes)}"
                f" · 已用 {used / max(1, info.capacity):.0%}")
        if info.limited:
            text += f"\n已按 {fmt_bytes(DEFAULT_MEMORY_LIMIT)} 内存上限缩短"
        if self._replay is not None:
            text = f"回放文件 {used} 点，全部在内存中"
        self.cache_label.setText(text)
        if self.session.recorder.active:
            self._refresh_record_ui()

    # -- misc --------------------------------------------------------------------

    def _on_theme(self, index: int) -> None:
        name = "dark" if index == 1 else "light"
        self.settings.setValue("theme", name)
        THEME.apply(name)
        p = THEME.palette
        for i, row in enumerate(self._rows.values()):
            row.dot.set_color(p.series[i % len(p.series)])
        self._set_status(self._status_state, self.status_label.text())

    def _export_csv(self) -> None:
        t, v = self.store.window(None)
        if len(t) == 0:
            self._set_status(self._status_state, "还没有数据可导出")
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出 CSV", str(Path.home() / "scope.csv"),
                                              "CSV (*.csv)")
        if not path:
            return
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            table = np.column_stack((t, v.T.astype(np.float64)))
            np.savetxt(path, table, delimiter=",", fmt=["%.6f"] + ["%.7g"] * v.shape[0],
                       header=",".join(["time_s", *self.store.names]), comments="")
        finally:
            QApplication.restoreOverrideCursor()
        self._set_status(self._status_state, f"已导出 {len(t)} 行：{path}")

    def closeEvent(self, event) -> None:
        self.settings.setValue("size", self.size())
        self.settings.setValue("window", self.window_seg.index())
        self.session.stop_recording()
        self.session.stop()
        super().closeEvent(event)
