"""Main window: target and limits on the left, waveforms and console on the right."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
from PyQt6.QtCore import QSettings, QSize, Qt, QTimer
from PyQt6.QtGui import QFont, QKeySequence, QShortcut, QTextCursor
from PyQt6.QtWidgets import (QApplication, QFileDialog, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
                             QPlainTextEdit, QPushButton, QScrollArea, QSlider, QSpinBox, QSplitter,
                             QVBoxLayout, QWidget)

from msupper.mainwindow import DEFAULT_ADDRESS, DEFAULT_DEVICE, DEFAULT_ELF, THEMES, TIME_WINDOWS
from msupper.session import Session
from msupper.theme import THEME, Palette, mono_font, ui_font
from msupper.transport import RttTransport
from msupper.widgets import Card, Dot, FormRow, SegmentedControl, StatRow, section_header, separator

from . import __version__
from .motorcmd import (BANDWIDTH_HZ, CMD_ADC_ON, CMD_CLEAR, CMD_STATUS, CMD_STOP, IQ_LIMIT_MA,
                       LOOSE_MOTOR_IQ_MA, MODE_POSITION, MODE_SPEED, POSITION_MAX_DEG, RAMP_RPM_S,
                       SPEED_MAX_RPM, Accepted, BusVoltage, Cleared, Failed, LogParser,
                       Refused, Running, State, fault_text, start_commands, target_command)
from .sim import SimTransport
from .tracker import CHANNELS, UNITS, MotorStore, TappedTransport
from .waves import WavePanel

LINKS = ("J-Link", "演示")
MODES = (MODE_SPEED, MODE_POSITION)
MODE_NAMES = ("转速", "位置")
MODE_UNIT = {MODE_SPEED: " rpm", MODE_POSITION: " °"}
MODE_LIMIT = {MODE_SPEED: SPEED_MAX_RPM, MODE_POSITION: POSITION_MAX_DEG}
SLIDER_STEP = {MODE_SPEED: 10, MODE_POSITION: 45}
PRESETS = {MODE_SPEED: (-300, -100, 0, 100, 300), MODE_POSITION: (-360, -90, 0, 90, 360)}
FIRST_TARGET = {MODE_SPEED: 100, MODE_POSITION: 90}

CACHE_S = 600.0
PLOT_FPS = (25, 25, 20, 12)     # One per TIME_WINDOWS: a long window moves less than a pixel per frame
STATE_MS = 100
READOUT_S = 0.1             # Averaged for the numbers, the plot shows every sample
START_TIMEOUT_S = 1.5       # The firmware gives a start up after 1 s
STALL_S = 0.5
STOP_CHECK_S = 0.15         # Frames older than this may still be from before the stop
STOP_TIMEOUT_S = 3.0
ASK_INTERVAL_S = 0.5
REFUSED_HOLD_S = 0.3
CONSOLE_MAX_LINES = 2000
SIDEBAR_WIDTH = 330


def control_style(p: Palette) -> str:
    """Spin boxes and sliders, which msupper's stylesheet does not cover."""
    return f"""
QSpinBox {{ background: {p.fill}; border: 2px solid transparent; border-radius: 10px; padding: 5px 9px; }}
QSpinBox:focus {{ border-color: {p.blue}; }}
QSpinBox:disabled {{ color: {p.label3}; }}
QSpinBox::up-button, QSpinBox::down-button {{ width: 0; border: none; }}
QSlider::groove:horizontal {{ background: {p.fill_strong}; height: 4px; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: {p.blue}; width: 18px; height: 18px; margin: -7px 0; border-radius: 9px; }}
QSlider::handle:horizontal:disabled {{ background: {p.label3}; }}
QPushButton#Preset {{ padding: 5px 2px; font-weight: 500; }}
QPushButton#Destructive:disabled, QPushButton#Primary:disabled {{ background: {p.fill}; color: {p.label3}; }}
"""


class Tile(Card):
    """Name, one large number and a line below it."""

    def __init__(self, title: str) -> None:
        super().__init__(margins=14, spacing=1)
        self.body.addWidget(QLabel(title, objectName="Secondary"))
        self.value = QLabel("—")
        self.value.setFont(ui_font(19, QFont.Weight.DemiBold))
        self.body.addWidget(self.value)
        self.note = QLabel(" ", objectName="Secondary")
        self.body.addWidget(self.note)

    def set(self, value: str, note: str = " ") -> None:
        self.value.setText(value)
        self.note.setText(note or " ")


def number(value: float, decimals: int, unit: str) -> str:
    if value != value:
        return "—"
    text = f"{value:.{decimals}f}"
    if float(text) == 0.0:
        text = text.lstrip("-")
    return f"{text} {unit}"


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.settings = QSettings("MotorSlim", "Mlinker")
        self.store = MotorStore(CACHE_S)
        self.session = Session(self.store)
        self.session.opened.connect(self._on_opened)
        self.session.failed.connect(self._on_failed)
        self.session.closed.connect(self._on_closed)
        self.session.log.connect(self._on_log)
        self._parser = LogParser()
        self._opened = False
        self._fault = 0
        self._starting: Optional[float] = None      # Time of the accepted start
        self._refused_at = 0.0
        self._asked_at = 0.0
        self._targets = dict(FIRST_TARGET)
        self._paused = False
        self._stopping: Optional[float] = None      # Time of the stop that precedes a disconnect
        self._quit = False
        self._unattended = False
        self._force = False
        self._last_samples = 0

        self.setWindowTitle(f"Mlinker {__version__}")
        self.resize(self.settings.value("size", QSize(1360, 900)))
        root = QWidget(objectName="Root")
        self.setCentralWidget(root)
        lay = QHBoxLayout(root)
        lay.setContentsMargins(0, 0, 20, 20)
        lay.setSpacing(4)
        lay.addWidget(self._build_sidebar())
        lay.addLayout(self._build_main(), 1)

        theme = self.settings.value("theme", "dark" if THEME.system_is_dark() else "light")
        THEME.changed.connect(lambda p: self.setStyleSheet(control_style(p)))
        self.theme_seg.set_index(1 if theme == "dark" else 0, animate=False)
        THEME.apply(theme)

        stop_key = QShortcut(QKeySequence(Qt.Key.Key_Escape), self, self.stop_motor)
        stop_key.setContext(Qt.ShortcutContext.ApplicationShortcut)
        stop_key.setAutoRepeat(False)

        self._timers = [
            QTimer(self, interval=1000 // PLOT_FPS[self.window_seg.index()], timeout=self._refresh_plot),
            QTimer(self, interval=STATE_MS, timeout=self._refresh_state),
            QTimer(self, interval=1000, timeout=self._refresh_stats),
        ]
        for timer in self._timers:
            timer.start()
        self._set_link("idle", "未连接")
        self._on_mode(self.mode_seg.index())
        self._refresh_state()

    # -- layout ---------------------------------------------------------------

    def _build_sidebar(self) -> QWidget:
        body = QWidget(objectName="SidebarBody")
        col = QVBoxLayout(body)
        col.setContentsMargins(20, 22, 16, 20)
        col.setSpacing(8)
        col.addWidget(QLabel("Mlinker", objectName="LargeTitle"))
        col.addWidget(QLabel("电机转速 / 位置控制", objectName="Secondary"))
        col.addSpacing(8)

        col.addWidget(section_header("连接"))
        conn = Card()
        self.link_seg = SegmentedControl(LINKS, 0)
        self.link_seg.changed.connect(lambda _i: self._enable_link_inputs(True))
        conn.body.addWidget(self.link_seg)
        self.addr_edit = QLineEdit(self.settings.value("address", DEFAULT_ADDRESS))
        self.addr_edit.setPlaceholderText("留空 = USB 直连")
        conn.body.addWidget(FormRow("地址", self.addr_edit))
        self.dev_edit = QLineEdit(self.settings.value("device", DEFAULT_DEVICE))
        conn.body.addWidget(FormRow("芯片", self.dev_edit))
        self.connect_btn = QPushButton("连接", objectName="Primary")
        self.connect_btn.clicked.connect(self._toggle_connection)
        conn.body.addWidget(self.connect_btn)
        row = QHBoxLayout()
        row.setSpacing(8)
        self.link_dot = Dot()
        row.addWidget(self.link_dot)
        self.link_label = QLabel(objectName="Secondary")
        self.link_label.setWordWrap(True)
        row.addWidget(self.link_label, 1)
        conn.body.addLayout(row)
        col.addWidget(conn)
        col.addSpacing(6)

        col.addWidget(section_header("控制"))
        ctrl = Card()
        self.mode_seg = SegmentedControl(MODE_NAMES, int(self.settings.value("mode", 0)))
        self.mode_seg.changed.connect(self._on_mode)
        ctrl.body.addWidget(self.mode_seg)
        self.target_spin = QSpinBox()
        self.target_spin.setFont(ui_font(15, QFont.Weight.DemiBold))
        self.target_spin.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.target_spin.setKeyboardTracking(False)
        self.target_spin.valueChanged.connect(self._on_target_edited)
        self.target_spin.lineEdit().returnPressed.connect(self._on_target_entered)
        ctrl.body.addWidget(self.target_spin)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setMinimumHeight(24)
        self.slider.setToolTip("运行中松开滑块就发送新目标")
        self.slider.valueChanged.connect(lambda v: self.target_spin.setValue(v * SLIDER_STEP[self.mode]))
        self.slider.sliderReleased.connect(self._retarget)
        ctrl.body.addWidget(self.slider)
        row = QHBoxLayout()
        row.setSpacing(6)
        self.preset_btns: List[QPushButton] = []
        for i in range(len(PRESETS[MODE_SPEED])):
            btn = QPushButton(objectName="Preset")
            btn.clicked.connect(lambda _c, n=i: self._on_preset(n))
            row.addWidget(btn, 1)
            self.preset_btns.append(btn)
        ctrl.body.addLayout(row)
        self.apply_btn = QPushButton("启动", objectName="Primary")
        self.apply_btn.clicked.connect(self.apply_target)
        ctrl.body.addWidget(self.apply_btn)
        self.stop_btn = QPushButton("停止（Esc）", objectName="Destructive")
        self.stop_btn.setMinimumHeight(44)
        # Keeps the focus where it is: a stop must not finish an edit in the target box
        self.stop_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.stop_btn.setToolTip("关闭输出，电机自由滑停。命令要经过 J-Link，链路卡住时会晚到，不能当急停用")
        self.stop_btn.clicked.connect(self.stop_motor)
        ctrl.body.addWidget(self.stop_btn)
        self.clear_btn = QPushButton("清除故障")
        self.clear_btn.clicked.connect(lambda: self._send(CMD_CLEAR))
        ctrl.body.addWidget(self.clear_btn)
        self.message = QLabel(objectName="Secondary")
        self.message.setWordWrap(True)
        ctrl.body.addWidget(self.message)
        col.addWidget(ctrl)
        col.addSpacing(6)

        col.addWidget(section_header("参数（启动时生效）"))
        params = Card(spacing=8)
        self.iq_spin = self._param("iq", IQ_LIMIT_MA, " mA", 10)
        params.body.addWidget(FormRow("iq 上限", self.iq_spin))
        self.ramp_spin = self._param("ramp", RAMP_RPM_S, " rpm/s", 500)
        self.ramp_row = FormRow("斜坡", self.ramp_spin)
        params.body.addWidget(self.ramp_row)
        self.bw_spin = self._param("bandwidth", BANDWIDTH_HZ, " Hz", 1)
        self.bw_row = FormRow("速度环带宽", self.bw_spin)
        params.body.addWidget(self.bw_row)
        self.iq_note = QLabel(f"超过 {LOOSE_MOTOR_IQ_MA} mA 要先固定电机，否则外壳会跟着转", objectName="Secondary")
        self.iq_note.setWordWrap(True)
        params.body.addWidget(self.iq_note)
        self.iq_spin.valueChanged.connect(lambda v: self.iq_note.setVisible(v > LOOSE_MOTOR_IQ_MA))
        self.iq_note.setVisible(self.iq_spin.value() > LOOSE_MOTOR_IQ_MA)
        col.addWidget(params)
        col.addSpacing(6)

        col.addWidget(section_header("链路"))
        stats = Card(spacing=4)
        self.stat_rate = StatRow("采样率")
        self.stat_dropped = StatRow("丢帧")
        self.stat_vbus = StatRow("母线电压")
        self.stat_vbus.setToolTip("发命令时固件打印的值，不是实时的")
        for i, stat in enumerate((self.stat_rate, self.stat_dropped, self.stat_vbus)):
            if i:
                stats.body.addWidget(separator())
            stats.body.addWidget(stat)
        col.addWidget(stats)
        col.addStretch(1)

        self.link_seg.set_index(int(self.settings.value("link", 0)), animate=False)
        self._enable_link_inputs(True)
        scroll = QScrollArea(objectName="Sidebar")
        scroll.setWidget(body)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFixedWidth(SIDEBAR_WIDTH)
        return scroll

    def _param(self, key: str, limits: tuple, suffix: str, step: int) -> QSpinBox:
        spin = QSpinBox()
        spin.setRange(limits[0], limits[1])
        spin.setSingleStep(step)
        spin.setSuffix(suffix)
        spin.setAlignment(Qt.AlignmentFlag.AlignRight)
        spin.setValue(int(self.settings.value(key, limits[2])))
        spin.setToolTip(f"{limits[0]} 到 {limits[1]}{suffix}，默认 {limits[2]}")
        spin.valueChanged.connect(lambda v: self.settings.setValue(key, v))
        return spin

    def _build_main(self) -> QVBoxLayout:
        col = QVBoxLayout()
        col.setContentsMargins(0, 22, 0, 0)
        col.setSpacing(12)

        header = QHBoxLayout()
        header.setSpacing(10)
        header.addWidget(QLabel("波形", objectName="LargeTitle"))
        header.addStretch(1)
        self.window_seg = SegmentedControl([t for t, _ in TIME_WINDOWS], int(self.settings.value("window", 1)))
        self.window_seg.changed.connect(self._on_window)
        header.addWidget(self.window_seg)
        self.y_btn = QPushButton("纵轴自动")
        self.y_btn.setCheckable(True)
        self.y_btn.setChecked(True)
        self.y_btn.setToolTip("自动：纵轴跟着波形缩放。固定：纵轴停在现在的范围，可以在图上滚轮或拖动来调整。切换转速 / 位置时回到自动")
        self.y_btn.toggled.connect(self._on_y_auto)
        header.addWidget(self.y_btn)
        self.pause_btn = QPushButton("暂停")
        self.pause_btn.setToolTip("只暂停画面，不停电机。暂停后可以拖动、滚轮缩放，回看最近 10 分钟")
        self.pause_btn.clicked.connect(self._toggle_pause)
        header.addWidget(self.pause_btn)
        export = QPushButton("导出 CSV")
        export.clicked.connect(self._export_csv)
        header.addWidget(export)
        self.theme_seg = SegmentedControl(THEMES, 0)
        self.theme_seg.changed.connect(self._on_theme)
        header.addWidget(self.theme_seg)
        col.addLayout(header)

        tiles = QHBoxLayout()
        tiles.setSpacing(12)
        self.state_tile = Tile("状态")
        self.speed_tile = Tile("转速")
        self.pos_tile = Tile("位置")
        self.iq_tile = Tile("iq（出力）")
        for tile in (self.state_tile, self.speed_tile, self.pos_tile, self.iq_tile):
            tiles.addWidget(tile, 1)
        col.addLayout(tiles)

        splitter = QSplitter(Qt.Orientation.Vertical)
        splitter.setChildrenCollapsible(False)
        splitter.setHandleWidth(12)
        self.waves = WavePanel()
        splitter.addWidget(self.waves)
        splitter.addWidget(self._build_console())
        splitter.setStretchFactor(0, 5)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([600, 150])
        col.addWidget(splitter, 1)
        return col

    def _build_console(self) -> QWidget:
        card = Card(margins=14, spacing=6)
        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setFont(mono_font())
        self.console.setMaximumBlockCount(CONSOLE_MAX_LINES)
        self.console.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        card.body.addWidget(self.console, 1)
        self.cmd_edit = QLineEdit()
        self.cmd_edit.setPlaceholderText("控制台命令，回车发送（例如 motor）")
        self.cmd_edit.setFont(mono_font())
        self.cmd_edit.returnPressed.connect(self._send_typed)
        card.body.addWidget(self.cmd_edit)
        return card

    # -- connection -----------------------------------------------------------

    def _set_link(self, state: str, text: str) -> None:
        p = THEME.palette
        self.link_dot.set_color({"ok": p.green, "busy": p.orange, "error": p.red}.get(state, "#8E8E93"))
        self.link_label.setText(text)

    def _enable_link_inputs(self, on: bool) -> None:
        self.link_seg.setEnabled(on)
        for edit in (self.addr_edit, self.dev_edit):
            edit.setEnabled(on and self.link_seg.index() == 0)

    def _toggle_connection(self) -> None:
        if self.session.running:
            self._disconnect()
            return
        if self.link_seg.index() == 0:
            elf = str(DEFAULT_ELF) if DEFAULT_ELF.exists() else None
            transport = RttTransport(self.addr_edit.text(), self.dev_edit.text(), elf_path=elf)
        else:
            transport = SimTransport()
        self.settings.setValue("link", self.link_seg.index())
        self.settings.setValue("address", self.addr_edit.text())
        self.settings.setValue("device", self.dev_edit.text())
        self._parser = LogParser()
        self._fault = 0
        self._starting = None
        self._last_samples = 0
        self._force = False
        self.console.clear()
        self._say("")
        if self._paused:
            self._toggle_pause()
        self._enable_link_inputs(False)
        self.connect_btn.setEnabled(False)
        self.connect_btn.setText("连接中…")
        self._set_link("busy", "正在连接，J-Link 通常需要几秒")
        self.session.start(TappedTransport(transport, self.store))

    def _on_opened(self, info: str) -> None:
        self._opened = True
        self._set_link("ok", info)
        self.connect_btn.setText("断开")
        self.connect_btn.setEnabled(True)
        # After a reset the stream is silent until sampling starts; the outputs stay off
        self._send(CMD_ADC_ON)

    def _on_failed(self, message: str) -> None:
        driving = self._opened and self.store.tracker.active
        self._link_down()
        self._set_link("error", message)
        if driving:
            self._say("连接断开时电机还在运行，它会一直转下去：请直接关电源", error=True)

    def _on_closed(self) -> None:
        self._link_down()
        self._set_link("idle", "已断开")

    def _link_down(self) -> None:
        self._opened = False
        self._starting = None
        self._stopping = None
        self.store.tracker.active = False
        self.connect_btn.setText("连接")
        self.connect_btn.setEnabled(True)
        self._enable_link_inputs(True)
        self._refresh_state()
        if self._quit:
            self.close()

    def _disconnect(self) -> None:
        """Stop the motor and wait for it before closing the link.

        Closing J-Link halts the core for 1 to 2 s, and a motor left running keeps
        running with nobody to stop it.
        """
        if self._stopping is not None:
            return
        if not self._opened or self._force:
            self.session.stop()
            return
        self._stopping = time.monotonic()
        self.connect_btn.setEnabled(False)
        self.connect_btn.setText("正在停电机…")
        self._send(CMD_STOP)

    def _check_stopped(self) -> None:
        waited = time.monotonic() - self._stopping
        rx = self.store.last_rx
        fresh = rx is None or rx - self._stopping > STOP_CHECK_S
        if waited > STOP_CHECK_S and fresh and not self.store.tracker.active:
            self.session.stop()
        elif waited > STOP_TIMEOUT_S and self._unattended:
            self.session.stop()
        elif waited > STOP_TIMEOUT_S:
            self._stopping = None
            self._quit = False
            self._force = True
            self.connect_btn.setEnabled(True)
            self.connect_btn.setText("强制断开")
            self._say("没有等到电机停下的数据，所以没有断开。先关电源，或再点一次强制断开", error=True)

    def request_quit(self) -> None:
        """For signals: a killed program would leave the motor turning."""
        self._unattended = True     # Nobody may be there to click "force"
        self.close()

    def closeEvent(self, event) -> None:
        if self.session.running:
            self._quit = True
            event.ignore()
            self._disconnect()
            return
        self.settings.setValue("size", self.size())
        self.settings.setValue("window", self.window_seg.index())
        self.settings.setValue("mode", self.mode_seg.index())
        super().closeEvent(event)

    # -- commands -------------------------------------------------------------

    @property
    def mode(self) -> str:
        return MODES[self.mode_seg.index()]

    @property
    def running(self) -> bool:
        return self._opened and (self.store.tracker.active or self._starting is not None)

    def _send(self, line: str) -> None:
        if not self._opened:
            self._say("未连接，命令没有发送", error=True)
            return
        self._append(f"> {line}\n")
        self.session.send(line)

    def _send_typed(self) -> None:
        line = self.cmd_edit.text().strip()
        if line:
            self._send(line)
            self.cmd_edit.clear()

    def _on_mode(self, index: int) -> None:
        mode = MODES[index]
        limit, step = MODE_LIMIT[mode], SLIDER_STEP[mode]
        for w in (self.target_spin, self.slider):
            w.blockSignals(True)
        self.target_spin.setRange(-limit, limit)
        self.target_spin.setSingleStep(step)
        self.target_spin.setSuffix(MODE_UNIT[mode])
        self.target_spin.setValue(self._targets[mode])
        self.slider.setRange(-(limit // step), limit // step)
        self.slider.setValue(round(self._targets[mode] / step))
        for w in (self.target_spin, self.slider):
            w.blockSignals(False)
        for btn, value in zip(self.preset_btns, PRESETS[mode]):
            btn.setText(f"{value:+d}" if value else "0")
        self.target_spin.setToolTip(f"±{limit}{MODE_UNIT[mode]}，整数" + ("；0° = 启动那一刻转子的位置" if mode == MODE_POSITION else ""))
        self.ramp_row.setVisible(mode == MODE_SPEED)
        self.bw_row.setVisible(mode == MODE_SPEED)
        self.pos_tile.setVisible(mode == MODE_POSITION)
        self.waves.set_mode(mode)
        self.y_btn.setChecked(True)     # A fixed range of the old plots means nothing for the new ones

    def _on_target_edited(self, value: int) -> None:
        self._targets[self.mode] = value
        self.slider.blockSignals(True)
        self.slider.setValue(round(value / SLIDER_STEP[self.mode]))
        self.slider.blockSignals(False)

    def _on_target_entered(self) -> None:
        self.target_spin.interpretText()
        self._retarget()

    def _on_preset(self, index: int) -> None:
        self.target_spin.setValue(PRESETS[self.mode][index])
        self._retarget()

    def _retarget(self) -> None:
        """A new target goes out at once only while the loop runs; a start needs its button."""
        if self.running and self.apply_btn.isEnabled():
            self.apply_target()

    def apply_target(self) -> None:
        self.target_spin.interpretText()
        target = self.target_spin.value()
        if self.running:
            self._send(target_command(self.mode, target))
            return
        for line in start_commands(self.mode, target, self.iq_spin.value(), self.ramp_spin.value(), self.bw_spin.value()):
            self._send(line)

    def stop_motor(self) -> None:
        if self._opened:
            self._starting = None
            self._send(CMD_STOP)
            self._say("已发送停止，电机自由滑停")

    # -- answers of the firmware ----------------------------------------------

    def _append(self, text: str) -> None:
        bar = self.console.verticalScrollBar()
        at_bottom = bar.value() >= bar.maximum() - 4
        cursor = QTextCursor(self.console.document())
        cursor.movePosition(QTextCursor.MoveOperation.End)
        cursor.insertText(text.replace("\r\n", "\n").replace("\r", ""))
        if at_bottom:
            bar.setValue(bar.maximum())

    def _say(self, text: str, error: bool = False) -> None:
        self.message.setText(text)
        self.message.setVisible(bool(text))
        self.message.setStyleSheet(f"color: {THEME.palette.red};" if error else "")

    def _on_log(self, text: str) -> None:
        self._append(text)
        for event in self._parser.feed(text):
            self._on_event(event)

    def _on_event(self, event: object) -> None:
        now = time.monotonic()
        if isinstance(event, Accepted):
            if not self.store.tracker.active:
                self._starting = now
            self._show_mode(event.mode)
            self._say(f"固件已接受：{MODE_NAMES[MODES.index(event.mode)]} {event.target}{MODE_UNIT[event.mode]}")
        elif isinstance(event, Running):
            self._show_mode(event.mode)
        elif isinstance(event, State):
            self._fault = event.fault if event.name == "FAULT" else 0
            if self._fault:
                self._starting = None
                self._say(f"故障 {fault_text(self._fault)}，输出已关闭。排除原因后点“清除故障”", error=True)
        elif isinstance(event, Cleared):
            self._fault = 0
            self._say("故障已清除")
        elif isinstance(event, BusVoltage):
            self.stat_vbus.set(f"{event.volts:.2f} V")
        elif isinstance(event, Refused):
            self._refused_at = now
            if event.start_lost:
                self._starting = None
            self._say(event.text, error=True)
        elif isinstance(event, Failed) and now - self._refused_at > REFUSED_HOLD_S:
            self._say(event.text, error=True)

    def _show_mode(self, mode: str) -> None:
        """Follow a start that came from the console."""
        self.mode_seg.set_index(MODES.index(mode))

    # -- refresh --------------------------------------------------------------

    def _refresh_state(self) -> None:
        now = time.monotonic()
        tracker = self.store.tracker
        if self._stopping is not None:
            self._check_stopped()
        if self._starting is not None and (tracker.active or now - self._starting > START_TIMEOUT_S):
            self._starting = None
        if self._opened and tracker.needs_check and now - self._asked_at > ASK_INTERVAL_S:
            self._asked_at = now
            self.store.asked()
            self._send(CMD_STATUS)

        name, note = self._state_text(now)
        self.state_tile.set(name, note)
        p = THEME.palette
        color = {"故障": p.red, "运行中": p.green, "数据中断": p.orange}.get(name, p.label)
        style = f"color: {color};"
        if self.state_tile.value.styleSheet() != style:     # Setting it again repaints everything
            self.state_tile.value.setStyleSheet(style)

        running, idle = self.running, self._opened and not self.running and not self._fault
        ours = running and tracker.mode == self.mode
        free = self._stopping is None
        self.apply_btn.setText("更新目标" if running else "启动")
        self.apply_btn.setEnabled(free and (idle or ours))
        self.stop_btn.setEnabled(self._opened)
        self.clear_btn.setVisible(bool(self._fault))
        self.mode_seg.setEnabled(not running)
        self.mode_seg.setToolTip("先停止，再切换模式" if running else "")
        for spin in (self.iq_spin, self.ramp_spin, self.bw_spin):
            spin.setEnabled(not running)
        self._refresh_tiles()

    def _state_text(self, now: float) -> tuple:
        tracker = self.store.tracker
        if not self._opened:
            return "未连接", ""
        if self._fault:
            return "故障", fault_text(self._fault)
        if self.store.unsupported:
            return "不能用", "固件没有上报 theta_e、iq 等通道"
        rx = self.store.last_rx
        if rx is None:
            return "等待数据", "固件还没有开始采样"
        if now - rx > STALL_S:
            return "数据中断", f"已经 {now - rx:.1f} s 没有收到数据"
        if tracker.active:
            names = {MODE_SPEED: "速度环", MODE_POSITION: "位置环"}
            return "运行中", names.get(tracker.mode, "其他模式，由控制台启动")
        if self._starting is not None:
            return "准备中", "校准零点、给驱动充电"
        if not tracker.sensor_ok:
            return "空闲", "角度传感器没有数据"
        return "空闲", "输出关闭"

    def _refresh_tiles(self) -> None:
        t, v = self.store.samples.window(READOUT_S)
        last: Dict[str, float] = dict.fromkeys(CHANNELS, float("nan"))
        if self._opened and len(t):
            for i, name in enumerate(CHANNELS):
                column = v[i]
                if name in ("speed", "iq") and not np.isnan(column).any():
                    last[name] = float(column.mean())
                else:
                    last[name] = float(column[-1])

        def against(ref: str, value: str, decimals: int, unit: str) -> str:
            if last[ref] != last[ref]:
                return ""
            return f"目标 {last[ref]:.0f}，差 {number(last[value] - last[ref], decimals, unit)}"

        self.speed_tile.set(number(last["speed"], 1, "rpm"), against("speed_ref", "speed", 1, "rpm"))
        note = against("pos_ref", "pos", 2, "°")
        tracker = self.store.tracker
        if self._opened and tracker.sensor_ok and not tracker.verified:
            note = "丢过帧，等转子停下后向固件核对" if tracker.active else "丢过帧，下次启动时重新从 0 计"
        self.pos_tile.set(number(last["pos"], 2, "°"), note)
        self.iq_tile.set(number(last["iq"], 1, "mA"), f"上限 {self.iq_spin.value()} mA")

    def _refresh_plot(self) -> None:
        if self._paused:
            return
        window = TIME_WINDOWS[self.window_seg.index()][1]
        t, v = self.store.samples.window(window)
        if len(t):
            end = float(t[-1])
            self.waves.set_view(max(0.0, end - window), max(window, end))
        self.waves.set_data(t, v)

    def _refresh_stats(self) -> None:
        stats = self.store.samples.stats()
        rate = stats.samples - self._last_samples
        self._last_samples = stats.samples
        self.stat_rate.set(f"{rate} /s" if self._opened else "—")
        self.stat_dropped.set(f"{stats.dropped}")

    def _toggle_pause(self) -> None:
        self._paused = not self._paused
        self.pause_btn.setText("继续" if self._paused else "暂停")
        self.waves.set_navigation(self._paused)
        if self._paused:
            self.waves.set_data(*self.store.samples.window(None))

    def _on_window(self, index: int) -> None:
        self._timers[0].setInterval(1000 // PLOT_FPS[index])
        if self._paused:
            _, end = self.waves.view()
            self.waves.set_view(end - TIME_WINDOWS[self.window_seg.index()][1], end)

    def _on_y_auto(self, on: bool) -> None:
        self.y_btn.setText("纵轴自动" if on else "纵轴固定")
        self.waves.set_y_auto(on)

    def _on_theme(self, index: int) -> None:
        name = "dark" if index == 1 else "light"
        self.settings.setValue("theme", name)
        THEME.apply(name)

    def _export_csv(self) -> None:
        t, v = self.store.samples.window(None)
        if len(t) == 0:
            self._say("还没有数据可以导出", error=True)
            return
        name = time.strftime("mlinker_%Y%m%d_%H%M%S.csv")
        path, _ = QFileDialog.getSaveFileName(self, "导出 CSV", str(Path.home() / name), "CSV (*.csv)")
        if not path:
            return
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            header = ["time_s", *(f"{c}_{u}" for c, u in zip(CHANNELS, UNITS))]
            np.savetxt(path, np.column_stack((t, v.T.astype(np.float64))), delimiter=",",
                       fmt=["%.6f"] + ["%.6g"] * len(CHANNELS), header=",".join(header), comments="")
        except OSError as exc:
            self._say(f"导出失败：{exc}", error=True)
            return
        finally:
            QApplication.restoreOverrideCursor()
        self._say(f"已导出 {len(t)} 行：{path}")
