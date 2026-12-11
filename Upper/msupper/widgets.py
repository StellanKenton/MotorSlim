"""iOS-style controls painted with QPainter so they stay sharp at any DPI."""

from __future__ import annotations

from typing import List, Optional, Sequence

from PyQt6.QtCore import (QEasingCurve, QPointF, QRectF, QSize, Qt, QVariantAnimation,
                          pyqtSignal)
from PyQt6.QtGui import QColor, QFont, QFontMetrics, QPainter, QPen
from PyQt6.QtWidgets import (QAbstractButton, QFrame, QGraphicsDropShadowEffect, QHBoxLayout,
                             QLabel, QSizePolicy, QVBoxLayout, QWidget)

from .theme import THEME, Palette, mono_font, qcolor, ui_font

ANIM_MS = 180
SEGMENT_POINT_SIZE = 9.5


class ToggleSwitch(QAbstractButton):
    """UISwitch look-alike: green track when on, white knob with a soft shadow."""

    def __init__(self, checked: bool = True, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setCheckable(True)
        self.setChecked(checked)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self._pos = 1.0 if checked else 0.0
        self._anim = QVariantAnimation(self, duration=ANIM_MS)
        self._anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._anim.valueChanged.connect(self._on_anim)
        self.toggled.connect(self._start)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        THEME.changed.connect(lambda _p: self.update())

    def sizeHint(self) -> QSize:
        return QSize(42, 26)

    def _on_anim(self, v) -> None:
        self._pos = float(v)
        self.update()

    def _start(self, on: bool) -> None:
        self._anim.stop()
        self._anim.setStartValue(self._pos)
        self._anim.setEndValue(1.0 if on else 0.0)
        self._anim.start()

    def paintEvent(self, _event) -> None:
        p = THEME.palette
        r = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        off, on = qcolor(p.switch_off), qcolor(p.green)
        track = QColor.fromRgbF(
            off.redF() + (on.redF() - off.redF()) * self._pos,
            off.greenF() + (on.greenF() - off.greenF()) * self._pos,
            off.blueF() + (on.blueF() - off.blueF()) * self._pos,
        )
        if not self.isEnabled():
            track.setAlphaF(0.4)
        radius = r.height() / 2
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(track)
        painter.drawRoundedRect(r, radius, radius)
        knob_d = r.height() - 4
        x = r.left() + 2 + (r.width() - knob_d - 4) * self._pos
        knob = QRectF(x, r.top() + 2, knob_d, knob_d)
        painter.setBrush(QColor(0, 0, 0, 40))
        painter.drawEllipse(knob.translated(0, 1))
        painter.setBrush(QColor("#FFFFFF"))
        painter.drawEllipse(knob)


class SegmentedControl(QWidget):
    """UISegmentedControl look-alike with an animated selection pill."""

    changed = pyqtSignal(int)

    def __init__(self, items: Sequence[str], index: int = 0, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._items: List[str] = list(items)
        self._index = index
        self._pos = float(index)
        self._anim = QVariantAnimation(self, duration=ANIM_MS)
        self._anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._anim.valueChanged.connect(self._on_anim)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setFont(ui_font(SEGMENT_POINT_SIZE, QFont.Weight.Medium))
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        THEME.changed.connect(lambda _p: self.update())

    def index(self) -> int:
        return self._index

    def text(self) -> str:
        return self._items[self._index]

    def set_index(self, index: int, animate: bool = True) -> None:
        if not 0 <= index < len(self._items) or index == self._index:
            return
        self._index = index
        self._anim.stop()
        if animate:
            self._anim.setStartValue(self._pos)
            self._anim.setEndValue(float(index))
            self._anim.start()
        else:
            self._pos = float(index)
            self.update()
        self.changed.emit(index)

    def sizeHint(self) -> QSize:
        fm = QFontMetrics(self.font())
        widest = max(fm.horizontalAdvance(t) for t in self._items)
        return QSize((widest + 28) * len(self._items) + 4, max(30, fm.height() + 14))

    def minimumSizeHint(self) -> QSize:
        return self.sizeHint()

    def _on_anim(self, v) -> None:
        self._pos = float(v)
        self.update()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.MouseButton.LeftButton and self.isEnabled():
            w = self.width() / len(self._items)
            self.set_index(min(len(self._items) - 1, int(event.position().x() // w)))

    def paintEvent(self, _event) -> None:
        p: Palette = THEME.palette
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(self.rect())
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(qcolor(p.fill))
        painter.drawRoundedRect(r, 9, 9)
        n = len(self._items)
        w = (r.width() - 4) / n
        pill = QRectF(2 + w * self._pos, 2, w, r.height() - 4)
        painter.setBrush(QColor(0, 0, 0, 22 if p.name == "light" else 60))
        painter.drawRoundedRect(pill.translated(0, 1), 7, 7)
        painter.setBrush(qcolor(p.segment))
        painter.drawRoundedRect(pill, 7, 7)
        # Thin dividers between unselected neighbours, like iOS
        painter.setPen(QPen(qcolor(p.label3), 1))
        for i in range(1, n):
            if abs(i - self._pos) > 0.9 and abs(i - 1 - self._pos) > 0.9:
                x = 2 + w * i
                painter.drawLine(QPointF(x, r.height() * 0.3), QPointF(x, r.height() * 0.7))
        color = qcolor(p.label) if self.isEnabled() else qcolor(p.label3)
        painter.setPen(color)
        for i, text in enumerate(self._items):
            painter.drawText(QRectF(2 + w * i, 0, w, r.height()), Qt.AlignmentFlag.AlignCenter, text)


class Card(QFrame):
    """Rounded grouped-list container."""

    def __init__(self, parent: Optional[QWidget] = None, margins: int = 16, spacing: int = 10) -> None:
        super().__init__(parent)
        self.setObjectName("Card")
        self.body = QVBoxLayout(self)
        self.body.setContentsMargins(margins, margins - 2, margins, margins - 2)
        self.body.setSpacing(spacing)
        shadow = QGraphicsDropShadowEffect(self)
        shadow.setBlurRadius(18)
        shadow.setOffset(0, 1)
        self._shadow = shadow
        self.setGraphicsEffect(shadow)
        THEME.changed.connect(self._retheme)
        self._retheme(THEME.palette)

    def _retheme(self, p: Palette) -> None:
        self._shadow.setColor(QColor(0, 0, 0, 18 if p.name == "light" else 0))


def separator() -> QFrame:
    line = QFrame()
    line.setObjectName("Separator")
    line.setFrameShape(QFrame.Shape.NoFrame)
    return line


def section_header(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("SectionHeader")
    return label


class Dot(QWidget):
    """Filled circle used for status lights and channel colors."""

    def __init__(self, color: str = "#8E8E93", diameter: int = 10, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._color = color
        self.setFixedSize(diameter, diameter)

    def set_color(self, color: str) -> None:
        self._color = color
        self.update()

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(qcolor(self._color))
        painter.drawEllipse(QRectF(self.rect()))


class FormRow(QWidget):
    """Label on the left, editor on the right, like a Settings row."""

    def __init__(self, label: str, editor: QWidget, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)
        name = QLabel(label)
        name.setMinimumWidth(36)
        lay.addWidget(name)
        lay.addWidget(editor, 1)


class StatRow(QWidget):
    """Name on the left, value right-aligned in a secondary color."""

    def __init__(self, label: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(QLabel(label))
        lay.addStretch(1)
        self.value = QLabel("—")
        self.value.setObjectName("Value")
        self.value.setFont(mono_font())
        lay.addWidget(self.value)

    def set(self, text: str) -> None:
        self.value.setText(text)


class ChannelRow(QWidget):
    """Color dot, channel name, live value and a visibility switch."""

    toggled = pyqtSignal(str, bool)

    def __init__(self, name: str, color: str, visible: bool, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.name = name
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)
        self.dot = Dot(color, 12)
        lay.addWidget(self.dot)
        label = QLabel(name)
        label.setFont(ui_font(10, QFont.Weight.Medium))
        lay.addWidget(label)
        lay.addStretch(1)
        self.value = QLabel("—")
        self.value.setObjectName("Value")
        self.value.setFont(mono_font())
        self.value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.value.setMinimumWidth(QFontMetrics(mono_font()).horizontalAdvance("-0000.0000"))
        lay.addWidget(self.value)
        self.switch = ToggleSwitch(visible)
        self.switch.toggled.connect(lambda on: self.toggled.emit(self.name, on))
        lay.addWidget(self.switch)

    def set_value(self, v: Optional[float]) -> None:
        self.value.setText("—" if v is None else f"{v:.4f}")
